"""Isolated OS process for 1 kHz Speedgoat UDP reception and 100 Hz command transmission.

Runs off the UI process under `multiprocessing.get_context("spawn")` with `rt_os.RealtimeContext`:
  - Main thread: tight 1 kHz UDP receiver using `recv_into` into a preallocated bytearray,
    crash-safe `BinaryStreamWriter` (`state_stream.bin`), and lock-free `ShmBus` updates.
  - Background thread: 100 Hz UDP commander sending heartbeat + trial rows round-robin
    while `start_flag == 0`; on `cmd_stop`, forces `start = 0` and holds heartbeat until
    the Speedgoat enters S_IDLE / S_DONE / S_FAULT or timeout.
"""
from __future__ import annotations

import json
import multiprocessing as mp
from pathlib import Path
import queue
import socket
import struct
import threading
import time
from typing import Any

from uofc_hexa.expt import command, packet, rt_os
from uofc_hexa.expt.fsm import S_DONE, S_FAULT, S_IDLE
from uofc_hexa.expt.recorder import STATE_REC_DTYPE, BinaryStreamWriter
from uofc_hexa.expt.shm_bus import ShmBus

_PKT_HDR_UNPACK = struct.Struct("<5d").unpack_from  # magic, version, seq, t, state
_PACK_F8 = struct.Struct("<d").pack
_TERMINAL_STATES = (S_IDLE, S_DONE, S_FAULT)


def _configure_rcvbuf(sock: socket.socket, target_bytes: int = 8 << 20) -> int:
    """Request an 8 MB UDP receive buffer, stepping down gracefully if OS sysctl caps it."""
    for size in (target_bytes, 4 << 20, 2 << 20, 1 << 20, 512 << 10):
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, size)
            return sock.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF)
        except OSError:
            continue
    return sock.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF)


def _commander_loop(
    bus: ShmBus,
    target_ip: str,
    cmd_port: int,
    trials: list[dict[str, float]],
    cmd_rate_hz: float,
    shutdown_timeout_s: float,
    shared: dict[str, Any],
    abort_event: threading.Event,
    trial_queue: Any = None,
) -> None:
    """100 Hz UDP commander: heartbeat + trial table upload + hot-reload + safe shutdown."""
    addr = (target_ip, int(cmd_port))
    period = 1.0 / max(1.0, float(cmd_rate_hz))
    cur_trials = list(trials)
    n_trials = len(cur_trials)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    seq = 0
    row = 0
    reset_ticks = 0  # briefly send n_trials=0 on hot-reload so Speedgoat clears old rows cleanly
    next_t = time.perf_counter()

    def _poll_trial_reload() -> None:
        nonlocal cur_trials, n_trials, row, reset_ticks
        if trial_queue is None:
            return
        latest = None
        while True:
            try:
                latest = trial_queue.get_nowait()
            except queue.Empty:
                break
            except Exception:
                break
        if latest is not None and len(latest) > 0:
            cur_trials = list(latest)
            n_trials = len(cur_trials)
            bus.n_trials = n_trials
            row = 0
            reset_ticks = 3  # 30 ms of n_trials=0 forces host_rx.m to zero its table even if n is unchanged

    def _send_one(start_code: int) -> None:
        nonlocal seq, row, reset_ticks
        sc_raw = int(start_code)
        sc = sc_raw if sc_raw in (0, 2, 3) else (1 if sc_raw else 0)
        editable = sc in (0, 3)
        if editable:
            _poll_trial_reload()
        home = bus.home_xyz_mm
        if not editable:
            data = command.pack(seq, sc, n_trials, home=home)
        elif reset_ticks > 0:
            reset_ticks -= 1
            data = command.pack(seq, sc, 0, home=home)
        elif n_trials > 0:
            data = command.pack(seq, sc, n_trials, row + 1, cur_trials[row], home=home)
            row = (row + 1) % n_trials
        else:
            data = command.pack(seq, sc, 0, home=home)
        try:
            sock.sendto(data, addr)
            seq += 1
            shared["cmd_sent"] = seq
        except OSError:
            # Network temporarily unreachable: keep ticking so host_ok recovers when link returns
            seq += 1

    def _pace() -> None:
        nonlocal next_t
        next_t += period
        now = time.perf_counter()
        if now - next_t > 0.2:
            next_t = now
        else:
            rt_os.precise_sleep_until(next_t, spin_s=0.0004, clock=time.perf_counter)

    try:
        # Active phase
        while not bus.cmd_stop and not abort_event.is_set():
            _send_one(bus.start_code)
            _pace()

        # Safe shutdown phase: force start=0 and hold heartbeat until Speedgoat is idle/done/fault
        stop_t0 = time.perf_counter()
        settled_at: float | None = None
        while not abort_event.is_set():
            _send_one(0)
            sg_st = shared["last_sg_state"]
            now = time.perf_counter()
            if sg_st is None:
                break
            if sg_st in _TERMINAL_STATES:
                if settled_at is None:
                    settled_at = now
                elif now - settled_at >= 0.1:
                    break
            elif now - stop_t0 >= shutdown_timeout_s:
                break
            _pace()
    finally:
        shared["cmd_done"] = True
        sock.close()


def run_io_worker(
    shm_name: str,
    ring_capacity: int,
    rx_port: int,
    target_ip: str | None = None,
    cmd_port: int = command.DEFAULT_PORT,
    trials: list[dict[str, float]] | None = None,
    cmd_rate_hz: float = 100.0,
    state_bin_path: str | None = None,
    flush_rows: int = 1000,
    shutdown_timeout_s: float = 20.0,
    rt_info_path: str | None = None,
    disable_gc: bool = True,
    trial_queue: Any = None,
    home_xyz_mm: tuple[float, float, float] | list[float] | None = None,
) -> None:
    """Target function for the isolated IO process (safe under multiprocessing 'spawn')."""
    bus = ShmBus.attach(shm_name, ring_capacity=ring_capacity)
    if home_xyz_mm is not None:
        bus.home_xyz_mm = home_xyz_mm
    rx_sock: socket.socket | None = None
    writer: BinaryStreamWriter | None = None
    cmd_thread: threading.Thread | None = None
    abort_cmd = threading.Event()
    shared: dict[str, Any] = {"last_sg_state": None, "cmd_sent": 0, "cmd_done": False}

    received = 0
    lost = 0
    bad = 0
    seq_gaps = 0
    rate_hz = 0.0
    max_gap_ms = 0.0
    last_seq: float | None = None
    last_pkt_mono: float | None = None

    try:
        with rt_os.RealtimeContext("io", disable_gc=disable_gc) as rt_info:
            rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            rcvbuf = _configure_rcvbuf(rx_sock, 8 << 20)
            try:
                rx_sock.bind(("0.0.0.0", int(rx_port)))
            except OSError as exc:
                print(
                    f"ERROR: Could not bind UDP port {rx_port} ({exc}). "
                    "Another hexapod-expt-run or hexapod-live window may still be running — close it first.",
                    flush=True,
                )
                raise
            rx_sock.settimeout(0.05)

            rt_info["rcvbuf_bytes"] = rcvbuf
            rt_info["rx_port"] = rx_sock.getsockname()[1]
            if rt_info_path is not None:
                p = Path(rt_info_path)
                p.parent.mkdir(parents=True, exist_ok=True)
                p.write_text(json.dumps(rt_info, indent=2) + "\n", encoding="utf-8")

            if state_bin_path is not None:
                writer = BinaryStreamWriter(state_bin_path, STATE_REC_DTYPE, flush_rows=flush_rows)

            if trials:
                bus.n_trials = len(trials)
            if target_ip and trials:
                cmd_thread = threading.Thread(
                    target=_commander_loop,
                    args=(
                        bus,
                        target_ip,
                        cmd_port,
                        trials,
                        cmd_rate_hz,
                        shutdown_timeout_s,
                        shared,
                        abort_cmd,
                        trial_queue,
                    ),
                    name="io-commander",
                    daemon=True,
                )
                cmd_thread.start()

            # Signal alive immediately after socket bind
            now = time.monotonic()
            bus.write_state(
                None,
                host_mono_s=now,
                received=0,
                lost=0,
                bad=0,
                rate_hz=0.0,
                max_gap_ms=0.0,
                seq_gaps=0,
                cmd_sent=0,
                io_alive=1,
            )

            buf = bytearray(4096)
            mv = memoryview(buf)
            pkt_mv = mv[:packet.SIZE]
            rate_count = 0
            rate_t = time.perf_counter()

            while not bus.rx_stop:
                try:
                    n = rx_sock.recv_into(buf)
                except socket.timeout:
                    now_perf = time.perf_counter()
                    if now_perf - rate_t >= 1.0:
                        rate_hz = 0.0
                        rate_count = 0
                        rate_t = now_perf
                    bus.write_state(
                        None,
                        host_mono_s=time.monotonic(),
                        received=received,
                        lost=lost,
                        bad=bad,
                        rate_hz=rate_hz,
                        max_gap_ms=max_gap_ms,
                        seq_gaps=seq_gaps,
                        cmd_sent=shared["cmd_sent"],
                        io_alive=1,
                    )
                    continue
                except OSError:
                    if bus.rx_stop:
                        break
                    continue

                if not packet.promote_raw(buf, n):
                    bad += 1
                    bus.write_state(
                        None,
                        host_mono_s=time.monotonic(),
                        received=received,
                        lost=lost,
                        bad=bad,
                        rate_hz=rate_hz,
                        max_gap_ms=max_gap_ms,
                        seq_gaps=seq_gaps,
                        cmd_sent=shared["cmd_sent"],
                        io_alive=1,
                    )
                    continue

                _magic, _version, seq, _sg_t, sg_state = _PKT_HDR_UNPACK(buf, 0)

                now_mono = time.monotonic()
                if last_pkt_mono is not None:
                    gap_ms = (now_mono - last_pkt_mono) * 1000.0
                    if gap_ms > max_gap_ms:
                        max_gap_ms = gap_ms
                last_pkt_mono = now_mono

                if last_seq is not None and seq > last_seq + 1.0:
                    lost += int(round(seq - last_seq - 1.0))
                    seq_gaps += 1
                last_seq = seq
                shared["last_sg_state"] = int(sg_state)

                received += 1
                rate_count += 1
                now_perf = time.perf_counter()
                elapsed = now_perf - rate_t
                if elapsed >= 0.5:
                    rate_hz = rate_count / elapsed
                    rate_count = 0
                    rate_t = now_perf

                if writer is not None:
                    writer.write_parts(_PACK_F8(now_mono), pkt_mv)

                bus.push_ring_bytes(pkt_mv)
                bus.write_state(
                    pkt_mv,
                    host_mono_s=now_mono,
                    received=received,
                    lost=lost,
                    bad=bad,
                    rate_hz=rate_hz,
                    max_gap_ms=max_gap_ms,
                    seq_gaps=seq_gaps,
                    cmd_sent=shared["cmd_sent"],
                    io_alive=1,
                )
    finally:
        bus.cmd_stop = True
        abort_cmd.set()
        if cmd_thread is not None and cmd_thread.is_alive():
            cmd_thread.join(timeout=2.0)
        try:
            bus.write_state(
                None,
                host_mono_s=time.monotonic(),
                received=received,
                lost=lost,
                bad=bad,
                rate_hz=0.0,
                max_gap_ms=max_gap_ms,
                seq_gaps=seq_gaps,
                cmd_sent=shared["cmd_sent"],
                io_alive=0,
            )
        except Exception:
            pass
        if writer is not None:
            writer.close()
        if rx_sock is not None:
            rx_sock.close()
        bus.close()


def start_io_worker(
    bus: ShmBus,
    rx_port: int,
    target_ip: str | None = None,
    cmd_port: int = command.DEFAULT_PORT,
    trials: list[dict[str, float]] | None = None,
    cmd_rate_hz: float = 100.0,
    state_bin_path: str | Path | None = None,
    flush_rows: int = 1000,
    shutdown_timeout_s: float = 20.0,
    rt_info_path: str | Path | None = None,
    disable_gc: bool = True,
    trial_queue: Any = None,
    home_xyz_mm: tuple[float, float, float] | list[float] | None = None,
) -> mp.Process:
    """Spawn the isolated IO worker process using the cross-platform 'spawn' context."""
    ctx = mp.get_context("spawn")
    proc = ctx.Process(
        target=run_io_worker,
        name="hexapod-io-worker",
        kwargs={
            "shm_name": bus.name,
            "ring_capacity": bus.ring_capacity,
            "rx_port": int(rx_port),
            "target_ip": target_ip,
            "cmd_port": int(cmd_port),
            "trials": trials,
            "cmd_rate_hz": float(cmd_rate_hz),
            "state_bin_path": None if state_bin_path is None else str(state_bin_path),
            "flush_rows": int(flush_rows),
            "shutdown_timeout_s": float(shutdown_timeout_s),
            "rt_info_path": None if rt_info_path is None else str(rt_info_path),
            "disable_gc": bool(disable_gc),
            "trial_queue": trial_queue,
            "home_xyz_mm": None if home_xyz_mm is None else tuple(float(v) for v in home_xyz_mm),
        },
    )
    proc.start()
    return proc


def stop_io_worker(
    bus: ShmBus,
    proc: mp.Process,
    shutdown_timeout_s: float = 20.0,
    join_timeout_s: float = 5.0,
) -> None:
    """Graceful two-phase shutdown: stop commander safely until Speedgoat idles, then stop receiver."""
    bus.start_code = 0
    bus.cmd_stop = True

    t0 = time.perf_counter()
    while proc.is_alive():
        snap = bus.read_state(unpack_state=True)
        st = None if snap is None else snap["state"]
        if st is None or int(st.state) in _TERMINAL_STATES:
            break
        if time.perf_counter() - t0 >= shutdown_timeout_s:
            break
        time.sleep(0.05)

    time.sleep(0.12)
    bus.rx_stop = True
    proc.join(timeout=join_timeout_s)
    if proc.is_alive():
        proc.terminate()
        proc.join(timeout=2.0)
