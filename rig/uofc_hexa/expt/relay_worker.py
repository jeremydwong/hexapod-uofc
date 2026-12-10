"""Isolated OS process for driving ForceSeatDI cleanly off the UI process.

Runs under `multiprocessing.get_context("spawn")` with `rt_os.RealtimeContext("relay")`:
  - Connects to `level_move.Device` (or `MockDevice` for hardware-free testing).
  - Runs paused FullMatch `precheck_path` and `stream` lift from park to home (0, 0, 0).
  - Streams Speedgoat setpoints read lock-free from `ShmBus` at `rate_hz` (default 100 Hz),
    polling `soft_read` every `read_every` cycles (default 5 = 20 Hz; 1 = 100 Hz on Linux).
  - Writes every cycle to `relay_stream.bin` via `BinaryStreamWriter` and publishes pose/status
    to `ShmBus`.
  - On `relay_stop`: lowers smoothly to park height and invokes `ForceSeatDI_Park`.
  - On any fault: immediately sends `pause=True`, publishes `fault_msg` to `ShmBus`, flushes
    `relay_stream.bin`, and exits without lowering.
"""
from __future__ import annotations

import ctypes as ct
import json
import math
import multiprocessing as mp
from pathlib import Path
import struct
import sys
import time
from typing import Any

import numpy as np

from uofc_hexa import vendor
from uofc_hexa.expt import relay, rt_os
from uofc_hexa.expt.fsm import S_FAULT
from uofc_hexa.expt.recorder import RELAY_REC_DTYPE, BinaryStreamWriter
from uofc_hexa.expt.shm_bus import ShmBus
from uofc_hexa.hexapod import level_move as lm
from uofc_hexa.hexapod import test_from_park as tfp

# First 9 doubles of Speedgoat state packet: magic, version, seq, t, state, trial, sp_sway, sp_surge, sp_heave
_PKT_SP_UNPACK = struct.Struct("<9d").unpack_from
_STALE_HOLD_S = relay.STALE_HOLD_S
_STALE_FAULT_S = relay.STALE_FAULT_S
_MAX_SLEW_MM_S = relay.MAX_SLEW_MM_S

WAKE_HEAVE_MM = 5.0       # gentle vertical heave (+5 mm up and back to 0) to wake all 6 actuators
WAKE_DURATION_S = 2.0     # total duration (1 s up + 1 s back, deterministic smoothstep, ~9.4 mm/s peak)


def unpause_motion_heave_mm(
    elapsed_s: float,
    duration_s: float = WAKE_DURATION_S,
    amplitude_mm: float = WAKE_HEAVE_MM,
) -> float:
    """Deterministic gentle heave-up-and-back smoothstep trajectory (mm) for `unpause_motion()`.

    Moves smoothly 0 -> +amplitude_mm over the first half and +amplitude_mm -> 0 over the second half,
    waking all 6 actuators simultaneously without horizontal sway/surge disturbance.
    """
    if duration_s <= 0.0 or elapsed_s <= 0.0 or elapsed_s >= duration_s:
        return 0.0
    half = 0.5 * duration_s
    if elapsed_s <= half:
        u = elapsed_s / half
        s = u * u * u * (10.0 - 15.0 * u + 6.0 * u * u)
    else:
        u = (elapsed_s - half) / half
        s = 1.0 - (u * u * u * (10.0 - 15.0 * u + 6.0 * u * u))
    return float(amplitude_mm) * s


class _MockLib:
    """Pure-Python stand-in for the ForceSeatDI ctypes CDLL used by MockDevice."""

    def __init__(self, dev: MockDevice):
        self._dev = dev

        # Plain functions (not bound methods) so ctypes-style `.restype` / `.argtypes` assignment works.
        def get_platform_info(_api, info_ptr):
            return dev._fill_platform_info(info_ptr._obj)

        def get_top_table_pos_phy(_api, pose_ptr):
            return dev._fill_pose(pose_ptr._obj)

        def get_actuators_pos_log(_api, act_ptr):
            return dev._fill_actuators(act_ptr._obj)

        def send_top_table_pos_phy(_api, cmd_ptr):
            return dev._handle_send(cmd_ptr._obj)

        def get_recent_error_code(_api):
            return dev._recent_error

        def park(_api, mode):
            return dev._handle_park(mode)

        def delete(_api):
            return None

        self.ForceSeatDI_GetPlatformInfo = get_platform_info
        self.ForceSeatDI_GetTopTablePosPhy = get_top_table_pos_phy
        self.ForceSeatDI_GetActuatorsPosLog = get_actuators_pos_log
        self.ForceSeatDI_SendTopTablePosPhy = send_top_table_pos_phy
        self.ForceSeatDI_GetRecentErrorCode = get_recent_error_code
        self.ForceSeatDI_Park = park
        self.ForceSeatDI_Delete = delete


class MockDevice:
    """Hardware-free ForceSeatDI Device stand-in compatible with level_move and test_from_park.

    Simulates smooth first-order pose tracking of `send()` commands, FullMatch axis-limit
    rejection, park/pause state bits, and optional injected readback errors or tilt faults.
    """

    def __init__(
        self,
        bound: float = tfp.LIFT_BOUND_MM,
        run_byte: int = 0,
        speed: int = 65535,
        accel_profile: int = 0,
        tau_s: float = 0.015,
        initial_pose: tuple[float, float, float] = (0.0, 0.0, tfp.LOWEST_HEAVE_MM),
        fail_reads_after: int | None = None,
        fail_read_code: int = 2,
        inject_tilt_deg: float = 0.0,
        inject_pause_after_sends: int | None = None,
    ):
        self.bound = float(bound)
        self.accel_profile = int(accel_profile)
        self.s = vendor.structs()
        self.run_byte = bytes([run_byte])
        self.speed = int(speed)
        self.read_failures = 0
        self.read_error = 0

        self.tau_s = float(tau_s)
        self.pose = np.array(initial_pose, dtype=float)
        self.target = self.pose.copy()
        self.rpy = np.array([math.radians(inject_tilt_deg), 0.0, 0.0], dtype=float)
        self.state = lm.STATE_REF_RUN_DONE | 0x20  # referenced + parked initially
        self._last_t = time.monotonic()
        self._recent_error = 0
        self._read_calls = 0
        self._fail_reads_after = fail_reads_after
        self._fail_read_code = int(fail_read_code)
        self._inject_pause_after_sends = inject_pause_after_sends

        self.sent_count = 0
        self.pause_count = 0
        self.park_count = 0
        self.closed = False

        self.lib = _MockLib(self)
        self.api = 1

    def _advance(self) -> None:
        now = time.monotonic()
        dt = max(0.0, now - self._last_t)
        self._last_t = now
        if self.state & (lm.STATE_PAUSED | lm.STATE_PARK_MASK):
            return
        if self.tau_s <= 0.0:
            self.pose = self.target.copy()
        else:
            alpha = 1.0 - math.exp(-dt / self.tau_s)
            self.pose = self.pose + alpha * (self.target - self.pose)

    def _fill_platform_info(self, info) -> bytes:
        self._advance()
        info.state = self.state
        info.moduleErrorCode = 0
        info.moduleErrorIndex = 0
        return b"\x01"

    def _fill_pose(self, pose) -> bytes:
        self._advance()
        self._read_calls += 1
        if self._fail_reads_after is not None and self._read_calls > self._fail_reads_after:
            self._recent_error = self._fail_read_code
            return b"\x00"
        pose.state = self.state
        pose.sway, pose.surge, pose.heave = map(float, self.pose)
        pose.roll, pose.pitch, pose.yaw = map(float, self.rpy)
        self._recent_error = 0
        return b"\x01"

    def _fill_actuators(self, act) -> bytes:
        self._advance()
        act.state = self.state
        for i in range(6):
            act.actualMotorPosition[i] = 32768
        return b"\x01"

    def _handle_send(self, cmd) -> bytes:
        xyz = np.array([cmd.sway, cmd.surge, cmd.heave], dtype=float)
        # Simulate FullMatch rejection outside tech-sheet axis limits
        for axis, (low, high) in tfp.AXIS_LIMITS_MM.items():
            val = xyz[lm.AXES[axis]]
            if not (low <= val <= high):
                self._recent_error = 100
                return b"\x00"

        is_paused = cmd.pause != self.run_byte
        if is_paused:
            self.state |= lm.STATE_PAUSED
            self.pause_count += 1
        else:
            self.state &= ~(lm.STATE_PAUSED | lm.STATE_PARK_MASK)
            self.target = xyz.copy()
            self._advance()
            self.sent_count += 1
            if (
                self._inject_pause_after_sends is not None
                and self.sent_count >= self._inject_pause_after_sends
            ):
                self.state |= lm.STATE_PAUSED
        self._recent_error = 0
        return b"\x01"

    def _handle_park(self, _mode) -> bytes:
        self.state = lm.STATE_REF_RUN_DONE | 0x20
        self.park_count += 1
        self._recent_error = 0
        return b"\x01"

    def call(self, name: str, *args) -> None:
        result = getattr(self.lib, "ForceSeatDI_" + name)(self.api, *args)
        if result != b"\x01":
            raise RuntimeError(f"{name} failed; SDK error {self._recent_error}")

    def send(self, xyz, pause: bool = False) -> None:
        xyz = np.asarray(xyz, dtype=float)
        if not np.all(np.isfinite(xyz)) or np.max(np.abs(xyz)) > self.bound:
            raise ValueError(f"Command exceeds ±{self.bound} mm bound")
        p = lm.sized(self.s.FSDI_TopTablePositionPhysical)
        p.sway, p.surge, p.heave = map(float, xyz)
        p.roll = p.pitch = p.yaw = 0.0
        p.pause = bytes([1 - self.run_byte[0]]) if pause else self.run_byte
        p.maxSpeed = self.speed
        p.strategy = 0
        p.accelerationProfile = self.accel_profile
        self.call("SendTopTablePosPhy", ct.byref(p))

    def close(self) -> None:
        self.api = None
        self.closed = True


def run_relay_worker(
    shm_name: str,
    ring_capacity: int,
    trials: list[dict[str, float]],
    library: str | None = None,
    ip: str | None = None,
    serial: str = "any",
    run_byte: int = 0,
    max_speed: int = 65535,
    accel_profile: str | int = "auto",
    lift_rate: float = 50.0,
    margin_mm: float = tfp.BOUND_MARGIN_MM,
    tilt_limit_deg: float = 1.0,
    rate_hz: float = 100.0,
    read_every: int = tfp.READ_EVERY,
    relay_bin_path: str | None = None,
    flush_rows: int = 100,
    mock_device: bool = False,
    mock_kwargs: dict[str, Any] | None = None,
    lift_hold_s: float = 2.0,
    rt_info_path: str | None = None,
    disable_gc: bool = True,
) -> None:
    """Target function for the isolated hexapod relay process (safe under 'spawn')."""
    bus = ShmBus.attach(shm_name, ring_capacity=ring_capacity)
    writer: BinaryStreamWriter | None = None
    device: lm.Device | MockDevice | None = None

    clock0 = time.perf_counter()
    t_fn = lambda: time.perf_counter() - clock0

    command = np.zeros(3, dtype=float)
    actual = np.full(3, np.nan, dtype=float)
    rpy = np.full(3, np.nan, dtype=float)
    dev_state = 0
    read_err = 0
    has_pose = 0
    stalls = 0
    max_dt_ms = 0.0
    measured_rate_hz = 0.0
    fault_msg: str | None = None
    blind_msg: str | None = None
    sg_t = float("nan")
    sg_seq = float("nan")
    lifted = False
    streaming = False
    target_park = np.array([0.0, 0.0, tfp.LOWEST_HEAVE_MM], dtype=float)

    def _publish(ready_flag: int, alive_flag: int = 1) -> None:
        read_fails = 0 if device is None else int(device.read_failures)
        bus.write_relay(
            relay_t=t_fn(),
            sg_t=sg_t,
            sg_seq=sg_seq,
            cmd_xyz=command,
            act_xyz=actual,
            act_rpy=rpy,
            dev_state=dev_state,
            read_err=read_err,
            ready=ready_flag,
            has_pose=has_pose,
            stalls=stalls,
            rate_hz=measured_rate_hz,
            max_dt_ms=max_dt_ms,
            read_failures=read_fails,
            fault_msg=fault_msg,
            blind_msg=blind_msg,
            relay_alive=alive_flag,
        )

    try:
        with rt_os.RealtimeContext("relay", disable_gc=disable_gc) as rt_info:
            if rt_info_path is not None:
                p = Path(rt_info_path)
                p.parent.mkdir(parents=True, exist_ok=True)
                p.write_text(json.dumps(rt_info, indent=2) + "\n", encoding="utf-8")

            waypoints = relay.protocol_waypoints(trials)
            too_close = tfp.check_axis_limits(waypoints)
            if too_close:
                raise ValueError("protocol targets too close to the platform's limits: " + "; ".join(too_close))
            bound = float(max(np.max(np.abs(w)) for _, w in waypoints) + margin_mm)

            if relay_bin_path is not None:
                writer = BinaryStreamWriter(relay_bin_path, RELAY_REC_DTYPE, flush_rows=flush_rows)

            accel_code = lm.ACCEL_PROFILES[accel_profile] if isinstance(accel_profile, str) else int(accel_profile)
            if mock_device:
                mk = dict(mock_kwargs or {})
                device = MockDevice(
                    bound=tfp.LIFT_BOUND_MM,
                    run_byte=run_byte,
                    speed=max_speed,
                    accel_profile=accel_code,
                    **mk,
                )
            else:
                if not library:
                    raise ValueError("ForceSeatDI library path is required when mock_device=False")
                device = lm.Device(library, ip, serial, run_byte, max_speed, accel_code, tfp.LIFT_BOUND_MM)

            _publish(ready_flag=0, alive_flag=1)

            # Prepare: lenient read, paused FullMatch precheck, lift to home
            parked, init_rpy, _, st = tfp.lenient_read(device, tilt_limit_deg=tilt_limit_deg)
            actual = parked.copy()
            rpy = init_rpy.copy()
            dev_state = int(st)
            has_pose = 1
            _publish(ready_flag=0, alive_flag=1)

            print(f"Hexapod start: pose {np.round(parked, 2)} mm, {lm.format_state(dev_state)}")
            tfp.check_liftable(dev_state)
            parked[2] = max(parked[2], tfp.LOWEST_HEAVE_MM)

            device.bound = bound
            rejected = tfp.precheck_path(device, waypoints)
            device.bound = tfp.LIFT_BOUND_MM
            if rejected:
                raise RuntimeError(
                    f"{len(rejected)} protocol poses unreachable, nothing moved. First: "
                    + "; ".join(f"{n} at {p}" for n, p in rejected[:3])
                )
            print(f"Hexapod path check: all {len(waypoints)} targets reachable; bound ±{bound:g} mm")

            log: list = []
            states: list = []
            tfp.stream(device, parked, np.zeros(3), lift_rate, "lift", t_fn, log, states, hold=lift_hold_s)
            device.bound = bound
            command = np.zeros(3, dtype=float)
            lifted = True

            # Refresh pose immediately after lift before announcing ready
            xyz0, r0, st0, err0 = tfp.soft_read(device, tilt_limit_deg)
            if st0 is not None:
                dev_state = int(st0)
            if xyz0 is not None:
                actual, rpy, has_pose = xyz0, r0, 1
            read_err = int(err0)

            # Streaming loop at rate_hz
            dt_nom = 1.0 / max(1.0, float(rate_hz))
            read_step = max(1, int(read_every))
            begin = previous = time.perf_counter()
            init_snap = bus.read_state(unpack_state=False)
            last_count = 0 if init_snap is None else init_snap["received"]
            last_new = begin
            dead_since: float | None = None
            rate_count = 0
            rate_t = begin

            streaming = True
            _publish(ready_flag=1, alive_flag=1)

            wake_dur = 0.4 if mock_device else WAKE_DURATION_S
            wake_running = False
            wake_t0 = 0.0
            wake_cur_req = int(bus.wake_ack)
            bus.wake_active = False

            k = 0
            while not bus.relay_stop:
                k += 1
                rt_os.precise_sleep_until(begin + k * dt_nom, spin_s=0.0008, clock=time.perf_counter)
                now = time.perf_counter()
                gap = now - previous
                gap_ms = gap * 1000.0
                if gap_ms > max_dt_ms:
                    max_dt_ms = gap_ms
                if gap > tfp.STALL_ABORT_S:
                    raise RuntimeError(f"relay loop stalled {gap_ms:.0f} ms")
                if gap > lm.DEADLINE_S:
                    stalls += 1
                    print(f"relay: loop stalled {gap_ms:.0f} ms; command held, continuing", file=sys.stderr)
                dt, previous = min(gap, 2.0 * dt_nom), now

                if k % read_step == 0:
                    xyz, r, st, err = tfp.soft_read(device, tilt_limit_deg)
                    if st is not None:
                        dev_state = int(st)
                        if dev_state & (lm.STATE_PAUSED | lm.STATE_PARK_MASK):
                            raise RuntimeError(f"hexapod paused or parked during the run; {lm.format_state(dev_state)}")
                    if xyz is None:
                        if err != device.read_error:
                            print(
                                f"relay: platform readback failed (SDK error {err}); streaming on "
                                "unmonitored (pose, tilt and 3D view frozen)",
                                file=sys.stderr,
                            )
                            device.read_error = err
                        dead_since = dead_since or now
                        if now - dead_since > tfp.READ_DEAD_S and not blind_msg:
                            blind_msg = f"platform readback dead {tfp.READ_DEAD_S:g} s (SDK error {err})"
                            print(f"relay: {blind_msg}; stopping after the current trial", file=sys.stderr)
                    else:
                        actual, rpy, dead_since, has_pose = xyz, r, None, 1
                        if np.max(np.abs(actual)) > bound:
                            raise RuntimeError(f"reported pose {np.round(actual, 2)} outside ±{bound:g} mm")
                    read_err = int(err)

                st_raw = bus.read_state_raw()
                if st_raw is not None:
                    raw_pkt, meta = st_raw
                    recv_count = meta[1]
                else:
                    raw_pkt, recv_count = None, 0

                if recv_count != last_count:
                    last_count, last_new = recv_count, now
                age = now - last_new
                if age > _STALE_FAULT_S:
                    raise RuntimeError(f"no state packets for {age:.2f} s")

                if raw_pkt is not None and recv_count > 0:
                    _, _, sg_seq, sg_t, sg_state_f, _, sp0, sp1, sp2 = _PKT_SP_UNPACK(raw_pkt, 0)
                    sg_state_i = int(sg_state_f)
                    if sg_state_i == S_FAULT:
                        raise RuntimeError("Speedgoat FAULT (host link lost)")
                    sp = np.array([sp0, sp1, sp2], dtype=float)
                else:
                    sg_seq = float("nan")
                    sg_t = float("nan")
                    sg_state_f = float("nan")
                    sp = command.copy()

                if not np.all(np.isfinite(sp)) or np.max(np.abs(sp)) > bound:
                    raise RuntimeError(f"Speedgoat setpoint {np.round(sp, 2)} outside ±{bound:g} mm")

                # Handle optional gentle wake heave (`unpause_motion()`) requested before Start / Resume
                req_tok = bus.wake_req
                if not wake_running and req_tok != wake_cur_req:
                    wake_running = True
                    wake_t0 = now
                    wake_cur_req = req_tok
                    bus.wake_active = True
                    print(f"relay: running unpause_motion() wake heave (+{WAKE_HEAVE_MM:g} mm, {wake_dur:g} s)")
                if wake_running:
                    el_w = now - wake_t0
                    if el_w >= wake_dur:
                        wake_running = False
                        bus.wake_active = False
                        bus.wake_ack = wake_cur_req
                        print("relay: unpause_motion() wake heave complete")
                    else:
                        heave_off = unpause_motion_heave_mm(el_w, wake_dur, WAKE_HEAVE_MM)
                        sp = sp.copy()
                        sp[2] = float(np.clip(sp[2] + heave_off, -bound, bound))

                if age <= _STALE_HOLD_S:
                    step = _MAX_SLEW_MM_S * dt
                    command = command + np.clip(sp - command, -step, step)

                device.send(command)

                rate_count += 1
                elapsed = now - rate_t
                if elapsed >= 0.5:
                    measured_rate_hz = rate_count / elapsed
                    rate_count = 0
                    rate_t = now

                rel_t = now - clock0
                if writer is not None:
                    writer.write_row(
                        sg_seq,
                        rel_t,
                        sg_t,
                        sg_state_f,
                        sp[0],
                        sp[1],
                        sp[2],
                        command[0],
                        command[1],
                        command[2],
                        actual[0],
                        actual[1],
                        actual[2],
                        rpy[0],
                        rpy[1],
                        rpy[2],
                        float(dev_state),
                        float(read_err),
                    )
                _publish(ready_flag=1, alive_flag=1)

            streaming = False
            _publish(ready_flag=0, alive_flag=1)

            # Clean shutdown: lower smoothly to park height and invoke ForceSeatDI_Park
            device.bound = tfp.LIFT_BOUND_MM
            tfp.stream(device, command, target_park, lift_rate, "lower", t_fn, log, states, hold=lift_hold_s)
            device.send(target_park, pause=True)
            park_fn = device.lib.ForceSeatDI_Park
            park_fn.restype, park_fn.argtypes = ct.c_char, [ct.c_void_p, ct.c_uint8]
            ok = park_fn(device.api, 0)  # FSDI_ParkMode_Normal
            print(f"Hexapod park request: {'ok' if ok == b'\x01' else 'FAILED'}")

    except BaseException as error:
        fault_msg = str(error)
        print(f"RELAY FAULT: {error}; pausing the hexapod", file=sys.stderr)
        if device is not None and (streaming or lifted):
            try:
                device.send(command, pause=True)
            except Exception as exc:
                print(f"Pause request failed: {exc} (use the E-stop)", file=sys.stderr)
        try:
            _publish(ready_flag=0, alive_flag=0)
        except Exception:
            pass
    finally:
        try:
            _publish(ready_flag=0, alive_flag=0)
        except Exception:
            pass
        if writer is not None:
            writer.close()
        if device is not None:
            try:
                device.close()
            except Exception:
                pass
        bus.close()


def start_relay_worker(
    bus: ShmBus,
    trials: list[dict[str, float]],
    *,
    library: str | None = None,
    ip: str | None = None,
    serial: str = "any",
    run_byte: int = 0,
    max_speed: int = 65535,
    accel_profile: str | int = "auto",
    lift_rate: float = 50.0,
    margin_mm: float = tfp.BOUND_MARGIN_MM,
    tilt_limit_deg: float = 1.0,
    rate_hz: float = 100.0,
    read_every: int = tfp.READ_EVERY,
    relay_bin_path: str | Path | None = None,
    flush_rows: int = 100,
    mock_device: bool = False,
    mock_kwargs: dict[str, Any] | None = None,
    lift_hold_s: float = 2.0,
    rt_info_path: str | Path | None = None,
    disable_gc: bool = True,
) -> mp.Process:
    """Spawn the isolated relay worker process using the cross-platform 'spawn' context."""
    ctx = mp.get_context("spawn")
    proc = ctx.Process(
        target=run_relay_worker,
        name="hexapod-relay-worker",
        kwargs={
            "shm_name": bus.name,
            "ring_capacity": bus.ring_capacity,
            "trials": trials,
            "library": library,
            "ip": ip,
            "serial": serial,
            "run_byte": int(run_byte),
            "max_speed": int(max_speed),
            "accel_profile": accel_profile,
            "lift_rate": float(lift_rate),
            "margin_mm": float(margin_mm),
            "tilt_limit_deg": float(tilt_limit_deg),
            "rate_hz": float(rate_hz),
            "read_every": int(read_every),
            "relay_bin_path": None if relay_bin_path is None else str(relay_bin_path),
            "flush_rows": int(flush_rows),
            "mock_device": bool(mock_device),
            "mock_kwargs": mock_kwargs,
            "lift_hold_s": float(lift_hold_s),
            "rt_info_path": None if rt_info_path is None else str(rt_info_path),
            "disable_gc": bool(disable_gc),
        },
    )
    proc.start()
    return proc


def stop_relay_worker(bus: ShmBus, proc: mp.Process, join_timeout_s: float = 30.0) -> None:
    """Signal the relay worker to lower & park cleanly, then wait for exit."""
    bus.relay_stop = True
    proc.join(timeout=join_timeout_s)
    if proc.is_alive():
        proc.terminate()
        proc.join(timeout=2.0)
