"""Run an experiment on the Speedgoat from the host: send the protocol, start it, live-plot, record.

Multi-process OS-agnostic realtime architecture (Linux, Windows, macOS):
  1. IO worker process (io_worker.py): isolated OS process with no GUI/GIL contention.
     Receives the 1 kHz Speedgoat state stream (8 MB UDP buffer), streams raw records straight
     to a crash-safe binary file (state_stream.bin), updates a lock-free SharedMemory ring
     buffer (ShmBus), and runs the 100 Hz command/heartbeat sender.
  2. Hexapod relay process (relay_worker.py, when --hexapod or --mock-hexapod is set):
     isolated OS process owning ForceSeatDI. Prechecks all targets (paused), lifts to home,
     streams setpoints read lock-free from ShmBus, logs to relay_stream.bin, and lowers/parks
     cleanly at exit.
  3. UI / Live Plot / 3D Viewer process (main process): reads snapshots from ShmBus at ~20 Hz.
     Matplotlib redraws or browser 3D updates can never stall the 1 kHz logger or the hexapod
     relay.

At shutdown, the crash-safe binary streams are exported to a time-aligned 1 kHz .npz bundle
(and optional .csv via --export-csv) with a full packet-integrity report.

Run: uv run hexapod-expt-run --protocol demo_surge.json
     uv run hexapod-expt-run --hexapod --protocol experiments/demo_fast.json
     uv run hexapod-expt-run --hexapod --protocol predictability_2x2.json --trials 1-5
     uv run hexapod-expt-emulator & uv run hexapod-expt-run --target 127.0.0.1 --mock-hexapod --auto-start
"""
from __future__ import annotations

import argparse
from datetime import datetime
import json
from pathlib import Path
import subprocess
import sys
import time

from uofc_hexa import vendor
from uofc_hexa.expt import command, io_worker, packet, protocol, recorder, relay_worker
from uofc_hexa.expt.fsm import S_DONE, S_FAULT, S_IDLE
from uofc_hexa.expt.live_view import animate, build_figure, start_scene, stop_scene, update
from uofc_hexa.expt.shm_bus import ShmBus, ShmCommanderView, ShmPoseView, ShmReceiverView
from uofc_hexa.hexapod import level_move as lm
from uofc_hexa.hexapod import test_from_park as tfp

SPEEDGOAT_DIR = Path(__file__).resolve().parents[2] / "speedgoat"
_TERMINAL_STATES = (S_IDLE, S_DONE, S_FAULT)


class Session:
    """Host-side steps, polled from the plot timer (or the headless loop)."""

    def __init__(self, rx, cmd, trials, auto_start, exit_when_done, relay=None):
        self.rx, self.cmd, self.trials, self.relay = rx, cmd, trials, relay
        self.expected = command.table_sum(trials)
        self.auto_start, self.exit_when_done = auto_start, exit_when_done
        self.started = self.finished = False
        self.done_at = None
        self.status = "waiting for the Speedgoat"

    def loaded(self, s):
        return (int(s.n_trials) == len(self.trials) and int(s.n_loaded) == len(self.trials)
                and int(s.n_rejected) == 0 and command.sums_match(s.table_sum, self.expected))

    def start(self):
        s = self.rx.last
        relay_ok = self.relay is None or (self.relay.ready and not self.relay.fault and not self.relay.blind)
        if s is not None and self.loaded(s) and int(s.state) in (S_IDLE, S_DONE) and relay_ok:
            self.cmd.start_flag, self.started, self.done_at = True, True, None
            print("Start sent")

    def stop(self):
        if self.cmd.start_flag:
            self.cmd.start_flag = False
            print("Stop sent: the Speedgoat finishes the current trial's return, then idles")

    def poll(self):
        s = self.rx.last
        if s is None:
            self.status = (f"no state packets on UDP {self.rx.sock.getsockname()[1]}"
                           + (f" ({self.rx.bad} bad: old model version?)" if self.rx.bad else ""))
            return
        st = int(s.state)
        if self.relay is not None and self.relay.fault:
            self.cmd.start_flag = False
            self.status = f"HEXAPOD RELAY FAULT, platform paused: {self.relay.fault}"
        elif self.relay is not None and self.relay.blind:
            self.cmd.start_flag = False  # Speedgoat finishes this trial's return, then idles
            self.status = f"{self.relay.blind}: stopped after this trial; close the window to lower and park"
        elif self.relay is not None and not self.relay.ready:
            self.status = "hexapod preparing (path check / lifting to home)..."
        elif int(s.n_rejected):
            self.status = f"Speedgoat REJECTED {int(s.n_rejected)} rows (limits): fix the protocol"
        elif not self.loaded(s):
            self.status = f"loading table {int(s.n_loaded)}/{len(self.trials)}"
        elif st == S_FAULT:
            self.cmd.start_flag = False
            self.status = "FAULT (host link lost): stop and restart the app on the Speedgoat"
        elif not self.started:
            if self.auto_start:
                self.start()
            self.status = "table loaded: press Start"
        elif st == S_DONE or (st == S_IDLE and not self.cmd.start_flag):
            self.cmd.start_flag = False
            self.done_at = self.done_at or time.perf_counter()
            if self.status not in ("done", "stopped"):
                self.status = "done" if st == S_DONE else "stopped"
            if self.exit_when_done and time.perf_counter() - self.done_at > 2.0:
                self.finished = True
        else:
            self.status = "running"


def start_target(matlab):
    """Load and start expt_rt on the Speedgoat via MATLAB in batch mode (MATLAB exits, the app runs on)."""
    cmd = [matlab, "-batch", f"cd('{SPEEDGOAT_DIR.as_posix()}'); start_expt_rt"]
    print("Starting the Speedgoat app: " + " ".join(cmd))
    r = subprocess.run(cmd)
    if r.returncode:
        raise SystemExit(f"MATLAB exited with {r.returncode}; start expt_rt by hand (start_expt_rt.m)")


def _wait_speedgoat_idle(bus: ShmBus, io_proc, timeout_s: float = 20.0) -> None:
    """Force Start = 0 and wait for the Speedgoat to finish returning home while 1 kHz RX stays active."""
    bus.start_flag = False
    bus.cmd_stop = True
    t0 = time.perf_counter()
    while io_proc.is_alive():
        snap = bus.read_state(unpack_state=True)
        st = None if snap is None else snap["state"]
        if st is None or int(st.state) in _TERMINAL_STATES:
            break
        if time.perf_counter() - t0 > timeout_s:
            print("Speedgoat still not idle; proceeding with shutdown (it will FAULT and hold)")
            break
        time.sleep(0.05)


def _read_rt_info(io_rt_path: Path, relay_rt_path: Path | None) -> dict:
    info: dict = {}
    if io_rt_path.exists():
        try:
            info["io_worker"] = json.loads(io_rt_path.read_text(encoding="utf-8"))
        except Exception:
            pass
    if relay_rt_path is not None and relay_rt_path.exists():
        try:
            info["relay_worker"] = json.loads(relay_rt_path.read_text(encoding="utf-8"))
        except Exception:
            pass
    return info


def parse_trial_selection(text: str, n_trials: int) -> list[int]:
    """Parse "1-5,12,20-22" into sorted, de-duplicated 1-based trial numbers within 1..n_trials."""
    picked = set()
    for part in text.split(","):
        part = part.strip()
        if not part:
            continue
        lo, sep, hi = part.partition("-")
        try:
            a = int(lo)
            b = int(hi) if sep else a
        except ValueError:
            raise ValueError(f"bad trial range {part!r}: use numbers like 1-5,12") from None
        if a > b:
            raise ValueError(f"bad trial range {part!r}: start is after end")
        if a < 1 or b > n_trials:
            raise ValueError(f"trial range {part!r} is outside 1-{n_trials}")
        picked.update(range(a, b + 1))
    if not picked:
        raise ValueError("no trials selected")
    return sorted(picked)


def main():
    default_read_every = 1 if sys.platform.startswith("linux") else tfp.READ_EVERY
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--protocol", default="experiments/demo_surge.json",
                        help="protocol JSON path (also searches <Documents>/hexapod automatically)")
    parser.add_argument("--trials", metavar="LIST",
                        help="run only these trials, 1-based in protocol order, e.g. 1-5 or 1-3,21,41-42 "
                             "(default: all); the Speedgoat numbers them 1..N, the bundle maps them back")
    parser.add_argument("--target", default="192.168.7.5", help="Speedgoat IP (127.0.0.1 for the emulator)")
    parser.add_argument("--cmd-port", type=int, default=command.DEFAULT_PORT)
    parser.add_argument("--port", type=int, default=packet.DEFAULT_PORT, help="state stream from the Speedgoat")
    parser.add_argument("--rate", type=float, default=100.0, help="command packets per second")
    parser.add_argument("--start-target", action="store_true", help="run MATLAB first to load and start expt_rt")
    parser.add_argument("--matlab", default="matlab", help="MATLAB executable for --start-target")
    parser.add_argument("--auto-start", action="store_true", help="start as soon as the table is loaded")
    parser.add_argument("--exit-when-done", action="store_true")
    parser.add_argument("--window", type=float, default=20.0, help="seconds of history in the time plots")
    parser.add_argument("--headless", metavar="PNG", help="no window: run, then save the last frame here")
    parser.add_argument("--no-plot", action="store_true", help="no matplotlib window or PNG (terminal-only runner)")
    parser.add_argument("--timeout", type=float, default=600.0, help="headless/no-plot: give up after this many s")
    parser.add_argument("--out", default=str(protocol.default_data_dir() / "expt"),
                        help="where the recorded session bundle is saved (default: %(default)s)")
    parser.add_argument("--export-csv", action="store_true", help="also export a flat 1 kHz aligned CSV on exit")
    parser.add_argument("--scene", action=argparse.BooleanOptionalAction, default=None,
                        help="three.js 3D scene in the browser (default: on with --hexapod unless headless/no-plot)")
    hexa = parser.add_argument_group("hexapod relay (off unless --hexapod or --mock-hexapod)")
    hexa.add_argument("--hexapod", action="store_true", help="lift, relay the setpoint to the platform, park")
    hexa.add_argument("--mock-hexapod", action="store_true",
                      help="run the isolated relay process against an in-process mock platform (no hardware)")
    hexa.add_argument("--library", default=vendor.default_library(),
                      help=f"ForceSeatDI native library (default: ${vendor.LIBRARY_ENV})")
    transport = hexa.add_mutually_exclusive_group()
    transport.add_argument("--serial", default="any",
                           help="USB controller S/N (default: any attached; the lab PC has the PS-6TL-350)")
    transport.add_argument("--ip", help="controller IP address, for a controller on Ethernet")
    hexa.add_argument("--run-byte", type=int, choices=[0, 1], default=0,
                      help="pause-field value meaning RUN (0: verified on the PS-6TL-350, 2026-10-20)")
    hexa.add_argument("--max-speed", type=int, default=65535,
                      help="FSDI maxSpeed, logical units, NOT mm/s (default: no controller cap)")
    hexa.add_argument("--tilt-limit", type=float, default=1.0,
                      help="pause if reported roll/pitch/yaw exceeds this during the run, deg")
    hexa.add_argument("--lift-rate", type=float, default=50.0, help="lift/lower peak speed, mm/s (165 mm: ~6 s at 50)")
    hexa.add_argument("--accel-profile", choices=list(lm.ACCEL_PROFILES), default="auto",
                      help="FSDI accelerationProfile: shape of the controller's start/stop ramps")
    hexa.add_argument("--relay-rate", type=float, default=100.0, help="relay setpoint send rate, Hz (default: 100)")
    hexa.add_argument("--read-every", type=int, default=default_read_every,
                      help=f"poll SDK pose every N relay cycles (default: {default_read_every} on {sys.platform})")
    args = parser.parse_args()

    use_relay = bool(args.hexapod or args.mock_hexapod)
    if args.hexapod and not args.mock_hexapod and not args.library:
        parser.error(f"--hexapod needs --library (or ${vendor.LIBRARY_ENV})")

    proto_path = protocol.resolve_protocol_path(args.protocol)
    name, trials, spec = protocol.load_full(proto_path)
    if args.trials:
        try:
            picked = parse_trial_selection(args.trials, len(trials))
        except ValueError as error:
            parser.error(f"--trials: {error}")
        n_protocol = len(trials)
        trials = [trials[k - 1] for k in picked]
        # The bundle's protocol is what actually ran: its trials[i] is recorded trial i+1.
        spec = dict(spec)
        spec["trials"] = [spec["trials"][k - 1] for k in picked]
        spec["trial_selection"] = {"arg": args.trials, "n_protocol_trials": n_protocol,
                                   "protocol_trial_numbers": picked}
        print(f"--trials {args.trials}: running {len(picked)} of {n_protocol} protocol trials "
              f"(recorded as trials 1-{len(picked)})")
    print(f"{name} ({proto_path}): {len(trials)} trials -> Speedgoat {args.target}:{args.cmd_port}, "
          f"state on UDP {args.port}, checksum {command.table_sum(trials):.6g}")
    if args.start_target:
        start_target(args.matlab)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir = Path(args.out)
    raw_dir = out_dir / f"{name}_{stamp}_raw"
    raw_dir.mkdir(parents=True, exist_ok=True)
    state_bin = raw_dir / "state_stream.bin"
    relay_bin = (raw_dir / "relay_stream.bin") if use_relay else None
    io_rt_json = raw_dir / "io_rt.json"
    relay_rt_json = (raw_dir / "relay_rt.json") if use_relay else None
    out_npz = out_dir / f"{name}_{stamp}.npz"

    bus = ShmBus.create(window_s=args.window)
    rx = ShmReceiverView(bus, args.port)
    cmd = ShmCommanderView(bus)
    relay_view = ShmPoseView(bus) if use_relay else None
    io_proc = relay_proc = scene = None
    headless_mode = bool(args.headless or args.no_plot)

    try:
        io_proc = io_worker.start_io_worker(
            bus,
            rx_port=args.port,
            target_ip=args.target,
            cmd_port=args.cmd_port,
            trials=trials,
            cmd_rate_hz=args.rate,
            state_bin_path=state_bin,
            rt_info_path=io_rt_json,
        )

        if use_relay:
            print(f"Waiting for Speedgoat state stream on UDP {args.port} before preparing hexapod...")
            t0 = time.perf_counter()
            while rx.last is None:
                if not io_proc.is_alive():
                    raise SystemExit("IO worker exited unexpectedly before receiving Speedgoat packets")
                if time.perf_counter() - t0 > 30.0:
                    raise SystemExit(f"No state packets on UDP {args.port} after 30 s; hexapod not touched")
                time.sleep(0.05)

            relay_proc = relay_worker.start_relay_worker(
                bus,
                trials,
                library=args.library,
                ip=args.ip,
                serial=args.serial,
                run_byte=args.run_byte,
                max_speed=args.max_speed,
                accel_profile=args.accel_profile,
                lift_rate=args.lift_rate,
                tilt_limit_deg=args.tilt_limit,
                rate_hz=args.relay_rate,
                read_every=max(1, args.read_every),
                relay_bin_path=relay_bin,
                mock_device=bool(args.mock_hexapod),
                lift_hold_s=0.2 if args.mock_hexapod else 2.0,
                rt_info_path=relay_rt_json,
            )
            print("Hexapod relay process started: running path precheck and lift to home...")
            t_prep = time.perf_counter()
            while not relay_view.ready:
                if relay_view.fault:
                    raise SystemExit(f"Hexapod prepare failed: {relay_view.fault}")
                if not relay_proc.is_alive():
                    raise SystemExit("Hexapod relay process exited during prepare")
                if time.perf_counter() - t_prep > 90.0:
                    raise SystemExit("Hexapod prepare timed out after 90 s")
                time.sleep(0.05)
            print("Hexapod ready at home (isolated relay process streaming)")

        want_scene = (use_relay and not headless_mode) if args.scene is None else bool(args.scene)
        scene = start_scene(rx, relay_view) if want_scene else None
        session = Session(
            rx,
            cmd,
            trials,
            args.auto_start or headless_mode,
            args.exit_when_done or headless_mode,
            relay=relay_view,
        )
        last_status = None

        def tick():
            nonlocal last_status
            session.poll()
            if session.status != last_status:
                print(f"[{datetime.now():%H:%M:%S}] {session.status}")
                last_status = session.status

        if args.no_plot:
            t0 = time.perf_counter()
            while not session.finished and time.perf_counter() - t0 < args.timeout:
                tick()
                time.sleep(0.05)
        else:
            import matplotlib
            if args.headless:
                matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            fig, ax, lines, circles, title = build_figure()
            if args.headless:
                t0 = time.perf_counter()
                while not session.finished and time.perf_counter() - t0 < args.timeout:
                    tick()
                    time.sleep(0.05)
                update(rx, fig, ax, lines, circles, title, args.window, status=session.status)
                fig.savefig(args.headless, dpi=90)
                print(f"Saved {args.headless}")
            else:
                from matplotlib.widgets import Button
                b_start = Button(fig.add_axes([0.02, 0.02, 0.08, 0.045]), "Start", color="#d5f5e3")
                b_stop = Button(fig.add_axes([0.11, 0.02, 0.08, 0.045]), "Stop", color="#fadbd8")
                b_start.on_clicked(lambda _: session.start())
                b_stop.on_clicked(lambda _: session.stop())

                def frame():
                    tick()
                    full = update(rx, fig, ax, lines, circles, title, args.window, status=session.status)
                    if session.finished:
                        timer.stop()
                        plt.close(fig)
                        return False
                    return full

                timer = animate(fig, lines, circles, title, frame)
                plt.show()
                timer.stop()
    except KeyboardInterrupt:
        pass
    finally:
        print("Shutting down: Start = 0, waiting for the Speedgoat to idle")
        stop_scene(scene)
        if io_proc is not None:
            _wait_speedgoat_idle(bus, io_proc)
        read_failures = 0
        relay_fault = None
        if relay_proc is not None:
            print("Lowering and parking the hexapod (relay process)")
            relay_worker.stop_relay_worker(bus, relay_proc)
            if relay_view is not None:
                read_failures = relay_view.read_failures
                relay_fault = relay_view.fault
        if io_proc is not None:
            io_worker.stop_io_worker(bus, io_proc)

        if relay_fault:
            (raw_dir / "relay_fault.txt").write_text(relay_fault + "\n", encoding="utf-8")
        if state_bin.exists():
            try:
                rt_info = _read_rt_info(io_rt_json, relay_rt_json)
                if relay_fault:
                    rt_info["relay_fault"] = relay_fault
                stats = recorder.export_session(
                    state_bin=state_bin,
                    out_npz=out_npz,
                    name=name,
                    relay_bin=relay_bin if (relay_bin is not None and relay_bin.exists()) else None,
                    protocol_spec=spec,
                    rt_info=rt_info,
                    export_csv=bool(args.export_csv),
                )
                print(f"Saved session bundle to {out_npz}")
                print(recorder.format_integrity_report(stats))
            except Exception as error:
                print(f"Export failed ({error}); raw binary streams preserved in {raw_dir} "
                      f"(recover with: uv run hexapod-expt-export {raw_dir})", file=sys.stderr)
        bus.close()
        bus.unlink()

        if args.hexapod and not args.mock_hexapod and (read_failures > 0 or (relay_fault and "SDK error 2" in relay_fault)):
            print(f"{read_failures} pose reads failed (fault={relay_fault}): resetting the controller's USB link")
            vendor.reset_platform_usb()


if __name__ == "__main__":
    main()
