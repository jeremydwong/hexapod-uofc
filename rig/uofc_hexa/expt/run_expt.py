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
  3. UI / Live Dashboard process (main process): serves the unified single-window 2D + 3D +
     Controls web dashboard (`--ui web`, default) or the legacy Matplotlib + 3D view
     (`--ui matplotlib`), reading snapshots from ShmBus at ~20–30 Hz. UI redraws can never stall
     the 1 kHz logger or the hexapod relay.

At shutdown, the crash-safe binary streams are exported to a time-aligned 1 kHz .npz bundle
(and optional .csv via --export-csv) with a full packet-integrity report.

Run: uv run hexapod-expt-run --protocol demo_surge.json
     uv run hexapod-expt-run --hexapod --protocol experiments/demo_fast.json
     uv run hexapod-expt-run --hexapod --protocol predictability_2x2.json --trials 1-5
     uv run hexapod-expt-run --ui matplotlib --protocol demo_surge.json
     uv run hexapod-expt-emulator & uv run hexapod-expt-run --target 127.0.0.1 --mock-hexapod --auto-start
"""
from __future__ import annotations

import argparse
from contextlib import nullcontext
from datetime import datetime, timezone
import json
import math
import multiprocessing as mp
from pathlib import Path
import queue
import shutil
import subprocess
import sys
import threading
import time
import traceback
from typing import Any

from uofc_hexa import vendor
from uofc_hexa.expt import audio, command, dashboard, io_worker, packet, protocol, recorder, relay_worker, scope
from uofc_hexa.expt.fsm import S_DONE, S_FAULT, S_HOMED, S_IDLE, S_MOVETGT, S_RETURN, S_WAIT_COP
from uofc_hexa.expt.live_view import (
    animate,
    attach_control_bar,
    build_figure,
    focus_window,
    position_window_left_half,
    start_scene,
    stop_scene,
    update,
)
from uofc_hexa.expt.shm_bus import ShmBus, ShmCommanderView, ShmPoseView, ShmReceiverView
from uofc_hexa.hexapod import level_move as lm
from uofc_hexa.hexapod import test_from_park as tfp

SPEEDGOAT_DIR = Path(__file__).resolve().parents[2] / "speedgoat"
_TERMINAL_STATES = (S_IDLE, S_DONE, S_FAULT)
_ACTIVE_TTL_STATES = (S_HOMED, S_MOVETGT, S_WAIT_COP, S_RETURN)


class _TeeStream:
    """Duplicate writes to the original console stream AND a line-flushed crash-safe log file."""

    def __init__(self, orig, log_file, lock: threading.Lock):
        self._orig = orig
        self._log_file = log_file
        self._lock = lock

    def write(self, data: str) -> int:
        with self._lock:
            n = 0
            try:
                n = self._orig.write(data)
            except Exception:
                pass
            try:
                if not self._log_file.closed:
                    self._log_file.write(data)
                    if "\n" in data:
                        self._log_file.flush()
            except Exception:
                pass
            return n

    def flush(self) -> None:
        with self._lock:
            try:
                self._orig.flush()
            except Exception:
                pass
            try:
                if not self._log_file.closed:
                    self._log_file.flush()
            except Exception:
                pass

    def isatty(self) -> bool:
        try:
            return bool(self._orig.isatty())
        except Exception:
            return False

    def __getattr__(self, name: str):
        return getattr(self._orig, name)


class _SessionLogTee:
    """Context manager duplicating stdout/stderr (and unhandled tracebacks) to a session .log file."""

    def __init__(self, log_path: Path):
        self.log_path = Path(log_path)
        self._orig_stdout = None
        self._orig_stderr = None
        self._orig_excepthook = None
        self._fh = None
        self._lock = threading.Lock()

    def __enter__(self) -> _SessionLogTee:
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        self._fh = self.log_path.open("a", encoding="utf-8", buffering=1)
        self._fh.write(f"=== hexapod-expt-run log started {datetime.now(timezone.utc).isoformat()} ===\n")
        self._fh.flush()
        self._orig_stdout = sys.stdout
        self._orig_stderr = sys.stderr
        self._orig_excepthook = sys.excepthook
        sys.stdout = _TeeStream(self._orig_stdout, self._fh, self._lock)
        sys.stderr = _TeeStream(self._orig_stderr, self._fh, self._lock)

        def _hook(exc_type, exc_val, exc_tb):
            try:
                msg = "".join(traceback.format_exception(exc_type, exc_val, exc_tb))
                with self._lock:
                    if self._fh is not None and not self._fh.closed:
                        self._fh.write("\n[UNHANDLED EXCEPTION]\n" + msg + "\n")
                        self._fh.flush()
            except Exception:
                pass
            if self._orig_excepthook is not None:
                self._orig_excepthook(exc_type, exc_val, exc_tb)

        sys.excepthook = _hook
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        if exc_type is not None and exc_type is not KeyboardInterrupt:
            try:
                msg = "".join(traceback.format_exception(exc_type, exc_val, exc_tb))
                with self._lock:
                    if self._fh is not None and not self._fh.closed:
                        self._fh.write("\n[SESSION EXCEPTION]\n" + msg + "\n")
                        self._fh.flush()
            except Exception:
                pass
        if self._orig_stdout is not None:
            sys.stdout = self._orig_stdout
        if self._orig_stderr is not None:
            sys.stderr = self._orig_stderr
        if self._orig_excepthook is not None:
            sys.excepthook = self._orig_excepthook
        if self._fh is not None:
            try:
                self._fh.write(f"=== hexapod-expt-run log closed {datetime.now(timezone.utc).isoformat()} ===\n")
                self._fh.flush()
                self._fh.close()
            except Exception:
                pass


def session_folder_name(date_str: str, subject_name: str | None = "") -> str:
    """Build default session subfolder name: `YYYY-MM-DD_<subject>` (or `YYYY-MM-DD` when blank)."""
    clean_date = protocol.sanitize_filename(date_str, fallback=datetime.now().strftime("%Y-%m-%d"))
    raw_subj = str(subject_name or "").strip()
    clean_subj = protocol.sanitize_filename(raw_subj, fallback="") if raw_subj else ""
    return f"{clean_date}_{clean_subj}" if clean_subj else clean_date


def resolve_session_dir(
    base_out_dir: Path | str,
    date_str: str,
    subject_name: str | None = "",
    *,
    flat: bool = False,
) -> Path:
    """Return `<base>/<YYYY-MM-DD[_subject]>` by default, or `<base>` when `flat=True`."""
    base = Path(base_out_dir)
    if flat:
        return base
    return base / session_folder_name(date_str, subject_name)


def normalize_subject_metadata(raw: dict | None) -> dict:
    """Sanitize subject metadata fields (name, height_cm, leg_length_cm) into clean JSON values."""
    src = raw if isinstance(raw, dict) else {}
    name = str(src.get("name") or "").strip()

    def _opt_float(val) -> float | None:
        if val is None or val == "":
            return None
        try:
            f = float(val)
            return round(f, 2) if math.isfinite(f) and f > 0 else None
        except (TypeError, ValueError):
            return None

    return {
        "name": name,
        "height_cm": _opt_float(src.get("height_cm")),
        "leg_length_cm": _opt_float(src.get("leg_length_cm")),
    }


class Session:
    """Host-side steps, polled from the plot timer (or the headless loop)."""

    def __init__(
        self,
        rx,
        cmd,
        trials,
        auto_start,
        exit_when_done,
        relay=None,
        cop_est=None,
        cop_out_path=None,
        *,
        protocol_name: str = "",
        protocol_path: Path | str | None = None,
        protocol_spec: dict | None = None,
        trial_queue=None,
        subject: dict | None = None,
        subject_out_path: Path | str | None = None,
        wake_motion: bool = True,
        pause_between_blocks: bool = False,
    ):
        self.rx, self.cmd, self.trials, self.relay = rx, cmd, list(trials), relay
        self.all_trials = list(trials)
        self.block_spans = protocol.extract_block_spans(protocol_spec)
        self.active_start_idx = 0
        self.active_block_idx = 0
        self.paused_between_blocks = False
        self._pausing_for_block_idx: int | None = None
        self.wake_motion = bool(wake_motion)
        self.pause_between_blocks = bool(pause_between_blocks)
        self._wake_token: int | None = None
        self.cop_est = cop_est
        self.cop_out_path = Path(cop_out_path) if cop_out_path is not None else None
        self._last_saved_cop_ts = None
        self.protocol_name = str(protocol_name or "")
        self.protocol_path = str(Path(protocol_path).resolve()) if protocol_path is not None and Path(protocol_path).exists() else (str(protocol_path) if protocol_path is not None else "")
        self.protocol_spec = protocol_spec
        self.protocol_history: list[dict] = []
        if self.protocol_name or self.protocol_path:
            self.protocol_history.append({
                "loaded_utc": datetime.now(timezone.utc).isoformat(),
                "name": self.protocol_name,
                "path": self.protocol_path,
                "n_trials": len(self.trials),
            })
        self.trial_queue = trial_queue
        self.subject: dict = normalize_subject_metadata(subject)
        self.subject_out_path = Path(subject_out_path) if subject_out_path is not None else None
        self.expected = command.table_sum(self.trials)
        self.auto_start, self.exit_when_done = auto_start, exit_when_done
        self.started = self.finished = False
        self.done_at = None
        self.status = "waiting for the Speedgoat"

    def set_options(self, opts: dict) -> None:
        """Update live GUI runtime options (`wake_motion`, `pause_between_blocks`)."""
        if not isinstance(opts, dict):
            return
        if "wake_motion" in opts:
            self.wake_motion = bool(opts["wake_motion"])
            print(f"Option updated: Wake motion = {'ON' if self.wake_motion else 'OFF'}")
        if "pause_between_blocks" in opts:
            self.pause_between_blocks = bool(opts["pause_between_blocks"])
            print(f"Option updated: Pause between blocks = {'ON' if self.pause_between_blocks else 'OFF'}")

    def _find_span_for_global_trial(self, global_idx: int) -> dict | None:
        for sp in self.block_spans:
            if sp["start"] <= global_idx < sp["end"]:
                return sp
        return None

    def _next_block_label(self) -> str:
        if 0 <= self.active_block_idx < len(self.block_spans):
            sp = self.block_spans[self.active_block_idx]
            return f"{sp['name']} ({sp['n_trials']} trials)"
        return ""

    def can_load_protocol(self) -> bool:
        """True only when idle/done and not measuring CoP or running wake motion."""
        if self._wake_token is not None:
            return False
        if self.cop_est is not None and self.cop_est.active:
            return False
        if self.cmd.start_flag:
            return False
        s = self.rx.last
        if s is not None and int(s.state) not in (S_IDLE, S_DONE):
            return False
        return True

    def set_subject(self, raw_subject: dict) -> dict:
        """Update subject metadata (name, height_cm, leg_length_cm) and persist to raw_dir."""
        self.subject = normalize_subject_metadata(raw_subject)
        if self.subject_out_path is not None:
            try:
                self.subject_out_path.write_text(json.dumps(self.subject, indent=2) + "\n", encoding="utf-8")
            except OSError:
                pass
        return dict(self.subject)

    def reload_protocol(self, path_str: str | Path) -> tuple[bool, str]:
        """Force-reload a protocol JSON from disk and push its trial table to Speedgoat.

        Only permitted when the experiment is idle or complete (never while running).
        """
        if not self.can_load_protocol():
            msg = "Protocol reload blocked: stop the running protocol first"
            self.status = msg
            print(msg)
            return False, msg
        resolved = protocol.resolve_protocol_path(path_str)
        if not resolved.is_file():
            msg = f"Protocol not found: {resolved}"
            self.status = msg
            print(msg)
            return False, msg
        try:
            new_name, new_trials, new_spec = protocol.load_full(resolved)
        except Exception as exc:
            msg = f"Protocol reload failed ({resolved.name}): {exc}"
            self.status = msg
            print(msg)
            return False, msg
        if not new_trials:
            msg = f"Protocol {resolved.name} has 0 trials"
            self.status = msg
            print(msg)
            return False, msg

        self.cmd.start_flag = False
        self.all_trials = list(new_trials)
        self.trials = list(new_trials)
        self.block_spans = protocol.extract_block_spans(new_spec)
        self.active_start_idx = 0
        self.active_block_idx = 0
        self.paused_between_blocks = False
        self._pausing_for_block_idx = None
        self._wake_token = None
        self.expected = command.table_sum(self.trials)
        self.protocol_name = new_name
        self.protocol_path = str(resolved.resolve())
        self.protocol_spec = new_spec
        self.started = False
        self.done_at = None
        self.protocol_history.append({
            "loaded_utc": datetime.now(timezone.utc).isoformat(),
            "name": new_name,
            "path": self.protocol_path,
            "n_trials": len(new_trials),
        })
        if self.trial_queue is not None:
            self.trial_queue.put(list(new_trials))
        msg = f"Reloaded {new_name} ({len(new_trials)} trials) — uploading to Speedgoat..."
        self.status = msg
        print(f"Protocol reloaded: {new_name} ({resolved}), {len(new_trials)} trials, "
              f"checksum {self.expected:.6g}")
        return True, msg

    def loaded(self, s):
        return (int(s.n_trials) == len(self.trials) and int(s.n_loaded) == len(self.trials)
                and int(s.n_rejected) == 0 and command.sums_match(s.table_sum, self.expected))

    def measure_cop(self):
        if self.cop_est is None:
            return
        s = self.rx.last
        if s is None:
            self.status = "Measure CoP: waiting for Speedgoat stream"
            print(self.status)
            return
        if int(s.state) not in (S_IDLE, S_DONE):
            self.status = "Measure CoP is only available while idle (press Stop first)"
            print(self.status)
            return
        self.cop_est.start(self.rx)

    def unpause_check(self) -> bool:
        """Trigger a gentle ~2 s heave wake motion (`unpause_motion`) before Start/Resume if enabled.

        Returns True if wake motion was started (caller should wait for wake_ack in `poll()`),
        or False if no wake motion is needed and Start can be asserted immediately.
        """
        if not self.wake_motion:
            return False
        if self.relay is None or not hasattr(self.relay, "request_wake"):
            return False
        if self._wake_token is not None:
            return True
        self._wake_token = int(self.relay.request_wake())
        self.status = "Wake motion: gentle heave (±5 mm, ~2 s)..."
        print("unpause_check: running wake heave before starting/resuming")
        return True

    def start(self):
        if self._wake_token is not None:
            self.status = "Wake motion in progress..."
            return
        if self.cop_est is not None and self.cop_est.active:
            self.status = "Wait for CoP measurement to finish (or press Stop to cancel)"
            print(self.status)
            return
        s = self.rx.last
        relay_ok = self.relay is None or (self.relay.ready and not self.relay.fault and not self.relay.blind)
        if s is None:
            print("Start ignored: no state packets from Speedgoat yet")
            return
        if not self.loaded(s):
            print(f"Start ignored: table still loading ({int(s.n_loaded)}/{len(self.trials)}, rejected {int(s.n_rejected)})")
            return
        if int(s.state) not in (S_IDLE, S_DONE):
            print(f"Start ignored: Speedgoat is in state {packet.STATES.get(int(s.state), int(s.state))}")
            return
        if not relay_ok:
            print("Start ignored: hexapod relay is not ready or has faulted")
            return
        if self.unpause_check():
            return
        resuming = self.paused_between_blocks
        self.paused_between_blocks = False
        self._pausing_for_block_idx = None
        self.cmd.start_flag, self.started, self.done_at = True, True, None
        print("Resume sent" if resuming else "Start sent")

    def stop(self):
        if self._wake_token is not None:
            self._wake_token = None
            self.status = "Wake motion cancelled"
            print("Wake motion cancelled before Start")
        if self.cop_est is not None and self.cop_est.active:
            self.cop_est.cancel()
        self._pausing_for_block_idx = None
        if self.cmd.start_flag:
            self.cmd.start_flag = False
            print("Stop sent: the Speedgoat finishes the current trial's return, then idles")

    def _enter_block_pause(self, next_block_idx: int) -> None:
        """Load the next block's remaining trials onto Speedgoat and pause for Resume."""
        prev_name = self.block_spans[next_block_idx - 1]["name"] if next_block_idx > 0 else "block"
        nxt = self.block_spans[next_block_idx]
        remaining = list(self.all_trials[nxt["start"]:])
        self.trials = remaining
        self.active_start_idx = nxt["start"]
        self.active_block_idx = next_block_idx
        self.expected = command.table_sum(self.trials)
        self.paused_between_blocks = True
        self._pausing_for_block_idx = None
        self.started = False
        self.done_at = None
        if self.trial_queue is not None:
            self.trial_queue.put(list(remaining))
        self.status = (
            f"Paused after '{prev_name}' ({next_block_idx}/{len(self.block_spans)}) — "
            f"press Resume for '{nxt['name']}' ({nxt['n_trials']} trials)"
        )
        print(self.status)

    def poll(self):
        cop_msg = self.cop_est.poll(self.rx) if self.cop_est is not None else ""
        if (self.cop_est is not None and self.cop_est.result is not None
                and self.cop_out_path is not None
                and self.cop_est.result.get("measured_utc") != self._last_saved_cop_ts):
            self._last_saved_cop_ts = self.cop_est.result.get("measured_utc")
            try:
                self.cop_out_path.write_text(json.dumps(self.cop_est.result, indent=2) + "\n", encoding="utf-8")
            except OSError:
                pass
        s = self.rx.last
        if s is None:
            self.status = (f"no state packets on UDP {self.rx.sock.getsockname()[1]}"
                           + (f" ({self.rx.bad} bad: old model version?)" if self.rx.bad else ""))
            return
        st = int(s.state)

        # Complete pending wake motion -> assert Start automatically as soon as heave finishes
        if self._wake_token is not None:
            if self.relay is not None and (self.relay.fault or self.relay.blind):
                self._wake_token = None
            elif self.relay is None or int(self.relay.wake_ack) == self._wake_token:
                self._wake_token = None
                resuming = self.paused_between_blocks
                self.paused_between_blocks = False
                self._pausing_for_block_idx = None
                self.cmd.start_flag, self.started, self.done_at = True, True, None
                print("Wake motion complete — Resume sent" if resuming else "Wake motion complete — Start sent")
            else:
                self.status = "Wake motion: gentle heave (±5 mm, ~2 s)..."
                return

        # Auto-pause between blocks: when the last trial of a non-final block enters RETURN,
        # pull Start = 0 so Speedgoat finishes returning home and stops cleanly before the next block.
        if (self.pause_between_blocks and self.cmd.start_flag
                and self._pausing_for_block_idx is None
                and len(self.block_spans) > 1
                and st == S_RETURN):
            global_idx = self.active_start_idx + max(1, int(s.trial)) - 1
            cur_span = self._find_span_for_global_trial(global_idx)
            if (cur_span is not None
                    and cur_span["index"] < len(self.block_spans)
                    and global_idx == cur_span["end"] - 1):
                self._pausing_for_block_idx = cur_span["index"]  # 0-based index of the next block
                self.cmd.start_flag = False
                print(f"Block boundary reached after '{cur_span['name']}': pausing after return to home")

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
        elif self.cop_est is not None and self.cop_est.active:
            self.status = cop_msg
        elif self._pausing_for_block_idx is not None and st in (S_IDLE, S_DONE):
            self._enter_block_pause(self._pausing_for_block_idx)
        elif not self.started:
            if self.paused_between_blocks:
                nxt_lbl = self._next_block_label()
                self.status = (
                    f"Paused between blocks — press Resume for {nxt_lbl}"
                    if nxt_lbl else "Paused between blocks — press Resume"
                )
            else:
                if self.auto_start:
                    self.start()
                if self.cop_est is not None and self.cop_est.result is not None:
                    self.status = f"{cop_msg} — press Start"
                else:
                    self.status = "table loaded: press Measure CoP or Start"
        elif st == S_DONE or (st == S_IDLE and not self.cmd.start_flag):
            self.cmd.start_flag = False
            self.done_at = self.done_at or time.perf_counter()
            if self.status not in ("done", "stopped"):
                self.status = "done" if st == S_DONE else "stopped"
            if self.exit_when_done and time.perf_counter() - self.done_at > 2.0:
                self.finished = True
        else:
            self.status = "running"

    def ui_state(self) -> dict:
        """Snapshot of UI/button state for DashboardServer.set_state() (call on main thread)."""
        s = self.rx.last
        cop_measuring = bool(self.cop_est is not None and self.cop_est.active)
        wake_active = bool(self._wake_token is not None)
        cop_baseline_mm = self.cop_est.center_mm if self.cop_est is not None else None
        relay_ok = self.relay is None or (self.relay.ready and not self.relay.fault and not self.relay.blind)
        st = None if s is None else int(s.state)
        can_start = bool(
            s is not None
            and not cop_measuring
            and not wake_active
            and self.loaded(s)
            and st in (S_IDLE, S_DONE)
            and relay_ok
            and not self.cmd.start_flag
        )
        running = bool(wake_active or self.cmd.start_flag or (st is not None and st not in _TERMINAL_STATES))
        return {
            "status": self.status,
            "cop_baseline_mm": cop_baseline_mm,
            "cop_measuring": cop_measuring,
            "running": running,
            "can_start": can_start,
            "can_load_protocol": self.can_load_protocol(),
            "protocol_name": self.protocol_name,
            "protocol_path": self.protocol_path,
            "subject": dict(self.subject),
            "wake_motion": self.wake_motion,
            "wake_active": wake_active,
            "pause_between_blocks": self.pause_between_blocks,
            "paused_between_blocks": self.paused_between_blocks,
            "next_block_name": self._next_block_label() if self.paused_between_blocks else "",
        }


def drain_commands(cmd_queue: queue.SimpleQueue[Any], session: Session, dash_srv=None) -> bool:
    """Drain queued web-UI commands on the main thread; return True if 'close' was requested."""
    close_req = False
    while True:
        try:
            item = cmd_queue.get_nowait()
        except queue.Empty:
            break
        if isinstance(item, tuple):
            kind = item[0]
            payload = item[1] if len(item) > 1 else None
            if kind == "load_protocol" and payload:
                ok, _ = session.reload_protocol(payload)
                if ok and dash_srv is not None:
                    dash_srv.protocol_name = session.protocol_name
                    dash_srv.protocol_path = session.protocol_path
            elif kind == "set_metadata" and isinstance(payload, dict):
                session.set_subject(payload)
            elif kind == "set_options" and isinstance(payload, dict):
                session.set_options(payload)
        elif item == "measure_cop":
            session.measure_cop()
        elif item == "start":
            session.start()
        elif item == "stop":
            session.stop()
        elif item == "close":
            close_req = True
    return close_req


class _WindowArgAction(argparse.Action):
    """Accept `--window <seconds>` (time-plot history) as well as `--window pywebview|app`."""

    def __call__(self, parser, namespace, values, option_string=None):
        low = str(values).strip().lower()
        if low in ("app", "pywebview"):
            setattr(namespace, "window_mode", low)
            return
        try:
            sec = float(values)
        except ValueError:
            parser.error(f"{option_string}: expected seconds (float) or 'app'/'pywebview', got {values!r}")
        if sec <= 0:
            parser.error(f"{option_string}: seconds must be > 0, got {values!r}")
        setattr(namespace, self.dest, sec)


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


def build_parser() -> argparse.ArgumentParser:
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
    parser.add_argument("--ui", choices=["web", "matplotlib"], default="web",
                        help="interactive UI: unified single-window web dashboard (default) or legacy matplotlib")
    parser.add_argument("--matplotlib", action="store_true",
                        help="alias for --ui matplotlib")
    parser.add_argument("--dashboard-port", type=int, default=dashboard.DEFAULT_PORT,
                        help=f"HTTP/WebSocket port for the unified web dashboard (default: {dashboard.DEFAULT_PORT})")
    parser.add_argument("--no-browser", action="store_true",
                        help="do not auto-open the web dashboard window (print URL only)")
    parser.add_argument("--window-mode", choices=["app", "pywebview"], default="app",
                        help="web dashboard window launcher: frameless browser --app window or optional pywebview")
    parser.add_argument("--window", action=_WindowArgAction, default=20.0, metavar="SEC",
                        help="seconds of history in the time plots (default: 20.0; also accepts 'pywebview')")
    parser.add_argument("--headless", metavar="PNG", help="no window: run, then save the last frame here")
    parser.add_argument("--no-plot", action="store_true", help="no UI window or PNG (terminal-only runner)")
    parser.add_argument("--timeout", type=float, default=600.0, help="headless/no-plot: give up after this many s")
    parser.add_argument("--out", default=str(protocol.default_data_dir() / "expt"),
                        help="base directory for recorded sessions; files save into a YYYY-MM-DD[_subject] subfolder "
                             "unless --flat-out is set (default: %(default)s)")
    parser.add_argument("--flat-out", action="store_true",
                        help="save directly inside --out instead of a YYYY-MM-DD[_subject] subfolder")
    parser.add_argument("--export-csv", action="store_true", help="also export a flat 1 kHz aligned CSV on exit")
    parser.add_argument("--keep-idle", action="store_true",
                        help="do not trim leading/trailing IDLE padding before Start / after Done")
    parser.add_argument("--keep-raw", action="store_true",
                        help="keep bulky _raw/*.bin files after clean .npz export (default: remove after export)")
    parser.add_argument("--cop-countdown", type=int, default=5,
                        help="audio countdown seconds before CoP measurement (default: 5)")
    parser.add_argument("--cop-measure-s", type=float, default=3.0, help="seconds to average for Measure CoP baseline")
    parser.add_argument("--no-audio", action="store_true", help="disable audio beeps during Measure CoP countdown")
    parser.add_argument("--subject-name", default="", help="optional subject name/ID stored in session metadata")
    parser.add_argument("--subject-height", type=float, default=None, help="optional subject height (cm) in metadata")
    parser.add_argument("--subject-leg-length", type=float, default=None, help="optional leg length (cm) in metadata")
    parser.add_argument("--wake-motion", action=argparse.BooleanOptionalAction, default=True,
                        help="run a gentle ~2 s heave wake motion before Start/Resume (default: on)")
    parser.add_argument("--pause-between-blocks", action=argparse.BooleanOptionalAction, default=False,
                        help="auto-pause at block boundaries so Start toggles to Resume (default: off)")
    parser.add_argument("--no-log-file", action="store_true", help="do not duplicate terminal output to a .log file")
    parser.add_argument("--scene", action=argparse.BooleanOptionalAction, default=None,
                        help="legacy --ui matplotlib only: separate three.js 3D scene in the browser "
                             "(default: on with --hexapod unless headless/no-plot)")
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
    return parser


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.matplotlib:
        args.ui = "matplotlib"
    return args


def main(argv: list[str] | None = None):
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.matplotlib:
        args.ui = "matplotlib"

    use_relay = bool(args.hexapod or args.mock_hexapod)
    if args.hexapod and not args.mock_hexapod and not args.library:
        parser.error(f"--hexapod needs --library (or ${vendor.LIBRARY_ENV})")
    if args.hexapod and not args.mock_hexapod and not args.ip:
        vendor.warn_if_ms_running()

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
    now = datetime.now()
    date_str = now.strftime("%Y-%m-%d")
    stamp = now.strftime("%Y%m%d_%H%M%S")
    base_out_dir = Path(args.out)
    start_dir = resolve_session_dir(base_out_dir, date_str, args.subject_name, flat=bool(args.flat_out))
    start_dir.mkdir(parents=True, exist_ok=True)
    log_path = start_dir / f"{name}_{stamp}.log"
    final_dir = start_dir
    final_log_path = log_path
    log_ctx = nullcontext() if args.no_log_file else _SessionLogTee(log_path)

    with log_ctx:
        if not args.no_log_file:
            print(f"Session log: {log_path}")
        if args.trials:
            print(f"--trials {args.trials}: running {len(trials)} protocol trials "
                  f"(recorded as trials 1-{len(trials)})")
        print(f"{name} ({proto_path}): {len(trials)} trials -> Speedgoat {args.target}:{args.cmd_port}, "
              f"state on UDP {args.port}, checksum {command.table_sum(trials):.6g}")
        if args.start_target:
            start_target(args.matlab)

        raw_dir = start_dir / f"{name}_{stamp}_raw"
        raw_dir.mkdir(parents=True, exist_ok=True)
        state_bin = raw_dir / "state_stream.bin"
        relay_bin = (raw_dir / "relay_stream.bin") if use_relay else None
        io_rt_json = raw_dir / "io_rt.json"
        relay_rt_json = (raw_dir / "relay_rt.json") if use_relay else None
        cop_baseline_json = raw_dir / "cop_baseline.json"
        subject_json = raw_dir / "subject.json"

        cop_est = audio.CoPBaselineEstimator(
            countdown_s=args.cop_countdown,
            measure_s=args.cop_measure_s,
            audio=not args.no_audio,
        )

        # Lightweight circular-buffer Scope for live Python intermediate calculations.
        # Researchers can push any computed signal via `scope_reg.push("my_var", t, val)`.
        scope_reg = scope.ScopeRegistry()
        scope_reg.register("dac1_expected_v", unit="V", label="Expected DAC 1 Gate (from FSM)")
        scope_reg.register("pose_err_surge_mm", unit="mm", label="Hexapod Surge Tracking Error (act - cmd)")
        scope_reg.register("cop_speed_mm_s", unit="mm/s", label="CoP Speed (2D magnitude)")

        init_subject = normalize_subject_metadata({
            "name": args.subject_name,
            "height_cm": args.subject_height,
            "leg_length_cm": args.subject_leg_length,
        })

        bus = ShmBus.create(window_s=args.window)
        trial_queue = mp.get_context("spawn").Queue()
        rx = ShmReceiverView(bus, args.port)
        cmd = ShmCommanderView(bus)
        relay_view = ShmPoseView(bus) if use_relay else None
        io_proc = relay_proc = scene = dash_srv = None
        session = None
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
                trial_queue=trial_queue,
            )

            if use_relay:
                print(f"Waiting for Speedgoat state stream on UDP {args.port} before preparing hexapod...")
                t0 = time.perf_counter()
                hinted = False
                while rx.last is None:
                    if not io_proc.is_alive():
                        raise SystemExit("IO worker exited unexpectedly before receiving Speedgoat packets")
                    elapsed = time.perf_counter() - t0
                    if elapsed > 5.0 and not hinted:
                        hinted = True
                        print("Still waiting for Speedgoat packets: if expt_rt is not running on the target, "
                              "re-run with --start-target (or run install_startup_expt once in MATLAB).")
                    if elapsed > 30.0:
                        raise SystemExit(
                            f"No state packets on UDP {args.port} after 30 s; hexapod not touched. "
                            "Re-run with --start-target (or run install_startup_expt once in MATLAB)."
                        )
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

            session = Session(
                rx,
                cmd,
                trials,
                args.auto_start or headless_mode,
                args.exit_when_done or headless_mode,
                relay=relay_view,
                cop_est=cop_est,
                cop_out_path=cop_baseline_json,
                protocol_name=name,
                protocol_path=proto_path,
                protocol_spec=spec,
                trial_queue=trial_queue,
                subject=init_subject,
                subject_out_path=subject_json,
                wake_motion=bool(args.wake_motion),
                pause_between_blocks=bool(args.pause_between_blocks),
            )
            last_status = None
            ctrl_bar = None
            prev_scope_cop: tuple[float, float, float] | None = None  # (t, x, y)

            def tick():
                nonlocal last_status, prev_scope_cop
                session.poll()
                s_now = rx.last
                if s_now is not None and math.isfinite(float(s_now.t)):
                    t_now = float(s_now.t)
                    gate_exp = 5.0 if int(s_now.state) in _ACTIVE_TTL_STATES else 0.0
                    scope_reg.push("dac1_expected_v", t_now, gate_exp)
                    if relay_view is not None and relay_view.pose is not None:
                        act_surge = float(relay_view.pose[0][1])
                        scope_reg.push("pose_err_surge_mm", t_now, act_surge - float(s_now.sp_surge))
                    cx, cy = float(s_now.cop_x), float(s_now.cop_y)
                    if math.isfinite(cx) and math.isfinite(cy):
                        if prev_scope_cop is not None:
                            dt_c = t_now - prev_scope_cop[0]
                            if dt_c > 1e-4:
                                spd = math.hypot(cx - prev_scope_cop[1], cy - prev_scope_cop[2]) / dt_c
                                scope_reg.push("cop_speed_mm_s", t_now, spd)
                        prev_scope_cop = (t_now, cx, cy)
                if ctrl_bar is not None:
                    ctrl_bar["set_status"](session.status)
                if session.status != last_status:
                    print(f"[{datetime.now():%H:%M:%S}] {session.status}")
                    last_status = session.status

            if args.no_plot:
                t0 = time.perf_counter()
                while not session.finished and time.perf_counter() - t0 < args.timeout:
                    tick()
                    time.sleep(0.05)
            elif args.headless:
                import matplotlib
                matplotlib.use("Agg")
                import matplotlib.pyplot as plt
                fig, ax, lines, circles, title = build_figure()
                t0 = time.perf_counter()
                while not session.finished and time.perf_counter() - t0 < args.timeout:
                    tick()
                    time.sleep(0.05)
                update(rx, fig, ax, lines, circles, title, args.window, status=session.status,
                       pose=relay_view, cop_center=cop_est.center_mm)
                fig.savefig(args.headless, dpi=90)
                plt.close(fig)
                print(f"Saved {args.headless}")
            elif args.ui == "web":
                import importlib.util

                cmd_queue: queue.SimpleQueue[Any] = queue.SimpleQueue()
                dash_srv = dashboard.DashboardServer(
                    rx,
                    relay_view,
                    window_s=args.window,
                    port=args.dashboard_port,
                    controls_enabled=True,
                    protocol_name=session.protocol_name,
                    protocol_path=session.protocol_path,
                    protocol_dirs=[proto_path.parent],
                    subject=session.subject,
                    scope_registry=scope_reg,
                    on_command=cmd_queue.put,
                    on_protocol_load=lambda p: cmd_queue.put(("load_protocol", p)),
                    on_metadata=lambda m: cmd_queue.put(("set_metadata", m)),
                    on_options=lambda o: cmd_queue.put(("set_options", o)),
                    open_window=False,
                ).start()
                tick()
                dash_srv.set_state(**session.ui_state())
                win_title = f"Hexapod — {session.protocol_name}"
                print(f"Dashboard: {dash_srv.url}  (press Quit in the dashboard or Ctrl+C here to stop and park)")

                use_pywebview = (
                    not args.no_browser
                    and args.window_mode == "pywebview"
                    and importlib.util.find_spec("webview") is not None
                )
                if not args.no_browser and args.window_mode == "pywebview" and not use_pywebview:
                    print("pywebview is not installed; falling back to browser app window")

                if use_pywebview:
                    def _poll_loop():
                        while not session.finished and not dash_srv.close_requested.is_set():
                            if drain_commands(cmd_queue, session, dash_srv):
                                dash_srv.close_requested.set()
                                break
                            tick()
                            dash_srv.set_state(**session.ui_state())
                            time.sleep(0.05)
                        if session.finished and not dash_srv.close_requested.is_set():
                            dash_srv.close_requested.set()
                            try:
                                import webview
                                for w in list(webview.windows):
                                    w.destroy()
                            except Exception:
                                pass

                    poll_thread = threading.Thread(target=_poll_loop, daemon=True, name="session-poll")
                    poll_thread.start()
                    dashboard.run_pywebview_window(
                        dash_srv.url,
                        title=win_title,
                        on_closed=dash_srv.close_requested.set,
                    )
                    dash_srv.close_requested.set()
                    poll_thread.join(timeout=2.0)
                else:
                    if not args.no_browser:
                        dash_srv.window_info = dashboard.open_dashboard_window(dash_srv.url, title=win_title)
                    disconnected_since: float | None = None
                    while not session.finished and not dash_srv.close_requested.is_set():
                        if drain_commands(cmd_queue, session, dash_srv):
                            dash_srv.close_requested.set()
                            break
                        if not args.no_browser and dash_srv.client_ever_connected:
                            if dash_srv.client_count == 0:
                                if disconnected_since is None:
                                    disconnected_since = time.perf_counter()
                                elif time.perf_counter() - disconnected_since >= 1.5:
                                    print("Dashboard window closed — shutting down and parking cleanly")
                                    dash_srv.close_requested.set()
                                    break
                            else:
                                disconnected_since = None
                        tick()
                        dash_srv.set_state(**session.ui_state())
                        time.sleep(0.05)
            else:
                want_scene = use_relay if args.scene is None else bool(args.scene)
                scene = start_scene(rx, relay_view) if want_scene else None
                import matplotlib.pyplot as plt
                fig, ax, lines, circles, title = build_figure()
                position_window_left_half(fig)
                ctrl_bar = attach_control_bar(fig, session.measure_cop, session.start, session.stop)

                def frame():
                    tick()
                    full = update(rx, fig, ax, lines, circles, title, args.window, status=session.status,
                                  pose=relay_view, cop_center=cop_est.center_mm)
                    if session.finished:
                        timer.stop()
                        plt.close(fig)
                        return False
                    return full

                timer = animate(fig, lines, circles, title, frame)
                focus_window(fig)
                if scene is not None:
                    # Browser opening for the 3D scene can steal focus asynchronously; reclaim it cleanly
                    focus_window(fig, delay_ms=800)
                plt.show()
                timer.stop()
        except KeyboardInterrupt:
            pass
        finally:
            print("Shutting down: Start = 0, waiting for the Speedgoat to idle")
            if dash_srv is not None:
                dash_srv.close()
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
            try:
                trial_queue.close()
                trial_queue.join_thread()
            except Exception:
                pass

            if relay_fault:
                (raw_dir / "relay_fault.txt").write_text(relay_fault + "\n", encoding="utf-8")
            if state_bin.exists():
                try:
                    rt_info = _read_rt_info(io_rt_json, relay_rt_json)
                    if relay_fault:
                        rt_info["relay_fault"] = relay_fault
                    if cop_est.result is not None:
                        rt_info["cop_baseline"] = cop_est.result
                    final_name = session.protocol_name if (session is not None and session.protocol_name) else name
                    final_spec = session.protocol_spec if (session is not None and session.protocol_spec is not None) else spec
                    final_subject = session.subject if session is not None else init_subject
                    final_dir = resolve_session_dir(
                        base_out_dir, date_str, final_subject.get("name"), flat=bool(args.flat_out)
                    )
                    final_dir.mkdir(parents=True, exist_ok=True)
                    final_npz = final_dir / f"{final_name}_{stamp}.npz"
                    final_log_path = final_dir / f"{final_name}_{stamp}.log"
                    stats = recorder.export_session(
                        state_bin=state_bin,
                        out_npz=final_npz,
                        name=final_name,
                        relay_bin=relay_bin if (relay_bin is not None and relay_bin.exists()) else None,
                        protocol_spec=final_spec,
                        rt_info=rt_info,
                        subject=final_subject,
                        extra_meta={
                            "protocol_history": session.protocol_history if session is not None else [],
                            "log_file": None if args.no_log_file else str(final_log_path),
                        },
                        export_csv=bool(args.export_csv),
                        trim_idle=not args.keep_idle,
                    )
                    print(f"Saved session bundle to {final_npz} ({stats.get('out_npz_mb', 0.0):.2f} MB)")
                    print(recorder.format_integrity_report(stats))
                    if not args.keep_raw and final_npz.is_file() and final_npz.stat().st_size > 0:
                        recorder.cleanup_raw_dir(raw_dir)
                    elif raw_dir.is_dir() and final_dir.resolve() != start_dir.resolve():
                        dest_raw = final_dir / f"{final_name}_{stamp}_raw"
                        if not dest_raw.exists():
                            shutil.move(str(raw_dir), str(dest_raw))
                except Exception as error:
                    print(f"Export failed ({error}); raw binary streams preserved in {raw_dir} "
                          f"(recover with: uv run hexapod-expt-export {raw_dir})", file=sys.stderr)
            bus.close()
            bus.unlink()

            if args.hexapod and not args.mock_hexapod and (read_failures > 0 or (relay_fault and "SDK error 2" in relay_fault)):
                print(f"{read_failures} pose reads failed (fault={relay_fault}): resetting the controller's USB link")
                vendor.reset_platform_usb()

    # Move the session .log into the final date+subject folder once the file handle is closed (Windows-safe).
    if not args.no_log_file and log_path.is_file():
        try:
            if final_log_path.resolve() != log_path.resolve():
                final_log_path.parent.mkdir(parents=True, exist_ok=True)
                shutil.move(str(log_path), str(final_log_path))
        except OSError:
            pass
    if start_dir != final_dir and start_dir.is_dir():
        try:
            start_dir.rmdir()  # only removes if completely empty
        except OSError:
            pass


if __name__ == "__main__":
    main()
