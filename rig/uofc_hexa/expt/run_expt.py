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
import copy
from datetime import datetime, timezone
import inspect
import json
import math
import multiprocessing as mp
import os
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
from uofc_hexa.expt import (
    accel_cal,
    audio,
    command,
    dashboard,
    forces,
    gui_state,
    io_worker,
    packet,
    protocol,
    recorder,
    svg_utils,
    relay_worker,
    scope,
)
from uofc_hexa.expt.fsm import S_DONE, S_FAULT, S_HOMED, S_IDLE, S_MOVETGT, S_PRE_COP, S_RETURN, S_WAIT_COP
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
_ACTIVE_TTL_STATES = (S_PRE_COP, S_HOMED, S_MOVETGT, S_WAIT_COP, S_RETURN)


def _get_voice_engine_cls():
    return getattr(audio, "VoiceCueEngine", None)


def _get_cue_scheduler_cls():
    return getattr(audio, "TrialCueScheduler", None)


def _get_grade_fn():
    try:
        from uofc_hexa.expt import grading
        return getattr(grading, "grade_trial_response", None)
    except ImportError:
        return None


def _protocol_has_audio_cues(spec: dict | None) -> bool:
    if not isinstance(spec, dict):
        return False
    sources = [spec]
    if isinstance(spec.get("defaults"), dict):
        sources.append(spec["defaults"])
    cues_top = spec.get("cues")
    if isinstance(cues_top, dict) and bool(cues_top.get("enabled", True)):
        sources.append(cues_top)
    for key in ("trials", "blocks"):
        items = spec.get(key)
        if isinstance(items, list):
            sources.extend(it for it in items if isinstance(it, dict))
    for src in sources:
        try:
            if int(src.get("beeps") or 0) > 0:
                return True
        except (TypeError, ValueError):
            pass
        if str(src.get("voice_cue") or "").strip():
            return True
    return False


def _protocol_has_grade_feedback(spec: dict | None) -> bool:
    if not isinstance(spec, dict):
        return False
    sources = [spec]
    if isinstance(spec.get("defaults"), dict):
        sources.append(spec["defaults"])
    for key in ("trials", "blocks"):
        items = spec.get(key)
        if isinstance(items, list):
            sources.extend(it for it in items if isinstance(it, dict))
    return any(bool(src.get("grade_feedback")) for src in sources)


def _spec_home_xyz(spec: dict | None) -> tuple[float, float, float] | None:
    """Return explicit `(sway, surge, heave)` mm from protocol spec, or None when absent (inherit)."""
    if not isinstance(spec, dict):
        return None
    raw = spec.get("home_xyz_mm")
    if raw is None:
        return None
    vals = tuple(float(v) for v in raw)
    if len(vals) != 3 or not all(math.isfinite(v) for v in vals):
        raise ValueError(f"Invalid home_xyz_mm in protocol: {raw!r}")
    return vals


def _homes_differ(a, b, tol_mm: float = 0.01) -> bool:
    return max(abs(float(x) - float(y)) for x, y in zip(a, b)) > tol_mm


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
        start_delay_s: float = 0.0,
        pause_between_blocks: bool = False,
        hold_delsys_on_pause: bool = True,
        audio_cues: bool | None = None,
        grade_feedback: bool | None = None,
        compensate_forces: bool = True,
        on_gui_state_save=None,
        no_audio: bool = False,
        voice_engine=None,
        cue_scheduler=None,
        grade_fn=None,
        state_bin_path: Path | str | None = None,
        relay_bin_path: Path | str | None = None,
        base_out_dir: Path | str | None = None,
        date_str: str | None = None,
        flat_out: bool = False,
        cal_flush_wait_s: float = 1.2,
        home_xyz_mm: tuple[float, float, float] | list[float] | None = None,
    ):
        self.rx, self.cmd, self.trials, self.relay = rx, cmd, list(trials), relay
        self.all_trials = list(trials)
        spec_home = _spec_home_xyz(protocol_spec)
        if home_xyz_mm is not None:
            self.home_xyz_mm: tuple[float, float, float] = tuple(float(v) for v in home_xyz_mm)
        elif spec_home is not None:
            self.home_xyz_mm = spec_home
        else:
            self.home_xyz_mm = (0.0, 0.0, 0.0)
        self._relay_home_xyz_mm: tuple[float, float, float] = self.home_xyz_mm
        if hasattr(self.cmd, "home_xyz_mm"):
            try:
                self.cmd.home_xyz_mm = self.home_xyz_mm
            except Exception:
                pass
        self.block_spans = protocol.extract_block_spans(protocol_spec)
        self.active_start_idx = 0
        self.active_block_idx = 0
        self.paused_between_blocks = False
        self.paused_mid_run = False
        self.pause_requested = False
        self._pausing_for_block_idx: int | None = None
        self._highest_active_local_trial: int = 0
        self._reset_full_on_idle = False
        self._stopped_mid_trial = False
        self.wake_motion = bool(wake_motion)
        self.start_delay_s = max(0.0, float(start_delay_s))
        self.compensate_forces: bool = bool(compensate_forces)
        self._on_gui_state_save = on_gui_state_save
        self._start_countdown_deadline: float | None = None
        self._start_countdown_last_sec: int | None = None
        self.pause_between_blocks = bool(pause_between_blocks)
        self.hold_delsys_on_pause = bool(hold_delsys_on_pause)
        self._wake_token: int | None = None
        self._wake_is_cal_heave: bool = False
        self._kneel_token: int | None = None
        self._lift_token: int | None = None
        self.cop_baseline_stale = False
        self._person_expected: bool = False
        self._person_fz_min_N: float = 100.0
        self._step_off_since: float | None = None
        self._prev_platform_mode: str = "ready" if relay is None else str(
            getattr(relay, "platform_mode", "ready" if getattr(relay, "ready", False) else "init")
        )
        self.no_audio = bool(no_audio)
        self.audio_cues = _protocol_has_audio_cues(protocol_spec) if audio_cues is None else bool(audio_cues)
        self.grade_feedback = _protocol_has_grade_feedback(protocol_spec) if grade_feedback is None else bool(grade_feedback)
        if voice_engine is not None:
            self.voice_engine = voice_engine
        else:
            ve_cls = _get_voice_engine_cls()
            self.voice_engine = ve_cls(enabled=not self.no_audio) if ve_cls is not None else None
        if cue_scheduler is not None:
            self.cue_scheduler = cue_scheduler
        else:
            cs_cls = _get_cue_scheduler_cls()
            default_cues = protocol_spec.get("cues") if isinstance(protocol_spec, dict) else None
            self.cue_scheduler = (
                cs_cls(
                    voice_engine=self.voice_engine,
                    enabled=(self.audio_cues and not self.no_audio),
                    default_cues=default_cues if isinstance(default_cues, dict) else None,
                )
                if cs_cls is not None
                else None
            )
        self._grade_fn = grade_fn if callable(grade_fn) else _get_grade_fn()
        self.trial_grades: list[dict] = []
        self.last_grade: dict | None = None
        self._local_audio_events: list[dict] = []
        self.segments: list[dict] = []
        self._active_segment: dict | None = None
        self._active_trial_onset_sg_t: float | None = None
        self._active_trial_arrival_sg_t: float | None = None
        self._active_trial_global_num: int | None = None
        self._active_trial_graded: bool = False
        self._prev_fsm_state: int | None = None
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
        self.expected = command.table_sum(self.trials, self.home_xyz_mm)
        self.auto_start, self.exit_when_done = auto_start, exit_when_done
        self.started = self.finished = False
        self.done_at = None
        self.status = "waiting for the Speedgoat"

        # Live optional accelerometer calibration state (pre- / post-experiment)
        self._state_bin_path = Path(state_bin_path) if state_bin_path is not None else None
        self._relay_bin_path = Path(relay_bin_path) if relay_bin_path is not None else None
        self._base_out_dir = Path(base_out_dir) if base_out_dir is not None else None
        self._date_str = str(date_str or datetime.now().strftime("%Y-%m-%d"))
        self._flat_out = bool(flat_out)
        self._cal_flush_wait_s = max(0.0, float(cal_flush_wait_s))
        self._cal_lock = threading.Lock()
        self.active_accel_cal: dict | None = None
        self.accel_cal_files: list[str] = []
        self.accel_cal_status: dict | None = None
        self._cal_running = False
        self._cal_auto_start_pending = False
        self._cal_prev_protocol_path: str | None = None
        self._cal_sweep_start_sg_t: float | None = None
        self._cal_sweep_done_handled = False
        self._cal_pending_status: str | None = None
        self._cal_restore_path_ready: str | None = None
        self._cal_thread: threading.Thread | None = None
        self._aux_baseline_v: list[float] | None = None
        self._try_autoload_subject_cal()

    @property
    def platform_mode(self) -> str:
        """Current hexapod platform mode: 'init', 'ready', 'kneeling', 'knelt', 'lifting', or 'held'."""
        if self.relay is None:
            return "ready"
        return str(getattr(self.relay, "platform_mode", "ready" if getattr(self.relay, "ready", False) else "init"))

    @property
    def platform_locked(self) -> bool:
        """True while the hexapod is kneeling, knelt/parked, lifting, or held (non-Stop controls locked out)."""
        return self.relay is not None and self.platform_mode in ("kneeling", "knelt", "lifting", "held")

    def _get_start_code(self) -> int:
        if hasattr(type(self.cmd), "start_code"):
            return int(self.cmd.start_code)
        flag = bool(getattr(self.cmd, "start_flag", False))
        if hasattr(self.cmd, "start_code"):
            sc = int(self.cmd.start_code)
            if (sc in (1, 2)) == flag:
                return sc if sc in (0, 2, 3) else (1 if sc else 0)
        return 1 if flag else 0

    def _set_start_code(self, code: int) -> None:
        raw = int(code)
        c = raw if raw in (0, 2, 3) else (1 if raw else 0)
        if hasattr(type(self.cmd), "start_code"):
            self.cmd.start_code = c
        else:
            self.cmd.start_code = c
            self.cmd.start_flag = (c in (1, 2))

    def _paused_start_code(self) -> int:
        return 3 if (self.hold_delsys_on_pause and (self.paused_between_blocks or self.paused_mid_run)) else 0

    def _sync_cmd_home(self) -> None:
        if hasattr(self.cmd, "home_xyz_mm"):
            try:
                self.cmd.home_xyz_mm = self.home_xyz_mm
            except Exception:
                pass

    def get_audio_events(self) -> list[dict]:
        """Return JSON-serializable list of logged per-trial audio cue / grade events."""
        if self.cue_scheduler is not None and hasattr(self.cue_scheduler, "events"):
            return list(self.cue_scheduler.events)
        return list(self._local_audio_events)

    def get_audio_trial_timing(self) -> list[dict]:
        """Return JSON-serializable list of per-trial foreperiod / gate-delay timing diagnostics."""
        if self.cue_scheduler is not None and hasattr(self.cue_scheduler, "trial_timing"):
            return list(self.cue_scheduler.trial_timing)
        return []

    def get_segments(self) -> list[dict]:
        """Return JSON-serializable list of run segments (mapping local Speedgoat slices -> global trials)."""
        out = [dict(seg) for seg in self.segments]
        if self._active_segment is not None:
            cur = dict(self._active_segment)
            s = self.rx.last
            if s is not None and math.isfinite(float(s.t)) and cur.get("sg_t_end") is None:
                cur["sg_t_end"] = round(float(s.t), 6)
            out.append(cur)
        return out

    def _begin_segment(self) -> None:
        s = self.rx.last
        sg_t = round(float(s.t), 6) if (s is not None and math.isfinite(float(s.t))) else None
        self._active_segment = {
            "start_global_idx": int(self.active_start_idx),
            "n_trials": int(len(self.trials)),
            "sg_t_start": sg_t,
            "sg_t_end": None,
            "end_reason": "running",
            "incomplete": False,
        }

    def _close_segment(self, end_reason: str, *, incomplete: bool = False) -> None:
        if self._active_segment is None:
            return
        s = self.rx.last
        sg_t = round(float(s.t), 6) if (s is not None and math.isfinite(float(s.t))) else None
        seg = dict(self._active_segment)
        seg["sg_t_end"] = sg_t
        seg["end_reason"] = str(end_reason)
        seg["incomplete"] = bool(incomplete)
        self.segments.append(seg)
        self._active_segment = None

    def _trial_spec_for_global_idx(self, global_idx: int) -> dict | None:
        if global_idx < 0 or global_idx >= len(self.all_trials):
            return None
        merged: dict[str, Any] = {}
        if isinstance(self.protocol_spec, dict):
            if isinstance(self.protocol_spec.get("defaults"), dict):
                merged.update(self.protocol_spec["defaults"])
            raw_trials = self.protocol_spec.get("trials")
            if isinstance(raw_trials, list) and global_idx < len(raw_trials) and isinstance(raw_trials[global_idx], dict):
                merged.update(raw_trials[global_idx])
        merged.update(self.all_trials[global_idx])
        return merged

    def _save_gui_state(self, patch: dict) -> None:
        if callable(self._on_gui_state_save) and isinstance(patch, dict):
            try:
                self._on_gui_state_save(patch)
            except Exception as exc:
                print(f"Warning: could not save GUI state: {exc}", file=sys.stderr)

    def set_options(self, opts: dict) -> None:
        """Update live GUI runtime options (`wake_motion`, `pause_between_blocks`, `audio_cues`, `grade_feedback`)."""
        if not isinstance(opts, dict):
            return
        saved_opts: dict[str, Any] = {}
        if "wake_motion" in opts:
            self.wake_motion = bool(opts["wake_motion"])
            saved_opts["wake_motion"] = self.wake_motion
            print(f"Option updated: Wake motion = {'ON' if self.wake_motion else 'OFF'}")
        if "start_delay_s" in opts:
            val = opts["start_delay_s"]
            if isinstance(val, bool):
                self.start_delay_s = 5.0 if val else 0.0
            else:
                try:
                    self.start_delay_s = max(0.0, float(val))
                except (TypeError, ValueError):
                    pass
            saved_opts["start_delay_s"] = self.start_delay_s
            print(f"Option updated: Start countdown = {self.start_delay_s:g} s")
        if "pause_between_blocks" in opts:
            self.pause_between_blocks = bool(opts["pause_between_blocks"])
            saved_opts["pause_between_blocks"] = self.pause_between_blocks
            print(f"Option updated: Pause between blocks = {'ON' if self.pause_between_blocks else 'OFF'}")
        if "hold_delsys_on_pause" in opts:
            self.hold_delsys_on_pause = bool(opts["hold_delsys_on_pause"])
            saved_opts["hold_delsys_on_pause"] = self.hold_delsys_on_pause
            print(f"Option updated: Hold Delsys on pause = {'ON' if self.hold_delsys_on_pause else 'OFF'}")
            if not self.hold_delsys_on_pause and self._get_start_code() == 3:
                self._set_start_code(0)
        if "audio_cues" in opts:
            self.audio_cues = bool(opts["audio_cues"])
            saved_opts["audio_cues"] = self.audio_cues
            if self.cue_scheduler is not None and hasattr(self.cue_scheduler, "enabled"):
                self.cue_scheduler.enabled = bool(self.audio_cues and not self.no_audio)
            print(f"Option updated: Audio cues = {'ON' if self.audio_cues else 'OFF'}")
        if "grade_feedback" in opts:
            self.grade_feedback = bool(opts["grade_feedback"])
            saved_opts["grade_feedback"] = self.grade_feedback
            print(f"Option updated: Trial grades = {'ON' if self.grade_feedback else 'OFF'}")
        if "compensate_forces" in opts:
            self.compensate_forces = bool(opts["compensate_forces"])
            saved_opts["compensate_forces"] = self.compensate_forces
            print(f"Option updated: Live compensated forces = {'ON' if self.compensate_forces else 'OFF'}")
        if saved_opts:
            self._save_gui_state({"options": saved_opts})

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
        """True when idle/done and platform is ready or knelt (never while moving, held, running, or measuring CoP)."""
        if self.relay is not None and self.platform_mode in ("kneeling", "lifting", "held"):
            return False
        if self._wake_token is not None or self._start_countdown_deadline is not None:
            return False
        if self.pause_requested or self._pausing_for_block_idx is not None:
            return False
        if self.cop_est is not None and self.cop_est.active:
            return False
        if self._get_start_code() in (1, 2):
            return False
        s = self.rx.last
        if s is not None and int(s.state) not in (S_IDLE, S_DONE):
            return False
        return True

    def can_kneel(self) -> bool:
        """True when the hexapod is ready at home (idle/paused/done) or held mid-height."""
        if self.relay is None or not hasattr(self.relay, "request_kneel"):
            return False
        if self.relay.fault:
            return False
        pm = self.platform_mode
        if pm == "held":
            return True
        if pm != "ready":
            return False
        if self._wake_token is not None or self._start_countdown_deadline is not None:
            return False
        if self.pause_requested or self._pausing_for_block_idx is not None:
            return False
        if self.cop_est is not None and self.cop_est.active:
            return False
        if self.cmd.start_flag:
            return False
        s = self.rx.last
        if s is not None and int(s.state) not in (S_IDLE, S_DONE):
            return False
        return True

    def can_ready_position(self) -> bool:
        """True when the hexapod is knelt/parked or held mid-height and can lift back to home."""
        if self.relay is None or not hasattr(self.relay, "request_ready_position"):
            return False
        if self.relay.fault:
            return False
        return self.platform_mode in ("knelt", "held")

    def kneel(self) -> bool:
        """Lower the hexapod smoothly to park height and park (staying connected for rest/dismount)."""
        if not self.can_kneel():
            self.status = "Kneel blocked: only allowed while idle, paused, or done"
            print(self.status)
            return False
        if not self.no_audio:
            try:
                audio.beep(520.0, 140)
            except Exception:
                pass
        self._kneel_token = int(self.relay.request_kneel())
        self.status = "Hexapod kneeling (lowering to park)..."
        print("Kneel requested: smoothly lowering to park height")
        return True

    def ready_position(self) -> bool:
        """Lift the hexapod smoothly from park/held height back to ready position (0, 0, 0)."""
        if not self.can_ready_position():
            self.status = "Ready Position ignored: platform is not knelt or held"
            print(self.status)
            return False
        pose = getattr(self.relay, "pose", None)
        if pose is not None and lm.is_kneel_button_pressed(pose[2]):
            self.status = "Cannot lift: release the yellow KNEEL button on the PS-SBR remote first"
            print(self.status)
            return False
        if not self.no_audio:
            try:
                audio.beep(780.0, 140)
            except Exception:
                pass
        self._lift_token = int(self.relay.request_ready_position())
        self.status = "Hexapod lifting to ready position..."
        print("Ready Position requested: smoothly lifting to home (0, 0, 0)")
        return True

    def toggle_kneel(self) -> bool:
        """Toggle between Kneel and Ready Position based on current platform_mode."""
        pm = self.platform_mode
        if pm in ("knelt", "held"):
            return self.ready_position()
        if pm == "ready":
            return self.kneel()
        return False

    def can_pause(self) -> bool:
        """True while a protocol is actively running and platform is ready."""
        if self.platform_locked:
            return False
        if self._wake_token is not None:
            return False
        if self.pause_requested or self._pausing_for_block_idx is not None:
            return False
        if self.cop_est is not None and self.cop_est.active:
            return False
        s = self.rx.last
        st = None if s is None else int(s.state)
        return bool(self.cmd.start_flag or (st is not None and st in _ACTIVE_TTL_STATES))

    def pause(self) -> bool:
        """Mid-block pause via FSM-native start_code = 2 (finish current trial, glide home, idle).

        - In S_PRE_COP / S_HOMED: FSM aborts (gliding home if at a stationkeep offset) -> IDLE without perturbation.
        - In S_MOVETGT / S_WAIT_COP: FSM finishes the full CoP recovery (never cut short), glides home -> IDLE.
        - In S_RETURN: FSM finishes the glide/return -> IDLE.
        """
        if not self.can_pause():
            self.status = "Pause ignored: no protocol is currently running"
            print(self.status)
            return False
        s = self.rx.last
        st = int(s.state) if s is not None else S_IDLE
        cur_trial = max(1, int(s.trial)) if s is not None else 1
        self.pause_requested = True
        self._pausing_for_block_idx = None
        self._reset_full_on_idle = False
        self._set_start_code(2)
        if st in (S_PRE_COP, S_HOMED, S_IDLE):
            self.status = "Pausing (cancelling pre-perturbation wait)..."
        elif st == S_RETURN:
            self.status = "Pausing after current trial returns home..."
        else:
            self.status = "Pausing: finishing current trial recovery and returning home..."
        print(
            f"Pause requested in {packet.STATES.get(st, st)} "
            f"(trial {self.active_start_idx + cur_trial}/{len(self.all_trials)}): sent start_code=2"
        )
        return True

    def _restore_full_protocol(self) -> None:
        """Restore the full trial list (from Trial 1) onto Speedgoat after a full Stop/abort."""
        changed = (self.active_start_idx != 0) or (len(self.trials) != len(self.all_trials))
        self._set_start_code(0)
        self.trials = list(self.all_trials)
        self.active_start_idx = 0
        self.active_block_idx = 0
        self.paused_between_blocks = False
        self.paused_mid_run = False
        self.pause_requested = False
        self._pausing_for_block_idx = None
        self._highest_active_local_trial = 0
        self._reset_full_on_idle = False
        self.expected = command.table_sum(self.trials, self.home_xyz_mm)
        self.started = False
        self.done_at = None
        if changed and self.trial_queue is not None:
            self.trial_queue.put(list(self.all_trials))

    def set_subject(self, raw_subject: dict) -> dict:
        """Update subject metadata (name, height_cm, leg_length_cm) and persist to raw_dir."""
        self.subject = normalize_subject_metadata(raw_subject)
        if self.subject_out_path is not None:
            try:
                self.subject_out_path.write_text(json.dumps(self.subject, indent=2) + "\n", encoding="utf-8")
            except OSError:
                pass
        if self.active_accel_cal is None:
            self._try_autoload_subject_cal()
        return dict(self.subject)

    def _cal_target_dir(self) -> Path | None:
        if self._base_out_dir is not None:
            return resolve_session_dir(self._base_out_dir, self._date_str, self.subject.get("name"), flat=self._flat_out)
        if self._state_bin_path is not None:
            return self._state_bin_path.parent
        return None

    def _try_autoload_subject_cal(self) -> None:
        """If today's subject folder already has an accel_cal_*.json, activate it for live Scope."""
        target_dir = self._cal_target_dir()
        if target_dir is None or not target_dir.is_dir():
            return
        found = accel_cal.find_calibration_jsons(target_dir)
        if not found:
            return
        newest = found[-1]
        try:
            loaded = accel_cal.load_calibration_json(newest)
            if isinstance(loaded, dict) and "S_ms2_per_v" in loaded and "K_total" in loaded:
                lag_ms = loaded.get("pose_lag_ms")
                with self._cal_lock:
                    self.active_accel_cal = loaded
                    self.accel_cal_status = {
                        "status": "OK",
                        "label": f"Cal: loaded (Δt {lag_ms}ms)" if lag_ms is not None else "Cal: loaded",
                        "detail": f"Loaded existing calibration {newest.name} (Δt_pose={lag_ms} ms)",
                        "pose_lag_ms": int(lag_ms) if lag_ms is not None else None,
                        "path": str(newest),
                    }
        except Exception:
            pass

    @staticmethod
    def _current_fz_total(s) -> float:
        if s is None:
            return 0.0
        fz_pkt = float(getattr(s, "fz_total", 0.0))
        fz_ai = (float(getattr(s, "ai3", 0.0)) + float(getattr(s, "ai9", 0.0))) * float(forces.GAINS[2])
        vals = [abs(v) for v in (fz_pkt, fz_ai) if math.isfinite(v)]
        return max(vals) if vals else 0.0

    def can_cal_accel(self) -> bool:
        """True when idle & ready to launch the optional unloaded accelerometer calibration sweep."""
        if self.platform_locked:
            return False
        if not self.can_load_protocol():
            return False
        if self._cal_running or self._cal_auto_start_pending:
            return False
        s = self.rx.last
        if s is None:
            return False
        relay_ok = self.relay is None or (
            self.relay.ready and not self.relay.fault and not self.relay.blind and self.platform_mode == "ready"
        )
        return bool(relay_ok)

    def start_accel_cal(self, dash_srv=None) -> tuple[bool, str]:
        """Load & run `experiments/accel_cal_sweep.json` (unloaded empty-plate safety interlock)."""
        if not self.can_cal_accel():
            msg = (
                "Cal Accel blocked: lift platform to Ready Position first"
                if self.platform_locked
                else ("Cal Accel already in progress" if (self._cal_running or self._cal_auto_start_pending)
                      else "Cal Accel blocked: only allowed while idle/done and ready")
            )
            self.status = msg
            print(msg)
            return False, msg

        fz_now = self._current_fz_total(self.rx.last)
        if fz_now >= 100.0:
            msg = f"Cal Accel blocked: empty force plates required (Fz = {fz_now:.0f} N >= 100 N)"
            self.status = msg
            print(msg)
            return False, msg

        cal_proto = protocol.builtin_protocol_dir() / "accel_cal_sweep.json"
        if not cal_proto.is_file():
            msg = f"Cal Accel failed: {cal_proto} not found"
            self.status = msg
            print(msg)
            return False, msg

        prev_path = self.protocol_path
        if prev_path and not accel_cal.is_calibration_protocol(self.protocol_name, self.protocol_spec):
            self._cal_prev_protocol_path = prev_path
        else:
            self._cal_prev_protocol_path = None

        ok, msg = self.reload_protocol(cal_proto)
        if not ok:
            self._cal_prev_protocol_path = None
            return False, msg

        if dash_srv is not None:
            dash_srv.protocol_name = self.protocol_name
            dash_srv.protocol_path = self.protocol_path

        self._cal_auto_start_pending = True
        self._cal_sweep_start_sg_t = None
        self._cal_sweep_done_handled = False
        self.status = "Cal Accel: uploading sweep to Speedgoat..."
        print("Cal Accel: sweep queued — will start automatically once Speedgoat confirms table")
        return True, self.status

    def _trigger_live_accel_cal(self, start_sg_t: float | None, end_sg_t: float | None) -> None:
        """Spawn a background thread to compute, save, compare, and activate accelerometer calibration."""
        with self._cal_lock:
            if self._cal_running:
                return
            self._cal_running = True
            self.accel_cal_status = {
                "status": "RUNNING",
                "label": "Cal: computing...",
                "detail": "Computing accelerometer calibration from just-completed sweep...",
                "pose_lag_ms": None,
                "path": "",
            }
        prev_proto = self._cal_prev_protocol_path
        self._cal_prev_protocol_path = None
        proto_name = self.protocol_name or "accel_cal_sweep"
        state_bin = self._state_bin_path
        relay_bin = self._relay_bin_path
        flush_wait = self._cal_flush_wait_s

        def _worker():
            try:
                if flush_wait > 0.0:
                    time.sleep(flush_wait)
                if state_bin is not None and state_bin.is_file():
                    cal = accel_cal.calibrate_from_raw_streams(
                        state_bin,
                        relay_bin,
                        sg_t_start=start_sg_t,
                        sg_t_end=end_sg_t,
                        protocol_name=proto_name,
                    )
                else:
                    snap_fn = getattr(self.rx, "snapshot", None)
                    arr = snap_fn() if callable(snap_fn) else None
                    if arr is None or len(arr) < 200:
                        raise ValueError("No state stream data available for live calibration")
                    col = {f: i for i, f in enumerate(packet.FIELDS)}
                    t_all = arr[:, col["t"]].astype(float)
                    mask = [True] * len(t_all)
                    if start_sg_t is not None:
                        mask = [m and (tv >= float(start_sg_t) - 1.0) for m, tv in zip(mask, t_all)]
                    if end_sg_t is not None:
                        mask = [m and (tv <= float(end_sg_t) + 1.0) for m, tv in zip(mask, t_all)]
                    import numpy as _np
                    m_arr = _np.asarray(mask, dtype=bool)
                    cal = accel_cal.calibrate_from_arrays(
                        t_all[m_arr],
                        arr[m_arr],
                        list(packet.FIELDS),
                        source_label=proto_name,
                        protocol_name=proto_name,
                    )

                target_dir = self._cal_target_dir()
                if target_dir is None:
                    target_dir = protocol.default_data_dir() / "expt" / session_folder_name(
                        self._date_str, self.subject.get("name")
                    )
                target_dir.mkdir(parents=True, exist_ok=True)

                existing = accel_cal.find_calibration_jsons(target_dir)
                comp = None
                pre_path = None
                with self._cal_lock:
                    session_first = Path(self.accel_cal_files[0]) if self.accel_cal_files else None
                if session_first is not None and session_first.is_file():
                    pre_path = session_first
                elif existing:
                    # Compare against the newest prior calibration in this folder (not a stale file from an earlier setup)
                    pre_path = existing[-1]
                if pre_path is not None:
                    try:
                        pre = accel_cal.load_calibration_json(pre_path)
                        comp = accel_cal.compare_calibrations(pre, cal)
                    except Exception as exc:
                        print(f"Cal Accel pre/post comparison skipped: {exc}", file=sys.stderr)
                        comp = None

                cal_stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
                out_json = target_dir / f"accel_cal_{cal_stamp}.json"
                # Ensure uniqueness if two calibrations run within the same second (e.g. unit tests)
                suffix_n = 1
                while out_json.exists():
                    out_json = target_dir / f"accel_cal_{cal_stamp}_{suffix_n}.json"
                    suffix_n += 1
                out_svg = out_json.with_suffix(".svg")

                clean_cal = accel_cal.strip_cal_diagnostics(cal)
                if comp is not None and pre_path is not None:
                    clean_cal["compared_against"] = str(pre_path)
                    clean_cal["pre_vs_post"] = comp
                accel_cal.save_calibration_json(clean_cal, out_json)
                try:
                    accel_cal.plot_calibration(cal, out_svg, comparison=comp)
                except Exception as plot_exc:
                    print(f"Cal Accel plot warning: {plot_exc}", file=sys.stderr)

                print(accel_cal.format_calibration_summary(cal, comp))
                print(f"Saved live accel calibration: {out_json}")

                mh = cal.get("mount_health") or {}
                mh_status = str(mh.get("status") or "OK")
                mh_issues = list(mh.get("issues") or [])
                mh_suffix = f" | MOUNT {mh_status}: {mh_issues[0]}" if mh_issues else ""

                if comp is not None:
                    badge_status = str(comp["status"])
                    label = f"Cal: {badge_status} (Δθ {comp['max_angle_shift_deg']:.1f}°)"
                    if mh_status == "FAIL" and badge_status != "FAIL":
                        badge_status = "FAIL"
                        label = "Cal: FAIL (loose mount)"
                    elif mh_status == "WARN" and badge_status == "PASS":
                        badge_status = "WARN"
                        label = f"Cal: WARN (mount wiggle, Δθ {comp['max_angle_shift_deg']:.1f}°)"
                    detail = (
                        f"Accel cal {badge_status} vs pre: Δθ={comp['max_angle_shift_deg']:.2f}°, "
                        f"Δgain={comp['max_gain_drift_pct']:.1f}%, Δt={cal['pose_lag_ms']} ms{mh_suffix} — {out_json.name}"
                    )
                else:
                    r2_vals = [v for v in (cal.get("pose_fit_r2") or {}).values() if v is not None]
                    r2_str = f", R²={min(r2_vals):.3f}" if r2_vals else ""
                    badge_status = "OK" if cal.get("unloaded", True) else "WARN"
                    label = f"Cal: {badge_status} (Δt {cal['pose_lag_ms']}ms)"
                    if mh_status == "FAIL":
                        badge_status = "FAIL"
                        label = "Cal: FAIL (loose mount)"
                    elif mh_status == "WARN" and badge_status == "OK":
                        badge_status = "WARN"
                        label = "Cal: WARN (mount wiggle)"
                    detail = (
                        f"Accel cal {badge_status}: Δt_pose={cal['pose_lag_ms']} ms, "
                        f"RMS={cal['pose_fit_rms_mm']:.2f} mm{r2_str}{mh_suffix} — {out_json.name}"
                    )

                with self._cal_lock:
                    self.active_accel_cal = clean_cal
                    self.accel_cal_files.append(str(out_json))
                    self.accel_cal_status = {
                        "status": badge_status,
                        "label": label,
                        "detail": detail,
                        "pose_lag_ms": int(cal["pose_lag_ms"]),
                        "path": str(out_json),
                    }
                    self._cal_pending_status = detail
                    self._cal_restore_path_ready = prev_proto
                    self._cal_running = False
            except Exception as exc:
                err_msg = f"Cal Accel failed: {exc}"
                print(err_msg, file=sys.stderr)
                with self._cal_lock:
                    self.accel_cal_status = {
                        "status": "ERROR",
                        "label": "Cal: ERROR",
                        "detail": str(exc),
                        "pose_lag_ms": None,
                        "path": "",
                    }
                    self._cal_pending_status = err_msg
                    self._cal_restore_path_ready = prev_proto
                    self._cal_running = False

        self._cal_thread = threading.Thread(target=_worker, daemon=True, name="accel-cal-worker")
        self._cal_thread.start()

    def reload_protocol(self, path_str: str | Path) -> tuple[bool, str]:
        """Force-reload a protocol JSON from disk and push its trial table to Speedgoat.

        Permitted when idle/done and platform is ready (same home, or protocol omits home_xyz_mm)
        or knelt (any valid home_xyz_mm — relay lifts to the new home on Ready Position).
        """
        if not self.can_load_protocol():
            msg = (
                "Protocol reload blocked: lift platform to Ready Position first"
                if self.platform_locked
                else "Protocol reload blocked: stop the running protocol first"
            )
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

        spec_home = _spec_home_xyz(new_spec)
        effective_home = spec_home if spec_home is not None else self.home_xyz_mm
        if (
            spec_home is not None
            and _homes_differ(spec_home, self._relay_home_xyz_mm)
            and self.relay is not None
            and self.platform_mode not in ("knelt", "init")
        ):
            msg = "Kneel first to change home height"
            self.status = msg
            print(msg)
            return False, msg

        bad_rows = [k for k, r in enumerate(new_trials, 1) if not command.row_ok(r, effective_home)]
        if bad_rows:
            msg = f"Protocol {resolved.name} has invalid rows for home {list(effective_home)}: {bad_rows[:5]}"
            self.status = msg
            print(msg)
            return False, msg

        self._set_start_code(0)
        self.home_xyz_mm = effective_home
        if self.relay is None:
            self._relay_home_xyz_mm = effective_home
        self._sync_cmd_home()
        self.all_trials = list(new_trials)
        self.trials = list(new_trials)
        self.block_spans = protocol.extract_block_spans(new_spec)
        self.active_start_idx = 0
        self.active_block_idx = 0
        self.paused_between_blocks = False
        self.paused_mid_run = False
        self.pause_requested = False
        self._pausing_for_block_idx = None
        self._highest_active_local_trial = 0
        self._reset_full_on_idle = False
        self._stopped_mid_trial = False
        self._wake_token = None
        self.expected = command.table_sum(self.trials, self.home_xyz_mm)
        self.protocol_name = new_name
        self.protocol_path = str(resolved.resolve())
        self.protocol_spec = new_spec
        self.audio_cues = _protocol_has_audio_cues(new_spec)
        self.grade_feedback = _protocol_has_grade_feedback(new_spec)
        if self.cue_scheduler is not None:
            if hasattr(self.cue_scheduler, "default_cues"):
                new_cues = new_spec.get("cues") if isinstance(new_spec, dict) else None
                self.cue_scheduler.default_cues = dict(new_cues) if isinstance(new_cues, dict) else {}
            if hasattr(self.cue_scheduler, "enabled"):
                self.cue_scheduler.enabled = bool(self.audio_cues and not self.no_audio)
            if hasattr(self.cue_scheduler, "reset"):
                self.cue_scheduler.reset()
        self.last_grade = None
        self._active_trial_onset_sg_t = None
        self._active_trial_arrival_sg_t = None
        self._active_trial_global_num = None
        self._active_trial_graded = False
        self._cal_sweep_start_sg_t = None
        self._cal_sweep_done_handled = False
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
        if not accel_cal.is_calibration_protocol(new_name, new_spec):
            self._save_gui_state({"protocol_path": self.protocol_path})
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
        if self.platform_locked:
            self.status = "Measure CoP blocked: lift platform to Ready Position first"
            print(self.status)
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
        if self.platform_locked:
            return False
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

    def start(self, *, skip_delay: bool = False):
        if self.platform_locked:
            self.status = "Start blocked: lift platform to Ready Position first"
            print(self.status)
            return
        if self._start_countdown_deadline is not None:
            self.status = "Start countdown already in progress..."
            return
        if self._wake_token is not None:
            self.status = "Wake motion in progress..."
            return
        if self.cop_est is not None and self.cop_est.active:
            self.status = "Wait for CoP measurement to finish (or press Stop to cancel)"
            print(self.status)
            return
        s = self.rx.last
        relay_ok = self.relay is None or (self.relay.ready and not self.relay.fault and not self.relay.blind and self.platform_mode == "ready")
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
        if (
            not skip_delay
            and self.start_delay_s > 0.0
            and not accel_cal.is_calibration_protocol(self.protocol_name, self.protocol_spec)
        ):
            self._start_countdown_deadline = time.perf_counter() + self.start_delay_s
            sec0 = max(1, int(math.ceil(self.start_delay_s)))
            self._start_countdown_last_sec = sec0
            if not self.no_audio:
                try:
                    audio.play_beep(660.0, 90)
                except Exception:
                    pass
            self.status = f"Starting in {sec0} s — get into position (Stop to cancel)"
            print(f"Start countdown: {self.start_delay_s:g} s (press Stop to cancel)")
            return
        if self.unpause_check():
            return
        is_cal_proto = accel_cal.is_calibration_protocol(self.protocol_name, self.protocol_spec)
        if not is_cal_proto:
            fz_now = self._current_fz_total(s)
            if self._person_expected:
                if fz_now < self._person_fz_min_N:
                    self.status = (
                        f"Start blocked: CoP measured a person (Fz {fz_now:.0f} N < {self._person_fz_min_N:.0f} N) — "
                        "step onto plates or re-measure CoP unloaded"
                    )
                    print(self.status)
                    return
            elif self.cop_est is None or self.cop_est.result is None:
                if fz_now >= 150.0:
                    self._person_expected = True
                    self._person_fz_min_N = max(100.0, 0.35 * fz_now)
                    print(f"Person-present guard auto-armed (Fz {fz_now:.0f} N -> step-off stop < {self._person_fz_min_N:.0f} N)")
        self._step_off_since = None
        resuming = self.paused_between_blocks or self.paused_mid_run
        if self.cop_baseline_stale:
            print("Note: CoP baseline was marked stale after Kneel->Ready (Speedgoat cop_center_auto re-centres on Start/Resume)")
            self.cop_baseline_stale = False
        self.paused_between_blocks = False
        self.paused_mid_run = False
        self.pause_requested = False
        self._pausing_for_block_idx = None
        self._highest_active_local_trial = 0
        self._reset_full_on_idle = False
        self._stopped_mid_trial = False
        self._cal_sweep_start_sg_t = None
        self._cal_sweep_done_handled = False
        self._begin_segment()
        self._set_start_code(1)
        self.started, self.done_at = True, None
        print("Resume sent" if resuming else "Start sent")

    def stop(self):
        # 1. Stop during a Kneel / Ready Position transition aborts into HELD mode safely
        if self.relay is not None and self.platform_mode in ("kneeling", "lifting"):
            if hasattr(self.relay, "cancel_platform_transition"):
                self.relay.cancel_platform_transition()
            self._kneel_token = None
            self._lift_token = None
            self.status = "Platform transition held — choose Ready Position or Kneel"
            print(self.status)
            return
        # 2. Stop during Start countdown cancels countdown cleanly (keeps paused resume point intact)
        if self._start_countdown_deadline is not None:
            self._start_countdown_deadline = None
            self._start_countdown_last_sec = None
            self.status = "Start countdown cancelled"
            print("Start countdown cancelled")
            return
        # 3. Stop during wake motion cancels wake (keeps any paused resume point intact)
        if self._wake_token is not None:
            self._wake_token = None
            self._wake_is_cal_heave = False
            self._cal_auto_start_pending = False
            self.status = "Wake motion cancelled"
            print("Wake motion cancelled before Start")
            return
        # 3. Stop during CoP measurement cancels CoP
        if self.cop_est is not None and self.cop_est.active:
            self.cop_est.cancel()
            return
        # 4. Full Stop / Abort: end active run immediately (start_code = 0) or abandon paused state and reset to full protocol
        self._pausing_for_block_idx = None
        self.pause_requested = False
        self._cal_auto_start_pending = False
        self._cal_sweep_start_sg_t = None
        self._cal_prev_protocol_path = None
        s = self.rx.last
        actively_running = bool(self._get_start_code() in (1, 2) or (s is not None and int(s.state) not in _TERMINAL_STATES))
        if actively_running:
            self._set_start_code(0)
            self.paused_between_blocks = False
            self.paused_mid_run = False
            self._stopped_mid_trial = True
            if self.active_start_idx > 0 or len(self.trials) != len(self.all_trials):
                self._reset_full_on_idle = True
            print("Stop sent (start_code=0): the Speedgoat returns home, then idles")
        elif (
            self.paused_between_blocks
            or self.paused_mid_run
            or self.active_start_idx > 0
            or len(self.trials) != len(self.all_trials)
            or self._get_start_code() == 3
        ):
            self._set_start_code(0)
            self._restore_full_protocol()
            self.status = "Stopped — reset to full protocol (press Start to begin fresh)"
            print(self.status)

    def _enter_block_pause(self, next_block_idx: int) -> None:
        """Load the next block's remaining trials onto Speedgoat and pause for Resume."""
        self._close_segment("block_pause", incomplete=False)
        prev_name = self.block_spans[next_block_idx - 1]["name"] if next_block_idx > 0 else "block"
        nxt = self.block_spans[next_block_idx]
        remaining = list(self.all_trials[nxt["start"]:])
        bad_rows = [k for k, r in enumerate(remaining, 1) if not command.row_ok(r, self.home_xyz_mm)]
        if bad_rows:
            self._set_start_code(0)
            self.status = f"Block pause staging failed: invalid rows {bad_rows[:5]} for home {list(self.home_xyz_mm)}"
            print(self.status, file=sys.stderr)
            self.pause_requested = False
            self._pausing_for_block_idx = None
            self.started = False
            return
        self.trials = remaining
        self.active_start_idx = nxt["start"]
        self.active_block_idx = next_block_idx
        self.expected = command.table_sum(self.trials, self.home_xyz_mm)
        self.paused_between_blocks = True
        self.paused_mid_run = False
        self.pause_requested = False
        self._pausing_for_block_idx = None
        self._highest_active_local_trial = 0
        self.started = False
        self.done_at = None
        self._set_start_code(3 if self.hold_delsys_on_pause else 0)
        if self.trial_queue is not None:
            self.trial_queue.put(list(remaining))
        self.status = (
            f"Paused after '{prev_name}' ({next_block_idx}/{len(self.block_spans)}) — "
            f"press Resume for '{nxt['name']}' ({nxt['n_trials']} trials)"
        )
        print(self.status)

    def _enter_mid_run_pause(self, s) -> None:
        """Stage remaining trials from resume_idx verbatim onto Speedgoat and enter mid-run paused state."""
        self._close_segment("paused", incomplete=False)
        # Resume index = 1 + highest 0-based local trial seen in MOVETGT/WAIT_COP since Start
        # (equivalently active_start_idx + highest 1-based local trial seen in MOVETGT/WAIT_COP).
        next_global = self.active_start_idx + self._highest_active_local_trial
        self.pause_requested = False
        self._highest_active_local_trial = 0
        if next_global >= len(self.all_trials):
            self._set_start_code(0)
            self.paused_mid_run = False
            self.paused_between_blocks = False
            self.started = False
            self.done_at = self.done_at or time.perf_counter()
            self.status = "done"
            print("All trials completed during pause")
            return
        remaining = list(self.all_trials[next_global:])
        bad_rows = [k for k, r in enumerate(remaining, 1) if not command.row_ok(r, self.home_xyz_mm)]
        if bad_rows:
            self._set_start_code(0)
            self.status = f"Resume blocked: staged rows {bad_rows[:5]} failed safety check for home {list(self.home_xyz_mm)}"
            print(self.status, file=sys.stderr)
            self.started = False
            return
        self.trials = remaining
        self.active_start_idx = next_global
        span = self._find_span_for_global_trial(next_global)
        if span is not None:
            self.active_block_idx = max(0, int(span["index"]) - 1)
        self.expected = command.table_sum(self.trials, self.home_xyz_mm)
        self.paused_mid_run = True
        self.paused_between_blocks = False
        self.started = False
        self.done_at = None
        self._set_start_code(3 if self.hold_delsys_on_pause else 0)
        if self.trial_queue is not None:
            self.trial_queue.put(list(remaining))
        self.status = (
            f"Paused — press Resume for Trial {next_global + 1}/{len(self.all_trials)} "
            f"({len(remaining)} left)"
        )
        print(self.status)

    def _call_cue_scheduler(self, st: int, trial_idx: int, t_state: float, sg_t: float, tspec: dict | None, entry_sg_t: float) -> None:
        fn = self.cue_scheduler.on_state
        try:
            sig = inspect.signature(fn)
            params = sig.parameters
            accepts_entry = "entry_sg_t" in params or any(p.kind == inspect.Parameter.VAR_KEYWORD for p in params.values())
        except (TypeError, ValueError):
            accepts_entry = False
        if accepts_entry:
            fn(st, trial_idx, t_state, sg_t, tspec, entry_sg_t=entry_sg_t)
        else:
            fn(st, trial_idx, t_state, sg_t, tspec)

    def _call_grade_fn(
        self,
        seg,
        onset_sg_t: float,
        *,
        arrival_sg_t: float | None,
        return_sg_t: float | None,
        trial_num: int,
        trial_spec: dict | None,
        cop_baseline_mm,
    ):
        fn = self._grade_fn
        try:
            sig = inspect.signature(fn)
            params = sig.parameters
            has_varkw = any(p.kind == inspect.Parameter.VAR_KEYWORD for p in params.values())
        except (TypeError, ValueError):
            params = {}
            has_varkw = False
        kwargs: dict[str, Any] = {
            "trial_num": trial_num,
            "trial_spec": trial_spec,
            "cop_baseline_mm": cop_baseline_mm,
        }
        if has_varkw or "arrival_sg_t" in params:
            kwargs["arrival_sg_t"] = arrival_sg_t
        if has_varkw or "return_sg_t" in params:
            kwargs["return_sg_t"] = return_sg_t
        if has_varkw or "subject" in params:
            kwargs["subject"] = dict(self.subject) if isinstance(self.subject, dict) else None
        return fn(seg, onset_sg_t, **kwargs)

    def _speak_grade_droppable(self, text: str) -> None:
        if self.voice_engine is None or not text:
            return
        fn = self.voice_engine.speak
        try:
            sig = inspect.signature(fn)
            params = sig.parameters
            has_varkw = any(p.kind == inspect.Parameter.VAR_KEYWORD for p in params.values())
        except (TypeError, ValueError):
            params = {}
            has_varkw = False
        kwargs: dict[str, Any] = {}
        if has_varkw or "blocking" in params:
            kwargs["blocking"] = False
        if has_varkw or "priority" in params:
            kwargs["priority"] = 1
        if has_varkw or "droppable" in params:
            kwargs["droppable"] = True
        fn(text, **kwargs)

    def _poll_audio_and_grading(self, s) -> None:
        """Drive per-trial audio cue scheduler and post-trial balance grading (non-blocking)."""
        st = int(s.state)
        sg_t = float(s.t)
        t_state = float(s.t_state)
        if not (math.isfinite(sg_t) and math.isfinite(t_state)):
            self._prev_fsm_state = st
            return
        entry_sg_t = sg_t - max(0.0, t_state)
        local_trial = max(1, int(s.trial))
        global_idx = self.active_start_idx + local_trial - 1
        global_trial_num = global_idx + 1
        tspec = self._trial_spec_for_global_idx(global_idx)

        # 1. Grade on WAIT_COP exit (first packet after active onset where state leaves
        #    {MOVETGT, WAIT_COP} OR local trial changed — identical for return_always & stationkeep!).
        #    Run BEFORE cue_scheduler so that if the next trial already entered S_HOMED,
        #    cue_scheduler.on_state() flushes droppable feedback before Beep 1.
        wait_cop_exited = (
            self._active_trial_onset_sg_t is not None
            and self._active_trial_global_num is not None
            and not self._active_trial_graded
            and ((st not in (S_MOVETGT, S_WAIT_COP)) or (global_trial_num != self._active_trial_global_num))
        )
        if (
            wait_cop_exited
            and st != S_FAULT
            and self._grade_fn is not None
            and self.grade_feedback
            and not self._stopped_mid_trial
        ):
            self._active_trial_graded = True
            onset_t = self._active_trial_onset_sg_t
            arrival_t = self._active_trial_arrival_sg_t
            return_t = entry_sg_t
            graded_num = self._active_trial_global_num
            graded_spec = self._trial_spec_for_global_idx(graded_num - 1)
            snap_fn = getattr(self.rx, "snapshot", None)
            seg = snap_fn(6000) if callable(snap_fn) else None
            if seg is not None and len(seg) > 0:
                cop_base = None if self.cop_baseline_stale else (self.cop_est.center_mm if self.cop_est is not None else None)
                try:
                    res = self._call_grade_fn(
                        seg,
                        onset_t,
                        arrival_sg_t=arrival_t,
                        return_sg_t=return_t,
                        trial_num=graded_num,
                        trial_spec=graded_spec,
                        cop_baseline_mm=cop_base,
                    )
                    if isinstance(res, dict):
                        entry = dict(res)
                        entry.setdefault("trial_num", graded_num)
                        entry.setdefault("onset_sg_t", round(float(onset_t), 6))
                        self.trial_grades.append(entry)
                        grade_lbl = str(entry.get("grade") or "")
                        score_val = entry.get("score")
                        spoken = str(entry.get("spoken_text") or "")
                        summary_info: dict[str, Any] = {}
                        try:
                            from uofc_hexa.expt import grading as _grading_mod
                            summary_info = _grading_mod.summarize_trial_grades(self.trial_grades)
                        except Exception:
                            summary_info = {}
                        self.grade_summary = summary_info
                        self.last_grade = {
                            "trial": graded_num,
                            "grade": grade_lbl,
                            "score": int(score_val) if score_val is not None else None,
                            "spoken_text": spoken,
                            "cop_deviation_nd": entry.get("cop_deviation_nd"),
                            "return_time_s": entry.get("t_settle_s"),
                            "mean_score": summary_info.get("mean_score"),
                            "sum_cop_mm": summary_info.get("sum_cop_deviation_mm"),
                            "sum_return_s": summary_info.get("sum_return_time_s"),
                            "n_graded": summary_info.get("n_graded"),
                        }
                        if not self.no_audio and spoken and grade_lbl not in ("Invalid", "Unloaded", "Quiet stance"):
                            if (
                                self.cue_scheduler is not None
                                and hasattr(self.cue_scheduler, "speak_grade_feedback")
                                and getattr(self.cue_scheduler, "enabled", True)
                            ):
                                try:
                                    self.cue_scheduler.speak_grade_feedback(graded_num, sg_t, spoken)
                                except Exception:
                                    pass
                            else:
                                if self.voice_engine is not None:
                                    try:
                                        self._speak_grade_droppable(spoken)
                                    except Exception:
                                        pass
                                if self.cue_scheduler is not None and hasattr(self.cue_scheduler, "record_grade_event"):
                                    try:
                                        self.cue_scheduler.record_grade_event(graded_num, sg_t, spoken)
                                    except Exception:
                                        pass
                                else:
                                    self._local_audio_events.append({
                                        "trial": graded_num,
                                        "kind": "grade",
                                        "sg_t": round(float(sg_t), 6),
                                        "host_t": time.monotonic(),
                                        "t_state": round(float(t_state), 4),
                                        "label": spoken,
                                    })
                        print(f"Trial {graded_num} grade: {grade_lbl}"
                              + (f" ({score_val})" if score_val is not None else ""))
                except Exception as exc:
                    print(f"trial grading error: {type(exc).__name__}: {exc}", file=sys.stderr)

        # 2. Per-trial audio cues (2 warning beeps + optional spoken direction cue; flushes droppable on HOMED entry)
        if self.cue_scheduler is not None and self.started and st in _ACTIVE_TTL_STATES:
            try:
                if hasattr(self.cue_scheduler, "enabled"):
                    self.cue_scheduler.enabled = bool(self.audio_cues and not self.no_audio)
                self._call_cue_scheduler(st, global_trial_num, t_state, sg_t, tspec, entry_sg_t)
            except Exception as exc:
                print(f"audio cue scheduler error: {type(exc).__name__}: {exc}", file=sys.stderr)

        # 3. Track perturbation onset (MOVETGT) and arrival (WAIT_COP) for post-trial grading
        if st == S_MOVETGT and (self._prev_fsm_state != S_MOVETGT or self._active_trial_global_num != global_trial_num):
            self._active_trial_onset_sg_t = entry_sg_t
            self._active_trial_arrival_sg_t = None
            self._active_trial_global_num = global_trial_num
            self._active_trial_graded = False
        elif st == S_WAIT_COP and self._active_trial_global_num == global_trial_num and self._active_trial_arrival_sg_t is None:
            self._active_trial_arrival_sg_t = entry_sg_t

        self._prev_fsm_state = st

    def poll(self):
        cop_msg = self.cop_est.poll(self.rx) if self.cop_est is not None else ""
        if (self.cop_est is not None and self.cop_est.result is not None
                and self.cop_est.result.get("measured_utc") != self._last_saved_cop_ts):
            self._last_saved_cop_ts = self.cop_est.result.get("measured_utc")
            self.cop_baseline_stale = False
            fz_meas = float(self.cop_est.result.get("fz_mean_N") or 0.0)
            if math.isfinite(fz_meas) and fz_meas >= 150.0:
                self._person_expected = True
                self._person_fz_min_N = max(100.0, 0.35 * fz_meas)
                print(f"Person-present guard ON (CoP Fz {fz_meas:.0f} N -> step-off stop < {self._person_fz_min_N:.0f} N)")
            else:
                self._person_expected = False
                self._person_fz_min_N = 100.0
                print(f"Unloaded test mode (CoP Fz {fz_meas:.0f} N < 150 N — empty-plate runs allowed)")
            if self.cop_out_path is not None:
                try:
                    self.cop_out_path.write_text(json.dumps(self.cop_est.result, indent=2) + "\n", encoding="utf-8")
                except OSError:
                    pass

        # Track Kneel/Held -> Ready transition to mark CoP baseline stale & sync relay's active home
        pm = self.platform_mode
        if self._prev_platform_mode in ("kneeling", "knelt", "lifting", "held") and pm == "ready":
            self.cop_baseline_stale = True
            self._relay_home_xyz_mm = self.home_xyz_mm
            print("Platform returned to Ready Position — CoP baseline marked stale (re-measure CoP recommended)")
        self._prev_platform_mode = pm

        s = self.rx.last
        if s is None:
            self.status = (f"no state packets on UDP {self.rx.sock.getsockname()[1]}"
                           + (f" ({self.rx.bad} bad: old model version?)" if self.rx.bad else ""))
            return
        st = int(s.state)

        # Track highest local trial that has entered active perturbation/recovery (for robust Pause->Resume)
        if self.started and st in (S_MOVETGT, S_WAIT_COP):
            loc_tr = max(1, int(s.trial))
            if loc_tr > self._highest_active_local_trial:
                self._highest_active_local_trial = loc_tr

        # Apply any finished background accelerometer calibration status & optional protocol restore on main thread
        with self._cal_lock:
            cal_msg = self._cal_pending_status
            cal_restore = self._cal_restore_path_ready
            self._cal_pending_status = None
            cal_running = self._cal_running
        if cal_restore:
            if not Path(cal_restore).is_file():
                with self._cal_lock:
                    self._cal_restore_path_ready = None
            elif self.can_load_protocol():
                with self._cal_lock:
                    self._cal_restore_path_ready = None
                ok_r, _ = self.reload_protocol(cal_restore)
                if ok_r and cal_msg:
                    cal_msg = f"{cal_msg} (restored {self.protocol_name})"
        if cal_msg:
            self.status = cal_msg

        # Track quiet-state aux channel baseline EMA so live calibrated Scope channels ignore slow warm-up drift
        if st in (S_IDLE, S_PRE_COP, S_HOMED):
            cur_aux = [float(getattr(s, "ai13", 0.0)), float(getattr(s, "ai14", 0.0)), float(getattr(s, "ai15", 0.0))]
            if all(math.isfinite(v) for v in cur_aux):
                if self._aux_baseline_v is None:
                    self._aux_baseline_v = cur_aux
                else:
                    alpha = 0.02
                    self._aux_baseline_v = [(1.0 - alpha) * b + alpha * v for b, v in zip(self._aux_baseline_v, cur_aux)]

        self._poll_audio_and_grading(s)

        # Track calibration sweep start timestamp & trigger automatic calibration on S_DONE
        is_cal_proto = accel_cal.is_calibration_protocol(self.protocol_name, self.protocol_spec)

        # Participant step-off safety guard: when a person is expected (from Measure CoP or loaded Start),
        # never allow the trial loop to continue silently if they step off the force plates.
        if self.started and self._person_expected and not is_cal_proto and not self._stopped_mid_trial and st in _ACTIVE_TTL_STATES:
            fz_now = self._current_fz_total(s)
            if fz_now < self._person_fz_min_N:
                now_m = time.monotonic()
                if self._step_off_since is None:
                    self._step_off_since = now_m
                elif (now_m - self._step_off_since) >= 0.25:
                    self._step_off_since = None
                    msg = f"Stopped: participant stepped off plates (Fz {fz_now:.0f} N < {self._person_fz_min_N:.0f} N)"
                    print(msg)
                    self.stop()
                    self.status = msg
                    return
            else:
                self._step_off_since = None
        else:
            self._step_off_since = None
        if is_cal_proto and self.started:
            if st in _ACTIVE_TTL_STATES and self._cal_sweep_start_sg_t is None and math.isfinite(float(s.t)):
                self._cal_sweep_start_sg_t = float(s.t)
                self._cal_sweep_done_handled = False
            elif st == S_DONE and not self._cal_sweep_done_handled:
                self._cal_sweep_done_handled = True
                self._set_start_code(0)
                end_t = float(s.t) if math.isfinite(float(s.t)) else None
                self._trigger_live_accel_cal(self._cal_sweep_start_sg_t, end_t)
                cal_running = True

        # Auto-start pending Cal Accel sweep once Speedgoat confirms the table is loaded
        if (
            self._cal_auto_start_pending
            and self.loaded(s)
            and st in (S_IDLE, S_DONE)
            and not self.platform_locked
            and self._wake_token is None
            and (self.cop_est is None or not self.cop_est.active)
        ):
            self._cal_auto_start_pending = False
            hv_spec = (self.protocol_spec or {}).get("heave_sweep") if isinstance(self.protocol_spec, dict) else None
            heave_enabled = True if not isinstance(hv_spec, dict) else bool(hv_spec.get("enabled", True))
            if heave_enabled and self.relay is not None and hasattr(self.relay, "request_heave_cal"):
                # Run unloaded vertical heave sweep first (configured by experiments/accel_cal_sweep.json) so accel_cal fits full 3x3 S!
                if math.isfinite(float(s.t)):
                    self._cal_sweep_start_sg_t = float(s.t)
                self._cal_sweep_done_handled = False
                self._wake_is_cal_heave = True
                self._wake_token = int(self.relay.request_heave_cal())
                hv_amp = float(hv_spec.get("amplitude_mm", 45.0)) if isinstance(hv_spec, dict) else 45.0
                self.status = f"Cal Accel: vertical heave sweep (±{hv_amp:g} mm)..."
                print("Cal Accel: running unloaded vertical heave sweep before horizontal sweep")
                return
            self.start(skip_delay=True)

        # Active pre-Start countdown (e.g. 5 s solo-testing delay to get into position)
        if self._start_countdown_deadline is not None:
            if self.platform_locked or (self.relay is not None and (self.relay.fault or self.relay.blind)):
                self._start_countdown_deadline = None
                self._start_countdown_last_sec = None
            else:
                rem = self._start_countdown_deadline - time.perf_counter()
                if rem <= 0.0:
                    self._start_countdown_deadline = None
                    self._start_countdown_last_sec = None
                    if not self.no_audio:
                        try:
                            audio.play_beep(990.0, 140)
                        except Exception:
                            pass
                    self.start(skip_delay=True)
                    if self._wake_token is not None:
                        return
                else:
                    sec_left = max(1, int(math.ceil(rem)))
                    if sec_left != self._start_countdown_last_sec:
                        self._start_countdown_last_sec = sec_left
                        if not self.no_audio:
                            try:
                                audio.play_beep(660.0, 80)
                            except Exception:
                                pass
                    self.status = f"Starting in {sec_left} s — get into position (Stop to cancel)"
                    return

        # Complete pending wake motion (or Cal Accel heave sweep) -> assert Start automatically
        if self._wake_token is not None:
            if self.relay is not None and (self.relay.fault or self.relay.blind or self.platform_locked):
                self._wake_token = None
                self._wake_is_cal_heave = False
            elif self.relay is None or int(self.relay.wake_ack) == self._wake_token:
                was_cal_heave = self._wake_is_cal_heave
                self._wake_token = None
                self._wake_is_cal_heave = False
                resuming = self.paused_between_blocks or self.paused_mid_run
                if self.cop_baseline_stale:
                    print("Note: CoP baseline was marked stale after Kneel->Ready (Speedgoat cop_center_auto re-centres on Start/Resume)")
                    self.cop_baseline_stale = False
                self.paused_between_blocks = False
                self.paused_mid_run = False
                self.pause_requested = False
                self._pausing_for_block_idx = None
                self._highest_active_local_trial = 0
                self._reset_full_on_idle = False
                self._stopped_mid_trial = False
                self._begin_segment()
                self._set_start_code(1)
                self.started, self.done_at = True, None
                print(
                    "Cal Accel heave sweep complete — starting horizontal sweep"
                    if was_cal_heave
                    else ("Wake motion complete — Resume sent" if resuming else "Wake motion complete — Start sent")
                )
            else:
                self.status = (
                    "Cal Accel: vertical heave sweep (±45 mm, ~4 s)..."
                    if self._wake_is_cal_heave
                    else "Wake motion: gentle heave (±5 mm, ~2 s)..."
                )
                return

        # Auto-pause between blocks via start_code = 2 as soon as the block's last trial is active
        # (in MOVETGT / WAIT_COP / RETURN so the last trial completes its perturbation & recovery,
        # glides home even in stationkeep mode, and idles cleanly before the next block).
        if (self.pause_between_blocks and self._get_start_code() == 1
                and self._pausing_for_block_idx is None
                and not self.pause_requested
                and len(self.block_spans) > 1
                and st in (S_MOVETGT, S_WAIT_COP, S_RETURN)):
            global_idx = self.active_start_idx + max(1, int(s.trial)) - 1
            cur_span = self._find_span_for_global_trial(global_idx)
            if (cur_span is not None
                    and cur_span["index"] < len(self.block_spans)
                    and global_idx == cur_span["end"] - 1):
                self._pausing_for_block_idx = cur_span["index"]  # 0-based index of the next block
                self._set_start_code(2)
                print(f"Block boundary reached on last trial of '{cur_span['name']}': sent start_code=2 to pause after return home")

        if self.relay is not None and self.relay.fault:
            self._set_start_code(0)
            self._close_segment("fault", incomplete=True)
            self.status = f"HEXAPOD RELAY FAULT, platform paused: {self.relay.fault}"
        elif self.relay is not None and self.relay.blind:
            # Finish the current trial, glide home and idle (start_code = 2 while active, 0 once idle)
            self._set_start_code(0 if st in _TERMINAL_STATES else 2)
            self.status = f"{self.relay.blind}: stopped after this trial; close the window to lower and park"
        elif self.relay is not None and pm == "kneeling":
            self._set_start_code(self._paused_start_code())
            self.status = "Hexapod kneeling (lowering to park)..."
        elif self.relay is not None and pm == "knelt":
            self._set_start_code(self._paused_start_code())
            self.status = "Hexapod parked (knelt) — press Ready Position to lift"
        elif self.relay is not None and pm == "held":
            self._set_start_code(self._paused_start_code())
            self.status = "Hexapod held mid-height — press Ready Position or Kneel"
        elif self.relay is not None and pm == "lifting":
            self._set_start_code(self._paused_start_code())
            self.status = "Hexapod lifting to ready position..."
        elif self.relay is not None and not self.relay.ready:
            self.status = "hexapod preparing (path check / lifting to home)..."
        elif int(s.n_rejected):
            self.status = f"Speedgoat REJECTED {int(s.n_rejected)} rows (limits): fix the protocol"
        elif not self.loaded(s):
            cmd_sent = int(getattr(self.cmd, "sent", 0) or 0)
            cmd_seq = float(getattr(s, "cmd_seq", 0.0) or 0.0)
            if cmd_sent >= 50 and cmd_seq <= 0.0 and int(s.n_loaded) == 0:
                self.status = "Speedgoat model ignores cmd v2: rebuild with build_expt_rt"
            else:
                self.status = f"loading table {int(s.n_loaded)}/{len(self.trials)}"
        elif st == S_FAULT:
            self._set_start_code(0)
            self._close_segment("fault", incomplete=True)
            self.status = "FAULT (host link lost): stop and restart the app on the Speedgoat"
        elif self.cop_est is not None and self.cop_est.active:
            self.status = cop_msg
        elif cal_running:
            self.status = "Cal Accel: computing calibration..."
        elif self.pause_requested and st in (S_IDLE, S_DONE):
            self._enter_mid_run_pause(s)
        elif self._pausing_for_block_idx is not None and st in (S_IDLE, S_DONE):
            self._enter_block_pause(self._pausing_for_block_idx)
        elif self._reset_full_on_idle and st in (S_IDLE, S_DONE):
            self._close_segment("stopped", incomplete=self._stopped_mid_trial)
            self._stopped_mid_trial = False
            self._restore_full_protocol()
            self.status = "stopped — reset to full protocol"
        elif self.pause_requested:
            self.status = "Pausing: finishing current trial recovery and returning home..."
        elif not self.started:
            if self.paused_mid_run:
                stale_note = " (re-measure CoP)" if self.cop_baseline_stale else ""
                self.status = (
                    f"Paused — press Resume for Trial {self.active_start_idx + 1}/{len(self.all_trials)} "
                    f"({len(self.trials)} left){stale_note}"
                )
            elif self.paused_between_blocks:
                nxt_lbl = self._next_block_label()
                stale_note = " (re-measure CoP)" if self.cop_baseline_stale else ""
                self.status = (
                    f"Paused between blocks — press Resume for {nxt_lbl}{stale_note}"
                    if nxt_lbl else f"Paused between blocks — press Resume{stale_note}"
                )
            else:
                if self.auto_start:
                    self.start(skip_delay=True)
                if cal_msg:
                    self.status = cal_msg
                elif self.cop_baseline_stale:
                    self.status = "Hexapod ready — CoP baseline stale; press Measure CoP or Start"
                elif self.cop_est is not None and self.cop_est.result is not None:
                    self.status = f"{cop_msg} — press Start"
                elif not str(self.status).startswith("Accel cal ") and not str(self.status).startswith("Cal Accel"):
                    self.status = "table loaded: press Measure CoP or Start"
        elif st == S_DONE or (st == S_IDLE and self._get_start_code() != 1):
            self._set_start_code(0)
            self._close_segment("done" if st == S_DONE else "stopped", incomplete=(st != S_DONE and self._stopped_mid_trial))
            self._stopped_mid_trial = False
            self.done_at = self.done_at or time.perf_counter()
            if cal_msg:
                self.status = cal_msg
            elif (
                self.status not in ("done", "stopped")
                and not str(self.status).startswith("Accel cal ")
                and not str(self.status).startswith("Cal Accel")
            ):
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
        start_countdown_s = (
            max(0.0, self._start_countdown_deadline - time.perf_counter())
            if self._start_countdown_deadline is not None
            else 0.0
        )
        counting_down = self._start_countdown_deadline is not None
        cop_baseline_mm = self.cop_est.center_mm if self.cop_est is not None else None
        pm = self.platform_mode
        platform_locked = self.platform_locked
        relay_ok = self.relay is None or (self.relay.ready and not self.relay.fault and not self.relay.blind and pm == "ready")
        st = None if s is None else int(s.state)
        pausing = bool(self.pause_requested or self._pausing_for_block_idx is not None)
        can_start = bool(
            s is not None
            and not platform_locked
            and not cop_measuring
            and not wake_active
            and not counting_down
            and not pausing
            and self.loaded(s)
            and st in (S_IDLE, S_DONE)
            and relay_ok
            and not self.cmd.start_flag
        )
        can_measure_cop = bool(
            self.cop_est is not None
            and s is not None
            and not platform_locked
            and not cop_measuring
            and not wake_active
            and not counting_down
            and not pausing
            and st in (S_IDLE, S_DONE)
            and not self.cmd.start_flag
        )
        running = bool(counting_down or wake_active or self.cmd.start_flag or (st is not None and st not in _TERMINAL_STATES))
        can_quit = pm not in ("kneeling", "lifting")
        with self._cal_lock:
            cal_running = bool(self._cal_running or self._cal_auto_start_pending)
            cal_status = dict(self.accel_cal_status) if isinstance(self.accel_cal_status, dict) else None
            active_cal = self.active_accel_cal
        cur_return_mode = 0
        if self.trials:
            loc_idx = max(0, min(len(self.trials) - 1, (int(s.trial) - 1) if s is not None else 0))
            cur_return_mode = int(round(float(self.trials[loc_idx].get("return_mode", 0))))
        return {
            "status": self.status,
            "home_xyz_mm": [float(v) for v in self.home_xyz_mm],
            "return_mode": cur_return_mode,
            "cop_baseline_mm": cop_baseline_mm,
            "cop_baseline_stale": self.cop_baseline_stale,
            "cop_measuring": cop_measuring,
            "running": running,
            "can_start": can_start,
            "can_measure_cop": can_measure_cop,
            "can_pause": self.can_pause(),
            "can_kneel": self.can_kneel(),
            "can_ready_position": self.can_ready_position(),
            "can_quit": can_quit,
            "has_relay": self.relay is not None,
            "platform_mode": pm,
            "can_load_protocol": self.can_load_protocol(),
            "can_cal_accel": self.can_cal_accel(),
            "accel_cal_running": cal_running,
            "accel_cal": cal_status,
            "protocol_name": self.protocol_name,
            "protocol_path": self.protocol_path,
            "subject": dict(self.subject),
            "wake_motion": self.wake_motion,
            "wake_active": wake_active,
            "start_delay_s": self.start_delay_s,
            "start_countdown_s": round(start_countdown_s, 2),
            "pause_between_blocks": self.pause_between_blocks,
            "hold_delsys_on_pause": self.hold_delsys_on_pause,
            "paused_between_blocks": self.paused_between_blocks,
            "paused_mid_run": self.paused_mid_run,
            "pausing": pausing,
            "next_block_name": self._next_block_label() if self.paused_between_blocks else "",
            "next_trial_num": (self.active_start_idx + 1) if (self.paused_mid_run or self.paused_between_blocks) else 0,
            "total_protocol_trials": len(self.all_trials),
            "audio_cues": self.audio_cues,
            "grade_feedback": self.grade_feedback,
            "last_grade": dict(self.last_grade) if isinstance(self.last_grade, dict) else None,
            "compensate_forces": self.compensate_forces,
            "active_accel_cal": active_cal,
            "aux_baseline_v": list(self._aux_baseline_v) if self._aux_baseline_v is not None else None,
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
        elif item == "pause":
            session.pause()
        elif item == "stop":
            session.stop()
        elif item == "kneel":
            session.kneel()
        elif item == "ready_position":
            session.ready_position()
        elif item == "toggle_kneel":
            session.toggle_kneel()
        elif item == "cal_accel":
            session.start_accel_cal(dash_srv=dash_srv)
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
    bus.start_code = 0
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


_CLI_OPTION_DEFAULTS: dict[str, Any] = {
    "protocol": "experiments/demo_surge.json",
    "wake_motion": True,
    "start_delay": 5.0,
    "pause_between_blocks": False,
    "hold_delsys_on_pause": True,
}
_TRACKED_EXPLICIT_FLAGS = (
    "protocol",
    "wake_motion",
    "start_delay",
    "pause_between_blocks",
    "hold_delsys_on_pause",
    "audio_cues",
    "grade_feedback",
)


def build_parser() -> argparse.ArgumentParser:
    default_read_every = 1 if sys.platform.startswith("linux") else tfp.READ_EVERY
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--protocol", default=None,
                        help="protocol JSON path (default: experiments/demo_surge.json; also searches <Documents>/hexapod automatically)")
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
    parser.add_argument("--headless", metavar="SVG", help="no window: run, then save the last frame here")
    parser.add_argument("--no-plot", action="store_true", help="no UI window or SVG (terminal-only runner)")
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
    parser.add_argument("--wake-motion", action=argparse.BooleanOptionalAction, default=None,
                        help="run a gentle ~2 s heave wake motion before Start/Resume (default: on)")
    parser.add_argument("--start-delay", type=float, default=None,
                        help="countdown seconds after clicking Start/Resume before motion begins (default: 5; 0 to disable)")
    parser.add_argument("--pause-between-blocks", action=argparse.BooleanOptionalAction, default=None,
                        help="auto-pause at block boundaries so Start toggles to Resume (default: off)")
    parser.add_argument("--hold-delsys-on-pause", action=argparse.BooleanOptionalAction, default=None,
                        help="keep DAC 1 (+5 V) high across inter-block/mid-run Pauses for one continuous Delsys recording (default: on)")
    parser.add_argument("--audio-cues", action=argparse.BooleanOptionalAction, default=None,
                        help="enable/disable per-trial audio cues (default: auto from protocol)")
    parser.add_argument("--grade-feedback", action=argparse.BooleanOptionalAction, default=None,
                        help="enable/disable post-trial postural grading & spoken feedback (default: auto from protocol)")
    parser.add_argument("--gui-state-file", type=Path, default=None,
                        help="path to persistent GUI state JSON (default: <Documents>/hexapod/expt_gui_state.json)")
    parser.add_argument("--no-gui-state", action="store_true",
                        help="do not load or save persistent GUI state")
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


def parse_args(
    argv: list[str] | None = None,
    *,
    parser: argparse.ArgumentParser | None = None,
) -> argparse.Namespace:
    p = parser if parser is not None else build_parser()
    args = p.parse_args(argv)
    explicit_flags: set[str] = set()
    for flag_name in _TRACKED_EXPLICIT_FLAGS:
        if getattr(args, flag_name, None) is not None:
            explicit_flags.add(flag_name)
    for flag_name, default_val in _CLI_OPTION_DEFAULTS.items():
        if getattr(args, flag_name, None) is None:
            setattr(args, flag_name, default_val)
    args._explicit_flags = explicit_flags
    args.compensate_forces = True
    if args.matplotlib:
        args.ui = "matplotlib"
    return args


def apply_gui_state_defaults(args: argparse.Namespace) -> tuple[dict[str, Any], bool]:
    """Restore saved protocol & runtime options into `args` for interactive launches.

    Any flag explicitly supplied on the CLI (`args._explicit_flags`) always wins over
    persisted state. Returns `(saved_gui_state, use_gui_state)`.
    """
    if not hasattr(args, "compensate_forces"):
        args.compensate_forces = True
    use_gui_state = not bool(
        getattr(args, "no_plot", False)
        or getattr(args, "headless", None)
        or getattr(args, "auto_start", False)
        or getattr(args, "no_gui_state", False)
    )
    if not use_gui_state:
        return copy.deepcopy(gui_state.DEFAULT_GUI_STATE), False

    saved_gui = gui_state.load_gui_state(getattr(args, "gui_state_file", None))
    explicit = set(getattr(args, "_explicit_flags", ()))

    if "protocol" not in explicit:
        saved_proto = str(saved_gui.get("protocol_path") or "").strip()
        if saved_proto:
            p_saved = Path(saved_proto)
            if p_saved.is_file():
                args.protocol = str(p_saved)
                print(f"Restored last protocol: {p_saved}")

    opts = saved_gui.get("options") if isinstance(saved_gui.get("options"), dict) else {}
    option_specs = (
        ("start_delay_s", "start_delay", "start_delay", lambda v: max(0.0, float(v))),
        ("wake_motion", "wake_motion", "wake_motion", bool),
        ("pause_between_blocks", "pause_between_blocks", "pause_between_blocks", bool),
        ("hold_delsys_on_pause", "hold_delsys_on_pause", "hold_delsys_on_pause", bool),
        ("audio_cues", "audio_cues", "audio_cues", bool),
        ("grade_feedback", "grade_feedback", "grade_feedback", bool),
        ("compensate_forces", "compensate_forces", "compensate_forces", bool),
    )
    for opt_key, arg_attr, exp_key, coerce in option_specs:
        if exp_key in explicit:
            continue
        raw_val = opts.get(opt_key)
        if raw_val is None:
            continue
        try:
            setattr(args, arg_attr, coerce(raw_val))
        except (TypeError, ValueError):
            pass

    return saved_gui, True


def _format_startup_troubleshooting(
    err_msg: str,
    *,
    port: int = 25000,
    target_ip: str = "192.168.7.5",
    log_path: Path | None = None,
) -> tuple[str, str]:
    """Build a human-friendly `(title, checklist_text)` for pre-GUI startup failures."""
    msg = str(err_msg or "Unknown startup error").strip()
    low = msg.lower()
    if any(k in low for k in ("no state packets", "speedgoat", "io worker")):
        title = "Hexapod Experiment — Cannot Reach Speedgoat"
        steps = [
            f"1. Check Speedgoat power (green LED) and Ethernet cable to this PC ({target_ip}, UDP {port}).",
            f"2. Confirm Ethernet link works (e.g. `ping {target_ip}` in a terminal).",
            "3. If Speedgoat was rebooted without its startup app, re-run with `--start-target` (or run `install_startup_expt` in MATLAB).",
        ]
    elif any(k in low for k in ("hexapod", "forceseat", "relay", "library", "prepare", "sdk", "usb", "access denied")):
        title = "Hexapod Experiment — Cannot Communicate with Hexapod"
        steps = [
            "1. Check hexapod main power and the USB / Ethernet cable to the controller box.",
            "2. Check that the red E-stop is released and the yellow Kneel button is not held.",
            "3. Close ForceSeatPM and run `stop_ms_processes.bat` (Motion Systems tray/services hold the USB port).",
            "4. If still unresponsive, power-cycle the hexapod controller (off 10 s, then back on) and relaunch.",
        ]
    else:
        title = "Hexapod Experiment — Startup Failed"
        steps = [
            "1. Check that Speedgoat and the Hexapod controller are powered on and connected.",
            "2. Review the error details below and the session .log file.",
        ]

    lines = [
        f"Error: {msg}",
        "",
        "What to check:",
        *steps,
    ]
    if log_path is not None:
        lines += ["", f"Log file: {log_path}"]
    return title, "\n".join(lines)


def _show_windows_error_dialog(title: str, body: str) -> bool:
    """Show a native Windows error MessageBox on interactive Windows runs; no-op elsewhere."""
    if sys.platform != "win32" or os.environ.get("HEXAPOD_NO_ERROR_DIALOG") == "1":
        return False
    try:
        import ctypes
        # MB_OK (0x0) | MB_ICONERROR (0x10) | MB_SETFOREGROUND (0x10000) | MB_TOPMOST (0x40000)
        ctypes.windll.user32.MessageBoxW(0, str(body), str(title), 0x00050010)
        return True
    except Exception:
        return False


def _notify_startup_failure(
    err_msg: str,
    *,
    port: int = 25000,
    target_ip: str = "192.168.7.5",
    log_path: Path | None = None,
    headless: bool = False,
) -> None:
    """Print an unmistakable troubleshooting box to stderr and pop up a Windows dialog if interactive."""
    title, body = _format_startup_troubleshooting(err_msg, port=port, target_ip=target_ip, log_path=log_path)
    border = "=" * 72
    print(f"\n{border}\n{title}\n{border}\n{body}\n{border}\n", file=sys.stderr, flush=True)
    if not headless:
        shown = _show_windows_error_dialog(title, body)
        marker = os.environ.get("HEXAPOD_STARTUP_ERR_FILE")
        if shown and marker:
            try:
                Path(marker).write_text(title + "\n" + body + "\n", encoding="utf-8")
            except OSError:
                pass


def main(argv: list[str] | None = None):
    parser = build_parser()
    args = parse_args(argv, parser=parser)
    saved_gui, use_gui_state = apply_gui_state_defaults(args)

    use_relay = bool(args.hexapod or args.mock_hexapod)
    headless_req = bool(args.headless or args.no_plot)
    if args.hexapod and not args.mock_hexapod and not args.library:
        err = (
            f"ForceSeatDI library not found (--hexapod needs --library or ${vendor.LIBRARY_ENV}). "
            "Check that Motion Systems ForceSeatDI SDK is installed."
        )
        _notify_startup_failure(err, port=args.port, target_ip=args.target, headless=headless_req)
        raise SystemExit(err)
    if args.hexapod and not args.mock_hexapod and not args.ip:
        vendor.warn_if_ms_running()

    proto_path = protocol.resolve_protocol_path(args.protocol)
    name, trials, spec = protocol.load_full(proto_path)
    home_xyz = _spec_home_xyz(spec) or (0.0, 0.0, 0.0)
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
        home_note = f", home {list(home_xyz)} mm" if any(abs(v) > 1e-6 for v in home_xyz) else ""
        print(f"{name} ({proto_path}): {len(trials)} trials -> Speedgoat {args.target}:{args.cmd_port}, "
              f"state on UDP {args.port}{home_note}, checksum {command.table_sum(trials, home_xyz):.6g}")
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
        scope_reg.register("cal_a_surge_ms2", unit="m/s^2", label="Calibrated Surge Accel (from AI 13-15)")
        scope_reg.register("cal_a_sway_ms2", unit="m/s^2", label="Calibrated Sway Accel (from AI 13-15)")
        scope_reg.register("cal_fy_comp_N", unit="N", label="Compensated Total Fy Shear (inertia subtracted)")
        scope_reg.register("cal_fx_comp_N", unit="N", label="Compensated Total Fx Shear (inertia subtracted)")

        init_subject = normalize_subject_metadata({
            "name": args.subject_name,
            "height_cm": args.subject_height,
            "leg_length_cm": args.subject_leg_length,
        })

        bus = ShmBus.create(window_s=args.window)
        bus.home_xyz_mm = home_xyz
        trial_queue = mp.get_context("spawn").Queue()
        rx = ShmReceiverView(bus, args.port)
        cmd = ShmCommanderView(bus)
        relay_view = ShmPoseView(bus) if use_relay else None
        io_proc = relay_proc = scene = dash_srv = None
        session = None
        headless_mode = bool(args.headless or args.no_plot)
        gui_started = False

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
                home_xyz_mm=home_xyz,
            )

            if use_relay:
                print(f"[1/3] Waiting for Speedgoat state stream on UDP {args.port} ({args.target})...", flush=True)
                t0 = time.perf_counter()
                next_log_s = 3.0
                while rx.last is None:
                    if not io_proc.is_alive():
                        raise SystemExit("IO worker exited unexpectedly before receiving Speedgoat packets")
                    elapsed = time.perf_counter() - t0
                    if elapsed >= next_log_s:
                        print(
                            f"      Still waiting for Speedgoat packets ({elapsed:.0f}/30 s)... "
                            f"Check Speedgoat power & Ethernet ({args.target}), or run with --start-target.",
                            flush=True,
                        )
                        next_log_s += 5.0
                    if elapsed > 30.0:
                        raise SystemExit(
                            f"No state packets on UDP {args.port} after 30 s; hexapod not touched. "
                            "Check Speedgoat power/Ethernet or re-run with --start-target."
                        )
                    time.sleep(0.05)

                print(f"[2/3] Speedgoat connected! Starting Hexapod relay ({args.relay_rate:g} Hz) and lifting to home...", flush=True)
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
                    home_xyz_mm=home_xyz,
                )
                t_prep = time.perf_counter()
                next_prep_log_s = 10.0
                while not relay_view.ready:
                    if relay_view.fault:
                        raise SystemExit(f"Hexapod prepare failed: {relay_view.fault}")
                    if not relay_proc.is_alive():
                        raise SystemExit("Hexapod relay process exited during prepare (check USB/power/ForceSeatPM)")
                    prep_el = time.perf_counter() - t_prep
                    if prep_el >= next_prep_log_s:
                        print(
                            f"      Still preparing/lifting Hexapod ({prep_el:.0f}/90 s)... "
                            "Check E-stop, power, and USB connection.",
                            flush=True,
                        )
                        next_prep_log_s += 10.0
                    if prep_el > 90.0:
                        raise SystemExit("Hexapod prepare timed out after 90 s (check power, USB cable, and E-stop)")
                    time.sleep(0.05)
                print("[3/3] Hexapod ready at home! Opening live dashboard...", flush=True)

            def _persist_gui_state(patch: dict) -> None:
                if not use_gui_state or not isinstance(patch, dict):
                    return
                try:
                    gui_state.save_gui_state(patch, args.gui_state_file)
                except OSError as exc:
                    print(f"Warning: could not save GUI state: {exc}", file=sys.stderr)

            def _persist_session_gui_state(patch: dict) -> None:
                _persist_gui_state(patch)
                if dash_srv is not None:
                    dash_srv.update_gui_state(patch)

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
                start_delay_s=0.0 if (args.auto_start or headless_mode) else max(0.0, float(args.start_delay)),
                pause_between_blocks=bool(args.pause_between_blocks),
                hold_delsys_on_pause=bool(args.hold_delsys_on_pause),
                audio_cues=args.audio_cues,
                grade_feedback=args.grade_feedback,
                compensate_forces=bool(getattr(args, "compensate_forces", True)),
                on_gui_state_save=_persist_session_gui_state if use_gui_state else None,
                no_audio=bool(args.no_audio),
                state_bin_path=state_bin,
                relay_bin_path=relay_bin,
                base_out_dir=base_out_dir,
                date_str=date_str,
                flat_out=bool(args.flat_out),
                home_xyz_mm=home_xyz,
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
                    gate_exp = 5.0 if (
                        int(s_now.state) in _ACTIVE_TTL_STATES
                        or (int(s_now.state) == S_IDLE and session._get_start_code() in (2, 3))
                    ) else 0.0
                    scope_reg.push("dac1_expected_v", t_now, gate_exp)
                    pose_now = relay_view.pose if relay_view is not None else None
                    if pose_now is not None:
                        act_surge = float(pose_now[0][1])
                        scope_reg.push("pose_err_surge_mm", t_now, act_surge - (session.home_xyz_mm[1] + float(s_now.sp_surge)))
                    cx, cy = float(s_now.cop_x), float(s_now.cop_y)
                    if math.isfinite(cx) and math.isfinite(cy):
                        if prev_scope_cop is not None:
                            dt_c = t_now - prev_scope_cop[0]
                            if dt_c > 1e-4:
                                spd = math.hypot(cx - prev_scope_cop[1], cy - prev_scope_cop[2]) / dt_c
                                scope_reg.push("cop_speed_mm_s", t_now, spd)
                        prev_scope_cop = (t_now, cx, cy)
                    cal_active = session.active_accel_cal
                    if cal_active is not None:
                        a_sw, a_su, fx_c, fy_c = accel_cal.compute_live_calibrated_sample(
                            s_now, cal_active, session._aux_baseline_v
                        )
                        scope_reg.push("cal_a_surge_ms2", t_now, a_su)
                        scope_reg.push("cal_a_sway_ms2", t_now, a_sw)
                        scope_reg.push("cal_fy_comp_N", t_now, fy_c)
                        scope_reg.push("cal_fx_comp_N", t_now, fx_c)
                if ctrl_bar is not None:
                    ctrl_bar["set_status"](session.status)
                if session.status != last_status:
                    print(f"[{datetime.now():%H:%M:%S}] {session.status}")
                    last_status = session.status

            gui_started = True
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
                saved_svg, _ = svg_utils.save_svg(fig, args.headless)
                plt.close(fig)
                print(f"Saved {saved_svg}")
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
                    home_xyz_mm=session.home_xyz_mm,
                    scope_registry=scope_reg,
                    gui_state=saved_gui,
                    on_command=cmd_queue.put,
                    on_protocol_load=lambda p: cmd_queue.put(("load_protocol", p)),
                    on_metadata=lambda m: cmd_queue.put(("set_metadata", m)),
                    on_options=lambda o: cmd_queue.put(("set_options", o)),
                    on_gui_state_save=_persist_gui_state if use_gui_state else None,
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
                        dash_srv.window_info = dashboard.open_dashboard_window(
                            dash_srv.url,
                            title=win_title,
                            maximized=True,
                            profile_name="hexapod_expt_app",
                        )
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
        except SystemExit as exc:
            if not gui_started and exc.code not in (None, 0):
                _notify_startup_failure(
                    str(exc.code),
                    port=args.port,
                    target_ip=args.target,
                    log_path=None if args.no_log_file else log_path,
                    headless=headless_mode,
                )
            raise
        except Exception as exc:
            if not gui_started:
                _notify_startup_failure(
                    f"{type(exc).__name__}: {exc}",
                    port=args.port,
                    target_ip=args.target,
                    log_path=None if args.no_log_file else log_path,
                    headless=headless_mode,
                )
            raise
        finally:
            if rx.last is not None:
                print("Shutting down: Start = 0, waiting for the Speedgoat to idle")
            if dash_srv is not None:
                dash_srv.close()
            stop_scene(scene)
            if io_proc is not None and rx.last is not None:
                _wait_speedgoat_idle(bus, io_proc)
            read_failures = 0
            relay_fault = None
            if relay_proc is not None:
                if relay_view is not None and relay_view.platform_mode == "knelt":
                    print("Hexapod already knelt/parked; closing relay process")
                else:
                    print("Lowering and parking the hexapod (relay process)")
                relay_worker.stop_relay_worker(bus, relay_proc)
                if relay_view is not None:
                    read_failures = relay_view.read_failures
                    relay_fault = relay_view.fault
            if io_proc is not None:
                io_worker.stop_io_worker(bus, io_proc)
            if session is not None and session._cal_thread is not None and session._cal_thread.is_alive():
                session._cal_thread.join(timeout=5.0)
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
                            "home_xyz_mm": list(session.home_xyz_mm) if session is not None else list(home_xyz),
                            "protocol_history": session.protocol_history if session is not None else [],
                            "log_file": None if args.no_log_file else str(final_log_path),
                            "segments": session.get_segments() if session is not None else [],
                            "audio_events": session.get_audio_events() if session is not None else [],
                            "audio_trial_timing": session.get_audio_trial_timing() if session is not None else [],
                            "trial_grades": list(session.trial_grades) if session is not None else [],
                            "grade_summary": dict(getattr(session, "grade_summary", None) or {}),
                            "accel_cal_files": list(session.accel_cal_files) if session is not None else [],
                            "active_accel_cal": session.active_accel_cal if session is not None else None,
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
