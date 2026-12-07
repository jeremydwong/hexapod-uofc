"""Unified single-window 2D + 3D + Controls web dashboard backend for the hexapod rig.

Serves the browser UI (`web/dashboard.{html,css,js}`) plus vendored Three.js r128 over local
HTTP + bidirectional WebSocket using Tornado (already installed via meshcat) and NumPy.
Zero PySide6 or extra pip packages required.

HTTP / WebSocket routes on `127.0.0.1:<port>` (default 7070, scanning `port..port+20`):
  GET /             -> web/dashboard.html (Cache-Control: no-store)
  GET /web/(.*)     -> static assets from web/ (three.min.js, OrbitControls.js, dashboard.{js,css})
  GET /api/geometry -> 3D scene geometry, force plate dimensions, FSM state metadata, UI config
  GET /favicon.ico  -> 204 No Content
  WS  /ws           -> Server -> Client frames at `rate_hz` (default 30 Hz, slow clients skipped
                       via `_pending` set); Client -> Server JSON commands (`measure_cop`, `start`,
                       `stop`, `close`).

Run synthetic self-test / benchmark:
  .venv/bin/python -m uofc_hexa.expt.dashboard --seconds 5 --no-browser
  .venv/bin/python -m uofc_hexa.expt.dashboard --kneel-demo
"""
from __future__ import annotations

import argparse
from collections import deque
import json
import logging
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import threading
import time
import webbrowser

import numpy as np

from uofc_hexa.expt import forces, packet, scene3d
from uofc_hexa.hexapod import level_move as lm

DEFAULT_PORT = 7070
PORT_SCAN_COUNT = 21  # inclusive scan: port .. port + 20
MAX_HISTORY_POINTS = 300
WEB_DIR = Path(__file__).resolve().parent / "web"

STATE_ORDER = [0, 1, 2, 3, 4, 5, 9]
STATE_COLORS = {
    0: "#9e9e9e",
    1: "#2e86c1",
    2: "#e67e22",
    3: "#8e44ad",
    4: "#16a085",
    5: "#2c3e50",
    9: "#c0392b",
}
STATE_ROW = {code: idx for idx, code in enumerate(STATE_ORDER)}
FORCE_YLIM = {
    "fz": (-50.0, 1200.0),
    "fxy": (-300.0, 300.0),
    "mom": (-150.0, 150.0),
}

_COL = {f: i for i, f in enumerate(packet.FIELDS)}
_AI0 = _COL["ai1"]
_SUPPORTED_COMMANDS = frozenset({"measure_cop", "start", "stop", "close"})


def _clean_float(val, ndigits: int | None = None, default: float | None = None) -> float | None:
    if val is None:
        return default
    try:
        f = float(val)
    except (TypeError, ValueError):
        return default
    if not math.isfinite(f):
        return default
    return round(f, ndigits) if ndigits is not None else f


def _clean_int(val, default: int = 0) -> int:
    if val is None:
        return default
    try:
        f = float(val)
    except (TypeError, ValueError):
        return default
    if not math.isfinite(f):
        return default
    return int(f)


def _clean_pair(xy, ndigits: int = 1) -> list[float] | None:
    if xy is None:
        return None
    try:
        x = _clean_float(xy[0], ndigits, None)
        y = _clean_float(xy[1], ndigits, None)
    except (TypeError, IndexError):
        return None
    if x is None or y is None:
        return None
    return [x, y]


def _clean_array(arr, ndigits: int = 2) -> list[float | None]:
    a = np.asarray(arr, dtype=float)
    if a.size == 0:
        return []
    finite = np.isfinite(a)
    if finite.all():
        return np.round(a, ndigits).tolist()
    rounded = np.round(np.where(finite, a, 0.0), ndigits).tolist()
    return [v if ok else None for v, ok in zip(rounded, finite.tolist())]


def _extract_pose(pose_src):
    """Extract (clean_pose_or_None, dev_state_or_None) safely from PoseReader / ShmPoseView / tuple."""
    if pose_src is None:
        return None, None
    raw = getattr(pose_src, "pose", None) if hasattr(pose_src, "pose") else pose_src
    if raw is None:
        return None, None
    try:
        xyz, rpy, dev_state = raw[0], raw[1], raw[2]
    except (TypeError, IndexError):
        return None, None
    clean_state = None if dev_state is None else _clean_int(dev_state, 0)
    try:
        xyz_arr = np.asarray(xyz, dtype=float)
        rpy_arr = np.asarray(rpy, dtype=float)
        if xyz_arr.shape == (3,) and rpy_arr.shape == (3,) and np.all(np.isfinite(xyz_arr)) and np.all(np.isfinite(rpy_arr)):
            return (xyz_arr, rpy_arr, clean_state), clean_state
    except (TypeError, ValueError):
        pass
    return None, clean_state


def _sanitize_plates_for_scene(plates: list[dict] | None) -> list[dict] | None:
    if plates is None:
        return None
    out = []
    for pl in plates:
        if not pl:
            out.append(None)
            continue
        f_raw = pl.get("force_N")
        c_raw = pl.get("cop_mm")
        loaded = bool(pl.get("loaded"))
        force_ok = None
        if f_raw is not None:
            f_arr = np.asarray(f_raw, dtype=float)
            if f_arr.shape == (3,) and np.all(np.isfinite(f_arr)):
                force_ok = f_arr
        cop_ok = None
        if c_raw is not None:
            c_arr = np.asarray(c_raw, dtype=float)
            if c_arr.shape == (2,) and np.all(np.isfinite(c_arr)):
                cop_ok = c_arr
        if cop_ok is None:
            loaded = False
        out.append({"force_N": force_ok, "cop_mm": cop_ok, "loaded": loaded})
    return out


def _dumps_json(obj) -> str:
    """Strict RFC-8259 JSON encoder: rejects NaN/Infinity so browser JSON.parse never fails."""
    return json.dumps(obj, separators=(",", ":"), allow_nan=False)


def build_geometry(
    controls_enabled: bool = True,
    protocol_name: str = "",
    window_s: float = 20.0,
) -> dict:
    """Build the static geometry & metadata payload served at GET /api/geometry."""
    return {
        "scene": scene3d._geometry(),
        "plate_centers_mm": [[float(c[0]), float(c[1])] for c in forces.PLATE_CENTERS_MM],
        "plate_side_mm": float(forces.PLATE_SIDE_MM),
        "plate_names": list(forces.PLATE_NAMES),
        "force_ylim": {k: [float(v[0]), float(v[1])] for k, v in FORCE_YLIM.items()},
        "states": {str(k): v for k, v in packet.STATES.items()},
        "state_order": list(STATE_ORDER),
        "state_colors": {str(k): v for k, v in STATE_COLORS.items()},
        "controls_enabled": bool(controls_enabled),
        "protocol_name": str(protocol_name or ""),
        "window_s": float(window_s),
    }


def build_payload(
    rx,
    pose_src=None,
    window_s: float = 20.0,
    trail_s: float = 5.0,
    status: str = "",
    cop_baseline_mm=None,
    cop_measuring: bool = False,
    running: bool = False,
    can_start: bool = False,
    include_history: bool = True,
    max_points: int = MAX_HISTORY_POINTS,
) -> dict:
    """Build one complete JSON-safe dashboard frame (`scene`, `summary`, optional `history`).

    Pure helper over `rx` (Receiver / ShmReceiverView / test double) and optional `pose_src`
    (PoseReader / ShmPoseView / (xyz, rpy, state) tuple). Replaces all NaN/Inf values with None
    so `json.dumps(..., allow_nan=False)` always succeeds and browser `JSON.parse()` never fails.
    """
    clean_pose, dev_state = _extract_pose(pose_src)
    kneel_pressed = bool(lm.is_kneel_button_pressed(dev_state))
    clean_baseline = _clean_pair(cop_baseline_mm, 1)

    rx_rate = _clean_float(getattr(rx, "rate", 0.0), 1, 0.0) if rx is not None else 0.0
    rx_lost = int(getattr(rx, "lost", 0) or 0) if rx is not None else 0
    rx_bad = int(getattr(rx, "bad", 0) or 0) if rx is not None else 0

    s = getattr(rx, "last", None) if rx is not None else None
    if s is None:
        scene_frame = scene3d.frame(clean_pose, None, None)
        if clean_pose is None and dev_state is not None:
            scene_frame["state"] = int(dev_state)
        return {
            "scene": scene_frame,
            "summary": {
                "has_data": False,
                "t": 0.0,
                "trial": 0,
                "n_trials": 0,
                "state": 0,
                "state_name": packet.STATES.get(0, "IDLE"),
                "t_state": 0.0,
                "stable_s": 0.0,
                "stable_need": 0.0,
                "cop_sd": 0.0,
                "sd_thr": 0.0,
                "fz_total_N": 0.0,
                "cop_now_mm": None,
                "plate_cops_mm": [None, None],
                "center_mm": [0.0, 0.0],
                "cop_baseline_mm": clean_baseline,
                "radius_mm": 0.0,
                "host_ok": False,
                "n_loaded": 0,
                "n_rejected": 0,
                "rx_rate_hz": rx_rate,
                "rx_lost": rx_lost,
                "rx_bad": rx_bad,
                "status": str(status or ""),
                "kneel_pressed": kneel_pressed,
                "cop_measuring": bool(cop_measuring),
                "running": bool(running),
                "can_start": bool(can_start),
            },
            "history": None,
        }

    ai12 = forces.from_state(s)
    loads_now = forces.plate_loads(ai12)
    pc_now, loaded_now = forces.plate_cops(loads_now)
    fz_now, cop_now = forces.combined(ai12)
    plates = _sanitize_plates_for_scene(forces.plates_for_scene(ai12))

    sp_vals = [s.sp_sway, s.sp_surge, s.sp_heave]
    sp_mm = sp_vals if all(math.isfinite(float(v)) for v in sp_vals) else None
    scene_frame = scene3d.frame(clean_pose, sp_mm, plates)
    if clean_pose is None and dev_state is not None:
        scene_frame["state"] = int(dev_state)

    state_code = _clean_int(s.state, 0)
    state_name = packet.STATES.get(state_code, f"?{state_code}")
    cop_now_mm = _clean_pair(cop_now, 1)
    plate_cops_mm = [_clean_pair(pc_now[k], 1) if bool(loaded_now[k]) else None for k in range(2)]

    summary = {
        "has_data": True,
        "t": _clean_float(s.t, 3, 0.0),
        "trial": _clean_int(s.trial, 0),
        "n_trials": _clean_int(s.n_trials, 0),
        "state": state_code,
        "state_name": state_name,
        "t_state": _clean_float(s.t_state, 2, 0.0),
        "stable_s": _clean_float(s.stable_s, 2, 0.0),
        "stable_need": _clean_float(s.stable_need, 2, 0.0),
        "cop_sd": _clean_float(s.cop_sd, 2, 0.0),
        "sd_thr": _clean_float(s.sd_thr, 2, 0.0),
        "fz_total_N": _clean_float(fz_now, 1, 0.0),
        "cop_now_mm": cop_now_mm,
        "plate_cops_mm": plate_cops_mm,
        "center_mm": [_clean_float(s.center_x, 2, 0.0), _clean_float(s.center_y, 2, 0.0)],
        "cop_baseline_mm": clean_baseline,
        "radius_mm": _clean_float(s.radius, 2, 0.0),
        "host_ok": bool(math.isfinite(float(s.host_ok)) and float(s.host_ok) != 0.0),
        "n_loaded": _clean_int(s.n_loaded, 0),
        "n_rejected": _clean_int(s.n_rejected, 0),
        "rx_rate_hz": rx_rate,
        "rx_lost": rx_lost,
        "rx_bad": rx_bad,
        "status": str(status or ""),
        "kneel_pressed": kneel_pressed,
        "cop_measuring": bool(cop_measuring),
        "running": bool(running),
        "can_start": bool(can_start),
    }

    history = None
    if include_history:
        snap_fn = getattr(rx, "snapshot", None)
        d = snap_fn(int(max(window_s, 1.0) * 1000 * 1.1)) if callable(snap_fn) else None
        if d is not None and len(d) >= 1:
            t_col = d[:, _COL["t"]]
            if math.isfinite(float(t_col[-1])):
                mask = np.isfinite(t_col) & (t_col >= t_col[-1] - window_s)
                if mask.any():
                    d = d[mask]
                    t_col = d[:, _COL["t"]]
            max_pts = max(1, int(max_points))
            step = max(1, -(-len(d) // max_pts))
            ds = d[::-1][::step][::-1]  # decimate while preserving newest sample
            t_last = float(t_col[-1]) if math.isfinite(float(t_col[-1])) else 0.0
            ts = ds[:, _COL["t"]] - t_last

            loads = forces.plate_loads(ds[:, _AI0:_AI0 + 12])  # (m, 2, 6)
            fz_r = loads[:, 0, 2]
            fz_l = loads[:, 1, 2]
            fz_sum = loads[:, :, 2].sum(axis=1)
            _, cop_ds = forces.combined_many(ds[:, _AI0:_AI0 + 12])

            if math.isfinite(float(t_col[-1])):
                tr = d[t_col >= t_col[-1] - trail_s]
                if len(tr) == 0:
                    tr = d[-1:]
            else:
                tr = d
            tr_step = max(1, -(-len(tr) // max_pts))
            tr = tr[::-1][::tr_step][::-1]
            _, cop_tr = forces.combined_many(tr[:, _AI0:_AI0 + 12])

            state_vals = ds[:, _COL["state"]]
            state_row = [
                STATE_ROW.get(int(v), 0) if math.isfinite(float(v)) else 0
                for v in state_vals
            ]

            history = {
                "window_s": float(window_s),
                "t": _clean_array(ts, 3),
                "state_row": state_row,
                "fz_r": _clean_array(fz_r, 1),
                "fz_l": _clean_array(fz_l, 1),
                "fz_sum": _clean_array(fz_sum, 1),
                "fx_r": _clean_array(loads[:, 0, 0], 1),
                "fy_r": _clean_array(loads[:, 0, 1], 1),
                "fx_l": _clean_array(loads[:, 1, 0], 1),
                "fy_l": _clean_array(loads[:, 1, 1], 1),
                "mx_r": _clean_array(loads[:, 0, 3], 2),
                "my_r": _clean_array(loads[:, 0, 4], 2),
                "mz_r": _clean_array(loads[:, 0, 5], 2),
                "mx_l": _clean_array(loads[:, 1, 3], 2),
                "my_l": _clean_array(loads[:, 1, 4], 2),
                "mz_l": _clean_array(loads[:, 1, 5], 2),
                "sp_surge": _clean_array(ds[:, _COL["sp_surge"]], 2),
                "sp_sway": _clean_array(ds[:, _COL["sp_sway"]], 2),
                "cop_x": _clean_array(cop_ds[:, 0], 1),
                "cop_y": _clean_array(cop_ds[:, 1], 1),
                "cop_sd": _clean_array(ds[:, _COL["cop_sd"]], 2),
                "sd_thr": _clean_array(ds[:, _COL["sd_thr"]], 2),
                "stable_s": _clean_array(ds[:, _COL["stable_s"]], 2),
                "stable_need": _clean_array(ds[:, _COL["stable_need"]], 2),
                "cop_trail_x": _clean_array(cop_tr[:, 0], 1),
                "cop_trail_y": _clean_array(cop_tr[:, 1], 1),
            }

    return {
        "scene": scene_frame,
        "summary": summary,
        "history": history,
    }


def _find_app_browser() -> str | None:
    """Return path to a Chromium-family browser supporting `--app=<url>`, or None."""
    for name in ("msedge", "chrome", "google-chrome", "chromium", "chromium-browser", "brave-browser"):
        found = shutil.which(name)
        if found:
            return found

    candidates: list[Path] = []
    if sys.platform == "darwin":
        candidates.extend([
            Path("/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"),
            Path("/Applications/Microsoft Edge.app/Contents/MacOS/Microsoft Edge"),
            Path("/Applications/Brave Browser.app/Contents/MacOS/Brave Browser"),
            Path("/Applications/Chromium.app/Contents/MacOS/Chromium"),
        ])
    elif sys.platform == "win32":
        roots = [
            os.environ.get("PROGRAMFILES", r"C:\Program Files"),
            os.environ.get("PROGRAMFILES(X86)", r"C:\Program Files (x86)"),
            os.environ.get("LOCALAPPDATA", ""),
        ]
        rel_paths = [
            Path("Microsoft") / "Edge" / "Application" / "msedge.exe",
            Path("Google") / "Chrome" / "Application" / "chrome.exe",
            Path("BraveSoftware") / "Brave-Browser" / "Application" / "brave.exe",
            Path("Chromium") / "Application" / "chrome.exe",
        ]
        for root in roots:
            if not root:
                continue
            base = Path(root)
            for rel in rel_paths:
                candidates.append(base / rel)

    for path in candidates:
        if path.is_file():
            return str(path)
    return None


def open_dashboard_window(
    url: str,
    title: str = "Hexapod Live",
    width: int = 1520,
    height: int = 920,
) -> dict:
    """Open the dashboard in a frameless Chromium/Edge/Chrome `--app` window, falling back to browser."""
    del title  # Chromium `--app` uses the page <title>
    exe = _find_app_browser()
    if exe:
        cmd = [
            exe,
            f"--app={url}",
            f"--window-size={int(width)},{int(height)}",
            "--new-window",
        ]
        try:
            proc = subprocess.Popen(
                cmd,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            return {"mode": "app", "proc": proc, "exe": exe}
        except OSError:
            pass

    webbrowser.open(url)
    return {"mode": "browser", "proc": None, "exe": None}


def run_pywebview_window(
    url: str,
    title: str = "Hexapod Live",
    width: int = 1520,
    height: int = 920,
    on_closed=None,
) -> bool:
    """Optionally open the dashboard in a native pywebview window (blocks until closed).

    Returns False immediately if `pywebview` (`webview`) is not installed.
    """
    try:
        import webview
    except ImportError:
        return False

    closed_called = False

    def _handle_closed():
        nonlocal closed_called
        if closed_called:
            return
        closed_called = True
        if callable(on_closed):
            on_closed()

    win = webview.create_window(title, url, width=int(width), height=int(height))
    events = getattr(win, "events", None)
    if events is not None and hasattr(events, "closed"):
        events.closed += _handle_closed
    webview.start()
    _handle_closed()
    return True


class DashboardServer:
    """Tornado HTTP + bidirectional WebSocket server driving the unified hexapod dashboard."""

    def __init__(
        self,
        rx,
        pose_src=None,
        *,
        window_s: float = 20.0,
        trail_s: float = 5.0,
        rate_hz: float = 30.0,
        history_every: int = 2,
        port: int = DEFAULT_PORT,
        controls_enabled: bool = True,
        protocol_name: str = "",
        status_fn=None,
        tick_fn=None,
        on_command=None,
        open_window: bool = True,
        window_title: str | None = None,
        web_dir: Path | None = None,
        bind: bool = True,
    ):
        self.rx = rx
        self.pose_src = pose_src
        self.window_s = float(window_s)
        self.trail_s = float(trail_s)
        self.rate_hz = float(rate_hz)
        self.period = 1.0 / max(self.rate_hz, 1.0)
        self.history_every = max(1, int(history_every))
        self.controls_enabled = bool(controls_enabled)
        self.protocol_name = str(protocol_name or "")
        self.status_fn = status_fn
        self.tick_fn = tick_fn
        self.on_command = on_command
        self._open_window = bool(open_window)
        self._window_title = window_title or (
            f"Hexapod — {self.protocol_name}" if self.protocol_name else "Hexapod Live"
        )
        self.web_dir = Path(web_dir) if web_dir is not None else WEB_DIR

        self.close_requested = threading.Event()
        self.client_ever_connected = False
        self.clients: set = set()
        self._pending: set = set()
        self._need_history: set = set()
        self.update_times: deque[float] = deque(maxlen=2000)
        self.window_info: dict | None = None

        self._state_lock = threading.Lock()
        self._pushed_state: dict = {
            "status": "",
            "cop_baseline_mm": None,
            "cop_measuring": False,
            "running": False,
            "can_start": False,
        }
        self._last_full_msg: str | None = None
        self._frame_idx = 0
        self._stop = threading.Event()
        self._closed = False
        self._thread: threading.Thread | None = None
        self._server_thread: threading.Thread | None = None
        self.loop = None
        self.server = None
        self.port: int | None = None
        self.url: str | None = None
        self._bind_error: Exception | None = None

        self.app = self.make_app()
        if bind:
            self._start_http_server(int(port))

    @property
    def client_count(self) -> int:
        return len(self.clients)

    def geometry(self) -> dict:
        return build_geometry(
            controls_enabled=self.controls_enabled,
            protocol_name=self.protocol_name,
            window_s=self.window_s,
        )

    def set_state(
        self,
        *,
        status: str | None = None,
        cop_baseline_mm=...,
        cop_measuring: bool | None = None,
        running: bool | None = None,
        can_start: bool | None = None,
    ) -> None:
        """Optionally push UI status fields thread-safely (alternative to passing `status_fn`)."""
        with self._state_lock:
            if status is not None:
                self._pushed_state["status"] = str(status)
            if cop_baseline_mm is not ...:
                self._pushed_state["cop_baseline_mm"] = cop_baseline_mm
            if cop_measuring is not None:
                self._pushed_state["cop_measuring"] = bool(cop_measuring)
            if running is not None:
                self._pushed_state["running"] = bool(running)
            if can_start is not None:
                self._pushed_state["can_start"] = bool(can_start)

    def _read_status_fields(self) -> dict:
        with self._state_lock:
            state = dict(self._pushed_state)
        if callable(self.status_fn):
            res = self.status_fn()
            if isinstance(res, dict):
                for key in ("status", "cop_baseline_mm", "cop_measuring", "running", "can_start"):
                    if key in res:
                        state[key] = res[key]
            elif isinstance(res, str):
                state["status"] = res
        return state

    def build_current_payload(self, include_history: bool = True) -> dict:
        st = self._read_status_fields()
        return build_payload(
            self.rx,
            self.pose_src,
            window_s=self.window_s,
            trail_s=self.trail_s,
            status=st.get("status", ""),
            cop_baseline_mm=st.get("cop_baseline_mm"),
            cop_measuring=bool(st.get("cop_measuring", False)),
            running=bool(st.get("running", False)),
            can_start=bool(st.get("can_start", False)),
            include_history=include_history,
        )

    def handle_command(self, cmd: str | None) -> bool:
        """Dispatch a validated command from the browser (or unit tests). Returns True if handled."""
        if not isinstance(cmd, str) or cmd not in _SUPPORTED_COMMANDS:
            return False
        if cmd == "close":
            self.close_requested.set()
        if callable(self.on_command):
            try:
                self.on_command(cmd)
            except Exception as e:
                print(f"dashboard command {cmd!r} error: {type(e).__name__}: {e}", file=sys.stderr)
        return True

    def make_app(self):
        """Construct and return the Tornado Application (also usable directly in unit tests)."""
        import tornado.web
        import tornado.websocket

        srv = self
        web_dir = self.web_dir

        class IndexHandler(tornado.web.RequestHandler):
            def get(self):
                self.set_header("Cache-Control", "no-store")
                html_path = web_dir / "dashboard.html"
                if not html_path.is_file():
                    self.set_status(404)
                    self.set_header("Content-Type", "text/plain; charset=utf-8")
                    self.write(f"dashboard.html not found at {html_path}")
                    return
                self.set_header("Content-Type", "text/html; charset=utf-8")
                self.write(html_path.read_bytes())

        class GeometryHandler(tornado.web.RequestHandler):
            def get(self):
                self.set_header("Cache-Control", "no-store")
                self.set_header("Content-Type", "application/json; charset=utf-8")
                self.write(_dumps_json(srv.geometry()))

        class NoIconHandler(tornado.web.RequestHandler):
            def get(self):
                self.set_status(204)

        class NoCacheStaticHandler(tornado.web.StaticFileHandler):
            def set_extra_headers(self, path):
                self.set_header("Cache-Control", "no-store")

        class SocketHandler(tornado.websocket.WebSocketHandler):
            def check_origin(self, origin):
                return True

            def open(self):
                try:
                    self.set_nodelay(True)
                except Exception:
                    pass
                srv._on_client_open(self)

            def on_message(self, message):
                if not isinstance(message, str):
                    return
                try:
                    data = json.loads(message)
                except ValueError:
                    return
                if isinstance(data, dict):
                    srv.handle_command(data.get("cmd"))

            def on_close(self):
                srv._on_client_close(self)

        logging.getLogger("tornado.access").setLevel(logging.ERROR)
        return tornado.web.Application([
            (r"/", IndexHandler),
            (r"/api/geometry", GeometryHandler),
            (r"/favicon\.ico", NoIconHandler),
            (r"/web/(.*)", NoCacheStaticHandler, {"path": str(web_dir)}),
            (r"/ws", SocketHandler),
        ])

    def _start_http_server(self, port: int) -> None:
        import asyncio
        import tornado.ioloop

        ready = threading.Event()

        def serve():
            asyncio.set_event_loop(asyncio.new_event_loop())
            self.loop = tornado.ioloop.IOLoop.current()
            last_err: Exception | None = None
            for p in range(port, port + PORT_SCAN_COUNT):
                try:
                    self.server = self.app.listen(p, address="127.0.0.1")
                    self.port = p
                    break
                except OSError as exc:
                    last_err = exc
            if self.port is None:
                self._bind_error = last_err or OSError(
                    f"Could not bind dashboard HTTP server on 127.0.0.1:{port}..{port + PORT_SCAN_COUNT - 1}"
                )
                ready.set()
                return
            ready.set()
            self.loop.start()

        self._server_thread = threading.Thread(target=serve, daemon=True, name="dashboard-http")
        self._server_thread.start()
        ready.wait(5.0)
        if self._bind_error is not None:
            raise self._bind_error
        if self.port is None:
            raise RuntimeError("Dashboard HTTP server failed to start within 5 s")
        self.url = f"http://127.0.0.1:{self.port}/"

    def _on_client_open(self, client) -> None:
        self.clients.add(client)
        self._need_history.add(client)
        self.client_ever_connected = True
        msg = self._last_full_msg
        if msg is not None:
            self._send_one(client, msg, has_history=True)

    def _on_client_close(self, client) -> None:
        self.clients.discard(client)
        self._pending.discard(client)
        self._need_history.discard(client)

    def _send_one(self, client, msg: str, *, has_history: bool) -> None:
        if client in self._pending:
            return
        try:
            fut = client.write_message(msg)
        except Exception:
            self._on_client_close(client)
            return
        self._pending.add(client)
        if has_history:
            self._need_history.discard(client)
        fut.add_done_callback(lambda _, c=client: self._pending.discard(c))

    def _broadcast(self, msg: str, has_history: bool) -> None:
        for client in list(self.clients):
            self._send_one(client, msg, has_history=has_history)

    def step(self) -> str:
        """Build one frame and schedule broadcast to connected WebSocket clients."""
        t0 = time.perf_counter()
        if callable(self.tick_fn):
            self.tick_fn()
        want_history = (self._frame_idx % self.history_every == 0) or bool(self._need_history)
        payload = self.build_current_payload(include_history=want_history)
        msg = _dumps_json(payload)
        if want_history:
            self._last_full_msg = msg
        self._frame_idx += 1
        if self.clients and self.loop is not None:
            self.loop.add_callback(self._broadcast, msg, want_history)
        self.update_times.append(time.perf_counter() - t0)
        return msg

    def _run(self) -> None:
        warned = False
        nxt = time.perf_counter()
        while not self._stop.is_set():
            try:
                self.step()
            except Exception as exc:
                if not warned:
                    print(f"dashboard: {type(exc).__name__}: {exc} (continuing)", file=sys.stderr)
                    warned = True
            nxt += self.period
            delay = nxt - time.perf_counter()
            if delay < 0:
                nxt = time.perf_counter()  # behind: skip rather than burst
            else:
                self._stop.wait(delay)

    def start(self) -> DashboardServer:
        """Start the background frame producer thread (and open the app window if configured)."""
        if self._thread is None or not self._thread.is_alive():
            self._stop.clear()
            self._thread = threading.Thread(target=self._run, daemon=True, name="dashboard-producer")
            self._thread.start()
        if self._open_window and self.window_info is None and self.url is not None:
            self.window_info = open_dashboard_window(self.url, title=self._window_title)
        return self

    def stop(self) -> None:
        """Stop the background frame producer thread."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def close(self) -> None:
        """Stop producer, close active WebSockets, and shut down the Tornado HTTP server."""
        if self._closed:
            return
        self._closed = True
        self.stop()
        if self.loop is not None:
            def _shutdown():
                for c in list(self.clients):
                    try:
                        c.close()
                    except Exception:
                        pass
                self.clients.clear()
                self._pending.clear()
                self._need_history.clear()
                if self.server is not None:
                    try:
                        self.server.stop()
                    except Exception:
                        pass
                self.loop.stop()

            try:
                self.loop.add_callback(_shutdown)
            except Exception:
                pass
        if self._server_thread is not None:
            self._server_thread.join(timeout=2.0)
            self._server_thread = None


# ---------------------------------------------------------------------------
# Synthetic self-test & live benchmark (`python -m uofc_hexa.expt.dashboard`)
# ---------------------------------------------------------------------------

class _SyntheticReceiver:
    """1 kHz synthetic Speedgoat packet ring buffer for standalone dashboard testing."""

    def __init__(self, window_s: float = 20.0):
        self.window_s = float(window_s)
        self.ring = np.zeros((int(self.window_s * 1000 * 1.25), len(packet.FIELDS)), dtype="<f8")
        self.n = 0
        self.lock = threading.Lock()
        self.last: packet.State | None = None
        self.rate = 1000.0
        self.lost = 0
        self.bad = 0
        self.running = False
        self._seq = 0
        self._t0 = time.perf_counter()
        self._last_t = self._t0

    def advance(self) -> None:
        now = time.perf_counter()
        dt = min(now - self._last_t, 0.1)
        steps = max(1, int(dt * 1000.0))
        t_start = self._last_t - self._t0
        self._last_t = now
        rows = np.zeros((steps, len(packet.FIELDS)), dtype="<f8")
        last_vals = None
        for i in range(steps):
            t = t_start + (i + 1) * 0.001
            self._seq += 1
            phase = (t % 12.0)
            if not self.running:
                state, trial, sp_surge, sp_sway, t_state = 0, 0, 0.0, 0.0, t
            elif phase < 2.0:
                state, trial, sp_surge, sp_sway, t_state = 1, 1, 0.0, 0.0, phase
            elif phase < 4.5:
                u = (phase - 2.0) / 2.5
                state, trial, sp_surge, sp_sway, t_state = 2, 1, 60.0 * math.sin(math.pi * u / 2), 20.0 * math.sin(math.pi * u), phase - 2.0
            elif phase < 8.5:
                state, trial, sp_surge, sp_sway, t_state = 3, 1, 60.0, 0.0, phase - 4.5
            elif phase < 10.5:
                u = (phase - 8.5) / 2.0
                state, trial, sp_surge, sp_sway, t_state = 4, 1, 60.0 * (1.0 - u), 0.0, phase - 8.5
            else:
                state, trial, sp_surge, sp_sway, t_state = 5, 1, 0.0, 0.0, phase - 10.5

            # Realistic Bertec volts (GAINS = [500, 500, 1000, 150, 100, 75])
            fz_r = 360.0 + 45.0 * math.sin(1.4 * t)
            fz_l = 340.0 - 45.0 * math.sin(1.4 * t)
            fx_r = 18.0 * math.sin(2.1 * t)
            fy_r = 14.0 * math.cos(1.7 * t)
            fx_l = -15.0 * math.sin(2.1 * t)
            fy_l = 12.0 * math.cos(1.3 * t)
            # Local CoP ~ +/- 25 mm -> Mx = y*Fz, My = -x*Fz (in N*m)
            cop_rx = 0.020 * math.sin(1.1 * t)
            cop_ry = 0.025 * math.cos(0.9 * t)
            cop_lx = 0.018 * math.cos(1.3 * t)
            cop_ly = 0.022 * math.sin(0.8 * t)
            mx_r, my_r, mz_r = cop_ry * fz_r, -cop_rx * fz_r, 4.0 * math.sin(t)
            mx_l, my_l, mz_l = cop_ly * fz_l, -cop_lx * fz_l, -3.5 * math.cos(t)

            vals = {
                "magic": packet.MAGIC,
                "version": packet.VERSION,
                "seq": float(self._seq),
                "t": t,
                "state": float(state),
                "trial": float(trial),
                "sp_sway": sp_sway,
                "sp_surge": sp_surge,
                "sp_heave": 0.0,
                "cop_sd": 3.0 + 2.5 * abs(math.sin(0.7 * t)),
                "stable_s": min(3.0, max(0.0, (phase - 4.5) if state == 3 else 0.0)),
                "t_state": t_state,
                "center_x": 0.0,
                "center_y": 0.0,
                "radius": 25.0,
                "sd_thr": 5.0,
                "stable_need": 3.0,
                "n_trials": 10.0,
                "n_loaded": 10.0,
                "host_ok": 1.0,
                "n_rejected": 0.0,
                "ai1": fx_r / forces.GAINS[0],
                "ai2": fy_r / forces.GAINS[1],
                "ai3": fz_r / forces.GAINS[2],
                "ai4": mx_r / forces.GAINS[3],
                "ai5": my_r / forces.GAINS[4],
                "ai6": mz_r / forces.GAINS[5],
                "ai7": fx_l / forces.GAINS[0],
                "ai8": fy_l / forces.GAINS[1],
                "ai9": fz_l / forces.GAINS[2],
                "ai10": mx_l / forces.GAINS[3],
                "ai11": my_l / forces.GAINS[4],
                "ai12": mz_l / forces.GAINS[5],
            }
            for col_i, fname in enumerate(packet.FIELDS):
                rows[i, col_i] = vals.get(fname, 0.0)
            last_vals = vals

        with self.lock:
            size = len(self.ring)
            for i in range(steps):
                self.ring[self.n % size] = rows[i]
                self.n += 1
        if last_vals is not None:
            self.last = packet.State(*[float(last_vals.get(f, 0.0)) for f in packet.FIELDS])

    def snapshot(self, last: int | None = None) -> np.ndarray | None:
        with self.lock:
            n, size = self.n, len(self.ring)
            m = min(n, size) if last is None else min(n, size, int(last))
            if m == 0:
                return None
            i = n % size
            if m <= i:
                return self.ring[i - m:i].copy()
            return np.concatenate([self.ring[size - (m - i):], self.ring[:i]])


class _SyntheticPose:
    """Animated hexapod pose with optional simulated 0xB2 KNEEL yellow-button toggle."""

    def __init__(self, kneel_demo: bool = False):
        self._t0 = time.perf_counter()
        self.kneel_demo = kneel_demo

    @property
    def pose(self):
        t = time.perf_counter() - self._t0
        xyz = np.array([25.0 * math.sin(0.8 * t), 70.0 * math.sin(0.5 * t), 10.0 * math.sin(0.3 * t)])
        rpy = np.radians([0.35 * math.sin(0.7 * t), 0.25 * math.cos(0.6 * t), 0.1 * math.sin(0.4 * t)])
        state = lm.STATE_KNEEL_BUTTON if (self.kneel_demo and int(t // 5.0) % 2 == 1) else lm.STATE_REF_RUN_DONE
        return (xyz, rpy, state)


def _run_selftest() -> None:
    parser = argparse.ArgumentParser(description="Synthetic self-test & benchmark for the web dashboard backend.")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--rate", type=float, default=30.0)
    parser.add_argument("--window", type=float, default=20.0)
    parser.add_argument("--seconds", type=float, default=None, help="exit automatically after N seconds")
    parser.add_argument("--no-browser", action="store_true", help="do not launch an app/browser window")
    parser.add_argument("--kneel-demo", action="store_true", help="periodically toggle simulated 0xB2 KNEEL alert")
    parser.add_argument("--read-only", action="store_true", help="hide controls (controls_enabled=False)")
    args = parser.parse_args()

    rx = _SyntheticReceiver(window_s=args.window)
    pose_src = _SyntheticPose(kneel_demo=args.kneel_demo)
    ui_state = {
        "status": "synthetic ready — press Measure CoP or Start",
        "cop_baseline_mm": None,
        "cop_measuring": False,
        "running": False,
        "can_start": True,
        "measure_end_t": 0.0,
    }

    def on_command(cmd: str):
        print(f"[selftest] cmd={cmd}")
        if cmd == "start":
            rx.running = True
            ui_state["running"] = True
            ui_state["can_start"] = False
            ui_state["status"] = "synthetic running"
        elif cmd == "stop":
            rx.running = False
            ui_state["running"] = False
            ui_state["cop_measuring"] = False
            ui_state["can_start"] = True
            ui_state["status"] = "synthetic stopped"
        elif cmd == "measure_cop":
            ui_state["cop_measuring"] = True
            ui_state["can_start"] = False
            ui_state["measure_end_t"] = time.perf_counter() + 2.0
            ui_state["status"] = "measuring synthetic CoP..."

    def status_fn():
        rx.advance()
        if ui_state["cop_measuring"] and time.perf_counter() >= ui_state["measure_end_t"]:
            ui_state["cop_measuring"] = False
            ui_state["can_start"] = not rx.running
            if rx.last is not None:
                _, cop_now = forces.combined(forces.from_state(rx.last))
                ui_state["cop_baseline_mm"] = None if cop_now is None else [float(cop_now[0]), float(cop_now[1])]
            ui_state["status"] = "CoP baseline measured — press Start"
        return ui_state

    srv = DashboardServer(
        rx,
        pose_src,
        window_s=args.window,
        rate_hz=args.rate,
        port=args.port,
        controls_enabled=not args.read_only,
        protocol_name="synthetic_demo",
        status_fn=status_fn,
        on_command=on_command,
        open_window=not args.no_browser,
    ).start()
    print(f"Dashboard self-test serving at {srv.url}")
    t0 = time.perf_counter()
    try:
        while not srv.close_requested.is_set():
            if args.seconds is not None and (time.perf_counter() - t0) >= args.seconds:
                break
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        srv.close()

    if srv.update_times:
        u = np.array(srv.update_times) * 1000.0
        print(f"{len(u)} updates; step() mean {u.mean():.3f} ms, p95 {np.percentile(u, 95):.3f} ms, max {u.max():.2f} ms")


if __name__ == "__main__":
    _run_selftest()
