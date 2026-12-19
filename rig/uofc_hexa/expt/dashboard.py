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
import copy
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

from uofc_hexa.expt import forces, gui_state as gui_state_mod, packet, protocol, scene3d, scope
from uofc_hexa.hexapod import level_move as lm

DEFAULT_PORT = 7070
PORT_SCAN_COUNT = 21  # inclusive scan: port .. port + 20
MAX_HISTORY_POINTS = 300
WEB_DIR = Path(__file__).resolve().parent / "web"

STATE_ORDER = [0, 6, 1, 2, 3, 4, 5, 9]
STATE_COLORS = {
    0: "#9e9e9e",
    6: "#b58900",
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
_AUX_IDX = [_COL["ai13"], _COL["ai14"], _COL["ai15"]]
_SUPPORTED_COMMANDS = frozenset({
    "measure_cop", "start", "pause", "stop", "kneel", "ready_position", "toggle_kneel", "cal_accel", "close",
})


def _clean_accel_cal(val) -> dict | None:
    if not isinstance(val, dict):
        return None
    status = str(val.get("status") or "").strip()
    label = str(val.get("label") or "").strip()
    if not status and not label:
        return None
    lag = val.get("pose_lag_ms")
    return {
        "status": status,
        "label": label or f"Cal: {status}",
        "detail": str(val.get("detail") or ""),
        "pose_lag_ms": None if lag is None else _clean_int(lag, 0),
        "path": str(val.get("path") or ""),
    }


def _clean_last_grade(val) -> dict | None:
    if not isinstance(val, dict):
        return None
    grade = str(val.get("grade") or "").strip()
    if not grade:
        return None
    score_raw = val.get("score")
    score = None if score_raw is None else _clean_int(score_raw, 0)
    return {
        "trial": _clean_int(val.get("trial"), 0),
        "grade": grade,
        "score": score,
        "spoken_text": str(val.get("spoken_text") or grade),
        "cop_deviation_nd": _clean_float(val.get("cop_deviation_nd"), 3),
        "return_time_s": _clean_float(val.get("return_time_s"), 2),
        "mean_score": _clean_float(val.get("mean_score"), 1),
        "sum_cop_mm": _clean_float(val.get("sum_cop_mm"), 1),
        "sum_return_s": _clean_float(val.get("sum_return_s"), 2),
        "n_graded": _clean_int(val.get("n_graded"), 0) if val.get("n_graded") is not None else None,
    }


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


def _clean_home3(val, ndigits: int = 2) -> list[float]:
    if val is None:
        return [0.0, 0.0, 0.0]
    try:
        out = [_clean_float(val[i], ndigits, 0.0) for i in range(3)]
        return [0.0 if v is None else v for v in out]
    except (TypeError, IndexError):
        return [0.0, 0.0, 0.0]


def _clean_return_mode(val) -> int:
    if val is None:
        return 0
    if isinstance(val, str):
        low = val.strip().lower()
        return 1 if low in ("1", "return_stationkeep", "stationkeep", "no_return") else 0
    return 1 if _clean_int(val, 0) != 0 else 0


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
    *,
    protocol_path: str = "",
    protocols: list[dict] | None = None,
    subject: dict | None = None,
    scope_catalog: list[dict] | None = None,
    home_xyz_mm=None,
    gui_state: dict | None = None,
) -> dict:
    """Build the static geometry & metadata payload served at GET /api/geometry."""
    clean_gui_state = (
        gui_state_mod.deep_merge(gui_state_mod.DEFAULT_GUI_STATE, gui_state)
        if isinstance(gui_state, dict)
        else copy.deepcopy(gui_state_mod.DEFAULT_GUI_STATE)
    )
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
        "protocol_path": str(protocol_path or ""),
        "protocols": list(protocols) if protocols is not None else [],
        "subject": dict(subject) if isinstance(subject, dict) else {"name": "", "height_cm": None, "leg_length_cm": None},
        "scope_catalog": list(scope_catalog) if scope_catalog is not None else [],
        "home_xyz_mm": _clean_home3(home_xyz_mm),
        "window_s": float(window_s),
        "gui_state": clean_gui_state,
    }


def _accel_trace_stats(vals: np.ndarray) -> tuple[float | None, float | None, float | None]:
    finite = vals[np.isfinite(vals)]
    if finite.size == 0:
        return None, None, None
    return (
        round(float(finite[-1]), 4),
        round(float(np.min(finite)), 4),
        round(float(np.max(finite)), 4),
    )


def build_accel_scope_frame(
    rx,
    *,
    window_s: float = 20.0,
    max_points: int = MAX_HISTORY_POINTS,
    cal_obj: dict | None = None,
    aux_baseline_v: list[float] | tuple[float, ...] | np.ndarray | None = None,
    sg_snapshot: np.ndarray | None = None,
) -> dict | None:
    """Slice AI 13..15 from `rx` and return calibrated (or ADXL354 0.40 V/g) acceleration in g.

    Returns `None` if no snapshot samples are available.
    """
    d = sg_snapshot
    if d is None and rx is not None:
        snap_fn = getattr(rx, "snapshot", None)
        if callable(snap_fn):
            d = snap_fn(int(max(window_s, 1.0) * 1000 * 1.1))
    if d is None or len(d) == 0:
        return None

    t_col = d[:, _COL["t"]]
    t_last = float(t_col[-1]) if math.isfinite(float(t_col[-1])) else None
    if t_last is not None:
        mask = np.isfinite(t_col) & (t_col >= t_last - window_s)
        if mask.any():
            d = d[mask]
            t_col = d[:, _COL["t"]]

    max_pts = max(1, int(max_points))
    step = max(1, -(-len(d) // max_pts))
    ds = d[::-1][::step][::-1]  # decimate while preserving newest sample
    t_ref = float(t_col[-1]) if (len(t_col) and math.isfinite(float(t_col[-1]))) else 0.0
    rel_t = _clean_array(ds[:, _COL["t"]] - t_ref, 3)

    base_v: np.ndarray | None = None
    if aux_baseline_v is not None:
        try:
            b_arr = np.asarray(aux_baseline_v, dtype=np.float64)
            if b_arr.shape == (3,) and np.all(np.isfinite(b_arr)):
                base_v = b_arr
        except (TypeError, ValueError):
            base_v = None
    if base_v is None:
        win_ai = d[:, _AUX_IDX].astype(np.float64)
        med = np.zeros(3, dtype=np.float64)
        for j in range(3):
            col_j = win_ai[:, j]
            fin = col_j[np.isfinite(col_j)]
            med[j] = float(np.median(fin)) if fin.size > 0 else 0.0
        base_v = med

    ai = ds[:, _AUX_IDX].astype(np.float64)
    ai_d = ai - base_v[None, :]

    S_mat: np.ndarray | None = None
    if isinstance(cal_obj, dict) and cal_obj.get("S_ms2_per_v") is not None:
        try:
            s_arr = np.asarray(cal_obj["S_ms2_per_v"], dtype=np.float64)
            if (
                s_arr.ndim == 2
                and s_arr.shape in ((2, 3), (3, 3))
                and np.all(np.isfinite(s_arr))
                and np.any(s_arr != 0.0)
            ):
                S_mat = s_arr
        except (TypeError, ValueError):
            S_mat = None

    g0 = float(protocol.GRAVITY_M_S2)
    v_per_g = float(gui_state_mod.ADXL354_DEFAULT_V_PER_G)

    if S_mat is not None and S_mat.shape == (3, 3):
        acc_g = (ai_d @ S_mat.T) / g0
        cal_mode = "calibrated"
        scale_note = "Calibrated 3×3 S (g)"
        raw_traces = (
            ("sway_g", "Sway", acc_g[:, 0]),
            ("surge_g", "Surge", acc_g[:, 1]),
            ("heave_g", "Heave", acc_g[:, 2]),
        )
    elif S_mat is not None and S_mat.shape == (2, 3):
        acc_xy_g = (ai_d @ S_mat.T) / g0
        ai15_g = ai_d[:, 2] / v_per_g
        cal_mode = "calibrated_2d"
        scale_note = "Calibrated 2×3 S + AI15 0.40 V/g"
        raw_traces = (
            ("sway_g", "Sway", acc_xy_g[:, 0]),
            ("surge_g", "Surge", acc_xy_g[:, 1]),
            ("ai15_g", "AI 15 (Z)", ai15_g),
        )
    else:
        acc_g = ai_d / v_per_g
        cal_mode = "uncalibrated"
        scale_note = "Uncalibrated 0.40 V/g (ADXL354 ±2g)"
        raw_traces = (
            ("ai13_g", "AI 13 (X)", acc_g[:, 0]),
            ("ai14_g", "AI 14 (Y)", acc_g[:, 1]),
            ("ai15_g", "AI 15 (Z)", acc_g[:, 2]),
        )

    traces = []
    for tid, label, vals in raw_traces:
        last_v, min_v, max_v = _accel_trace_stats(vals)
        traces.append({
            "id": tid,
            "label": label,
            "unit": "g",
            "v": _clean_array(vals, 4),
            "last": last_v,
            "min": min_v,
            "max": max_v,
        })

    return {
        "cal_mode": cal_mode,
        "scale_note": scale_note,
        "window_s": float(window_s),
        "t": rel_t,
        "traces": traces,
    }


def _extract_live_comp_matrices(
    active_accel_cal: dict | None,
    aux_baseline_v: list[float] | tuple[float, ...] | np.ndarray | None = None,
) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
    """Return `(K_right (6,3), K_left (6,3), baseline_v (3,))` if `active_accel_cal` is valid, else None."""
    if not isinstance(active_accel_cal, dict):
        return None
    kr_raw = active_accel_cal.get("K_right")
    kl_raw = active_accel_cal.get("K_left")
    if kr_raw is None or kl_raw is None:
        return None
    try:
        K_r = np.asarray(kr_raw, dtype=np.float64)
        K_l = np.asarray(kl_raw, dtype=np.float64)
        if K_r.shape != (6, 3) or K_l.shape != (6, 3):
            return None
        if aux_baseline_v is not None and len(aux_baseline_v) == 3:
            base = np.asarray(aux_baseline_v, dtype=np.float64)
        else:
            aux = active_accel_cal.get("aux_channels") or {}
            base = np.array([
                float((aux.get("ai13") or {}).get("baseline_v", 0.0)),
                float((aux.get("ai14") or {}).get("baseline_v", 0.0)),
                float((aux.get("ai15") or {}).get("baseline_v", 0.0)),
            ], dtype=np.float64)
        if not (np.all(np.isfinite(K_r)) and np.all(np.isfinite(K_l)) and np.all(np.isfinite(base))):
            return None
        return K_r, K_l, base
    except Exception:
        return None


def _combined_from_loads(loads: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Compute `(fz_total, cop_mm)` directly from plate loads of shape `(..., 2, 6)`."""
    pc, loaded = forces.plate_cops(loads)
    fz = loads[..., 2]
    fz_tot = fz.sum(axis=-1)
    w = np.where(loaded, fz, 0.0)
    wsum = w.sum(axis=-1)
    with np.errstate(invalid="ignore", divide="ignore"):
        cop = (np.nan_to_num(pc) * w[..., None]).sum(axis=-2) / wsum[..., None]
    if loads.ndim == 2:
        if float(wsum) <= 0.0:
            cop = np.array([np.nan, np.nan], dtype=np.float64)
        return float(fz_tot), cop
    cop[wsum <= 0.0] = np.nan
    return fz_tot, cop


def _plates_for_scene_from_loads(loads_now: np.ndarray) -> list[dict]:
    pc, loaded = forces.plate_cops(loads_now)
    out = []
    for k in range(2):
        fz_k = float(loads_now[k, 2])
        if bool(loaded[k]):
            out.append({
                "cop_mm": [float(pc[k, 0]), float(pc[k, 1])],
                "force_N": [float(loads_now[k, 0]), float(loads_now[k, 1]), fz_k],
            })
        else:
            out.append({"cop_mm": None, "force_N": [0.0, 0.0, 0.0]})
    return out


def build_payload(
    rx,
    pose_src=None,
    window_s: float = 20.0,
    trail_s: float = 5.0,
    status: str = "",
    cop_baseline_mm=None,
    cop_baseline_stale: bool = False,
    cop_measuring: bool = False,
    running: bool = False,
    can_start: bool = False,
    can_measure_cop: bool | None = None,
    can_pause: bool = False,
    can_kneel: bool = False,
    can_ready_position: bool = False,
    can_quit: bool = True,
    has_relay: bool | None = None,
    platform_mode: str | None = None,
    can_load_protocol: bool = False,
    can_cal_accel: bool = False,
    accel_cal_running: bool = False,
    accel_cal: dict | None = None,
    protocol_name: str = "",
    protocol_path: str = "",
    subject: dict | None = None,
    wake_motion: bool = True,
    wake_active: bool = False,
    start_delay_s: float = 0.0,
    start_countdown_s: float = 0.0,
    pause_between_blocks: bool = False,
    hold_delsys_on_pause: bool = True,
    paused_between_blocks: bool = False,
    paused_mid_run: bool = False,
    pausing: bool = False,
    next_block_name: str = "",
    next_trial_num: int = 0,
    total_protocol_trials: int = 0,
    audio_cues: bool = False,
    grade_feedback: bool = False,
    last_grade: dict | None = None,
    compensate_forces: bool = True,
    active_accel_cal: dict | None = None,
    aux_baseline_v: list[float] | tuple[float, ...] | None = None,
    home_xyz_mm=None,
    return_mode: int | str | None = None,
    scope_registry: scope.ScopeRegistry | None = None,
    scope_channels: list[str] | tuple[str, ...] | None = None,
    accel_scope_open: bool = False,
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
    clean_grade = _clean_last_grade(last_grade)
    clean_accel_cal = _clean_accel_cal(accel_cal)
    raw_home = home_xyz_mm if home_xyz_mm is not None else getattr(pose_src, "home_xyz_mm", None)
    clean_home = _clean_home3(raw_home)
    clean_ret_mode = _clean_return_mode(return_mode)
    resolved_has_relay = (pose_src is not None) if has_relay is None else bool(has_relay)
    if platform_mode is None:
        resolved_pm = str(getattr(pose_src, "platform_mode", "ready") or "ready")
    else:
        resolved_pm = str(platform_mode or "ready")
    pm_locked = resolved_pm in ("kneeling", "knelt", "lifting", "held")
    resolved_can_measure = (not running and not cop_measuring and not pm_locked) if can_measure_cop is None else bool(can_measure_cop)

    rx_rate = _clean_float(getattr(rx, "rate", 0.0), 1, 0.0) if rx is not None else 0.0
    rx_lost = int(getattr(rx, "lost", 0) or 0) if rx is not None else 0
    rx_bad = int(getattr(rx, "bad", 0) or 0) if rx is not None else 0
    clean_subject = dict(subject) if isinstance(subject, dict) else {"name": "", "height_cm": None, "leg_length_cm": None}
    scope_cat_ver = len(scope_registry.catalog()) if scope_registry is not None else 0

    s = getattr(rx, "last", None) if rx is not None else None
    if s is None:
        scene_frame = scene3d.frame(clean_pose, None, None)
        scene_frame["home"] = clean_home
        if clean_pose is None and dev_state is not None:
            scene_frame["state"] = int(dev_state)
        scope_frame = (
            scope_registry.build_frame(rx, scope_channels, window_s=window_s, max_points=max_points)
            if (include_history and scope_registry is not None and scope_channels)
            else None
        )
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
                "cop_baseline_stale": bool(cop_baseline_stale),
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
                "can_measure_cop": resolved_can_measure,
                "can_pause": bool(can_pause),
                "can_kneel": bool(can_kneel),
                "can_ready_position": bool(can_ready_position),
                "can_quit": bool(can_quit),
                "has_relay": resolved_has_relay,
                "platform_mode": resolved_pm,
                "can_load_protocol": bool(can_load_protocol),
                "can_cal_accel": bool(can_cal_accel),
                "accel_cal_running": bool(accel_cal_running),
                "accel_cal": clean_accel_cal,
                "protocol_name": str(protocol_name or ""),
                "protocol_path": str(protocol_path or ""),
                "subject": clean_subject,
                "wake_motion": bool(wake_motion),
                "wake_active": bool(wake_active),
                "start_delay_s": round(max(0.0, float(start_delay_s)), 2),
                "start_countdown_s": round(max(0.0, float(start_countdown_s)), 2),
                "pause_between_blocks": bool(pause_between_blocks),
                "hold_delsys_on_pause": bool(hold_delsys_on_pause),
                "paused_between_blocks": bool(paused_between_blocks),
                "paused_mid_run": bool(paused_mid_run),
                "pausing": bool(pausing),
                "next_block_name": str(next_block_name or ""),
                "next_trial_num": int(next_trial_num or 0),
                "total_protocol_trials": int(total_protocol_trials or 0),
                "audio_cues": bool(audio_cues),
                "grade_feedback": bool(grade_feedback),
                "last_grade": clean_grade,
                "compensate_forces": bool(compensate_forces),
                "compensate_forces_active": False,
                "home_xyz_mm": clean_home,
                "return_mode": clean_ret_mode,
                "scope_catalog_ver": scope_cat_ver,
            },
            "history": None,
            "scope": scope_frame,
            "accel_scope": None,
        }

    ai12 = forces.from_state(s)
    loads_now = forces.plate_loads(ai12).astype(np.float64, copy=True)
    comp_mats = _extract_live_comp_matrices(active_accel_cal, aux_baseline_v) if compensate_forces else None
    comp_active = comp_mats is not None
    if comp_mats is not None:
        K_r, K_l, base_v = comp_mats
        d_ai_now = np.array([
            float(getattr(s, "ai13", 0.0)) - base_v[0],
            float(getattr(s, "ai14", 0.0)) - base_v[1],
            float(getattr(s, "ai15", 0.0)) - base_v[2],
        ], dtype=np.float64)
        if np.all(np.isfinite(d_ai_now)):
            loads_now[0] -= K_r @ d_ai_now
            loads_now[1] -= K_l @ d_ai_now
    pc_now, loaded_now = forces.plate_cops(loads_now)
    fz_now, cop_now = _combined_from_loads(loads_now)
    plates = _sanitize_plates_for_scene(_plates_for_scene_from_loads(loads_now))

    sp_vals = [s.sp_sway, s.sp_surge, s.sp_heave]
    sp_mm = sp_vals if all(math.isfinite(float(v)) for v in sp_vals) else None
    scene_frame = scene3d.frame(clean_pose, sp_mm, plates)
    scene_frame["home"] = clean_home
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
        "cop_baseline_stale": bool(cop_baseline_stale),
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
        "can_measure_cop": resolved_can_measure,
        "can_pause": bool(can_pause),
        "can_kneel": bool(can_kneel),
        "can_ready_position": bool(can_ready_position),
        "can_quit": bool(can_quit),
        "has_relay": resolved_has_relay,
        "platform_mode": resolved_pm,
        "can_load_protocol": bool(can_load_protocol),
        "can_cal_accel": bool(can_cal_accel),
        "accel_cal_running": bool(accel_cal_running),
        "accel_cal": clean_accel_cal,
        "protocol_name": str(protocol_name or ""),
        "protocol_path": str(protocol_path or ""),
        "subject": clean_subject,
        "wake_motion": bool(wake_motion),
        "wake_active": bool(wake_active),
        "start_delay_s": round(max(0.0, float(start_delay_s)), 2),
        "start_countdown_s": round(max(0.0, float(start_countdown_s)), 2),
        "pause_between_blocks": bool(pause_between_blocks),
        "hold_delsys_on_pause": bool(hold_delsys_on_pause),
        "paused_between_blocks": bool(paused_between_blocks),
        "paused_mid_run": bool(paused_mid_run),
        "pausing": bool(pausing),
        "next_block_name": str(next_block_name or ""),
        "next_trial_num": int(next_trial_num or 0),
        "total_protocol_trials": int(total_protocol_trials or 0),
        "audio_cues": bool(audio_cues),
        "grade_feedback": bool(grade_feedback),
        "last_grade": clean_grade,
        "compensate_forces": bool(compensate_forces),
        "compensate_forces_active": bool(comp_active),
        "home_xyz_mm": clean_home,
        "return_mode": clean_ret_mode,
        "scope_catalog_ver": scope_cat_ver,
    }

    history = None
    scope_frame = None
    accel_scope_frame = None
    raw_snap = None
    if include_history:
        snap_fn = getattr(rx, "snapshot", None)
        d = snap_fn(int(max(window_s, 1.0) * 1000 * 1.1)) if callable(snap_fn) else None
        raw_snap = d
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

            loads = forces.plate_loads(ds[:, _AI0:_AI0 + 12]).astype(np.float64, copy=True)  # (m, 2, 6)
            if comp_mats is not None:
                K_r, K_l, base_v = comp_mats
                ai_ds = np.nan_to_num(ds[:, _AUX_IDX].astype(np.float64) - base_v[None, :], nan=0.0)
                loads[:, 0, :] -= ai_ds @ K_r.T
                loads[:, 1, :] -= ai_ds @ K_l.T
            fz_r = loads[:, 0, 2]
            fz_l = loads[:, 1, 2]
            fz_sum = loads[:, :, 2].sum(axis=1)
            _, cop_ds = _combined_from_loads(loads)

            if math.isfinite(float(t_col[-1])):
                tr = d[t_col >= t_col[-1] - trail_s]
                if len(tr) == 0:
                    tr = d[-1:]
            else:
                tr = d
            tr_step = max(1, -(-len(tr) // max_pts))
            tr = tr[::-1][::tr_step][::-1]
            tr_loads = forces.plate_loads(tr[:, _AI0:_AI0 + 12]).astype(np.float64, copy=True)
            if comp_mats is not None:
                K_r, K_l, base_v = comp_mats
                ai_tr = np.nan_to_num(tr[:, _AUX_IDX].astype(np.float64) - base_v[None, :], nan=0.0)
                tr_loads[:, 0, :] -= ai_tr @ K_r.T
                tr_loads[:, 1, :] -= ai_tr @ K_l.T
            _, cop_tr = _combined_from_loads(tr_loads)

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
        if scope_registry is not None and scope_channels:
            scope_frame = scope_registry.build_frame(
                rx,
                scope_channels,
                window_s=window_s,
                max_points=max_points,
                sg_snapshot=raw_snap,
            )
        if accel_scope_open:
            accel_scope_frame = build_accel_scope_frame(
                rx,
                window_s=window_s,
                max_points=max_points,
                cal_obj=active_accel_cal,
                aux_baseline_v=aux_baseline_v,
                sg_snapshot=raw_snap,
            )

    return {
        "scene": scene_frame,
        "summary": summary,
        "history": history,
        "scope": scope_frame,
        "accel_scope": accel_scope_frame,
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
    *,
    maximized: bool = False,
    fullscreen: bool = False,
    profile_name: str | None = None,
) -> dict:
    """Open the dashboard in a frameless Chromium/Edge/Chrome `--app` window, falling back to browser."""
    del title  # Chromium `--app` uses the page <title>
    exe = _find_app_browser()
    if exe:
        cmd = [
            exe,
            f"--app={url}",
            "--new-window",
        ]
        if profile_name:
            import tempfile
            prof_dir = Path(tempfile.gettempdir()) / str(profile_name)
            cmd.extend([
                f"--user-data-dir={prof_dir}",
                "--no-first-run",
                "--no-default-browser-check",
            ])
        if fullscreen:
            cmd.append("--start-fullscreen")
        elif maximized:
            cmd.append("--start-maximized")
        else:
            cmd.append(f"--window-size={int(width)},{int(height)}")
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
    *,
    maximized: bool = True,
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

    try:
        win = webview.create_window(title, url, width=int(width), height=int(height), maximized=bool(maximized))
    except TypeError:
        win = webview.create_window(title, url, width=int(width), height=int(height))
    events = getattr(win, "events", None)
    if events is not None and hasattr(events, "closed"):
        events.closed += _handle_closed
    webview.start()
    _handle_closed()
    return True


_TK_FILE_DIALOG_SCRIPT = (
    "import sys, tkinter as tk\n"
    "from tkinter import filedialog\n"
    "init_dir = sys.argv[1] if len(sys.argv) > 1 and sys.argv[1] else ''\n"
    "root = tk.Tk()\n"
    "root.withdraw()\n"
    "try:\n"
    "    root.attributes('-topmost', True)\n"
    "    root.lift()\n"
    "    root.focus_force()\n"
    "except Exception:\n"
    "    pass\n"
    "path = filedialog.askopenfilename(\n"
    "    title='Select Hexapod Protocol JSON',\n"
    "    initialdir=init_dir or None,\n"
    "    filetypes=[('Protocol JSON', '*.json'), ('All files', '*.*')],\n"
    ")\n"
    "root.destroy()\n"
    "if path:\n"
    "    print(path)\n"
)


def open_protocol_file_dialog(initial_dir: Path | str | None = None) -> str | None:
    """Open the native OS file explorer dialog in an isolated subprocess and return the picked path.

    Running the dialog in a child process avoids thread-affinity crashes (macOS AppKit / Windows
    Tk/COM STA) and keeps the Tornado WebSocket IOLoop completely non-blocking.
    """
    start_dir = ""
    if initial_dir:
        try:
            p = Path(initial_dir)
            if p.is_file():
                p = p.parent
            if p.is_dir():
                start_dir = str(p.resolve())
        except OSError:
            start_dir = ""

    # macOS: prefer native Finder via osascript (instant, crisp native sheet).
    if sys.platform == "darwin" and shutil.which("osascript"):
        try:
            loc_clause = ""
            if start_dir:
                escaped = start_dir.replace("\\", "\\\\").replace('"', '\\"')
                loc_clause = f' default location POSIX file "{escaped}"'
            script = (
                f'POSIX path of (choose file with prompt "Select Hexapod Protocol JSON" '
                f'of type {{"public.json", "json"}}{loc_clause})'
            )
            res = subprocess.run(
                ["osascript", "-e", script],
                capture_output=True,
                text=True,
                timeout=300,
                check=False,
            )
            if res.returncode == 0:
                picked = res.stdout.strip()
                return picked or None
            # User clicked Cancel (-128) -> return None cleanly.
            if "-128" in (res.stderr or "") or "User canceled" in (res.stderr or ""):
                return None
        except Exception:
            pass

    # Cross-platform Tk subprocess (Windows native Explorer dialog, Linux Tk, macOS fallback).
    try:
        creationflags = getattr(subprocess, "CREATE_NO_WINDOW", 0) if sys.platform == "win32" else 0
        res = subprocess.run(
            [sys.executable, "-c", _TK_FILE_DIALOG_SCRIPT, start_dir],
            capture_output=True,
            text=True,
            timeout=300,
            check=False,
            creationflags=creationflags,
        )
        if res.returncode == 0:
            picked = res.stdout.strip()
            return picked or None
    except Exception:
        pass

    # Windows fallback if tkinter is unavailable: PowerShell Windows Forms OpenFileDialog.
    if sys.platform == "win32" and shutil.which("powershell"):
        try:
            escaped = start_dir.replace("'", "''")
            ps_script = (
                "Add-Type -AssemblyName System.Windows.Forms; "
                "$d = New-Object System.Windows.Forms.OpenFileDialog; "
                "$d.Title = 'Select Hexapod Protocol JSON'; "
                "$d.Filter = 'Protocol JSON (*.json)|*.json|All files (*.*)|*.*'; "
                + (f"$d.InitialDirectory = '{escaped}'; " if escaped else "")
                + "if ($d.ShowDialog() -eq [System.Windows.Forms.DialogResult]::OK) { Write-Output $d.FileName }"
            )
            res = subprocess.run(
                ["powershell", "-NoProfile", "-STA", "-Command", ps_script],
                capture_output=True,
                text=True,
                timeout=300,
                check=False,
                creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
            )
            if res.returncode == 0:
                picked = res.stdout.strip()
                return picked or None
        except Exception:
            pass

    # Linux fallback if tkinter is unavailable: zenity.
    if sys.platform.startswith("linux") and shutil.which("zenity"):
        try:
            cmd = [
                "zenity", "--file-selection",
                "--title=Select Hexapod Protocol JSON",
                "--file-filter=Protocol JSON | *.json",
            ]
            if start_dir:
                cmd.append(f"--filename={start_dir.rstrip('/')}/")
            res = subprocess.run(cmd, capture_output=True, text=True, timeout=300, check=False)
            if res.returncode == 0:
                picked = res.stdout.strip()
                return picked or None
        except Exception:
            pass

    return None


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
        protocol_path: str = "",
        protocol_dirs: list[Path | str] | None = None,
        protocol_picker=None,
        subject: dict | None = None,
        home_xyz_mm=None,
        scope_registry: scope.ScopeRegistry | None = None,
        gui_state: dict | None = None,
        status_fn=None,
        tick_fn=None,
        on_command=None,
        on_protocol_load=None,
        on_metadata=None,
        on_options=None,
        on_gui_state_save=None,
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
        self.protocol_path = str(protocol_path or "")
        self.protocol_dirs = list(protocol_dirs) if protocol_dirs is not None else []
        self._protocol_picker = protocol_picker if callable(protocol_picker) else open_protocol_file_dialog
        self._browse_lock = threading.Lock()
        self.scope_registry = scope_registry if scope_registry is not None else scope.ScopeRegistry()
        self.status_fn = status_fn
        self.tick_fn = tick_fn
        self.on_command = on_command
        self.on_protocol_load = on_protocol_load
        self.on_metadata = on_metadata
        self.on_options = on_options
        self._on_gui_state_save = on_gui_state_save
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
            "cop_baseline_stale": False,
            "cop_measuring": False,
            "running": False,
            "can_start": False,
            "can_measure_cop": True,
            "can_pause": False,
            "can_kneel": False,
            "can_ready_position": False,
            "can_quit": True,
            "has_relay": pose_src is not None,
            "platform_mode": "ready",
            "can_load_protocol": bool(controls_enabled),
            "can_cal_accel": False,
            "accel_cal_running": False,
            "accel_cal": None,
            "protocol_name": self.protocol_name,
            "protocol_path": self.protocol_path,
            "subject": dict(subject) if isinstance(subject, dict) else {"name": "", "height_cm": None, "leg_length_cm": None},
            "wake_motion": True,
            "wake_active": False,
            "pause_between_blocks": False,
            "hold_delsys_on_pause": True,
            "paused_between_blocks": False,
            "paused_mid_run": False,
            "pausing": False,
            "next_block_name": "",
            "next_trial_num": 0,
            "total_protocol_trials": 0,
            "audio_cues": False,
            "grade_feedback": False,
            "last_grade": None,
            "home_xyz_mm": _clean_home3(home_xyz_mm),
            "return_mode": 0,
        }
        self._gui_state: dict = (
            gui_state_mod.deep_merge(gui_state_mod.DEFAULT_GUI_STATE, gui_state)
            if isinstance(gui_state, dict)
            else copy.deepcopy(gui_state_mod.DEFAULT_GUI_STATE)
        )
        accel_cfg = self._gui_state.get("accel_scope") if isinstance(self._gui_state.get("accel_scope"), dict) else {}
        self._accel_scope_open: bool = bool(accel_cfg.get("open", False))
        scope_cfg = self._gui_state.get("scope") if isinstance(self._gui_state.get("scope"), dict) else {}
        init_scope_channels: list[str] = []
        if bool(scope_cfg.get("open", False)):
            for ch in scope_cfg.get("channels") or ():
                if isinstance(ch, str) and ch.strip() and ch.strip() not in init_scope_channels:
                    init_scope_channels.append(ch.strip())
                if len(init_scope_channels) >= scope.MAX_ACTIVE_CHANNELS:
                    break
        self._scope_channels: list[str] = init_scope_channels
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

    def add_protocol_dir(self, path_or_dir: Path | str) -> None:
        """Remember an extra directory so its protocols remain listed in the dropdown."""
        try:
            p = Path(path_or_dir)
            if p.is_file():
                p = p.parent
            if not p.is_dir():
                return
            resolved = p.resolve()
        except OSError:
            return
        with self._state_lock:
            existing = {Path(d).resolve() for d in self.protocol_dirs if Path(d).exists()}
            if resolved not in existing:
                self.protocol_dirs.append(resolved)

    def browse_initial_dir(self) -> Path:
        """Pick the best starting directory for the native file explorer dialog."""
        with self._state_lock:
            cur_path = str(self._pushed_state.get("protocol_path") or self.protocol_path or "")
        if cur_path:
            try:
                p = Path(cur_path)
                if p.is_file() and p.parent.is_dir():
                    return p.parent
                if p.is_dir():
                    return p
            except OSError:
                pass
        user_dir = protocol.default_protocol_dir(create=False)
        if user_dir.is_dir():
            return user_dir
        builtin_dir = protocol.builtin_protocol_dir()
        if builtin_dir.is_dir():
            return builtin_dir
        return Path.home()

    def list_protocols(self) -> list[dict]:
        with self._state_lock:
            extra = list(self.protocol_dirs)
            cur_path = str(self._pushed_state.get("protocol_path") or self.protocol_path or "")
        if cur_path:
            extra.append(Path(cur_path).parent)
        return protocol.list_available_protocols(extra)

    def geometry(self) -> dict:
        with self._state_lock:
            subj = dict(self._pushed_state.get("subject") or {})
            pname = str(self._pushed_state.get("protocol_name") or self.protocol_name)
            ppath = str(self._pushed_state.get("protocol_path") or self.protocol_path)
            home_xyz = list(self._pushed_state.get("home_xyz_mm") or [0.0, 0.0, 0.0])
            gs_copy = copy.deepcopy(self._gui_state)
        return build_geometry(
            controls_enabled=self.controls_enabled,
            protocol_name=pname,
            window_s=self.window_s,
            protocol_path=ppath,
            protocols=self.list_protocols() if self.controls_enabled else [],
            subject=subj,
            scope_catalog=self.scope_registry.catalog(),
            home_xyz_mm=home_xyz,
            gui_state=gs_copy,
        )

    def set_state(
        self,
        *,
        status: str | None = None,
        cop_baseline_mm=...,
        cop_baseline_stale: bool | None = None,
        cop_measuring: bool | None = None,
        running: bool | None = None,
        can_start: bool | None = None,
        can_measure_cop: bool | None = None,
        can_pause: bool | None = None,
        can_kneel: bool | None = None,
        can_ready_position: bool | None = None,
        can_quit: bool | None = None,
        has_relay: bool | None = None,
        platform_mode: str | None = None,
        can_load_protocol: bool | None = None,
        can_cal_accel: bool | None = None,
        accel_cal_running: bool | None = None,
        accel_cal=...,
        protocol_name: str | None = None,
        protocol_path: str | None = None,
        subject: dict | None = None,
        wake_motion: bool | None = None,
        wake_active: bool | None = None,
        start_delay_s: float | None = None,
        start_countdown_s: float | None = None,
        pause_between_blocks: bool | None = None,
        hold_delsys_on_pause: bool | None = None,
        paused_between_blocks: bool | None = None,
        paused_mid_run: bool | None = None,
        pausing: bool | None = None,
        next_block_name: str | None = None,
        next_trial_num: int | None = None,
        total_protocol_trials: int | None = None,
        audio_cues: bool | None = None,
        grade_feedback: bool | None = None,
        last_grade=...,
        compensate_forces: bool | None = None,
        active_accel_cal=...,
        aux_baseline_v=...,
        home_xyz_mm=None,
        return_mode: int | str | None = None,
    ) -> None:
        """Optionally push UI status fields thread-safely (alternative to passing `status_fn`)."""
        with self._state_lock:
            if status is not None:
                self._pushed_state["status"] = str(status)
            if cop_baseline_mm is not ...:
                self._pushed_state["cop_baseline_mm"] = cop_baseline_mm
            if cop_baseline_stale is not None:
                self._pushed_state["cop_baseline_stale"] = bool(cop_baseline_stale)
            if cop_measuring is not None:
                self._pushed_state["cop_measuring"] = bool(cop_measuring)
            if running is not None:
                self._pushed_state["running"] = bool(running)
            if can_start is not None:
                self._pushed_state["can_start"] = bool(can_start)
            if can_measure_cop is not None:
                self._pushed_state["can_measure_cop"] = bool(can_measure_cop)
            if can_pause is not None:
                self._pushed_state["can_pause"] = bool(can_pause)
            if can_kneel is not None:
                self._pushed_state["can_kneel"] = bool(can_kneel)
            if can_ready_position is not None:
                self._pushed_state["can_ready_position"] = bool(can_ready_position)
            if can_quit is not None:
                self._pushed_state["can_quit"] = bool(can_quit)
            if has_relay is not None:
                self._pushed_state["has_relay"] = bool(has_relay)
            if platform_mode is not None:
                self._pushed_state["platform_mode"] = str(platform_mode)
            if can_load_protocol is not None:
                self._pushed_state["can_load_protocol"] = bool(can_load_protocol)
            if can_cal_accel is not None:
                self._pushed_state["can_cal_accel"] = bool(can_cal_accel)
            if accel_cal_running is not None:
                self._pushed_state["accel_cal_running"] = bool(accel_cal_running)
            if accel_cal is not ...:
                self._pushed_state["accel_cal"] = dict(accel_cal) if isinstance(accel_cal, dict) else None
            if protocol_name is not None:
                self._pushed_state["protocol_name"] = str(protocol_name)
                self.protocol_name = str(protocol_name)
            if protocol_path is not None:
                self._pushed_state["protocol_path"] = str(protocol_path)
                self.protocol_path = str(protocol_path)
            if subject is not None:
                self._pushed_state["subject"] = dict(subject)
            if wake_motion is not None:
                self._pushed_state["wake_motion"] = bool(wake_motion)
            if wake_active is not None:
                self._pushed_state["wake_active"] = bool(wake_active)
            if start_delay_s is not None:
                self._pushed_state["start_delay_s"] = max(0.0, float(start_delay_s))
            if start_countdown_s is not None:
                self._pushed_state["start_countdown_s"] = max(0.0, float(start_countdown_s))
            if pause_between_blocks is not None:
                self._pushed_state["pause_between_blocks"] = bool(pause_between_blocks)
            if hold_delsys_on_pause is not None:
                self._pushed_state["hold_delsys_on_pause"] = bool(hold_delsys_on_pause)
            if paused_between_blocks is not None:
                self._pushed_state["paused_between_blocks"] = bool(paused_between_blocks)
            if paused_mid_run is not None:
                self._pushed_state["paused_mid_run"] = bool(paused_mid_run)
            if pausing is not None:
                self._pushed_state["pausing"] = bool(pausing)
            if next_block_name is not None:
                self._pushed_state["next_block_name"] = str(next_block_name)
            if next_trial_num is not None:
                self._pushed_state["next_trial_num"] = int(next_trial_num)
            if total_protocol_trials is not None:
                self._pushed_state["total_protocol_trials"] = int(total_protocol_trials)
            if audio_cues is not None:
                self._pushed_state["audio_cues"] = bool(audio_cues)
            if grade_feedback is not None:
                self._pushed_state["grade_feedback"] = bool(grade_feedback)
            if last_grade is not ...:
                self._pushed_state["last_grade"] = dict(last_grade) if isinstance(last_grade, dict) else None
            if compensate_forces is not None:
                self._pushed_state["compensate_forces"] = bool(compensate_forces)
            if active_accel_cal is not ...:
                self._pushed_state["active_accel_cal"] = active_accel_cal if isinstance(active_accel_cal, dict) else None
            if aux_baseline_v is not ...:
                self._pushed_state["aux_baseline_v"] = list(aux_baseline_v) if aux_baseline_v is not None else None
            if home_xyz_mm is not None:
                self._pushed_state["home_xyz_mm"] = _clean_home3(home_xyz_mm)
            if return_mode is not None:
                self._pushed_state["return_mode"] = _clean_return_mode(return_mode)

    def set_scope_channels(self, channels: list[str] | tuple[str, ...]) -> list[str]:
        cleaned: list[str] = []
        for ch in channels or ():
            if isinstance(ch, str) and ch.strip() and ch.strip() not in cleaned:
                cleaned.append(ch.strip())
            if len(cleaned) >= scope.MAX_ACTIVE_CHANNELS:
                break
        with self._state_lock:
            self._scope_channels = cleaned
        for c in list(self.clients):
            self._need_history.add(c)
        return list(cleaned)

    def set_accel_scope_open(self, is_open: bool) -> bool:
        flag = bool(is_open)
        with self._state_lock:
            self._accel_scope_open = flag
            if isinstance(self._gui_state.get("accel_scope"), dict):
                self._gui_state["accel_scope"]["open"] = flag
            else:
                self._gui_state["accel_scope"] = gui_state_mod.deep_merge(
                    gui_state_mod.DEFAULT_GUI_STATE["accel_scope"], {"open": flag}
                )
        for c in list(self.clients):
            self._need_history.add(c)
        if self.clients and self.loop is not None:
            try:
                msg_str = _dumps_json(self.build_current_payload(include_history=True))
                self._last_full_msg = msg_str
                self.loop.add_callback(self._broadcast, msg_str, True)
            except Exception:
                pass
        return flag

    def update_gui_state(self, patch: dict) -> dict:
        with self._state_lock:
            if isinstance(patch, dict):
                self._gui_state = gui_state_mod.deep_merge(self._gui_state, patch)
                accel_patch = patch.get("accel_scope")
                if isinstance(accel_patch, dict) and "open" in accel_patch:
                    self._accel_scope_open = bool(accel_patch["open"])
            return copy.deepcopy(self._gui_state)

    def _read_status_fields(self) -> dict:
        with self._state_lock:
            state = dict(self._pushed_state)
            state["scope_channels"] = list(self._scope_channels)
            state["accel_scope_open"] = bool(self._accel_scope_open)
        if callable(self.status_fn):
            res = self.status_fn()
            if isinstance(res, dict):
                for key in (
                    "status", "cop_baseline_mm", "cop_baseline_stale", "cop_measuring", "running",
                    "can_start", "can_measure_cop", "can_pause", "can_kneel", "can_ready_position",
                    "can_quit", "has_relay", "platform_mode",
                    "can_load_protocol", "can_cal_accel", "accel_cal_running", "accel_cal",
                    "protocol_name", "protocol_path", "subject",
                    "wake_motion", "wake_active", "start_delay_s", "start_countdown_s",
                    "pause_between_blocks", "hold_delsys_on_pause", "paused_between_blocks",
                    "paused_mid_run", "pausing", "next_block_name", "next_trial_num",
                    "total_protocol_trials", "audio_cues", "grade_feedback", "last_grade",
                    "compensate_forces", "active_accel_cal", "aux_baseline_v",
                    "home_xyz_mm", "return_mode",
                ):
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
            cop_baseline_stale=bool(st.get("cop_baseline_stale", False)),
            cop_measuring=bool(st.get("cop_measuring", False)),
            running=bool(st.get("running", False)),
            can_start=bool(st.get("can_start", False)),
            can_measure_cop=st.get("can_measure_cop"),
            can_pause=bool(st.get("can_pause", False)),
            can_kneel=bool(st.get("can_kneel", False)),
            can_ready_position=bool(st.get("can_ready_position", False)),
            can_quit=bool(st.get("can_quit", True)),
            has_relay=st.get("has_relay"),
            platform_mode=st.get("platform_mode"),
            can_load_protocol=bool(st.get("can_load_protocol", False)),
            can_cal_accel=bool(st.get("can_cal_accel", False)),
            accel_cal_running=bool(st.get("accel_cal_running", False)),
            accel_cal=st.get("accel_cal"),
            protocol_name=str(st.get("protocol_name") or self.protocol_name),
            protocol_path=str(st.get("protocol_path") or self.protocol_path),
            subject=st.get("subject"),
            wake_motion=bool(st.get("wake_motion", True)),
            wake_active=bool(st.get("wake_active", False)),
            start_delay_s=float(st.get("start_delay_s", 0.0)),
            start_countdown_s=float(st.get("start_countdown_s", 0.0)),
            pause_between_blocks=bool(st.get("pause_between_blocks", False)),
            hold_delsys_on_pause=bool(st.get("hold_delsys_on_pause", True)),
            paused_between_blocks=bool(st.get("paused_between_blocks", False)),
            paused_mid_run=bool(st.get("paused_mid_run", False)),
            pausing=bool(st.get("pausing", False)),
            next_block_name=str(st.get("next_block_name") or ""),
            next_trial_num=int(st.get("next_trial_num") or 0),
            total_protocol_trials=int(st.get("total_protocol_trials") or 0),
            audio_cues=bool(st.get("audio_cues", False)),
            grade_feedback=bool(st.get("grade_feedback", False)),
            last_grade=st.get("last_grade"),
            compensate_forces=bool(st.get("compensate_forces", True)),
            active_accel_cal=st.get("active_accel_cal"),
            aux_baseline_v=st.get("aux_baseline_v"),
            home_xyz_mm=st.get("home_xyz_mm"),
            return_mode=st.get("return_mode"),
            scope_registry=self.scope_registry,
            scope_channels=st.get("scope_channels"),
            accel_scope_open=bool(st.get("accel_scope_open", False)),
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

    def handle_message(self, data: dict) -> bool:
        """Dispatch a JSON message dict from WebSocket (basic commands + protocol/metadata/scope)."""
        if not isinstance(data, dict):
            return False
        cmd = data.get("cmd")
        if cmd in _SUPPORTED_COMMANDS:
            return self.handle_command(cmd)
        if cmd == "load_protocol":
            path = data.get("path")
            if isinstance(path, str) and path.strip() and callable(self.on_protocol_load):
                try:
                    self.on_protocol_load(path.strip())
                except Exception as e:
                    print(f"dashboard load_protocol error: {type(e).__name__}: {e}", file=sys.stderr)
                return True
            return False
        if cmd == "set_metadata":
            subj = data.get("subject")
            if isinstance(subj, dict):
                with self._state_lock:
                    self._pushed_state["subject"] = dict(subj)
                if callable(self.on_metadata):
                    try:
                        self.on_metadata(dict(subj))
                    except Exception as e:
                        print(f"dashboard set_metadata error: {type(e).__name__}: {e}", file=sys.stderr)
                return True
            return False
        if cmd == "set_options":
            opts = data.get("options")
            if isinstance(opts, dict):
                with self._state_lock:
                    if "wake_motion" in opts:
                        self._pushed_state["wake_motion"] = bool(opts["wake_motion"])
                    if "start_delay_s" in opts:
                        v = opts["start_delay_s"]
                        self._pushed_state["start_delay_s"] = (5.0 if v else 0.0) if isinstance(v, bool) else max(0.0, float(v))
                    if "pause_between_blocks" in opts:
                        self._pushed_state["pause_between_blocks"] = bool(opts["pause_between_blocks"])
                    if "hold_delsys_on_pause" in opts:
                        self._pushed_state["hold_delsys_on_pause"] = bool(opts["hold_delsys_on_pause"])
                    if "audio_cues" in opts:
                        self._pushed_state["audio_cues"] = bool(opts["audio_cues"])
                    if "grade_feedback" in opts:
                        self._pushed_state["grade_feedback"] = bool(opts["grade_feedback"])
                    if "compensate_forces" in opts:
                        self._pushed_state["compensate_forces"] = bool(opts["compensate_forces"])
                if callable(self.on_options):
                    try:
                        self.on_options(dict(opts))
                    except Exception as e:
                        print(f"dashboard set_options error: {type(e).__name__}: {e}", file=sys.stderr)
                return True
            return False
        if cmd in ("scope_set", "scope_select"):
            channels = data.get("channels")
            if isinstance(channels, list):
                self.set_scope_channels(channels)
                return True
            return False
        if cmd == "scope_clear":
            self.scope_registry.clear()
            return True
        if cmd == "accel_scope_toggle":
            self.set_accel_scope_open(bool(data.get("open", False)))
            return True
        if cmd == "save_gui_state":
            patch = data.get("patch")
            if isinstance(patch, dict):
                self.update_gui_state(patch)
                if callable(self._on_gui_state_save):
                    try:
                        self._on_gui_state_save(copy.deepcopy(patch))
                    except Exception as e:
                        print(f"dashboard save_gui_state error: {type(e).__name__}: {e}", file=sys.stderr)
                return True
            return False
        return False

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

        class ProtocolsHandler(tornado.web.RequestHandler):
            def get(self):
                self.set_header("Cache-Control", "no-store")
                self.set_header("Content-Type", "application/json; charset=utf-8")
                st = srv._read_status_fields()
                pname = str(st.get("protocol_name") or srv.protocol_name)
                ppath = str(st.get("protocol_path") or srv.protocol_path)
                self.write(_dumps_json({
                    "protocols": srv.list_protocols() if srv.controls_enabled else [],
                    "protocol_name": pname,
                    "protocol_path": ppath,
                }))

        class BrowseProtocolHandler(tornado.web.RequestHandler):
            async def post(self):
                import tornado.ioloop

                self.set_header("Cache-Control", "no-store")
                self.set_header("Content-Type", "application/json; charset=utf-8")
                if not srv.controls_enabled:
                    self.set_status(403)
                    self.write(_dumps_json({"cancelled": True, "error": "Protocol controls are disabled"}))
                    return
                st = srv._read_status_fields()
                pm = str(st.get("platform_mode") or "ready")
                if (
                    not st.get("can_load_protocol", False)
                    or st.get("running", False)
                    or st.get("cop_measuring", False)
                    or pm in ("kneeling", "lifting", "held")
                ):
                    self.set_status(409)
                    err_msg = (
                        "Finish or park platform transition before browsing"
                        if pm in ("kneeling", "lifting", "held")
                        else "Stop the running protocol before browsing"
                    )
                    self.write(_dumps_json({"cancelled": True, "error": err_msg}))
                    return
                if not srv._browse_lock.acquire(blocking=False):
                    self.set_status(409)
                    self.write(_dumps_json({"cancelled": True, "error": "File explorer is already open"}))
                    return
                try:
                    init_dir = srv.browse_initial_dir()
                    picked = await tornado.ioloop.IOLoop.current().run_in_executor(
                        None, srv._protocol_picker, init_dir
                    )
                except Exception as exc:
                    self.set_status(500)
                    self.write(_dumps_json({"cancelled": True, "error": f"File dialog failed: {exc}"}))
                    return
                finally:
                    srv._browse_lock.release()

                if not picked:
                    self.write(_dumps_json({
                        "cancelled": True,
                        "path": "",
                        "protocols": srv.list_protocols(),
                    }))
                    return

                resolved = Path(picked).expanduser()
                try:
                    resolved = resolved.resolve()
                except OSError:
                    pass
                if not resolved.is_file():
                    self.set_status(400)
                    self.write(_dumps_json({
                        "cancelled": False,
                        "error": f"File not found: {resolved}",
                        "protocols": srv.list_protocols(),
                    }))
                    return
                try:
                    name, trials, _ = protocol.load_full(resolved)
                except Exception as exc:
                    self.set_status(400)
                    self.write(_dumps_json({
                        "cancelled": False,
                        "error": f"Invalid protocol ({resolved.name}): {exc}",
                        "protocols": srv.list_protocols(),
                    }))
                    return
                if not trials:
                    self.set_status(400)
                    self.write(_dumps_json({
                        "cancelled": False,
                        "error": f"Protocol {resolved.name} has 0 trials",
                        "protocols": srv.list_protocols(),
                    }))
                    return

                srv.add_protocol_dir(resolved.parent)
                if callable(srv.on_protocol_load):
                    try:
                        srv.on_protocol_load(str(resolved))
                    except Exception as exc:
                        print(f"dashboard browse load_protocol error: {type(exc).__name__}: {exc}", file=sys.stderr)
                self.write(_dumps_json({
                    "cancelled": False,
                    "path": str(resolved),
                    "name": name,
                    "n_trials": len(trials),
                    "protocols": srv.list_protocols(),
                }))

        class ScopeCatalogHandler(tornado.web.RequestHandler):
            def get(self):
                self.set_header("Cache-Control", "no-store")
                self.set_header("Content-Type", "application/json; charset=utf-8")
                with srv._state_lock:
                    sel = list(srv._scope_channels)
                self.write(_dumps_json({
                    "catalog": srv.scope_registry.catalog(),
                    "selected": sel,
                }))

        class IconHandler(tornado.web.RequestHandler):
            def get(self):
                ico = web_dir / "hexapod.ico"
                if ico.is_file():
                    self.set_header("Cache-Control", "no-store")
                    self.set_header("Content-Type", "image/x-icon")
                    self.write(ico.read_bytes())
                else:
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
                    srv.handle_message(data)

            def on_close(self):
                srv._on_client_close(self)

        logging.getLogger("tornado.access").setLevel(logging.ERROR)
        return tornado.web.Application([
            (r"/", IndexHandler),
            (r"/api/geometry", GeometryHandler),
            (r"/api/protocols", ProtocolsHandler),
            (r"/api/protocols/browse", BrowseProtocolHandler),
            (r"/api/scope", ScopeCatalogHandler),
            (r"/favicon\.ico", IconHandler),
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
            self.window_info = open_dashboard_window(
                self.url,
                title=self._window_title,
                maximized=True,
                profile_name="hexapod_expt_app",
            )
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
                "ai13": 0.9 + 0.15 * math.sin(1.8 * t),
                "ai14": 0.9 + 0.12 * math.cos(1.3 * t),
                "ai15": 1.3 + 0.02 * math.sin(3.0 * t),
                "ai16": 0.0,
                "ao1": 5.0 if state in (1, 2, 3, 4) else 0.0,
                "ao2": 5.0 if (state == 2 and t_state < 0.05) else 0.0,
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
