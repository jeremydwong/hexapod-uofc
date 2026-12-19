"""Browser-based 3D Experiment Builder backend (Tornado HTTP server + exact timeline engine).

Serves the interactive HTML/Three.js Experiment Builder (`web/builder.{html,css,js}`) over local
HTTP on `127.0.0.1:<port>` (default 7075, scanning `7075..7095`), using Tornado + NumPy (zero
extra pip dependencies).

HTTP routes:
  GET  /              -> web/builder.html (Cache-Control: no-store)
  GET  /web/(.*)      -> static assets from web/ (three.min.js, OrbitControls.js, builder.{css,js})
  GET  /favicon.ico   -> web/hexapod_builder.ico (fallback hexapod.ico or 204)
  GET  /api/init      -> {geometry, presets, protocols, default_dir, initial_config, initial_path,
                          initial_spec, initial_timeline}
  POST /api/preset    -> {"name": "..."} -> {ok, name, label, config, error}
  POST /api/open      -> {"path": "..."} or {} (native OS picker) -> {ok, cancelled, path, config,
                          spec, timeline, n_trials, duration_s, checksum, home_xyz_mm,
                          stationkeep_stats, protocols, error}
  POST /api/build     -> {"config": {...}} -> {ok, error, spec, n_trials, duration_s, checksum,
                          home_xyz_mm, stationkeep_stats, timeline}
  POST /api/save      -> {"config": {...}, "path": "..."|null, "per_block": false} ->
                          {ok, cancelled, paths, protocols, error}
  POST /api/shutdown  -> cleanly stops Tornado IOLoop
"""
from __future__ import annotations

from bisect import bisect_right
import copy
import json
import logging
import math
from pathlib import Path
import shutil
import subprocess
import sys
import threading
import time

import numpy as np

from uofc_hexa.expt import command, dashboard, fsm, gui_state as gui_state_mod, protocol, scene3d
from uofc_hexa.hexapod.reachability import Reachability

DEFAULT_PORT = 7075
PORT_SCAN_COUNT = 21  # inclusive scan: port .. port + 20 (7075..7095)
WEB_DIR = Path(__file__).resolve().parent / "web"
REACH_HEAVES_MM = list(range(-40, 15, 5))  # -40, -35, ..., 0, 5, 10 mm

_CACHED_REACH: Reachability | None = None
_CACHED_GEOM_PAYLOAD: dict | None = None


def _dumps_json(obj) -> str:
    """Strict RFC-8259 JSON encoder: rejects NaN/Infinity so browser JSON.parse never fails."""
    return json.dumps(obj, separators=(",", ":"), allow_nan=False)


def _get_reachability() -> Reachability:
    global _CACHED_REACH
    if _CACHED_REACH is None:
        _CACHED_REACH = Reachability.load()
    return _CACHED_REACH


def _smoothstep(u: float) -> float:
    u = min(max(float(u), 0.0), 1.0)
    return u * u * u * (10.0 - 15.0 * u + 6.0 * u * u)


def _smoothstep_ds_du(u: float) -> float:
    u = min(max(float(u), 0.0), 1.0)
    om = 1.0 - u
    return 30.0 * u * u * om * om


def _smoothstep_d2s_du2(u: float) -> float:
    u = min(max(float(u), 0.0), 1.0)
    return 60.0 * u * (1.0 - u) * (1.0 - 2.0 * u)


def _clean_xyz(vec) -> list[float]:
    return [round(float(vec[0]), 6) + 0.0, round(float(vec[1]), 6) + 0.0, round(float(vec[2]), 6) + 0.0]


# ---------------------------------------------------------------------------
# Presets
# ---------------------------------------------------------------------------

def preset_stationkeep_demo(seed: int = 0) -> dict:
    """Stationkeep (no-return wander) demo at lowered home [0, 0, -20] mm (+4.1 cm reach)."""
    lo, hi, lam = 0.5, 3.5, 0.7
    tmed = round(protocol.truncated_exp_median(lo, hi, lam), 4)
    return {
        "name": "stationkeep_demo",
        "description": (
            "Stationkeep (no-return wander) demo at lowered home [0, 0, -20] mm (+4.1 cm reach): "
            "20 randomized +/-60 mm AP and ML perturbations at 200 mm/s without returning "
            "to center between trials, using a truncated exponential foreperiod (0.5-3.5 s)."
        ),
        "seed": int(seed),
        "home_xyz_mm": [0.0, 0.0, -20.0],
        "defaults": {
            "peak_speed_mm_s": 200.0,
            "thresh_seconds_cop_stable": 1.0,
            "cop_radius_mm": 30.0,
            "cop_sd_mm": 5.0,
            "max_wait_s": 6.0,
        },
        "cues": {
            "enabled": True,
            "beeps": 2,
            "interval_s": 0.5,
            "white_noise": False,
        },
        "trial_types": [
            {
                "id": "surge_ant_60",
                "label": "Anterior Surge (+60 mm)",
                "axis": "surge",
                "distance_mm": 60.0,
                "peak_speed_mm_s": 200.0,
            },
            {
                "id": "surge_post_60",
                "label": "Posterior Surge (-60 mm)",
                "axis": "surge",
                "distance_mm": -60.0,
                "peak_speed_mm_s": 200.0,
            },
            {
                "id": "sway_right_60",
                "label": "Sway Right (+60 mm)",
                "axis": "sway",
                "distance_mm": 60.0,
                "peak_speed_mm_s": 200.0,
            },
            {
                "id": "sway_left_60",
                "label": "Sway Left (-60 mm)",
                "axis": "sway",
                "distance_mm": -60.0,
                "peak_speed_mm_s": 200.0,
            },
        ],
        "blocks": [
            {
                "name": "Stationkeep Wander",
                "condition": "No-return 4-way AP+ML wander (-20 mm home)",
                "order_mode": "unpredictable_random",
                "return_mode": "return_stationkeep",
                "delay_mode": "random_exponential",
                "delay_s": 0.5,
                "delay_min_s": lo,
                "delay_max_s": hi,
                "delay_lambda": lam,
                "delay_median_s": tmed,
                "beeps": 2,
                "beep_gap_s": 0.5,
                "voice_cue": "",
                "grade_feedback": False,
                "stationkeep": {
                    "margin_mm": 25.0,
                    "center_bias": 0.15,
                    "max_consecutive_dir": 3,
                    "feedback_window_s": 0.0,
                },
                "counts": {
                    "surge_ant_60": 5,
                    "surge_post_60": 5,
                    "sway_right_60": 5,
                    "sway_left_60": 5,
                },
            }
        ],
    }


def _is_quiet_only_block(blk: dict, by_id: dict[str, dict]) -> bool:
    """Return True if all positive-count trials in `blk` are quiet stance / 0 mm displacement."""
    raw_counts = blk.get("counts") or {}
    pairs: list[tuple[str, int]] = []
    if isinstance(raw_counts, dict):
        for k, v in raw_counts.items():
            try:
                cnt = int(v)
            except (TypeError, ValueError):
                cnt = 0
            if cnt > 0:
                pairs.append((str(k), cnt))
    elif isinstance(raw_counts, list):
        for item in raw_counts:
            if isinstance(item, dict):
                try:
                    cnt = int(item.get("count", 0))
                except (TypeError, ValueError):
                    cnt = 0
                if cnt > 0:
                    pairs.append((str(item.get("type", "")), cnt))
    if not pairs:
        return False
    for tid, _cnt in pairs:
        tt = by_id.get(tid)
        if tt is None:
            return False
        if str(tt.get("trial_kind") or "") == "quiet_stance":
            continue
        try:
            if abs(float(tt.get("distance_mm", 0.0))) < 1e-6:
                continue
        except (TypeError, ValueError):
            pass
        return False
    return True


def _normalize_builder_config(cfg: dict, *, resolve_default_return_mode: bool = True) -> dict:
    """Normalize a builder config dict so all expected fields exist with clean types."""
    out = copy.deepcopy(cfg)
    out["name"] = str(out.get("name") or "experiment").strip() or "experiment"
    out["description"] = str(out.get("description") or "").strip()
    out["seed"] = int(out.get("seed", 0) or 0)

    raw_home = out.get("home_xyz_mm")
    if raw_home is None:
        out["home_xyz_mm"] = [0.0, 0.0, 0.0]
    else:
        out["home_xyz_mm"] = [float(raw_home[0]), float(raw_home[1]), float(raw_home[2])]

    defs = dict(protocol.DEFAULT_DEFAULTS)
    for k, v in (out.get("defaults") or {}).items():
        if v is not None and v != "":
            defs[k] = float(v)
    out["defaults"] = defs

    cues = out.get("cues")
    if not isinstance(cues, dict):
        out["cues"] = None

    tts = out.get("trial_types")
    out["trial_types"] = list(tts) if isinstance(tts, list) else []
    _, tt_by_id = protocol._index_trial_types(out["trial_types"])

    raw_proto_rm = out.get("return_mode")
    has_proto_rm = raw_proto_rm is not None and str(raw_proto_rm).strip() != ""
    proto_rm = protocol.return_mode_name(raw_proto_rm) if has_proto_rm else "return_always"
    proto_sk = out.get("stationkeep") if isinstance(out.get("stationkeep"), dict) else None

    blocks = out.get("blocks")
    norm_blocks: list[dict] = []
    any_block_sk = False
    if isinstance(blocks, list):
        for blk in blocks:
            b = copy.deepcopy(blk)
            b.setdefault("order_mode", "predictable_blocked")
            order_mode = str(b.get("order_mode") or "predictable_blocked")
            is_randomized = order_mode in ("unpredictable_random", "unpredictable_pseudo")
            is_blocked = order_mode == "predictable_blocked"
            is_quiet_only = _is_quiet_only_block(b, tt_by_id)

            raw_rm = b.get("return_mode")
            raw_rm_str = str(raw_rm).strip().lower() if raw_rm is not None else ""
            is_unset_or_default = (raw_rm is None) or (raw_rm_str in ("", "default"))

            if is_unset_or_default:
                if proto_rm == "return_stationkeep" and is_randomized and not is_quiet_only:
                    rm = "return_stationkeep"
                else:
                    rm = "return_always"
                if resolve_default_return_mode:
                    b["return_mode"] = rm
                else:
                    b.pop("return_mode", None)
            else:
                rm = protocol.return_mode_name(raw_rm)
                # Blocked and quiet-stance-only blocks always return home in the builder
                if rm == "return_stationkeep" and (is_blocked or is_quiet_only):
                    rm = "return_always"
                b["return_mode"] = rm

            if rm == "return_stationkeep":
                any_block_sk = True
                merged_sk = {**(proto_sk or {}), **(b.get("stationkeep") if isinstance(b.get("stationkeep"), dict) else {})}
                b["stationkeep"] = protocol.normalize_stationkeep_cfg(merged_sk)
            else:
                b.pop("stationkeep", None)

            b.setdefault("delay_mode", "none")
            b.setdefault("delay_s", 0.5)
            b.setdefault("delay_min_s", 0.5)
            b.setdefault("delay_max_s", 4.0)
            b.setdefault("beeps", 0)
            b.setdefault("beep_gap_s", 0.5)
            b.setdefault("voice_cue", "")
            b.setdefault("grade_feedback", False)
            b.setdefault("counts", {})
            norm_blocks.append(b)
    out["blocks"] = norm_blocks

    if has_proto_rm:
        out["return_mode"] = proto_rm
    elif any_block_sk:
        out["return_mode"] = "return_stationkeep"
    else:
        out["return_mode"] = "return_always"
    if proto_sk is not None:
        out["stationkeep"] = protocol.normalize_stationkeep_cfg(proto_sk)

    return out


_PRESET_REGISTRY: list[dict] = [
    {
        "id": "quick_pilot",
        "label": "Quick Pilot (8 trials)",
        "description": "8-trial randomized +/-50 mm AP pilot at 150 mm/s",
        "fn": protocol.preset_quick_pilot,
    },
    {
        "id": "predictability_2x2",
        "label": "Predictability 2×2",
        "description": "4-block Direction × Timing (PD-PT, PD-UT, UD-PT, UD-UT), 80 trials",
        "fn": protocol.preset_predictability_2x2,
    },
    {
        "id": "demo_surge",
        "label": "Demo Surge",
        "description": "6 alternating +/-50 mm AP surges at 100 mm/s",
        "fn": protocol.preset_demo_surge,
    },
    {
        "id": "stationkeep_demo",
        "label": "Stationkeep Demo (-20 mm)",
        "description": "20-trial no-return 4-way AP/ML wander at lowered -20 mm home",
        "fn": preset_stationkeep_demo,
    },
    {
        "id": "familiarization",
        "label": "Familiarization",
        "description": "8 gentle blocked +/-40 mm surge & sway warm-up trials",
        "fn": protocol.preset_familiarization,
    },
]


def list_presets() -> list[dict]:
    """Return metadata for all built-in web builder presets."""
    return [
        {"id": p["id"], "label": p["label"], "description": p["description"]}
        for p in _PRESET_REGISTRY
    ]


def get_preset_config(name: str, seed: int = 0) -> tuple[str, str, dict]:
    """Resolve a preset by canonical id or display label; returns `(preset_id, label, config)`."""
    key = str(name or "").strip().lower()
    for p in _PRESET_REGISTRY:
        if key in (p["id"].lower(), p["label"].lower()):
            return p["id"], p["label"], _normalize_builder_config(
                p["fn"](seed=int(seed)), resolve_default_return_mode=False
            )
    # Also allow matching legacy protocol.PRESETS labels (e.g. from --preset CLI flag)
    for legacy_label, fn in protocol.PRESETS.items():
        if key == legacy_label.lower():
            cfg = _normalize_builder_config(fn(seed=int(seed)), resolve_default_return_mode=False)
            return cfg["name"], legacy_label, cfg
    valid = ", ".join(p["id"] for p in _PRESET_REGISTRY)
    raise ValueError(f"Unknown preset {name!r}. Available presets: {valid}")


# ---------------------------------------------------------------------------
# Pure geometry & reachability payload
# ---------------------------------------------------------------------------

def geometry_and_reach_payload() -> dict:
    """Export 3D scene geometry, 72-direction reachability slices (-40..+10 mm), and Speedgoat kite limits."""
    global _CACHED_GEOM_PAYLOAD
    if _CACHED_GEOM_PAYLOAD is None:
        raw_scene = scene3d._geometry()
        scene_out = {
            "foot": [float(v) for v in raw_scene["foot"]],
            "base_t": float(raw_scene["base_t"]),
            "top_side": float(raw_scene["top_side"]),
            "top_t": float(raw_scene["top_t"]),
            "top_z0": float(raw_scene["top_z0"]),
            "plate_side": float(raw_scene["plate_side"]),
            "plate_t": float(raw_scene["plate_t"]),
            "plate_x": float(raw_scene["plate_x"]),
            "ghost_side": float(raw_scene["ghost_side"]),
            "base_j": [[float(x) for x in pt] for pt in raw_scene["base_j"]],
            "top_j": [[float(x) for x in pt] for pt in raw_scene["top_j"]],
            "colors": [[int(c) for c in row] for row in raw_scene["colors"]],
            "arrow_m_per_n": float(raw_scene["arrow_m_per_n"]),
            "arrow_max": float(raw_scene["arrow_max"]),
            "triad_l": float(raw_scene["triad_l"]),
            "tilt_gain": float(raw_scene["tilt_gain"]),
            "cam_target": [float(v) for v in raw_scene["cam_target"]],
            "cam_offset": [float(v) for v in raw_scene["cam_offset"]],
        }

        reach = _get_reachability()
        angles = np.linspace(0.0, 360.0, 72, endpoint=False)
        slices: dict[str, list[float]] = {}
        for h_mm in REACH_HEAVES_MM:
            radii = np.asarray(reach.limit_radius(angles, float(h_mm)), dtype=float)
            slices[str(int(h_mm))] = [round(float(r), 2) for r in radii]

        limits_out = {
            "LIMITS_MM": {
                "surge": [float(fsm.LIMITS_MM[1][0]), float(fsm.LIMITS_MM[1][1])],
                "sway": [float(fsm.LIMITS_MM[2][0]), float(fsm.LIMITS_MM[2][1])],
                "1": [float(fsm.LIMITS_MM[1][0]), float(fsm.LIMITS_MM[1][1])],
                "2": [float(fsm.LIMITS_MM[2][0]), float(fsm.LIMITS_MM[2][1])],
            },
            "LIMITS_LOW_MM": {
                "surge": [float(fsm.LIMITS_LOW_MM[1][0]), float(fsm.LIMITS_LOW_MM[1][1])],
                "sway": [float(fsm.LIMITS_LOW_MM[2][0]), float(fsm.LIMITS_LOW_MM[2][1])],
                "1": [float(fsm.LIMITS_LOW_MM[1][0]), float(fsm.LIMITS_LOW_MM[1][1])],
                "2": [float(fsm.LIMITS_LOW_MM[2][0]), float(fsm.LIMITS_LOW_MM[2][1])],
            },
            "HOME_HEAVE_MM": [float(fsm.HOME_HEAVE_MM[0]), float(fsm.HOME_HEAVE_MM[1])],
            "LOW_HOME_HEAVE_MM": [float(fsm.LOW_HOME_HEAVE_MM[0]), float(fsm.LOW_HOME_HEAVE_MM[1])],
            "HOME_XY_MAX_MM": float(fsm.HOME_XY_MAX_MM),
            "MAX_PEAK_SPEED_MM_S": float(command.MAX_PEAK_SPEED_MM_S),
            "PLATFORM_MAX_ACCEL_G": float(protocol.PLATFORM_MAX_ACCEL_G),
            "N_MAX": int(command.N_MAX),
            "MAX_MIN_PRE_S": float(fsm.MAX_MIN_PRE_S),
        }

        _CACHED_GEOM_PAYLOAD = {
            "scene": scene_out,
            "reachability": {
                "angles_deg": [round(float(a), 3) for a in angles],
                "heaves_mm": list(REACH_HEAVES_MM),
                "slices": slices,
            },
            "limits": limits_out,
        }
    return copy.deepcopy(_CACHED_GEOM_PAYLOAD)


# ---------------------------------------------------------------------------
# Pure experiment timeline generator & evaluator
# ---------------------------------------------------------------------------

def _boundary_forced_set_for_spec(spec: dict, spans: list[dict]) -> set[int]:
    """Return 0-based global trial indices flagged as boundary-forced in builder stationkeep_stats."""
    forced: set[int] = set()
    trials = spec.get("trials") or []
    for i, t in enumerate(trials):
        if isinstance(t, dict) and t.get("boundary_forced"):
            forced.add(i)

    gen_stats = ((spec.get("builder") or {}).get("stationkeep_stats"))
    if not isinstance(gen_stats, dict) or not gen_stats:
        return forced

    for bi, sp in enumerate(spans):
        candidates = (
            sp.get("raw_name") or "",
            sp.get("name") or "",
            f"{sp.get('name') or ''} ({bi + 1})",
            f"{sp.get('raw_name') or ''} ({bi + 1})",
            f"Block {bi + 1}",
        )
        bstat = None
        for key in candidates:
            if key and isinstance(gen_stats.get(key), dict):
                bstat = gen_stats[key]
                break
        if bstat is None:
            continue
        start_i = int(sp["start"])
        end_i = int(sp["end"])
        for local_i in bstat.get("boundary_forced_indices") or ():
            g_i = start_i + int(local_i)
            if start_i <= g_i < end_i:
                forced.add(g_i)
    return forced


def build_experiment_timeline(
    spec: dict,
    return_speed_mm_s: float = 100.0,
    min_move_s: float = 0.2,
) -> dict:
    """Walk a protocol spec in execution order and emit exact sequential real-time segments.

    Every segment carries absolute `[sway, surge, heave]` endpoints (`p0_xyz`, `p1_xyz` in mm)
    starting from `home_xyz_mm`, matching `fsm_expt.m` / `fsm.py` 5th-order smoothstep timing.
    """
    ret_speed = float(return_speed_mm_s)
    min_t = float(min_move_s)
    if not math.isfinite(ret_speed) or ret_speed <= 0.0:
        raise ValueError(f"return_speed_mm_s must be finite and > 0, not {return_speed_mm_s!r}")
    if not math.isfinite(min_t) or min_t <= 0.0:
        raise ValueError(f"min_move_s must be finite and > 0, not {min_move_s!r}")

    home_tuple = protocol.protocol_home(spec, default=protocol.HOME_DEFAULT)
    home = [float(home_tuple[0]), float(home_tuple[1]), float(home_tuple[2])]
    defaults = spec.get("defaults") or {}
    cues = spec.get("cues") if isinstance(spec.get("cues"), dict) else None
    raw_trials = spec.get("trials") or []

    if not raw_trials:
        return {
            "total_s": 0.0,
            "home_xyz_mm": _clean_xyz(home),
            "segments": [],
            "blocks": [],
            "n_trials": 0,
        }

    spans = protocol.extract_block_spans(spec)
    trial_to_block: list[tuple[int, dict]] = [(0, spans[0])] * len(raw_trials)
    for bi, sp in enumerate(spans):
        for idx in range(sp["start"], sp["end"]):
            trial_to_block[idx] = (bi, sp)

    forced_indices = _boundary_forced_set_for_spec(spec, spans)

    segments: list[dict] = []
    block_times: dict[int, list[float]] = {}
    block_any_sk: dict[int, bool] = {}

    t_now = 0.0
    cur_xyz = list(home)
    need_full_pre_cop = True
    n_trials = len(raw_trials)

    for i, t in enumerate(raw_trials):
        trial_num = i + 1
        bi, sp = trial_to_block[i]
        block_name = str(sp["name"])
        is_last_of_block = i == (int(sp["end"]) - 1)
        is_last_of_protocol = i == (n_trials - 1)

        row = {**defaults, **t}
        axis_id = protocol.AXES.get(row.get("axis"), 1)
        axis_name = protocol.AXIS_NAMES[axis_id]
        dist_mm = float(row.get("distance_mm", 0.0) or 0.0)
        peak_speed = float(row.get("peak_speed_mm_s", defaults.get("peak_speed_mm_s", 100.0)) or 100.0)
        random_s = max(0.0, float(row.get("random_s", 0.0) or 0.0))
        thresh_stable = max(0.0, float(row.get("thresh_seconds_cop_stable", defaults.get("thresh_seconds_cop_stable", 1.0)) or 0.0))
        min_pre_s = max(0.0, float(row.get("min_pre_s", 0.0) or 0.0))
        ret_mode = protocol.parse_return_mode(row.get("return_mode", 0))
        if ret_mode == 1:
            block_any_sk[bi] = True

        quiet_stance = (abs(dist_mm) < 1e-6) or (str(t.get("trial_kind") or "") == "quiet_stance")
        if quiet_stance and t.get("duration_s") is not None and "thresh_seconds_cop_stable" not in t:
            wait_cop_s = max(0.0, float(t["duration_s"]))
        else:
            wait_cop_s = thresh_stable

        # Resolve per-trial audio beep timing (0..4 evenly-spaced warning beeps)
        if t.get("beeps") is not None and t.get("beeps") != "":
            beeps = max(0, min(4, int(t["beeps"])))
        elif cues is not None and bool(cues.get("enabled", True)) and cues.get("beeps") is not None:
            beeps = max(0, min(4, int(cues.get("beeps", 0))))
        else:
            beeps = 0

        if t.get("beep_gap_s") is not None and t.get("beep_gap_s") != "":
            beep_gap_s = max(0.0, float(t["beep_gap_s"]))
        elif cues is not None and cues.get("interval_s") is not None:
            beep_gap_s = max(0.0, float(cues.get("interval_s", 0.5)))
        else:
            beep_gap_s = 0.5

        bforced = i in forced_indices
        label = str(t.get("label") or "").strip()
        if not label:
            if quiet_stance:
                label = f"Quiet Stance ({wait_cop_s:g} s)"
            else:
                label = f"{axis_name.title()} ({dist_mm:+g} mm)"

        def _emit(
            kind: str,
            dur_s: float,
            p0: list[float],
            p1: list[float],
            seg_speed: float,
            *,
            beep1_t: float | None = None,
            beep2_t: float | None = None,
            beep_times: list[float] | None = None,
        ) -> None:
            nonlocal t_now
            t0_r = round(t_now, 6)
            t_next = t_now + float(dur_s)
            t1_r = round(t_next, 6)
            t_now = t_next
            if bi not in block_times:
                block_times[bi] = [t0_r, t1_r]
            else:
                block_times[bi][1] = t1_r
            segments.append({
                "t0": t0_r,
                "t1": t1_r,
                "kind": kind,
                "trial_num": trial_num,
                "block_idx": bi,
                "block_name": block_name,
                "axis": axis_name,
                "distance_mm": round(dist_mm, 4) + 0.0,
                "peak_speed_mm_s": round(float(seg_speed), 4) + 0.0,
                "p0_xyz": _clean_xyz(p0),
                "p1_xyz": _clean_xyz(p1),
                "return_mode": int(ret_mode),
                "boundary_forced": bool(bforced),
                "beep1_t": beep1_t,
                "beep2_t": beep2_t,
                "beep_times": beep_times if beep_times is not None else [],
                "quiet_stance": bool(quiet_stance),
                "label": label,
            })

        # 1. Optional glide to explicit start pose if different from current pose
        if "start_sway_mm" in t or "start_surge_mm" in t:
            target_start = [
                home[0] + float(t.get("start_sway_mm", 0.0) or 0.0),
                home[1] + float(t.get("start_surge_mm", 0.0) or 0.0),
                home[2],
            ]
        else:
            target_start = list(cur_xyz)

        glide_d = max(abs(target_start[0] - cur_xyz[0]), abs(target_start[1] - cur_xyz[1]), abs(target_start[2] - cur_xyz[2]))
        if glide_d > fsm.POSE_TOL_MM:
            glide_dur = max(min_t, protocol.SMOOTHSTEP_PEAK_VEL * glide_d / ret_speed)
            _emit("glide", glide_dur, cur_xyz, target_start, ret_speed)
            cur_xyz = list(target_start)

        # 2. PRE_COP gate (skip on quiet stance; full settle on Trial 1 / after return, min_pre_s on stationkeep chains)
        if not quiet_stance:
            pre_dur = max(thresh_stable, min_pre_s) if need_full_pre_cop else min_pre_s
            if pre_dur > 1e-9:
                _emit("pre_cop", pre_dur, cur_xyz, cur_xyz, peak_speed)

        # 3. HOMED foreperiod (with evenly-spaced warning beep timestamps + post-final-beep delay)
        if random_s > 1e-9:
            b_times = [round(t_now + k * beep_gap_s, 6) for k in range(beeps)] if (beeps >= 1 and not quiet_stance) else []
            b1 = b_times[0] if len(b_times) >= 1 else None
            b2 = b_times[1] if len(b_times) >= 2 else None
            _emit("homed", random_s, cur_xyz, cur_xyz, peak_speed, beep1_t=b1, beep2_t=b2, beep_times=b_times)

        # 4. MOVETGT perturbation (5th-order smoothstep; skipped when distance == 0)
        if abs(dist_mm) >= 1e-6:
            p1 = list(cur_xyz)
            p1[fsm.axis_index(axis_id)] += dist_mm
            move_dur = max(min_t, protocol.SMOOTHSTEP_PEAK_VEL * abs(dist_mm) / peak_speed)
            _emit("movetgt", move_dur, cur_xyz, p1, peak_speed)
            cur_xyz = list(p1)

        # 5. WAIT_COP recovery / quiet-stance recording hold
        if wait_cop_s > 1e-9:
            _emit("wait_cop", wait_cop_s, cur_xyz, cur_xyz, peak_speed)

        # 6. RETURN glide home (only when return_mode == 0 or last trial of block/protocol, and not already home)
        should_return = (ret_mode == 0) or is_last_of_block or is_last_of_protocol
        ret_d = max(abs(cur_xyz[0] - home[0]), abs(cur_xyz[1] - home[1]), abs(cur_xyz[2] - home[2]))
        if should_return and ret_d > fsm.POSE_TOL_MM:
            ret_dur = max(min_t, protocol.SMOOTHSTEP_PEAK_VEL * ret_d / ret_speed)
            _emit("return", ret_dur, cur_xyz, home, ret_speed)
            cur_xyz = list(home)
            need_full_pre_cop = True
        elif should_return:
            need_full_pre_cop = True
        else:
            need_full_pre_cop = False

    block_summaries: list[dict] = []
    for bi, sp in enumerate(spans):
        bt0, bt1 = block_times.get(bi, [0.0, 0.0])
        block_summaries.append({
            "block_idx": bi,
            "name": sp["name"],
            "condition": sp["condition"],
            "t0": bt0,
            "t1": bt1,
            "trial_start": int(sp["start"]) + 1,
            "trial_end": int(sp["end"]),
            "n_trials": int(sp["n_trials"]),
            "return_mode": "return_stationkeep" if block_any_sk.get(bi, False) else "return_always",
        })

    return {
        "total_s": round(t_now, 6),
        "home_xyz_mm": _clean_xyz(home),
        "segments": segments,
        "blocks": block_summaries,
        "n_trials": n_trials,
    }


def eval_timeline_pose(timeline: dict, t_s: float) -> dict:
    """Evaluate exact 5th-order smoothstep pose, velocity, acceleration, and active segment at `t_s`."""
    home = list(timeline.get("home_xyz_mm") or [0.0, 0.0, 0.0])
    segments = timeline.get("segments") or []
    total_s = float(timeline.get("total_s") or 0.0)

    if not segments or total_s <= 0.0:
        return {
            "t_s": 0.0,
            "xyz_mm": [float(home[0]), float(home[1]), float(home[2])],
            "vel_mm_s": [0.0, 0.0, 0.0],
            "acc_m_s2": [0.0, 0.0, 0.0],
            "speed_mm_s": 0.0,
            "accel_g": 0.0,
            "kind": "idle",
            "trial_num": 0,
            "block_idx": 0,
            "block_name": "",
            "label": "",
            "segment_idx": -1,
            "segment": None,
        }

    t_clamped = min(max(float(t_s), 0.0), total_s)
    # Locate segment via binary search on t1 endpoints
    ends = [float(s["t1"]) for s in segments]
    idx = bisect_right(ends, t_clamped)
    if idx >= len(segments):
        idx = len(segments) - 1
    seg = segments[idx]

    t0 = float(seg["t0"])
    t1 = float(seg["t1"])
    dur = t1 - t0
    p0 = seg["p0_xyz"]
    p1 = seg["p1_xyz"]

    if seg["kind"] in ("glide", "movetgt", "return") and dur > 1e-12:
        u = min(max((t_clamped - t0) / dur, 0.0), 1.0)
        s = _smoothstep(u)
        ds = _smoothstep_ds_du(u) / dur
        d2s = _smoothstep_d2s_du2(u) / (dur * dur)
        xyz = [p0[k] + (p1[k] - p0[k]) * s for k in range(3)]
        vel = [(p1[k] - p0[k]) * ds for k in range(3)]
        acc = [((p1[k] - p0[k]) * d2s) / 1000.0 for k in range(3)]
    else:
        xyz = [float(p0[0]), float(p0[1]), float(p0[2])]
        vel = [0.0, 0.0, 0.0]
        acc = [0.0, 0.0, 0.0]

    speed = math.hypot(vel[0], vel[1], vel[2])
    accel_mag = math.hypot(acc[0], acc[1], acc[2])
    return {
        "t_s": t_clamped,
        "xyz_mm": xyz,
        "vel_mm_s": vel,
        "acc_m_s2": acc,
        "speed_mm_s": speed,
        "accel_g": accel_mag / protocol.GRAVITY_M_S2,
        "kind": seg["kind"],
        "trial_num": int(seg["trial_num"]),
        "block_idx": int(seg["block_idx"]),
        "block_name": str(seg["block_name"]),
        "label": str(seg["label"]),
        "segment_idx": idx,
        "segment": seg,
    }


def _compute_stationkeep_stats(spec: dict, validated_trials: list[dict], home_xyz: list[float]) -> dict:
    """Compute workspace excursion, reachability margin, and stationkeep walk statistics."""
    hx, hy, hz = float(home_xyz[0]), float(home_xyz[1]), float(home_xyz[2])
    reach = _get_reachability()
    lim = fsm.limits_for_home(hz)

    any_sk = any(int(t.get("return_mode", 0)) == 1 for t in validated_trials)
    builder_blocks = ((spec.get("builder") or {}).get("blocks")) or []
    if not any_sk:
        any_sk = any(
            protocol.parse_return_mode(b.get("return_mode", 0)) == 1
            for b in builder_blocks
            if isinstance(b, dict)
        )

    sway_vals = [0.0]
    surge_vals = [0.0]
    max_excursion = 0.0
    min_margin = float(reach.margin(hx, hy, hz))
    out_of_bounds = 0

    for t in validated_trials:
        sw0 = float(t.get("start_sway_mm", 0.0))
        su0 = float(t.get("start_surge_mm", 0.0))
        ax = int(t.get("axis", 1))
        d = float(t.get("distance_mm", 0.0))
        sw1 = sw0 + (d if ax == 2 else 0.0)
        su1 = su0 + (d if ax == 1 else 0.0)

        for sw, su in ((sw0, su0), (sw1, su1)):
            sway_vals.append(sw)
            surge_vals.append(su)
            exc = math.hypot(sw, su)
            if exc > max_excursion:
                max_excursion = exc
            m = float(reach.margin(hx + sw, hy + su, hz))
            if math.isfinite(m) and m < min_margin:
                min_margin = m

        a_abs = (hx + sw0, hy + su0)
        b_abs = (hx + sw1, hy + su1)
        ok_kite = fsm.in_kite(a_abs, lim) and fsm.in_kite(b_abs, lim)
        ok_path, _ = reach.path_reachable([a_abs[0], a_abs[1], hz], [b_abs[0], b_abs[1], hz], margin_mm=10.0)
        if not (ok_kite and ok_path):
            out_of_bounds += 1

    per_block = copy.deepcopy(((spec.get("builder") or {}).get("stationkeep_stats")) or {})
    bf_n = 0
    bf_total = 0
    if isinstance(per_block, dict):
        for v in per_block.values():
            if isinstance(v, dict):
                bf_n += int(v.get("boundary_forced_n", 0) or 0)
                bf_total += int(v.get("n", 0) or 0)

    bf_pct = round(100.0 * bf_n / bf_total, 2) if bf_total > 0 else 0.0
    return {
        "any_stationkeep": bool(any_sk),
        "max_excursion_mm": round(max_excursion, 2),
        "min_margin_mm": round(min_margin, 2) if math.isfinite(min_margin) else None,
        "surge_min_mm": round(min(surge_vals), 2),
        "surge_max_mm": round(max(surge_vals), 2),
        "sway_min_mm": round(min(sway_vals), 2),
        "sway_max_mm": round(max(sway_vals), 2),
        "boundary_forced_n": int(bf_n),
        "boundary_forced_total": int(bf_total),
        "boundary_forced_pct": bf_pct,
        "out_of_bounds": int(out_of_bounds),
        "per_block": per_block,
    }


def _build_from_config(raw_config: dict) -> dict:
    """Build and validate a protocol spec + timeline from a builder config dict."""
    if not isinstance(raw_config, dict):
        raise ValueError("config must be a JSON object")
    cfg = _normalize_builder_config(raw_config)
    home = protocol.validate_home(cfg["home_xyz_mm"])
    spec = protocol.build_protocol_spec(
        name=cfg["name"],
        description=cfg["description"],
        defaults=cfg["defaults"],
        trial_types=cfg["trial_types"],
        blocks=cfg["blocks"],
        seed=cfg["seed"],
        cues=cfg["cues"],
        home_xyz_mm=home,
    )
    _name, validated = protocol.validate_spec(spec)
    checksum = float(command.table_sum(validated, home=home))
    timeline = build_experiment_timeline(spec)
    sk_stats = _compute_stationkeep_stats(spec, validated, list(home))
    return {
        "ok": True,
        "error": None,
        "spec": spec,
        "n_trials": len(validated),
        "duration_s": round(float(timeline["total_s"]), 3),
        "checksum": round(checksum, 6),
        "home_xyz_mm": [round(float(v), 3) + 0.0 for v in home],
        "stationkeep_stats": sk_stats,
        "timeline": timeline,
    }


# ---------------------------------------------------------------------------
# Optional native Save file/folder dialogs (isolated subprocess, non-blocking)
# ---------------------------------------------------------------------------

_TK_SAVE_FILE_SCRIPT = (
    "import sys, tkinter as tk\n"
    "from tkinter import filedialog\n"
    "init_dir = sys.argv[1] if len(sys.argv) > 1 and sys.argv[1] else ''\n"
    "init_file = sys.argv[2] if len(sys.argv) > 2 and sys.argv[2] else 'protocol.json'\n"
    "root = tk.Tk()\n"
    "root.withdraw()\n"
    "try:\n"
    "    root.attributes('-topmost', True)\n"
    "except Exception:\n"
    "    pass\n"
    "path = filedialog.asksaveasfilename(\n"
    "    title='Save Hexapod Protocol JSON',\n"
    "    initialdir=init_dir or None,\n"
    "    initialfile=init_file,\n"
    "    defaultextension='.json',\n"
    "    filetypes=[('Protocol JSON', '*.json'), ('All files', '*.*')],\n"
    ")\n"
    "root.destroy()\n"
    "if path:\n"
    "    print(path)\n"
)

_TK_SAVE_DIR_SCRIPT = (
    "import sys, tkinter as tk\n"
    "from tkinter import filedialog\n"
    "init_dir = sys.argv[1] if len(sys.argv) > 1 and sys.argv[1] else ''\n"
    "root = tk.Tk()\n"
    "root.withdraw()\n"
    "try:\n"
    "    root.attributes('-topmost', True)\n"
    "except Exception:\n"
    "    pass\n"
    "path = filedialog.askdirectory(\n"
    "    title='Choose Folder for Per-Block Protocol JSONs',\n"
    "    initialdir=init_dir or None,\n"
    ")\n"
    "root.destroy()\n"
    "if path:\n"
    "    print(path)\n"
)


def open_save_file_dialog(initial_dir: Path | str | None = None, initial_file: str = "protocol.json") -> str | None:
    """Open a native OS Save-File dialog in an isolated subprocess."""
    start_dir = str(Path(initial_dir).resolve()) if initial_dir and Path(initial_dir).is_dir() else ""
    if sys.platform == "darwin" and shutil.which("osascript"):
        try:
            loc = f' default location POSIX file "{start_dir.replace(chr(92), chr(92)*2).replace(chr(34), chr(92)+chr(34))}"' if start_dir else ""
            fname = initial_file.replace("\\", "\\\\").replace('"', '\\"')
            script = f'POSIX path of (choose file name with prompt "Save Hexapod Protocol JSON" default name "{fname}"{loc})'
            res = subprocess.run(["osascript", "-e", script], capture_output=True, text=True, timeout=300, check=False)
            if res.returncode == 0:
                return res.stdout.strip() or None
            if "-128" in (res.stderr or "") or "User canceled" in (res.stderr or ""):
                return None
        except Exception:
            pass
    try:
        creationflags = getattr(subprocess, "CREATE_NO_WINDOW", 0) if sys.platform == "win32" else 0
        res = subprocess.run(
            [sys.executable, "-c", _TK_SAVE_FILE_SCRIPT, start_dir, initial_file],
            capture_output=True, text=True, timeout=300, check=False, creationflags=creationflags,
        )
        if res.returncode == 0:
            return res.stdout.strip() or None
    except Exception:
        pass
    return None


def open_save_dir_dialog(initial_dir: Path | str | None = None) -> str | None:
    """Open a native OS Choose-Folder dialog in an isolated subprocess."""
    start_dir = str(Path(initial_dir).resolve()) if initial_dir and Path(initial_dir).is_dir() else ""
    if sys.platform == "darwin" and shutil.which("osascript"):
        try:
            loc = f' default location POSIX file "{start_dir.replace(chr(92), chr(92)*2).replace(chr(34), chr(92)+chr(34))}"' if start_dir else ""
            script = f'POSIX path of (choose folder with prompt "Choose Folder for Per-Block Protocol JSONs"{loc})'
            res = subprocess.run(["osascript", "-e", script], capture_output=True, text=True, timeout=300, check=False)
            if res.returncode == 0:
                return res.stdout.strip() or None
            if "-128" in (res.stderr or "") or "User canceled" in (res.stderr or ""):
                return None
        except Exception:
            pass
    try:
        creationflags = getattr(subprocess, "CREATE_NO_WINDOW", 0) if sys.platform == "win32" else 0
        res = subprocess.run(
            [sys.executable, "-c", _TK_SAVE_DIR_SCRIPT, start_dir],
            capture_output=True, text=True, timeout=300, check=False, creationflags=creationflags,
        )
        if res.returncode == 0:
            return res.stdout.strip() or None
    except Exception:
        pass
    return None


# ---------------------------------------------------------------------------
# Tornado HTTP Server
# ---------------------------------------------------------------------------

class BuilderWebServer:
    """Tornado HTTP server serving the 3D HTML Experiment Builder UI and REST API."""

    def __init__(
        self,
        *,
        protocol_path: str | Path | None = None,
        preset_name: str | None = None,
        port: int = DEFAULT_PORT,
        web_dir: Path | None = None,
        state_path: str | Path | None = None,
        open_dialog_fn=None,
        save_file_dialog_fn=None,
        save_dir_dialog_fn=None,
        bind: bool = True,
    ):
        self.web_dir = Path(web_dir) if web_dir is not None else WEB_DIR
        self._state_path: Path | None = Path(state_path) if state_path is not None else None
        self._open_dialog_fn = open_dialog_fn if callable(open_dialog_fn) else dashboard.open_protocol_file_dialog
        self._save_file_dialog_fn = save_file_dialog_fn if callable(save_file_dialog_fn) else open_save_file_dialog
        self._save_dir_dialog_fn = save_dir_dialog_fn if callable(save_dir_dialog_fn) else open_save_dir_dialog
        self._dialog_lock = threading.Lock()
        self._extra_dirs: list[Path] = []

        self.builder_state: dict = copy.deepcopy(gui_state_mod.DEFAULT_BUILDER_STATE)
        state_file_exists = False
        try:
            sp = self._state_path or gui_state_mod.default_builder_state_path(create=False)
            state_file_exists = sp.is_file()
            if state_file_exists:
                self.builder_state = gui_state_mod.load_builder_state(sp)
        except OSError:
            state_file_exists = False

        self.initial_path: str | None = None
        self.initial_config: dict | None = None
        self.initial_spec: dict | None = None
        self.initial_timeline: dict | None = None

        if protocol_path:
            resolved = protocol.resolve_protocol_path(protocol_path)
            _name, _trials, spec = protocol.load_full(resolved)
            self.initial_path = str(resolved.resolve())
            self.initial_config = _normalize_builder_config(protocol.infer_builder_config(spec))
            self.initial_spec = spec
            self.initial_timeline = build_experiment_timeline(spec)
            self._remember_dir(resolved.parent)
        elif preset_name:
            _pid, _lbl, cfg = get_preset_config(preset_name)
            self.initial_config = cfg
        else:
            loaded_saved = False
            if state_file_exists:
                saved_proto = str(self.builder_state.get("protocol_path") or "").strip()
                if saved_proto:
                    try:
                        cand = Path(saved_proto).expanduser()
                        if cand.is_file():
                            _name, _trials, spec = protocol.load_full(cand)
                            self.initial_path = str(cand.resolve())
                            self.initial_config = _normalize_builder_config(protocol.infer_builder_config(spec))
                            self.initial_spec = spec
                            self.initial_timeline = build_experiment_timeline(spec)
                            self._remember_dir(cand.parent)
                            loaded_saved = True
                    except Exception:
                        loaded_saved = False
            if not loaded_saved:
                saved_preset = str(self.builder_state.get("preset") or "predictability_2x2").strip() or "predictability_2x2"
                try:
                    _pid, _lbl, cfg = get_preset_config(saved_preset)
                except ValueError:
                    _pid, _lbl, cfg = get_preset_config("predictability_2x2")
                if state_file_exists:
                    cfg = self._apply_saved_defaults(cfg)
                self.initial_config = cfg

        self.close_requested = threading.Event()
        self._closed = False
        self._clients: set = set()
        self.client_ever_connected = False
        self._closing_hint_ts: float | None = None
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
        return len(self._clients)

    def _apply_saved_defaults(self, cfg: dict) -> dict:
        """Overlay remembered Setup defaults from `expt_builder_state.json` onto a starter preset."""
        out = copy.deepcopy(cfg)
        st = self.builder_state if isinstance(self.builder_state, dict) else {}
        if isinstance(st.get("defaults"), dict):
            out["defaults"] = {**(out.get("defaults") or {}), **st["defaults"]}
        if isinstance(st.get("home_xyz_mm"), (list, tuple)) and len(st["home_xyz_mm"]) == 3:
            try:
                home_cand = [float(v) for v in st["home_xyz_mm"]]
                protocol.validate_home(home_cand)
                out["home_xyz_mm"] = home_cand
            except Exception:
                pass
        if isinstance(st.get("stationkeep"), dict):
            out["stationkeep"] = {**(out.get("stationkeep") or {}), **st["stationkeep"]}
        if st.get("seed") is not None:
            try:
                out["seed"] = int(st["seed"])
            except (TypeError, ValueError):
                pass
        return out

    def _save_state_patch(self, patch: dict) -> dict:
        """Persist a partial update to `<Documents>/hexapod/expt_builder_state.json` (best-effort)."""
        if not isinstance(patch, dict):
            return self.builder_state
        try:
            self.builder_state = gui_state_mod.save_builder_state(patch, path=self._state_path)
        except OSError:
            self.builder_state = gui_state_mod.deep_merge(self.builder_state, patch)
        return self.builder_state

    def _remember_dir(self, path_or_dir: Path | str) -> None:
        try:
            p = Path(path_or_dir)
            if p.is_file():
                p = p.parent
            if not p.is_dir():
                return
            rp = p.resolve()
            if rp not in self._extra_dirs:
                self._extra_dirs.append(rp)
        except OSError:
            pass

    def list_protocols(self) -> list[dict]:
        return protocol.list_available_protocols(self._extra_dirs)

    def _default_browse_dir(self) -> Path:
        if self.initial_path:
            p = Path(self.initial_path)
            if p.parent.is_dir():
                return p.parent
        user_dir = protocol.default_protocol_dir(create=False)
        if user_dir.is_dir():
            return user_dir
        builtin_dir = protocol.builtin_protocol_dir()
        if builtin_dir.is_dir():
            return builtin_dir
        return Path.home()

    def make_app(self):
        """Construct and return the Tornado Application (also usable directly in unit tests)."""
        import tornado.ioloop
        import tornado.web
        import tornado.websocket

        srv = self
        web_dir = self.web_dir

        def _parse_json_body(handler: tornado.web.RequestHandler) -> dict:
            raw = handler.request.body or b""
            if not raw.strip():
                return {}
            data = json.loads(raw.decode("utf-8"))
            if not isinstance(data, dict):
                raise ValueError("JSON request body must be an object")
            return data

        def _write_json(handler: tornado.web.RequestHandler, payload: dict, status: int = 200) -> None:
            handler.set_status(status)
            handler.set_header("Cache-Control", "no-store")
            handler.set_header("Content-Type", "application/json; charset=utf-8")
            handler.write(_dumps_json(payload))

        class IndexHandler(tornado.web.RequestHandler):
            def get(self):
                self.set_header("Cache-Control", "no-store")
                html_path = web_dir / "builder.html"
                if not html_path.is_file():
                    self.set_status(404)
                    self.set_header("Content-Type", "text/plain; charset=utf-8")
                    self.write(f"builder.html not found at {html_path}")
                    return
                self.set_header("Content-Type", "text/html; charset=utf-8")
                self.write(html_path.read_bytes())

        class IconHandler(tornado.web.RequestHandler):
            def get(self):
                for name in ("hexapod_builder.ico", "hexapod.ico"):
                    ico = web_dir / name
                    if ico.is_file():
                        self.set_header("Cache-Control", "no-store")
                        self.set_header("Content-Type", "image/x-icon")
                        self.write(ico.read_bytes())
                        return
                self.set_status(204)

        class NoCacheStaticHandler(tornado.web.StaticFileHandler):
            def set_extra_headers(self, path):
                self.set_header("Cache-Control", "no-store")

        class InitHandler(tornado.web.RequestHandler):
            def get(self):
                srv._closing_hint_ts = None
                try:
                    st_path = str((srv._state_path or gui_state_mod.default_builder_state_path(create=False)))
                except OSError:
                    st_path = ""
                _write_json(self, {
                    "geometry": geometry_and_reach_payload(),
                    "presets": list_presets(),
                    "protocols": srv.list_protocols(),
                    "default_dir": str(protocol.default_protocol_dir(create=False)),
                    "initial_config": copy.deepcopy(srv.initial_config),
                    "initial_path": srv.initial_path,
                    "initial_spec": copy.deepcopy(srv.initial_spec),
                    "initial_timeline": copy.deepcopy(srv.initial_timeline),
                    "builder_state": copy.deepcopy(srv.builder_state),
                    "builder_state_path": st_path,
                })

        class StateHandler(tornado.web.RequestHandler):
            def post(self):
                try:
                    body = _parse_json_body(self)
                except Exception as exc:
                    _write_json(self, {"ok": False, "error": f"Invalid JSON: {exc}"}, status=400)
                    return
                saved = srv._save_state_patch(body)
                _write_json(self, {"ok": True, "builder_state": saved})

        class PresetHandler(tornado.web.RequestHandler):
            def post(self):
                try:
                    body = _parse_json_body(self)
                    name = body.get("name", "")
                    seed = int(body.get("seed", 0) or 0)
                    pid, label, cfg = get_preset_config(name, seed=seed)
                except Exception as exc:
                    _write_json(self, {"ok": False, "name": "", "label": "", "config": None, "error": str(exc)}, status=400)
                    return
                srv._save_state_patch({"protocol_path": "", "preset": pid})
                _write_json(self, {"ok": True, "name": pid, "label": label, "config": cfg, "error": None})

        class OpenHandler(tornado.web.RequestHandler):
            async def post(self):
                try:
                    body = _parse_json_body(self)
                except Exception as exc:
                    _write_json(self, {
                        "ok": False, "cancelled": False, "path": None, "config": None,
                        "spec": None, "timeline": None, "error": f"Invalid JSON: {exc}",
                    }, status=400)
                    return

                raw_path = str(body.get("path") or "").strip()
                if not raw_path:
                    if not srv._dialog_lock.acquire(blocking=False):
                        _write_json(self, {
                            "ok": False, "cancelled": True, "path": None, "config": None,
                            "spec": None, "timeline": None, "error": "File dialog is already open",
                        }, status=409)
                        return
                    try:
                        init_dir = srv._default_browse_dir()
                        picked = await tornado.ioloop.IOLoop.current().run_in_executor(
                            None, srv._open_dialog_fn, init_dir
                        )
                    except Exception as exc:
                        _write_json(self, {
                            "ok": False, "cancelled": True, "path": None, "config": None,
                            "spec": None, "timeline": None, "error": f"File dialog failed: {exc}",
                        }, status=500)
                        return
                    finally:
                        srv._dialog_lock.release()

                    if not picked:
                        _write_json(self, {
                            "ok": False, "cancelled": True, "path": None, "config": None,
                            "spec": None, "timeline": None, "error": None,
                        })
                        return
                    raw_path = str(picked).strip()

                try:
                    resolved = protocol.resolve_protocol_path(raw_path)
                    if not resolved.is_file():
                        raise FileNotFoundError(f"Protocol file not found: {resolved}")
                    _name, validated, spec = protocol.load_full(resolved)
                    cfg = _normalize_builder_config(protocol.infer_builder_config(spec))
                    home = list(protocol.protocol_home(spec, default=protocol.HOME_DEFAULT))
                    timeline = build_experiment_timeline(spec)
                    checksum = float(command.table_sum(validated, home=home))
                    sk_stats = _compute_stationkeep_stats(spec, validated, home)
                    srv._remember_dir(resolved.parent)
                    srv._save_state_patch({
                        "protocol_path": str(resolved.resolve()),
                        "home_xyz_mm": [round(float(v), 3) + 0.0 for v in home],
                        "defaults": cfg.get("defaults") or {},
                    })
                except Exception as exc:
                    _write_json(self, {
                        "ok": False, "cancelled": False, "path": raw_path, "config": None,
                        "spec": None, "timeline": None, "error": str(exc),
                    }, status=400)
                    return

                _write_json(self, {
                    "ok": True,
                    "cancelled": False,
                    "path": str(resolved.resolve()),
                    "config": cfg,
                    "spec": spec,
                    "timeline": timeline,
                    "n_trials": len(validated),
                    "duration_s": round(float(timeline["total_s"]), 3),
                    "checksum": round(checksum, 6),
                    "home_xyz_mm": [round(float(v), 3) + 0.0 for v in home],
                    "stationkeep_stats": sk_stats,
                    "protocols": srv.list_protocols(),
                    "error": None,
                })

        class BuildHandler(tornado.web.RequestHandler):
            def post(self):
                try:
                    body = _parse_json_body(self)
                except Exception as exc:
                    _write_json(self, {
                        "ok": False, "error": f"Invalid JSON: {exc}", "spec": None,
                        "n_trials": 0, "duration_s": 0.0, "checksum": None,
                        "home_xyz_mm": [0.0, 0.0, 0.0], "stationkeep_stats": None, "timeline": None,
                    }, status=400)
                    return

                raw_cfg = body.get("config") if "config" in body else body
                try:
                    result = _build_from_config(raw_cfg)
                except Exception as exc:
                    home_fallback = [0.0, 0.0, 0.0]
                    if isinstance(raw_cfg, dict) and isinstance(raw_cfg.get("home_xyz_mm"), (list, tuple)) and len(raw_cfg["home_xyz_mm"]) == 3:
                        try:
                            home_fallback = [float(v) for v in raw_cfg["home_xyz_mm"]]
                        except Exception:
                            pass
                    _write_json(self, {
                        "ok": False,
                        "error": str(exc),
                        "spec": None,
                        "n_trials": 0,
                        "duration_s": 0.0,
                        "checksum": None,
                        "home_xyz_mm": home_fallback,
                        "stationkeep_stats": None,
                        "timeline": None,
                    })
                    return
                _write_json(self, result)

        class SaveHandler(tornado.web.RequestHandler):
            async def post(self):
                try:
                    body = _parse_json_body(self)
                except Exception as exc:
                    _write_json(self, {"ok": False, "cancelled": False, "paths": [], "error": f"Invalid JSON: {exc}"}, status=400)
                    return

                raw_cfg = body.get("config")
                per_block = bool(body.get("per_block", False))
                prompt_dialog = bool(body.get("prompt_dialog", False))
                raw_path = body.get("path")
                path_str = str(raw_path).strip() if raw_path is not None else ""

                try:
                    if not isinstance(raw_cfg, dict):
                        raise ValueError("Missing 'config' object")
                    cfg = _normalize_builder_config(raw_cfg)
                    home = protocol.validate_home(cfg["home_xyz_mm"])
                    safe_name = protocol.sanitize_filename(cfg["name"], fallback="protocol")

                    if per_block:
                        per_blk_specs = protocol.build_per_block_specs(
                            name=cfg["name"],
                            description=cfg["description"],
                            defaults=cfg["defaults"],
                            trial_types=cfg["trial_types"],
                            blocks=cfg["blocks"],
                            seed=cfg["seed"],
                            cues=cfg["cues"],
                            home_xyz_mm=home,
                        )
                        if not per_blk_specs:
                            raise ValueError("No non-empty blocks to export")
                        for fname, bspec in per_blk_specs:
                            protocol.validate_spec(bspec, fallback_name=Path(fname).stem)

                        if path_str:
                            out_dir = Path(path_str).expanduser()
                            if out_dir.suffix.lower() == ".json":
                                out_dir = out_dir.parent
                        elif prompt_dialog:
                            if not srv._dialog_lock.acquire(blocking=False):
                                _write_json(self, {"ok": False, "cancelled": True, "paths": [], "error": "Dialog is already open"}, status=409)
                                return
                            try:
                                init_dir = protocol.default_protocol_dir(create=True)
                                picked = await tornado.ioloop.IOLoop.current().run_in_executor(
                                    None, srv._save_dir_dialog_fn, init_dir
                                )
                            finally:
                                srv._dialog_lock.release()
                            if not picked:
                                _write_json(self, {"ok": False, "cancelled": True, "paths": [], "error": None})
                                return
                            out_dir = Path(str(picked)).expanduser()
                        else:
                            out_dir = protocol.default_protocol_dir(create=True)

                        out_dir.mkdir(parents=True, exist_ok=True)
                        saved_paths: list[str] = []
                        for fname, bspec in per_blk_specs:
                            written = protocol.save_protocol(bspec, out_dir / fname)
                            saved_paths.append(str(written.resolve()))
                        srv._remember_dir(out_dir)
                        _write_json(self, {
                            "ok": True,
                            "cancelled": False,
                            "paths": saved_paths,
                            "protocols": srv.list_protocols(),
                            "error": None,
                        })
                        return

                    # Single combined protocol JSON
                    spec = protocol.build_protocol_spec(
                        name=cfg["name"],
                        description=cfg["description"],
                        defaults=cfg["defaults"],
                        trial_types=cfg["trial_types"],
                        blocks=cfg["blocks"],
                        seed=cfg["seed"],
                        cues=cfg["cues"],
                        home_xyz_mm=home,
                    )
                    protocol.validate_spec(spec)

                    if path_str:
                        out_path = Path(path_str).expanduser()
                        if out_path.is_dir():
                            out_path = out_path / f"{safe_name}.json"
                        elif out_path.suffix.lower() != ".json":
                            out_path = out_path.with_suffix(".json")
                    elif prompt_dialog:
                        if not srv._dialog_lock.acquire(blocking=False):
                            _write_json(self, {"ok": False, "cancelled": True, "paths": [], "error": "Dialog is already open"}, status=409)
                            return
                        try:
                            init_dir = protocol.default_protocol_dir(create=True)
                            picked = await tornado.ioloop.IOLoop.current().run_in_executor(
                                None, srv._save_file_dialog_fn, init_dir, f"{safe_name}.json"
                            )
                        finally:
                            srv._dialog_lock.release()
                        if not picked:
                            _write_json(self, {"ok": False, "cancelled": True, "paths": [], "error": None})
                            return
                        out_path = Path(str(picked)).expanduser()
                        if out_path.suffix.lower() != ".json":
                            out_path = out_path.with_suffix(".json")
                    else:
                        out_path = protocol.default_protocol_dir(create=True) / f"{safe_name}.json"

                    written = protocol.save_protocol(spec, out_path)
                    srv._remember_dir(written.parent)
                    srv._save_state_patch({
                        "protocol_path": str(written.resolve()),
                        "home_xyz_mm": [round(float(v), 3) + 0.0 for v in home],
                        "defaults": cfg.get("defaults") or {},
                        "return_mode": cfg.get("return_mode") or "return_always",
                        "stationkeep": cfg.get("stationkeep") or {},
                        "seed": int(cfg.get("seed") or 0),
                    })
                    _write_json(self, {
                        "ok": True,
                        "cancelled": False,
                        "paths": [str(written.resolve())],
                        "protocols": srv.list_protocols(),
                        "error": None,
                    })
                except Exception as exc:
                    _write_json(self, {
                        "ok": False,
                        "cancelled": False,
                        "paths": [],
                        "error": str(exc),
                    }, status=400)

        class AliveWSHandler(tornado.websocket.WebSocketHandler):
            def check_origin(self, origin):
                return True

            def open(self):
                srv._clients.add(self)
                srv.client_ever_connected = True
                srv._closing_hint_ts = None

            def on_message(self, message):
                pass

            def on_close(self):
                srv._clients.discard(self)

        class ClosingHandler(tornado.web.RequestHandler):
            def post(self):
                srv._closing_hint_ts = time.perf_counter()
                _write_json(self, {"ok": True})

        class ShutdownHandler(tornado.web.RequestHandler):
            def post(self):
                _write_json(self, {"ok": True})
                srv.close_requested.set()
                if srv.loop is not None:
                    srv.loop.add_callback(srv._stop_on_loop)

        logging.getLogger("tornado.access").setLevel(logging.ERROR)
        return tornado.web.Application([
            (r"/", IndexHandler),
            (r"/ws/alive", AliveWSHandler),
            (r"/api/init", InitHandler),
            (r"/api/state", StateHandler),
            (r"/api/preset", PresetHandler),
            (r"/api/open", OpenHandler),
            (r"/api/build", BuildHandler),
            (r"/api/save", SaveHandler),
            (r"/api/closing", ClosingHandler),
            (r"/api/shutdown", ShutdownHandler),
            (r"/favicon\.ico", IconHandler),
            (r"/web/(.*)", NoCacheStaticHandler, {"path": str(web_dir)}),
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
                    f"Could not bind builder HTTP server on 127.0.0.1:{port}..{port + PORT_SCAN_COUNT - 1}"
                )
                ready.set()
                return
            ready.set()
            self.loop.start()

        self._server_thread = threading.Thread(target=serve, daemon=True, name="builder-web-http")
        self._server_thread.start()
        ready.wait(5.0)
        if self._bind_error is not None:
            raise self._bind_error
        if self.port is None:
            raise RuntimeError("Builder HTTP server failed to start within 5 s")
        self.url = f"http://127.0.0.1:{self.port}/"

    def _stop_on_loop(self) -> None:
        if self.server is not None:
            try:
                self.server.stop()
            except Exception:
                pass
        if self.loop is not None:
            try:
                self.loop.stop()
            except Exception:
                pass

    def close(self) -> None:
        """Stop the Tornado HTTP server and IOLoop cleanly."""
        if self._closed:
            return
        self._closed = True
        self.close_requested.set()
        if self.loop is not None:
            try:
                self.loop.add_callback(self._stop_on_loop)
            except Exception:
                pass
        if self._server_thread is not None:
            self._server_thread.join(timeout=2.0)
            self._server_thread = None


def run_web_builder(
    protocol_path: str | Path | None = None,
    port: int = DEFAULT_PORT,
    open_browser: bool = True,
    *,
    preset_name: str | None = None,
    disconnect_grace_s: float = 1.2,
) -> None:
    """Launch the 3D HTML Experiment Builder web server (blocks until window closes or Ctrl-C)."""
    srv = BuilderWebServer(
        protocol_path=protocol_path,
        preset_name=preset_name,
        port=int(port),
        bind=True,
    )
    print(f"Hexapod Experiment Builder: {srv.url}", flush=True)
    if open_browser and srv.url:
        dashboard.open_dashboard_window(
            srv.url,
            title="Hexapod Experiment Builder",
            width=1520,
            height=920,
            profile_name="hexapod_builder_app",
        )
    disconnected_since: float | None = None
    grace = max(0.1, float(disconnect_grace_s))
    try:
        while not srv.close_requested.is_set():
            if open_browser:
                if srv.client_ever_connected:
                    if srv.client_count == 0:
                        if disconnected_since is None:
                            disconnected_since = time.perf_counter()
                        elif time.perf_counter() - disconnected_since >= grace:
                            print("Builder window closed — shutting down", flush=True)
                            srv.close_requested.set()
                            break
                    else:
                        disconnected_since = None
                elif srv._closing_hint_ts is not None and (time.perf_counter() - srv._closing_hint_ts) >= grace:
                    print("Builder window closed — shutting down", flush=True)
                    srv.close_requested.set()
                    break
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        srv.close()


def cli_main(argv: list[str] | None = None) -> None:
    """Fast CLI entry point for `hexapod-expt-builder` (skips importing Tkinter/Matplotlib for web UI)."""
    import argparse

    parser = argparse.ArgumentParser(description="Launch the 3D HTML Hexapod Experiment Builder.")
    parser.add_argument("protocol", nargs="?", help="optional protocol JSON to open on launch")
    parser.add_argument("--preset", help="optional starter preset name to load on launch")
    parser.add_argument("--ui", choices=("web", "tk"), default="web", help="builder UI backend (default: web)")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help=f"HTTP port (default {DEFAULT_PORT})")
    parser.add_argument("--no-browser", action="store_true", help="do not auto-launch browser window")
    args = parser.parse_args(argv)
    if args.ui == "tk":
        from uofc_hexa.expt import builder as tk_builder
        tk_args = ["--ui", "tk"]
        if args.protocol:
            tk_args.insert(0, args.protocol)
        if args.preset:
            tk_args += ["--preset", args.preset]
        tk_builder.main(tk_args)
        return
    run_web_builder(
        protocol_path=args.protocol,
        port=args.port,
        open_browser=not args.no_browser,
        preset_name=args.preset,
    )


if __name__ == "__main__":
    cli_main()
