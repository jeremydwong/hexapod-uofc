"""Experiment protocols: JSON on the host, sent to the Speedgoat as a trial table at run time.

A protocol is a name, defaults, and a list of trials; each trial overrides the defaults:

    {
      "name": "demo_surge",
      "defaults": {"random_s": 3, "peak_speed_mm_s": 100, "thresh_seconds_cop_stable": 1,
                   "cop_radius_mm": 30, "cop_sd_mm": 5, "max_wait_s": 6},
      "trials": [{"axis": "surge", "distance_mm": 50}, {"axis": "surge", "distance_mm": -50}]
    }

Protocols created by the Experiment Builder (`hexapod-expt-builder`) also include a
``builder`` section (templates, blocks, seed) and optional ``cues`` metadata so they can
be reopened and edited, while remaining 100% compatible with ``load()`` and ``run_expt.py``.

axis is "surge" (+ front) or "sway" (+ right), or 1 / 2 as in the CSV. Every trial is a move
out from home and a return to home (fsm_expt.m). The keys are fsm.COLUMNS.

Run: uv run hexapod-expt-protocol demo --out experiments/demo_surge.json
     uv run hexapod-expt-protocol show experiments/demo_surge.json
     uv run hexapod-expt-protocol csv experiments/demo_surge.json --out trials.csv   (for test_fsm_expt.m)
     uv run hexapod-expt-protocol dir
"""
from __future__ import annotations

import argparse
import copy
import csv
import ctypes
import json
import math
import os
from pathlib import Path
import re
from statistics import NormalDist
import sys

import numpy as np

from uofc_hexa.expt import command
from uofc_hexa.expt.fsm import COLUMNS, LIMITS_MM

AXES = {"surge": 1, "sway": 2, 1: 1, 2: 2}
AXIS_NAMES = {1: "surge", 2: "sway"}
GRAVITY_M_S2 = 9.80665
PLATFORM_MAX_ACCEL_G = 0.66  # PS-6TL-350 horizontal surge/sway tech-sheet peak acceleration
SMOOTHSTEP_PEAK_VEL = 1.875
SMOOTHSTEP_PEAK_ACCEL = 10.0 / math.sqrt(3.0)  # ~5.7735026919

ORDER_MODES = (
    "predictable_blocked",
    "unpredictable_random",
    "unpredictable_pseudo",
    "alternating",
)
DELAY_MODES = ("none", "fixed", "random_uniform", "random_exponential", "random_normal")

DEFAULT_DEFAULTS = {
    "peak_speed_mm_s": 150.0,
    "thresh_seconds_cop_stable": 1.0,
    "cop_radius_mm": 30.0,
    "cop_sd_mm": 5.0,
    "max_wait_s": 6.0,
}

_OVERRIDE_FIELDS = (
    "peak_speed_mm_s",
    "thresh_seconds_cop_stable",
    "cop_radius_mm",
    "cop_sd_mm",
    "max_wait_s",
)


def _resolve_documents_dir() -> Path:
    """Resolve the current user's Documents directory across Windows, macOS, and Linux."""
    home = Path.home()
    if sys.platform == "win32":
        try:
            buf = ctypes.create_unicode_buffer(1024)
            # CSIDL_PERSONAL = 5, SHGFP_TYPE_CURRENT = 0
            hr = ctypes.windll.shell32.SHGetFolderPathW(None, 5, None, 0, buf)
            if hr == 0 and buf.value:
                return Path(buf.value)
        except Exception:
            pass
        return home / "Documents"

    if sys.platform == "darwin":
        return home / "Documents"

    # Linux / POSIX: check XDG_DOCUMENTS_DIR env var, then user-dirs.dirs
    env_docs = os.environ.get("XDG_DOCUMENTS_DIR", "").strip()
    if env_docs:
        expanded = os.path.expandvars(env_docs.replace("$HOME", str(home)))
        return Path(expanded).expanduser()

    xdg_config = os.environ.get("XDG_CONFIG_HOME", "").strip()
    config_dir = Path(xdg_config).expanduser() if xdg_config else (home / ".config")
    user_dirs = config_dir / "user-dirs.dirs"
    if user_dirs.is_file():
        try:
            for raw_line in user_dirs.read_text(encoding="utf-8", errors="ignore").splitlines():
                line = raw_line.strip()
                if not line or line.startswith("#"):
                    continue
                if line.startswith("XDG_DOCUMENTS_DIR="):
                    val = line.split("=", 1)[1].strip().strip('"').strip("'")
                    val = val.replace("$HOME", str(home))
                    val = os.path.expandvars(val)
                    if val:
                        return Path(val).expanduser()
        except OSError:
            pass

    return home / "Documents"


def default_protocol_dir(create: bool = False) -> Path:
    """Return the default user protocol folder: <User Documents>/hexapod."""
    folder = _resolve_documents_dir() / "hexapod"
    if create:
        folder.mkdir(parents=True, exist_ok=True)
    return folder


def default_data_dir() -> Path:
    """Default folder for recorded data, outside the repo: <User Documents>/hexapod-data-shortterm."""
    return _resolve_documents_dir() / "hexapod-data-shortterm"


def default_audio_dir(create: bool = False) -> Path:
    """Default folder for pre-rendered voice cue `.wav` files: <User Documents>/hexapod-audio."""
    folder = _resolve_documents_dir() / "hexapod-audio"
    if create:
        folder.mkdir(parents=True, exist_ok=True)
    return folder


def builtin_protocol_dir() -> Path:
    """Return the repo's bundled experiments directory (`<repo>/experiments`)."""
    return Path(__file__).resolve().parents[3] / "experiments"


def resolve_protocol_path(path: str | Path) -> Path:
    """Resolve a protocol path directly, in <User Documents>/hexapod, or in rig/experiments."""
    p = Path(path)
    if p.exists():
        return p
    p_exp = p.expanduser()
    if p_exp.exists():
        return p_exp
    for base in (default_protocol_dir(create=False), builtin_protocol_dir(), builtin_protocol_dir().parent):
        cand = base / p
        if cand.exists():
            return cand
        if not p.suffix:
            cand_json = base / f"{p}.json"
            if cand_json.exists():
                return cand_json
    return p


def _iter_protocol_json_files(folder: Path, *, recursive: bool, max_depth: int = 4) -> list[Path]:
    """Return sorted `.json` files in `folder`, optionally walking subfolders up to `max_depth`."""
    if not folder.is_dir():
        return []
    if not recursive:
        try:
            return sorted(folder.glob("*.json"), key=lambda x: x.name.lower())
        except OSError:
            return []

    found: list[Path] = []
    base = folder
    try:
        for dirpath, dirnames, filenames in os.walk(base):
            cur = Path(dirpath)
            try:
                rel_parts = cur.relative_to(base).parts
            except ValueError:
                rel_parts = ()
            depth = len(rel_parts)
            # Prune hidden, raw-recording, and cache directories, and enforce depth cap.
            if depth >= max_depth:
                dirnames[:] = []
            else:
                dirnames[:] = sorted(
                    [d for d in dirnames if not d.startswith(".") and not d.startswith("_") and d != "__pycache__"],
                    key=str.lower,
                )
            json_names = sorted(
                [fn for fn in filenames if fn.lower().endswith(".json") and not fn.startswith(".")],
                key=str.lower,
            )
            for fn in json_names:
                found.append(cur / fn)
    except OSError:
        return []
    return found


def list_available_protocols(
    extra_dirs: list[Path | str] | None = None,
    *,
    max_depth: int = 4,
) -> list[dict]:
    """Discover valid protocol JSON files across <Documents>/hexapod (incl. subfolders),
    repo `experiments/` (incl. subfolders), and any shallow `extra_dirs`.

    Returns a sorted, deduplicated list of dicts:
        {
          "path": str, "filename": str, "rel_path": str, "name": str,
          "n_trials": int, "source": "user"|"builtin"|"local",
          "group": str, "label": str,
        }
    """
    dirs: list[tuple[Path, str, bool]] = []
    user_dir = default_protocol_dir(create=False)
    builtin_dir = builtin_protocol_dir()
    dirs.append((user_dir, "user", True))
    dirs.append((builtin_dir, "builtin", True))
    for d in extra_dirs or ():
        dp = Path(d)
        if dp.is_file():
            dp = dp.parent
        dirs.append((dp, "local", False))

    seen: set[Path] = set()
    items: list[dict] = []
    for folder, source, recursive in dirs:
        if not folder.is_dir():
            continue
        try:
            folder_resolved = folder.resolve()
        except OSError:
            folder_resolved = folder
        files = _iter_protocol_json_files(folder, recursive=recursive, max_depth=max_depth)
        for fpath in files:
            try:
                resolved = fpath.resolve()
            except OSError:
                resolved = fpath
            if resolved in seen:
                continue
            seen.add(resolved)
            try:
                name, trials, _ = load_full(resolved)
            except Exception:
                continue
            try:
                rel_posix = resolved.relative_to(folder_resolved).as_posix()
                rel_parent = resolved.parent.relative_to(folder_resolved).as_posix()
            except ValueError:
                rel_posix = resolved.name
                rel_parent = "."
            root_tag = "Documents/hexapod" if source == "user" else ("experiments" if source == "builtin" else folder_resolved.name)
            group = root_tag if rel_parent in ("", ".") else f"{root_tag}/{rel_parent}"
            items.append({
                "path": str(resolved),
                "filename": resolved.name,
                "rel_path": rel_posix,
                "name": name,
                "n_trials": len(trials),
                "source": source,
                "group": group,
                "label": f"{resolved.name} ({len(trials)} trials) [{group}]",
            })
    return items


def sanitize_filename(text: str, fallback: str = "protocol") -> str:
    """Turn an experiment or block name into a safe cross-platform filename stem."""
    cleaned = re.sub(r"[^A-Za-z0-9._-]+", "_", str(text).strip())
    cleaned = cleaned.strip("._-")
    return cleaned or fallback


def validate_spec(spec: dict, fallback_name: str = "protocol") -> tuple[str, list[dict]]:
    """Validate an in-memory protocol spec dict; returns (name, validated 8-column trials)."""
    if not isinstance(spec, dict):
        raise ValueError("protocol JSON root must be an object")
    raw_trials = spec.get("trials")
    if not isinstance(raw_trials, list):
        raise ValueError("protocol must contain a 'trials' list")
    defaults = spec.get("defaults", {})
    if not isinstance(defaults, dict):
        raise ValueError("'defaults' must be an object")

    trials = []
    for i, t in enumerate(raw_trials, 1):
        if not isinstance(t, dict):
            raise ValueError(f"trial {i}: must be an object")
        row = {**defaults, **t}
        row.setdefault("max_wait_s", 0.0)
        if row.get("axis") not in AXES:
            raise ValueError(f"trial {i}: axis must be surge or sway, not {row.get('axis')!r}")
        row["axis"] = AXES[row["axis"]]
        missing = [c for c in COLUMNS if c not in row]
        if missing:
            raise ValueError(f"trial {i}: missing {', '.join(missing)}")
        try:
            row = {c: float(row[c]) for c in COLUMNS}
        except (TypeError, ValueError) as exc:
            raise ValueError(f"trial {i}: non-numeric column value ({exc})") from exc
        if not command.row_ok(row):
            raise ValueError(f"trial {i}: outside the safe limits or invalid: {row}")
        trials.append(row)

    if not 1 <= len(trials) <= command.N_MAX:
        raise ValueError(f"need 1..{command.N_MAX} trials, have {len(trials)}")

    return str(spec.get("name") or fallback_name), trials


def load_full(path: str | Path) -> tuple[str, list[dict], dict]:
    """Read a protocol JSON; returns (name, validated trial dicts, raw spec dict)."""
    resolved = resolve_protocol_path(path)
    spec = json.loads(resolved.read_text(encoding="utf-8"))
    name, trials = validate_spec(spec, fallback_name=resolved.stem)
    return name, trials, spec


def load(path: str | Path) -> tuple[str, list[dict]]:
    """Read a protocol JSON; returns (name, list of trial dicts with every column as float)."""
    name, trials, _ = load_full(path)
    return name, trials


def estimate_move_kinematics(
    distance_mm: float,
    peak_speed_mm_s: float,
    min_move_s: float = 0.2,
) -> dict:
    """Compute smoothstep move duration and peak acceleration (m/s^2 and G).

    Matches fsm_expt.m:
      T = max(min_move_s, 1.875 * |distance_mm| / peak_speed_mm_s)
      a_peak = 5.7735026919 * |distance_mm| / T^2   (mm/s^2)
    """
    dist = abs(float(distance_mm))
    speed = float(peak_speed_mm_s)
    min_t = float(min_move_s)
    if not math.isfinite(dist) or not math.isfinite(speed) or speed <= 0:
        raise ValueError("peak_speed_mm_s must be finite and > 0")
    if not math.isfinite(min_t) or min_t <= 0:
        raise ValueError("min_move_s must be finite and > 0")

    duration_s = max(min_t, SMOOTHSTEP_PEAK_VEL * dist / speed) if dist > 0 else min_t
    peak_accel_mm_s2 = SMOOTHSTEP_PEAK_ACCEL * dist / (duration_s ** 2) if dist > 0 else 0.0
    peak_accel_m_s2 = peak_accel_mm_s2 / 1000.0
    peak_accel_g = peak_accel_m_s2 / GRAVITY_M_S2
    eff_speed = SMOOTHSTEP_PEAK_VEL * dist / duration_s if dist > 0 else 0.0
    return {
        "duration_s": duration_s,
        "peak_accel_m_s2": peak_accel_m_s2,
        "peak_accel_g": peak_accel_g,
        "effective_peak_speed_mm_s": eff_speed,
    }


def estimate_max_performance(
    distance_mm: float,
    max_speed_mm_s: float = command.MAX_PEAK_SPEED_MM_S,
    max_accel_g: float = PLATFORM_MAX_ACCEL_G,
    min_move_s: float = 0.2,
) -> dict:
    """Compute the fastest smoothstep move achievable for `distance_mm` under platform limits.

    Checks three limits simultaneously:
      1. Software/controller speed cap (`max_speed_mm_s`, default 500 mm/s)
      2. PS-6TL-350 horizontal acceleration limit (`max_accel_g`, default 0.66 G)
      3. Minimum smoothstep duration (`min_move_s`, default 0.2 s)
    """
    dist = abs(float(distance_mm))
    if dist <= 0.0:
        return {
            "distance_mm": 0.0,
            "min_duration_s": float(min_move_s),
            "max_achievable_speed_mm_s": 0.0,
            "peak_accel_g": 0.0,
            "limiting_factor": "stationary (0 mm)",
        }
    t_speed = SMOOTHSTEP_PEAK_VEL * dist / max(float(max_speed_mm_s), 1e-6)
    a_max_mm_s2 = float(max_accel_g) * GRAVITY_M_S2 * 1000.0
    t_accel = math.sqrt(SMOOTHSTEP_PEAK_ACCEL * dist / max(a_max_mm_s2, 1e-6))
    t_min = float(min_move_s)

    best_t = max(t_speed, t_accel, t_min)
    if best_t == t_accel and t_accel > t_speed and t_accel > t_min:
        limiter = f"{max_accel_g:g} G accel limit"
    elif best_t == t_speed and t_speed >= t_min:
        limiter = f"{max_speed_mm_s:g} mm/s speed cap"
    else:
        limiter = f"{t_min:g} s min duration"

    max_v = SMOOTHSTEP_PEAK_VEL * dist / best_t
    peak_g = (SMOOTHSTEP_PEAK_ACCEL * dist / (best_t ** 2)) / (GRAVITY_M_S2 * 1000.0)
    return {
        "distance_mm": dist,
        "min_duration_s": best_t,
        "max_achievable_speed_mm_s": max_v,
        "peak_accel_g": peak_g,
        "limiting_factor": limiter,
    }


def smoothstep_profile(
    distance_mm: float,
    peak_speed_mm_s: float,
    min_move_s: float = 0.2,
    n_pts: int = 200,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Return `(t_s, pos_mm, vel_mm_s, accel_g)` for the Speedgoat 5th-order smoothstep move."""
    dist = float(distance_mm)
    kin = estimate_move_kinematics(abs(dist), peak_speed_mm_s, min_move_s=min_move_s)
    T = kin["duration_s"]
    u = np.linspace(0.0, 1.0, max(10, int(n_pts)))
    t = u * T
    s = u ** 3 * (10.0 - 15.0 * u + 6.0 * u ** 2)
    ds_du = 30.0 * (u ** 2) * ((1.0 - u) ** 2)
    d2s_du2 = 60.0 * u * (1.0 - u) * (1.0 - 2.0 * u)
    pos = dist * s
    vel = dist * ds_du / T
    accel_g = (dist * d2s_du2 / (T ** 2)) / (GRAVITY_M_S2 * 1000.0)
    return t, pos, vel, accel_g


def make_quiet_stance_template(
    duration_s: float = 30.0,
    label: str | None = None,
    template_id: str | None = None,
) -> dict:
    """Create a 0 mm quiet-stance trial template that records for `duration_s` with no motion.

    Works on existing Speedgoat firmware (zero rebuild): sets distance=0, wide CoP gates,
    and `thresh_seconds_cop_stable = max_wait_s = duration_s` so WAIT_COP holds cleanly for
    `duration_s` seconds while logging all 1 kHz force/CoP/aux/TTL streams.
    """
    dur = max(1.0, float(duration_s))
    lbl = label or f"Quiet Stance ({dur:g} s)"
    tid = template_id or sanitize_filename(f"quiet_stance_{dur:g}s")
    return {
        "id": tid,
        "label": lbl,
        "axis": "surge",
        "distance_mm": 0.0,
        "peak_speed_mm_s": 100.0,
        "thresh_seconds_cop_stable": dur,
        "max_wait_s": dur,
        "cop_radius_mm": 200.0,
        "cop_sd_mm": 100.0,
        "trial_kind": "quiet_stance",
        "duration_s": dur,
    }


def parse_magnitude_list(text: str) -> list[float]:
    """Parse a comma/space-separated list of magnitudes (mm), e.g. '20, 40, 60' or '-50, 50'."""
    tokens = [tok for tok in re.split(r"[\s,;]+", str(text).strip()) if tok]
    if not tokens:
        raise ValueError("Enter at least one perturbation magnitude (mm)")
    vals: list[float] = []
    for tok in tokens:
        v = float(tok)
        if not math.isfinite(v):
            raise ValueError(f"Non-finite magnitude: {tok!r}")
        vals.append(v)
    return vals


def expand_magnitude_sweep(
    axis: str,
    magnitudes_mm: list[float],
    peak_speed_mm_s: float,
    *,
    symmetric: bool = False,
    existing_ids: set[str] | None = None,
) -> list[dict]:
    """Build trial-type templates across a fixed list of amplitudes (optionally ± symmetric)."""
    if axis not in AXES:
        raise ValueError(f"Axis must be 'surge' or 'sway', not {axis!r}")
    axis_name = AXIS_NAMES[AXES[axis]]
    axis_id = AXES[axis]
    lo, hi = LIMITS_MM[axis_id]

    expanded: list[float] = []
    for mag in magnitudes_mm:
        val = float(mag)
        if symmetric and val != 0.0:
            expanded.extend([abs(val), -abs(val)])
        else:
            expanded.append(val)

    # Deduplicate while preserving order
    unique_mags: list[float] = []
    for val in expanded:
        rval = round(val, 3)
        if rval not in unique_mags:
            unique_mags.append(rval)

    used = set(existing_ids or ())
    out: list[dict] = []
    for mag in unique_mags:
        if not (lo <= mag <= hi):
            raise ValueError(f"Magnitude {mag:g} mm outside {axis_name} safe limits [{lo:g}, {hi:g}] mm")
        if axis_name == "surge":
            dir_lbl = "Anterior Surge" if mag > 0 else ("Posterior Surge" if mag < 0 else "Catch Surge")
        else:
            dir_lbl = "Sway Right" if mag > 0 else ("Sway Left" if mag < 0 else "Catch Sway")
        label = f"{dir_lbl} ({mag:+g} mm)" if mag != 0 else "Catch Trial (0 mm)"
        base_id = sanitize_filename(f"{axis_name}_{'pos' if mag > 0 else ('neg' if mag < 0 else 'zero')}_{abs(mag):g}")
        tid = base_id
        suffix = 2
        while tid in used:
            tid = f"{base_id}_{suffix}"
            suffix += 1
        used.add(tid)
        out.append({
            "id": tid,
            "label": label,
            "axis": axis_name,
            "distance_mm": mag,
            "peak_speed_mm_s": float(peak_speed_mm_s),
        })
    return out


def extract_block_spans(spec: dict | None) -> list[dict]:
    """Return contiguous sequential block spans `[{index, name, condition, start, end, n_trials}]`."""
    trials = (spec or {}).get("trials") or []
    if not trials:
        return []
    spans: list[dict] = []
    for i, tr in enumerate(trials):
        bname = str(tr.get("block") or "").strip()
        cond = str(tr.get("condition") or "").strip()
        if not spans or spans[-1]["name"] != bname:
            spans.append({
                "index": len(spans) + 1,
                "name": bname or f"Block {len(spans) + 1}",
                "raw_name": bname,
                "condition": cond,
                "start": i,
                "end": i + 1,
                "n_trials": 1,
            })
        else:
            spans[-1]["end"] = i + 1
            spans[-1]["n_trials"] += 1
    return spans


def validate_trial_type(trial_type: dict, defaults: dict | None = None) -> list[str]:
    """Validate a single trial template against rig safe limits; returns list of error strings."""
    errors: list[str] = []
    defaults = defaults or {}
    axis_raw = trial_type.get("axis")
    if axis_raw not in AXES:
        errors.append(f"Axis must be 'surge' or 'sway' (got {axis_raw!r})")
        axis_id = None
    else:
        axis_id = AXES[axis_raw]

    try:
        dist = float(trial_type.get("distance_mm"))
        if not math.isfinite(dist):
            errors.append("Distance must be finite")
        elif axis_id is not None:
            low, high = LIMITS_MM[axis_id]
            if not (low <= dist <= high):
                errors.append(
                    f"Distance {dist:g} mm outside {AXIS_NAMES[axis_id]} safe limits [{low:g}, {high:g}] mm"
                )
    except (TypeError, ValueError):
        errors.append("Distance must be a number")

    speed_val = trial_type.get("peak_speed_mm_s")
    if speed_val is None or speed_val == "":
        speed_val = defaults.get("peak_speed_mm_s")
    try:
        speed = float(speed_val)
        if not math.isfinite(speed) or not (0 < speed <= command.MAX_PEAK_SPEED_MM_S):
            errors.append(
                f"Peak speed must be in (0, {command.MAX_PEAK_SPEED_MM_S:g}] mm/s (got {speed_val!r})"
            )
    except (TypeError, ValueError):
        errors.append("Peak speed must be a positive number")

    return errors


def estimate_protocol_duration_s(
    trials: list[dict],
    return_speed_mm_s: float = 100.0,
    min_move_s: float = 0.2,
) -> float:
    """Estimate minimum protocol execution duration (s) assuming CoP settles at threshold."""
    total = 0.0
    for row in trials:
        delay = max(0.0, float(row.get("random_s", 0.0)))
        dist = abs(float(row.get("distance_mm", 0.0)))
        speed = float(row.get("peak_speed_mm_s", 100.0))
        out_t = estimate_move_kinematics(dist, speed, min_move_s)["duration_s"]
        settle_t = max(0.0, float(row.get("thresh_seconds_cop_stable", 1.0)))
        ret_t = estimate_move_kinematics(dist, return_speed_mm_s, min_move_s)["duration_s"]
        total += delay + out_t + settle_t + ret_t
    return total


def _index_trial_types(trial_types: list[dict] | dict[str, dict]) -> tuple[list[str], dict[str, dict]]:
    """Normalize trial_types list or dict into (ordered_ids, id_to_template)."""
    order: list[str] = []
    by_id: dict[str, dict] = {}
    if isinstance(trial_types, dict):
        items = list(trial_types.items())
        for key, tt in items:
            tid = str(tt.get("id") or key)
            norm = dict(tt)
            norm.setdefault("id", tid)
            norm.setdefault("label", tid)
            order.append(tid)
            by_id[tid] = norm
            if norm["label"] not in by_id:
                by_id[norm["label"]] = norm
    else:
        for idx, tt in enumerate(trial_types, 1):
            tid = str(tt.get("id") or tt.get("label") or f"type_{idx}")
            norm = dict(tt)
            norm.setdefault("id", tid)
            norm.setdefault("label", tid)
            order.append(tid)
            by_id[tid] = norm
            if norm["label"] not in by_id:
                by_id[norm["label"]] = norm
    return order, by_id


def _normalize_counts(block_cfg: dict, default_order: list[str]) -> list[tuple[str, int]]:
    """Extract ordered (type_id, count) pairs with count > 0 from a block config."""
    raw = block_cfg.get("counts", {})
    pairs: list[tuple[str, int]] = []
    if isinstance(raw, dict):
        for k, v in raw.items():
            cnt = int(v)
            if cnt < 0:
                raise ValueError(f"block {block_cfg.get('name', '')!r}: negative count for {k!r}")
            if cnt > 0:
                pairs.append((str(k), cnt))
    elif isinstance(raw, list):
        for item in raw:
            k = str(item["type"])
            cnt = int(item["count"])
            if cnt < 0:
                raise ValueError(f"block {block_cfg.get('name', '')!r}: negative count for {k!r}")
            if cnt > 0:
                pairs.append((k, cnt))
    else:
        raise ValueError("block 'counts' must be a dict or list")
    return pairs


def _order_sequence(
    pairs: list[tuple[str, int]],
    order_mode: str,
    rng: np.random.Generator,
) -> list[str]:
    """Produce ordered list of trial type IDs according to order_mode."""
    if order_mode not in ORDER_MODES:
        raise ValueError(f"order_mode must be one of {ORDER_MODES}, not {order_mode!r}")
    if not pairs:
        return []

    if order_mode == "predictable_blocked":
        seq: list[str] = []
        for tid, cnt in pairs:
            seq.extend([tid] * cnt)
        return seq

    if order_mode == "alternating":
        rem = [[tid, cnt] for tid, cnt in pairs]
        seq = []
        while any(c > 0 for _, c in rem):
            for entry in rem:
                if entry[1] > 0:
                    seq.append(entry[0])
                    entry[1] -= 1
        return seq

    if order_mode == "unpredictable_random":
        seq = []
        for tid, cnt in pairs:
            seq.extend([tid] * cnt)
        idx = rng.permutation(len(seq))
        return [seq[int(i)] for i in idx]

    # unpredictable_pseudo: stratified mini-blocks so no perturbation type clusters excessively
    counts = [cnt for _, cnt in pairs]
    n_rounds = max(counts)
    buckets: list[list[str]] = [[] for _ in range(n_rounds)]
    for tid, cnt in pairs:
        base = cnt // n_rounds
        extra = cnt % n_rounds
        for b in buckets:
            b.extend([tid] * base)
        if extra > 0:
            chosen = rng.choice(n_rounds, size=extra, replace=False)
            for c_idx in chosen:
                buckets[int(c_idx)].append(tid)

    seq = []
    for b in buckets:
        if len(b) > 1:
            perm = rng.permutation(len(b))
            seq.extend(b[int(i)] for i in perm)
        else:
            seq.extend(b)
    return seq


_SQRT2 = math.sqrt(2.0)
_STD_NORMAL = NormalDist(0.0, 1.0)


def truncated_normal_mass(lo: float, hi: float, mean: float, sd: float) -> float:
    """Return probability mass Phi((hi - mean)/sd) - Phi((lo - mean)/sd) inside [lo, hi]."""
    lo_f, hi_f, mean_f, sd_f = float(lo), float(hi), float(mean), float(sd)
    if not (math.isfinite(lo_f) and math.isfinite(hi_f) and math.isfinite(mean_f) and math.isfinite(sd_f)):
        raise ValueError("random_normal delay parameters must be finite numbers")
    if lo_f < 0 or hi_f <= lo_f:
        raise ValueError(f"random_normal requires 0 <= delay_min_s < delay_max_s (got [{lo_f}, {hi_f}])")
    if sd_f <= 0.0:
        raise ValueError(f"random_normal requires delay_sd_s > 0 (got {sd_f!r})")
    dist = NormalDist(mean_f, sd_f)
    return max(0.0, dist.cdf(hi_f) - dist.cdf(lo_f))


def _sample_truncated_normal(
    rng: np.random.Generator,
    lo: float,
    hi: float,
    mean: float,
    sd: float,
) -> float:
    """Exact loop-free inverse-CDF sample from N(mean, sd^2) truncated to [lo, hi]."""
    u = float(rng.uniform(0.0, 1.0))
    dist = NormalDist(mean, sd)
    p_lo = dist.cdf(lo)
    p_hi = dist.cdf(hi)
    mass = p_hi - p_lo
    if mass > 1e-12:
        p = min(1.0 - 1e-16, max(1e-300, p_lo + u * mass))
        return min(hi, max(lo, dist.inv_cdf(p)))
    # Extreme tail fallback using erfc (accurate well beyond +/-25 sigma)
    alpha = (lo - mean) / sd
    beta = (hi - mean) / sd
    if alpha > 0.0:
        s_lo = 0.5 * math.erfc(alpha / _SQRT2)
        s_hi = 0.5 * math.erfc(beta / _SQRT2)
        smass = s_lo - s_hi
        if smass > 1e-300:
            s = min(0.5, max(1e-300, s_hi + (1.0 - u) * smass))
            z = -_STD_NORMAL.inv_cdf(s)
            return min(hi, max(lo, mean + sd * z))
        span_z = beta - alpha
        cdf_max = -math.expm1(-alpha * span_z)
        dz = -math.log1p(-u * cdf_max) / alpha if cdf_max > 0.0 else u * span_z
        return min(hi, max(lo, lo + sd * dz))
    # Symmetric left tail (beta < 0)
    a2, b2 = -beta, -alpha
    s_lo = 0.5 * math.erfc(a2 / _SQRT2)
    s_hi = 0.5 * math.erfc(b2 / _SQRT2)
    smass = s_lo - s_hi
    if smass > 1e-300:
        s = min(0.5, max(1e-300, s_hi + (1.0 - u) * smass))
        z = _STD_NORMAL.inv_cdf(s)
        return min(hi, max(lo, mean + sd * z))
    span_z = b2 - a2
    cdf_max = -math.expm1(-a2 * span_z)
    dz = -math.log1p(-u * cdf_max) / a2 if cdf_max > 0.0 else u * span_z
    return min(hi, max(lo, hi - sd * dz))


def truncated_exp_median(lo: float, hi: float, delay_lambda: float) -> float:
    """Exact median of shifted exponential on [lo, hi] with rate `delay_lambda` (1/s)."""
    lo_f, hi_f, lam = float(lo), float(hi), float(delay_lambda)
    if not (math.isfinite(lo_f) and math.isfinite(hi_f) and math.isfinite(lam)):
        raise ValueError("truncated exponential parameters must be finite")
    if lo_f < 0 or hi_f < lo_f:
        raise ValueError(f"random_exponential requires 0 <= delay_min_s <= delay_max_s (got [{lo_f}, {hi_f}])")
    if lam <= 0.0:
        raise ValueError(f"delay_lambda ({lam}) must be > 0")
    span = hi_f - lo_f
    if span == 0.0:
        return lo_f
    x = lam * span
    if x < 1e-6:
        # Series expansion as lambda -> 0+: median -> lo + span/2 - lam*span^2/8
        return lo_f + span * (0.5 - x / 8.0)
    cdf_max = -math.expm1(-x)
    return lo_f - math.log1p(-0.5 * cdf_max) / lam


def truncated_exp_mean(lo: float, hi: float, delay_lambda: float) -> float:
    """Exact mean of shifted exponential on [lo, hi] with rate `delay_lambda` (1/s)."""
    lo_f, hi_f, lam = float(lo), float(hi), float(delay_lambda)
    if not (math.isfinite(lo_f) and math.isfinite(hi_f) and math.isfinite(lam)):
        raise ValueError("truncated exponential parameters must be finite")
    if lo_f < 0 or hi_f < lo_f:
        raise ValueError(f"random_exponential requires 0 <= delay_min_s <= delay_max_s (got [{lo_f}, {hi_f}])")
    if lam <= 0.0:
        raise ValueError(f"delay_lambda ({lam}) must be > 0")
    span = hi_f - lo_f
    if span == 0.0:
        return lo_f
    x = lam * span
    if x < 1e-5:
        return lo_f + span * (0.5 - x / 12.0)
    if x > 700.0:
        return lo_f + 1.0 / lam
    return lo_f + (1.0 / lam) - span / math.expm1(x)


def truncated_exp_lambda_from_median(
    delay_median_s: float,
    delay_min_s: float,
    delay_max_s: float,
) -> float:
    """Solve for rate lambda (1/s) such that truncated_exp_median(min, max, lambda) == delay_median_s.

    Uses exact monotone 1-D bisection on (0, ln(2) / (median - min)].
    Requires delay_min_s < delay_median_s < 0.5 * (delay_min_s + delay_max_s).
    """
    med = float(delay_median_s)
    lo = float(delay_min_s)
    hi = float(delay_max_s)
    if not (math.isfinite(med) and math.isfinite(lo) and math.isfinite(hi)):
        raise ValueError("random_exponential delay parameters must be finite numbers")
    if lo < 0 or hi <= lo:
        raise ValueError(f"random_exponential requires 0 <= delay_min_s < delay_max_s (got [{lo}, {hi}])")
    mid = 0.5 * (lo + hi)
    if not (lo < med < mid):
        raise ValueError(
            f"random_exponential requires delay_min_s ({lo:g}) < delay_median_s ({med:g}) "
            f"< midpoint ({mid:g}) for a truncated exponential"
        )
    # Truncation strictly lowers the median below lo + ln(2)/lam, so the unique root lies in (0, lam_hi].
    lam_lo = 0.0
    lam_hi = math.log(2.0) / (med - lo)
    for _ in range(70):
        lam_mid = 0.5 * (lam_lo + lam_hi)
        if lam_mid == 0.0:
            break
        if truncated_exp_median(lo, hi, lam_mid) > med:
            lam_lo = lam_mid
        else:
            lam_hi = lam_mid
    return 0.5 * (lam_lo + lam_hi)


def truncated_exp_stats(lo: float, hi: float, delay_lambda: float) -> dict:
    """Return exact summary stats for a truncated exponential delay on [lo, hi] with rate `delay_lambda`."""
    lam = float(delay_lambda)
    tmed = truncated_exp_median(lo, hi, lam)
    tmean = truncated_exp_mean(lo, hi, lam)
    return {
        "lambda": lam,
        "truncated_median_s": tmed,
        "truncated_mean_s": tmean,
        "untruncated_median_s": float(lo) + math.log(2.0) / lam,
    }


def resolve_exp_delay_params(block_cfg: dict) -> tuple[float, float, float, float]:
    """Validate and resolve `(delay_min_s, delay_max_s, truncated_median_s, delay_lambda)` for random_exponential.

    `delay_lambda` (rate in 1/s) is the canonical source of truth when provided.
    If only `delay_median_s` is provided (backward compatibility with older JSONs),
    `delay_lambda` is solved via exact 1-D bisection so the truncated median equals `delay_median_s`.
    """
    lo = float(block_cfg.get("delay_min_s", 0.5))
    hi = float(block_cfg.get("delay_max_s", 4.0))
    if not (math.isfinite(lo) and math.isfinite(hi)):
        raise ValueError("random_exponential delay parameters must be finite numbers")
    if lo < 0 or hi < lo:
        raise ValueError(f"random_exponential requires 0 <= delay_min_s <= delay_max_s (got [{lo}, {hi}])")

    lam_raw = block_cfg.get("delay_lambda")
    med_raw = block_cfg.get("delay_median_s")
    has_lam = lam_raw is not None and lam_raw != ""
    has_med = med_raw is not None and med_raw != ""

    if has_lam:
        lam = float(lam_raw)
        if not math.isfinite(lam) or lam <= 0.0:
            raise ValueError(f"random_exponential requires delay_lambda > 0 (got {lam_raw!r})")
        med = truncated_exp_median(lo, hi, lam)
    elif has_med:
        med = float(med_raw)
        if not math.isfinite(med):
            raise ValueError("random_exponential delay_median_s must be finite")
        if hi == lo:
            if med <= lo:
                raise ValueError(f"random_exponential requires delay_median_s ({med}) > delay_min_s ({lo})")
            lam = math.log(2.0) / (med - lo)
        else:
            lam = truncated_exp_lambda_from_median(med, lo, hi)
    else:
        if hi == lo:
            lam = 1.0
            med = lo
        else:
            mid = 0.5 * (lo + hi)
            if lo < 1.5 < mid:
                med = 1.5
                lam = truncated_exp_lambda_from_median(med, lo, hi)
            else:
                lam = 1.0
                med = truncated_exp_median(lo, hi, lam)

    return lo, hi, med, lam


def estimate_cue_end_s(beeps: int, beep_gap_s: float = 0.5) -> float:
    """Estimate end time (s from HOMED entry) of pre-trial warning beeps."""
    b = int(beeps)
    if b <= 0:
        return 0.0
    if b == 1:
        return 0.2 + 0.11
    return 0.2 + max(0.0, float(beep_gap_s)) * (b - 1) + 0.13


def _sample_delay(block_cfg: dict, rng: np.random.Generator) -> float:
    """Sample a single trial's pre-perturbation delay (random_s) for a block."""
    delay_mode = block_cfg.get("delay_mode", "none")
    if delay_mode not in DELAY_MODES:
        raise ValueError(f"delay_mode must be one of {DELAY_MODES}, not {delay_mode!r}")

    if delay_mode == "none":
        return 0.0
    if delay_mode == "fixed":
        val = float(block_cfg.get("delay_s", 0.5))
        if not math.isfinite(val) or val < 0:
            raise ValueError(f"fixed delay_s must be >= 0, not {val!r}")
        return round(val, 3)
    if delay_mode == "random_exponential":
        lo, hi, _med, lam = resolve_exp_delay_params(block_cfg)
        if hi == lo:
            return round(lo, 3)
        # Inverse-CDF exact sample from exponential shifted by `lo` and truncated at `hi`.
        span = hi - lo
        u = float(rng.uniform(0.0, 1.0))
        cdf_max = -math.expm1(-lam * span)  # 1 - exp(-lam * span), numerically stable
        sample = (lo - math.log1p(-u * cdf_max) / lam) if cdf_max > 0.0 else (lo + u * span)
        return min(hi, max(lo, round(sample, 2)))
    if delay_mode == "random_normal":
        lo = float(block_cfg.get("delay_min_s", 0.5))
        hi = float(block_cfg.get("delay_max_s", 4.0))
        if not (math.isfinite(lo) and math.isfinite(hi)) or lo < 0 or hi <= lo:
            raise ValueError(f"random_normal requires 0 <= delay_min_s < delay_max_s (got [{lo}, {hi}])")
        mean_raw = block_cfg.get("delay_mean_s")
        sd_raw = block_cfg.get("delay_sd_s")
        mean = 0.5 * (lo + hi) if (mean_raw is None or mean_raw == "") else float(mean_raw)
        sd = 0.75 if (sd_raw is None or sd_raw == "") else float(sd_raw)
        if not (math.isfinite(mean) and math.isfinite(sd)):
            raise ValueError("random_normal delay_mean_s and delay_sd_s must be finite numbers")
        if sd <= 0.0:
            raise ValueError(f"random_normal requires delay_sd_s > 0 (got {sd!r})")
        sample = _sample_truncated_normal(rng, lo, hi, mean, sd)
        return min(hi, max(lo, round(sample, 2)))

    # random_uniform
    lo = float(block_cfg.get("delay_min_s", 0.5))
    hi = float(block_cfg.get("delay_max_s", 4.0))
    if not (math.isfinite(lo) and math.isfinite(hi)) or lo < 0 or hi < lo:
        raise ValueError(f"random_uniform requires 0 <= delay_min_s <= delay_max_s (got [{lo}, {hi}])")
    if hi == lo:
        return round(lo, 3)
    return min(hi, max(lo, round(float(rng.uniform(lo, hi)), 2)))


def _resolve_trial_audio_fields(
    tt: dict,
    block_cfg: dict,
    cues: dict | None,
) -> tuple[int, float, str, bool]:
    """Resolve optional `(beeps, beep_gap_s, voice_cue, grade_feedback)` for a trial.

    Precedence: trial template override > block config > protocol `cues` (if enabled) > defaults.
    """
    cues_enabled = isinstance(cues, dict) and bool(cues.get("enabled", True))

    beeps_raw = tt.get("beeps")
    if beeps_raw is None or beeps_raw == "":
        beeps_raw = block_cfg.get("beeps")
    if beeps_raw is not None and beeps_raw != "":
        beeps = int(beeps_raw)
        if beeps not in (0, 1, 2):
            raise ValueError(f"beeps must be 0, 1, or 2 (got {beeps_raw!r})")
    elif cues_enabled and cues.get("beeps") is not None:
        beeps = min(2, max(0, int(cues.get("beeps", 0))))
    else:
        beeps = 0

    gap_raw = tt.get("beep_gap_s")
    if gap_raw is None or gap_raw == "":
        gap_raw = block_cfg.get("beep_gap_s")
    if gap_raw is not None and gap_raw != "":
        beep_gap_s = float(gap_raw)
    elif cues_enabled and cues.get("interval_s") is not None:
        beep_gap_s = float(cues.get("interval_s", 0.5))
    else:
        beep_gap_s = 0.5
    if not math.isfinite(beep_gap_s) or beep_gap_s < 0.0:
        raise ValueError(f"beep_gap_s must be finite and >= 0 (got {gap_raw!r})")

    vc_raw = tt.get("voice_cue")
    if vc_raw is None:
        vc_raw = block_cfg.get("voice_cue")
    voice_cue = str(vc_raw).strip() if vc_raw is not None else ""

    gf_raw = tt.get("grade_feedback")
    if gf_raw is None:
        gf_raw = block_cfg.get("grade_feedback")
    grade_feedback = bool(gf_raw) if gf_raw is not None else False

    return beeps, beep_gap_s, voice_cue, grade_feedback


def generate_block_trials(
    block_cfg: dict,
    trial_types: list[dict] | dict[str, dict],
    defaults: dict,
    rng: np.random.Generator,
    cues: dict | None = None,
) -> list[dict]:
    """Generate concrete trial dicts for a single block."""
    default_order, by_id = _index_trial_types(trial_types)
    pairs = _normalize_counts(block_cfg, default_order)
    for tid, _ in pairs:
        if tid not in by_id:
            raise ValueError(f"block {block_cfg.get('name', '')!r}: unknown trial type {tid!r}")

    order_mode = block_cfg.get("order_mode", "predictable_blocked")
    delay_mode = block_cfg.get("delay_mode", "none")
    seq = _order_sequence(pairs, order_mode, rng)

    block_name = str(block_cfg.get("name", "")).strip()
    condition = str(block_cfg.get("condition", "")).strip()

    trials: list[dict] = []
    for tid in seq:
        tt = by_id[tid]
        axis_raw = tt["axis"]
        if axis_raw not in AXES:
            raise ValueError(f"trial type {tid!r}: invalid axis {axis_raw!r}")
        axis_name = AXIS_NAMES[AXES[axis_raw]]
        delay_s = _sample_delay(block_cfg, rng)

        trial: dict = {
            "axis": axis_name,
            "distance_mm": round(float(tt["distance_mm"]), 3),
            "random_s": delay_s,
        }
        for field in _OVERRIDE_FIELDS:
            val = tt.get(field)
            if val is not None and val != "":
                fval = float(val)
                if field not in defaults or float(defaults[field]) != fval:
                    trial[field] = round(fval, 4)

        if block_name:
            trial["block"] = block_name
        if condition:
            trial["condition"] = condition
        if tt.get("label"):
            trial["label"] = str(tt["label"])
        if tt.get("trial_kind"):
            trial["trial_kind"] = str(tt["trial_kind"])
        if tt.get("duration_s") is not None:
            trial["duration_s"] = round(float(tt["duration_s"]), 3)
        trial["trial_type"] = str(tt["id"])
        trial["delay_mode"] = delay_mode

        beeps, beep_gap_s, voice_cue, grade_feedback = _resolve_trial_audio_fields(tt, block_cfg, cues)
        if beeps > 0:
            trial["beeps"] = beeps
            trial["beep_gap_s"] = round(beep_gap_s, 3)
        if voice_cue:
            trial["voice_cue"] = voice_cue
        if grade_feedback:
            trial["grade_feedback"] = True

        trials.append(trial)
    return trials


def _clean_defaults(defaults: dict) -> dict:
    """Return a clean float-valued protocol defaults dict."""
    out = dict(DEFAULT_DEFAULTS)
    for k, v in (defaults or {}).items():
        if v is not None and v != "":
            out[k] = float(v)
    return out


def build_protocol_spec(
    name: str,
    description: str,
    defaults: dict,
    trial_types: list[dict],
    blocks: list[dict],
    seed: int = 0,
    cues: dict | None = None,
) -> dict:
    """Construct a complete, editable protocol JSON spec from builder settings."""
    clean_defs = _clean_defaults(defaults)
    seed_int = int(seed)
    rng = np.random.default_rng(seed_int)

    all_trials: list[dict] = []
    for blk in blocks:
        all_trials.extend(generate_block_trials(blk, trial_types, clean_defs, rng, cues=cues))

    spec: dict = {
        "name": str(name).strip() or "experiment",
        "description": str(description or "").strip(),
        "defaults": clean_defs,
    }
    if cues is not None:
        spec["cues"] = copy.deepcopy(cues)
    if any(t.get("grade_feedback") for t in all_trials):
        spec["grade_feedback"] = True
    spec["builder"] = {
        "version": 1,
        "seed": seed_int,
        "trial_types": copy.deepcopy(trial_types),
        "blocks": copy.deepcopy(blocks),
    }
    spec["trials"] = all_trials
    return spec


def build_per_block_specs(
    name: str,
    description: str,
    defaults: dict,
    trial_types: list[dict],
    blocks: list[dict],
    seed: int = 0,
    cues: dict | None = None,
) -> list[tuple[str, dict]]:
    """Build one standalone protocol spec per non-empty block, preserving the combined RNG stream."""
    clean_defs = _clean_defaults(defaults)
    seed_int = int(seed)
    rng = np.random.default_rng(seed_int)
    base_name = sanitize_filename(name, fallback="experiment")

    results: list[tuple[str, dict]] = []
    for idx, blk in enumerate(blocks, 1):
        blk_trials = generate_block_trials(blk, trial_types, clean_defs, rng, cues=cues)
        if not blk_trials:
            continue
        blk_name = str(blk.get("name") or f"block{idx}").strip()
        blk_cond = str(blk.get("condition") or "").strip()
        safe_blk = sanitize_filename(blk_name, fallback=f"block{idx}")
        stem = f"{base_name}_block{idx}_{safe_blk}"
        blk_desc = f"{description.strip()} — Block {idx}: {blk_name}" if description.strip() else f"Block {idx}: {blk_name}"
        if blk_cond:
            blk_desc += f" ({blk_cond})"

        spec: dict = {
            "name": stem,
            "description": blk_desc,
            "defaults": copy.deepcopy(clean_defs),
        }
        if cues is not None:
            spec["cues"] = copy.deepcopy(cues)
        if any(t.get("grade_feedback") for t in blk_trials):
            spec["grade_feedback"] = True
        spec["builder"] = {
            "version": 1,
            "seed": seed_int,
            "block_index": idx,
            "trial_types": copy.deepcopy(trial_types),
            "blocks": [copy.deepcopy(blk)],
        }
        spec["trials"] = blk_trials
        results.append((f"{stem}.json", spec))
    return results


def save_protocol(spec: dict, path: str | Path) -> Path:
    """Validate and write a protocol spec to disk, verifying round-trip load()."""
    out = Path(path)
    validate_spec(spec, fallback_name=out.stem)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(spec, indent=2) + "\n", encoding="utf-8")
    load(out)
    return out


def _infer_order_mode(seq: list[str], counts: dict[str, int]) -> str:
    """Infer the closest order_mode for a sequence of trial type IDs."""
    if len(seq) <= 1 or len(counts) <= 1:
        return "predictable_blocked"
    # Check predictable_blocked: number of runs equals number of distinct types
    runs = 1 + sum(1 for a, b in zip(seq, seq[1:]) if a != b)
    if runs == len(counts):
        return "predictable_blocked"
    # Check alternating: matches round-robin of first-appearance order
    first_order = list(counts.keys())
    rem = [[tid, counts[tid]] for tid in first_order]
    alt: list[str] = []
    while any(c > 0 for _, c in rem):
        for entry in rem:
            if entry[1] > 0:
                alt.append(entry[0])
                entry[1] -= 1
    if seq == alt:
        return "alternating"
    return "unpredictable_random"


def infer_builder_config(spec: dict) -> dict:
    """Extract or infer a builder configuration dict from any valid protocol spec."""
    name = str(spec.get("name") or "experiment")
    description = str(spec.get("description") or "")
    defaults = _clean_defaults(spec.get("defaults", {}))
    cues = copy.deepcopy(spec.get("cues")) if isinstance(spec.get("cues"), dict) else None

    builder = spec.get("builder")
    if isinstance(builder, dict) and isinstance(builder.get("trial_types"), list) and isinstance(builder.get("blocks"), list):
        return {
            "name": name,
            "description": description,
            "seed": int(builder.get("seed", 0)),
            "defaults": defaults,
            "cues": cues,
            "trial_types": copy.deepcopy(builder["trial_types"]),
            "blocks": copy.deepcopy(builder["blocks"]),
            "inferred": False,
        }

    # Infer templates and blocks from hand-edited trials
    raw_trials = spec.get("trials", [])
    type_key_to_id: dict[tuple, str] = {}
    trial_types: list[dict] = []
    used_ids: set[str] = set()

    grouped_blocks: list[dict] = []

    def _make_type_id(axis_name: str, dist: float, speed: float) -> str:
        sign = "pos" if dist > 0 else ("neg" if dist < 0 else "zero")
        base = f"{axis_name}_{sign}_{abs(dist):g}mm"
        if base in used_ids:
            base = f"{base}_{speed:g}"
        cand = base
        n = 2
        while cand in used_ids:
            cand = f"{base}_{n}"
            n += 1
        used_ids.add(cand)
        return cand

    def _make_label(axis_name: str, dist: float) -> str:
        if dist == 0:
            return "Catch Trial (0 mm)"
        if axis_name == "surge":
            direction = "Anterior Surge" if dist > 0 else "Posterior Surge"
        else:
            direction = "Sway Right" if dist > 0 else "Sway Left"
        return f"{direction} ({dist:+g} mm)"

    for t in raw_trials:
        merged = {**defaults, **t}
        axis_name = AXIS_NAMES[AXES[merged["axis"]]]
        dist = round(float(merged["distance_mm"]), 3)
        speed = round(float(merged["peak_speed_mm_s"]), 3)
        delay = round(float(merged.get("random_s", 0.0)), 3)
        label_override = str(t.get("label") or "").strip()

        key = (axis_name, dist, speed, label_override)
        if key not in type_key_to_id:
            tid = str(t.get("trial_type") or "").strip()
            if not tid or tid in used_ids:
                tid = _make_type_id(axis_name, dist, speed)
            else:
                used_ids.add(tid)
            type_key_to_id[key] = tid
            trial_types.append({
                "id": tid,
                "label": label_override or _make_label(axis_name, dist),
                "axis": axis_name,
                "distance_mm": dist,
                "peak_speed_mm_s": speed,
            })
        tid = type_key_to_id[key]

        blk_name = str(t.get("block") or "Block 1").strip()
        blk_cond = str(t.get("condition") or "").strip()
        if not grouped_blocks or grouped_blocks[-1]["name"] != blk_name:
            grouped_blocks.append({
                "name": blk_name,
                "condition": blk_cond,
                "seq": [],
                "delays": [],
                "delay_modes": [],
                "beeps": [],
                "beep_gaps": [],
                "voice_cues": [],
                "grade_flags": [],
            })
        gb_cur = grouped_blocks[-1]
        gb_cur["seq"].append(tid)
        gb_cur["delays"].append(delay)
        if t.get("delay_mode") in DELAY_MODES:
            gb_cur["delay_modes"].append(str(t["delay_mode"]))
        if t.get("beeps") is not None:
            gb_cur["beeps"].append(int(t["beeps"]))
        if t.get("beep_gap_s") is not None:
            gb_cur["beep_gaps"].append(float(t["beep_gap_s"]))
        if t.get("voice_cue"):
            gb_cur["voice_cues"].append(str(t["voice_cue"]).strip())
        if t.get("grade_feedback") is not None:
            gb_cur["grade_flags"].append(bool(t["grade_feedback"]))

    blocks: list[dict] = []
    for gb in grouped_blocks:
        counts: dict[str, int] = {}
        for tid in gb["seq"]:
            counts[tid] = counts.get(tid, 0) + 1
        delays = gb["delays"]
        lo, hi = (min(delays), max(delays)) if delays else (0.0, 0.0)
        explicit_modes = set(gb["delay_modes"])
        if len(explicit_modes) == 1:
            dm_exp = next(iter(explicit_modes))
        else:
            dm_exp = ""

        blk_dict: dict = {
            "name": gb["name"],
            "condition": gb["condition"],
            "order_mode": _infer_order_mode(gb["seq"], counts),
            "counts": counts,
        }
        if dm_exp == "random_normal":
            hi_norm = hi if hi > lo else round(lo + 1.0, 2)
            blk_dict["delay_mode"] = "random_normal"
            blk_dict["delay_s"] = round(lo, 3)
            blk_dict["delay_min_s"] = round(lo, 2)
            blk_dict["delay_max_s"] = round(hi_norm, 2)
            blk_dict["delay_mean_s"] = round(float(np.mean(delays)), 2) if delays else round(0.5 * (lo + hi_norm), 2)
            blk_dict["delay_sd_s"] = round(max(0.1, float(np.std(delays))), 2) if len(delays) > 1 else 0.75
        elif dm_exp == "random_exponential":
            hi_exp = hi if hi > lo else round(lo + 3.5, 2)
            blk_dict["delay_mode"] = "random_exponential"
            blk_dict["delay_s"] = round(lo, 3)
            blk_dict["delay_min_s"] = round(lo, 2)
            blk_dict["delay_max_s"] = round(hi_exp, 2)
            mid_exp = 0.5 * (lo + hi_exp)
            raw_med = float(np.median(delays)) if delays else (lo + 0.3 * (hi_exp - lo))
            med_est = min(mid_exp - 0.05 * (hi_exp - lo), max(lo + 0.05 * (hi_exp - lo), raw_med))
            lam_est = truncated_exp_lambda_from_median(med_est, lo, hi_exp)
            blk_dict["delay_lambda"] = round(lam_est, 6)
            blk_dict["delay_median_s"] = round(truncated_exp_median(lo, hi_exp, lam_est), 4)
        elif hi == 0.0:
            blk_dict["delay_mode"] = "none"
            blk_dict["delay_s"] = 0.5
            blk_dict["delay_min_s"] = 0.5
            blk_dict["delay_max_s"] = 4.0
        elif math.isclose(lo, hi, abs_tol=1e-6):
            blk_dict["delay_mode"] = "fixed"
            blk_dict["delay_s"] = round(lo, 3)
            blk_dict["delay_min_s"] = 0.5
            blk_dict["delay_max_s"] = 4.0
        else:
            blk_dict["delay_mode"] = "random_uniform"
            blk_dict["delay_s"] = round(lo, 3)
            blk_dict["delay_min_s"] = round(lo, 2)
            blk_dict["delay_max_s"] = round(hi, 2)

        if gb["beeps"]:
            blk_dict["beeps"] = min(2, max(0, gb["beeps"][0]))
        if gb["beep_gaps"]:
            blk_dict["beep_gap_s"] = round(gb["beep_gaps"][0], 3)
        if gb["voice_cues"]:
            blk_dict["voice_cue"] = gb["voice_cues"][0]
        if gb["grade_flags"]:
            blk_dict["grade_feedback"] = any(gb["grade_flags"])
        elif spec.get("grade_feedback"):
            blk_dict["grade_feedback"] = True

        blocks.append(blk_dict)

    return {
        "name": name,
        "description": description,
        "seed": 0,
        "defaults": defaults,
        "cues": cues,
        "trial_types": trial_types,
        "blocks": blocks,
        "inferred": True,
    }


def preset_predictability_2x2(seed: int = 0) -> dict:
    """2x2 Predictability (Direction x Timing) balance perturbation preset.

    Inspired by Michael Messier's balance study: 60 mm AP surges at 200 mm/s,
    comparing blocked vs. pseudo-randomized direction and fixed 0.5 s vs.
    random uniform 0.5-4.0 s pre-perturbation delays across 4 blocks
    (PD-PT, PD-UT, UD-PT, UD-UT).
    """
    return {
        "name": "predictability_2x2",
        "description": (
            "2x2 Predictability balance perturbation study (PD-PT, PD-UT, UD-PT, UD-UT): "
            "+/-60 mm AP surges at 200 mm/s peak, fixed 0.5 s vs. random 0.5-4.0 s delays, "
            "blocked vs. pseudo-randomized direction order."
        ),
        "seed": int(seed),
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
            "white_noise": True,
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
        ],
        "blocks": [
            {
                "name": "PD-PT",
                "condition": "Predictable Direction / Predictable Timing",
                "order_mode": "predictable_blocked",
                "delay_mode": "fixed",
                "delay_s": 0.5,
                "delay_min_s": 0.5,
                "delay_max_s": 4.0,
                "beeps": 2,
                "beep_gap_s": 0.5,
                "voice_cue": "",
                "grade_feedback": False,
                "counts": {"surge_ant_60": 10, "surge_post_60": 10},
            },
            {
                "name": "PD-UT",
                "condition": "Predictable Direction / Unpredictable Timing",
                "order_mode": "predictable_blocked",
                "delay_mode": "random_uniform",
                "delay_s": 0.5,
                "delay_min_s": 0.5,
                "delay_max_s": 4.0,
                "beeps": 2,
                "beep_gap_s": 0.5,
                "voice_cue": "",
                "grade_feedback": False,
                "counts": {"surge_ant_60": 10, "surge_post_60": 10},
            },
            {
                "name": "UD-PT",
                "condition": "Unpredictable Direction / Predictable Timing",
                "order_mode": "unpredictable_pseudo",
                "delay_mode": "fixed",
                "delay_s": 0.5,
                "delay_min_s": 0.5,
                "delay_max_s": 4.0,
                "beeps": 2,
                "beep_gap_s": 0.5,
                "voice_cue": "",
                "grade_feedback": False,
                "counts": {"surge_ant_60": 10, "surge_post_60": 10},
            },
            {
                "name": "UD-UT",
                "condition": "Unpredictable Direction / Unpredictable Timing",
                "order_mode": "unpredictable_pseudo",
                "delay_mode": "random_uniform",
                "delay_s": 0.5,
                "delay_min_s": 0.5,
                "delay_max_s": 4.0,
                "beeps": 2,
                "beep_gap_s": 0.5,
                "voice_cue": "",
                "grade_feedback": False,
                "counts": {"surge_ant_60": 10, "surge_post_60": 10},
            },
        ],
    }


def preset_familiarization(seed: int = 0) -> dict:
    """Gentle multi-axis familiarization block for participant warm-up."""
    return {
        "name": "familiarization",
        "description": (
            "Participant familiarization: gentle +/-40 mm surge and sway perturbations "
            "at 100 mm/s peak in predictable blocked order with fixed 2.0 s delay."
        ),
        "seed": int(seed),
        "defaults": {
            "peak_speed_mm_s": 100.0,
            "thresh_seconds_cop_stable": 1.0,
            "cop_radius_mm": 30.0,
            "cop_sd_mm": 5.0,
            "max_wait_s": 6.0,
        },
        "cues": None,
        "trial_types": [
            {
                "id": "surge_ant_40",
                "label": "Anterior Surge (+40 mm)",
                "axis": "surge",
                "distance_mm": 40.0,
                "peak_speed_mm_s": 100.0,
            },
            {
                "id": "surge_post_40",
                "label": "Posterior Surge (-40 mm)",
                "axis": "surge",
                "distance_mm": -40.0,
                "peak_speed_mm_s": 100.0,
            },
            {
                "id": "sway_right_40",
                "label": "Sway Right (+40 mm)",
                "axis": "sway",
                "distance_mm": 40.0,
                "peak_speed_mm_s": 100.0,
            },
            {
                "id": "sway_left_40",
                "label": "Sway Left (-40 mm)",
                "axis": "sway",
                "distance_mm": -40.0,
                "peak_speed_mm_s": 100.0,
            },
        ],
        "blocks": [
            {
                "name": "Familiarization",
                "condition": "Blocked warm-up (AP + ML)",
                "order_mode": "predictable_blocked",
                "delay_mode": "fixed",
                "delay_s": 2.0,
                "delay_min_s": 0.5,
                "delay_max_s": 4.0,
                "counts": {
                    "surge_ant_40": 2,
                    "surge_post_40": 2,
                    "sway_right_40": 2,
                    "sway_left_40": 2,
                },
            }
        ],
    }


def preset_quick_pilot(seed: int = 0) -> dict:
    """Short 8-trial pilot protocol for quick hardware or emulator verification."""
    return {
        "name": "quick_pilot",
        "description": (
            "Quick 8-trial pilot: 4 Anterior (+50 mm) and 4 Posterior (-50 mm) surges "
            "at 150 mm/s peak, pseudo-randomized with 1.0-3.0 s random delays."
        ),
        "seed": int(seed),
        "defaults": {
            "peak_speed_mm_s": 150.0,
            "thresh_seconds_cop_stable": 1.0,
            "cop_radius_mm": 30.0,
            "cop_sd_mm": 5.0,
            "max_wait_s": 6.0,
        },
        "cues": None,
        "trial_types": [
            {
                "id": "surge_ant_50",
                "label": "Anterior Surge (+50 mm)",
                "axis": "surge",
                "distance_mm": 50.0,
                "peak_speed_mm_s": 150.0,
            },
            {
                "id": "surge_post_50",
                "label": "Posterior Surge (-50 mm)",
                "axis": "surge",
                "distance_mm": -50.0,
                "peak_speed_mm_s": 150.0,
            },
        ],
        "blocks": [
            {
                "name": "Pilot",
                "condition": "Pseudo-random AP surges",
                "order_mode": "unpredictable_pseudo",
                "delay_mode": "random_uniform",
                "delay_s": 1.0,
                "delay_min_s": 1.0,
                "delay_max_s": 3.0,
                "counts": {"surge_ant_50": 4, "surge_post_50": 4},
            }
        ],
    }


def preset_demo_surge(seed: int = 0) -> dict:
    """Starter preset mirroring demo_surge.json (3 alternating +/-50 mm pairs at 100 mm/s)."""
    return {
        "name": "demo_surge",
        "description": (
            "3 pairs of +/-50 mm surges at 100 mm/s peak, alternating forward and back "
            "with 2.0-4.0 s jittered wait at home."
        ),
        "seed": int(seed),
        "defaults": {
            "peak_speed_mm_s": 100.0,
            "thresh_seconds_cop_stable": 1.0,
            "cop_radius_mm": 30.0,
            "cop_sd_mm": 5.0,
            "max_wait_s": 6.0,
        },
        "cues": None,
        "trial_types": [
            {
                "id": "surge_ant_50",
                "label": "Anterior Surge (+50 mm)",
                "axis": "surge",
                "distance_mm": 50.0,
                "peak_speed_mm_s": 100.0,
            },
            {
                "id": "surge_post_50",
                "label": "Posterior Surge (-50 mm)",
                "axis": "surge",
                "distance_mm": -50.0,
                "peak_speed_mm_s": 100.0,
            },
        ],
        "blocks": [
            {
                "name": "Demo Surge",
                "condition": "Alternating +/-50 mm surges",
                "order_mode": "alternating",
                "delay_mode": "random_uniform",
                "delay_s": 2.0,
                "delay_min_s": 2.0,
                "delay_max_s": 4.0,
                "counts": {"surge_ant_50": 3, "surge_post_50": 3},
            }
        ],
    }


PRESETS = {
    "2x2 Predictability (PD-PT / PD-UT / UD-PT / UD-UT)": preset_predictability_2x2,
    "Familiarization": preset_familiarization,
    "Quick Pilot (8 trials)": preset_quick_pilot,
    "Demo Surge": preset_demo_surge,
}


def demo(n_pairs=3, distance_mm=50.0, peak_speed_mm_s=100.0, seed=0):
    """A few surges forward and back, each returning home, with a jittered wait at home."""
    rng = np.random.default_rng(seed)
    trials = []
    for _ in range(n_pairs):
        for sign in (1, -1):
            trials.append({"axis": "surge", "distance_mm": sign * distance_mm,
                           "random_s": round(float(rng.uniform(2.0, 4.0)), 2)})
    return {
        "name": "demo_surge",
        "description": f"{n_pairs} pairs of +/-{distance_mm:g} mm surges at {peak_speed_mm_s:g} mm/s peak, "
                       "each followed by a return to home. max_wait_s returns after 6 s even if "
                       "the CoP never settles (uncalibrated plates, nobody standing).",
        "defaults": {"peak_speed_mm_s": peak_speed_mm_s, "thresh_seconds_cop_stable": 1.0,
                     "cop_radius_mm": 30.0, "cop_sd_mm": 5.0, "max_wait_s": 6.0},
        "trials": trials,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("demo", help="write the demo surge protocol")
    p.add_argument("--out", default="experiments/demo_surge.json")
    p.add_argument("--pairs", type=int, default=3)
    p.add_argument("--distance", type=float, default=50.0, help="mm")
    p.add_argument("--speed", type=float, default=100.0, help="peak mm/s")
    p = sub.add_parser("show", help="validate a protocol and print its trial table")
    p.add_argument("protocol")
    p = sub.add_parser("csv", help="write a protocol as a trial CSV (load_trials.m, hexapod-expt-emulator)")
    p.add_argument("protocol")
    p.add_argument("--out", required=True)
    p = sub.add_parser("dir", help="print the default user protocol folder (<Documents>/hexapod)")
    p.add_argument("--create", action="store_true", help="create the directory if it does not exist")
    args = parser.parse_args()

    if args.cmd == "dir":
        print(default_protocol_dir(create=args.create))
    elif args.cmd == "demo":
        spec = demo(args.pairs, args.distance, args.speed)
        save_protocol(spec, args.out)
        name, trials = load(args.out)
        print(f"Wrote {args.out}: {len(trials)} trials")
    elif args.cmd == "show":
        name, trials = load(args.protocol)
        print(f"{name}: {len(trials)} trials, checksum {command.table_sum(trials):.6g}")
        print("  #  " + "  ".join(f"{c:>12}" for c in COLUMNS))
        for k, t in enumerate(trials, 1):
            print(f"{k:3d}  " + "  ".join(f"{t[c]:12g}" for c in COLUMNS))
    else:
        name, trials = load(args.protocol)
        with open(args.out, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=["trial"] + COLUMNS)
            w.writeheader()
            for k, t in enumerate(trials, 1):
                w.writerow({"trial": k, **{c: f"{t[c]:g}" for c in COLUMNS}})
        print(f"Wrote {args.out}: {len(trials)} trials")


if __name__ == "__main__":
    main()
