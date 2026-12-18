"""Persistent experiment GUI state (`<Documents>/hexapod/expt_gui_state.json`).

Stores the researcher's last-used protocol, runtime option toggles, and live Scope /
Accelerometer Scope settings (open/closed state, selected channels, trace colors, and
Y-axis range) so every interactive launch restores the exact dashboard configuration.
"""
from __future__ import annotations

import copy
import json
import math
import os
from pathlib import Path
import threading
from typing import Any

from uofc_hexa.expt import protocol

# ±2 g ADXL354CZ datasheet nominal sensitivity (400 mV/g = 0.400 V/g)
ADXL354_DEFAULT_V_PER_G = 0.400

GUI_STATE_FILENAME = "expt_gui_state.json"
BUILDER_STATE_FILENAME = "expt_builder_state.json"

DEFAULT_BUILDER_STATE: dict[str, Any] = {
    "protocol_path": "",
    "preset": "predictability_2x2",
    "home_xyz_mm": [0.0, 0.0, 0.0],
    "return_mode": "return_always",
    "stationkeep": {
        "margin_mm": 25.0,
        "center_bias": 0.0,
        "max_consecutive_dir": 3,
        "feedback_window_s": 0.0,
    },
    "defaults": {
        "peak_speed_mm_s": 150.0,
        "thresh_seconds_cop_stable": 1.0,
        "cop_radius_mm": 30.0,
        "cop_sd_mm": 5.0,
        "max_wait_s": 6.0,
    },
    "cues": {
        "enabled": False,
        "beeps": 2,
        "interval_s": 0.5,
        "white_noise": True,
    },
    "seed": 0,
    "subject": {
        "leg_length_cm": 90.0,
        "body_mass_kg": 75.0,
    },
    "view": {
        "show_reach": True,
        "show_kite": True,
        "show_walk": True,
        "camera_preset": "3d",
    },
}

DEFAULT_GUI_STATE: dict[str, Any] = {
    "protocol_path": "",
    "options": {
        "start_delay_s": 5.0,
        "wake_motion": True,
        "pause_between_blocks": False,
        "hold_delsys_on_pause": True,
        "audio_cues": None,
        "grade_feedback": None,
        "compensate_forces": True,
    },
    "scope": {
        "open": False,
        "channels": ["sg:ao1", "sg:ao2", "", ""],
        "colors": ["#38bdf8", "#f59e0b", "#22c55e", "#e879f9"],
        "ylim_mode": "-5.2,5.2",
        "ymin": -5.2,
        "ymax": 5.2,
    },
    "accel_scope": {
        "open": False,
        "colors": ["#38bdf8", "#22c55e", "#f59e0b"],
        "ylim_mode": "-0.5,0.5",
        "ymin": -0.5,
        "ymax": 0.5,
    },
    "chart_ylims": {},
}

_IO_LOCK = threading.Lock()


def _sanitize_json_value(val: Any) -> Any:
    """Recursively convert values into strict RFC-8259 JSON-safe primitives."""
    if val is None or isinstance(val, (bool, int, str)):
        return val
    if isinstance(val, float):
        return val if math.isfinite(val) else None
    if isinstance(val, Path):
        return str(val)
    if isinstance(val, dict):
        return {str(k): _sanitize_json_value(v) for k, v in val.items()}
    if isinstance(val, (list, tuple)):
        return [_sanitize_json_value(v) for v in val]
    return val


def deep_merge(base: dict[str, Any], patch: dict[str, Any] | None) -> dict[str, Any]:
    """Return a deep copy of `base` with `patch` recursively merged on top.

    Nested dicts merge key-by-key; lists and scalars replace wholesale. If a key in
    `base` holds a dict and `patch` supplies a non-dict (e.g. from a corrupt file),
    the dict section in `base` is preserved so callers never crash on `.get()`.
    """
    out = copy.deepcopy(base)
    if not isinstance(patch, dict):
        return out
    for key, val in patch.items():
        if key in out and isinstance(out[key], dict):
            if isinstance(val, dict):
                out[key] = deep_merge(out[key], val)
            # Ignore non-dict overrides of structured dict sections
        else:
            out[key] = copy.deepcopy(_sanitize_json_value(val))
    return out


def default_gui_state_path(create: bool = False) -> Path:
    """Return `<Documents>/hexapod/expt_gui_state.json`, creating the folder if requested."""
    return protocol.default_protocol_dir(create=create) / GUI_STATE_FILENAME


def load_gui_state(path: str | Path | None = None) -> dict[str, Any]:
    """Safely load GUI state JSON and deep-merge into `DEFAULT_GUI_STATE`.

    Returns a fresh copy of `DEFAULT_GUI_STATE` if the file is missing, unreadable,
    corrupt, or does not contain a JSON object.
    """
    p = Path(path) if path is not None else default_gui_state_path(create=False)
    if not p.is_file():
        return copy.deepcopy(DEFAULT_GUI_STATE)
    try:
        raw = json.loads(p.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError, ValueError):
        return copy.deepcopy(DEFAULT_GUI_STATE)
    if not isinstance(raw, dict):
        return copy.deepcopy(DEFAULT_GUI_STATE)
    return deep_merge(DEFAULT_GUI_STATE, raw)


def save_gui_state(patch: dict[str, Any], path: str | Path | None = None) -> dict[str, Any]:
    """Deep-merge `patch` into existing GUI state on disk and atomically write UTF-8 JSON.

    Uses a sibling `.tmp` file + `os.replace` so concurrent readers never observe partial
    writes. Returns the full saved state dict.
    """
    p = Path(path) if path is not None else default_gui_state_path(create=True)
    with _IO_LOCK:
        current = load_gui_state(p)
        merged = deep_merge(current, patch if isinstance(patch, dict) else {})
        clean = _sanitize_json_value(merged)
        p.parent.mkdir(parents=True, exist_ok=True)
        tmp = p.with_name(f"{p.name}.tmp")
        payload = json.dumps(clean, indent=2, allow_nan=False) + "\n"
        try:
            tmp.write_text(payload, encoding="utf-8")
            os.replace(tmp, p)
        except Exception:
            try:
                if tmp.exists():
                    tmp.unlink()
            except OSError:
                pass
            raise
        return copy.deepcopy(clean)


def default_builder_state_path(create: bool = False) -> Path:
    """Return `<Documents>/hexapod/expt_builder_state.json`, creating the folder if requested."""
    return protocol.default_protocol_dir(create=create) / BUILDER_STATE_FILENAME


def load_builder_state(path: str | Path | None = None) -> dict[str, Any]:
    """Safely load Experiment Builder state JSON and deep-merge into `DEFAULT_BUILDER_STATE`."""
    p = Path(path) if path is not None else default_builder_state_path(create=False)
    if not p.is_file():
        return copy.deepcopy(DEFAULT_BUILDER_STATE)
    try:
        raw = json.loads(p.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError, ValueError):
        return copy.deepcopy(DEFAULT_BUILDER_STATE)
    if not isinstance(raw, dict):
        return copy.deepcopy(DEFAULT_BUILDER_STATE)
    return deep_merge(DEFAULT_BUILDER_STATE, raw)


def save_builder_state(patch: dict[str, Any], path: str | Path | None = None) -> dict[str, Any]:
    """Deep-merge `patch` into existing Experiment Builder state on disk and atomically write JSON."""
    p = Path(path) if path is not None else default_builder_state_path(create=True)
    with _IO_LOCK:
        current = load_builder_state(p)
        merged = deep_merge(current, patch if isinstance(patch, dict) else {})
        clean = _sanitize_json_value(merged)
        p.parent.mkdir(parents=True, exist_ok=True)
        tmp = p.with_name(f"{p.name}.tmp")
        payload = json.dumps(clean, indent=2, allow_nan=False) + "\n"
        try:
            tmp.write_text(payload, encoding="utf-8")
            os.replace(tmp, p)
        except Exception:
            try:
                if tmp.exists():
                    tmp.unlink()
            except OSError:
                pass
            raise
        return copy.deepcopy(clean)
