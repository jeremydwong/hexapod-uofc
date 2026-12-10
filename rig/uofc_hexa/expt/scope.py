"""Lightweight circular-buffer Scope registry for live plotting of Speedgoat & Python signals.

Designed for zero overhead when unused and minimal memory/CPU when active:
  - Speedgoat signals (`sg:<field>`) are sliced on-demand straight from the existing 1 kHz
    receiver ring buffer — no duplicate caching of unselected channels.
  - Custom Python intermediate variables (`py:<name>`) live in small, preallocated circular
    buffers (`ScopeBuffer`) tracked by a monotonic write pointer. Only variables explicitly
    pushed via `scope.push(name, t, value)` consume memory.

Quick usage anywhere in Python:
    from uofc_hexa.expt.scope import ScopeRegistry
    scope = ScopeRegistry()
    scope.register("inertial_fy_N", unit="N", label="Inertial Fy correction")
    ...
    scope.push("inertial_fy_N", t_s, val)
"""
from __future__ import annotations

import math
import threading
from typing import Any

import numpy as np

from uofc_hexa.expt import packet

MAX_ACTIVE_CHANNELS = 4
DEFAULT_CAPACITY = 4000  # ~20 s at 200 Hz, or 4 s at 1 kHz; ~64 KB per registered custom channel

_COL = {f: i for i, f in enumerate(packet.FIELDS)}

_PLATE_AI_LABELS = [
    ("ai1", "AI 1 — Right Fx", "V"),
    ("ai2", "AI 2 — Right Fy", "V"),
    ("ai3", "AI 3 — Right Fz", "V"),
    ("ai4", "AI 4 — Right Mx", "V"),
    ("ai5", "AI 5 — Right My", "V"),
    ("ai6", "AI 6 — Right Mz", "V"),
    ("ai7", "AI 7 — Left Fx", "V"),
    ("ai8", "AI 8 — Left Fy", "V"),
    ("ai9", "AI 9 — Left Fz", "V"),
    ("ai10", "AI 10 — Left Mx", "V"),
    ("ai11", "AI 11 — Left My", "V"),
    ("ai12", "AI 12 — Left Mz", "V"),
]

_SPEEDGOAT_CATALOG: list[dict[str, str]] = [
    # Speedgoat DAC / TTL outputs (primary use: Delsys trigger verification)
    {"id": "sg:ao1", "group": "Speedgoat Outputs (DAC / TTL)", "label": "DAC 1 (ao1) — Delsys Trigger Gate", "unit": "V"},
    {"id": "sg:ao2", "group": "Speedgoat Outputs (DAC / TTL)", "label": "DAC 2 (ao2) — Per-Trial Onset Pulse", "unit": "V"},
    # Aux / Accelerometer raw analog inputs (IO324 AI 13..16)
    {"id": "sg:ai13", "group": "Aux / Accel Analog Inputs", "label": "AI 13 (raw) — Aux 1 / Accel X", "unit": "V"},
    {"id": "sg:ai14", "group": "Aux / Accel Analog Inputs", "label": "AI 14 (raw) — Aux 2 / Accel Y", "unit": "V"},
    {"id": "sg:ai15", "group": "Aux / Accel Analog Inputs", "label": "AI 15 (raw) — Aux 3 / Accel Z", "unit": "V"},
    {"id": "sg:ai16", "group": "Aux / Accel Analog Inputs", "label": "AI 16 (raw) — Aux 4", "unit": "V"},
    # Force plate analog inputs (zeroed)
    *[
        {"id": f"sg:{key}", "group": "Force Plate Analog Inputs", "label": lbl, "unit": unit}
        for key, lbl, unit in _PLATE_AI_LABELS
    ],
    # Speedgoat state / setpoint / CoP
    {"id": "sg:sp_surge", "group": "Speedgoat State & Setpoint", "label": "Setpoint Surge", "unit": "mm"},
    {"id": "sg:sp_sway", "group": "Speedgoat State & Setpoint", "label": "Setpoint Sway", "unit": "mm"},
    {"id": "sg:sp_heave", "group": "Speedgoat State & Setpoint", "label": "Setpoint Heave", "unit": "mm"},
    {"id": "sg:cop_x", "group": "Speedgoat State & Setpoint", "label": "Speedgoat CoP X", "unit": "mm"},
    {"id": "sg:cop_y", "group": "Speedgoat State & Setpoint", "label": "Speedgoat CoP Y", "unit": "mm"},
    {"id": "sg:cop_sd", "group": "Speedgoat State & Setpoint", "label": "Speedgoat CoP SD", "unit": "mm"},
    {"id": "sg:fz_total", "group": "Speedgoat State & Setpoint", "label": "Speedgoat Fz Total", "unit": "N"},
    {"id": "sg:state", "group": "Speedgoat State & Setpoint", "label": "FSM State Code", "unit": ""},
    {"id": "sg:trial", "group": "Speedgoat State & Setpoint", "label": "Trial Number", "unit": ""},
    {"id": "sg:events", "group": "Speedgoat State & Setpoint", "label": "Events Bitmask", "unit": ""},
    {"id": "sg:t_state", "group": "Speedgoat State & Setpoint", "label": "Time in State", "unit": "s"},
    {"id": "sg:stable_s", "group": "Speedgoat State & Setpoint", "label": "CoP Stable Time", "unit": "s"},
]
_SPEEDGOAT_META = {entry["id"]: entry for entry in _SPEEDGOAT_CATALOG}


def _clean_list(arr: np.ndarray, ndigits: int = 4) -> list[float | None]:
    a = np.asarray(arr, dtype=float)
    if a.size == 0:
        return []
    finite = np.isfinite(a)
    if finite.all():
        return np.round(a, ndigits).tolist()
    rounded = np.round(np.where(finite, a, 0.0), ndigits).tolist()
    return [v if ok else None for v, ok in zip(rounded, finite.tolist())]


def _summary_stats(vals: np.ndarray) -> tuple[float | None, float | None, float | None]:
    finite = vals[np.isfinite(vals)]
    if finite.size == 0:
        return None, None, None
    return (
        round(float(finite[-1]), 4),
        round(float(np.min(finite)), 4),
        round(float(np.max(finite)), 4),
    )


class ScopeBuffer:
    """Fixed-capacity circular buffer holding `(t, v)` float64 pairs with a monotonic pointer."""

    __slots__ = ("name", "unit", "label", "capacity", "_t", "_v", "_written", "_lock")

    def __init__(self, name: str, *, unit: str = "", label: str = "", capacity: int = DEFAULT_CAPACITY):
        self.name = str(name)
        self.unit = str(unit)
        self.label = str(label or name)
        self.capacity = max(16, int(capacity))
        self._t = np.zeros(self.capacity, dtype=np.float64)
        self._v = np.zeros(self.capacity, dtype=np.float64)
        self._written = 0
        self._lock = threading.Lock()

    @property
    def count(self) -> int:
        return min(self._written, self.capacity)

    @property
    def written(self) -> int:
        return self._written

    def push(self, t: float, value: float) -> None:
        tf = float(t)
        vf = float(value)
        with self._lock:
            idx = self._written % self.capacity
            self._t[idx] = tf
            self._v[idx] = vf
            self._written += 1

    def clear(self) -> None:
        with self._lock:
            self._written = 0

    def snapshot(self) -> tuple[np.ndarray, np.ndarray]:
        """Return chronological `(t, v)` arrays of all currently stored samples."""
        with self._lock:
            n = self._written
            cap = self.capacity
            if n == 0:
                return np.empty(0, dtype=np.float64), np.empty(0, dtype=np.float64)
            if n <= cap:
                return self._t[:n].copy(), self._v[:n].copy()
            idx = n % cap
            t = np.concatenate((self._t[idx:], self._t[:idx]))
            v = np.concatenate((self._v[idx:], self._v[:idx]))
            return t, v


class ScopeRegistry:
    """Thread-safe registry of lightweight custom Python circular buffers + Speedgoat signal catalog."""

    def __init__(self, default_capacity: int = DEFAULT_CAPACITY):
        self.default_capacity = max(16, int(default_capacity))
        self._lock = threading.Lock()
        self._buffers: dict[str, ScopeBuffer] = {}

    def register(
        self,
        name: str,
        *,
        unit: str = "",
        label: str = "",
        capacity: int | None = None,
    ) -> ScopeBuffer:
        """Register (or retrieve existing) circular buffer for a custom Python variable."""
        key = str(name).strip()
        if not key:
            raise ValueError("Scope channel name must be non-empty")
        with self._lock:
            buf = self._buffers.get(key)
            if buf is None:
                buf = ScopeBuffer(
                    key,
                    unit=unit,
                    label=label or key,
                    capacity=self.default_capacity if capacity is None else capacity,
                )
                self._buffers[key] = buf
            else:
                if unit and not buf.unit:
                    buf.unit = str(unit)
                if label and buf.label == buf.name:
                    buf.label = str(label)
            return buf

    def push(self, name: str, t: float, value: float, *, unit: str = "", label: str = "") -> None:
        """Append one `(t, value)` sample to a custom Python scope buffer (auto-registers if new)."""
        key = str(name).strip()
        if not key:
            return
        with self._lock:
            buf = self._buffers.get(key)
        if buf is None:
            buf = self.register(key, unit=unit, label=label)
        buf.push(t, value)

    def push_many(self, t: float, values: dict[str, float]) -> None:
        """Append a batch of `{name: value}` samples at timestamp `t`."""
        for name, val in values.items():
            self.push(name, t, val)

    def get(self, name: str) -> ScopeBuffer | None:
        with self._lock:
            return self._buffers.get(str(name))

    def clear(self, name: str | None = None) -> None:
        with self._lock:
            bufs = [self._buffers[name]] if (name is not None and name in self._buffers) else list(self._buffers.values())
        for buf in bufs:
            buf.clear()

    def catalog(self) -> list[dict[str, str]]:
        """Return grouped list of all selectable Speedgoat + Python custom scope channels."""
        out = list(_SPEEDGOAT_CATALOG)
        with self._lock:
            py_bufs = list(self._buffers.values())
        for buf in py_bufs:
            out.append({
                "id": f"py:{buf.name}",
                "group": "Python Intermediate Scope",
                "label": buf.label,
                "unit": buf.unit,
            })
        return out

    def build_frame(
        self,
        rx: Any,
        selected_ids: list[str] | tuple[str, ...],
        *,
        window_s: float = 20.0,
        max_points: int = 300,
        sg_snapshot: np.ndarray | None = None,
    ) -> dict[str, Any] | None:
        """Slice ONLY the currently selected scope channels (returns None if none selected)."""
        cleaned: list[str] = []
        seen: set[str] = set()
        for cid in selected_ids or ():
            if not isinstance(cid, str) or not cid or cid in seen:
                continue
            seen.add(cid)
            cleaned.append(cid)
            if len(cleaned) >= MAX_ACTIVE_CHANNELS:
                break
        if not cleaned:
            return None

        need_sg = any(cid.startswith("sg:") for cid in cleaned)
        d = sg_snapshot
        if need_sg and d is None and rx is not None:
            snap_fn = getattr(rx, "snapshot", None)
            if callable(snap_fn):
                d = snap_fn(int(max(window_s, 1.0) * 1000 * 1.1))

        sg_t_last: float | None = None
        ds: np.ndarray | None = None
        sg_rel_t: list[float | None] = []
        if d is not None and len(d) >= 1:
            t_col = d[:, _COL["t"]]
            if math.isfinite(float(t_col[-1])):
                sg_t_last = float(t_col[-1])
                mask = np.isfinite(t_col) & (t_col >= sg_t_last - window_s)
                if mask.any():
                    d = d[mask]
                    t_col = d[:, _COL["t"]]
            step = max(1, -(-len(d) // max(1, int(max_points))))
            ds = d[::-1][::step][::-1]
            t_ref = sg_t_last if sg_t_last is not None else 0.0
            sg_rel_t = _clean_list(ds[:, _COL["t"]] - t_ref, 3)

        traces: list[dict[str, Any]] = []
        for cid in cleaned:
            if cid.startswith("sg:"):
                field = cid[3:]
                meta = _SPEEDGOAT_META.get(cid, {"id": cid, "label": field, "unit": ""})
                col_idx = _COL.get(field)
                if ds is not None and col_idx is not None:
                    vals = ds[:, col_idx]
                    last_v, min_v, max_v = _summary_stats(vals)
                    traces.append({
                        "id": cid,
                        "label": meta["label"],
                        "unit": meta["unit"],
                        "t": sg_rel_t,
                        "v": _clean_list(vals, 4),
                        "last": last_v,
                        "min": min_v,
                        "max": max_v,
                    })
                else:
                    traces.append({
                        "id": cid,
                        "label": meta["label"],
                        "unit": meta["unit"],
                        "t": [],
                        "v": [],
                        "last": None,
                        "min": None,
                        "max": None,
                    })
            elif cid.startswith("py:"):
                py_name = cid[3:]
                buf = self.get(py_name)
                if buf is None:
                    traces.append({
                        "id": cid,
                        "label": py_name,
                        "unit": "",
                        "t": [],
                        "v": [],
                        "last": None,
                        "min": None,
                        "max": None,
                    })
                    continue
                t_arr, v_arr = buf.snapshot()
                if len(t_arr) >= 1 and math.isfinite(float(t_arr[-1])):
                    t_end = float(t_arr[-1])
                    mask = np.isfinite(t_arr) & (t_arr >= t_end - window_s)
                    if mask.any():
                        t_arr = t_arr[mask]
                        v_arr = v_arr[mask]
                    step = max(1, -(-len(t_arr) // max(1, int(max_points))))
                    t_ds = t_arr[::-1][::step][::-1]
                    v_ds = v_arr[::-1][::step][::-1]
                    last_v, min_v, max_v = _summary_stats(v_ds)
                    traces.append({
                        "id": cid,
                        "label": buf.label,
                        "unit": buf.unit,
                        "t": _clean_list(t_ds - t_end, 3),
                        "v": _clean_list(v_ds, 4),
                        "last": last_v,
                        "min": min_v,
                        "max": max_v,
                    })
                else:
                    traces.append({
                        "id": cid,
                        "label": buf.label,
                        "unit": buf.unit,
                        "t": [],
                        "v": [],
                        "last": None,
                        "min": None,
                        "max": None,
                    })

        return {
            "window_s": float(window_s),
            "traces": traces,
        }
