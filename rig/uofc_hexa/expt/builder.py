"""Cross-platform Experiment Builder GUI for UofC Hexapod balance perturbation protocols.

Lets researchers design multi-block perturbation protocols (trial templates, predictable vs.
unpredictable direction ordering, fixed vs. random pre-trial delays, optional audio cues),
inspect live kinematics / safe limits / timeline plots, and export validated JSON files to
<User Documents>/hexapod (combined or one JSON per block).

Run: uv run hexapod-expt-builder
     uv run hexapod-expt-builder my_protocol.json
     uv run hexapod-expt-builder --preset "Quick Pilot (8 trials)"
"""
from __future__ import annotations

import argparse
import base64
import copy
import inspect
import io
import json
import math
from pathlib import Path
import sys
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
import tkinter.font as tkfont

import numpy as np

from uofc_hexa.expt import command, protocol
from uofc_hexa.expt import fsm as fsm_mod
from uofc_hexa.expt.fsm import LIMITS_MM

# Spacing tokens (logical px, multiplied by the DPI scale) and text colours.
PAD_S, PAD_M, PAD_L = 4, 8, 12
HINT_FG = "#334155"   # >= 7:1 contrast on the default light background
OK_FG = "#1b5e20"
WARN_FG = "#b45309"
ERR_FG = "#b71c1c"

RETURN_MODE_LABELS = {
    "return_always": "Return Always",
    "return_stationkeep": "Return Stationkeep (No-Return Wander)",
}
RETURN_MODE_ALIASES = {
    "return_always": "return_always", "return": "return_always", "always": "return_always", "0": "return_always",
    "return_stationkeep": "return_stationkeep", "stationkeep": "return_stationkeep", "1": "return_stationkeep",
}
BLOCK_RETURN_CHOICES = {
    "default": "Protocol setting",
    "return_always": "Return Always",
    "return_stationkeep": "Stationkeep",
}
BLOCK_RETURN_FROM_LABEL = {v: k for k, v in BLOCK_RETURN_CHOICES.items()}
STATIONKEEP_DEFAULTS = {"margin_mm": 25.0, "center_bias": 0.0, "max_consecutive_dir": 3, "feedback_window_s": 0.0}

# Home location limits (mirror of expt_params.m P.home_heave_mm / P.home_xy_max_mm / P.low_home_heave_mm).
HOME_HEAVE_RANGE_MM = (-30.0, 0.0)
HOME_XY_MAX_MM = 50.0
LOW_HOME_HEAVE_MM = (-30.0, -15.0)
LIMITS_LOW_MM = {1: (-302.0, 268.0), 2: (-259.0, 259.0)}
HOME_PRESETS = {
    "Level (0, 0, 0)": (0.0, 0.0, 0.0),
    "Lowered −20 mm (more reach)": (0.0, 0.0, -20.0),
}
EST_GRADE_SPEECH_S = 1.2       # typical spoken grade ("Good, seventy-two") length
SPEECH_GUARD_S = 0.3           # speech must end this long before the next Beep 1
WORKSPACE_SAFETY_MARGIN_MM = 10.0   # Reachability default margin for return-always moves


def normalize_return_mode(value, default: str = "return_always") -> str:
    """Map any accepted return-mode spelling (string alias or 0/1) to its canonical name."""
    if value is None:
        return default
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        return "return_stationkeep" if int(value) == 1 else "return_always"
    return RETURN_MODE_ALIASES.get(str(value).strip().lower(), default)


def _normalize_limits(lim) -> dict[int, tuple[float, float]]:
    if isinstance(lim, dict):
        return {int(k): (float(v[0]), float(v[1])) for k, v in lim.items() if int(k) in (1, 2)}
    arr = np.asarray(lim, dtype=float).reshape(2, 2)
    return {1: (float(arr[0, 0]), float(arr[0, 1])), 2: (float(arr[1, 0]), float(arr[1, 1]))}


def limits_for_home(home_heave_mm: float) -> dict[int, tuple[float, float]]:
    """Speedgoat-identical single-axis limits {1: surge (lo, hi), 2: sway (lo, hi)} at this home heave.

    Uses fsm.limits_for_home when available; otherwise mirrors expt_params.m locally.
    """
    fn = getattr(fsm_mod, "limits_for_home", None)
    if callable(fn):
        try:
            return _normalize_limits(fn(float(home_heave_mm)))
        except Exception:
            pass
    z = float(home_heave_mm)
    if LOW_HOME_HEAVE_MM[0] <= z <= LOW_HOME_HEAVE_MM[1]:
        return dict(LIMITS_LOW_MM)
    return {int(k): (float(v[0]), float(v[1])) for k, v in LIMITS_MM.items()}


def in_kite(sway: float, surge: float, lim: dict[int, tuple[float, float]]) -> bool:
    """Convex kite through the single-axis limits (same test as host_rx.m in_kite)."""
    sw_lim = lim[2][1] if sway >= 0 else lim[2][0]
    su_lim = lim[1][1] if surge >= 0 else lim[1][0]
    if sw_lim == 0 or su_lim == 0:
        return False
    return abs(sway) / abs(sw_lim) + abs(surge) / abs(su_lim) <= 1.0 + 1e-9


_REACH_CACHE: list = []


def get_reachability():
    """Cached measured reachability sweep (None if unavailable)."""
    if not _REACH_CACHE:
        try:
            from uofc_hexa.hexapod.reachability import Reachability
            _REACH_CACHE.append(Reachability.load())
        except Exception:
            _REACH_CACHE.append(None)
    return _REACH_CACHE[0]


def _block_spans_for_trials(trials: list[dict], blocks: list[dict]) -> list[int]:
    """Block index for every trial (sequential counts, falling back to block names)."""
    sizes = [sum(max(0, int(v)) for v in (b.get("counts") or {}).values()) for b in blocks]
    if sum(sizes) == len(trials):
        out: list[int] = []
        for bi, n in enumerate(sizes):
            out.extend([bi] * n)
        return out
    by_name = {str(b.get("name", "")).strip(): i for i, b in enumerate(blocks)}
    return [by_name.get(str(t.get("block", "")).strip(), 0) for t in trials]


def compute_workspace_walk(spec: dict | None, blocks: list[dict], home_xyz: tuple[float, float, float]) -> dict:
    """Trial-by-trial platform footprint (relative to home) plus bounds checks and summary stats.

    Uses explicit start poses / return modes on the trials when the protocol generator provides them,
    otherwise reproduces protocol.fill_start_poses semantics from the blocks' return modes.
    """
    trials = list((spec or {}).get("trials", []) or [])
    defaults = (spec or {}).get("defaults", {}) or {}
    hx, hy, hz = (float(v) for v in home_xyz)
    reach = get_reachability()
    lim = limits_for_home(hz)
    blk_of = _block_spans_for_trials(trials, blocks) if blocks else [0] * len(trials)

    steps: list[dict] = []
    pos = (0.0, 0.0)
    n = len(trials)
    for k, t in enumerate(trials):
        row = {**defaults, **t}
        axis = protocol.AXES.get(row.get("axis"), 1)
        try:
            d = float(row.get("distance_mm", 0.0) or 0.0)
        except (TypeError, ValueError):
            d = 0.0
        bi = blk_of[k] if k < len(blk_of) else 0
        blk = blocks[bi] if 0 <= bi < len(blocks) else {}
        last_in_block = k == n - 1 or (k + 1 < len(blk_of) and blk_of[k + 1] != bi)
        if t.get("return_mode") is not None:
            sk = normalize_return_mode(t.get("return_mode")) == "return_stationkeep"
        else:
            sk = normalize_return_mode(blk.get("return_mode")) == "return_stationkeep" and not last_in_block
        if "start_sway_mm" in t or "start_surge_mm" in t:
            start = (float(t.get("start_sway_mm") or 0.0), float(t.get("start_surge_mm") or 0.0))
        else:
            start = pos
        end = (start[0] + (d if axis == 2 else 0.0), start[1] + (d if axis == 1 else 0.0))
        pos = end if sk else (0.0, 0.0)

        skc = blk.get("stationkeep") or {}
        block_sk = normalize_return_mode(blk.get("return_mode")) == "return_stationkeep"
        margin = float(skc.get("margin_mm", STATIONKEEP_DEFAULTS["margin_mm"])) if block_sk else WORKSPACE_SAFETY_MARGIN_MM
        a_abs = (hx + start[0], hy + start[1])
        b_abs = (hx + end[0], hy + end[1])
        ok = in_kite(*a_abs, lim) and in_kite(*b_abs, lim)
        edge_margin = float("nan")
        if reach is not None and d != 0.0:
            try:
                ok_path, _ = reach.path_reachable([a_abs[0], a_abs[1], hz], [b_abs[0], b_abs[1], hz], margin_mm=margin)
                ok_home, _ = reach.path_reachable([b_abs[0], b_abs[1], hz], [hx, hy, hz], margin_mm=WORKSPACE_SAFETY_MARGIN_MM)
                ok = ok and bool(ok_path) and bool(ok_home)
                edge_margin = float(reach.margin(b_abs[0], b_abs[1], hz))
            except Exception:
                pass
        steps.append({
            "k": k, "block": bi, "axis": axis, "d": d, "start": start, "end": end,
            "stationkeep": block_sk, "chain": sk, "ok": bool(ok),
            "boundary_forced": bool(t.get("boundary_forced")),
            "edge_margin": edge_margin,
        })

    moving = [s for s in steps if s["d"] != 0.0]
    ends = [s["end"] for s in moving] + [s["start"] for s in moving]
    stats = {
        "n": len(moving),
        "out_of_bounds": sum(1 for s in moving if not s["ok"]),
        "surge_min": min((p[1] for p in ends), default=0.0),
        "surge_max": max((p[1] for p in ends), default=0.0),
        "sway_min": min((p[0] for p in ends), default=0.0),
        "sway_max": max((p[0] for p in ends), default=0.0),
        "min_margin": min((s["edge_margin"] for s in moving if math.isfinite(s["edge_margin"])), default=float("nan")),
        "any_stationkeep": any(s["stationkeep"] for s in steps),
        "boundary_forced_n": None,
        "boundary_forced_total": None,
    }
    gen_stats = ((spec or {}).get("builder") or {}).get("stationkeep_stats")
    if isinstance(gen_stats, dict) and gen_stats:
        try:
            vals = list(gen_stats.values())
            stats["boundary_forced_n"] = int(sum(int(v.get("boundary_forced_n", 0)) for v in vals))
            stats["boundary_forced_total"] = int(sum(int(v.get("n", 0)) for v in vals))
            # Map per-block local boundary_forced_indices onto steps so Workspace marks them with ✕
            blk_local_idx: dict[int, int] = {}
            for s in steps:
                bi = s["block"]
                local_i = blk_local_idx.get(bi, 0)
                blk_local_idx[bi] = local_i + 1
                bname = str(blocks[bi].get("name", "")).strip() if 0 <= bi < len(blocks) else ""
                bstat = gen_stats.get(bname) or gen_stats.get(f"Block {bi + 1}")
                if isinstance(bstat, dict):
                    bf_idx = bstat.get("boundary_forced_indices") or ()
                    if local_i in bf_idx:
                        s["boundary_forced"] = True
        except Exception:
            pass
    return {"steps": steps, "stats": stats, "limits": lim, "home": (hx, hy, hz)}


class Tooltip:
    """Small hover tooltip for any Tk widget (shown after a short delay)."""

    def __init__(self, widget: tk.Widget, text: str, delay_ms: int = 450, wrap_px: int = 360):
        self.widget = widget
        self.text = text
        self.delay_ms = delay_ms
        self.wrap_px = wrap_px
        self._after = None
        self._tip: tk.Toplevel | None = None
        widget.bind("<Enter>", self._schedule, add="+")
        widget.bind("<Leave>", self._hide, add="+")
        widget.bind("<ButtonPress>", self._hide, add="+")

    def _schedule(self, _e=None) -> None:
        self._cancel()
        if self.text:
            self._after = self.widget.after(self.delay_ms, self._show)

    def _cancel(self) -> None:
        if self._after is not None:
            try:
                self.widget.after_cancel(self._after)
            except Exception:
                pass
            self._after = None

    def _show(self) -> None:
        if self._tip is not None or not self.text:
            return
        try:
            x = self.widget.winfo_rootx() + 12
            y = self.widget.winfo_rooty() + self.widget.winfo_height() + 6
        except tk.TclError:
            return
        self._tip = tw = tk.Toplevel(self.widget)
        tw.wm_overrideredirect(True)
        tw.wm_geometry(f"+{x}+{y}")
        tk.Label(
            tw, text=self.text, justify=tk.LEFT, background="#fffbea", foreground="#1e293b",
            relief=tk.SOLID, borderwidth=1, wraplength=self.wrap_px, padx=6, pady=4,
        ).pack()

    def _hide(self, _e=None) -> None:
        self._cancel()
        if self._tip is not None:
            try:
                self._tip.destroy()
            except Exception:
                pass
            self._tip = None


def bind_wrap(label: tk.Widget, pad: int = 8, min_px: int = 120) -> None:
    """Keep a label's wraplength equal to its real width (label must be gridded sticky EW / packed fill X)."""

    def _on_configure(event) -> None:
        width = max(min_px, int(event.width) - pad)
        try:
            cur = int(float(str(label.cget("wraplength")) or 0))
        except (ValueError, tk.TclError):
            cur = 0
        if abs(cur - width) > 2:
            label.configure(wraplength=width)

    label.bind("<Configure>", _on_configure, add="+")


class ScrollableFrame(ttk.Frame):
    """Vertically scrollable container: put children in `.inner`. Scrollbar auto-hides when not needed."""

    def __init__(self, master: tk.Misc, padding=0, **kwargs):
        super().__init__(master, **kwargs)
        try:
            bg = ttk.Style(self).lookup("TFrame", "background") or None
        except tk.TclError:
            bg = None
        self.canvas = tk.Canvas(self, highlightthickness=0, borderwidth=0, **({"background": bg} if bg else {}))
        self.vsb = ttk.Scrollbar(self, orient=tk.VERTICAL, command=self.canvas.yview)
        self.inner = ttk.Frame(self.canvas, padding=padding)
        self._win = self.canvas.create_window((0, 0), window=self.inner, anchor=tk.NW)
        self.canvas.configure(yscrollcommand=self._on_yscroll)
        self.canvas.grid(row=0, column=0, sticky=tk.NSEW)
        self.vsb.grid(row=0, column=1, sticky=tk.NS)
        self.rowconfigure(0, weight=1)
        self.columnconfigure(0, weight=1)
        self.inner.bind("<Configure>", self._on_inner_configure)
        self.canvas.bind("<Configure>", self._on_canvas_configure)

    def _on_yscroll(self, first, last) -> None:
        self.vsb.set(first, last)
        if float(first) <= 0.0 and float(last) >= 1.0:
            self.vsb.grid_remove()
        else:
            self.vsb.grid()

    def _on_inner_configure(self, _e=None) -> None:
        self.canvas.configure(scrollregion=self.canvas.bbox("all"))

    def _on_canvas_configure(self, event) -> None:
        self.canvas.itemconfigure(self._win, width=event.width)

    def scroll_wheel(self, units: int) -> None:
        first, last = self.canvas.yview()
        if first <= 0.0 and last >= 1.0:
            return
        self.canvas.yview_scroll(units, "units")

ORDER_LABELS = {
    "predictable_blocked": "Predictable (Blocked)",
    "unpredictable_random": "Unpredictable (Random Shuffle)",
    "alternating": "Alternating (Round-Robin)",
}
ORDER_FROM_LABEL = {v: k for k, v in ORDER_LABELS.items()}


def normalize_order_mode(value: str | None) -> str:
    """Map legacy 'unpredictable_pseudo' to 'unpredictable_random' for the UI."""
    mode = str(value or "predictable_blocked").strip()
    if mode == "unpredictable_pseudo":
        return "unpredictable_random"
    return mode if mode in ORDER_LABELS else "predictable_blocked"


def _block_is_quiet_only(blk: dict, trial_types: list[dict]) -> bool:
    """Return True if all positive-count trials in `blk` are quiet stance / 0 mm displacement."""
    by_id = {str(tt.get("id") or ""): tt for tt in (trial_types or [])}
    counts = blk.get("counts") or {}
    active_ids = [str(tid) for tid, cnt in counts.items() if int(cnt or 0) > 0]
    if not active_ids:
        return False
    for tid in active_ids:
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


def _block_accepts_protocol_stationkeep(blk: dict, trial_types: list[dict]) -> bool:
    """Protocol-level Stationkeep applies only to randomized (non-quiet-stance) blocks."""
    return normalize_order_mode(blk.get("order_mode")) == "unpredictable_random" and not _block_is_quiet_only(
        blk, trial_types
    )

DELAY_LABELS = {
    "none": "No Delay (0 s)",
    "fixed": "Fixed Delay",
    "random_uniform": "Random Uniform",
    "random_exponential": "Random Exponential (Truncated)",
    "random_normal": "Random Normal (Truncated)",
}
DELAY_FROM_LABEL = {v: k for k, v in DELAY_LABELS.items()}

VOICE_CUE_MODES = ("Off", "Auto direction", "Custom")

# Distinct block color palette shared between the right-hand Block Flow cards and Timeline shading.
# Each entry: (card_bg, accent_border, timeline_tint)
BLOCK_PALETTE = [
    ("#e8f4fd", "#1d70b8", "#e8f4fd"),  # blue
    ("#fef3e6", "#d97706", "#fef3e6"),  # amber
    ("#eafaf1", "#16a34a", "#eafaf1"),  # emerald
    ("#f5eef8", "#8e44ad", "#f5eef8"),  # purple
    ("#fdedec", "#dc2626", "#fdedec"),  # coral red
    ("#e8f8f5", "#0d9488", "#e8f8f5"),  # teal
    ("#fdf2f8", "#db2777", "#fdf2f8"),  # pink
    ("#f1f5f9", "#475569", "#f1f5f9"),  # slate
]

QUICK_TEMPLATES = {
    "Anterior Surge (+60 mm)": {"label": "Anterior Surge (+60 mm)", "axis": "surge", "distance_mm": 60.0, "peak_speed_mm_s": 200.0},
    "Posterior Surge (-60 mm)": {"label": "Posterior Surge (-60 mm)", "axis": "surge", "distance_mm": -60.0, "peak_speed_mm_s": 200.0},
    "Sway Right (+60 mm)": {"label": "Sway Right (+60 mm)", "axis": "sway", "distance_mm": 60.0, "peak_speed_mm_s": 150.0},
    "Sway Left (-60 mm)": {"label": "Sway Left (-60 mm)", "axis": "sway", "distance_mm": -60.0, "peak_speed_mm_s": 150.0},
    "Catch Trial (0 mm)": {"label": "Catch Trial (0 mm)", "axis": "surge", "distance_mm": 0.0, "peak_speed_mm_s": 150.0},
    "Quiet Stance (30 s, 0 mm)": protocol.make_quiet_stance_template(30.0),
    "Quiet Stance (60 s, 0 mm)": protocol.make_quiet_stance_template(60.0),
}


def format_block_delay(blk: dict) -> str:
    mode = blk.get("delay_mode", "none")
    if mode == "none":
        return "0 s (none)"
    if mode == "fixed":
        return f"{float(blk.get('delay_s', 0.0)):g} s (fixed)"
    if mode == "random_exponential":
        try:
            lo, hi, med, lam = protocol.resolve_exp_delay_params(blk)
            return f"exp λ={lam:.2g} med={med:.2f}s [{lo:g}-{hi:g}]"
        except Exception:
            lo = float(blk.get("delay_min_s", 0.5))
            hi = float(blk.get("delay_max_s", 4.0))
            return f"exp [{lo:g}-{hi:g}]"
    if mode == "random_normal":
        lo = float(blk.get("delay_min_s", 0.5))
        hi = float(blk.get("delay_max_s", 4.0))
        mean = float(blk.get("delay_mean_s", 0.5 * (lo + hi)))
        sd = float(blk.get("delay_sd_s", 0.75))
        return f"norm μ={mean:g}±{sd:g}s [{lo:g}-{hi:g}]"
    lo = float(blk.get("delay_min_s", 0.5))
    hi = float(blk.get("delay_max_s", 4.0))
    return f"{lo:g}-{hi:g} s (uniform)"


def format_block_counts(blk: dict, trial_types: list[dict]) -> str:
    counts = blk.get("counts", {})
    by_id = {tt["id"]: tt for tt in trial_types}
    parts = []
    total = 0
    for tid, cnt in counts.items():
        c = int(cnt)
        if c <= 0:
            continue
        total += c
        tt = by_id.get(tid)
        short = tt["label"].split("(")[0].strip() if tt else tid
        parts.append(f"{c}x {short}")
    if not parts:
        return "0 trials"
    return f"{total} ({', '.join(parts)})"


def render_timeline_figure(fig, spec: dict | None) -> None:
    """Render trial-by-trial signed displacement and delay bars onto a Matplotlib Figure."""
    fig.clear()
    try:
        fig.set_layout_engine("constrained")
    except Exception:
        pass
    trials = (spec or {}).get("trials", [])
    if not trials:
        ax = fig.add_subplot(111)
        ax.text(0.5, 0.5, "No trials to display — add trial counts to a block.",
                ha="center", va="center", fontsize=11, color="#555555", transform=ax.transAxes)
        ax.set_axis_off()
        return

    ax_disp, ax_del = fig.subplots(
        2, 1, sharex=True, gridspec_kw={"height_ratios": [1.55, 1.0]}
    )

    n = len(trials)
    xs = list(range(1, n + 1))
    dists = [float(t.get("distance_mm", 0.0)) for t in trials]
    delays = [float(t.get("random_s", 0.0)) for t in trials]
    axes_raw = [protocol.AXIS_NAMES.get(protocol.AXES.get(t.get("axis"), 1), "surge") for t in trials]
    delay_modes = [str(t.get("delay_mode", "")) for t in trials]
    blocks = [str(t.get("block", "")) for t in trials]

    # Identify contiguous block spans for visual shading
    spans: list[tuple[int, int, str]] = []
    for i, bname in enumerate(blocks, 1):
        if not spans or spans[-1][2] != bname:
            spans.append((i, i, bname))
        else:
            spans[-1] = (spans[-1][0], i, bname)

    has_named_blocks = any(b for _, _, b in spans)
    if has_named_blocks:
        for idx, (start, end, bname) in enumerate(spans):
            _bg, accent, tint = BLOCK_PALETTE[idx % len(BLOCK_PALETTE)]
            ax_disp.axvspan(start - 0.5, end + 0.5, color=tint, zorder=0)
            ax_del.axvspan(start - 0.5, end + 0.5, color=tint, zorder=0)
            if idx > 0:
                ax_disp.axvline(start - 0.5, color=accent, linestyle="--", linewidth=1.0, alpha=0.75, zorder=1)
                ax_del.axvline(start - 0.5, color=accent, linestyle="--", linewidth=1.0, alpha=0.75, zorder=1)

    # Displacement bars grouped by axis (plus Quiet Stance markers)
    kinds = [str(t.get("trial_kind", "")) for t in trials]
    surge_x = [x for x, a, d in zip(xs, axes_raw, dists) if a == "surge" and d != 0]
    surge_y = [d for a, d in zip(axes_raw, dists) if a == "surge" and d != 0]
    sway_x = [x for x, a, d in zip(xs, axes_raw, dists) if a == "sway" and d != 0]
    sway_y = [d for a, d in zip(axes_raw, dists) if a == "sway" and d != 0]
    quiet_x = [x for x, d, k in zip(xs, dists, kinds) if d == 0 and k == "quiet_stance"]
    catch_x = [x for x, d, k in zip(xs, dists, kinds) if d == 0 and k != "quiet_stance"]

    bar_w = 0.72 if n <= 60 else 0.85
    if surge_x:
        ax_disp.bar(surge_x, surge_y, width=bar_w, color="#1f77b4", edgecolor="#144e78",
                    linewidth=0.5, label="Surge (+Ant / -Post)", zorder=3)
    if sway_x:
        ax_disp.bar(sway_x, sway_y, width=bar_w, color="#e67e22", edgecolor="#9c5210",
                    linewidth=0.5, label="Sway (+Right / -Left)", zorder=3)
    if quiet_x:
        ax_disp.scatter(quiet_x, [0.0] * len(quiet_x), marker="s", s=46, color="#0d9488",
                        label="Quiet Stance (0 mm)", zorder=4)
    if catch_x:
        ax_disp.scatter(catch_x, [0.0] * len(catch_x), marker="D", s=34, color="#555555",
                        label="Catch (0 mm)", zorder=4)

    ax_disp.axhline(0.0, color="#333333", linewidth=0.8, zorder=2)
    max_abs = max((abs(d) for d in dists), default=50.0)
    ylim = max(20.0, max_abs * 1.28)
    ax_disp.set_ylim(-ylim, ylim)
    ax_disp.set_ylabel("Disp. (mm)", fontsize=9)
    ax_disp.grid(axis="y", linestyle=":", alpha=0.5, zorder=1)
    ax_disp.legend(loc="upper right", fontsize=8, framealpha=0.85, ncol=4)

    if has_named_blocks:
        for idx, (start, end, bname) in enumerate(spans):
            if bname:
                _bg, accent, _tint = BLOCK_PALETTE[idx % len(BLOCK_PALETTE)]
                ax_disp.text((start + end) / 2.0, ylim * 0.88, bname,
                             ha="center", va="top", fontsize=8, fontweight="bold", color=accent)

    # Delay bars colored by delay mode
    delay_colors = []
    for dm, val in zip(delay_modes, delays):
        if dm == "none" or (not dm and val == 0):
            delay_colors.append("#95a5a6")
        elif dm == "fixed":
            delay_colors.append("#27ae60")
        elif dm == "random_uniform":
            delay_colors.append("#8e44ad")
        elif dm == "random_exponential":
            delay_colors.append("#0d9488")
        elif dm == "random_normal":
            delay_colors.append("#d97706")
        else:
            delay_colors.append("#34495e")

    ax_del.bar(xs, delays, width=bar_w, color=delay_colors, alpha=0.88, zorder=3)
    max_del = max(delays, default=1.0)
    ax_del.set_ylim(0.0, max(1.0, max_del * 1.2))
    ax_del.set_ylabel("Delay (s)", fontsize=9)
    ax_del.set_xlabel("Trial #", fontsize=9)
    ax_del.set_xlim(0.3, n + 0.7)
    ax_del.grid(axis="y", linestyle=":", alpha=0.5, zorder=1)

    # Compact color key for delay modes if present
    present_modes = set(delay_modes)
    legend_handles = []
    from matplotlib.patches import Patch
    if "fixed" in present_modes:
        legend_handles.append(Patch(facecolor="#27ae60", label="Fixed delay"))
    if "random_uniform" in present_modes:
        legend_handles.append(Patch(facecolor="#8e44ad", label="Random uniform"))
    if "random_exponential" in present_modes:
        legend_handles.append(Patch(facecolor="#0d9488", label="Random exponential"))
    if "random_normal" in present_modes:
        legend_handles.append(Patch(facecolor="#d97706", label="Random normal"))
    if "none" in present_modes:
        legend_handles.append(Patch(facecolor="#95a5a6", label="No delay"))
    if legend_handles:
        ax_del.legend(handles=legend_handles, loc="upper right", fontsize=8, framealpha=0.85, ncol=min(5, len(legend_handles)))


def render_velocity_profile_figure(fig, trial_types: list[dict], defaults: dict | None = None) -> None:
    """Plot fastest vs slowest smoothstep Position, Velocity, and Acceleration profiles + rig limits."""
    fig.clear()
    try:
        fig.set_layout_engine("constrained")
    except Exception:
        pass
    defs = {**protocol.DEFAULT_DEFAULTS, **(defaults or {})}
    def_spd = float(defs.get("peak_speed_mm_s", 150.0))

    moving: list[tuple[str, float, float, dict]] = []
    for tt in trial_types or []:
        try:
            d = abs(float(tt.get("distance_mm", 0.0)))
            s = float(tt["peak_speed_mm_s"]) if tt.get("peak_speed_mm_s") not in (None, "") else def_spd
            if d > 0 and s > 0:
                kin = protocol.estimate_move_kinematics(d, s)
                moving.append((str(tt.get("label") or tt.get("id") or f"{d:g} mm"), d, s, kin))
        except Exception:
            continue

    if not moving:
        ax = fig.add_subplot(111)
        ax.text(0.5, 0.5, "Add at least one non-zero perturbation template to inspect velocity profiles.",
                ha="center", va="center", fontsize=10.5, color="#555555", transform=ax.transAxes)
        ax.set_axis_off()
        return

    # Identify fastest (highest effective peak speed / accel) and slowest (lowest effective peak speed)
    fastest = max(moving, key=lambda x: (x[3]["effective_peak_speed_mm_s"], x[3]["peak_accel_g"]))
    slowest = min(moving, key=lambda x: (x[3]["effective_peak_speed_mm_s"], x[3]["peak_accel_g"]))

    ax_p, ax_v, ax_a = fig.subplots(1, 3)

    # Background intermediate templates
    for lbl, d, s, _kin in moving:
        t, pos, vel, acc = protocol.smoothstep_profile(d, s)
        ax_p.plot(t, pos, color="#94a3b8", lw=1.0, alpha=0.45)
        ax_v.plot(t, vel, color="#94a3b8", lw=1.0, alpha=0.45)
        ax_a.plot(t, acc, color="#94a3b8", lw=1.0, alpha=0.45)

    # Highlight slowest and fastest
    t_lo, p_lo, v_lo, a_lo = protocol.smoothstep_profile(slowest[1], slowest[2])
    ax_p.plot(t_lo, p_lo, color="#2563eb", lw=2.1, label=f"Slowest: {slowest[0]} ({slowest[3]['effective_peak_speed_mm_s']:.0f} mm/s)")
    ax_v.plot(t_lo, v_lo, color="#2563eb", lw=2.1, label=f"Slowest ({slowest[3]['duration_s']:.2f} s)")
    ax_a.plot(t_lo, a_lo, color="#2563eb", lw=2.1, label=f"Slowest ({slowest[3]['peak_accel_g']:.2f} G)")

    t_hi, p_hi, v_hi, a_hi = protocol.smoothstep_profile(fastest[1], fastest[2])
    ax_p.plot(t_hi, p_hi, color="#dc2626", lw=2.1, label=f"Fastest: {fastest[0]} ({fastest[3]['effective_peak_speed_mm_s']:.0f} mm/s)")
    ax_v.plot(t_hi, v_hi, color="#dc2626", lw=2.1, label=f"Fastest ({fastest[3]['duration_s']:.2f} s)")
    ax_a.plot(t_hi, a_hi, color="#dc2626", lw=2.1, label=f"Fastest ({fastest[3]['peak_accel_g']:.2f} G)")

    # Max achievable theoretical envelope for the fastest template's distance
    perf = protocol.estimate_max_performance(fastest[1])
    t_mx, _p_mx, v_mx, a_mx = protocol.smoothstep_profile(fastest[1], perf["max_achievable_speed_mm_s"])
    ax_v.plot(t_mx, v_mx, color="#0f172a", lw=1.2, ls=":", label=f"Rig max @ {fastest[1]:g} mm ({perf['max_achievable_speed_mm_s']:.0f} mm/s)")
    ax_a.plot(t_mx, a_mx, color="#0f172a", lw=1.2, ls=":", label=f"Rig max ({perf['peak_accel_g']:.2f} G, {perf['limiting_factor']})")

    ax_v.axhline(command.MAX_PEAK_SPEED_MM_S, color="#b91c1c", ls="--", lw=0.9, alpha=0.7)
    ax_a.axhline(protocol.PLATFORM_MAX_ACCEL_G, color="#b91c1c", ls="--", lw=0.9, alpha=0.7)
    ax_a.axhline(-protocol.PLATFORM_MAX_ACCEL_G, color="#b91c1c", ls="--", lw=0.9, alpha=0.7)

    ax_p.set_title("Displacement (mm)", fontsize=9.5, fontweight="bold")
    ax_v.set_title("Velocity (mm/s)", fontsize=9.5, fontweight="bold")
    ax_a.set_title("Acceleration (G)", fontsize=9.5, fontweight="bold")
    for ax in (ax_p, ax_v, ax_a):
        ax.set_xlabel("Move time (s)", fontsize=8.5)
        ax.grid(True, linestyle=":", alpha=0.5)
        ax.legend(loc="best", fontsize=7.5, framealpha=0.88)


class _AggPhotoCanvas:
    """Fallback Matplotlib->Tk canvas when TkAgg C extension is unavailable (e.g. static _tkinter)."""

    def __init__(self, figure, master: tk.Misc):
        from matplotlib.backends.backend_agg import FigureCanvasAgg

        self.figure = figure
        self._agg = FigureCanvasAgg(figure)
        self._label = ttk.Label(master, anchor=tk.CENTER)
        self._photo: tk.PhotoImage | None = None
        self._resize_after_id: str | None = None
        self._label.bind("<Configure>", self._on_configure)

    def get_tk_widget(self) -> tk.Widget:
        return self._label

    def _on_configure(self, event) -> None:
        if event.width < 120 or event.height < 80:
            return
        if self._resize_after_id is not None:
            self._label.after_cancel(self._resize_after_id)
        self._resize_after_id = self._label.after(
            120, lambda w=event.width, h=event.height: self._resize_and_draw(w, h)
        )

    def _resize_and_draw(self, width_px: int, height_px: int) -> None:
        self._resize_after_id = None
        dpi = self.figure.get_dpi() or 100.0
        self.figure.set_size_inches(max(3.0, (width_px - 8) / dpi), max(1.8, (height_px - 8) / dpi), forward=False)
        self.draw_idle()

    def draw_idle(self) -> None:
        buf = io.BytesIO()
        self.figure.savefig(buf, format="png", dpi=self.figure.get_dpi() or 100)
        b64 = base64.b64encode(buf.getvalue()).decode("ascii")
        self._photo = tk.PhotoImage(data=b64)
        self._label.configure(image=self._photo)


def _create_mpl_canvas(figure, master: tk.Misc):
    """Create a Matplotlib canvas for Tkinter, preferring TkAgg with a pure-Agg fallback."""
    try:
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        return FigureCanvasTkAgg(figure, master=master)
    except Exception:
        return _AggPhotoCanvas(figure, master=master)


class ExperimentBuilderApp:
    """Tkinter + ttk + Matplotlib Experiment Builder GUI."""

    def __init__(self, root: tk.Tk, initial_path: str | Path | None = None, preset_name: str | None = None):
        self.root = root
        self.root.title("Hexapod Experiment Builder — UofC")

        # Screen-aware sizing so nothing starts off-screen on 1366x768 or 1920x1080 @ 125% DPI
        sw = max(1024, int(self.root.winfo_screenwidth() or 1366))
        sh = max(680, int(self.root.winfo_screenheight() or 768))
        init_w = min(1440, max(980, sw - 40))
        init_h = min(900, max(620, sh - 80))
        self.root.geometry(f"{init_w}x{init_h}")
        self.root.minsize(980, 620)

        try:
            ico_path = Path(__file__).resolve().parent / "web" / "hexapod_builder.ico"
            if ico_path.is_file() and sys.platform == "win32":
                self.root.iconbitmap(default=str(ico_path))
        except Exception:
            pass

        self._style = ttk.Style(root)
        if sys.platform.startswith("linux") and "clam" in self._style.theme_names():
            self._style.theme_use("clam")

        # Named fonts derived from TkDefaultFont (never 8 pt; always crisp at 100–125% DPI)
        default_f = tkfont.nametofont("TkDefaultFont")
        base_fam = default_f.actual("family")
        base_sz = max(9, abs(int(default_f.actual("size"))))
        self._font_body = tkfont.Font(root=root, family=base_fam, size=base_sz)
        self._font_bold = tkfont.Font(root=root, family=base_fam, size=base_sz, weight="bold")
        self._font_heading = tkfont.Font(root=root, family=base_fam, size=base_sz + 1, weight="bold")
        fixed_f = tkfont.nametofont("TkFixedFont")
        self._font_mono = tkfont.Font(root=root, family=fixed_f.actual("family"), size=base_sz)

        # Scale Treeview row height to font metrics so rows never clip under DPI awareness
        row_h = max(22, int(self._font_body.metrics("linespace") * 1.45))
        self._style.configure("Treeview", rowheight=row_h)

        # Application state
        self.trial_types: list[dict] = []
        self.blocks: list[dict] = []
        self.current_spec: dict | None = None
        self.loaded_raw_spec: dict | None = None
        self.current_path: Path | None = None
        self.selected_tt_idx: int | None = None
        self.selected_blk_idx: int | None = None
        self._suspend = False
        self._syncing_exp = False
        self._plot_dirty = True
        self._vel_plot_dirty = True
        self._ws_dirty = True
        self._count_vars: dict[str, tk.StringVar] = {}
        self._status_tooltip: Tooltip | None = None

        # Variables: header & Setup tab
        self.var_preset = tk.StringVar(value=next(iter(protocol.PRESETS)))
        self.var_name = tk.StringVar(value="experiment")
        self.var_seed = tk.StringVar(value="0")
        self.var_desc = tk.StringVar(value="")

        # Platform Home (protocol-wide, mm)
        self.var_home_sway = tk.StringVar(value="0")
        self.var_home_surge = tk.StringVar(value="0")
        self.var_home_heave = tk.StringVar(value="0")

        # Return mode & Stationkeep bounds
        self.var_return_mode = tk.StringVar(value="return_always")
        self.var_sk_margin = tk.StringVar(value=f"{STATIONKEEP_DEFAULTS['margin_mm']:g}")
        self.var_sk_bias = tk.DoubleVar(value=float(STATIONKEEP_DEFAULTS["center_bias"]))
        self.var_sk_max_consec = tk.StringVar(value=str(STATIONKEEP_DEFAULTS["max_consecutive_dir"]))
        self.var_sk_fb_win = tk.StringVar(value=f"{STATIONKEEP_DEFAULTS['feedback_window_s']:.1f}")

        # Protocol defaults
        self.var_def_speed = tk.StringVar(value="150")
        self.var_def_stable = tk.StringVar(value="1.0")
        self.var_def_radius = tk.StringVar(value="30.0")
        self.var_def_sd = tk.StringVar(value="5.0")
        self.var_def_maxwait = tk.StringVar(value="6.0")

        # Global audio cues (metadata)
        self.var_cues_enabled = tk.BooleanVar(value=False)
        self.var_cues_beeps = tk.StringVar(value="2")
        self.var_cues_interval = tk.StringVar(value="0.5")
        self.var_cues_whitenoise = tk.BooleanVar(value=True)

        # Variables: trial type editor
        self.var_tt_label = tk.StringVar()
        self.var_tt_axis = tk.StringVar(value="surge")
        self.var_tt_dist = tk.StringVar(value="60")
        self.var_tt_speed = tk.StringVar(value="200")
        self.var_tt_quick = tk.StringVar(value=next(iter(QUICK_TEMPLATES)))

        # Variables: block editor (keep exact var_blk_* names for test compatibility)
        self.var_blk_name = tk.StringVar()
        self.var_blk_cond = tk.StringVar()
        self.var_blk_order = tk.StringVar(value=ORDER_LABELS["predictable_blocked"])
        self.var_blk_return_mode = tk.StringVar(value=RETURN_MODE_LABELS["return_always"])
        self.var_blk_delay_mode = tk.StringVar(value=DELAY_LABELS["fixed"])
        self.var_blk_delay_s = tk.StringVar(value="0.5")
        self.var_blk_delay_min = tk.StringVar(value="0.5")
        self.var_blk_delay_median = tk.StringVar(value="1.5")
        self.var_blk_delay_lambda = tk.StringVar(value="0.5624")
        self.var_blk_delay_mean = tk.StringVar(value="2.0")
        self.var_blk_delay_sd = tk.StringVar(value="0.75")
        self.var_blk_delay_max = tk.StringVar(value="4.0")

        # Variables: per-block audio cues & post-trial grading
        self.var_blk_beeps = tk.StringVar(value="0")
        self.var_blk_beep_gap = tk.StringVar(value="0.5")
        self.var_blk_voice_mode = tk.StringVar(value="Off")
        self.var_blk_voice_custom = tk.StringVar(value="")
        self.var_blk_grade_feedback = tk.BooleanVar(value=False)

        self._build_ui()
        self._bind_traces()
        self._bind_shortcuts()
        self._bind_mousewheel()

        # Load initial content
        if initial_path is not None:
            self._open_path(protocol.resolve_protocol_path(initial_path))
        elif preset_name is not None:
            matched = self._match_preset_name(preset_name)
            self.var_preset.set(matched)
            self._load_preset(matched)
        else:
            default_preset = next(iter(protocol.PRESETS))
            self.var_preset.set(default_preset)
            self._load_preset(default_preset)

    def _match_preset_name(self, query: str) -> str:
        q = query.strip().lower()
        for name in protocol.PRESETS:
            if name.lower() == q or q in name.lower():
                return name
        return next(iter(protocol.PRESETS))

    # ------------------------------------------------------------------ UI Construction

    def _build_ui(self) -> None:
        outer = ttk.Frame(self.root, padding=PAD_M)
        outer.pack(fill=tk.BOTH, expand=True)

        self._build_top_bar(outer)

        # Horizontal split: Left Editor Notebook (weight 3) | Right Preview Notebook (weight 2)
        self.main_pane = ttk.PanedWindow(outer, orient=tk.HORIZONTAL)
        self.main_pane.pack(fill=tk.BOTH, expand=True, pady=(PAD_M, PAD_M))

        editor_wrap = ttk.Frame(self.main_pane)
        preview_wrap = ttk.Frame(self.main_pane)
        self.main_pane.add(editor_wrap, weight=3)
        self.main_pane.add(preview_wrap, weight=2)

        self.editor_nb = ttk.Notebook(editor_wrap)
        self.editor_nb.pack(fill=tk.BOTH, expand=True)

        tab_setup = ttk.Frame(self.editor_nb)
        tab_tt = ttk.Frame(self.editor_nb, padding=PAD_M)
        tab_blk = ttk.Frame(self.editor_nb, padding=PAD_M)
        self.editor_nb.add(tab_setup, text="  Setup  ")
        self.editor_nb.add(tab_tt, text="  Trial Types  ")
        self.editor_nb.add(tab_blk, text="  Blocks  ")

        self._build_setup_tab(tab_setup)
        self._build_trial_types_pane(tab_tt)
        self._build_blocks_pane(tab_blk)
        self._build_preview_pane(preview_wrap)
        self._build_status_bar(outer)

    def _build_top_bar(self, parent: ttk.Frame) -> None:
        """Single-row clean header: Presets | File I/O | Active filename & VALID chip."""
        bar = ttk.Frame(parent)
        bar.pack(fill=tk.X)

        ttk.Label(bar, text="Preset:").pack(side=tk.LEFT, padx=(0, PAD_S))
        preset_cb = ttk.Combobox(
            bar, textvariable=self.var_preset, values=list(protocol.PRESETS.keys()),
            state="readonly", width=30,
        )
        preset_cb.pack(side=tk.LEFT, padx=(0, PAD_S))
        Tooltip(preset_cb, "Choose a starter protocol preset and click Load.")

        btn_load = ttk.Button(bar, text="Load", command=self._on_load_preset)
        btn_load.pack(side=tk.LEFT, padx=(0, PAD_M))
        Tooltip(btn_load, "Load the selected starter preset (replaces current edits).")

        ttk.Separator(bar, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=PAD_S)

        btn_open = ttk.Button(bar, text="Open JSON...", command=self._on_open_json)
        btn_open.pack(side=tk.LEFT, padx=PAD_S)
        Tooltip(btn_open, "Open an existing protocol JSON file (Ctrl/Cmd+O).")

        btn_exp = ttk.Button(bar, text="Export JSON...", command=self._on_export_json)
        btn_exp.pack(side=tk.LEFT, padx=PAD_S)
        Tooltip(btn_exp, "Validate and save combined protocol JSON (Ctrl/Cmd+S).")

        btn_per = ttk.Button(bar, text="Per-Block...", command=self._on_export_per_block)
        btn_per.pack(side=tk.LEFT, padx=PAD_S)
        Tooltip(btn_per, "Export one standalone validated protocol JSON per non-empty block.")

        self.lbl_valid_chip = tk.Label(
            bar, text="● READY", font=self._font_bold, padx=8, pady=2,
            bg="#e8f5e9", fg=OK_FG, relief=tk.FLAT,
        )
        self.lbl_valid_chip.pack(side=tk.RIGHT, padx=(PAD_M, 0))

        self.lbl_filename = ttk.Label(bar, text="Unsaved protocol", foreground=HINT_FG)
        self.lbl_filename.pack(side=tk.RIGHT, padx=(PAD_M, 0))

        ttk.Separator(parent, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=(PAD_M, 0))

    def _build_setup_tab(self, parent: ttk.Frame) -> None:
        """Scrollable two-column Setup tab: Protocol, Platform Home, Return Mode, Defaults & Cues."""
        sf = ScrollableFrame(parent, padding=PAD_L)
        sf.pack(fill=tk.BOTH, expand=True)
        body = sf.inner
        body.columnconfigure(0, weight=1, uniform="setup_col")
        body.columnconfigure(1, weight=1, uniform="setup_col")

        left = ttk.Frame(body)
        right = ttk.Frame(body)
        left.grid(row=0, column=0, sticky=tk.NSEW, padx=(0, PAD_L))
        right.grid(row=0, column=1, sticky=tk.NSEW)
        left.columnconfigure(0, weight=1)
        right.columnconfigure(0, weight=1)

        # ---- Left 1: Protocol Identity ----
        proto_lf = ttk.LabelFrame(left, text="Protocol", padding=PAD_M)
        proto_lf.grid(row=0, column=0, sticky=tk.EW, pady=(0, PAD_L))
        proto_lf.columnconfigure(1, weight=1)

        ttk.Label(proto_lf, text="Name:").grid(row=0, column=0, sticky=tk.W, padx=(0, PAD_M), pady=PAD_S)
        ttk.Entry(proto_lf, textvariable=self.var_name).grid(row=0, column=1, sticky=tk.EW, pady=PAD_S)

        ttk.Label(proto_lf, text="Random Seed:").grid(row=1, column=0, sticky=tk.W, padx=(0, PAD_M), pady=PAD_S)
        seed_sb = ttk.Spinbox(proto_lf, from_=0, to=999999, textvariable=self.var_seed, width=10)
        seed_sb.grid(row=1, column=1, sticky=tk.W, pady=PAD_S)
        Tooltip(seed_sb, "Deterministic RNG seed for trial ordering, random delays, and stationkeep walk.")

        ttk.Label(proto_lf, text="Description:").grid(row=2, column=0, sticky=tk.W, padx=(0, PAD_M), pady=PAD_S)
        ttk.Entry(proto_lf, textvariable=self.var_desc).grid(row=2, column=1, sticky=tk.EW, pady=PAD_S)

        # ---- Left 2: Platform Home (Protocol-Wide) ----
        home_lf = ttk.LabelFrame(left, text="Platform Home Location (Protocol-Wide)", padding=PAD_M)
        home_lf.grid(row=1, column=0, sticky=tk.EW, pady=(0, PAD_L))
        home_lf.columnconfigure(0, weight=1)

        xyz_row = ttk.Frame(home_lf)
        xyz_row.grid(row=0, column=0, sticky=tk.EW, pady=(0, PAD_S))

        ttk.Label(xyz_row, text="Sway:").pack(side=tk.LEFT, padx=(0, PAD_S))
        sp_sway = ttk.Spinbox(xyz_row, from_=-50, to=50, increment=5, textvariable=self.var_home_sway, width=6)
        sp_sway.pack(side=tk.LEFT, padx=(0, PAD_M))
        Tooltip(sp_sway, "Home sway offset in mm (|sway| <= 50 mm).")

        ttk.Label(xyz_row, text="Surge:").pack(side=tk.LEFT, padx=(0, PAD_S))
        sp_surge = ttk.Spinbox(xyz_row, from_=-50, to=50, increment=5, textvariable=self.var_home_surge, width=6)
        sp_surge.pack(side=tk.LEFT, padx=(0, PAD_M))
        Tooltip(sp_surge, "Home surge offset in mm (|surge| <= 50 mm).")

        ttk.Label(xyz_row, text="Heave:").pack(side=tk.LEFT, padx=(0, PAD_S))
        sp_heave = ttk.Spinbox(xyz_row, from_=-30, to=0, increment=5, textvariable=self.var_home_heave, width=6)
        sp_heave.pack(side=tk.LEFT, padx=(0, PAD_S))
        ttk.Label(xyz_row, text="mm", foreground=HINT_FG).pack(side=tk.LEFT)
        Tooltip(sp_heave, "Home heave in mm (valid range [-30, 0]; -20 mm maximizes horizontal reach).")

        preset_row = ttk.Frame(home_lf)
        preset_row.grid(row=1, column=0, sticky=tk.EW, pady=(PAD_S, PAD_M))
        for p_lbl, p_xyz in HOME_PRESETS.items():
            btn = ttk.Button(
                preset_row, text=p_lbl,
                command=lambda xyz=p_xyz: self._set_home_xyz(*xyz),
            )
            btn.pack(side=tk.LEFT, padx=(0, PAD_M))
            if p_xyz[2] < 0:
                Tooltip(btn, "Lower platform 20 mm to expand surge & sway reach by ~20 mm each way.")
            else:
                Tooltip(btn, "Standard neutral home pose [0, 0, 0] mm.")

        self.lbl_home_reach = ttk.Label(home_lf, text="", foreground=HINT_FG, justify=tk.LEFT)
        self.lbl_home_reach.grid(row=2, column=0, sticky=tk.EW)
        bind_wrap(self.lbl_home_reach)

        # ---- Left 3: Return Mode + Conditional Stationkeep Bounds ----
        ret_lf = ttk.LabelFrame(left, text="Return Mode", padding=PAD_M)
        ret_lf.grid(row=2, column=0, sticky=tk.EW)
        ret_lf.columnconfigure(0, weight=1)

        rb_always = ttk.Radiobutton(
            ret_lf, text=RETURN_MODE_LABELS["return_always"],
            value="return_always", variable=self.var_return_mode,
            command=self._on_return_mode_radio,
        )
        rb_always.grid(row=0, column=0, sticky=tk.W)
        lbl_ra_hint = ttk.Label(
            ret_lf, text="Platform glides back to home after every trial.",
            foreground=HINT_FG,
        )
        lbl_ra_hint.grid(row=1, column=0, sticky=tk.EW, padx=(22, 0), pady=(0, PAD_M))
        bind_wrap(lbl_ra_hint)

        rb_sk = ttk.Radiobutton(
            ret_lf, text=RETURN_MODE_LABELS["return_stationkeep"],
            value="return_stationkeep", variable=self.var_return_mode,
            command=self._on_return_mode_radio,
        )
        rb_sk.grid(row=2, column=0, sticky=tk.W)
        lbl_sk_hint = ttk.Label(
            ret_lf,
            text="Next trial starts where the last ended (bounded walk). Pause glides to home; Resume returns to paused offset.",
            foreground=HINT_FG,
        )
        lbl_sk_hint.grid(row=3, column=0, sticky=tk.EW, padx=(22, 0), pady=(0, PAD_S))
        bind_wrap(lbl_sk_hint)

        # Stationkeep Bounds sub-frame — shown/hidden with grid()/grid_remove()
        self.sk_frame = ttk.LabelFrame(ret_lf, text="Stationkeep Bounds", padding=PAD_M)
        self.sk_frame.grid(row=4, column=0, sticky=tk.EW, pady=(PAD_S, 0))
        self.sk_frame.columnconfigure(1, weight=1)

        ttk.Label(self.sk_frame, text="Workspace margin:").grid(row=0, column=0, sticky=tk.W, padx=(0, PAD_M), pady=PAD_S)
        sp_margin = ttk.Spinbox(self.sk_frame, from_=10, to=80, increment=5, textvariable=self.var_sk_margin, width=7)
        sp_margin.grid(row=0, column=1, sticky=tk.W, pady=PAD_S)
        ttk.Label(self.sk_frame, text="mm", foreground=HINT_FG).grid(row=0, column=2, sticky=tk.W, padx=(PAD_S, 0))
        Tooltip(sp_margin, "Minimum safety buffer inside the measured hexapod reachability envelope.")

        ttk.Label(self.sk_frame, text="Center bias:").grid(row=1, column=0, sticky=tk.W, padx=(0, PAD_M), pady=PAD_S)
        scl_bias = ttk.Scale(
            self.sk_frame, from_=0.0, to=1.0, variable=self.var_sk_bias,
            orient=tk.HORIZONTAL, command=self._on_sk_bias_slide,
        )
        scl_bias.grid(row=1, column=1, sticky=tk.EW, pady=PAD_S)
        self.lbl_sk_bias_val = ttk.Label(self.sk_frame, text="0.00", width=5, anchor=tk.E)
        self.lbl_sk_bias_val.grid(row=1, column=2, sticky=tk.E, padx=(PAD_S, 0))
        Tooltip(scl_bias, "0.00 = uniform random walk; higher values gently pull steps back toward home.")

        ttk.Label(self.sk_frame, text="Max same-dir run:").grid(row=2, column=0, sticky=tk.W, padx=(0, PAD_M), pady=PAD_S)
        sp_run = ttk.Spinbox(self.sk_frame, from_=0, to=10, increment=1, textvariable=self.var_sk_max_consec, width=7)
        sp_run.grid(row=2, column=1, sticky=tk.W, pady=PAD_S)
        ttk.Label(self.sk_frame, text="trials (0 = off)", foreground=HINT_FG).grid(row=2, column=2, sticky=tk.W, padx=(PAD_S, 0))
        Tooltip(sp_run, "Limit consecutive perturbations in the exact same axis and direction (0 = no cap).")

        # Conditional feedback window row (shown only when any block enables post-trial grade feedback)
        self.sk_fb_frame = ttk.Frame(self.sk_frame)
        self.sk_fb_frame.grid(row=3, column=0, columnspan=3, sticky=tk.EW, pady=(PAD_S, 0))
        self.sk_fb_frame.columnconfigure(1, weight=1)

        ttk.Label(self.sk_fb_frame, text="Post-trial feedback window:").grid(
            row=0, column=0, sticky=tk.W, padx=(0, PAD_M), pady=PAD_S
        )
        sp_fb = ttk.Spinbox(
            self.sk_fb_frame, from_=0.0, to=5.0, increment=0.1, format="%.1f",
            textvariable=self.var_sk_fb_win, width=7,
        )
        sp_fb.grid(row=0, column=1, sticky=tk.W, pady=PAD_S)
        ttk.Label(self.sk_fb_frame, text="s", foreground=HINT_FG).grid(row=0, column=2, sticky=tk.W, padx=(PAD_S, 0))
        Tooltip(sp_fb, "Minimum PRE_COP dwell before next Beep 1 so spoken trial grades finish cleanly.")

        self.lbl_sk_fb_hint = ttk.Label(
            self.sk_fb_frame,
            text="Speech must finish ≥ 0.3 s before next Beep 1.",
            foreground=HINT_FG,
        )
        self.lbl_sk_fb_hint.grid(row=1, column=0, columnspan=3, sticky=tk.EW, pady=(0, PAD_S))
        bind_wrap(self.lbl_sk_fb_hint)

        # ---- Right 1: Trial Defaults (clean 3-col label / entry / unit grid) ----
        def_lf = ttk.LabelFrame(right, text="Trial Defaults", padding=PAD_M)
        def_lf.grid(row=0, column=0, sticky=tk.EW, pady=(0, PAD_L))
        def_lf.columnconfigure(1, weight=1)

        def_rows = [
            ("Peak speed:", self.var_def_speed, "mm/s", "Default perturbation peak speed when a template leaves speed blank."),
            ("CoP stable time:", self.var_def_stable, "s", "Continuous quiet-CoP duration required before perturbation / recovery."),
            ("CoP radius:", self.var_def_radius, "mm", "Allowed CoP distance from baseline centre."),
            ("CoP SD:", self.var_def_sd, "mm", "Allowed rolling CoP standard deviation."),
            ("Max recovery wait:", self.var_def_maxwait, "s", "Timeout for WAIT_COP recovery before advancing (0 = no timeout)."),
        ]
        for r_i, (lbl, var, unit, tip) in enumerate(def_rows):
            ttk.Label(def_lf, text=lbl).grid(row=r_i, column=0, sticky=tk.W, padx=(0, PAD_M), pady=PAD_S)
            ent = ttk.Entry(def_lf, textvariable=var, width=10)
            ent.grid(row=r_i, column=1, sticky=tk.W, pady=PAD_S)
            ttk.Label(def_lf, text=unit, foreground=HINT_FG).grid(row=r_i, column=2, sticky=tk.W, padx=(PAD_S, 0), pady=PAD_S)
            Tooltip(ent, tip)

        # ---- Right 2: Global Audio Cues (Metadata) ----
        cue_lf = ttk.LabelFrame(right, text="Global Audio Cues (Metadata)", padding=PAD_M)
        cue_lf.grid(row=1, column=0, sticky=tk.EW)
        cue_lf.columnconfigure(1, weight=1)

        chk_en = ttk.Checkbutton(
            cue_lf, text="Enable protocol-wide audio cue defaults",
            variable=self.var_cues_enabled, command=self._on_cues_toggle,
        )
        chk_en.grid(row=0, column=0, columnspan=3, sticky=tk.W, pady=(0, PAD_S))

        self.cue_details_frame = ttk.Frame(cue_lf)
        self.cue_details_frame.grid(row=1, column=0, columnspan=3, sticky=tk.EW)

        ttk.Label(self.cue_details_frame, text="Beeps:").grid(row=0, column=0, sticky=tk.W, padx=(0, PAD_S), pady=PAD_S)
        self.ent_cues_beeps = ttk.Spinbox(self.cue_details_frame, from_=0, to=10, textvariable=self.var_cues_beeps, width=6)
        self.ent_cues_beeps.grid(row=0, column=1, sticky=tk.W, padx=(0, PAD_L), pady=PAD_S)

        ttk.Label(self.cue_details_frame, text="Interval:").grid(row=0, column=2, sticky=tk.W, padx=(0, PAD_S), pady=PAD_S)
        self.ent_cues_interval = ttk.Entry(self.cue_details_frame, textvariable=self.var_cues_interval, width=6)
        self.ent_cues_interval.grid(row=0, column=3, sticky=tk.W, padx=(0, PAD_S), pady=PAD_S)
        ttk.Label(self.cue_details_frame, text="s", foreground=HINT_FG).grid(row=0, column=4, sticky=tk.W, pady=PAD_S)

        self.chk_cues_wn = ttk.Checkbutton(
            self.cue_details_frame, text="White noise masking",
            variable=self.var_cues_whitenoise,
        )
        self.chk_cues_wn.grid(row=1, column=0, columnspan=5, sticky=tk.W, pady=(PAD_S, 0))

    def _build_status_bar(self, parent: ttk.Frame) -> None:
        """Bottom status bar: wrappable 2-line validation summary + default folder on right."""
        ttk.Separator(parent, orient=tk.HORIZONTAL).pack(fill=tk.X, pady=(0, PAD_S))
        bar = ttk.Frame(parent)
        bar.pack(fill=tk.X)
        bar.columnconfigure(0, weight=1)

        self.lbl_status = ttk.Label(bar, text="Ready", font=self._font_bold, justify=tk.LEFT)
        self.lbl_status.grid(row=0, column=0, sticky=tk.EW, padx=(0, PAD_M))
        bind_wrap(self.lbl_status)
        self._status_tooltip = Tooltip(self.lbl_status, "")

        folder_str = str(protocol.default_protocol_dir(create=False))
        short_folder = folder_str if len(folder_str) <= 38 else "…" + folder_str[-37:]
        lbl_dir = ttk.Label(bar, text=f"Folder: {short_folder}", foreground=HINT_FG)
        lbl_dir.grid(row=0, column=1, sticky=tk.E)
        Tooltip(lbl_dir, f"Default protocol folder:\n{folder_str}")

    def _build_trial_types_pane(self, parent: ttk.Frame) -> None:
        """Master/detail Trial Types tab: searchable table on left, 1-field-per-row editor on right."""
        parent.columnconfigure(0, weight=3)
        parent.columnconfigure(1, weight=0, minsize=310)
        parent.rowconfigure(0, weight=1)

        # Left: Quick-Add bar + Treeview with both scrollbars
        left = ttk.Frame(parent)
        left.grid(row=0, column=0, sticky=tk.NSEW, padx=(0, PAD_L))
        left.rowconfigure(1, weight=1)
        left.columnconfigure(0, weight=1)

        quick_row = ttk.Frame(left)
        quick_row.grid(row=0, column=0, sticky=tk.EW, pady=(0, PAD_M))
        ttk.Label(quick_row, text="Quick Add:").pack(side=tk.LEFT, padx=(0, PAD_S))
        cb_q = ttk.Combobox(
            quick_row, textvariable=self.var_tt_quick, values=list(QUICK_TEMPLATES.keys()),
            state="readonly", width=22,
        )
        cb_q.pack(side=tk.LEFT, padx=(0, PAD_S), fill=tk.X, expand=True)
        btn_qa = ttk.Button(quick_row, text="+ Add", command=self._on_tt_quick_add)
        btn_qa.pack(side=tk.LEFT, padx=(0, PAD_S))
        btn_sw = ttk.Button(quick_row, text="+ Mag Sweep...", command=self._on_tt_mag_sweep)
        btn_sw.pack(side=tk.LEFT)
        Tooltip(btn_sw, "Add multiple perturbation magnitudes at once (optionally ± both directions).")

        tree_wrap = ttk.Frame(left)
        tree_wrap.grid(row=1, column=0, sticky=tk.NSEW)
        tree_wrap.rowconfigure(0, weight=1)
        tree_wrap.columnconfigure(0, weight=1)

        cols = ("label", "axis", "dist", "speed", "dur", "accel_g")
        self.tt_tree = ttk.Treeview(tree_wrap, columns=cols, show="headings", selectmode="browse")
        headers = [
            ("label", "Name", 160, 120, True, tk.W),
            ("axis", "Axis", 56, 48, False, tk.CENTER),
            ("dist", "Dist (mm)", 68, 56, False, tk.E),
            ("speed", "Speed", 62, 52, False, tk.E),
            ("dur", "Dur (s)", 58, 50, False, tk.E),
            ("accel_g", "Peak G", 58, 50, False, tk.E),
        ]
        for cid, text, width, minw, stretch, anchor in headers:
            self.tt_tree.heading(cid, text=text)
            self.tt_tree.column(cid, width=width, minwidth=minw, stretch=stretch, anchor=anchor)
        self.tt_tree.tag_configure("invalid", background="#fdecea", foreground=ERR_FG)

        ysb = ttk.Scrollbar(tree_wrap, orient=tk.VERTICAL, command=self.tt_tree.yview)
        xsb = ttk.Scrollbar(tree_wrap, orient=tk.HORIZONTAL, command=self.tt_tree.xview)
        self.tt_tree.configure(yscrollcommand=ysb.set, xscrollcommand=xsb.set)
        self.tt_tree.grid(row=0, column=0, sticky=tk.NSEW)
        ysb.grid(row=0, column=1, sticky=tk.NS)
        xsb.grid(row=1, column=0, sticky=tk.EW)
        self.tt_tree.bind("<<TreeviewSelect>>", self._on_tt_select)

        # Right: scrollable single-column form so buttons never clip vertically
        right_sf = ScrollableFrame(parent, padding=0)
        right_sf.grid(row=0, column=1, sticky=tk.NSEW)
        right_sf.inner.columnconfigure(0, weight=1)

        form = ttk.LabelFrame(right_sf.inner, text="Edit / Add Template", padding=PAD_M)
        form.grid(row=0, column=0, sticky=tk.EW)
        form.columnconfigure(1, weight=1)

        ttk.Label(form, text="Label:").grid(row=0, column=0, sticky=tk.W, padx=(0, PAD_M), pady=PAD_S)
        ttk.Entry(form, textvariable=self.var_tt_label).grid(
            row=0, column=1, columnspan=2, sticky=tk.EW, pady=PAD_S
        )

        ttk.Label(form, text="Axis:").grid(row=1, column=0, sticky=tk.W, padx=(0, PAD_M), pady=PAD_S)
        ttk.Combobox(
            form, textvariable=self.var_tt_axis, values=["surge", "sway"],
            state="readonly", width=12,
        ).grid(row=1, column=1, sticky=tk.W, pady=PAD_S)

        ttk.Label(form, text="Distance:").grid(row=2, column=0, sticky=tk.W, padx=(0, PAD_M), pady=PAD_S)
        ttk.Entry(form, textvariable=self.var_tt_dist, width=12).grid(row=2, column=1, sticky=tk.W, pady=PAD_S)
        ttk.Label(form, text="mm (+Ant / +Right)", foreground=HINT_FG).grid(row=2, column=2, sticky=tk.W, padx=(PAD_S, 0), pady=PAD_S)

        ttk.Label(form, text="Peak Speed:").grid(row=3, column=0, sticky=tk.W, padx=(0, PAD_M), pady=PAD_S)
        ent_spd = ttk.Entry(form, textvariable=self.var_tt_speed, width=12)
        ent_spd.grid(row=3, column=1, sticky=tk.W, pady=PAD_S)
        ttk.Label(form, text="mm/s", foreground=HINT_FG).grid(row=3, column=2, sticky=tk.W, padx=(PAD_S, 0), pady=PAD_S)
        Tooltip(ent_spd, "Leave blank to inherit Protocol Default peak speed.")

        # Dynamic safe range for current Home Location
        self.lbl_tt_limits = ttk.Label(form, text="", foreground=HINT_FG, justify=tk.LEFT)
        self.lbl_tt_limits.grid(row=4, column=0, columnspan=3, sticky=tk.EW, pady=(PAD_M, PAD_S))
        bind_wrap(self.lbl_tt_limits)

        # Live kinematics / safety feedback card
        kin_box = tk.Frame(form, bg="#f8fafc", highlightbackground="#cbd5e1", highlightthickness=1, padx=PAD_M, pady=PAD_S)
        kin_box.grid(row=5, column=0, columnspan=3, sticky=tk.EW, pady=(PAD_S, PAD_M))
        self.lbl_tt_kin = tk.Label(kin_box, text="", bg="#f8fafc", fg=OK_FG, justify=tk.LEFT, anchor=tk.W, font=self._font_body)
        self.lbl_tt_kin.pack(fill=tk.X)
        bind_wrap(self.lbl_tt_kin)

        # Action buttons (Delete isolated on the right to avoid mis-clicks)
        btns = ttk.Frame(form)
        btns.grid(row=6, column=0, columnspan=3, sticky=tk.EW)
        ttk.Button(btns, text="Add New", command=self._on_tt_add).pack(side=tk.LEFT, padx=(0, PAD_S))
        ttk.Button(btns, text="Update", command=self._on_tt_update).pack(side=tk.LEFT, padx=(0, PAD_S))
        ttk.Button(btns, text="Duplicate", command=self._on_tt_duplicate).pack(side=tk.LEFT, padx=(0, PAD_S))
        btn_del = ttk.Button(btns, text="Delete", command=self._on_tt_delete)
        btn_del.pack(side=tk.RIGHT)
        Tooltip(btn_del, "Remove the selected trial template from all blocks.")

    def _build_blocks_pane(self, parent: ttk.Frame) -> None:
        """Blocks tab: clickable color-coded Flow Cards on left, scrollable grouped editor on right."""
        parent.columnconfigure(0, weight=0, minsize=255)
        parent.columnconfigure(1, weight=1)
        parent.rowconfigure(0, weight=1)

        # ---- Left: Block actions + Flow Cards list ----
        left = ttk.Frame(parent)
        left.grid(row=0, column=0, sticky=tk.NSEW, padx=(0, PAD_L))
        left.rowconfigure(2, weight=1)
        left.columnconfigure(0, weight=1)

        row_a = ttk.Frame(left)
        row_a.grid(row=0, column=0, sticky=tk.EW, pady=(0, PAD_S))
        btn_add = ttk.Button(row_a, text="+ Block", command=self._on_blk_add)
        btn_add.pack(side=tk.LEFT, padx=(0, PAD_S), fill=tk.X, expand=True)
        Tooltip(btn_add, "Append a new experiment block.")
        btn_qs = ttk.Button(row_a, text="+ Quiet Stance...", command=self._on_add_quiet_stance_block)
        btn_qs.pack(side=tk.LEFT, fill=tk.X, expand=True)
        Tooltip(btn_qs, "Add a 0-mm baseline quiet-standing recording block.")

        row_b = ttk.Frame(left)
        row_b.grid(row=1, column=0, sticky=tk.EW, pady=(0, PAD_M))
        btn_dup = ttk.Button(row_b, text="Dup", width=5, command=self._on_blk_duplicate)
        btn_dup.pack(side=tk.LEFT, padx=(0, PAD_S))
        Tooltip(btn_dup, "Duplicate selected block.")
        btn_up = ttk.Button(row_b, text="▲", width=3, command=lambda: self._on_blk_move(-1))
        btn_up.pack(side=tk.LEFT, padx=(0, PAD_S))
        Tooltip(btn_up, "Move selected block earlier.")
        btn_dn = ttk.Button(row_b, text="▼", width=3, command=lambda: self._on_blk_move(1))
        btn_dn.pack(side=tk.LEFT, padx=(0, PAD_S))
        Tooltip(btn_dn, "Move selected block later.")
        btn_del = ttk.Button(row_b, text="Delete", command=self._on_blk_delete)
        btn_del.pack(side=tk.RIGHT)
        Tooltip(btn_del, "Delete selected block.")

        flow_wrap = ttk.Frame(left)
        flow_wrap.grid(row=2, column=0, sticky=tk.NSEW)
        flow_wrap.rowconfigure(0, weight=1)
        flow_wrap.columnconfigure(0, weight=1)

        self.flow_canvas = tk.Canvas(
            flow_wrap, bg="#ffffff", width=240,
            highlightthickness=1, highlightbackground="#cbd5e1",
        )
        flow_sb = ttk.Scrollbar(flow_wrap, orient=tk.VERTICAL, command=self.flow_canvas.yview)
        self.flow_inner = ttk.Frame(self.flow_canvas)
        self._flow_win = self.flow_canvas.create_window((0, 0), window=self.flow_inner, anchor=tk.NW)
        self.flow_canvas.configure(yscrollcommand=flow_sb.set)
        self.flow_canvas.grid(row=0, column=0, sticky=tk.NSEW)
        flow_sb.grid(row=0, column=1, sticky=tk.NS)
        self.flow_inner.bind("<Configure>", lambda _e: self.flow_canvas.configure(scrollregion=self.flow_canvas.bbox("all")))
        self.flow_canvas.bind("<Configure>", lambda e: self.flow_canvas.itemconfigure(self._flow_win, width=e.width))

        # ---- Right: Scrollable Selected Block Configuration ----
        right_sf = ScrollableFrame(parent, padding=(0, 0, PAD_S, 0))
        right_sf.grid(row=0, column=1, sticky=tk.NSEW)
        ed = right_sf.inner
        ed.columnconfigure(0, weight=1)

        # 1. Identity
        id_lf = ttk.LabelFrame(ed, text="Block Identity", padding=PAD_M)
        id_lf.grid(row=0, column=0, sticky=tk.EW, pady=(0, PAD_M))
        id_lf.columnconfigure(1, weight=1)

        ttk.Label(id_lf, text="Block Name:").grid(row=0, column=0, sticky=tk.W, padx=(0, PAD_M), pady=PAD_S)
        ttk.Entry(id_lf, textvariable=self.var_blk_name).grid(row=0, column=1, sticky=tk.EW, pady=PAD_S)

        ttk.Label(id_lf, text="Condition:").grid(row=1, column=0, sticky=tk.W, padx=(0, PAD_M), pady=PAD_S)
        ttk.Entry(id_lf, textvariable=self.var_blk_cond).grid(row=1, column=1, sticky=tk.EW, pady=PAD_S)

        # 2. Order & Return Mode
        ord_lf = ttk.LabelFrame(ed, text="Trial Ordering & Return", padding=PAD_M)
        ord_lf.grid(row=1, column=0, sticky=tk.EW, pady=(0, PAD_M))
        ord_lf.columnconfigure(1, weight=1)

        ttk.Label(ord_lf, text="Order Mode:").grid(row=0, column=0, sticky=tk.W, padx=(0, PAD_M), pady=PAD_S)
        ttk.Combobox(
            ord_lf, textvariable=self.var_blk_order, values=list(ORDER_LABELS.values()),
            state="readonly",
        ).grid(row=0, column=1, sticky=tk.EW, pady=PAD_S)

        ttk.Label(ord_lf, text="Return Mode:").grid(row=1, column=0, sticky=tk.W, padx=(0, PAD_M), pady=PAD_S)
        cb_ret = ttk.Combobox(
            ord_lf, textvariable=self.var_blk_return_mode, values=list(RETURN_MODE_LABELS.values()),
            state="readonly",
        )
        cb_ret.grid(row=1, column=1, sticky=tk.EW, pady=PAD_S)
        Tooltip(cb_ret, "Override Return Always vs Stationkeep for this block (bounds are configured on the Setup tab).")

        # 3. Pre-Trial Delay (conditional fields shown/removed via grid_remove)
        del_lf = ttk.LabelFrame(ed, text="Pre-Trial Delay", padding=PAD_M)
        del_lf.grid(row=2, column=0, sticky=tk.EW, pady=(0, PAD_M))
        del_lf.columnconfigure(1, weight=1)

        ttk.Label(del_lf, text="Delay Mode:").grid(row=0, column=0, sticky=tk.W, padx=(0, PAD_M), pady=PAD_S)
        ttk.Combobox(
            del_lf, textvariable=self.var_blk_delay_mode, values=list(DELAY_LABELS.values()),
            state="readonly",
        ).grid(row=0, column=1, sticky=tk.EW, pady=PAD_S)

        self._delay_fixed_row = ttk.Frame(del_lf)
        self._delay_fixed_row.grid(row=1, column=0, columnspan=2, sticky=tk.EW, pady=(PAD_S, 0))
        ttk.Label(self._delay_fixed_row, text="Fixed Delay (s):").grid(row=0, column=0, sticky=tk.W, padx=(0, PAD_M), pady=PAD_S)
        self.ent_blk_delay_s = ttk.Entry(self._delay_fixed_row, textvariable=self.var_blk_delay_s, width=9)
        self.ent_blk_delay_s.grid(row=0, column=1, sticky=tk.W, pady=PAD_S)

        self._delay_range_row = ttk.Frame(del_lf)
        self._delay_range_row.grid(row=2, column=0, columnspan=2, sticky=tk.EW, pady=(PAD_S, 0))
        ttk.Label(self._delay_range_row, text="Min (s):").grid(row=0, column=0, sticky=tk.W, padx=(0, PAD_S), pady=PAD_S)
        self.ent_blk_delay_min = ttk.Entry(self._delay_range_row, textvariable=self.var_blk_delay_min, width=8)
        self.ent_blk_delay_min.grid(row=0, column=1, sticky=tk.W, padx=(0, PAD_L), pady=PAD_S)
        ttk.Label(self._delay_range_row, text="Max / Cap (s):").grid(row=0, column=2, sticky=tk.W, padx=(0, PAD_S), pady=PAD_S)
        self.ent_blk_delay_max = ttk.Entry(self._delay_range_row, textvariable=self.var_blk_delay_max, width=8)
        self.ent_blk_delay_max.grid(row=0, column=3, sticky=tk.W, pady=PAD_S)

        self._delay_exp_row = ttk.Frame(del_lf)
        self._delay_exp_row.grid(row=3, column=0, columnspan=2, sticky=tk.EW)
        ttk.Label(self._delay_exp_row, text="Median (s):").grid(row=0, column=0, sticky=tk.W, padx=(0, PAD_S), pady=PAD_S)
        self.ent_blk_delay_median = ttk.Entry(self._delay_exp_row, textvariable=self.var_blk_delay_median, width=8)
        self.ent_blk_delay_median.grid(row=0, column=1, sticky=tk.W, padx=(0, PAD_L), pady=PAD_S)
        ttk.Label(self._delay_exp_row, text="λ (1/s):").grid(row=0, column=2, sticky=tk.W, padx=(0, PAD_S), pady=PAD_S)
        self.ent_blk_delay_lambda = ttk.Entry(self._delay_exp_row, textvariable=self.var_blk_delay_lambda, width=8)
        self.ent_blk_delay_lambda.grid(row=0, column=3, sticky=tk.W, pady=PAD_S)

        self._delay_norm_row = ttk.Frame(del_lf)
        self._delay_norm_row.grid(row=4, column=0, columnspan=2, sticky=tk.EW)
        ttk.Label(self._delay_norm_row, text="Mean (s):").grid(row=0, column=0, sticky=tk.W, padx=(0, PAD_S), pady=PAD_S)
        self.ent_blk_delay_mean = ttk.Entry(self._delay_norm_row, textvariable=self.var_blk_delay_mean, width=8)
        self.ent_blk_delay_mean.grid(row=0, column=1, sticky=tk.W, padx=(0, PAD_L), pady=PAD_S)
        ttk.Label(self._delay_norm_row, text="SD (s):").grid(row=0, column=2, sticky=tk.W, padx=(0, PAD_S), pady=PAD_S)
        self.ent_blk_delay_sd = ttk.Entry(self._delay_norm_row, textvariable=self.var_blk_delay_sd, width=8)
        self.ent_blk_delay_sd.grid(row=0, column=3, sticky=tk.W, pady=PAD_S)

        self.lbl_blk_delay_info = ttk.Label(del_lf, text="", foreground=HINT_FG, justify=tk.LEFT)
        self.lbl_blk_delay_info.grid(row=5, column=0, columnspan=2, sticky=tk.EW, pady=(PAD_S, 0))
        bind_wrap(self.lbl_blk_delay_info)

        # 4. Audio Cues & Post-Trial Feedback (3 clean short rows, zero right-edge clipping)
        cue_lf = ttk.LabelFrame(ed, text="Audio Cues & Post-Trial Feedback", padding=PAD_M)
        cue_lf.grid(row=3, column=0, sticky=tk.EW, pady=(0, PAD_M))
        cue_lf.columnconfigure(1, weight=1)

        r_beep = ttk.Frame(cue_lf)
        r_beep.grid(row=0, column=0, columnspan=2, sticky=tk.EW, pady=PAD_S)
        ttk.Label(r_beep, text="Warning Beeps:").grid(row=0, column=0, sticky=tk.W, padx=(0, PAD_S))
        self.cb_blk_beeps = ttk.Combobox(
            r_beep, textvariable=self.var_blk_beeps, values=("0", "1", "2", "3", "4"),
            state="readonly", width=4,
        )
        self.cb_blk_beeps.grid(row=0, column=1, sticky=tk.W, padx=(0, PAD_L))
        self._lbl_beep_gap = ttk.Label(r_beep, text="Beep Gap (s):")
        self._lbl_beep_gap.grid(row=0, column=2, sticky=tk.W, padx=(0, PAD_S))
        self.ent_blk_beep_gap = ttk.Entry(r_beep, textvariable=self.var_blk_beep_gap, width=7)
        self.ent_blk_beep_gap.grid(row=0, column=3, sticky=tk.W)

        r_voice = ttk.Frame(cue_lf)
        r_voice.grid(row=1, column=0, columnspan=2, sticky=tk.EW, pady=PAD_S)
        r_voice.columnconfigure(2, weight=1)
        ttk.Label(r_voice, text="Voice Cue:").grid(row=0, column=0, sticky=tk.W, padx=(0, PAD_S))
        self.cb_blk_voice_mode = ttk.Combobox(
            r_voice, textvariable=self.var_blk_voice_mode, values=VOICE_CUE_MODES,
            state="readonly", width=15,
        )
        self.cb_blk_voice_mode.grid(row=0, column=1, sticky=tk.W, padx=(0, PAD_S))
        self.ent_blk_voice_custom = ttk.Entry(r_voice, textvariable=self.var_blk_voice_custom)
        self.ent_blk_voice_custom.grid(row=0, column=2, sticky=tk.EW)

        self.chk_blk_grade = ttk.Checkbutton(
            cue_lf, text="Speak post-trial balance grade",
            variable=self.var_blk_grade_feedback,
        )
        self.chk_blk_grade.grid(row=2, column=0, columnspan=2, sticky=tk.W, pady=(PAD_S, 0))

        # 5. Repetitions per Trial Type (natural height inside the outer scrollable editor)
        cnt_lf = ttk.LabelFrame(ed, text="Repetitions per Trial Type in this Block", padding=PAD_M)
        cnt_lf.grid(row=4, column=0, sticky=tk.EW)
        cnt_lf.columnconfigure(0, weight=1)
        self.cnt_inner = ttk.Frame(cnt_lf)
        self.cnt_inner.grid(row=0, column=0, sticky=tk.EW)
        self.cnt_inner.columnconfigure(0, weight=1)

    def _redraw_block_flow(self) -> None:
        """Rebuild the clickable color-coded sequential block flow cards on the left of Blocks tab."""
        for child in self.flow_inner.winfo_children():
            child.destroy()

        if not self.blocks:
            ttk.Label(
                self.flow_inner,
                text="No blocks yet.\nClick '+ Block' or '+ Quiet Stance...'",
                foreground=HINT_FG, justify=tk.CENTER,
            ).pack(pady=24, padx=PAD_M)
            return

        defs, _ = self._collect_defaults()
        by_id = {tt["id"]: tt for tt in self.trial_types}
        for idx, blk in enumerate(self.blocks):
            card_bg, accent, _tint = BLOCK_PALETTE[idx % len(BLOCK_PALETTE)]
            is_sel = (idx == self.selected_blk_idx)
            counts = blk.get("counts") or {}
            n_trials = sum(max(0, int(v)) for v in counts.values())
            is_sk = normalize_return_mode(blk.get("return_mode")) == "return_stationkeep"

            # Quick estimated block duration
            est_s = 0.0
            for tid, cnt in counts.items():
                c = max(0, int(cnt))
                if c <= 0:
                    continue
                tt = by_id.get(tid, {})
                d = abs(float(tt.get("distance_mm", 0.0)))
                spd = float(tt.get("peak_speed_mm_s") or defs.get("peak_speed_mm_s", 150.0))
                settle = float(tt.get("thresh_seconds_cop_stable") or defs.get("thresh_seconds_cop_stable", 1.0))
                dm = blk.get("delay_mode", "none")
                if dm == "fixed":
                    d_avg = float(blk.get("delay_s", 0.5))
                elif dm == "random_exponential":
                    try:
                        lo_e, hi_e, _med_e, lam_e = protocol.resolve_exp_delay_params(blk)
                        d_avg = protocol.truncated_exp_mean(lo_e, hi_e, lam_e)
                    except Exception:
                        d_avg = float(blk.get("delay_median_s", 1.5))
                elif dm == "random_normal":
                    lo_n = float(blk.get("delay_min_s", 0.5))
                    hi_n = float(blk.get("delay_max_s", 4.0))
                    d_avg = min(hi_n, max(lo_n, float(blk.get("delay_mean_s", 0.5 * (lo_n + hi_n)))))
                elif dm == "random_uniform":
                    d_avg = 0.5 * (float(blk.get("delay_min_s", 0.5)) + float(blk.get("delay_max_s", 4.0)))
                else:
                    d_avg = 0.0
                mv = protocol.estimate_move_kinematics(d, spd)["duration_s"] if d > 0 else 0.0
                ret = 0.0 if is_sk else (protocol.estimate_move_kinematics(d, 100.0)["duration_s"] if d > 0 else 0.0)
                est_s += c * (d_avg + mv + settle + ret)

            outer = tk.Frame(
                self.flow_inner,
                bg=accent if is_sel else "#cbd5e1",
                bd=0,
                padx=2 if is_sel else 1,
                pady=2 if is_sel else 1,
                cursor="hand2",
            )
            outer.pack(fill=tk.X, padx=PAD_S, pady=(PAD_S if idx == 0 else 2, 2))

            card = tk.Frame(outer, bg=card_bg, bd=0)
            card.pack(fill=tk.X)

            stripe = tk.Frame(card, bg=accent, width=6)
            stripe.pack(side=tk.LEFT, fill=tk.Y)

            body = tk.Frame(card, bg=card_bg, padx=PAD_M, pady=PAD_S)
            body.pack(side=tk.LEFT, fill=tk.X, expand=True)

            bname = blk.get("name") or f"Block {idx + 1}"
            order_short = {
                "predictable_blocked": "Predictable",
                "unpredictable_random": "Random",
                "unpredictable_pseudo": "Random",
                "alternating": "Alternating",
            }.get(blk.get("order_mode", ""), blk.get("order_mode", ""))

            lbl1 = tk.Label(
                body,
                text=f"{idx + 1}. {bname}",
                bg=card_bg, fg=accent, font=self._font_bold, anchor=tk.W,
            )
            lbl1.pack(fill=tk.X)

            sk_tag = " · Stationkeep" if is_sk else ""
            meta_txt = f"{n_trials} trial{'s' if n_trials != 1 else ''} · ~{est_s:.0f} s · {order_short}{sk_tag}"
            lbl2 = tk.Label(
                body, text=meta_txt, bg=card_bg, fg="#1e293b",
                font=self._font_body, anchor=tk.W, justify=tk.LEFT,
            )
            lbl2.pack(fill=tk.X)
            bind_wrap(lbl2, pad=4, min_px=120)

            cue_tags = []
            blk_beeps = int(blk.get("beeps") or 0)
            if blk_beeps > 0:
                cue_tags.append(f"{blk_beeps} beep{'s' if blk_beeps != 1 else ''}")
            blk_vc = str(blk.get("voice_cue") or "").strip()
            if blk_vc:
                cue_tags.append("voice:auto" if blk_vc.lower() == "auto" else f"voice:{blk_vc[:12]}")
            if blk.get("grade_feedback"):
                cue_tags.append("grade")
            cue_suffix = (" | " + ", ".join(cue_tags)) if cue_tags else ""
            cond = str(blk.get("condition") or "").strip()
            delay_txt = f"Delay: {format_block_delay(blk)}{cue_suffix}" + (f" | {cond}" if cond else "")
            lbl3 = tk.Label(
                body, text=delay_txt, bg=card_bg, fg=HINT_FG,
                font=self._font_body, anchor=tk.W, justify=tk.LEFT,
            )
            lbl3.pack(fill=tk.X)
            bind_wrap(lbl3, pad=4, min_px=120)

            def _select_this(_ev=None, bi=idx):
                self._select_block(bi)

            for w in (outer, card, stripe, body, lbl1, lbl2, lbl3):
                w.bind("<Button-1>", _select_this)

            if idx < len(self.blocks) - 1:
                tk.Label(
                    self.flow_inner, text="↓", bg="#ffffff", fg="#64748b",
                    font=self._font_bold,
                ).pack(pady=0)

    def _build_preview_pane(self, parent: ttk.Frame) -> None:
        """Right-hand live Preview notebook: Workspace, Timeline, Velocity, Trial Table, JSON."""
        bar = ttk.Frame(parent)
        bar.pack(fill=tk.X, pady=(0, PAD_S))

        ttk.Label(bar, text="Live Preview", font=self._font_heading).pack(side=tk.LEFT)
        btn_reshuf = ttk.Button(bar, text="Reshuffle (Seed + 1)", command=self._on_reshuffle)
        btn_reshuf.pack(side=tk.RIGHT)
        Tooltip(btn_reshuf, "Increment seed by 1 to sample a fresh trial order, delays, and walk.")
        btn_reb = ttk.Button(bar, text="Rebuild", command=self._on_rebuild)
        btn_reb.pack(side=tk.RIGHT, padx=(0, PAD_S))

        self.nb = ttk.Notebook(parent)
        self.nb.pack(fill=tk.BOTH, expand=True)
        self.nb.bind("<<NotebookTabChanged>>", self._on_tab_changed)

        # Tab 0: 2D Workspace Footprint (pure tk.Canvas — never writes PNG to disk)
        tab_ws = ttk.Frame(self.nb, padding=PAD_S)
        self.nb.add(tab_ws, text="Workspace")
        self._tab_ws = tab_ws
        tab_ws.rowconfigure(1, weight=1)
        tab_ws.columnconfigure(0, weight=1)

        ws_leg = ttk.Frame(tab_ws)
        ws_leg.grid(row=0, column=0, sticky=tk.EW, pady=(0, PAD_S))
        for swatch, lbl in [
            ("#0284c7", "Reach envelope"),
            ("#0369a1", "Safe margin"),
            ("#475569", "Speedgoat kite"),
            ("#dc2626", "✕ Forced / OOB"),
        ]:
            tk.Label(ws_leg, text="■", fg=swatch, font=self._font_body).pack(side=tk.LEFT, padx=(0, 2))
            ttk.Label(ws_leg, text=lbl, foreground=HINT_FG).pack(side=tk.LEFT, padx=(0, PAD_M))

        self.ws_canvas = tk.Canvas(
            tab_ws, bg="#ffffff", highlightthickness=1, highlightbackground="#cbd5e1",
        )
        self.ws_canvas.grid(row=1, column=0, sticky=tk.NSEW)
        self.ws_canvas.bind("<Configure>", lambda _e: self._redraw_workspace())

        self.lbl_ws_summary = ttk.Label(tab_ws, text="", foreground=HINT_FG, justify=tk.LEFT)
        self.lbl_ws_summary.grid(row=2, column=0, sticky=tk.EW, pady=(PAD_S, 0))
        bind_wrap(self.lbl_ws_summary)

        # Tab 1: Timeline Plot
        tab_plot = ttk.Frame(self.nb, padding=PAD_S)
        self.nb.add(tab_plot, text="Timeline")
        self._tab_plot = tab_plot

        from matplotlib.figure import Figure

        self.fig = Figure(figsize=(6.4, 4.2), dpi=100)
        self.canvas = _create_mpl_canvas(self.fig, master=tab_plot)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # Tab 2: Velocity & Acceleration Profiles
        tab_vel = ttk.Frame(self.nb, padding=PAD_S)
        self.nb.add(tab_vel, text="Velocity")
        self._tab_vel = tab_vel
        self.vel_fig = Figure(figsize=(6.4, 4.2), dpi=100)
        self.vel_canvas = _create_mpl_canvas(self.vel_fig, master=tab_vel)
        self.vel_canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # Tab 3: Trial Table
        tab_tbl = ttk.Frame(self.nb, padding=PAD_S)
        self.nb.add(tab_tbl, text="Trial Table")

        cols = ("num", "block", "label", "axis", "dist", "speed", "delay", "dur", "accel_g")
        self.prev_tree = ttk.Treeview(tab_tbl, columns=cols, show="headings", selectmode="browse")
        headers = [
            ("num", "#", 40, tk.CENTER),
            ("block", "Block", 105, tk.W),
            ("label", "Label", 165, tk.W),
            ("axis", "Axis", 56, tk.CENTER),
            ("dist", "Dist (mm)", 76, tk.E),
            ("speed", "Speed", 70, tk.E),
            ("delay", "Delay (s)", 70, tk.E),
            ("dur", "Dur (s)", 65, tk.E),
            ("accel_g", "Peak (G)", 68, tk.E),
        ]
        for cid, text, width, anchor in headers:
            self.prev_tree.heading(cid, text=text)
            self.prev_tree.column(cid, width=width, minwidth=36, anchor=anchor)
        self.prev_tree.tag_configure("odd", background="#f6f8fa")

        ysb = ttk.Scrollbar(tab_tbl, orient=tk.VERTICAL, command=self.prev_tree.yview)
        xsb = ttk.Scrollbar(tab_tbl, orient=tk.HORIZONTAL, command=self.prev_tree.xview)
        self.prev_tree.configure(yscrollcommand=ysb.set, xscrollcommand=xsb.set)
        self.prev_tree.grid(row=0, column=0, sticky=tk.NSEW)
        ysb.grid(row=0, column=1, sticky=tk.NS)
        xsb.grid(row=1, column=0, sticky=tk.EW)
        tab_tbl.rowconfigure(0, weight=1)
        tab_tbl.columnconfigure(0, weight=1)

        # Tab 4: JSON Preview
        tab_json = ttk.Frame(self.nb, padding=PAD_S)
        self.nb.add(tab_json, text="JSON")

        json_bar = ttk.Frame(tab_json)
        json_bar.pack(fill=tk.X, pady=(0, PAD_S))
        ttk.Label(json_bar, text="Read-only preview of exported protocol JSON:", foreground=HINT_FG).pack(side=tk.LEFT)
        ttk.Button(json_bar, text="Copy JSON", command=self._on_copy_json).pack(side=tk.RIGHT)

        json_wrap = ttk.Frame(tab_json)
        json_wrap.pack(fill=tk.BOTH, expand=True)
        self.txt_json = tk.Text(
            json_wrap, wrap=tk.NONE, state=tk.DISABLED,
            font=self._font_mono, bg="#fafafa", fg="#1e1e1e", relief=tk.SOLID, borderwidth=1,
        )
        jsb_y = ttk.Scrollbar(json_wrap, orient=tk.VERTICAL, command=self.txt_json.yview)
        jsb_x = ttk.Scrollbar(json_wrap, orient=tk.HORIZONTAL, command=self.txt_json.xview)
        self.txt_json.configure(yscrollcommand=jsb_y.set, xscrollcommand=jsb_x.set)
        self.txt_json.grid(row=0, column=0, sticky=tk.NSEW)
        jsb_y.grid(row=0, column=1, sticky=tk.NS)
        jsb_x.grid(row=1, column=0, sticky=tk.EW)
        json_wrap.rowconfigure(0, weight=1)
        json_wrap.columnconfigure(0, weight=1)

    def _bind_traces(self) -> None:
        # Global settings trigger live preview rebuild
        for var in (
            self.var_name, self.var_seed, self.var_desc,
            self.var_def_speed, self.var_def_stable, self.var_def_radius,
            self.var_def_sd, self.var_def_maxwait,
            self.var_cues_beeps, self.var_cues_interval,
        ):
            var.trace_add("write", lambda *_a: self._on_global_change())
        self.var_cues_whitenoise.trace_add("write", lambda *_a: self._on_global_change())

        # Home location updates reachability, TT safe limits, and preview
        for var in (self.var_home_sway, self.var_home_surge, self.var_home_heave):
            var.trace_add("write", lambda *_a: self._on_home_change())

        # Stationkeep bounds
        for var in (self.var_sk_margin, self.var_sk_max_consec, self.var_sk_fb_win):
            var.trace_add("write", lambda *_a: self._on_stationkeep_change())

        # Trial type editor live kinematics & safety check
        for var in (self.var_tt_axis, self.var_tt_dist, self.var_tt_speed, self.var_def_speed):
            var.trace_add("write", lambda *_a: self._update_tt_kinematics())

        # Block editor live sync
        for var in (
            self.var_blk_name, self.var_blk_cond, self.var_blk_order,
            self.var_blk_return_mode,
            self.var_blk_delay_mode, self.var_blk_delay_s,
            self.var_blk_delay_mean, self.var_blk_delay_sd,
            self.var_blk_beeps, self.var_blk_beep_gap,
            self.var_blk_voice_mode, self.var_blk_voice_custom,
        ):
            var.trace_add("write", lambda *_a: self._on_blk_form_change())
        self.var_blk_grade_feedback.trace_add("write", lambda *_a: self._on_blk_form_change())
        self.var_blk_delay_min.trace_add("write", lambda *_a: self._on_blk_bounds_change())
        self.var_blk_delay_max.trace_add("write", lambda *_a: self._on_blk_bounds_change())
        self.var_blk_delay_median.trace_add("write", lambda *_a: self._on_blk_median_change())
        self.var_blk_delay_lambda.trace_add("write", lambda *_a: self._on_blk_lambda_change())

    def _bind_shortcuts(self) -> None:
        mod = "Command" if sys.platform == "darwin" else "Control"
        self.root.bind(f"<{mod}-o>", lambda _e: self._on_open_json())
        self.root.bind(f"<{mod}-s>", lambda _e: self._on_export_json())

    def _bind_mousewheel(self) -> None:
        """Route mouse-wheel events to whichever ScrollableFrame or flow_canvas is under the pointer."""

        def _dispatch(delta_units: int, event) -> None:
            w = self.root.winfo_containing(event.x_root, event.y_root)
            if w is None:
                return
            # Leave native scrollable widgets alone (Treeview, Text, Combobox popdown)
            if isinstance(w, (ttk.Treeview, tk.Text, tk.Listbox)):
                return
            cur: tk.Misc | None = w
            while cur is not None:
                if isinstance(cur, ScrollableFrame):
                    cur.scroll_wheel(delta_units)
                    return
                if cur is getattr(self, "flow_canvas", None):
                    first, last = self.flow_canvas.yview()
                    if not (first <= 0.0 and last >= 1.0):
                        self.flow_canvas.yview_scroll(delta_units, "units")
                    return
                cur = getattr(cur, "master", None)

        def _on_wheel(event) -> None:
            if sys.platform == "darwin":
                units = -1 if event.delta > 0 else 1
            else:
                units = int(-event.delta / 120) or (-1 if event.delta > 0 else 1)
            _dispatch(units, event)

        self.root.bind_all("<MouseWheel>", _on_wheel, add="+")
        self.root.bind_all("<Button-4>", lambda e: _dispatch(-2, e), add="+")
        self.root.bind_all("<Button-5>", lambda e: _dispatch(2, e), add="+")

    # ------------------------------------------------------------------ Helpers

    def _collect_defaults(self) -> tuple[dict, str | None]:
        fields = [
            ("peak_speed_mm_s", self.var_def_speed, "Default peak speed"),
            ("thresh_seconds_cop_stable", self.var_def_stable, "CoP stable duration"),
            ("cop_radius_mm", self.var_def_radius, "CoP radius"),
            ("cop_sd_mm", self.var_def_sd, "CoP SD"),
            ("max_wait_s", self.var_def_maxwait, "Max wait"),
        ]
        out: dict = {}
        for key, var, label in fields:
            try:
                out[key] = float(var.get().strip())
            except ValueError:
                return out, f"{label} must be a valid number"
        return out, None

    def _collect_home_xyz(self) -> tuple[list[float], str | None]:
        vals: list[float] = []
        for var, lbl in (
            (self.var_home_sway, "Home sway"),
            (self.var_home_surge, "Home surge"),
            (self.var_home_heave, "Home heave"),
        ):
            try:
                v = float(var.get().strip())
                if not math.isfinite(v):
                    raise ValueError
                vals.append(v)
            except ValueError:
                return [0.0, 0.0, 0.0], f"{lbl} must be a valid number"
        hx, hy, hz = vals
        lo_z, hi_z = HOME_HEAVE_RANGE_MM
        if not (lo_z <= hz <= hi_z):
            return vals, f"Home heave ({hz:g} mm) must be within [{lo_z:g}, {hi_z:g}] mm"
        if max(abs(hx), abs(hy)) > HOME_XY_MAX_MM:
            return vals, f"Home sway/surge ({hx:g}, {hy:g} mm) must be within ±{HOME_XY_MAX_MM:g} mm"
        lim = limits_for_home(hz)
        if not in_kite(hx, hy, lim):
            return vals, f"Home XY ({hx:g}, {hy:g} mm) lies outside the safe kite at heave {hz:g} mm"
        return vals, None

    def _collect_stationkeep(self) -> tuple[dict, str | None]:
        try:
            margin = float(self.var_sk_margin.get().strip())
            if not math.isfinite(margin) or margin < 0:
                return dict(STATIONKEEP_DEFAULTS), "Stationkeep margin must be >= 0 mm"
        except ValueError:
            return dict(STATIONKEEP_DEFAULTS), "Stationkeep margin must be a valid number"
        try:
            bias = float(self.var_sk_bias.get())
            if not math.isfinite(bias) or not (0.0 <= bias <= 1.0):
                return dict(STATIONKEEP_DEFAULTS), "Stationkeep center bias must be in [0, 1]"
        except ValueError:
            return dict(STATIONKEEP_DEFAULTS), "Stationkeep center bias must be a valid number"
        try:
            max_run = int(float(self.var_sk_max_consec.get().strip()))
            if max_run < 0:
                return dict(STATIONKEEP_DEFAULTS), "Max same-direction run must be >= 0"
        except ValueError:
            return dict(STATIONKEEP_DEFAULTS), "Max same-direction run must be an integer"
        try:
            fb_win = float(self.var_sk_fb_win.get().strip())
            if not math.isfinite(fb_win) or not (0.0 <= fb_win <= 10.0):
                return dict(STATIONKEEP_DEFAULTS), "Post-trial feedback window must be in [0, 10] s"
        except ValueError:
            return dict(STATIONKEEP_DEFAULTS), "Post-trial feedback window must be a valid number"
        return {
            "margin_mm": round(margin, 2),
            "center_bias": round(bias, 3),
            "max_consecutive_dir": max_run,
            "feedback_window_s": round(fb_win, 2),
        }, None

    def _collect_cues(self) -> tuple[dict | None, str | None]:
        if not self.var_cues_enabled.get():
            return None, None
        try:
            beeps = int(self.var_cues_beeps.get().strip())
            interval = float(self.var_cues_interval.get().strip())
            if beeps < 0 or interval < 0:
                return None, "Cue beeps and interval must be >= 0"
        except ValueError:
            return None, "Cue beeps (int) and interval (float) must be valid numbers"
        return {
            "enabled": True,
            "beeps": beeps,
            "interval_s": interval,
            "white_noise": bool(self.var_cues_whitenoise.get()),
        }, None

    def _validate_tt_for_home(self, tt: dict, defs: dict) -> list[str]:
        """Validate a trial template against Speedgoat-identical limits at the current Home Location."""
        home_xyz, _herr = self._collect_home_xyz()
        hx, hy, hz = home_xyz
        lim = limits_for_home(hz)
        errs: list[str] = []

        axis_raw = tt.get("axis")
        if axis_raw not in protocol.AXES:
            errs.append(f"axis must be surge or sway (got {axis_raw!r})")
            return errs
        axis_id = protocol.AXES[axis_raw]
        axis_name = protocol.AXIS_NAMES[axis_id]

        try:
            dist = float(tt.get("distance_mm", 0.0))
            if not math.isfinite(dist):
                raise ValueError
        except (TypeError, ValueError):
            errs.append("distance_mm must be a number")
            return errs

        lo, hi = lim[axis_id]
        if not (lo <= dist <= hi):
            errs.append(f"{axis_name} distance {dist:g} mm outside safe [{lo:g}, +{hi:g}] mm @ z={hz:g}")
        else:
            tx = hx + (dist if axis_id == 2 else 0.0)
            ty = hy + (dist if axis_id == 1 else 0.0)
            if not in_kite(tx, ty, lim):
                errs.append(f"target ({tx:g}, {ty:g}) mm from home ({hx:g}, {hy:g}) outside safe kite")

        spd_raw = tt.get("peak_speed_mm_s")
        if spd_raw in (None, ""):
            spd_raw = defs.get("peak_speed_mm_s", 150.0)
        try:
            spd = float(spd_raw)
            if not math.isfinite(spd) or spd <= 0 or spd > command.MAX_PEAK_SPEED_MM_S:
                errs.append(f"peak speed must be in (0, {command.MAX_PEAK_SPEED_MM_S:g}] mm/s")
        except (TypeError, ValueError):
            errs.append("peak_speed_mm_s must be a number")
        return errs

    def _set_home_xyz(self, sway: float, surge: float, heave: float) -> None:
        self._suspend = True
        try:
            self.var_home_sway.set(f"{sway:g}")
            self.var_home_surge.set(f"{surge:g}")
            self.var_home_heave.set(f"{heave:g}")
        finally:
            self._suspend = False
        self._on_home_change()

    def _on_home_change(self) -> None:
        self._update_home_reachability()
        if self._suspend:
            return
        self.loaded_raw_spec = None
        self._refresh_tt_tree(select_idx=self.selected_tt_idx)
        self._update_tt_kinematics()
        self._rebuild_preview()

    def _update_home_reachability(self) -> None:
        home_xyz, herr = self._collect_home_xyz()
        hx, hy, hz = home_xyz
        if herr is not None:
            self.lbl_home_reach.configure(text=f"Invalid home: {herr}", foreground=ERR_FG)
            return

        lim = limits_for_home(hz)
        reach = get_reachability()
        if reach is None:
            self.lbl_home_reach.configure(
                text=f"Safe kite @ z={hz:g} mm: Surge [{lim[1][0]:g}, +{lim[1][1]:g}] · Sway ±{lim[2][1]:g} mm",
                foreground=OK_FG,
            )
            return

        try:
            su_lo, su_hi = (float(v) for v in reach.surge_range(hz))
            sw_lo, sw_hi = (float(v) for v in reach.sway_range(hz))
            su0_lo, su0_hi = (float(v) for v in reach.surge_range(0.0))
            sw0_hi = float(reach.sway_range(0.0)[1])
            d_back = (-su_lo) - (-su0_lo)
            d_fwd = su_hi - su0_hi
            d_sway = sw_hi - sw0_hi
        except Exception:
            self.lbl_home_reach.configure(
                text=f"Safe kite @ z={hz:g} mm: Surge [{lim[1][0]:g}, +{lim[1][1]:g}] · Sway ±{lim[2][1]:g} mm",
                foreground=OK_FG,
            )
            return

        delta_note = ""
        if abs(hz) > 1e-6:
            delta_note = f" ({d_back:+.0f}/{d_fwd:+.0f} surge, {d_sway:+.0f} sway vs z=0)"
        txt = (
            f"Envelope @ z={hz:g} mm: Surge [{su_lo:.0f}, +{su_hi:.0f}] · Sway ±{sw_hi:.0f} mm{delta_note}\n"
            f"Safe kite limits: Surge [{lim[1][0]:g}, +{lim[1][1]:g}] · Sway ±{lim[2][1]:g} mm"
        )
        shrunk = (d_back < -1.0) or (d_fwd < -1.0) or (d_sway < -1.0)
        defs, _ = self._collect_defaults()
        tt_warn = any(self._validate_tt_for_home(tt, defs) for tt in self.trial_types)
        if shrunk:
            txt += "\nNote: this heave shrinks reach compared to z = 0 (try z = −20 mm)."
            fg = WARN_FG
        elif tt_warn:
            txt += "\nNote: one or more trial templates exceed safe limits at this home."
            fg = WARN_FG
        else:
            fg = OK_FG
        self.lbl_home_reach.configure(text=txt, foreground=fg)

    def _any_block_uses_stationkeep(self) -> bool:
        return self.var_return_mode.get() == "return_stationkeep" or any(
            normalize_return_mode(b.get("return_mode")) == "return_stationkeep" for b in self.blocks
        )

    def _any_block_uses_grade_feedback(self) -> bool:
        return any(bool(b.get("grade_feedback")) for b in self.blocks)

    def _update_stationkeep_visibility(self) -> None:
        show_sk = self._any_block_uses_stationkeep()
        if show_sk:
            self.sk_frame.grid()
        else:
            self.sk_frame.grid_remove()

        try:
            self.lbl_sk_bias_val.configure(text=f"{float(self.var_sk_bias.get()):.2f}")
        except Exception:
            pass

        show_fb = show_sk and self._any_block_uses_grade_feedback()
        if show_fb:
            self.sk_fb_frame.grid()
            try:
                fb_s = float(self.var_sk_fb_win.get().strip())
                need_s = EST_GRADE_SPEECH_S + SPEECH_GUARD_S
                if fb_s < need_s:
                    self.lbl_sk_fb_hint.configure(
                        text=(
                            f"Window ({fb_s:g} s) may overlap ~{EST_GRADE_SPEECH_S:.1f} s spoken grade before Beep 1 "
                            f"(recommend ≥ {need_s:.1f} s; speech must finish ≥ {SPEECH_GUARD_S:.1f} s early)."
                        ),
                        foreground=WARN_FG,
                    )
                else:
                    self.lbl_sk_fb_hint.configure(
                        text=f"OK — leaves ≥ {SPEECH_GUARD_S:.1f} s buffer after ~{EST_GRADE_SPEECH_S:.1f} s grade speech before next Beep 1.",
                        foreground=HINT_FG,
                    )
            except ValueError:
                self.lbl_sk_fb_hint.configure(text="Feedback window must be a number (0–10 s).", foreground=ERR_FG)
        else:
            self.sk_fb_frame.grid_remove()

    def _on_return_mode_radio(self) -> None:
        if self._suspend:
            return
        mode = normalize_return_mode(self.var_return_mode.get())
        sk_cfg, _ = self._collect_stationkeep()
        for blk in self.blocks:
            if mode == "return_stationkeep":
                if _block_accepts_protocol_stationkeep(blk, self.trial_types):
                    blk["return_mode"] = "return_stationkeep"
                    blk["stationkeep"] = copy.deepcopy(sk_cfg)
                elif normalize_order_mode(blk.get("order_mode")) == "predictable_blocked" or _block_is_quiet_only(
                    blk, self.trial_types
                ):
                    blk["return_mode"] = "return_always"
                    blk.pop("stationkeep", None)
            else:
                blk["return_mode"] = "return_always"
                blk.pop("stationkeep", None)
        if self.selected_blk_idx is not None and 0 <= self.selected_blk_idx < len(self.blocks):
            self._suspend = True
            try:
                sel_rm = normalize_return_mode(self.blocks[self.selected_blk_idx].get("return_mode"))
                self.var_blk_return_mode.set(RETURN_MODE_LABELS[sel_rm])
            finally:
                self._suspend = False
        self.loaded_raw_spec = None
        self._update_stationkeep_visibility()
        self._rebuild_preview()

    def _on_sk_bias_slide(self, val_str: str) -> None:
        try:
            self.lbl_sk_bias_val.configure(text=f"{float(val_str):.2f}")
        except ValueError:
            pass
        if not self._suspend:
            self._on_stationkeep_change()

    def _on_stationkeep_change(self) -> None:
        self._update_stationkeep_visibility()
        if self._suspend:
            return
        sk_cfg, err = self._collect_stationkeep()
        if err is None:
            for blk in self.blocks:
                if normalize_return_mode(blk.get("return_mode")) == "return_stationkeep":
                    blk["stationkeep"] = copy.deepcopy(sk_cfg)
        self.loaded_raw_spec = None
        self._rebuild_preview()

    def _make_unique_tt_id(self, label: str, axis: str, dist: float) -> str:
        existing = {tt["id"] for tt in self.trial_types}
        base = protocol.sanitize_filename(label.lower(), fallback=f"{axis}_{dist:g}")
        cand = base
        idx = 2
        while cand in existing:
            cand = f"{base}_{idx}"
            idx += 1
        return cand

    def _on_cues_toggle(self) -> None:
        if self.var_cues_enabled.get():
            self.cue_details_frame.grid()
        else:
            self.cue_details_frame.grid_remove()
        self._on_global_change()

    def _update_delay_widget_states(self) -> None:
        mode = DELAY_FROM_LABEL.get(self.var_blk_delay_mode.get(), "none")
        if mode == "fixed":
            self._delay_fixed_row.grid()
        else:
            self._delay_fixed_row.grid_remove()

        if mode in ("random_uniform", "random_exponential", "random_normal"):
            self._delay_range_row.grid()
        else:
            self._delay_range_row.grid_remove()

        if mode == "random_exponential":
            self._delay_exp_row.grid()
        else:
            self._delay_exp_row.grid_remove()

        if mode == "random_normal":
            self._delay_norm_row.grid()
        else:
            self._delay_norm_row.grid_remove()

        self._update_blk_cue_widget_states()
        self._update_blk_delay_info()

    def _update_blk_cue_widget_states(self) -> None:
        try:
            beeps = int(self.var_blk_beeps.get().strip())
        except ValueError:
            beeps = 0
        if beeps >= 2:
            self._lbl_beep_gap.grid()
            self.ent_blk_beep_gap.grid()
        else:
            self._lbl_beep_gap.grid_remove()
            self.ent_blk_beep_gap.grid_remove()

        vmode = self.var_blk_voice_mode.get()
        if vmode == "Custom":
            self.ent_blk_voice_custom.grid()
        else:
            self.ent_blk_voice_custom.grid_remove()

    def _update_blk_delay_info(self) -> None:
        """Show live exact truncated stats, rising-hazard note, and low-mass / cue-overlap warnings."""
        mode = DELAY_FROM_LABEL.get(self.var_blk_delay_mode.get(), "none")
        notes: list[str] = []
        color = HINT_FG

        min_delay_s: float | None = None
        if mode == "none":
            min_delay_s = 0.0
        elif mode == "fixed":
            try:
                min_delay_s = float(self.var_blk_delay_s.get().strip())
            except ValueError:
                min_delay_s = None
        elif mode == "random_uniform":
            try:
                min_delay_s = float(self.var_blk_delay_min.get().strip())
            except ValueError:
                min_delay_s = None
        elif mode == "random_exponential":
            try:
                lo = float(self.var_blk_delay_min.get().strip())
                hi = float(self.var_blk_delay_max.get().strip())
                lam = float(self.var_blk_delay_lambda.get().strip())
                stats = protocol.truncated_exp_stats(lo, hi, lam)
                min_delay_s = lo
                notes.append(
                    f"Exact trunc. median: {stats['truncated_median_s']:.2f} s  |  "
                    f"Mean: {stats['truncated_mean_s']:.2f} s  |  "
                    f"λ = {stats['lambda']:.3g} /s (flat non-aging hazard)"
                )
            except Exception as exc:
                notes.append(f"Exponential params: {exc}")
                color = ERR_FG
        elif mode == "random_normal":
            try:
                lo = float(self.var_blk_delay_min.get().strip())
                hi = float(self.var_blk_delay_max.get().strip())
                mean = float(self.var_blk_delay_mean.get().strip())
                sd = float(self.var_blk_delay_sd.get().strip())
                mass = protocol.truncated_normal_mass(lo, hi, mean, sd)
                min_delay_s = lo
                if mass < 0.05:
                    notes.append(
                        f"Warning: only {mass * 100.0:.1f}% of normal mass lies in [{lo:g}, {hi:g}] s — check Mean/SD."
                    )
                    color = ERR_FG
                else:
                    notes.append(
                        f"Normal ({mass * 100.0:.0f}% mass in [{lo:g}, {hi:g}] s) — rising hazard near Max "
                        f"(use Exponential for flat hazard)"
                    )
            except Exception as exc:
                notes.append(f"Normal params: {exc}")
                color = ERR_FG

        # Non-blocking warning if pre-trial beeps exceed min delay - 0.3 s
        try:
            beeps = int(self.var_blk_beeps.get().strip())
            gap = float(self.var_blk_beep_gap.get().strip())
        except ValueError:
            beeps, gap = 0, 0.5
        if beeps > 0 and min_delay_s is not None:
            cue_end = protocol.estimate_cue_end_s(beeps, gap)
            if min_delay_s < cue_end + 0.3:
                notes.append(
                    f"Cue note: min delay ({min_delay_s:g} s) < cue end + 0.3 s ({cue_end + 0.3:.2f} s)"
                )
                if color == HINT_FG:
                    color = WARN_FG

        self.lbl_blk_delay_info.configure(text="  |  ".join(notes), foreground=color)

    # ------------------------------------------------------------------ Config Loading

    def _apply_config(self, cfg: dict, raw_spec: dict | None = None, path: Path | None = None) -> None:
        self._suspend = True
        try:
            self.loaded_raw_spec = copy.deepcopy(raw_spec) if raw_spec is not None else None
            self.current_path = path

            self.var_name.set(str(cfg.get("name", "experiment")))
            self.var_seed.set(str(int(cfg.get("seed", 0))))
            self.var_desc.set(str(cfg.get("description", "")))

            # Home location (protocol-wide)
            home_raw = cfg.get("home_xyz_mm")
            if home_raw is None and isinstance(raw_spec, dict):
                home_raw = raw_spec.get("home_xyz_mm")
            if isinstance(home_raw, (list, tuple)) and len(home_raw) == 3:
                hx, hy, hz = (float(v) for v in home_raw)
            else:
                hx, hy, hz = 0.0, 0.0, 0.0
            self.var_home_sway.set(f"{hx:g}")
            self.var_home_surge.set(f"{hy:g}")
            self.var_home_heave.set(f"{hz:g}")

            defs = {**protocol.DEFAULT_DEFAULTS, **(cfg.get("defaults") or {})}
            self.var_def_speed.set(f"{float(defs['peak_speed_mm_s']):g}")
            self.var_def_stable.set(f"{float(defs['thresh_seconds_cop_stable']):g}")
            self.var_def_radius.set(f"{float(defs['cop_radius_mm']):g}")
            self.var_def_sd.set(f"{float(defs['cop_sd_mm']):g}")
            self.var_def_maxwait.set(f"{float(defs['max_wait_s']):g}")

            cues = cfg.get("cues")
            if isinstance(cues, dict) and cues.get("enabled", True):
                self.var_cues_enabled.set(True)
                self.var_cues_beeps.set(str(int(cues.get("beeps", 3))))
                self.var_cues_interval.set(f"{float(cues.get('interval_s', 0.5)):g}")
                self.var_cues_whitenoise.set(bool(cues.get("white_noise", True)))
            else:
                self.var_cues_enabled.set(False)
            self._on_cues_toggle()

            self.trial_types = copy.deepcopy(cfg.get("trial_types", []))
            self.blocks = copy.deepcopy(cfg.get("blocks", []))

            # Normalize legacy order modes (unpredictable_pseudo -> unpredictable_random)
            # and resolve protocol-level Stationkeep onto randomized blocks only.
            proto_rm = normalize_return_mode(cfg.get("return_mode")) if cfg.get("return_mode") not in (None, "") else None
            proto_sk = cfg.get("stationkeep") if isinstance(cfg.get("stationkeep"), dict) else None
            for blk in self.blocks:
                blk["order_mode"] = normalize_order_mode(blk.get("order_mode"))
                raw_b_rm = blk.get("return_mode")
                if raw_b_rm in (None, "", "default"):
                    if proto_rm == "return_stationkeep" and _block_accepts_protocol_stationkeep(blk, self.trial_types):
                        blk["return_mode"] = "return_stationkeep"
                        blk["stationkeep"] = {**STATIONKEEP_DEFAULTS, **(proto_sk or {}), **(blk.get("stationkeep") or {})}
                    else:
                        blk["return_mode"] = "return_always"
                        blk.pop("stationkeep", None)
                else:
                    rm_norm = normalize_return_mode(raw_b_rm)
                    if rm_norm == "return_stationkeep" and (
                        blk["order_mode"] == "predictable_blocked" or _block_is_quiet_only(blk, self.trial_types)
                    ):
                        rm_norm = "return_always"
                        blk.pop("stationkeep", None)
                    blk["return_mode"] = rm_norm

            # Infer Return Mode & Stationkeep bounds from blocks
            sk_blk = next(
                (b for b in self.blocks if normalize_return_mode(b.get("return_mode")) == "return_stationkeep"),
                None,
            )
            if sk_blk is not None:
                self.var_return_mode.set("return_stationkeep")
                sk_cfg = {**STATIONKEEP_DEFAULTS, **(proto_sk or {}), **(sk_blk.get("stationkeep") or {})}
            elif proto_rm == "return_stationkeep":
                self.var_return_mode.set("return_stationkeep")
                sk_cfg = {**STATIONKEEP_DEFAULTS, **(proto_sk or {})}
            else:
                self.var_return_mode.set("return_always")
                sk_cfg = dict(STATIONKEEP_DEFAULTS)
            self.var_sk_margin.set(f"{float(sk_cfg['margin_mm']):g}")
            self.var_sk_bias.set(float(sk_cfg["center_bias"]))
            self.var_sk_max_consec.set(str(int(sk_cfg["max_consecutive_dir"])))
            self.var_sk_fb_win.set(f"{float(sk_cfg['feedback_window_s']):.1f}")

            self.selected_blk_idx = 0 if self.blocks else None
            self._refresh_tt_tree(select_idx=0 if self.trial_types else None)
            self._populate_tt_form()
            self._populate_blk_form()
            self._update_home_reachability()
            self._update_stationkeep_visibility()
            self._update_tt_kinematics()
        finally:
            self._suspend = False

        title_suffix = f" — {path.name}" if path else ""
        self.root.title(f"Hexapod Experiment Builder — UofC{title_suffix}")
        self.lbl_filename.configure(text=path.name if path else "Unsaved protocol")
        self._rebuild_preview(preserve_raw=raw_spec is not None)

    def _load_preset(self, preset_name: str) -> None:
        factory = protocol.PRESETS[preset_name]
        cfg = factory(seed=0)
        self._apply_config(cfg, raw_spec=None, path=None)

    def _on_load_preset(self) -> None:
        self._load_preset(self.var_preset.get())

    def _open_path(self, path: Path) -> None:
        try:
            _name, _trials, spec = protocol.load_full(path)
            cfg = protocol.infer_builder_config(spec)
        except Exception as exc:
            messagebox.showerror("Failed to Open Protocol", f"Could not load {path}:\n\n{exc}")
            return
        if "home_xyz_mm" not in cfg and "home_xyz_mm" in spec:
            cfg["home_xyz_mm"] = copy.deepcopy(spec["home_xyz_mm"])
        raw_to_keep = spec if cfg.get("inferred") else None
        self._apply_config(cfg, raw_spec=raw_to_keep, path=path)

    # ------------------------------------------------------------------ Trial Types Logic

    def _refresh_tt_tree(self, select_idx: int | None = None) -> None:
        self.tt_tree.delete(*self.tt_tree.get_children())
        defs, _ = self._collect_defaults()
        def_speed = defs.get("peak_speed_mm_s", 150.0)

        for idx, tt in enumerate(self.trial_types):
            errs = self._validate_tt_for_home(tt, defs)
            axis_name = protocol.AXIS_NAMES.get(protocol.AXES.get(tt.get("axis"), 1), str(tt.get("axis")))
            dist = tt.get("distance_mm", 0.0)
            speed = tt.get("peak_speed_mm_s")
            eff_speed = float(speed) if speed not in (None, "") else float(def_speed)
            try:
                kin = protocol.estimate_move_kinematics(float(dist), eff_speed)
                dur_s = f"{kin['duration_s']:.3f}"
                g_s = f"{kin['peak_accel_g']:.2f}"
            except Exception:
                dur_s, g_s = "err", "err"
            tags = ("invalid",) if errs else ()
            self.tt_tree.insert(
                "", tk.END, iid=str(idx),
                values=(tt.get("label", tt["id"]), axis_name, f"{float(dist):+g}", f"{eff_speed:g}", dur_s, g_s),
                tags=tags,
            )

        if select_idx is not None and 0 <= select_idx < len(self.trial_types):
            self.selected_tt_idx = select_idx
            self.tt_tree.selection_set(str(select_idx))
            self.tt_tree.see(str(select_idx))
        elif not self.trial_types:
            self.selected_tt_idx = None

    def _populate_tt_form(self) -> None:
        if self.selected_tt_idx is None or not (0 <= self.selected_tt_idx < len(self.trial_types)):
            return
        tt = self.trial_types[self.selected_tt_idx]
        self._suspend = True
        try:
            self.var_tt_label.set(str(tt.get("label", tt["id"])))
            axis_name = protocol.AXIS_NAMES.get(protocol.AXES.get(tt.get("axis"), 1), "surge")
            self.var_tt_axis.set(axis_name)
            self.var_tt_dist.set(f"{float(tt.get('distance_mm', 0.0)):g}")
            spd = tt.get("peak_speed_mm_s")
            self.var_tt_speed.set("" if spd in (None, "") else f"{float(spd):g}")
        finally:
            self._suspend = False
        self._update_tt_kinematics()

    def _on_tt_select(self, _event=None) -> None:
        if self._suspend:
            return
        sel = self.tt_tree.selection()
        if not sel:
            return
        self.selected_tt_idx = int(sel[0])
        self._populate_tt_form()

    def _update_tt_kinematics(self) -> None:
        axis_name = self.var_tt_axis.get()
        axis_id = protocol.AXES.get(axis_name, 1)
        home_xyz, _herr = self._collect_home_xyz()
        hz = home_xyz[2]
        lo, hi = limits_for_home(hz)[axis_id]
        self.lbl_tt_limits.configure(
            text=f"Safe range @ home z={hz:g} mm: [{lo:g}, +{hi:g}] mm, speed ≤ {command.MAX_PEAK_SPEED_MM_S:g} mm/s"
        )

        defs, _ = self._collect_defaults()
        spd_txt = self.var_tt_speed.get().strip()
        cand = {
            "axis": axis_name,
            "distance_mm": self.var_tt_dist.get().strip(),
            "peak_speed_mm_s": spd_txt if spd_txt else defs.get("peak_speed_mm_s"),
        }
        errs = self._validate_tt_for_home(cand, defs)
        if errs:
            self.lbl_tt_kin.configure(text="Warning: " + "; ".join(errs), fg=ERR_FG)
            return
        dist = float(cand["distance_mm"])
        speed = float(cand["peak_speed_mm_s"])
        kin = protocol.estimate_move_kinematics(dist, speed)
        if dist == 0:
            self.lbl_tt_kin.configure(
                text=f"Stationary / Catch (0 mm)  |  Move slot: {kin['duration_s']:.3f} s  |  0.00 G — OK",
                fg=OK_FG,
            )
        else:
            perf = protocol.estimate_max_performance(dist)
            warn_g = kin["peak_accel_g"] > protocol.PLATFORM_MAX_ACCEL_G
            self.lbl_tt_kin.configure(
                text=(
                    f"Dur: {kin['duration_s']:.3f} s  |  Peak: {kin['peak_accel_g']:.2f} G\n"
                    f"Rig max @ {abs(dist):g} mm: {perf['max_achievable_speed_mm_s']:.0f} mm/s ({perf['limiting_factor']})"
                ),
                fg=ERR_FG if warn_g else OK_FG,
            )

    def _read_tt_form(self, keep_id: str | None = None) -> dict | None:
        label = self.var_tt_label.get().strip()
        axis = self.var_tt_axis.get().strip()
        try:
            dist = float(self.var_tt_dist.get().strip())
        except ValueError:
            messagebox.showerror("Invalid Distance", "Distance (mm) must be a valid number.")
            return None
        spd_txt = self.var_tt_speed.get().strip()
        speed: float | None
        if spd_txt:
            try:
                speed = float(spd_txt)
            except ValueError:
                messagebox.showerror("Invalid Speed", "Peak speed (mm/s) must be a valid number (or blank for default).")
                return None
        else:
            speed = None

        if not label:
            if dist == 0:
                label = "Catch Trial (0 mm)"
            elif axis == "surge":
                label = f"{'Anterior' if dist > 0 else 'Posterior'} Surge ({dist:+g} mm)"
            else:
                label = f"Sway {'Right' if dist > 0 else 'Left'} ({dist:+g} mm)"

        tt_id = keep_id or self._make_unique_tt_id(label, axis, dist)
        tt = {"id": tt_id, "label": label, "axis": axis, "distance_mm": dist}
        if speed is not None:
            tt["peak_speed_mm_s"] = speed

        defs, _ = self._collect_defaults()
        errs = self._validate_tt_for_home(tt, defs)
        if errs:
            messagebox.showwarning("Safe Limit Warning", "\n".join(errs) + "\n\nTemplate was added/updated but must be fixed before export.")
        return tt

    def _on_tt_quick_add(self) -> None:
        tpl = copy.deepcopy(QUICK_TEMPLATES[self.var_tt_quick.get()])
        tpl["id"] = self._make_unique_tt_id(tpl["label"], tpl["axis"], tpl["distance_mm"])
        self.trial_types.append(tpl)
        self.loaded_raw_spec = None
        new_idx = len(self.trial_types) - 1
        self._refresh_tt_tree(select_idx=new_idx)
        self._populate_tt_form()
        self._rebuild_block_count_widgets()
        self._rebuild_preview()

    def _on_tt_mag_sweep(self) -> None:
        """Open a compact dialog to add a fixed list of perturbation magnitudes (amplitude sweep)."""
        dlg = tk.Toplevel(self.root)
        dlg.title("Add Amplitude Sweep")
        dlg.transient(self.root)
        dlg.grab_set()
        dlg.resizable(False, False)

        frm = ttk.Frame(dlg, padding=12)
        frm.pack(fill=tk.BOTH, expand=True)

        v_axis = tk.StringVar(value=self.var_tt_axis.get() or "surge")
        v_mags = tk.StringVar(value="20, 40, 60, 80")
        v_sym = tk.BooleanVar(value=True)
        v_speed = tk.StringVar(value=self.var_tt_speed.get().strip() or self.var_def_speed.get().strip() or "150")
        v_add_blk = tk.BooleanVar(value=True)
        v_reps = tk.StringVar(value="2")

        ttk.Label(frm, text="Axis:").grid(row=0, column=0, sticky=tk.W, pady=3)
        ttk.Combobox(frm, textvariable=v_axis, values=["surge", "sway"], state="readonly", width=12).grid(row=0, column=1, sticky=tk.W, padx=6, pady=3)

        ttk.Label(frm, text="Magnitudes (mm, comma/space list):").grid(row=1, column=0, sticky=tk.W, pady=3)
        ttk.Entry(frm, textvariable=v_mags, width=26).grid(row=1, column=1, sticky=tk.EW, padx=6, pady=3)

        ttk.Checkbutton(frm, text="Include ± both directions", variable=v_sym).grid(row=2, column=0, columnspan=2, sticky=tk.W, pady=3)

        ttk.Label(frm, text="Peak Speed (mm/s):").grid(row=3, column=0, sticky=tk.W, pady=3)
        ttk.Entry(frm, textvariable=v_speed, width=12).grid(row=3, column=1, sticky=tk.W, padx=6, pady=3)

        ttk.Checkbutton(frm, text="Add reps to currently selected block:", variable=v_add_blk).grid(row=4, column=0, sticky=tk.W, pady=3)
        ttk.Spinbox(frm, from_=1, to=50, textvariable=v_reps, width=6).grid(row=4, column=1, sticky=tk.W, padx=6, pady=3)

        def _apply():
            try:
                mags = protocol.parse_magnitude_list(v_mags.get())
                spd = float(v_speed.get().strip())
                if spd <= 0 or spd > command.MAX_PEAK_SPEED_MM_S:
                    raise ValueError(f"Speed must be in (0, {command.MAX_PEAK_SPEED_MM_S:g}] mm/s")
                existing = {tt["id"] for tt in self.trial_types}
                new_tts = protocol.expand_magnitude_sweep(
                    v_axis.get(), mags, spd, symmetric=bool(v_sym.get()), existing_ids=existing
                )
            except Exception as exc:
                messagebox.showerror("Invalid Sweep", str(exc), parent=dlg)
                return

            self.trial_types.extend(new_tts)
            if v_add_blk.get() and self.selected_blk_idx is not None and 0 <= self.selected_blk_idx < len(self.blocks):
                try:
                    reps = max(1, int(v_reps.get().strip()))
                except ValueError:
                    reps = 1
                counts = self.blocks[self.selected_blk_idx].setdefault("counts", {})
                for tt in new_tts:
                    counts[tt["id"]] = reps

            self.loaded_raw_spec = None
            dlg.destroy()
            self._refresh_tt_tree(select_idx=len(self.trial_types) - 1)
            self._populate_tt_form()
            self._rebuild_block_count_widgets()
            self._rebuild_preview()

        btns = ttk.Frame(frm)
        btns.grid(row=5, column=0, columnspan=2, sticky=tk.E, pady=(10, 0))
        ttk.Button(btns, text="Cancel", command=dlg.destroy).pack(side=tk.LEFT, padx=4)
        ttk.Button(btns, text="Add Templates", command=_apply).pack(side=tk.LEFT)

    def _on_add_quiet_stance_block(self) -> None:
        """Add a dedicated Quiet Stance recording block (0 mm, no perturbation) of set duration."""
        dlg = tk.Toplevel(self.root)
        dlg.title("Add Quiet Stance Block")
        dlg.transient(self.root)
        dlg.grab_set()
        dlg.resizable(False, False)

        frm = ttk.Frame(dlg, padding=12)
        frm.pack(fill=tk.BOTH, expand=True)

        v_name = tk.StringVar(value="Quiet Stance")
        v_dur = tk.StringVar(value="30")
        v_cond = tk.StringVar(value="Baseline quiet standing (no perturbation)")

        ttk.Label(frm, text="Block Name:").grid(row=0, column=0, sticky=tk.W, pady=3)
        ttk.Entry(frm, textvariable=v_name, width=24).grid(row=0, column=1, sticky=tk.EW, padx=6, pady=3)

        ttk.Label(frm, text="Recording Duration (s):").grid(row=1, column=0, sticky=tk.W, pady=3)
        ttk.Entry(frm, textvariable=v_dur, width=10).grid(row=1, column=1, sticky=tk.W, padx=6, pady=3)

        ttk.Label(frm, text="Condition / Note:").grid(row=2, column=0, sticky=tk.W, pady=3)
        ttk.Entry(frm, textvariable=v_cond, width=28).grid(row=2, column=1, sticky=tk.EW, padx=6, pady=3)

        def _apply():
            try:
                dur = float(v_dur.get().strip())
                if dur < 1.0 or dur > 600.0:
                    raise ValueError("Duration must be between 1 and 600 seconds")
            except ValueError as exc:
                messagebox.showerror("Invalid Duration", str(exc), parent=dlg)
                return

            tid = self._make_unique_tt_id(f"quiet_stance_{dur:g}s", "surge", 0.0)
            tpl = protocol.make_quiet_stance_template(dur, template_id=tid)
            self.trial_types.append(tpl)

            new_blk = {
                "name": v_name.get().strip() or f"Quiet Stance ({dur:g} s)",
                "condition": v_cond.get().strip(),
                "order_mode": "predictable_blocked",
                "return_mode": "return_always",
                "delay_mode": "none",
                "delay_s": 0.0,
                "delay_min_s": 0.0,
                "delay_median_s": 1.0,
                "delay_max_s": 0.0,
                "beeps": 0,
                "beep_gap_s": 0.5,
                "voice_cue": "",
                "grade_feedback": False,
                "counts": {tid: 1},
            }
            self.blocks.append(new_blk)
            self.loaded_raw_spec = None
            dlg.destroy()
            self._refresh_tt_tree(select_idx=len(self.trial_types) - 1)
            self._populate_tt_form()
            self._select_block(len(self.blocks) - 1)
            self._rebuild_preview()

        btns = ttk.Frame(frm)
        btns.grid(row=3, column=0, columnspan=2, sticky=tk.E, pady=(10, 0))
        ttk.Button(btns, text="Cancel", command=dlg.destroy).pack(side=tk.LEFT, padx=4)
        ttk.Button(btns, text="Add Quiet Stance Block", command=_apply).pack(side=tk.LEFT)

    def _on_tt_add(self) -> None:
        tt = self._read_tt_form(keep_id=None)
        if tt is None:
            return
        self.trial_types.append(tt)
        self.loaded_raw_spec = None
        new_idx = len(self.trial_types) - 1
        self._refresh_tt_tree(select_idx=new_idx)
        self._populate_tt_form()
        self._rebuild_block_count_widgets()
        self._rebuild_preview()

    def _on_tt_update(self) -> None:
        if self.selected_tt_idx is None or not (0 <= self.selected_tt_idx < len(self.trial_types)):
            self._on_tt_add()
            return
        old_id = self.trial_types[self.selected_tt_idx]["id"]
        tt = self._read_tt_form(keep_id=old_id)
        if tt is None:
            return
        self.trial_types[self.selected_tt_idx] = tt
        self.loaded_raw_spec = None
        self._refresh_tt_tree(select_idx=self.selected_tt_idx)
        self._rebuild_block_count_widgets()
        self._rebuild_preview()

    def _on_tt_duplicate(self) -> None:
        if self.selected_tt_idx is None or not (0 <= self.selected_tt_idx < len(self.trial_types)):
            return
        dup = copy.deepcopy(self.trial_types[self.selected_tt_idx])
        dup["label"] = f"{dup['label']} (copy)"
        dup["id"] = self._make_unique_tt_id(dup["label"], dup["axis"], dup["distance_mm"])
        self.trial_types.append(dup)
        self.loaded_raw_spec = None
        new_idx = len(self.trial_types) - 1
        self._refresh_tt_tree(select_idx=new_idx)
        self._populate_tt_form()
        self._rebuild_block_count_widgets()
        self._rebuild_preview()

    def _on_tt_delete(self) -> None:
        if self.selected_tt_idx is None or not (0 <= self.selected_tt_idx < len(self.trial_types)):
            return
        removed = self.trial_types.pop(self.selected_tt_idx)
        for blk in self.blocks:
            blk.get("counts", {}).pop(removed["id"], None)
        self.loaded_raw_spec = None
        next_idx = min(self.selected_tt_idx, len(self.trial_types) - 1) if self.trial_types else None
        self._refresh_tt_tree(select_idx=next_idx)
        self._populate_tt_form()
        self._rebuild_block_count_widgets()
        self._rebuild_preview()

    # ------------------------------------------------------------------ Blocks Logic

    def _select_block(self, select_idx: int | None) -> None:
        if select_idx is not None and 0 <= select_idx < len(self.blocks):
            self.selected_blk_idx = select_idx
        elif self.blocks:
            self.selected_blk_idx = 0
        else:
            self.selected_blk_idx = None
        self._populate_blk_form()
        self._redraw_block_flow()

    def _rebuild_block_count_widgets(self) -> None:
        for child in self.cnt_inner.winfo_children():
            child.destroy()
        self._count_vars.clear()

        if self.selected_blk_idx is None or not (0 <= self.selected_blk_idx < len(self.blocks)):
            ttk.Label(self.cnt_inner, text="Select or add a block on the left.", foreground=HINT_FG).pack(anchor=tk.W)
            return

        blk = self.blocks[self.selected_blk_idx]
        counts = blk.setdefault("counts", {})

        if not self.trial_types:
            ttk.Label(self.cnt_inner, text="Add at least one trial type on the Trial Types tab.", foreground=HINT_FG).pack(anchor=tk.W)
            return

        for r, tt in enumerate(self.trial_types):
            tid = tt["id"]
            var = tk.StringVar(value=str(int(counts.get(tid, 0))))
            self._count_vars[tid] = var
            var.trace_add("write", lambda *_a, t_id=tid, v=var: self._on_blk_count_change(t_id, v))

            axis_name = protocol.AXIS_NAMES.get(protocol.AXES.get(tt.get("axis"), 1), str(tt.get("axis")))
            lbl_text = f"{tt['label']}  [{axis_name}, {float(tt['distance_mm']):+g} mm]"
            ttk.Label(self.cnt_inner, text=lbl_text).grid(row=r, column=0, sticky=tk.W, padx=(2, PAD_M), pady=2)
            ttk.Spinbox(self.cnt_inner, from_=0, to=command.N_MAX, textvariable=var, width=6).grid(row=r, column=1, sticky=tk.E, pady=2)
        self.cnt_inner.columnconfigure(0, weight=1)

    def _populate_blk_form(self) -> None:
        self._suspend = True
        try:
            if self.selected_blk_idx is None or not (0 <= self.selected_blk_idx < len(self.blocks)):
                self.var_blk_name.set("")
                self.var_blk_cond.set("")
                self.var_blk_order.set(ORDER_LABELS["predictable_blocked"])
                self.var_blk_return_mode.set(RETURN_MODE_LABELS["return_always"])
                self.var_blk_delay_mode.set(DELAY_LABELS["fixed"])
                self.var_blk_delay_s.set("0.5")
                self.var_blk_delay_min.set("0.5")
                self.var_blk_delay_max.set("4.0")
                self.var_blk_delay_median.set("1.5")
                self.var_blk_delay_lambda.set("0.5624")
                self.var_blk_delay_mean.set("2.0")
                self.var_blk_delay_sd.set("0.75")
                self.var_blk_beeps.set("0")
                self.var_blk_beep_gap.set("0.5")
                self.var_blk_voice_mode.set("Off")
                self.var_blk_voice_custom.set("")
                self.var_blk_grade_feedback.set(False)
            else:
                blk = self.blocks[self.selected_blk_idx]
                self.var_blk_name.set(str(blk.get("name", "")))
                self.var_blk_cond.set(str(blk.get("condition", "")))
                self.var_blk_order.set(ORDER_LABELS.get(normalize_order_mode(blk.get("order_mode")), ORDER_LABELS["predictable_blocked"]))
                blk_rm = normalize_return_mode(blk.get("return_mode"))
                self.var_blk_return_mode.set(RETURN_MODE_LABELS[blk_rm])
                self.var_blk_delay_mode.set(DELAY_LABELS.get(blk.get("delay_mode", "none"), DELAY_LABELS["none"]))
                lo = float(blk.get("delay_min_s", 0.5))
                hi = float(blk.get("delay_max_s", 4.0))
                self.var_blk_delay_s.set(f"{float(blk.get('delay_s', 0.5)):g}")
                self.var_blk_delay_min.set(f"{lo:g}")
                self.var_blk_delay_max.set(f"{hi:g}")
                try:
                    _lo_e, _hi_e, med_e, lam_e = protocol.resolve_exp_delay_params(blk)
                    self.var_blk_delay_median.set(f"{med_e:.4g}")
                    self.var_blk_delay_lambda.set(f"{lam_e:.4g}")
                except Exception:
                    self.var_blk_delay_median.set(f"{float(blk.get('delay_median_s', 1.5)):g}")
                    self.var_blk_delay_lambda.set(f"{float(blk.get('delay_lambda', 0.5624)):g}")
                default_mean = 0.5 * (lo + hi) if hi > lo else 2.0
                self.var_blk_delay_mean.set(f"{float(blk.get('delay_mean_s', default_mean)):g}")
                self.var_blk_delay_sd.set(f"{float(blk.get('delay_sd_s', 0.75)):g}")

                # Per-block audio cues & post-trial grading
                beeps_raw = blk.get("beeps")
                if beeps_raw is None:
                    if self.var_cues_enabled.get():
                        try:
                            beeps_val = min(4, max(0, int(self.var_cues_beeps.get().strip())))
                        except ValueError:
                            beeps_val = 0
                    else:
                        beeps_val = 0
                else:
                    beeps_val = min(4, max(0, int(beeps_raw)))
                self.var_blk_beeps.set(str(beeps_val))

                gap_raw = blk.get("beep_gap_s")
                if gap_raw is None:
                    if self.var_cues_enabled.get():
                        try:
                            gap_val = float(self.var_cues_interval.get().strip())
                        except ValueError:
                            gap_val = 0.5
                    else:
                        gap_val = 0.5
                else:
                    gap_val = float(gap_raw)
                self.var_blk_beep_gap.set(f"{gap_val:g}")

                vc = str(blk.get("voice_cue") or "").strip()
                if not vc:
                    self.var_blk_voice_mode.set("Off")
                    self.var_blk_voice_custom.set("")
                elif vc.lower() == "auto":
                    self.var_blk_voice_mode.set("Auto direction")
                    self.var_blk_voice_custom.set("")
                else:
                    self.var_blk_voice_mode.set("Custom")
                    self.var_blk_voice_custom.set(vc)

                self.var_blk_grade_feedback.set(bool(blk.get("grade_feedback", False)))
            self._update_delay_widget_states()
            self._rebuild_block_count_widgets()
        finally:
            self._suspend = False

    def _on_blk_median_change(self) -> None:
        if self._suspend or self._syncing_exp:
            return
        mode = DELAY_FROM_LABEL.get(self.var_blk_delay_mode.get(), "none")
        if mode == "random_exponential":
            try:
                lo = float(self.var_blk_delay_min.get().strip())
                hi = float(self.var_blk_delay_max.get().strip())
                med = float(self.var_blk_delay_median.get().strip())
                lam = protocol.truncated_exp_lambda_from_median(med, lo, hi)
            except Exception as exc:
                self.lbl_blk_delay_info.configure(text=f"Exponential median: {exc}", foreground="#b71c1c")
                return
            self._syncing_exp = True
            try:
                self.var_blk_delay_lambda.set(f"{lam:.4g}")
            finally:
                self._syncing_exp = False
            if self.selected_blk_idx is not None and 0 <= self.selected_blk_idx < len(self.blocks):
                blk = self.blocks[self.selected_blk_idx]
                blk["delay_lambda"] = round(lam, 6)
                blk["delay_median_s"] = round(med, 4)
        self._on_blk_form_change(exp_synced=True)

    def _on_blk_lambda_change(self) -> None:
        if self._suspend or self._syncing_exp:
            return
        mode = DELAY_FROM_LABEL.get(self.var_blk_delay_mode.get(), "none")
        if mode == "random_exponential":
            try:
                lo = float(self.var_blk_delay_min.get().strip())
                hi = float(self.var_blk_delay_max.get().strip())
                lam = float(self.var_blk_delay_lambda.get().strip())
                med = protocol.truncated_exp_median(lo, hi, lam)
            except Exception as exc:
                self.lbl_blk_delay_info.configure(text=f"Exponential λ: {exc}", foreground="#b71c1c")
                return
            self._syncing_exp = True
            try:
                self.var_blk_delay_median.set(f"{med:.4g}")
            finally:
                self._syncing_exp = False
            if self.selected_blk_idx is not None and 0 <= self.selected_blk_idx < len(self.blocks):
                blk = self.blocks[self.selected_blk_idx]
                blk["delay_lambda"] = round(lam, 6)
                blk["delay_median_s"] = round(med, 4)
        self._on_blk_form_change(exp_synced=True)

    def _on_blk_bounds_change(self) -> None:
        if self._suspend or self._syncing_exp:
            return
        mode = DELAY_FROM_LABEL.get(self.var_blk_delay_mode.get(), "none")
        if mode == "random_exponential":
            try:
                lo = float(self.var_blk_delay_min.get().strip())
                hi = float(self.var_blk_delay_max.get().strip())
                lam = float(self.var_blk_delay_lambda.get().strip())
                if 0 <= lo < hi and lam > 0:
                    med = protocol.truncated_exp_median(lo, hi, lam)
                    self._syncing_exp = True
                    try:
                        self.var_blk_delay_median.set(f"{med:.4g}")
                    finally:
                        self._syncing_exp = False
            except Exception:
                pass
        self._on_blk_form_change()

    def _on_blk_form_change(self, *, exp_synced: bool = False) -> None:
        if self._suspend or self._syncing_exp:
            return
        self._update_delay_widget_states()
        if self.selected_blk_idx is None or not (0 <= self.selected_blk_idx < len(self.blocks)):
            return
        blk = self.blocks[self.selected_blk_idx]
        blk["name"] = self.var_blk_name.get().strip()
        blk["condition"] = self.var_blk_cond.get().strip()
        blk["order_mode"] = ORDER_FROM_LABEL.get(self.var_blk_order.get(), "predictable_blocked")
        rm_lbl = self.var_blk_return_mode.get()
        rm_val = next((k for k, v in RETURN_MODE_LABELS.items() if v == rm_lbl), "return_always")
        if rm_val == "return_stationkeep" and (
            blk["order_mode"] == "predictable_blocked" or _block_is_quiet_only(blk, self.trial_types)
        ):
            rm_val = "return_always"
            self._suspend = True
            try:
                self.var_blk_return_mode.set(RETURN_MODE_LABELS["return_always"])
            finally:
                self._suspend = False
        blk["return_mode"] = rm_val
        if rm_val == "return_stationkeep":
            sk_cfg, _ = self._collect_stationkeep()
            blk["stationkeep"] = copy.deepcopy(sk_cfg)
        else:
            blk.pop("stationkeep", None)
        blk["delay_mode"] = DELAY_FROM_LABEL.get(self.var_blk_delay_mode.get(), "none")

        try:
            blk["delay_s"] = float(self.var_blk_delay_s.get().strip())
        except ValueError:
            pass
        try:
            blk["delay_min_s"] = float(self.var_blk_delay_min.get().strip())
        except ValueError:
            pass
        try:
            blk["delay_max_s"] = float(self.var_blk_delay_max.get().strip())
        except ValueError:
            pass
        if not exp_synced:
            try:
                lam_val = float(self.var_blk_delay_lambda.get().strip())
                if math.isfinite(lam_val) and lam_val > 0:
                    blk["delay_lambda"] = round(lam_val, 6)
                    lo_v = float(blk.get("delay_min_s", 0.5))
                    hi_v = float(blk.get("delay_max_s", 4.0))
                    if 0 <= lo_v <= hi_v:
                        blk["delay_median_s"] = round(protocol.truncated_exp_median(lo_v, hi_v, lam_val), 4)
            except ValueError:
                pass
        try:
            blk["delay_mean_s"] = float(self.var_blk_delay_mean.get().strip())
        except ValueError:
            pass
        try:
            blk["delay_sd_s"] = float(self.var_blk_delay_sd.get().strip())
        except ValueError:
            pass

        # Per-block audio cues & post-trial grading
        try:
            blk["beeps"] = min(4, max(0, int(self.var_blk_beeps.get().strip())))
        except ValueError:
            pass
        try:
            gap_v = float(self.var_blk_beep_gap.get().strip())
            if math.isfinite(gap_v) and gap_v >= 0:
                blk["beep_gap_s"] = round(gap_v, 3)
        except ValueError:
            pass
        vmode = self.var_blk_voice_mode.get()
        if vmode == "Off":
            blk["voice_cue"] = ""
        elif vmode == "Auto direction":
            blk["voice_cue"] = "auto"
        else:
            blk["voice_cue"] = self.var_blk_voice_custom.get().strip()
        blk["grade_feedback"] = bool(self.var_blk_grade_feedback.get())

        self.loaded_raw_spec = None
        self._update_stationkeep_visibility()
        self._rebuild_preview()

    def _on_blk_count_change(self, tid: str, var: tk.StringVar) -> None:
        if self._suspend:
            return
        if self.selected_blk_idx is None or not (0 <= self.selected_blk_idx < len(self.blocks)):
            return
        txt = var.get().strip()
        if not txt:
            return
        try:
            val = max(0, int(txt))
        except ValueError:
            return
        counts = self.blocks[self.selected_blk_idx].setdefault("counts", {})
        counts[tid] = val
        self.loaded_raw_spec = None
        self._rebuild_preview()

    def _on_blk_add(self) -> None:
        default_counts = {tt["id"]: 5 for tt in self.trial_types[:2]}
        rm_mode = normalize_return_mode(self.var_return_mode.get())
        new_blk: dict = {
            "name": f"Block {len(self.blocks) + 1}",
            "condition": "",
            "order_mode": "unpredictable_random",
            "return_mode": "return_always",
            "delay_mode": "random_uniform",
            "delay_s": 0.5,
            "delay_min_s": 0.5,
            "delay_max_s": 4.0,
            "delay_mean_s": 2.25,
            "delay_sd_s": 0.75,
            "beeps": 0,
            "beep_gap_s": 0.5,
            "voice_cue": "",
            "grade_feedback": False,
            "counts": default_counts,
        }
        if rm_mode == "return_stationkeep" and _block_accepts_protocol_stationkeep(new_blk, self.trial_types):
            new_blk["return_mode"] = "return_stationkeep"
            sk_cfg, _ = self._collect_stationkeep()
            new_blk["stationkeep"] = copy.deepcopy(sk_cfg)
        self.blocks.append(new_blk)
        self.loaded_raw_spec = None
        self._select_block(len(self.blocks) - 1)
        self._rebuild_preview()

    def _on_blk_duplicate(self) -> None:
        if self.selected_blk_idx is None or not (0 <= self.selected_blk_idx < len(self.blocks)):
            return
        dup = copy.deepcopy(self.blocks[self.selected_blk_idx])
        dup["name"] = f"{dup.get('name', 'Block')}_copy"
        insert_at = self.selected_blk_idx + 1
        self.blocks.insert(insert_at, dup)
        self.loaded_raw_spec = None
        self._select_block(insert_at)
        self._rebuild_preview()

    def _on_blk_move(self, delta: int) -> None:
        if self.selected_blk_idx is None:
            return
        i = self.selected_blk_idx
        j = i + delta
        if not (0 <= j < len(self.blocks)):
            return
        self.blocks[i], self.blocks[j] = self.blocks[j], self.blocks[i]
        self.loaded_raw_spec = None
        self._select_block(j)
        self._rebuild_preview()

    def _on_blk_delete(self) -> None:
        if self.selected_blk_idx is None or not (0 <= self.selected_blk_idx < len(self.blocks)):
            return
        self.blocks.pop(self.selected_blk_idx)
        self.loaded_raw_spec = None
        next_idx = min(self.selected_blk_idx, len(self.blocks) - 1) if self.blocks else None
        self._select_block(next_idx)
        self._update_stationkeep_visibility()
        self._rebuild_preview()

    # ------------------------------------------------------------------ Preview & Validation

    def _on_global_change(self) -> None:
        if self._suspend:
            return
        self.loaded_raw_spec = None
        self._refresh_tt_tree(select_idx=self.selected_tt_idx)
        self._rebuild_preview()

    def _on_rebuild(self) -> None:
        self.loaded_raw_spec = None
        self._rebuild_preview()

    def _on_reshuffle(self) -> None:
        try:
            cur = int(self.var_seed.get().strip())
        except ValueError:
            cur = 0
        self.loaded_raw_spec = None
        self.var_seed.set(str(cur + 1))

    def _table_sum_compat(self, trials: list[dict], home_xyz: list[float]) -> float:
        sig = inspect.signature(command.table_sum)
        if "home" in sig.parameters:
            return command.table_sum(trials, home=home_xyz)
        return command.table_sum(trials)

    def _build_current_spec(self) -> tuple[dict | None, str | None]:
        defs, err = self._collect_defaults()
        if err:
            return None, err
        home_xyz, herr = self._collect_home_xyz()
        if herr:
            return None, herr
        if self._any_block_uses_stationkeep():
            _sk, sk_err = self._collect_stationkeep()
            if sk_err:
                return None, sk_err
        cues, cerr = self._collect_cues()
        if cerr:
            return None, cerr
        try:
            seed = int(self.var_seed.get().strip())
        except ValueError:
            return None, "Seed must be an integer"

        kwargs: dict = dict(
            name=self.var_name.get().strip() or "experiment",
            description=self.var_desc.get().strip(),
            defaults=defs,
            trial_types=self.trial_types,
            blocks=self.blocks,
            seed=seed,
            cues=cues,
        )
        if "home_xyz_mm" in inspect.signature(protocol.build_protocol_spec).parameters:
            kwargs["home_xyz_mm"] = home_xyz
        try:
            spec = protocol.build_protocol_spec(**kwargs)
        except Exception as exc:
            return None, str(exc)
        if "home_xyz_mm" not in spec:
            spec["home_xyz_mm"] = [round(v, 3) for v in home_xyz]
        return spec, None

    def _set_status(self, text: str, *, valid: bool | None, detail: str | None = None) -> None:
        fg = OK_FG if valid is True else (ERR_FG if valid is False else "#1565c0")
        self.lbl_status.configure(text=text, foreground=fg)
        if self._status_tooltip is not None:
            self._status_tooltip.text = detail or text
        if valid is True:
            self.lbl_valid_chip.configure(text="● VALID", bg="#e8f5e9", fg=OK_FG)
        elif valid is False:
            self.lbl_valid_chip.configure(text="● INVALID", bg="#fdecea", fg=ERR_FG)
        else:
            self.lbl_valid_chip.configure(text="● INFO", bg="#e8f4fd", fg="#1565c0")

    def _rebuild_preview(self, preserve_raw: bool = False) -> None:
        if preserve_raw and self.loaded_raw_spec is not None:
            spec = self.loaded_raw_spec
            build_err = None
        else:
            spec, build_err = self._build_current_spec()

        self.current_spec = spec
        home_xyz, _herr = self._collect_home_xyz()
        hx, hy, hz = home_xyz

        # Populate Trial Table
        self.prev_tree.delete(*self.prev_tree.get_children())
        if spec is not None:
            defs = spec.get("defaults", {})
            for idx, t in enumerate(spec.get("trials", []), 1):
                merged = {**defs, **t}
                axis_name = protocol.AXIS_NAMES.get(protocol.AXES.get(merged.get("axis"), 1), str(merged.get("axis")))
                dist = float(merged.get("distance_mm", 0.0))
                speed = float(merged.get("peak_speed_mm_s", defs.get("peak_speed_mm_s", 100.0)))
                delay = float(merged.get("random_s", 0.0))
                try:
                    kin = protocol.estimate_move_kinematics(dist, speed)
                    dur_s = f"{kin['duration_s']:.3f}"
                    g_s = f"{kin['peak_accel_g']:.2f}"
                except Exception:
                    dur_s, g_s = "err", "err"
                tags = ("odd",) if idx % 2 == 1 else ()
                self.prev_tree.insert(
                    "", tk.END,
                    values=(
                        idx,
                        t.get("block", ""),
                        t.get("label", ""),
                        axis_name,
                        f"{dist:+g}",
                        f"{speed:g}",
                        f"{delay:.2f}",
                        dur_s,
                        g_s,
                    ),
                    tags=tags,
                )

        # Populate JSON Preview
        self.txt_json.configure(state=tk.NORMAL)
        self.txt_json.delete("1.0", tk.END)
        if spec is not None:
            self.txt_json.insert("1.0", json.dumps(spec, indent=2) + "\n")
        else:
            self.txt_json.insert("1.0", f"// Cannot build JSON: {build_err}\n")
        self.txt_json.configure(state=tk.DISABLED)

        # Validation & Summary status bar
        mode_tag = "Stationkeep" if self._any_block_uses_stationkeep() else "Return Always"
        home_tag = f"Home {hx:g},{hy:g},{hz:g} mm"
        if build_err is not None or spec is None:
            msg = f"INVALID · {build_err}"
            self._set_status(msg, valid=False, detail=msg)
        else:
            try:
                _name, validated = protocol.validate_spec(spec)
                est_s = protocol.estimate_protocol_duration_s(validated)
                est_min = est_s / 60.0
                csum = self._table_sum_compat(validated, home_xyz)
                n_blks = sum(1 for b in self.blocks if any(int(v) > 0 for v in b.get("counts", {}).values()))
                inferred_note = " (inferred)" if (preserve_raw and self.loaded_raw_spec is not None) else ""
                msg = (
                    f"VALID{inferred_note} · {len(validated)}/{command.N_MAX} trials · "
                    f"{n_blks} blk · ~{est_min:.1f} min · {home_tag} · {mode_tag} · csum {csum:.6g}"
                )
                self._set_status(msg, valid=True, detail=msg)
            except Exception as exc:
                msg = f"INVALID · {exc}"
                self._set_status(msg, valid=False, detail=msg)

        # Refresh cards, reachability warning, and active preview tab
        self._update_home_reachability()
        self._redraw_block_flow()
        self._ws_dirty = True
        self._plot_dirty = True
        self._vel_plot_dirty = True
        self._refresh_active_preview_tab()

    def _refresh_active_preview_tab(self) -> None:
        sel = self.nb.select()
        if sel == str(self._tab_ws) and self._ws_dirty:
            self._redraw_workspace()
        elif sel == str(self._tab_plot) and self._plot_dirty:
            self._redraw_plot()
        elif sel == str(self._tab_vel) and self._vel_plot_dirty:
            self._redraw_vel_plot()

    def _on_tab_changed(self, _event=None) -> None:
        self._refresh_active_preview_tab()

    def _redraw_workspace(self) -> None:
        """Draw live 2D hexapod workspace footprint (sway X, surge Y) directly on tk.Canvas."""
        cv = self.ws_canvas
        cv.delete("all")
        self._ws_dirty = False

        w = max(240, int(cv.winfo_width() or 420))
        h = max(200, int(cv.winfo_height() or 360))
        home_xyz, herr = self._collect_home_xyz()
        hx, hy, hz = home_xyz
        reach = get_reachability()
        walk = compute_workspace_walk(self.current_spec, self.blocks, (hx, hy, hz))
        steps = walk["steps"]
        st = walk["stats"]
        lim = walk["limits"]

        # Determine active margin for inner dashed envelope
        sk_cfg, _ = self._collect_stationkeep()
        margin_mm = float(sk_cfg["margin_mm"]) if st["any_stationkeep"] else WORKSPACE_SAFETY_MARGIN_MM

        # Compute symmetric coordinate bounds (equal aspect ratio, padded)
        max_r = 330.0
        if reach is not None and HOME_HEAVE_RANGE_MM[0] <= hz <= HOME_HEAVE_RANGE_MM[1]:
            try:
                angles = np.linspace(0.0, 360.0, 72, endpoint=False)
                radii = np.asarray(reach.limit_radius(angles, hz), dtype=float)
                if np.all(np.isfinite(radii)):
                    max_r = max(310.0, float(np.max(radii)) + 28.0)
            except Exception:
                pass
        for s in steps:
            for pt in (s["start"], s["end"]):
                max_r = max(max_r, abs(hx + pt[0]) + 30.0, abs(hy + pt[1]) + 30.0)

        pad_l, pad_r, pad_t, pad_b = 42, 16, 22, 28
        plot_w = max(80.0, w - pad_l - pad_r)
        plot_h = max(80.0, h - pad_t - pad_b)
        scale = min(plot_w, plot_h) / (2.0 * max_r)
        cx = pad_l + plot_w * 0.5
        cy = pad_t + plot_h * 0.5

        def to_px(sway_mm: float, surge_mm: float) -> tuple[float, float]:
            return cx + sway_mm * scale, cy - surge_mm * scale

        # 1. Background grid & axes
        tick_step = 100
        tick_max = int(math.ceil(max_r / tick_step)) * tick_step
        for v in range(-tick_max, tick_max + 1, tick_step):
            if abs(v) > max_r:
                continue
            gx, gy = to_px(v, v)
            x0, y0 = to_px(-max_r, max_r)
            x1, y1 = to_px(max_r, -max_r)
            col = "#cbd5e1" if v == 0 else "#eef2f7"
            dash = (4, 3) if v == 0 else ()
            cv.create_line(gx, y0, gx, y1, fill=col, dash=dash)
            cv.create_line(x0, gy, x1, gy, fill=col, dash=dash)
            if v % 200 == 0:
                cv.create_text(gx, y1 + 11, text=f"{v:+d}" if v else "0", fill=HINT_FG, font=self._font_body)
                cv.create_text(x0 - 6, gy, text=f"{v:+d}" if v else "0", fill=HINT_FG, anchor=tk.E, font=self._font_body)
        cv.create_text(cx, h - 7, text="Sway (mm)  +Right →", fill=HINT_FG, font=self._font_body)
        cv.create_text(pad_l + 4, 10, text="↑ Surge (+Ant)", fill=HINT_FG, anchor=tk.W, font=self._font_body)

        # 2. Measured 72-direction reachability polygon at home_heave_mm (+ z=0 comparison if lowered)
        if reach is not None and herr is None:
            try:
                angles = np.linspace(0.0, 360.0, 72, endpoint=False)
                ang_rad = np.radians(angles)
                r_cur = np.asarray(reach.limit_radius(angles, hz), dtype=float)
                if np.all(np.isfinite(r_cur)):
                    poly_pts: list[float] = []
                    inner_pts: list[float] = []
                    for ar, rv in zip(ang_rad, r_cur):
                        px, py = to_px(rv * math.cos(ar), rv * math.sin(ar))
                        poly_pts.extend((px, py))
                        ri = max(0.0, rv - margin_mm)
                        ix, iy = to_px(ri * math.cos(ar), ri * math.sin(ar))
                        inner_pts.extend((ix, iy))
                    cv.create_polygon(poly_pts, fill="#e0f2fe", outline="#0284c7", width=1.6)
                    cv.create_polygon(inner_pts, fill="", outline="#0369a1", width=1.2, dash=(5, 3))

                if abs(hz) > 1e-6:
                    r0 = np.asarray(reach.limit_radius(angles, 0.0), dtype=float)
                    if np.all(np.isfinite(r0)):
                        ref_pts: list[float] = []
                        for ar, rv in zip(ang_rad, r0):
                            px, py = to_px(rv * math.cos(ar), rv * math.sin(ar))
                            ref_pts.extend((px, py))
                        cv.create_polygon(ref_pts, fill="", outline="#94a3b8", width=1.0, dash=(2, 4))
            except Exception:
                pass

        # 3. Convex Speedgoat kite polygon at home_heave_mm
        kite_verts = [
            (lim[2][1], 0.0), (0.0, lim[1][1]), (lim[2][0], 0.0), (0.0, lim[1][0]),
        ]
        kite_pts: list[float] = []
        for vx, vy in kite_verts:
            kite_pts.extend(to_px(vx, vy))
        cv.create_polygon(kite_pts, fill="", outline="#475569", width=1.2, dash=(3, 3))

        # 4. Trajectories (Stationkeep walk vs Return Always rays)
        moving = [s for s in steps if s["d"] != 0.0]
        if st["any_stationkeep"]:
            show_arrows = len(moving) <= 60
            for s in moving:
                _bg, accent, _tint = BLOCK_PALETTE[s["block"] % len(BLOCK_PALETTE)]
                x0, y0 = to_px(hx + s["start"][0], hy + s["start"][1])
                x1, y1 = to_px(hx + s["end"][0], hy + s["end"][1])
                col = ERR_FG if not s["ok"] else accent
                cv.create_line(
                    x0, y0, x1, y1, fill=col, width=2.0,
                    arrow=tk.LAST if show_arrows else tk.NONE, arrowshape=(7, 9, 3),
                )
                if not s["chain"]:
                    xh, yh = to_px(hx, hy)
                    cv.create_line(x1, y1, xh, yh, fill="#94a3b8", width=1.0, dash=(2, 3))
                if not s["ok"] or s.get("boundary_forced"):
                    cv.create_text(x1, y1, text="✕", fill=ERR_FG, font=self._font_bold)
        else:
            seen_rays: set[tuple[int, int, float]] = set()
            for s in moving:
                key = (s["block"], s["axis"], round(s["d"], 3))
                if key in seen_rays:
                    continue
                seen_rays.add(key)
                x0, y0 = to_px(hx + s["start"][0], hy + s["start"][1])
                x1, y1 = to_px(hx + s["end"][0], hy + s["end"][1])
                col = ERR_FG if not s["ok"] else ("#1d70b8" if s["axis"] == 1 else "#d97706")
                cv.create_line(x0, y0, x1, y1, fill=col, width=2.4, arrow=tk.LAST, arrowshape=(8, 10, 4))
                if not s["ok"] or s.get("boundary_forced"):
                    cv.create_text(x1, y1, text="✕", fill=ERR_FG, font=self._font_bold)

        # 5. Home marker ✚
        xh, yh = to_px(hx, hy)
        cv.create_oval(xh - 4, yh - 4, xh + 4, yh + 4, fill="#0f172a", outline="#ffffff", width=1.5)
        cv.create_line(xh - 7, yh, xh + 7, yh, fill="#0f172a", width=1.5)
        cv.create_line(xh, yh - 7, xh, yh + 7, fill="#0f172a", width=1.5)
        cv.create_text(
            xh + 8, yh - 8, text=f"Home ({hx:g},{hy:g},{hz:g})",
            fill="#0f172a", anchor=tk.SW, font=self._font_bold,
        )

        # 6. Summary readout below canvas
        if herr is not None:
            self.lbl_ws_summary.configure(text=f"Home invalid: {herr}", foreground=ERR_FG)
        elif not moving:
            self.lbl_ws_summary.configure(
                text=f"No moving trials yet · Home ({hx:g}, {hy:g}, {hz:g}) mm · Envelope margin {margin_mm:g} mm",
                foreground=HINT_FG,
            )
        else:
            parts = [
                f"Excursion surge [{st['surge_min']:+.0f}, {st['surge_max']:+.0f}] · sway [{st['sway_min']:+.0f}, {st['sway_max']:+.0f}] mm",
            ]
            if math.isfinite(st["min_margin"]):
                parts.append(f"Min margin {st['min_margin']:.0f} mm")
            if st["boundary_forced_n"] is not None and st["boundary_forced_total"]:
                pct = 100.0 * st["boundary_forced_n"] / max(1, st["boundary_forced_total"])
                parts.append(f"Boundary-forced {st['boundary_forced_n']}/{st['boundary_forced_total']} ({pct:.1f}%)")
            if st["out_of_bounds"] > 0:
                parts.append(f"OUT OF BOUNDS: {st['out_of_bounds']} step(s)")
            fg = ERR_FG if st["out_of_bounds"] > 0 else (WARN_FG if (math.isfinite(st["min_margin"]) and st["min_margin"] < margin_mm) else OK_FG)
            self.lbl_ws_summary.configure(text="  ·  ".join(parts), foreground=fg)

    def _redraw_plot(self) -> None:
        render_timeline_figure(self.fig, self.current_spec)
        self.canvas.draw_idle()
        self._plot_dirty = False

    def _redraw_vel_plot(self) -> None:
        defs, _ = self._collect_defaults()
        render_velocity_profile_figure(self.vel_fig, self.trial_types, defs)
        self.vel_canvas.draw_idle()
        self._vel_plot_dirty = False

    def _on_copy_json(self) -> None:
        if self.current_spec is None:
            return
        text = json.dumps(self.current_spec, indent=2) + "\n"
        self.root.clipboard_clear()
        self.root.clipboard_append(text)
        self._set_status("Copied JSON preview to clipboard.", valid=None)

    # ------------------------------------------------------------------ File Export / Import

    def _on_open_json(self) -> None:
        init_dir = str(protocol.default_protocol_dir(create=True))
        path_str = filedialog.askopenfilename(
            title="Open Protocol JSON",
            initialdir=init_dir,
            filetypes=[("Protocol JSON", "*.json"), ("All files", "*.*")],
        )
        if path_str:
            self._open_path(Path(path_str))

    def _on_export_json(self) -> None:
        if self.current_spec is None:
            messagebox.showerror("Cannot Export", "Fix validation errors before exporting.")
            return
        try:
            protocol.validate_spec(self.current_spec)
        except Exception as exc:
            messagebox.showerror("Validation Failed", f"Protocol is not valid:\n\n{exc}")
            return

        init_dir = str(protocol.default_protocol_dir(create=True))
        suggested = f"{protocol.sanitize_filename(self.current_spec.get('name', 'experiment'))}.json"
        path_str = filedialog.asksaveasfilename(
            title="Export Protocol JSON",
            initialdir=init_dir,
            initialfile=suggested,
            defaultextension=".json",
            filetypes=[("Protocol JSON", "*.json"), ("All files", "*.*")],
        )
        if not path_str:
            return
        try:
            out = protocol.save_protocol(self.current_spec, path_str)
            name, trials = protocol.load(out)
        except Exception as exc:
            messagebox.showerror("Export Failed", f"Could not write protocol:\n\n{exc}")
            return

        self.current_path = out
        self.root.title(f"Hexapod Experiment Builder — UofC — {out.name}")
        self.lbl_filename.configure(text=out.name)
        home_xyz, _ = self._collect_home_xyz()
        messagebox.showinfo(
            "Protocol Exported",
            f"Saved validated protocol:\n{out}\n\n"
            f"Name: {name}\n"
            f"Home (mm): {home_xyz}\n"
            f"Trials: {len(trials)}\n"
            f"Checksum: {self._table_sum_compat(trials, home_xyz):.6g}",
        )

    def _on_export_per_block(self) -> None:
        defs, err = self._collect_defaults()
        if err:
            messagebox.showerror("Cannot Export", err)
            return
        home_xyz, herr = self._collect_home_xyz()
        if herr:
            messagebox.showerror("Cannot Export", herr)
            return
        cues, cerr = self._collect_cues()
        if cerr:
            messagebox.showerror("Cannot Export", cerr)
            return
        try:
            seed = int(self.var_seed.get().strip())
        except ValueError:
            messagebox.showerror("Cannot Export", "Seed must be an integer.")
            return

        kwargs: dict = dict(
            name=self.var_name.get().strip() or "experiment",
            description=self.var_desc.get().strip(),
            defaults=defs,
            trial_types=self.trial_types,
            blocks=self.blocks,
            seed=seed,
            cues=cues,
        )
        if "home_xyz_mm" in inspect.signature(protocol.build_per_block_specs).parameters:
            kwargs["home_xyz_mm"] = home_xyz

        try:
            per_block = protocol.build_per_block_specs(**kwargs)
            if not per_block:
                raise ValueError("No non-empty blocks to export.")
            for fname, bspec in per_block:
                if "home_xyz_mm" not in bspec:
                    bspec["home_xyz_mm"] = [round(v, 3) for v in home_xyz]
                protocol.validate_spec(bspec, fallback_name=Path(fname).stem)
        except Exception as exc:
            messagebox.showerror("Validation Failed", f"Cannot export per-block JSONs:\n\n{exc}")
            return

        init_dir = str(protocol.default_protocol_dir(create=True))
        out_dir = filedialog.askdirectory(
            title="Choose Folder for Per-Block Protocol JSONs",
            initialdir=init_dir,
        )
        if not out_dir:
            return

        saved_lines = []
        try:
            for fname, bspec in per_block:
                out = protocol.save_protocol(bspec, Path(out_dir) / fname)
                saved_lines.append(f"• {out.name} ({len(bspec['trials'])} trials)")
        except Exception as exc:
            messagebox.showerror("Export Failed", f"Error while saving per-block JSONs:\n\n{exc}")
            return

        messagebox.showinfo(
            "Per-Block JSONs Exported",
            f"Saved {len(saved_lines)} validated block protocol(s) to:\n{out_dir}\n\n" + "\n".join(saved_lines),
        )


def _enable_windows_dpi_awareness() -> None:
    """Ask Windows for crisp System DPI scaling instead of blurry bitmap stretching."""
    if sys.platform != "win32":
        return
    try:
        import ctypes
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        try:
            import ctypes
            ctypes.windll.user32.SetProcessDPIAware()
        except Exception:
            pass


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("protocol", nargs="?", help="optional protocol JSON to open on launch")
    parser.add_argument("--preset", help="optional starter preset name to load on launch")
    parser.add_argument("--ui", choices=("web", "tk"), default="web", help="builder UI backend (default: web)")
    parser.add_argument("--port", type=int, default=7075, help="HTTP port for web UI (default: 7075)")
    parser.add_argument("--no-browser", action="store_true", help="do not auto-open browser window (web UI)")
    args = parser.parse_args(argv)

    if args.ui == "web":
        from uofc_hexa.expt import web_builder

        web_builder.run_web_builder(
            protocol_path=args.protocol,
            port=args.port,
            open_browser=not args.no_browser,
            preset_name=args.preset,
        )
        return

    _enable_windows_dpi_awareness()

    import matplotlib
    try:
        matplotlib.use("TkAgg")
        import matplotlib.backends.backend_tkagg  # noqa: F401
    except Exception:
        matplotlib.use("Agg")

    root = tk.Tk()
    ExperimentBuilderApp(root, initial_path=args.protocol, preset_name=args.preset)
    root.mainloop()


if __name__ == "__main__":
    main()
