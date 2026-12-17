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
import io
import json
import math
from pathlib import Path
import sys
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from uofc_hexa.expt import command, protocol
from uofc_hexa.expt.fsm import LIMITS_MM

ORDER_LABELS = {
    "predictable_blocked": "Predictable (Blocked)",
    "unpredictable_random": "Unpredictable (Random Shuffle)",
    "unpredictable_pseudo": "Unpredictable (Pseudo-Random)",
    "alternating": "Alternating (Round-Robin)",
}
ORDER_FROM_LABEL = {v: k for k, v in ORDER_LABELS.items()}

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
    trials = (spec or {}).get("trials", [])
    if not trials:
        ax = fig.add_subplot(111)
        ax.text(0.5, 0.5, "No trials to display — add trial counts to a block.",
                ha="center", va="center", fontsize=11, color="#555555", transform=ax.transAxes)
        ax.set_axis_off()
        fig.tight_layout()
        return

    ax_disp, ax_del = fig.subplots(
        2, 1, sharex=True, gridspec_kw={"height_ratios": [1.55, 1.0], "hspace": 0.18}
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

    fig.subplots_adjust(left=0.07, right=0.985, top=0.95, bottom=0.14)


def render_velocity_profile_figure(fig, trial_types: list[dict], defaults: dict | None = None) -> None:
    """Plot fastest vs slowest smoothstep Position, Velocity, and Acceleration profiles + rig limits."""
    fig.clear()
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
        fig.tight_layout()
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

    fig.subplots_adjust(left=0.06, right=0.985, top=0.88, bottom=0.18, wspace=0.24)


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
        self.root.geometry("1360x880")
        self.root.minsize(1040, 680)
        try:
            ico_path = Path(__file__).resolve().parent / "web" / "hexapod_builder.ico"
            if ico_path.is_file() and sys.platform == "win32":
                self.root.iconbitmap(default=str(ico_path))
        except Exception:
            pass

        self._style = ttk.Style(root)
        # Use clam on non-macOS/non-Windows or keep clean consistent styling
        if sys.platform.startswith("linux") and "clam" in self._style.theme_names():
            self._style.theme_use("clam")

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
        self._count_vars: dict[str, tk.StringVar] = {}

        # Variables: top bar
        self.var_preset = tk.StringVar(value=next(iter(protocol.PRESETS)))
        self.var_name = tk.StringVar(value="experiment")
        self.var_seed = tk.StringVar(value="0")
        self.var_desc = tk.StringVar(value="")

        self.var_def_speed = tk.StringVar(value="150")
        self.var_def_stable = tk.StringVar(value="1.0")
        self.var_def_radius = tk.StringVar(value="30.0")
        self.var_def_sd = tk.StringVar(value="5.0")
        self.var_def_maxwait = tk.StringVar(value="6.0")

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

        # Variables: block editor
        self.var_blk_name = tk.StringVar()
        self.var_blk_cond = tk.StringVar()
        self.var_blk_order = tk.StringVar(value=ORDER_LABELS["predictable_blocked"])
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
        outer = ttk.Frame(self.root, padding=6)
        outer.pack(fill=tk.BOTH, expand=True)

        self._build_top_bar(outer)

        # Vertical split: Editors (top) | Live Preview (bottom)
        v_pane = ttk.PanedWindow(outer, orient=tk.VERTICAL)
        v_pane.pack(fill=tk.BOTH, expand=True, pady=(6, 0))

        # Horizontal split inside top: Trial Types (left) | Blocks (mid) | Color-coded Block Flow (right)
        h_pane = ttk.PanedWindow(v_pane, orient=tk.HORIZONTAL)
        v_pane.add(h_pane, weight=3)

        tt_frame = ttk.LabelFrame(h_pane, text="1. Trial Types (Perturbation Templates)", padding=6)
        blk_frame = ttk.LabelFrame(h_pane, text="2. Experiment Blocks (Order, Delays & Trial Counts)", padding=6)
        flow_frame = ttk.LabelFrame(h_pane, text="3. Experiment Flow (Sequential Blocks)", padding=6)
        h_pane.add(tt_frame, weight=4)
        h_pane.add(blk_frame, weight=5)
        h_pane.add(flow_frame, weight=3)

        self._build_trial_types_pane(tt_frame)
        self._build_blocks_pane(blk_frame)
        self._build_flow_pane(flow_frame)

        prev_frame = ttk.LabelFrame(v_pane, text="4. Live Preview, Velocity Profiles & Validation", padding=6)
        v_pane.add(prev_frame, weight=3)
        self._build_preview_pane(prev_frame)

    def _build_top_bar(self, parent: ttk.Frame) -> None:
        # Row 1: Presets & File I/O actions
        row1 = ttk.Frame(parent)
        row1.pack(fill=tk.X, pady=(0, 4))

        ttk.Label(row1, text="Starter Preset:").pack(side=tk.LEFT)
        preset_cb = ttk.Combobox(
            row1, textvariable=self.var_preset, values=list(protocol.PRESETS.keys()),
            state="readonly", width=44,
        )
        preset_cb.pack(side=tk.LEFT, padx=(4, 4))
        ttk.Button(row1, text="Load Preset", command=self._on_load_preset).pack(side=tk.LEFT, padx=(0, 10))

        ttk.Separator(row1, orient=tk.VERTICAL).pack(side=tk.LEFT, fill=tk.Y, padx=6)

        ttk.Button(row1, text="Open JSON...", command=self._on_open_json).pack(side=tk.LEFT, padx=3)
        ttk.Button(row1, text="Export JSON...", command=self._on_export_json).pack(side=tk.LEFT, padx=3)
        ttk.Button(row1, text="Export Per-Block JSONs...", command=self._on_export_per_block).pack(side=tk.LEFT, padx=3)

        folder_str = str(protocol.default_protocol_dir(create=False))
        ttk.Label(row1, text=f"Default folder: {folder_str}", foreground="#555555").pack(side=tk.RIGHT, padx=(8, 0))

        # Row 2: Experiment Metadata
        row2 = ttk.Frame(parent)
        row2.pack(fill=tk.X, pady=(2, 4))

        ttk.Label(row2, text="Name:").pack(side=tk.LEFT)
        ttk.Entry(row2, textvariable=self.var_name, width=24).pack(side=tk.LEFT, padx=(4, 10))

        ttk.Label(row2, text="Seed:").pack(side=tk.LEFT)
        ttk.Spinbox(row2, from_=0, to=999999, textvariable=self.var_seed, width=8).pack(side=tk.LEFT, padx=(4, 10))

        ttk.Label(row2, text="Description:").pack(side=tk.LEFT)
        ttk.Entry(row2, textvariable=self.var_desc).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(4, 0))

        # Row 3: Defaults + Optional Cues
        row3 = ttk.Frame(parent)
        row3.pack(fill=tk.X)

        def_lf = ttk.LabelFrame(row3, text="Protocol Defaults", padding=(6, 3))
        def_lf.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 6))

        def _add_def(lbl: str, var: tk.StringVar, w: int = 7) -> None:
            ttk.Label(def_lf, text=lbl).pack(side=tk.LEFT, padx=(4, 2))
            ttk.Entry(def_lf, textvariable=var, width=w).pack(side=tk.LEFT, padx=(0, 6))

        _add_def("Peak Speed (mm/s):", self.var_def_speed, 6)
        _add_def("CoP Stable (s):", self.var_def_stable, 5)
        _add_def("CoP Radius (mm):", self.var_def_radius, 5)
        _add_def("CoP SD (mm):", self.var_def_sd, 5)
        _add_def("Max Wait (s):", self.var_def_maxwait, 5)

        cue_lf = ttk.LabelFrame(row3, text="Audio Cues (Metadata)", padding=(6, 3))
        cue_lf.pack(side=tk.LEFT)

        ttk.Checkbutton(
            cue_lf, text="Enable", variable=self.var_cues_enabled, command=self._on_cues_toggle
        ).pack(side=tk.LEFT, padx=(0, 6))

        ttk.Label(cue_lf, text="Beeps:").pack(side=tk.LEFT)
        self.ent_cues_beeps = ttk.Spinbox(cue_lf, from_=0, to=10, textvariable=self.var_cues_beeps, width=4)
        self.ent_cues_beeps.pack(side=tk.LEFT, padx=(2, 6))

        ttk.Label(cue_lf, text="Interval (s):").pack(side=tk.LEFT)
        self.ent_cues_interval = ttk.Entry(cue_lf, textvariable=self.var_cues_interval, width=5)
        self.ent_cues_interval.pack(side=tk.LEFT, padx=(2, 6))

        self.chk_cues_wn = ttk.Checkbutton(cue_lf, text="White Noise", variable=self.var_cues_whitenoise)
        self.chk_cues_wn.pack(side=tk.LEFT)

    def _build_trial_types_pane(self, parent: ttk.LabelFrame) -> None:
        # Table of trial types
        tree_wrap = ttk.Frame(parent)
        tree_wrap.pack(fill=tk.BOTH, expand=True)

        cols = ("label", "axis", "dist", "speed", "dur", "accel_g")
        self.tt_tree = ttk.Treeview(tree_wrap, columns=cols, show="headings", height=6, selectmode="browse")
        headers = [
            ("label", "Name", 170, tk.W),
            ("axis", "Axis", 58, tk.CENTER),
            ("dist", "Dist (mm)", 70, tk.E),
            ("speed", "Speed", 62, tk.E),
            ("dur", "Dur (s)", 58, tk.E),
            ("accel_g", "Peak G", 58, tk.E),
        ]
        for cid, text, width, anchor in headers:
            self.tt_tree.heading(cid, text=text)
            self.tt_tree.column(cid, width=width, minwidth=45, anchor=anchor)
        self.tt_tree.tag_configure("invalid", background="#fdecea", foreground="#b71c1c")

        sb = ttk.Scrollbar(tree_wrap, orient=tk.VERTICAL, command=self.tt_tree.yview)
        self.tt_tree.configure(yscrollcommand=sb.set)
        self.tt_tree.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        sb.pack(side=tk.RIGHT, fill=tk.Y)
        self.tt_tree.bind("<<TreeviewSelect>>", self._on_tt_select)

        # Quick-add bar
        quick_row = ttk.Frame(parent)
        quick_row.pack(fill=tk.X, pady=(6, 4))
        ttk.Label(quick_row, text="Quick Add:").pack(side=tk.LEFT)
        ttk.Combobox(
            quick_row, textvariable=self.var_tt_quick, values=list(QUICK_TEMPLATES.keys()),
            state="readonly", width=22,
        ).pack(side=tk.LEFT, padx=4)
        ttk.Button(quick_row, text="+ Add", command=self._on_tt_quick_add).pack(side=tk.LEFT, padx=(0, 4))
        ttk.Button(quick_row, text="+ Mag Sweep...", command=self._on_tt_mag_sweep).pack(side=tk.LEFT)

        # Editor form
        form = ttk.LabelFrame(parent, text="Edit / Add Template", padding=6)
        form.pack(fill=tk.X, pady=(2, 0))

        grid = ttk.Frame(form)
        grid.pack(fill=tk.X)

        ttk.Label(grid, text="Label:").grid(row=0, column=0, sticky=tk.W, pady=2)
        ttk.Entry(grid, textvariable=self.var_tt_label, width=26).grid(row=0, column=1, columnspan=3, sticky=tk.EW, padx=(4, 0), pady=2)

        ttk.Label(grid, text="Axis:").grid(row=1, column=0, sticky=tk.W, pady=2)
        cb_axis = ttk.Combobox(grid, textvariable=self.var_tt_axis, values=["surge", "sway"], state="readonly", width=10)
        cb_axis.grid(row=1, column=1, sticky=tk.W, padx=(4, 8), pady=2)

        ttk.Label(grid, text="Distance (mm):").grid(row=1, column=2, sticky=tk.W, pady=2)
        ttk.Entry(grid, textvariable=self.var_tt_dist, width=10).grid(row=1, column=3, sticky=tk.W, padx=(4, 0), pady=2)

        ttk.Label(grid, text="Peak Speed (mm/s):").grid(row=2, column=0, sticky=tk.W, pady=2)
        ttk.Entry(grid, textvariable=self.var_tt_speed, width=10).grid(row=2, column=1, sticky=tk.W, padx=(4, 8), pady=2)

        self.lbl_tt_limits = ttk.Label(grid, text="", foreground="#555555")
        self.lbl_tt_limits.grid(row=2, column=2, columnspan=2, sticky=tk.W, pady=2)
        grid.columnconfigure(3, weight=1)

        # Live kinematics / safety feedback
        self.lbl_tt_kin = ttk.Label(form, text="", wraplength=440)
        self.lbl_tt_kin.pack(fill=tk.X, pady=(4, 4))

        # Action buttons
        btns = ttk.Frame(form)
        btns.pack(fill=tk.X)
        ttk.Button(btns, text="Add as New", command=self._on_tt_add).pack(side=tk.LEFT, padx=(0, 4))
        ttk.Button(btns, text="Update Selected", command=self._on_tt_update).pack(side=tk.LEFT, padx=4)
        ttk.Button(btns, text="Duplicate", command=self._on_tt_duplicate).pack(side=tk.LEFT, padx=4)
        ttk.Button(btns, text="Delete", command=self._on_tt_delete).pack(side=tk.LEFT, padx=4)

    def _build_blocks_pane(self, parent: ttk.LabelFrame) -> None:
        # Block list + move/add buttons
        top_row = ttk.Frame(parent)
        top_row.pack(fill=tk.BOTH, expand=True)

        cols = ("idx", "name", "order", "delay", "counts")
        self.blk_tree = ttk.Treeview(top_row, columns=cols, show="headings", height=5, selectmode="browse")
        headers = [
            ("idx", "#", 30, tk.CENTER),
            ("name", "Block Name", 110, tk.W),
            ("order", "Order Mode", 160, tk.W),
            ("delay", "Delay", 110, tk.W),
            ("counts", "Trial Counts", 210, tk.W),
        ]
        for cid, text, width, anchor in headers:
            self.blk_tree.heading(cid, text=text)
            self.blk_tree.column(cid, width=width, minwidth=30, anchor=anchor)

        sb = ttk.Scrollbar(top_row, orient=tk.VERTICAL, command=self.blk_tree.yview)
        self.blk_tree.configure(yscrollcommand=sb.set)
        self.blk_tree.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        sb.pack(side=tk.RIGHT, fill=tk.Y)
        self.blk_tree.bind("<<TreeviewSelect>>", self._on_blk_select)

        btn_row = ttk.Frame(parent)
        btn_row.pack(fill=tk.X, pady=(4, 4))
        ttk.Button(btn_row, text="Add Block", command=self._on_blk_add).pack(side=tk.LEFT, padx=(0, 4))
        ttk.Button(btn_row, text="+ Quiet Stance...", command=self._on_add_quiet_stance_block).pack(side=tk.LEFT, padx=4)
        ttk.Button(btn_row, text="Duplicate", command=self._on_blk_duplicate).pack(side=tk.LEFT, padx=4)
        ttk.Button(btn_row, text="Up", command=lambda: self._on_blk_move(-1)).pack(side=tk.LEFT, padx=3)
        ttk.Button(btn_row, text="Down", command=lambda: self._on_blk_move(1)).pack(side=tk.LEFT, padx=3)
        ttk.Button(btn_row, text="Delete", command=self._on_blk_delete).pack(side=tk.LEFT, padx=4)

        # Selected block editor
        ed = ttk.LabelFrame(parent, text="Selected Block Configuration", padding=6)
        ed.pack(fill=tk.BOTH, expand=False)

        g = ttk.Frame(ed)
        g.pack(fill=tk.X)

        ttk.Label(g, text="Block Name:").grid(row=0, column=0, sticky=tk.W, pady=2)
        ttk.Entry(g, textvariable=self.var_blk_name, width=16).grid(row=0, column=1, sticky=tk.EW, padx=(4, 8), pady=2)

        ttk.Label(g, text="Condition:").grid(row=0, column=2, sticky=tk.W, pady=2)
        ttk.Entry(g, textvariable=self.var_blk_cond, width=24).grid(row=0, column=3, columnspan=5, sticky=tk.EW, padx=(4, 0), pady=2)

        ttk.Label(g, text="Order Mode:").grid(row=1, column=0, sticky=tk.W, pady=2)
        ttk.Combobox(
            g, textvariable=self.var_blk_order, values=list(ORDER_LABELS.values()),
            state="readonly", width=24,
        ).grid(row=1, column=1, columnspan=3, sticky=tk.EW, padx=(4, 8), pady=2)

        ttk.Label(g, text="Delay Mode:").grid(row=1, column=4, sticky=tk.W, pady=2)
        ttk.Combobox(
            g, textvariable=self.var_blk_delay_mode, values=list(DELAY_LABELS.values()),
            state="readonly", width=22,
        ).grid(row=1, column=5, columnspan=3, sticky=tk.EW, padx=(4, 0), pady=2)

        ttk.Label(g, text="Fixed (s):").grid(row=2, column=0, sticky=tk.W, pady=2)
        self.ent_blk_delay_s = ttk.Entry(g, textvariable=self.var_blk_delay_s, width=6)
        self.ent_blk_delay_s.grid(row=2, column=1, sticky=tk.W, padx=(4, 6), pady=2)

        ttk.Label(g, text="Min (s):").grid(row=2, column=2, sticky=tk.W, pady=2)
        self.ent_blk_delay_min = ttk.Entry(g, textvariable=self.var_blk_delay_min, width=6)
        self.ent_blk_delay_min.grid(row=2, column=3, sticky=tk.W, padx=(4, 6), pady=2)

        ttk.Label(g, text="Max/Cap (s):").grid(row=2, column=4, sticky=tk.W, pady=2)
        self.ent_blk_delay_max = ttk.Entry(g, textvariable=self.var_blk_delay_max, width=6)
        self.ent_blk_delay_max.grid(row=2, column=5, sticky=tk.W, padx=(4, 6), pady=2)

        ttk.Label(g, text="Median (s):").grid(row=3, column=0, sticky=tk.W, pady=2)
        self.ent_blk_delay_median = ttk.Entry(g, textvariable=self.var_blk_delay_median, width=6)
        self.ent_blk_delay_median.grid(row=3, column=1, sticky=tk.W, padx=(4, 6), pady=2)

        ttk.Label(g, text="λ (1/s):").grid(row=3, column=2, sticky=tk.W, pady=2)
        self.ent_blk_delay_lambda = ttk.Entry(g, textvariable=self.var_blk_delay_lambda, width=6)
        self.ent_blk_delay_lambda.grid(row=3, column=3, sticky=tk.W, padx=(4, 6), pady=2)

        ttk.Label(g, text="Mean (s):").grid(row=3, column=4, sticky=tk.W, pady=2)
        self.ent_blk_delay_mean = ttk.Entry(g, textvariable=self.var_blk_delay_mean, width=6)
        self.ent_blk_delay_mean.grid(row=3, column=5, sticky=tk.W, padx=(4, 6), pady=2)

        ttk.Label(g, text="SD (s):").grid(row=3, column=6, sticky=tk.W, pady=2)
        self.ent_blk_delay_sd = ttk.Entry(g, textvariable=self.var_blk_delay_sd, width=6)
        self.ent_blk_delay_sd.grid(row=3, column=7, sticky=tk.W, padx=(4, 0), pady=2)

        for col_i in (1, 3, 5, 7):
            g.columnconfigure(col_i, weight=1)

        self.lbl_blk_delay_info = ttk.Label(
            ed, text="", foreground="#475569", font=("TkDefaultFont", 8), wraplength=540
        )
        self.lbl_blk_delay_info.pack(anchor=tk.W, pady=(2, 2))

        # Compact per-block Audio Cues & Post-Trial Grading controls
        cue_row = ttk.Frame(ed)
        cue_row.pack(fill=tk.X, pady=(2, 2))

        ttk.Label(cue_row, text="Audio Cues:").pack(side=tk.LEFT, padx=(0, 4))
        ttk.Label(cue_row, text="Beeps:").pack(side=tk.LEFT)
        self.cb_blk_beeps = ttk.Combobox(
            cue_row, textvariable=self.var_blk_beeps, values=("0", "1", "2"),
            state="readonly", width=3,
        )
        self.cb_blk_beeps.pack(side=tk.LEFT, padx=(2, 6))

        ttk.Label(cue_row, text="Gap (s):").pack(side=tk.LEFT)
        self.ent_blk_beep_gap = ttk.Entry(cue_row, textvariable=self.var_blk_beep_gap, width=5)
        self.ent_blk_beep_gap.pack(side=tk.LEFT, padx=(2, 8))

        ttk.Label(cue_row, text="Voice Cue:").pack(side=tk.LEFT)
        self.cb_blk_voice_mode = ttk.Combobox(
            cue_row, textvariable=self.var_blk_voice_mode, values=VOICE_CUE_MODES,
            state="readonly", width=13,
        )
        self.cb_blk_voice_mode.pack(side=tk.LEFT, padx=(2, 4))
        self.ent_blk_voice_custom = ttk.Entry(cue_row, textvariable=self.var_blk_voice_custom, width=12)
        self.ent_blk_voice_custom.pack(side=tk.LEFT, padx=(0, 8))

        self.chk_blk_grade = ttk.Checkbutton(
            cue_row, text="Speak post-trial grade", variable=self.var_blk_grade_feedback,
        )
        self.chk_blk_grade.pack(side=tk.LEFT)

        # Scrollable per-trial-type repetition counts
        ttk.Label(ed, text="Repetitions per Trial Type in this Block:").pack(anchor=tk.W, pady=(4, 2))
        cnt_outer = ttk.Frame(ed)
        cnt_outer.pack(fill=tk.BOTH, expand=True)

        self.cnt_canvas = tk.Canvas(cnt_outer, height=96, highlightthickness=0, borderwidth=0)
        cnt_sb = ttk.Scrollbar(cnt_outer, orient=tk.VERTICAL, command=self.cnt_canvas.yview)
        self.cnt_inner = ttk.Frame(self.cnt_canvas)
        self._cnt_win = self.cnt_canvas.create_window((0, 0), window=self.cnt_inner, anchor=tk.NW)
        self.cnt_canvas.configure(yscrollcommand=cnt_sb.set)

        self.cnt_canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        cnt_sb.pack(side=tk.RIGHT, fill=tk.Y)

        self.cnt_inner.bind("<Configure>", lambda _e: self.cnt_canvas.configure(scrollregion=self.cnt_canvas.bbox("all")))
        self.cnt_canvas.bind("<Configure>", lambda e: self.cnt_canvas.itemconfigure(self._cnt_win, width=e.width))

    def _build_flow_pane(self, parent: ttk.LabelFrame) -> None:
        """Scrollable right-hand visual diagram of sequential color-coded experiment blocks."""
        ttk.Label(
            parent,
            text="Click a block card to edit it (colors match Timeline):",
            foreground="#555555",
            font=("TkDefaultFont", 8),
        ).pack(anchor=tk.W, pady=(0, 4))

        wrap = ttk.Frame(parent)
        wrap.pack(fill=tk.BOTH, expand=True)

        self.flow_canvas = tk.Canvas(wrap, bg="#ffffff", highlightthickness=1, highlightbackground="#cbd5e1")
        flow_sb = ttk.Scrollbar(wrap, orient=tk.VERTICAL, command=self.flow_canvas.yview)
        self.flow_inner = ttk.Frame(self.flow_canvas)
        self._flow_win = self.flow_canvas.create_window((0, 0), window=self.flow_inner, anchor=tk.NW)
        self.flow_canvas.configure(yscrollcommand=flow_sb.set)

        self.flow_canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        flow_sb.pack(side=tk.RIGHT, fill=tk.Y)

        self.flow_inner.bind("<Configure>", lambda _e: self.flow_canvas.configure(scrollregion=self.flow_canvas.bbox("all")))
        self.flow_canvas.bind("<Configure>", lambda e: self.flow_canvas.itemconfigure(self._flow_win, width=e.width))

    def _redraw_block_flow(self) -> None:
        """Rebuild the color-coded sequential block flow cards on the right side."""
        for child in self.flow_inner.winfo_children():
            child.destroy()

        if not self.blocks:
            ttk.Label(self.flow_inner, text="No blocks yet.\nClick 'Add Block' or '+ Quiet Stance...'",
                      foreground="#666666", justify=tk.CENTER).pack(pady=24, padx=8)
            return

        defs, _ = self._collect_defaults()
        by_id = {tt["id"]: tt for tt in self.trial_types}
        for idx, blk in enumerate(self.blocks):
            card_bg, accent, _tint = BLOCK_PALETTE[idx % len(BLOCK_PALETTE)]
            is_sel = (idx == self.selected_blk_idx)
            counts = blk.get("counts") or {}
            n_trials = sum(max(0, int(v)) for v in counts.values())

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
                ret = protocol.estimate_move_kinematics(d, 100.0)["duration_s"] if d > 0 else 0.0
                est_s += c * (d_avg + mv + settle + ret)

            outer = tk.Frame(
                self.flow_inner,
                bg=accent if is_sel else "#cbd5e1",
                bd=0,
                padx=2 if is_sel else 1,
                pady=2 if is_sel else 1,
                cursor="hand2",
            )
            outer.pack(fill=tk.X, padx=6, pady=(4 if idx == 0 else 1, 1))

            card = tk.Frame(outer, bg=card_bg, bd=0)
            card.pack(fill=tk.X)

            stripe = tk.Frame(card, bg=accent, width=6)
            stripe.pack(side=tk.LEFT, fill=tk.Y)

            body = tk.Frame(card, bg=card_bg, padx=7, pady=4)
            body.pack(side=tk.LEFT, fill=tk.X, expand=True)

            bname = blk.get("name") or f"Block {idx + 1}"
            order_short = {
                "predictable_blocked": "Predictable",
                "unpredictable_random": "Random",
                "unpredictable_pseudo": "Pseudo-Rand",
                "alternating": "Alternating",
            }.get(blk.get("order_mode", ""), blk.get("order_mode", ""))

            lbl1 = tk.Label(
                body,
                text=f"{idx + 1}. {bname}",
                bg=card_bg,
                fg=accent,
                font=("TkDefaultFont", 9, "bold"),
                anchor=tk.W,
            )
            lbl1.pack(fill=tk.X)

            cond = str(blk.get("condition") or "").strip()
            meta_txt = f"{n_trials} trial{'s' if n_trials != 1 else ''} · ~{est_s:.0f} s · {order_short}"
            lbl2 = tk.Label(
                body,
                text=meta_txt,
                bg=card_bg,
                fg="#1e293b",
                font=("TkDefaultFont", 8),
                anchor=tk.W,
            )
            lbl2.pack(fill=tk.X)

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
            delay_txt = f"Delay: {format_block_delay(blk)}{cue_suffix}" + (f" | {cond}" if cond else "")
            lbl3 = tk.Label(
                body,
                text=delay_txt,
                bg=card_bg,
                fg="#475569",
                font=("TkDefaultFont", 8),
                anchor=tk.W,
                wraplength=220,
                justify=tk.LEFT,
            )
            lbl3.pack(fill=tk.X)

            def _select_this(_ev=None, bi=idx):
                self._refresh_blk_tree(select_idx=bi)
                self._populate_blk_form()
                self._redraw_block_flow()

            for w in (outer, card, stripe, body, lbl1, lbl2, lbl3):
                w.bind("<Button-1>", _select_this)

            if idx < len(self.blocks) - 1:
                tk.Label(
                    self.flow_inner,
                    text="↓",
                    bg="#ffffff",
                    fg="#64748b",
                    font=("TkDefaultFont", 10, "bold"),
                ).pack(pady=0)

    def _build_preview_pane(self, parent: ttk.LabelFrame) -> None:
        # Summary / action strip
        bar = ttk.Frame(parent)
        bar.pack(fill=tk.X, pady=(0, 4))

        ttk.Button(bar, text="Rebuild Preview", command=self._on_rebuild).pack(side=tk.LEFT, padx=(0, 4))
        ttk.Button(bar, text="Reshuffle (Seed + 1)", command=self._on_reshuffle).pack(side=tk.LEFT, padx=(0, 10))

        self.lbl_status = ttk.Label(bar, text="Ready", font=("TkDefaultFont", 10, "bold"))
        self.lbl_status.pack(side=tk.LEFT, fill=tk.X, expand=True)

        # Notebook tabs
        self.nb = ttk.Notebook(parent)
        self.nb.pack(fill=tk.BOTH, expand=True)
        self.nb.bind("<<NotebookTabChanged>>", self._on_tab_changed)

        # Tab 1: Trial Table
        tab_tbl = ttk.Frame(self.nb, padding=4)
        self.nb.add(tab_tbl, text="Trial Table")

        cols = ("num", "block", "label", "axis", "dist", "speed", "delay", "dur", "accel_g")
        self.prev_tree = ttk.Treeview(tab_tbl, columns=cols, show="headings", selectmode="browse")
        headers = [
            ("num", "#", 45, tk.CENTER),
            ("block", "Block", 120, tk.W),
            ("label", "Label", 200, tk.W),
            ("axis", "Axis", 65, tk.CENTER),
            ("dist", "Dist (mm)", 85, tk.E),
            ("speed", "Speed (mm/s)", 95, tk.E),
            ("delay", "Delay (s)", 80, tk.E),
            ("dur", "Dur (s)", 75, tk.E),
            ("accel_g", "Peak (G)", 75, tk.E),
        ]
        for cid, text, width, anchor in headers:
            self.prev_tree.heading(cid, text=text)
            self.prev_tree.column(cid, width=width, minwidth=40, anchor=anchor)
        self.prev_tree.tag_configure("odd", background="#f6f8fa")

        ysb = ttk.Scrollbar(tab_tbl, orient=tk.VERTICAL, command=self.prev_tree.yview)
        xsb = ttk.Scrollbar(tab_tbl, orient=tk.HORIZONTAL, command=self.prev_tree.xview)
        self.prev_tree.configure(yscrollcommand=ysb.set, xscrollcommand=xsb.set)
        self.prev_tree.grid(row=0, column=0, sticky=tk.NSEW)
        ysb.grid(row=0, column=1, sticky=tk.NS)
        xsb.grid(row=1, column=0, sticky=tk.EW)
        tab_tbl.rowconfigure(0, weight=1)
        tab_tbl.columnconfigure(0, weight=1)

        # Tab 2: Timeline Plot
        tab_plot = ttk.Frame(self.nb, padding=4)
        self.nb.add(tab_plot, text="Timeline Plot")
        self._tab_plot = tab_plot

        from matplotlib.figure import Figure

        self.fig = Figure(figsize=(9.5, 3.2), dpi=100)
        self.canvas = _create_mpl_canvas(self.fig, master=tab_plot)
        self.canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # Tab 3: Velocity & Acceleration Profiles (Fastest vs Slowest + System Limits)
        tab_vel = ttk.Frame(self.nb, padding=4)
        self.nb.add(tab_vel, text="Velocity Profiles")
        self._tab_vel = tab_vel
        self.vel_fig = Figure(figsize=(9.5, 3.2), dpi=100)
        self.vel_canvas = _create_mpl_canvas(self.vel_fig, master=tab_vel)
        self.vel_canvas.get_tk_widget().pack(fill=tk.BOTH, expand=True)

        # Tab 4: JSON Preview
        tab_json = ttk.Frame(self.nb, padding=4)
        self.nb.add(tab_json, text="JSON Preview")

        json_bar = ttk.Frame(tab_json)
        json_bar.pack(fill=tk.X, pady=(0, 3))
        ttk.Label(json_bar, text="Read-only preview of exported protocol JSON:").pack(side=tk.LEFT)
        ttk.Button(json_bar, text="Copy JSON", command=self._on_copy_json).pack(side=tk.RIGHT)

        json_wrap = ttk.Frame(tab_json)
        json_wrap.pack(fill=tk.BOTH, expand=True)
        self.txt_json = tk.Text(
            json_wrap, wrap=tk.NONE, state=tk.DISABLED,
            font=("Courier", 10), bg="#fafafa", fg="#1e1e1e", relief=tk.SOLID, borderwidth=1,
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

        # Trial type editor live kinematics & safety check
        for var in (self.var_tt_axis, self.var_tt_dist, self.var_tt_speed, self.var_def_speed):
            var.trace_add("write", lambda *_a: self._update_tt_kinematics())

        # Block editor live sync
        for var in (
            self.var_blk_name, self.var_blk_cond, self.var_blk_order,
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
        state = tk.NORMAL if self.var_cues_enabled.get() else tk.DISABLED
        self.ent_cues_beeps.configure(state=state)
        self.ent_cues_interval.configure(state=state)
        self.chk_cues_wn.configure(state=state)
        self._on_global_change()

    def _update_delay_widget_states(self) -> None:
        mode = DELAY_FROM_LABEL.get(self.var_blk_delay_mode.get(), "none")
        self.ent_blk_delay_s.configure(state=tk.NORMAL if mode == "fixed" else tk.DISABLED)
        rng_state = tk.NORMAL if mode in ("random_uniform", "random_exponential", "random_normal") else tk.DISABLED
        self.ent_blk_delay_min.configure(state=rng_state)
        self.ent_blk_delay_max.configure(state=rng_state)
        exp_state = tk.NORMAL if mode == "random_exponential" else tk.DISABLED
        self.ent_blk_delay_median.configure(state=exp_state)
        self.ent_blk_delay_lambda.configure(state=exp_state)
        norm_state = tk.NORMAL if mode == "random_normal" else tk.DISABLED
        self.ent_blk_delay_mean.configure(state=norm_state)
        self.ent_blk_delay_sd.configure(state=norm_state)
        self._update_blk_cue_widget_states()
        self._update_blk_delay_info()

    def _update_blk_cue_widget_states(self) -> None:
        try:
            beeps = int(self.var_blk_beeps.get().strip())
        except ValueError:
            beeps = 0
        self.ent_blk_beep_gap.configure(state=tk.NORMAL if beeps >= 2 else tk.DISABLED)
        vmode = self.var_blk_voice_mode.get()
        self.ent_blk_voice_custom.configure(state=tk.NORMAL if vmode == "Custom" else tk.DISABLED)

    def _update_blk_delay_info(self) -> None:
        """Show live exact truncated stats, rising-hazard note, and low-mass / cue-overlap warnings."""
        mode = DELAY_FROM_LABEL.get(self.var_blk_delay_mode.get(), "none")
        notes: list[str] = []
        color = "#475569"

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
                color = "#b71c1c"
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
                    color = "#b71c1c"
                else:
                    notes.append(
                        f"Normal ({mass * 100.0:.0f}% mass in [{lo:g}, {hi:g}] s) — rising hazard near Max "
                        f"(use Exponential for flat hazard)"
                    )
            except Exception as exc:
                notes.append(f"Normal params: {exc}")
                color = "#b71c1c"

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
                if color == "#475569":
                    color = "#b45309"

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

            self._refresh_tt_tree(select_idx=0 if self.trial_types else None)
            self._refresh_blk_tree(select_idx=0 if self.blocks else None)
            self._populate_tt_form()
            self._populate_blk_form()
            self._update_tt_kinematics()
        finally:
            self._suspend = False

        title_suffix = f" — {path.name}" if path else ""
        self.root.title(f"Hexapod Experiment Builder — UofC{title_suffix}")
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
        raw_to_keep = spec if cfg.get("inferred") else None
        self._apply_config(cfg, raw_spec=raw_to_keep, path=path)

    # ------------------------------------------------------------------ Trial Types Logic

    def _refresh_tt_tree(self, select_idx: int | None = None) -> None:
        self.tt_tree.delete(*self.tt_tree.get_children())
        defs, _ = self._collect_defaults()
        def_speed = defs.get("peak_speed_mm_s", 150.0)

        for idx, tt in enumerate(self.trial_types):
            errs = protocol.validate_trial_type(tt, defs)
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
        lo, hi = LIMITS_MM[axis_id]
        self.lbl_tt_limits.configure(text=f"Safe range: [{lo:g}, +{hi:g}] mm, speed <= {command.MAX_PEAK_SPEED_MM_S:g}")

        defs, _ = self._collect_defaults()
        spd_txt = self.var_tt_speed.get().strip()
        cand = {
            "axis": axis_name,
            "distance_mm": self.var_tt_dist.get().strip(),
            "peak_speed_mm_s": spd_txt if spd_txt else defs.get("peak_speed_mm_s"),
        }
        errs = protocol.validate_trial_type(cand, defs)
        if errs:
            self.lbl_tt_kin.configure(text="Warning: " + "; ".join(errs), foreground="#b71c1c")
            return
        dist = float(cand["distance_mm"])
        speed = float(cand["peak_speed_mm_s"])
        kin = protocol.estimate_move_kinematics(dist, speed)
        if dist == 0:
            self.lbl_tt_kin.configure(
                text=f"Stationary / Catch (0 mm)  |  Move slot: {kin['duration_s']:.3f} s  |  0.00 G — OK",
                foreground="#1b5e20",
            )
        else:
            perf = protocol.estimate_max_performance(dist)
            warn_g = kin["peak_accel_g"] > protocol.PLATFORM_MAX_ACCEL_G
            self.lbl_tt_kin.configure(
                text=(
                    f"Dur: {kin['duration_s']:.3f} s | Peak: {kin['peak_accel_g']:.2f} G "
                    f"(rig max @ {abs(dist):g} mm: {perf['max_achievable_speed_mm_s']:.0f} mm/s, {perf['limiting_factor']})"
                ),
                foreground="#b71c1c" if warn_g else "#1b5e20",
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
        errs = protocol.validate_trial_type(tt, defs)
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
        self._refresh_blk_tree(select_idx=self.selected_blk_idx)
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
            self._refresh_blk_tree(select_idx=self.selected_blk_idx)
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
            self._refresh_blk_tree(select_idx=len(self.blocks) - 1)
            self._populate_blk_form()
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
        self._refresh_blk_tree(select_idx=self.selected_blk_idx)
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
        self._refresh_blk_tree(select_idx=self.selected_blk_idx)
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
        self._refresh_blk_tree(select_idx=self.selected_blk_idx)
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
        self._refresh_blk_tree(select_idx=self.selected_blk_idx)
        self._rebuild_preview()

    # ------------------------------------------------------------------ Blocks Logic

    def _refresh_blk_tree(self, select_idx: int | None = None) -> None:
        self.blk_tree.delete(*self.blk_tree.get_children())
        for idx, blk in enumerate(self.blocks):
            order_lbl = ORDER_LABELS.get(blk.get("order_mode", "predictable_blocked"), blk.get("order_mode", ""))
            self.blk_tree.insert(
                "", tk.END, iid=str(idx),
                values=(
                    idx + 1,
                    blk.get("name", f"Block {idx + 1}"),
                    order_lbl,
                    format_block_delay(blk),
                    format_block_counts(blk, self.trial_types),
                ),
            )
        if select_idx is not None and 0 <= select_idx < len(self.blocks):
            self.selected_blk_idx = select_idx
            self.blk_tree.selection_set(str(select_idx))
            self.blk_tree.see(str(select_idx))
        elif not self.blocks:
            self.selected_blk_idx = None

    def _rebuild_block_count_widgets(self) -> None:
        for child in self.cnt_inner.winfo_children():
            child.destroy()
        self._count_vars.clear()

        if self.selected_blk_idx is None or not (0 <= self.selected_blk_idx < len(self.blocks)):
            ttk.Label(self.cnt_inner, text="Select or add a block above.", foreground="#666666").pack(anchor=tk.W)
            return

        blk = self.blocks[self.selected_blk_idx]
        counts = blk.setdefault("counts", {})

        if not self.trial_types:
            ttk.Label(self.cnt_inner, text="Add at least one trial type on the left.", foreground="#666666").pack(anchor=tk.W)
            return

        for r, tt in enumerate(self.trial_types):
            tid = tt["id"]
            var = tk.StringVar(value=str(int(counts.get(tid, 0))))
            self._count_vars[tid] = var
            var.trace_add("write", lambda *_a, t_id=tid, v=var: self._on_blk_count_change(t_id, v))

            axis_name = protocol.AXIS_NAMES.get(protocol.AXES.get(tt.get("axis"), 1), str(tt.get("axis")))
            lbl_text = f"{tt['label']}  [{axis_name}, {float(tt['distance_mm']):+g} mm]"
            ttk.Label(self.cnt_inner, text=lbl_text).grid(row=r, column=0, sticky=tk.W, padx=(2, 8), pady=1)
            ttk.Spinbox(self.cnt_inner, from_=0, to=command.N_MAX, textvariable=var, width=6).grid(row=r, column=1, sticky=tk.E, pady=1)
        self.cnt_inner.columnconfigure(0, weight=1)

    def _populate_blk_form(self) -> None:
        self._suspend = True
        try:
            if self.selected_blk_idx is None or not (0 <= self.selected_blk_idx < len(self.blocks)):
                self.var_blk_name.set("")
                self.var_blk_cond.set("")
                self.var_blk_order.set(ORDER_LABELS["predictable_blocked"])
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
                self.var_blk_order.set(ORDER_LABELS.get(blk.get("order_mode", "predictable_blocked"), ORDER_LABELS["predictable_blocked"]))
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
                            beeps_val = min(2, max(0, int(self.var_cues_beeps.get().strip())))
                        except ValueError:
                            beeps_val = 0
                    else:
                        beeps_val = 0
                else:
                    beeps_val = min(2, max(0, int(beeps_raw)))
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

    def _on_blk_select(self, _event=None) -> None:
        if self._suspend:
            return
        sel = self.blk_tree.selection()
        if not sel:
            return
        self.selected_blk_idx = int(sel[0])
        self._populate_blk_form()
        self._redraw_block_flow()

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
            blk["beeps"] = min(2, max(0, int(self.var_blk_beeps.get().strip())))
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
        self._update_blk_row(self.selected_blk_idx)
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
        self._update_blk_row(self.selected_blk_idx)
        self._rebuild_preview()

    def _update_blk_row(self, idx: int) -> None:
        if not (0 <= idx < len(self.blocks)):
            return
        blk = self.blocks[idx]
        order_lbl = ORDER_LABELS.get(blk.get("order_mode", "predictable_blocked"), blk.get("order_mode", ""))
        self.blk_tree.item(
            str(idx),
            values=(
                idx + 1,
                blk.get("name", f"Block {idx + 1}"),
                order_lbl,
                format_block_delay(blk),
                format_block_counts(blk, self.trial_types),
            ),
        )

    def _on_blk_add(self) -> None:
        default_counts = {tt["id"]: 5 for tt in self.trial_types[:2]}
        new_blk = {
            "name": f"Block {len(self.blocks) + 1}",
            "condition": "",
            "order_mode": "unpredictable_pseudo",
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
        self.blocks.append(new_blk)
        self.loaded_raw_spec = None
        new_idx = len(self.blocks) - 1
        self._refresh_blk_tree(select_idx=new_idx)
        self._populate_blk_form()
        self._rebuild_preview()

    def _on_blk_duplicate(self) -> None:
        if self.selected_blk_idx is None or not (0 <= self.selected_blk_idx < len(self.blocks)):
            return
        dup = copy.deepcopy(self.blocks[self.selected_blk_idx])
        dup["name"] = f"{dup.get('name', 'Block')}_copy"
        insert_at = self.selected_blk_idx + 1
        self.blocks.insert(insert_at, dup)
        self.loaded_raw_spec = None
        self._refresh_blk_tree(select_idx=insert_at)
        self._populate_blk_form()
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
        self._refresh_blk_tree(select_idx=j)
        self._populate_blk_form()
        self._rebuild_preview()

    def _on_blk_delete(self) -> None:
        if self.selected_blk_idx is None or not (0 <= self.selected_blk_idx < len(self.blocks)):
            return
        self.blocks.pop(self.selected_blk_idx)
        self.loaded_raw_spec = None
        next_idx = min(self.selected_blk_idx, len(self.blocks) - 1) if self.blocks else None
        self._refresh_blk_tree(select_idx=next_idx)
        self._populate_blk_form()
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

    def _build_current_spec(self) -> tuple[dict | None, str | None]:
        defs, err = self._collect_defaults()
        if err:
            return None, err
        cues, cerr = self._collect_cues()
        if cerr:
            return None, cerr
        try:
            seed = int(self.var_seed.get().strip())
        except ValueError:
            return None, "Seed must be an integer"
        try:
            spec = protocol.build_protocol_spec(
                name=self.var_name.get().strip() or "experiment",
                description=self.var_desc.get().strip(),
                defaults=defs,
                trial_types=self.trial_types,
                blocks=self.blocks,
                seed=seed,
                cues=cues,
            )
        except Exception as exc:
            return None, str(exc)
        return spec, None

    def _rebuild_preview(self, preserve_raw: bool = False) -> None:
        if preserve_raw and self.loaded_raw_spec is not None:
            spec = self.loaded_raw_spec
            build_err = None
        else:
            spec, build_err = self._build_current_spec()

        self.current_spec = spec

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
        if build_err is not None or spec is None:
            self.lbl_status.configure(text=f"INVALID  |  {build_err}", foreground="#b71c1c")
        else:
            try:
                _name, validated = protocol.validate_spec(spec)
                est_s = protocol.estimate_protocol_duration_s(validated)
                est_min = est_s / 60.0
                csum = command.table_sum(validated)
                n_blks = sum(1 for b in self.blocks if any(int(v) > 0 for v in b.get("counts", {}).values()))
                inferred_note = " (hand-edited JSON loaded; plan inferred)" if (preserve_raw and self.loaded_raw_spec is not None) else ""
                self.lbl_status.configure(
                    text=(
                        f"VALID{inferred_note}  |  {len(validated)} / {command.N_MAX} trials  |  "
                        f"{n_blks} block(s)  |  Est. min duration: ~{est_min:.1f} min  |  "
                        f"Checksum: {csum:.6g}"
                    ),
                    foreground="#1b5e20",
                )
            except Exception as exc:
                self.lbl_status.configure(text=f"INVALID  |  {exc}", foreground="#b71c1c")

        # Update right-hand sequential block flow diagram & active preview plots
        self._redraw_block_flow()
        self._plot_dirty = True
        self._vel_plot_dirty = True
        cur_tab = self.nb.index(self.nb.select())
        if cur_tab == 1:
            self._redraw_plot()
        elif cur_tab == 2:
            self._redraw_vel_plot()

    def _on_tab_changed(self, _event=None) -> None:
        cur_tab = self.nb.index(self.nb.select())
        if cur_tab == 1 and self._plot_dirty:
            self._redraw_plot()
        elif cur_tab == 2 and self._vel_plot_dirty:
            self._redraw_vel_plot()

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
        self.lbl_status.configure(text="Copied JSON preview to clipboard.", foreground="#1565c0")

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
        messagebox.showinfo(
            "Protocol Exported",
            f"Saved validated protocol:\n{out}\n\n"
            f"Name: {name}\n"
            f"Trials: {len(trials)}\n"
            f"Checksum: {command.table_sum(trials):.6g}",
        )

    def _on_export_per_block(self) -> None:
        defs, err = self._collect_defaults()
        if err:
            messagebox.showerror("Cannot Export", err)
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

        try:
            per_block = protocol.build_per_block_specs(
                name=self.var_name.get().strip() or "experiment",
                description=self.var_desc.get().strip(),
                defaults=defs,
                trial_types=self.trial_types,
                blocks=self.blocks,
                seed=seed,
                cues=cues,
            )
            if not per_block:
                raise ValueError("No non-empty blocks to export.")
            for fname, bspec in per_block:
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


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("protocol", nargs="?", help="optional protocol JSON to open on launch")
    parser.add_argument("--preset", help="optional starter preset name to load on launch")
    args = parser.parse_args(argv)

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
