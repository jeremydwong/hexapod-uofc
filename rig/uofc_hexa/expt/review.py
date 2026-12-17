"""Interactive trial browser & per-type averager for recorded hexapod `.npz` sessions.

Load any `.npz` session saved by `hexapod-expt-run`, flip through individual trials,
flag/exclude outliers (e.g., idle soft-start Trial 1), and compute/plot mean ± SD
averages across shared trial types (grouped by condition/block or by perturbation type).

Run:
    uv run hexapod-expt-review path/to/session.npz
    uv run hexapod-expt-review                         # opens latest .npz in <Documents>/hexapod-data-shortterm/expt
    uv run hexapod-expt-review session.npz --mode avg  # open straight in Type-Average view
    uv run hexapod-expt-review session.npz --save-svg avg.svg --export-avg avg.npz

Keyboard shortcuts in the interactive window:
    Left / Right (or j / k) : previous / next trial (in Trial mode) or type (in Average mode)
    a / Tab                 : toggle Trial mode <-> Type Average mode
    v                       : in Average mode, toggle single-type detail <-> all-types overlay
    g                       : toggle grouping (Condition+Type <-> Perturbation Type only)
    e                       : exclude / re-include current trial from group averages
    o                       : toggle background overlay of peer trials of the same type
    b                       : toggle CoP baseline-relative (pre-onset subtracted) vs absolute mm
    s                       : save current figure as SVG alongside the .npz
    q                       : quit
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import sys
from typing import Any

import numpy as np

from uofc_hexa.expt import forces, protocol, svg_utils

AXIS_NAMES = {1: "surge", 2: "sway"}
SOFT_START_LAG_MM = 15.0  # flag trial if actual pose lags command by > 15 mm during MOVETGT


@dataclass
class TrialSlice:
    """One 1 kHz perturbation trial sliced around Speedgoat MOVETGT onset (`t_rel = 0`)."""

    trial_num: int
    onset_idx: int
    t_onset: float
    t_rel: np.ndarray  # (L,) float64 seconds relative to onset
    axis: str  # "surge" or "sway"
    distance_mm: float
    peak_speed_mm_s: float
    block: str = ""
    condition: str = ""
    trial_type: str = ""
    label: str = ""
    # Aligned 1 kHz waveforms (length L)
    cmd_sway: np.ndarray = field(default_factory=lambda: np.zeros(0))
    cmd_surge: np.ndarray = field(default_factory=lambda: np.zeros(0))
    pose_sway: np.ndarray = field(default_factory=lambda: np.zeros(0))
    pose_surge: np.ndarray = field(default_factory=lambda: np.zeros(0))
    fx_r: np.ndarray = field(default_factory=lambda: np.zeros(0))
    fx_l: np.ndarray = field(default_factory=lambda: np.zeros(0))
    fx_tot: np.ndarray = field(default_factory=lambda: np.zeros(0))
    fy_r: np.ndarray = field(default_factory=lambda: np.zeros(0))
    fy_l: np.ndarray = field(default_factory=lambda: np.zeros(0))
    fy_tot: np.ndarray = field(default_factory=lambda: np.zeros(0))
    fz_r: np.ndarray = field(default_factory=lambda: np.zeros(0))
    fz_l: np.ndarray = field(default_factory=lambda: np.zeros(0))
    fz_tot: np.ndarray = field(default_factory=lambda: np.zeros(0))
    cop_x: np.ndarray = field(default_factory=lambda: np.zeros(0))
    cop_y: np.ndarray = field(default_factory=lambda: np.zeros(0))
    cop_x_rel: np.ndarray = field(default_factory=lambda: np.zeros(0))
    cop_y_rel: np.ndarray = field(default_factory=lambda: np.zeros(0))
    ao1: np.ndarray | None = None
    ao2: np.ndarray | None = None
    aux_ai: np.ndarray | None = None  # (L, 4) ai13..ai16 if present
    # Quality diagnostics
    max_lag_mm: float = 0.0
    soft_start_flag: bool = False
    excluded: bool = False

    @property
    def cmd_active(self) -> np.ndarray:
        return self.cmd_surge if self.axis == "surge" else self.cmd_sway

    @property
    def pose_active(self) -> np.ndarray:
        return self.pose_surge if self.axis == "surge" else self.pose_sway

    @property
    def shear_active(self) -> np.ndarray:
        return self.fy_tot if self.axis == "surge" else self.fx_tot

    def group_key(self, group_by: str = "condition") -> str:
        """Return a stable, human-readable group label for averaging across shared trial types."""
        base = self.label or self.trial_type or f"{self.axis} {self.distance_mm:+.0f} mm @ {self.peak_speed_mm_s:.0f} mm/s"
        if group_by == "kinematics":
            return f"{self.axis} {self.distance_mm:+.0f} mm @ {self.peak_speed_mm_s:.0f} mm/s"
        if group_by == "type":
            return base
        # Default "condition": separate by block/condition when present
        if self.block:
            return f"{self.block} | {base}"
        if self.condition:
            return f"{self.condition} | {base}"
        return base


@dataclass
class TypeAverage:
    """Mean ± SD waveforms across all included trials sharing a trial type."""

    group_key: str
    t_rel: np.ndarray
    axis: str
    n_included: int
    n_total: int
    trial_nums_included: list[int]
    trial_nums_excluded: list[int]
    mean: dict[str, np.ndarray]
    sd: dict[str, np.ndarray]


@dataclass
class ReviewSession:
    """Loaded `.npz` session ready for trial browsing and per-type averaging."""

    path: Path
    name: str
    pre_s: float
    post_s: float
    t: np.ndarray
    seq: np.ndarray
    fields: list[str]
    meta: dict[str, Any]
    subject: dict[str, Any]
    stats: dict[str, Any]
    trials: list[TrialSlice]
    has_pose: bool
    has_ao: bool
    has_aux: bool


def _normalize_axis(raw_axis: Any, cmd_sway: np.ndarray, cmd_surge: np.ndarray) -> str:
    if isinstance(raw_axis, str):
        low = raw_axis.strip().lower()
        if low in ("surge", "sway"):
            return low
    if isinstance(raw_axis, (int, float)) and int(raw_axis) in AXIS_NAMES:
        return AXIS_NAMES[int(raw_axis)]
    # Fallback: infer from commanded motion magnitude
    su = float(np.nanmax(np.abs(cmd_surge))) if len(cmd_surge) else 0.0
    sw = float(np.nanmax(np.abs(cmd_sway))) if len(cmd_sway) else 0.0
    return "sway" if sw > su else "surge"


def _slice_padded(arr: np.ndarray, idx0: int, n_pre: int, n_post: int) -> np.ndarray:
    """Slice `arr[idx0 - n_pre : idx0 + n_post]` onto a fixed length `n_pre + n_post` with NaN padding."""
    total = n_pre + n_post
    tail_shape = arr.shape[1:]
    out = np.full((total,) + tail_shape, np.nan, dtype=np.float64)
    src_lo = max(0, idx0 - n_pre)
    src_hi = min(len(arr), idx0 + n_post)
    dst_lo = src_lo - (idx0 - n_pre)
    dst_hi = dst_lo + (src_hi - src_lo)
    if src_hi > src_lo:
        out[dst_lo:dst_hi] = arr[src_lo:src_hi]
    return out


def load_session(
    path: str | Path,
    *,
    pre_s: float = 0.5,
    post_s: float = 2.0,
    auto_exclude_soft_start: bool = False,
) -> ReviewSession:
    """Load any compact v2/v3 or legacy v1 `.npz` session and extract aligned 1 kHz trials."""
    p = Path(path)
    if not p.is_file():
        raise FileNotFoundError(f"Session file not found: {p}")

    with np.load(p, allow_pickle=False) as z:
        fields = [str(f) for f in z["fields"]]
        col = {f: i for i, f in enumerate(fields)}
        data = np.asarray(z["data"], dtype=np.float64)
        t = np.asarray(z["t"], dtype=np.float64) if "t" in z else data[:, col["t"]].copy()
        seq = np.asarray(z["seq"], dtype=np.float64) if "seq" in z else data[:, col["seq"]].copy()
        meta = json.loads(str(z["meta_json"])) if "meta_json" in z else {}

        n = len(data)
        ai0 = col["ai1"]
        ai12 = data[:, ai0:ai0 + 12] if n else np.zeros((0, 12), dtype=np.float64)
        loads = forces.plate_loads(ai12)  # (N, 2, 6): R/L x [Fx, Fy, Fz, Mx, My, Mz]

        if "cop_mm" in z and len(z["cop_mm"]) == n:
            cop_mm = np.asarray(z["cop_mm"], dtype=np.float64)
        else:
            _, cop_mm = forces.combined_many(ai12)

        if "pose_1khz_mm" in z and len(z["pose_1khz_mm"]) == n:
            pose_mm = np.asarray(z["pose_1khz_mm"], dtype=np.float64)
        else:
            pose_mm = np.full((n, 3), np.nan, dtype=np.float64)

        if "cmd_1khz_mm" in z and len(z["cmd_1khz_mm"]) == n:
            cmd_mm = np.asarray(z["cmd_1khz_mm"], dtype=np.float64)
        else:
            cmd_mm = np.column_stack([data[:, col["sp_sway"]], data[:, col["sp_surge"]], data[:, col["sp_heave"]]])

        ao1 = data[:, col["ao1"]] if "ao1" in col else None
        ao2 = data[:, col["ao2"]] if "ao2" in col else None
        aux_ai = data[:, col["ai13"]:col["ai16"] + 1] if ("ai13" in col and "ai16" in col) else None

    has_pose = bool(np.any(np.isfinite(pose_mm)))
    has_ao = bool(ao1 is not None and (np.nanmax(np.abs(ao1)) > 1e-3 or (ao2 is not None and np.nanmax(np.abs(ao2)) > 1e-3)))
    has_aux = bool(aux_ai is not None and np.nanmax(np.abs(aux_ai)) > 1e-3)

    # Identify trial perturbation onsets: events bit 1 (fallback: state rising into 2 = MOVETGT)
    events = np.rint(data[:, col["events"]]).astype(np.int64) if n else np.zeros(0, dtype=np.int64)
    onset_indices = np.flatnonzero((events & 1) != 0)
    if len(onset_indices) == 0 and n >= 2:
        state_arr = np.rint(data[:, col["state"]]).astype(np.int64)
        onset_indices = np.flatnonzero((state_arr[1:] == 2) & (state_arr[:-1] != 2)) + 1

    proto = meta.get("protocol") or {}
    proto_defaults = proto.get("defaults") or {}
    proto_trials = proto.get("trials") or []

    # Sample spacing (normally 1 kHz = 0.001 s)
    dt = float(np.median(np.diff(t))) if len(t) >= 2 else 0.001
    if not math.isfinite(dt) or dt <= 0:
        dt = 0.001
    n_pre = max(1, int(round(pre_s / dt)))
    n_post = max(1, int(round(post_s / dt)))
    t_rel = (np.arange(n_pre + n_post, dtype=np.float64) - n_pre) * dt

    fx_r = loads[:, 0, 0]
    fx_l = loads[:, 1, 0]
    fy_r = loads[:, 0, 1]
    fy_l = loads[:, 1, 1]
    fz_r = loads[:, 0, 2]
    fz_l = loads[:, 1, 2]
    fx_tot = fx_r + fx_l
    fy_tot = fy_r + fy_l
    fz_tot = fz_r + fz_l

    trials: list[TrialSlice] = []
    for k, idx in enumerate(onset_indices, start=1):
        # Match protocol metadata row (prefer Speedgoat trial index when in range, else ordinal k)
        sg_tr = int(round(float(data[idx, col["trial"]])))
        spec_row = {}
        if 1 <= sg_tr <= len(proto_trials):
            spec_row = proto_trials[sg_tr - 1]
        elif 1 <= k <= len(proto_trials):
            spec_row = proto_trials[k - 1]

        c_sw = _slice_padded(cmd_mm[:, 0], int(idx), n_pre, n_post)
        c_su = _slice_padded(cmd_mm[:, 1], int(idx), n_pre, n_post)
        p_sw = _slice_padded(pose_mm[:, 0], int(idx), n_pre, n_post)
        p_su = _slice_padded(pose_mm[:, 1], int(idx), n_pre, n_post)

        axis = _normalize_axis(spec_row.get("axis"), c_sw, c_su)
        dist = float(spec_row.get("distance_mm")) if spec_row.get("distance_mm") is not None else float(
            c_su[np.nanargmax(np.abs(c_su))] if axis == "surge" else c_sw[np.nanargmax(np.abs(c_sw))]
        )
        speed = float(spec_row.get("peak_speed_mm_s", proto_defaults.get("peak_speed_mm_s", 150.0)))

        cx = _slice_padded(cop_mm[:, 0], int(idx), n_pre, n_post)
        cy = _slice_padded(cop_mm[:, 1], int(idx), n_pre, n_post)
        pre_mask = (t_rel >= -min(pre_s, 0.5)) & (t_rel <= 0.0)
        cx_base = float(np.nanmean(cx[pre_mask])) if np.any(np.isfinite(cx[pre_mask])) else 0.0
        cy_base = float(np.nanmean(cy[pre_mask])) if np.any(np.isfinite(cy[pre_mask])) else 0.0

        # Soft-start / sluggish arrival check: compare actual pose vs commanded target
        # 250 ms after the commanded smoothstep finishes (allows normal ~100-150 ms mechanical delay,
        # while cleanly catching idle soft-start creeps that are still far short of target).
        c_act = c_su if axis == "surge" else c_sw
        p_act = p_su if axis == "surge" else p_sw
        move_T = max(0.2, 1.875 * abs(dist) / max(speed, 1.0)) if abs(dist) > 0 else 0.2
        t_check = min(post_s - 0.05, move_T + 0.25)
        check_idx = int(np.argmin(np.abs(t_rel - t_check)))
        if has_pose and np.isfinite(p_act[check_idx]) and np.isfinite(c_act[check_idx]):
            arrival_err = float(abs(c_act[check_idx] - p_act[check_idx]))
        else:
            arrival_err = 0.0
        soft_flag = bool(has_pose and abs(dist) >= 10.0 and arrival_err > max(SOFT_START_LAG_MM, 0.20 * abs(dist)))

        trials.append(TrialSlice(
            trial_num=k,
            onset_idx=int(idx),
            t_onset=float(t[idx]),
            t_rel=t_rel.copy(),
            axis=axis,
            distance_mm=dist,
            peak_speed_mm_s=speed,
            block=str(spec_row.get("block") or ""),
            condition=str(spec_row.get("condition") or ""),
            trial_type=str(spec_row.get("trial_type") or ""),
            label=str(spec_row.get("label") or ""),
            cmd_sway=c_sw,
            cmd_surge=c_su,
            pose_sway=p_sw,
            pose_surge=p_su,
            fx_r=_slice_padded(fx_r, int(idx), n_pre, n_post),
            fx_l=_slice_padded(fx_l, int(idx), n_pre, n_post),
            fx_tot=_slice_padded(fx_tot, int(idx), n_pre, n_post),
            fy_r=_slice_padded(fy_r, int(idx), n_pre, n_post),
            fy_l=_slice_padded(fy_l, int(idx), n_pre, n_post),
            fy_tot=_slice_padded(fy_tot, int(idx), n_pre, n_post),
            fz_r=_slice_padded(fz_r, int(idx), n_pre, n_post),
            fz_l=_slice_padded(fz_l, int(idx), n_pre, n_post),
            fz_tot=_slice_padded(fz_tot, int(idx), n_pre, n_post),
            cop_x=cx,
            cop_y=cy,
            cop_x_rel=cx - cx_base,
            cop_y_rel=cy - cy_base,
            ao1=_slice_padded(ao1, int(idx), n_pre, n_post) if ao1 is not None else None,
            ao2=_slice_padded(ao2, int(idx), n_pre, n_post) if ao2 is not None else None,
            aux_ai=_slice_padded(aux_ai, int(idx), n_pre, n_post) if aux_ai is not None else None,
            max_lag_mm=arrival_err,
            soft_start_flag=soft_flag,
            excluded=bool(auto_exclude_soft_start and soft_flag),
        ))

    return ReviewSession(
        path=p,
        name=str(meta.get("name") or p.stem),
        pre_s=float(pre_s),
        post_s=float(post_s),
        t=t,
        seq=seq,
        fields=fields,
        meta=meta,
        subject=dict(meta.get("subject") or {}),
        stats=dict(meta.get("stats") or {}),
        trials=trials,
        has_pose=has_pose,
        has_ao=has_ao,
        has_aux=has_aux,
    )


def group_trials(trials: list[TrialSlice], group_by: str = "condition") -> dict[str, list[TrialSlice]]:
    """Group trials into an ordered dict keyed by shared trial type."""
    groups: dict[str, list[TrialSlice]] = {}
    for tr in trials:
        key = tr.group_key(group_by)
        groups.setdefault(key, []).append(tr)
    return groups


_AVG_CHANNELS = (
    "cmd_active",
    "pose_active",
    "fx_tot",
    "fy_tot",
    "fz_tot",
    "fz_r",
    "fz_l",
    "cop_x",
    "cop_y",
    "cop_x_rel",
    "cop_y_rel",
)


def compute_type_average(group_key: str, trials: list[TrialSlice]) -> TypeAverage:
    """Compute mean and sample SD (NaN-safe) across all non-excluded trials in a group."""
    included = [tr for tr in trials if not tr.excluded]
    excluded = [tr for tr in trials if tr.excluded]
    ref = trials[0]
    t_rel = ref.t_rel
    axis = ref.axis
    L = len(t_rel)

    mean_d: dict[str, np.ndarray] = {}
    sd_d: dict[str, np.ndarray] = {}
    for ch in _AVG_CHANNELS:
        if not included:
            mean_d[ch] = np.full(L, np.nan, dtype=np.float64)
            sd_d[ch] = np.full(L, np.nan, dtype=np.float64)
            continue
        stack = np.vstack([getattr(tr, ch) for tr in included])  # (K, L)
        valid_counts = np.sum(np.isfinite(stack), axis=0)
        with np.errstate(all="ignore"):
            m = np.where(valid_counts > 0, np.nanmean(stack, axis=0), np.nan)
            if stack.shape[0] > 1:
                s = np.where(valid_counts > 1, np.nanstd(stack, axis=0, ddof=1), 0.0)
            else:
                s = np.zeros(L, dtype=np.float64)
            s = np.where(valid_counts > 0, s, np.nan)
        mean_d[ch] = m
        sd_d[ch] = s

    return TypeAverage(
        group_key=group_key,
        t_rel=t_rel,
        axis=axis,
        n_included=len(included),
        n_total=len(trials),
        trial_nums_included=[tr.trial_num for tr in included],
        trial_nums_excluded=[tr.trial_num for tr in excluded],
        mean=mean_d,
        sd=sd_d,
    )


def export_averages_npz(session: ReviewSession, group_by: str, out_path: str | Path) -> Path:
    """Save per-type mean ± SD waveforms (excluding flagged trials) to a clean `.npz` bundle."""
    out = Path(out_path)
    out.parent.mkdir(parents=True, exist_ok=True)
    groups = group_trials(session.trials, group_by=group_by)
    arrays: dict[str, Any] = {}
    summary: list[dict[str, Any]] = []
    for gi, (gkey, gtrials) in enumerate(groups.items()):
        avg = compute_type_average(gkey, gtrials)
        prefix = f"g{gi}"
        arrays[f"{prefix}_t_rel"] = avg.t_rel
        for ch in _AVG_CHANNELS:
            arrays[f"{prefix}_mean_{ch}"] = avg.mean[ch].astype(np.float32)
            arrays[f"{prefix}_sd_{ch}"] = avg.sd[ch].astype(np.float32)
        summary.append({
            "prefix": prefix,
            "group_key": gkey,
            "axis": avg.axis,
            "n_included": avg.n_included,
            "n_total": avg.n_total,
            "trials_included": avg.trial_nums_included,
            "trials_excluded": avg.trial_nums_excluded,
        })
    meta_out = {
        "source_npz": str(session.path),
        "session_name": session.name,
        "subject": session.subject,
        "group_by": group_by,
        "groups": summary,
    }
    arrays["meta_json"] = np.array(json.dumps(meta_out, indent=2))
    np.savez_compressed(out, **arrays)
    return out


def _find_latest_session_in(root: Path) -> Path | None:
    """Return newest session `.npz` inside `root` (including date/subject subfolders)."""
    if not root.is_dir():
        return None
    candidates = [
        p for p in root.rglob("*.npz")
        if p.is_file() and not p.name.endswith("_averages.npz") and not any(part.endswith("_raw") for part in p.parts)
    ]
    candidates.sort(key=lambda p: p.stat().st_mtime, reverse=True)
    return candidates[0] if candidates else None


def find_default_session_path() -> Path | None:
    """Find the most recently modified `.npz` in `<Documents>/hexapod-data-shortterm/expt` (incl. subfolders)."""
    return _find_latest_session_in(protocol.default_data_dir() / "expt")


class TrialReviewer:
    """Interactive Matplotlib trial flipper & per-type averager (works interactively or headlessly)."""

    _TYPE_COLORS = [
        "#2563eb", "#dc2626", "#16a34a", "#9333ea",
        "#ea580c", "#0891b2", "#ca8a04", "#db2777",
    ]

    def __init__(
        self,
        session: ReviewSession,
        *,
        mode: str = "trial",
        group_by: str = "condition",
        show_peers: bool = True,
        cop_relative: bool = True,
        avg_all_types: bool = False,
        interactive: bool = True,
    ):
        import matplotlib.pyplot as plt
        from matplotlib.widgets import Button

        self.plt = plt
        self.session = session
        self.mode = mode if mode in ("trial", "avg") else "trial"
        self.group_by = group_by if group_by in ("condition", "type", "kinematics") else "condition"
        self.show_peers = bool(show_peers)
        self.cop_relative = bool(cop_relative)
        self.avg_all_types = bool(avg_all_types)
        self.interactive = bool(interactive)

        self.trial_idx = 0
        self.group_idx = 0
        self.groups: dict[str, list[TrialSlice]] = {}
        self.group_keys: list[str] = []
        self._rebuild_groups()

        self.fig, self.axes = plt.subplots(4, 1, figsize=(11.5, 8.8), sharex=True)
        self.fig.patch.set_facecolor("#f8fafc")
        self.fig.subplots_adjust(left=0.08, right=0.97, top=0.89, bottom=0.13 if interactive else 0.07, hspace=0.18)

        self._buttons: list[Button] = []
        if interactive:
            self._attach_controls(Button)
            self.fig.canvas.mpl_connect("key_press_event", self._on_key)
        self.redraw()

    def _rebuild_groups(self) -> None:
        self.groups = group_trials(self.session.trials, group_by=self.group_by)
        self.group_keys = list(self.groups.keys())
        if self.group_keys:
            self.group_idx = max(0, min(self.group_idx, len(self.group_keys) - 1))
        else:
            self.group_idx = 0

    def _attach_controls(self, Button) -> None:
        specs = [
            ("Prev", lambda _e: self.step(-1)),
            ("Next", lambda _e: self.step(+1)),
            ("Trial / Avg", lambda _e: self.toggle_mode()),
            ("All Types", lambda _e: self.toggle_all_types()),
            ("Group", lambda _e: self.cycle_group_by()),
            ("Exclude", lambda _e: self.toggle_exclude()),
            ("Peers", lambda _e: self.toggle_peers()),
            ("CoP Rel", lambda _e: self.toggle_cop_rel()),
            ("Save SVG", lambda _e: self.save_current_svg()),
            ("Export Avg", lambda _e: self.save_averages_bundle()),
        ]
        n = len(specs)
        x0, x1 = 0.06, 0.97
        gap = 0.008
        w = (x1 - x0 - gap * (n - 1)) / n
        for i, (label, cb) in enumerate(specs):
            ax_b = self.fig.add_axes([x0 + i * (w + gap), 0.018, w, 0.044])
            btn = Button(ax_b, label, color="#e2e8f0", hovercolor="#cbd5e1")
            btn.label.set_fontsize(8.5)
            btn.on_clicked(cb)
            self._buttons.append(btn)

    def _on_key(self, event) -> None:
        key = (event.key or "").lower()
        if key in ("right", "k", "down"):
            self.step(+1)
        elif key in ("left", "j", "up"):
            self.step(-1)
        elif key in ("a", "tab"):
            self.toggle_mode()
        elif key == "v":
            self.toggle_all_types()
        elif key == "g":
            self.cycle_group_by()
        elif key == "e":
            self.toggle_exclude()
        elif key == "o":
            self.toggle_peers()
        elif key == "b":
            self.toggle_cop_rel()
        elif key == "s":
            self.save_current_svg()
        elif key == "q":
            self.plt.close(self.fig)

    def step(self, delta: int) -> None:
        if self.mode == "trial":
            if self.session.trials:
                self.trial_idx = (self.trial_idx + delta) % len(self.session.trials)
        else:
            if self.group_keys:
                self.avg_all_types = False
                self.group_idx = (self.group_idx + delta) % len(self.group_keys)
        self.redraw()

    def toggle_mode(self) -> None:
        self.mode = "avg" if self.mode == "trial" else "trial"
        if self.mode == "avg" and self.session.trials:
            cur_key = self.session.trials[self.trial_idx].group_key(self.group_by)
            if cur_key in self.group_keys:
                self.group_idx = self.group_keys.index(cur_key)
        self.redraw()

    def toggle_all_types(self) -> None:
        self.mode = "avg"
        self.avg_all_types = not self.avg_all_types
        self.redraw()

    def cycle_group_by(self) -> None:
        order = ("condition", "type", "kinematics")
        self.group_by = order[(order.index(self.group_by) + 1) % len(order)]
        self._rebuild_groups()
        self.redraw()

    def toggle_exclude(self) -> None:
        if self.mode == "trial" and self.session.trials:
            tr = self.session.trials[self.trial_idx]
            tr.excluded = not tr.excluded
            self.redraw()

    def toggle_peers(self) -> None:
        self.show_peers = not self.show_peers
        self.redraw()

    def toggle_cop_rel(self) -> None:
        self.cop_relative = not self.cop_relative
        self.redraw()

    def save_current_svg(self, out_path: str | Path | None = None) -> Path:
        if out_path is None:
            stem = self.session.path.stem
            tag = (
                f"trial{self.session.trials[self.trial_idx].trial_num:02d}"
                if (self.mode == "trial" and self.session.trials)
                else ("avg_all" if self.avg_all_types else f"avg_g{self.group_idx + 1}")
            )
            out = self.session.path.parent / f"{stem}_{tag}.svg"
        else:
            out = Path(out_path)
        saved_path, _warn = svg_utils.save_svg(self.fig, out)
        print(f"Saved figure: {saved_path}")
        return saved_path

    def save_averages_bundle(self, out_path: str | Path | None = None) -> Path:
        out = Path(out_path) if out_path is not None else self.session.path.with_name(f"{self.session.path.stem}_averages.npz")
        saved = export_averages_npz(self.session, self.group_by, out)
        print(f"Saved per-type averages: {saved}")
        return saved

    def _subject_banner(self) -> str:
        s = self.session.subject
        bits = []
        if s.get("name"):
            bits.append(f"Subject: {s['name']}")
        if s.get("height_cm"):
            bits.append(f"H {s['height_cm']:g} cm")
        if s.get("leg_length_cm"):
            bits.append(f"Leg {s['leg_length_cm']:g} cm")
        return " | ".join(bits)

    def redraw(self) -> None:
        for ax in self.axes:
            ax.clear()
            ax.set_facecolor("#ffffff")
            ax.grid(True, alpha=0.25, linestyle="--")

        if not self.session.trials:
            self.fig.suptitle(f"{self.session.name} — No perturbation trials found in recording", fontsize=12, fontweight="bold")
            self.fig.canvas.draw_idle()
            return

        if self.mode == "trial":
            self._draw_single_trial()
        elif self.avg_all_types:
            self._draw_all_types_average()
        else:
            self._draw_single_type_average()

        self.axes[-1].set_xlabel("Time relative to Speedgoat perturbation onset (s)")
        self.axes[-1].set_xlim(-self.session.pre_s, self.session.post_s)
        for ax in self.axes:
            ax.axvline(0.0, color="#64748b", ls=":", lw=1.1, alpha=0.85)
        self.fig.canvas.draw_idle()

    def _draw_single_trial(self) -> None:
        tr = self.session.trials[self.trial_idx]
        gkey = tr.group_key(self.group_by)
        peers = self.groups.get(gkey, [tr])
        avg = compute_type_average(gkey, peers)
        ax_pos, ax_sh, ax_fz, ax_cop = self.axes

        # Background same-type peers + dashed type mean for instant outlier comparison
        if self.show_peers and len(peers) > 1:
            for p in peers:
                if p.trial_num == tr.trial_num:
                    continue
                alpha = 0.14 if p.excluded else 0.25
                ls = ":" if p.excluded else "-"
                ax_pos.plot(p.t_rel, p.pose_active, color="#94a3b8", lw=0.9, alpha=alpha, ls=ls)
                ax_sh.plot(p.t_rel, p.fy_tot if tr.axis == "surge" else p.fx_tot, color="#94a3b8", lw=0.9, alpha=alpha, ls=ls)
                ax_fz.plot(p.t_rel, p.fz_tot, color="#94a3b8", lw=0.9, alpha=alpha, ls=ls)
                cy_p = p.cop_y_rel if self.cop_relative else p.cop_y
                ax_cop.plot(p.t_rel, cy_p, color="#94a3b8", lw=0.9, alpha=alpha, ls=ls)
            if avg.n_included >= 1:
                ax_pos.plot(avg.t_rel, avg.mean["pose_active"], color="#0f172a", lw=1.1, ls="--", alpha=0.55, label=f"type mean (n={avg.n_included})")
                sh_key = "fy_tot" if tr.axis == "surge" else "fx_tot"
                ax_sh.plot(avg.t_rel, avg.mean[sh_key], color="#0f172a", lw=1.1, ls="--", alpha=0.55, label=f"type mean (n={avg.n_included})")
                ax_fz.plot(avg.t_rel, avg.mean["fz_tot"], color="#0f172a", lw=1.1, ls="--", alpha=0.55, label=f"type mean (n={avg.n_included})")

        # Panel 1: Platform displacement (Command vs Actual)
        ax_pos.plot(tr.t_rel, tr.cmd_active, color="#475569", lw=1.6, ls="--", label=f"Cmd {tr.axis}")
        if self.session.has_pose:
            pose_col = "#dc2626" if (tr.excluded or tr.soft_start_flag) else "#2563eb"
            ax_pos.plot(tr.t_rel, tr.pose_active, color=pose_col, lw=2.0, label=f"Actual {tr.axis} (max lag {tr.max_lag_mm:.1f} mm)")
        ax_pos.set_ylabel(f"{tr.axis.capitalize()} (mm)")
        ax_pos.legend(loc="upper right", fontsize=8, frameon=True)

        # Panel 2: Shear forces (AP Fy & ML Fx)
        ax_sh.plot(tr.t_rel, tr.fy_tot, color="#16a34a", lw=1.8, label="Total Fy (AP)")
        ax_sh.plot(tr.t_rel, tr.fx_tot, color="#ea580c", lw=1.3, alpha=0.85, label="Total Fx (ML)")
        ax_sh.set_ylabel("Shear (N)")
        ax_sh.legend(loc="upper right", fontsize=8, frameon=True)

        # Panel 3: Vertical Fz (R, L, Total)
        ax_fz.plot(tr.t_rel, tr.fz_tot, color="#0f172a", lw=1.8, label="Total Fz")
        ax_fz.plot(tr.t_rel, tr.fz_r, color="#ef4444", lw=1.1, alpha=0.75, label="Right Fz")
        ax_fz.plot(tr.t_rel, tr.fz_l, color="#3b82f6", lw=1.1, alpha=0.75, label="Left Fz")
        ax_fz.set_ylabel("Fz (N)")
        ax_fz.legend(loc="upper right", fontsize=8, frameon=True)

        # Panel 4: CoP (baseline-relative or absolute)
        cx = tr.cop_x_rel if self.cop_relative else tr.cop_x
        cy = tr.cop_y_rel if self.cop_relative else tr.cop_y
        tag = "ΔCoP" if self.cop_relative else "CoP"
        ax_cop.plot(tr.t_rel, cy, color="#2563eb", lw=1.8, label=f"{tag} y (AP)")
        ax_cop.plot(tr.t_rel, cx, color="#f59e0b", lw=1.4, label=f"{tag} x (ML)")
        ax_cop.set_ylabel(f"{tag} (mm)")
        ax_cop.legend(loc="upper right", fontsize=8, frameon=True)

        flags = []
        if tr.soft_start_flag:
            flags.append(f"SOFT-START LAG {tr.max_lag_mm:.0f} mm")
        if tr.excluded:
            flags.append("EXCLUDED FROM AVG")
        flag_str = f"  [{ ' | '.join(flags) }]" if flags else ""
        subj = self._subject_banner()
        sub_str = f"  —  {subj}" if subj else ""
        self.fig.suptitle(
            f"Trial {tr.trial_num}/{len(self.session.trials)}  |  {gkey}  |  t0={tr.t_onset:.2f} s{flag_str}\n"
            f"{self.session.name}{sub_str}   [Mode: TRIAL | Group: {self.group_by} | ←/→ flip, A=Avg, E=Exclude, O=Peers, B=CoP, S=Save]",
            fontsize=10.2,
            fontweight="bold",
            color="#b91c1c" if (tr.excluded or tr.soft_start_flag) else "#0f172a",
        )

    def _draw_single_type_average(self) -> None:
        gkey = self.group_keys[self.group_idx]
        gtrials = self.groups[gkey]
        avg = compute_type_average(gkey, gtrials)
        ax_pos, ax_sh, ax_fz, ax_cop = self.axes
        col = self._TYPE_COLORS[self.group_idx % len(self._TYPE_COLORS)]

        # Optional individual trial spaghetti lines
        if self.show_peers:
            for tr in gtrials:
                alpha = 0.14 if tr.excluded else 0.28
                ls = ":" if tr.excluded else "-"
                c_line = "#dc2626" if tr.excluded else "#64748b"
                ax_pos.plot(tr.t_rel, tr.pose_active, color=c_line, lw=0.85, alpha=alpha, ls=ls)
                ax_sh.plot(tr.t_rel, tr.fy_tot if avg.axis == "surge" else tr.fx_tot, color=c_line, lw=0.85, alpha=alpha, ls=ls)
                ax_fz.plot(tr.t_rel, tr.fz_tot, color=c_line, lw=0.85, alpha=alpha, ls=ls)
                ax_cop.plot(tr.t_rel, tr.cop_y_rel if self.cop_relative else tr.cop_y, color=c_line, lw=0.85, alpha=alpha, ls=ls)

        def _plot_band(ax, key, color, label):
            m, s = avg.mean[key], avg.sd[key]
            ax.plot(avg.t_rel, m, color=color, lw=2.1, label=label)
            ax.fill_between(avg.t_rel, m - s, m + s, color=color, alpha=0.20)

        ax_pos.plot(avg.t_rel, avg.mean["cmd_active"], color="#475569", lw=1.4, ls="--", label=f"Cmd {avg.axis}")
        if self.session.has_pose:
            _plot_band(ax_pos, "pose_active", col, f"Actual {avg.axis} (mean ± SD)")
        ax_pos.set_ylabel(f"{avg.axis.capitalize()} (mm)")
        ax_pos.legend(loc="upper right", fontsize=8, frameon=True)

        sh_primary = "fy_tot" if avg.axis == "surge" else "fx_tot"
        sh_lbl = "Fy (AP)" if avg.axis == "surge" else "Fx (ML)"
        _plot_band(ax_sh, sh_primary, "#16a34a", f"Total {sh_lbl} mean ± SD")
        ax_sh.set_ylabel("Shear (N)")
        ax_sh.legend(loc="upper right", fontsize=8, frameon=True)

        _plot_band(ax_fz, "fz_tot", "#0f172a", "Total Fz mean ± SD")
        ax_fz.set_ylabel("Fz (N)")
        ax_fz.legend(loc="upper right", fontsize=8, frameon=True)

        ky = "cop_y_rel" if self.cop_relative else "cop_y"
        kx = "cop_x_rel" if self.cop_relative else "cop_x"
        tag = "ΔCoP" if self.cop_relative else "CoP"
        _plot_band(ax_cop, ky, "#2563eb", f"{tag} y (AP) mean ± SD")
        _plot_band(ax_cop, kx, "#f59e0b", f"{tag} x (ML) mean ± SD")
        ax_cop.set_ylabel(f"{tag} (mm)")
        ax_cop.legend(loc="upper right", fontsize=8, frameon=True)

        excl_note = f", excluded {avg.trial_nums_excluded}" if avg.trial_nums_excluded else ""
        subj = self._subject_banner()
        sub_str = f"  —  {subj}" if subj else ""
        self.fig.suptitle(
            f"Type {self.group_idx + 1}/{len(self.group_keys)}: {gkey}   (n = {avg.n_included}/{avg.n_total} included{excl_note})\n"
            f"{self.session.name}{sub_str}   [Mode: TYPE AVG | Group: {self.group_by} | ←/→ type, V=All Types, A=Trial, G=Group, S=Save]",
            fontsize=10.2,
            fontweight="bold",
            color="#0f172a",
        )

    def _draw_all_types_average(self) -> None:
        ax_pos, ax_sh, ax_fz, ax_cop = self.axes
        tag = "ΔCoP" if self.cop_relative else "CoP"
        ky = "cop_y_rel" if self.cop_relative else "cop_y"

        for gi, gkey in enumerate(self.group_keys):
            avg = compute_type_average(gkey, self.groups[gkey])
            col = self._TYPE_COLORS[gi % len(self._TYPE_COLORS)]
            lbl = f"{gkey} (n={avg.n_included}/{avg.n_total})"
            if self.session.has_pose:
                m, s = avg.mean["pose_active"], avg.sd["pose_active"]
                ax_pos.plot(avg.t_rel, m, color=col, lw=1.9, label=lbl)
                ax_pos.fill_between(avg.t_rel, m - s, m + s, color=col, alpha=0.14)
            else:
                ax_pos.plot(avg.t_rel, avg.mean["cmd_active"], color=col, lw=1.9, label=lbl)

            sh_key = "fy_tot" if avg.axis == "surge" else "fx_tot"
            ms, ss = avg.mean[sh_key], avg.sd[sh_key]
            ax_sh.plot(avg.t_rel, ms, color=col, lw=1.8, label=lbl)
            ax_sh.fill_between(avg.t_rel, ms - ss, ms + ss, color=col, alpha=0.14)

            mf, sf = avg.mean["fz_tot"], avg.sd["fz_tot"]
            ax_fz.plot(avg.t_rel, mf, color=col, lw=1.8)
            ax_fz.fill_between(avg.t_rel, mf - sf, mf + sf, color=col, alpha=0.14)

            mc, sc = avg.mean[ky], avg.sd[ky]
            ax_cop.plot(avg.t_rel, mc, color=col, lw=1.8)
            ax_cop.fill_between(avg.t_rel, mc - sc, mc + sc, color=col, alpha=0.14)

        ax_pos.set_ylabel("Platform (mm)")
        ax_sh.set_ylabel("Active Shear (N)")
        ax_fz.set_ylabel("Total Fz (N)")
        ax_cop.set_ylabel(f"{tag} y (mm)")
        ax_pos.legend(loc="upper right", fontsize=8, frameon=True)

        subj = self._subject_banner()
        sub_str = f"  —  {subj}" if subj else ""
        self.fig.suptitle(
            f"All Trial Types Overlay ({len(self.group_keys)} types, mean ± SD)\n"
            f"{self.session.name}{sub_str}   [Mode: ALL TYPES | Group: {self.group_by} | V=Single Type, A=Trial, G=Group, S=Save]",
            fontsize=10.2,
            fontweight="bold",
            color="#0f172a",
        )


def print_session_summary(session: ReviewSession, group_by: str = "condition") -> None:
    """Print a concise console table of trials and detected groups."""
    groups = group_trials(session.trials, group_by=group_by)
    print(f"\nLoaded: {session.path}  ({session.name})")
    if session.subject and any(session.subject.values()):
        print(f"Subject: {session.subject}")
    print(f"Trials found: {len(session.trials)}  |  Groups ({group_by}): {len(groups)}")
    for tr in session.trials:
        flag = "  [SOFT-START]" if tr.soft_start_flag else ""
        excl = "  [EXCLUDED]" if tr.excluded else ""
        print(
            f"  Trial {tr.trial_num:2d}: t0={tr.t_onset:7.2f}s  {tr.group_key(group_by):<42s}  "
            f"lag={tr.max_lag_mm:5.1f} mm{flag}{excl}"
        )


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument(
        "npz",
        nargs="?",
        type=Path,
        help="Path to recorded .npz session (default: latest .npz in <Documents>/hexapod-data-shortterm/expt)",
    )
    parser.add_argument("--pre", type=float, default=0.5, help="Seconds before onset to show (default: 0.5)")
    parser.add_argument("--post", type=float, default=2.0, help="Seconds after onset to show (default: 2.0)")
    parser.add_argument(
        "--mode",
        choices=["trial", "avg"],
        default="trial",
        help="Initial view mode: single-trial flipper ('trial') or type average ('avg')",
    )
    parser.add_argument(
        "--group-by",
        choices=["condition", "type", "kinematics"],
        default="condition",
        help="How to group shared trials for averaging (default: condition)",
    )
    parser.add_argument(
        "--all-types",
        action="store_true",
        help="In avg mode, overlay all trial types together on one plot",
    )
    parser.add_argument(
        "--auto-exclude-soft-start",
        action="store_true",
        help="Automatically exclude trials whose pose lagged > 15 mm behind command",
    )
    parser.add_argument("--save-svg", type=Path, help="Render headlessly to SVG and exit (no GUI window)")
    parser.add_argument("--export-avg", type=Path, help="Export per-type mean ± SD waveforms to .npz")
    return parser


def main(argv: list[str] | None = None) -> None:
    parser = build_parser()
    args = parser.parse_args(argv)

    target = args.npz
    if target is None:
        target = find_default_session_path()
        if target is None:
            parser.error(
                f"No .npz argument given and no sessions found in {protocol.default_data_dir() / 'expt'}"
            )
    elif target.is_dir():
        found = _find_latest_session_in(target)
        if found is None:
            parser.error(f"No .npz files found in directory: {target}")
        target = found

    session = load_session(
        target,
        pre_s=args.pre,
        post_s=args.post,
        auto_exclude_soft_start=args.auto_exclude_soft_start,
    )
    print_session_summary(session, group_by=args.group_by)

    if args.export_avg is not None:
        out_avg = export_averages_npz(session, args.group_by, args.export_avg)
        print(f"Exported per-type averages to: {out_avg}")

    if args.save_svg is not None:
        import matplotlib
        matplotlib.use("Agg")
        app = TrialReviewer(
            session,
            mode=args.mode,
            group_by=args.group_by,
            avg_all_types=args.all_types,
            interactive=False,
        )
        app.save_current_svg(args.save_svg)
        app.plt.close(app.fig)
        return

    if args.export_avg is not None and len(session.trials) == 0:
        return

    app = TrialReviewer(
        session,
        mode=args.mode,
        group_by=args.group_by,
        avg_all_types=args.all_types,
        interactive=True,
    )
    app.plt.show()


if __name__ == "__main__":
    main()
