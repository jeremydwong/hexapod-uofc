"""Fast pure-NumPy post-trial postural response grading from 1 kHz Speedgoat force-plate data.

Grades a single perturbation trial (ideally called at `S_RETURN` start from the 1 kHz ring buffer)
over `[onset_sg_t, min(arrival_sg_t + 1.0 s, return_sg_t)]` (falling back to `[onset, onset + 1.5 s]`
when arrival/return markers are unavailable), using the last `0.5 s` of `S_HOMED` pre-onset as the
standing CoP & body-weight baseline.

Computes:
  - Peak 2D CoP excursion (`peak_cop_excursion_mm`), AP (`peak_cop_ap_mm`), and ML (`peak_cop_ml_mm`)
  - Settling time (`t_settle_s`) and late-window CoP SD (`settle_sd_mm`)
  - Dual step detector (`stepped`): single-plate unload `< max(20 N, 3% BW)` for `>= 40 ms`
    (bilateral pre-onset load `>= 100 N/plate`), or off-plate total `Fz < 0.85 * BW` for `>= 100 ms`
  - Axis-scaled score `0..100` (`L_axis = 100 mm` surge, `60 mm` sway) with settle penalty
  - Categorical grade: `Excellent` (>=80), `Good` (55-79), `Fair` (<55 or timed out),
    `Stepped` (score <= 20), or `Unloaded` / `Quiet stance` / `Invalid` (no spoken feedback).
"""
from __future__ import annotations

import math
from typing import Any

import numpy as np

from uofc_hexa.expt import forces, packet
from uofc_hexa.expt.fsm import S_FAULT, S_HOMED, S_IDLE, S_MOVETGT, S_PRE_COP, S_RETURN, S_WAIT_COP

_COL = {f: i for i, f in enumerate(packet.FIELDS)}
_SEQ_COL = _COL["seq"]
_T_COL = _COL["t"]
_STATE_COL = _COL["state"]
_TRIAL_COL = _COL["trial"]
_STABLE_S_COL = _COL["stable_s"]
_STABLE_NEED_COL = _COL["stable_need"]
_AI0 = _COL["ai1"]
_MIN_COLS = _AI0 + 12

DEFAULT_GRADE_THRESHOLDS: dict[str, float] = {
    "l_surge_mm": 100.0,
    "l_sway_mm": 60.0,
    "excellent_score": 80.0,
    "good_score": 55.0,
    "step_fz_ratio": 0.35,
    "off_plate_fz_ratio": 0.85,
    "off_plate_unload_ms": 100.0,
    "single_plate_min_fz_n": 20.0,
    "single_plate_bw_ratio": 0.03,
    "single_plate_unload_ms": 40.0,
    "max_packet_loss_pct": 5.0,
    # Legacy / convenience aliases
    "excellent_cop_mm": 20.0,
    "good_cop_mm": 45.0,
    "fair_cop_mm": 95.0,
}

_PRE_BASELINE_MAX_S = 0.5
_FALLBACK_POST_S = 1.5
_ARRIVAL_TAIL_S = 1.0
_MIN_LOADED_FZ_N = 100.0
_STEP_MIN_BASELINE_FZ_N = 200.0
_SINGLE_PLATE_LOADED_FZ_N = 100.0


def _max_contiguous_true_duration_s(mask: np.ndarray, t: np.ndarray) -> float:
    """Return the longest contiguous duration (s) where boolean `mask` is True along timestamps `t`."""
    n = int(len(mask))
    if n == 0 or not bool(np.any(mask)):
        return 0.0
    if n == 1:
        return 0.001
    diffs = np.diff(t)
    pos_diffs = diffs[diffs > 0.0]
    sample_dt = float(np.median(pos_diffs)) if len(pos_diffs) else 0.001

    padded = np.empty(n + 2, dtype=bool)
    padded[0] = False
    padded[1:-1] = mask
    padded[-1] = False
    edges = np.flatnonzero(padded[1:] != padded[:-1])
    starts = edges[0::2]
    ends = edges[1::2] - 1  # inclusive indices into `t`
    durations = (t[ends] - t[starts]) + sample_dt
    return float(np.max(durations)) if len(durations) else 0.0


def _is_quiet_stance_trial(trial_spec: dict[str, Any] | None) -> bool:
    if not isinstance(trial_spec, dict):
        return False
    kind = str(trial_spec.get("trial_kind") or "").strip().lower()
    if kind == "quiet_stance":
        return True
    dist = trial_spec.get("distance_mm")
    if dist is not None:
        try:
            if abs(float(dist)) < 1e-9:
                return True
        except (TypeError, ValueError):
            pass
    return False


def _resolve_axis_scale_mm(trial_spec: dict[str, Any] | None, thr: dict[str, float]) -> float:
    if isinstance(trial_spec, dict):
        override = trial_spec.get("l_axis_mm")
        if override is not None:
            try:
                val = float(override)
                if math.isfinite(val) and val > 1.0:
                    return val
            except (TypeError, ValueError):
                pass
    if "l_axis_mm" in thr and math.isfinite(thr["l_axis_mm"]) and thr["l_axis_mm"] > 1.0:
        return float(thr["l_axis_mm"])
    if isinstance(trial_spec, dict):
        axis = trial_spec.get("axis")
        axis_str = str(axis).strip().lower() if axis is not None else ""
        if axis in (2, 2.0) or axis_str == "sway":
            return max(1.0, float(thr.get("l_sway_mm", 60.0)))
    return max(1.0, float(thr.get("l_surge_mm", 100.0)))


def find_trial_markers(
    seg: np.ndarray,
    *,
    trial_num: int | None = None,
    onset_sg_t: float | None = None,
) -> dict[str, Any]:
    """Extract exact 1 kHz FSM markers from a Speedgoat `(N, K)` packet array.

    Returns dict with `homed_start_sg_t`, `onset_sg_t`, `arrival_sg_t`, `return_sg_t`,
    `timed_out`, `cut_short`, and `stable_need_s` (all None/False when states are unpopulated).
    """
    out: dict[str, Any] = {
        "homed_start_sg_t": None,
        "onset_sg_t": float(onset_sg_t) if onset_sg_t is not None else None,
        "arrival_sg_t": None,
        "return_sg_t": None,
        "timed_out": False,
        "cut_short": False,
        "stable_need_s": None,
    }
    arr_full = np.asarray(seg, dtype=float)
    if arr_full.ndim != 2 or arr_full.shape[0] == 0 or arr_full.shape[1] <= _STABLE_NEED_COL:
        return out

    states_full = np.rint(arr_full[:, _STATE_COL]).astype(int)
    if not bool(np.any(states_full != 0)):
        return out

    t_full = arr_full[:, _T_COL]
    trials_full = np.rint(arr_full[:, _TRIAL_COL]).astype(int)
    has_trials = bool(np.any(trials_full > 0))

    tr_mask = None
    if trial_num is not None and has_trials:
        cand = trials_full == int(trial_num)
        if bool(np.any(cand)):
            tr_mask = cand

    if out["onset_sg_t"] is None:
        move_mask = states_full == S_MOVETGT
        if tr_mask is not None:
            move_mask = move_mask & tr_mask
        idx_move = np.flatnonzero(move_mask)
        if len(idx_move):
            out["onset_sg_t"] = float(t_full[int(idx_move[0])])

    onset = out["onset_sg_t"]
    if onset is None:
        return out

    # Locate onset in the unfiltered segment so stationkeep trials (where trial increments
    # immediately on WAIT_COP exit with no S_RETURN) still see the exact exit timestamp.
    onset_cand = t_full >= (onset - 1e-9)
    if tr_mask is not None:
        onset_cand_tr = onset_cand & tr_mask
        if bool(np.any(onset_cand_tr)):
            onset_cand = onset_cand_tr
    onset_indices = np.flatnonzero(onset_cand)
    if not len(onset_indices):
        return out
    active_start = np.flatnonzero(onset_cand & ((states_full == S_MOVETGT) | (states_full == S_WAIT_COP)))
    onset_idx = int(active_start[0]) if len(active_start) else int(onset_indices[0])

    onset_trial: int | None = None
    if trial_num is not None and tr_mask is not None:
        onset_trial = int(trial_num)
    elif has_trials and int(trials_full[onset_idx]) > 0:
        onset_trial = int(trials_full[onset_idx])

    # HOMED samples immediately preceding onset (for this trial when trial numbers are populated)
    homed_mask = (states_full == S_HOMED) & (t_full < onset)
    if onset_trial is not None:
        homed_tr = homed_mask & (trials_full == onset_trial)
        if bool(np.any(homed_tr)):
            homed_mask = homed_tr
    homed_pre = np.flatnonzero(homed_mask)
    if len(homed_pre):
        out["homed_start_sg_t"] = float(t_full[int(homed_pre[0])])

    pf_states = states_full[onset_idx:]
    pf_t = t_full[onset_idx:]
    pf_trials = trials_full[onset_idx:]

    in_active = (pf_states == S_MOVETGT) | (pf_states == S_WAIT_COP)
    if onset_trial is not None:
        in_active = in_active & (pf_trials == onset_trial)

    exit_i = np.flatnonzero(~in_active)
    end_pos = int(exit_i[0]) if len(exit_i) else len(pf_states)

    active_states = pf_states[:end_pos]
    arr_i = np.flatnonzero(active_states == S_WAIT_COP)
    if len(arr_i):
        out["arrival_sg_t"] = float(pf_t[int(arr_i[0])])

    if len(exit_i):
        exit_pos = int(exit_i[0])
        exit_state = int(pf_states[exit_pos])
        exit_trial = int(pf_trials[exit_pos])
        same_trial_abort = (
            exit_state in (S_FAULT, S_IDLE)
            and (onset_trial is None or exit_trial == onset_trial or exit_state == S_FAULT)
        )
        if same_trial_abort:
            out["cut_short"] = True
        else:
            out["return_sg_t"] = float(pf_t[exit_pos])
            # Inspect last WAIT_COP sample before exit to detect timeout (stable_s < stable_need)
            if len(arr_i):
                last_wait_row = onset_idx + int(arr_i[-1])
                stable_s = float(arr_full[last_wait_row, _STABLE_S_COL])
                stable_need = float(arr_full[last_wait_row, _STABLE_NEED_COL])
                if math.isfinite(stable_need) and stable_need > 0.0:
                    out["stable_need_s"] = stable_need
                    if math.isfinite(stable_s) and stable_s < (stable_need - 1e-3):
                        out["timed_out"] = True

    if bool(np.any((active_states == S_FAULT) | (active_states == S_IDLE))):
        out["cut_short"] = True

    return out


_G_ACCEL = 9.80665
_DEFAULT_HEIGHT_M = 1.75
_LEG_HEIGHT_RATIO = 0.53  # Winter anthropometrics: leg length ≈ 0.53 * standing height
_SURGE_HEIGHT_SCALE = 0.060  # ≈ 105 mm for 175 cm person (~foot-length CoP margin)
_SWAY_HEIGHT_SCALE = 0.035   # ≈ 61 mm for 175 cm person
_TIME_REF_PENDULUM_MULT = 10.0  # T_ref = 10 * sqrt(L_leg / g) ≈ 3.07 s for 175 cm person


def compute_subject_scales(
    subject: dict[str, Any] | None,
    baseline_fz_n: float,
    trial_spec: dict[str, Any] | None,
    thr: dict[str, float],
) -> dict[str, float | None]:
    """Compute dimensionless anthropometric CoP length & pendulum time scales from Subject metadata + Fz.

    Fair across small and tall participants:
      - CoP deviation scales with standing height `H` (or `leg_length / 0.53`), matching foot-length scaling.
      - Return time scales with Hof's inverted-pendulum time constant `tau_0 = sqrt(L_leg / g)`.
      - Body mass `m = baseline_fz / g` is logged alongside height & leg length for downstream analysis.
    """
    height_m: float | None = None
    leg_m: float | None = None
    if isinstance(subject, dict):
        h_cm = subject.get("height_cm")
        if h_cm is not None:
            try:
                hv = float(h_cm)
                if math.isfinite(hv) and 50.0 <= hv <= 260.0:
                    height_m = hv / 100.0
            except (TypeError, ValueError):
                pass
        l_cm = subject.get("leg_length_cm")
        if l_cm is not None:
            try:
                lv = float(l_cm)
                if math.isfinite(lv) and 25.0 <= lv <= 160.0:
                    leg_m = lv / 100.0
            except (TypeError, ValueError):
                pass

    if height_m is None and leg_m is not None:
        height_m = leg_m / _LEG_HEIGHT_RATIO
    eff_height_m = height_m if height_m is not None else _DEFAULT_HEIGHT_M
    eff_leg_m = leg_m if leg_m is not None else (_LEG_HEIGHT_RATIO * eff_height_m)
    mass_kg = (baseline_fz_n / _G_ACCEL) if (math.isfinite(baseline_fz_n) and baseline_fz_n >= _MIN_LOADED_FZ_N) else None

    is_sway = False
    if isinstance(trial_spec, dict):
        axis = trial_spec.get("axis")
        axis_str = str(axis).strip().lower() if axis is not None else ""
        is_sway = axis in (2, 2.0) or axis_str == "sway"

    # Explicit override always wins; else scale with subject height when provided; else fixed defaults.
    l_axis_mm = _resolve_axis_scale_mm(trial_spec, thr)
    has_explicit_override = (
        (isinstance(trial_spec, dict) and trial_spec.get("l_axis_mm") is not None)
        or ("l_axis_mm" in thr)
    )
    if not has_explicit_override and height_m is not None:
        l_axis_mm = (_SWAY_HEIGHT_SCALE if is_sway else _SURGE_HEIGHT_SCALE) * height_m * 1000.0

    tau_pendulum_s = math.sqrt(max(0.25, eff_leg_m) / _G_ACCEL)
    t_ref_s = _TIME_REF_PENDULUM_MULT * tau_pendulum_s
    return {
        "height_m": height_m,
        "leg_length_m": leg_m,
        "mass_kg": mass_kg,
        "l_axis_mm": max(1.0, float(l_axis_mm)),
        "tau_pendulum_s": tau_pendulum_s,
        "t_ref_s": t_ref_s,
    }


def summarize_trial_grades(trial_grades: list[dict[str, Any]]) -> dict[str, Any]:
    """Compute cumulative session/block sums & means of CoP deviation, return time, and scores."""
    valid = [
        g for g in (trial_grades or [])
        if isinstance(g, dict) and str(g.get("grade") or "") not in ("", "Invalid", "Unloaded", "Quiet stance")
    ]
    n = len(valid)
    if n == 0:
        return {
            "n_graded": 0,
            "n_stepped": 0,
            "sum_cop_deviation_mm": 0.0,
            "mean_cop_deviation_mm": None,
            "max_cop_deviation_mm": None,
            "sum_cop_deviation_nd": 0.0,
            "mean_cop_deviation_nd": None,
            "sum_return_time_s": 0.0,
            "mean_return_time_s": None,
            "max_return_time_s": None,
            "sum_return_time_nd": 0.0,
            "mean_return_time_nd": None,
            "sum_score": 0,
            "mean_score": None,
            "summary_grade": "",
        }

    cops_mm = [float(g["peak_cop_excursion_mm"]) for g in valid if g.get("peak_cop_excursion_mm") is not None]
    cops_nd = [float(g["cop_deviation_nd"]) for g in valid if g.get("cop_deviation_nd") is not None]
    rets_s = [float(g["t_settle_s"]) for g in valid if g.get("t_settle_s") is not None]
    rets_nd = [float(g["return_time_nd"]) for g in valid if g.get("return_time_nd") is not None]
    scores = [int(g["score"]) for g in valid if g.get("score") is not None]
    n_stepped = sum(1 for g in valid if g.get("stepped"))
    mean_score = (sum(scores) / len(scores)) if scores else None
    if mean_score is None:
        summary_grade = ""
    elif mean_score >= DEFAULT_GRADE_THRESHOLDS["excellent_score"]:
        summary_grade = "Excellent"
    elif mean_score >= DEFAULT_GRADE_THRESHOLDS["good_score"]:
        summary_grade = "Good"
    else:
        summary_grade = "Fair"

    return {
        "n_graded": n,
        "n_stepped": n_stepped,
        "sum_cop_deviation_mm": round(sum(cops_mm), 2),
        "mean_cop_deviation_mm": round(sum(cops_mm) / len(cops_mm), 2) if cops_mm else None,
        "max_cop_deviation_mm": round(max(cops_mm), 2) if cops_mm else None,
        "sum_cop_deviation_nd": round(sum(cops_nd), 4),
        "mean_cop_deviation_nd": round(sum(cops_nd) / len(cops_nd), 4) if cops_nd else None,
        "sum_return_time_s": round(sum(rets_s), 3),
        "mean_return_time_s": round(sum(rets_s) / len(rets_s), 3) if rets_s else None,
        "max_return_time_s": round(max(rets_s), 3) if rets_s else None,
        "sum_return_time_nd": round(sum(rets_nd), 4),
        "mean_return_time_nd": round(sum(rets_nd) / len(rets_nd), 4) if rets_nd else None,
        "sum_score": int(sum(scores)),
        "mean_score": round(mean_score, 1) if mean_score is not None else None,
        "summary_grade": summary_grade,
    }


def grade_trial_response(
    seg: np.ndarray,
    onset_sg_t: float,
    *,
    arrival_sg_t: float | None = None,
    return_sg_t: float | None = None,
    trial_num: int = 1,
    trial_spec: dict[str, Any] | None = None,
    cop_baseline_mm: tuple[float, float] | None = None,
    subject: dict[str, Any] | None = None,
    score_mode: str = "combined",
    thresholds: dict[str, float] | None = None,
) -> dict[str, Any]:
    """Grade one trial's postural recovery from 1 kHz Speedgoat packets around perturbation onset.

    Parameters
    ----------
    seg:
        `(N, K)` float array of Speedgoat packets in `packet.FIELDS` column order covering pre-onset
        HOMED (`[-0.5, 0) s`) through post-onset response (`[onset, min(arrival + 1.0, return)]`).
    onset_sg_t:
        Speedgoat timestamp `t` (s) at perturbation onset (`S_MOVETGT` start).
    arrival_sg_t:
        Optional Speedgoat timestamp `t` (s) at `S_WAIT_COP` entry (auto-detected from `seg` if omitted).
    return_sg_t:
        Optional Speedgoat timestamp `t` (s) at `S_RETURN` entry (auto-detected from `seg` if omitted).
    trial_num:
        1-based trial number for reporting/logging (default 1).
    trial_spec:
        Optional trial dict (checked for `axis`, `distance_mm`, `trial_kind`, `incomplete`, etc.).
    cop_baseline_mm:
        Optional `(x_mm, y_mm)` fallback standing CoP baseline used only if pre-onset `S_HOMED`
        has fewer than 5 valid loaded CoP samples.
    thresholds:
        Optional overrides for `DEFAULT_GRADE_THRESHOLDS`.
    """
    thr = dict(DEFAULT_GRADE_THRESHOLDS)
    if isinstance(thresholds, dict):
        for k, v in thresholds.items():
            if v is not None:
                thr[k] = float(v)

    onset = float(onset_sg_t)
    tnum = int(trial_num)
    quiet = _is_quiet_stance_trial(trial_spec)
    raw_mode = (
        str(trial_spec.get("grade_mode")).strip().lower()
        if isinstance(trial_spec, dict) and trial_spec.get("grade_mode")
        else str(score_mode or "combined").strip().lower()
    )
    mode = raw_mode if raw_mode in ("combined", "cop", "time") else "combined"
    scales = compute_subject_scales(subject, float("nan"), trial_spec, thr)
    l_axis = float(scales["l_axis_mm"] or 100.0)
    t_ref_s = float(scales["t_ref_s"] or 3.0)

    def _make_result(
        *,
        grade: str,
        score: int,
        spoken_text: str,
        stepped: bool = False,
        peak_exc: float | None = None,
        peak_ap: float | None = None,
        peak_ml: float | None = None,
        settle_sd: float | None = None,
        baseline_fz: float = 0.0,
        min_fz: float | None = None,
        base_cop: np.ndarray | None = None,
        n_samples: int = 0,
        t_settle_s: float | None = None,
        timed_out: bool = False,
        packet_loss_pct: float = 0.0,
        window_end_sg_t: float | None = None,
        invalid_reason: str | None = None,
        cop_nd: float | None = None,
        ret_nd: float | None = None,
        score_cop: int | None = None,
        score_time: int | None = None,
        mass_kg: float | None = None,
    ) -> dict[str, Any]:
        combined_nd = (cop_nd + ret_nd) if (cop_nd is not None and ret_nd is not None) else None
        res: dict[str, Any] = {
            "trial": tnum,
            "onset_sg_t": round(onset, 6),
            "grade": grade,
            "score": int(score),
            "score_mode": mode,
            "score_cop": int(score_cop) if score_cop is not None else None,
            "score_time": int(score_time) if score_time is not None else None,
            "spoken_text": spoken_text,
            "stepped": bool(stepped),
            "peak_cop_excursion_mm": round(peak_exc, 2) if peak_exc is not None else None,
            "cop_deviation_nd": round(cop_nd, 4) if cop_nd is not None else None,
            "peak_cop_ap_mm": round(peak_ap, 2) if peak_ap is not None else None,
            "peak_cop_ml_mm": round(peak_ml, 2) if peak_ml is not None else None,
            "settle_sd_mm": round(settle_sd, 2) if settle_sd is not None else None,
            "baseline_fz_N": round(baseline_fz, 2) if math.isfinite(baseline_fz) else 0.0,
            "mass_kg": round(mass_kg, 2) if (mass_kg is not None and math.isfinite(mass_kg)) else None,
            "height_m": round(float(scales["height_m"]), 3) if scales["height_m"] is not None else None,
            "min_fz_N": round(min_fz, 2) if (min_fz is not None and math.isfinite(min_fz)) else None,
            "baseline_cop_mm": [round(float(base_cop[0]), 2), round(float(base_cop[1]), 2)] if base_cop is not None else None,
            "l_axis_mm": round(l_axis, 2),
            "t_ref_s": round(t_ref_s, 3),
            "t_settle_s": round(t_settle_s, 4) if t_settle_s is not None else None,
            "return_time_nd": round(ret_nd, 4) if ret_nd is not None else None,
            "combined_cost_nd": round(combined_nd, 4) if combined_nd is not None else None,
            "timed_out": bool(timed_out),
            "packet_loss_pct": round(packet_loss_pct, 2),
            "window_end_sg_t": round(window_end_sg_t, 6) if window_end_sg_t is not None else None,
            "n_samples": int(n_samples),
        }
        if invalid_reason:
            res["invalid_reason"] = invalid_reason
        return res

    arr = np.asarray(seg, dtype=float)
    if arr.ndim != 2 or arr.shape[0] < 2 or arr.shape[1] < _MIN_COLS:
        return _make_result(grade="Unloaded", score=0, spoken_text="", invalid_reason="insufficient_samples")

    # Auto-detect arrival/return/timeout/cut-short markers from FSM state column when present
    markers = find_trial_markers(arr, trial_num=None, onset_sg_t=onset)
    arr_t = float(arrival_sg_t) if arrival_sg_t is not None else markers["arrival_sg_t"]
    ret_t = float(return_sg_t) if return_sg_t is not None else markers["return_sg_t"]
    timed_out = bool(markers["timed_out"])
    cut_short = bool(markers["cut_short"]) or bool(isinstance(trial_spec, dict) and trial_spec.get("incomplete"))

    # Analysis response window: [onset, min(arrival + 1.0, return)] or fallback [onset, onset + 1.5]
    if arr_t is not None and ret_t is not None:
        post_end_t = max(onset, min(arr_t + _ARRIVAL_TAIL_S, ret_t))
    elif arr_t is not None:
        post_end_t = max(onset, arr_t + _ARRIVAL_TAIL_S)
    elif ret_t is not None:
        post_end_t = max(onset, min(onset + _FALLBACK_POST_S, ret_t))
    else:
        post_end_t = onset + _FALLBACK_POST_S

    t_all = arr[:, _T_COL]
    pre_start_t = onset - _PRE_BASELINE_MAX_S
    if markers["homed_start_sg_t"] is not None:
        pre_start_t = max(pre_start_t, float(markers["homed_start_sg_t"]))

    win_mask = (t_all >= (pre_start_t - 1e-9)) & (t_all <= (post_end_t + 1e-9))
    if int(np.sum(win_mask)) < 2:
        return _make_result(
            grade="Unloaded",
            score=0,
            spoken_text="",
            window_end_sg_t=post_end_t,
            invalid_reason="empty_window",
        )

    win = arr[win_mask]
    t_win = win[:, _T_COL]
    dt = t_win - onset
    states_win = np.rint(win[:, _STATE_COL]).astype(int)
    has_states = bool(np.any(states_win != 0))

    # Packet-loss check using monotonic `seq` column when populated
    packet_loss_pct = 0.0
    seq_col = win[:, _SEQ_COL]
    if float(np.max(seq_col) - np.min(seq_col)) >= 1.0:
        expected_pkts = float(seq_col[-1] - seq_col[0]) + 1.0
        if expected_pkts > 1.0:
            packet_loss_pct = max(0.0, 100.0 * (1.0 - (len(win) / expected_pkts)))

    # Single-pass force & combined CoP computation (matches forces.combined_many)
    ai = win[:, _AI0:_AI0 + 12]
    loads = forces.plate_loads(ai)  # (M, 2, 6)
    cop_plates, loaded_plates = forces.plate_cops(loads)  # (M, 2, 2), (M, 2)
    fz_plates = loads[:, :, 2]  # (M, 2) [right, left]
    w = np.where(loaded_plates, fz_plates, 0.0)
    wsum = w.sum(axis=-1)
    with np.errstate(invalid="ignore", divide="ignore"):
        cop_xy = (np.nan_to_num(cop_plates) * w[..., None]).sum(axis=-2) / wsum[..., None]
    cop_xy[wsum <= 0.0] = np.nan
    fz_total = fz_plates.sum(axis=-1)

    pre_mask = (dt >= (-_PRE_BASELINE_MAX_S - 1e-9)) & (dt < 0.0)
    if has_states:
        pre_homed = pre_mask & (states_win == S_HOMED)
        pre_quiet = pre_mask & ((states_win == S_HOMED) | (states_win == S_PRE_COP))
        if int(np.sum(pre_homed)) >= 5:
            pre_mask = pre_homed
        elif bool(np.any(pre_quiet)):
            pre_mask = pre_quiet

    post_mask = (dt >= 0.0) & (t_win <= (post_end_t + 1e-9))
    if has_states:
        # Never let S_RETURN or next-trial post-exit samples contaminate the response window
        post_mask = post_mask & (states_win != S_RETURN)
        if ret_t is not None and ret_t > onset:
            post_mask = post_mask & (t_win < (ret_t - 1e-9))

    # Settling SD window: last 0.5 s of post window (e.g. [1.0, 1.5] s for 1.5 s fallback)
    post_dur = max(0.0, post_end_t - onset)
    settle_lo = max(0.0, post_dur - 0.5)
    settle_mask = post_mask & (dt >= (settle_lo - 1e-9))

    if bool(np.any(pre_mask)):
        baseline_fz = float(np.mean(fz_total[pre_mask]))
        baseline_fz_plates = np.mean(fz_plates[pre_mask], axis=0)
    else:
        early_mask = post_mask & (dt <= 0.05)
        ref_mask = early_mask if bool(np.any(early_mask)) else np.ones(len(dt), dtype=bool)
        baseline_fz = float(np.mean(fz_total[ref_mask]))
        baseline_fz_plates = np.mean(fz_plates[ref_mask], axis=0)

    # Baseline CoP: prefer last 0.5 s of pre-onset HOMED; fallback to cop_baseline_mm, then early post
    cop_valid = np.isfinite(cop_xy[:, 0]) & np.isfinite(cop_xy[:, 1])
    pre_valid = pre_mask & cop_valid
    base_cop: np.ndarray | None = None
    if int(np.sum(pre_valid)) >= 5:
        base_cop = np.mean(cop_xy[pre_valid], axis=0)
    elif cop_baseline_mm is not None and len(cop_baseline_mm) == 2:
        bx, by = float(cop_baseline_mm[0]), float(cop_baseline_mm[1])
        if math.isfinite(bx) and math.isfinite(by):
            base_cop = np.array([bx, by], dtype=float)
    elif bool(np.any(pre_valid)):
        base_cop = np.mean(cop_xy[pre_valid], axis=0)
    elif bool(np.any(post_mask & cop_valid)):
        early_valid = post_mask & cop_valid & (dt <= 0.05)
        base_cop = np.mean(cop_xy[early_valid if bool(np.any(early_valid)) else (post_mask & cop_valid)], axis=0)

    min_fz = float(np.min(fz_total[post_mask])) if bool(np.any(post_mask)) else float(np.min(fz_total))

    # Post-onset CoP excursions (x = ML, y = AP in Bertec/platform frame)
    post_valid = post_mask & cop_valid
    peak_exc: float | None = None
    peak_ap: float | None = None
    peak_ml: float | None = None
    if base_cop is not None and bool(np.any(post_valid)):
        dxy = cop_xy[post_valid] - base_cop
        peak_ml = float(np.max(np.abs(dxy[:, 0])))
        peak_ap = float(np.max(np.abs(dxy[:, 1])))
        peak_exc = float(np.max(np.hypot(dxy[:, 0], dxy[:, 1])))

    # Late-window CoP settling SD
    settle_valid = settle_mask & cop_valid
    settle_sd: float | None = None
    if int(np.sum(settle_valid)) >= 2:
        sx = float(np.std(cop_xy[settle_valid, 0]))
        sy = float(np.std(cop_xy[settle_valid, 1]))
        settle_sd = float(math.hypot(sx, sy))

    # Settling time above stability threshold: t_settle = max(0, (return_sg_t - arrival_sg_t) - thresh_s)
    t_settle_s: float | None = None
    if arr_t is not None and ret_t is not None and ret_t >= arr_t:
        thresh_s = markers["stable_need_s"]
        if thresh_s is None and isinstance(trial_spec, dict) and trial_spec.get("thresh_seconds_cop_stable") is not None:
            try:
                thresh_s = float(trial_spec["thresh_seconds_cop_stable"])
            except (TypeError, ValueError):
                thresh_s = 1.0
        if thresh_s is None:
            thresh_s = 1.0
        t_settle_s = max(0.0, (ret_t - arr_t) - float(thresh_s))

    min_loaded_fz = float(thr.get("min_loaded_fz_n", _MIN_LOADED_FZ_N))

    # 1. Invalid checks: cut short or > 5% packet loss
    if cut_short:
        return _make_result(
            grade="Invalid",
            score=0,
            spoken_text="",
            peak_exc=peak_exc,
            peak_ap=peak_ap,
            peak_ml=peak_ml,
            settle_sd=settle_sd,
            baseline_fz=baseline_fz,
            min_fz=min_fz,
            base_cop=base_cop,
            n_samples=len(win),
            t_settle_s=t_settle_s,
            timed_out=timed_out,
            packet_loss_pct=packet_loss_pct,
            window_end_sg_t=post_end_t,
            invalid_reason="cut_short",
        )

    if packet_loss_pct > float(thr.get("max_packet_loss_pct", 5.0)):
        return _make_result(
            grade="Invalid",
            score=0,
            spoken_text="",
            peak_exc=peak_exc,
            peak_ap=peak_ap,
            peak_ml=peak_ml,
            settle_sd=settle_sd,
            baseline_fz=baseline_fz,
            min_fz=min_fz,
            base_cop=base_cop,
            n_samples=len(win),
            t_settle_s=t_settle_s,
            timed_out=timed_out,
            packet_loss_pct=packet_loss_pct,
            window_end_sg_t=post_end_t,
            invalid_reason="packet_loss",
        )

    # 2. Unloaded check (< 100 N)
    if (not math.isfinite(baseline_fz)) or baseline_fz < min_loaded_fz or peak_exc is None:
        return _make_result(
            grade="Unloaded",
            score=0,
            spoken_text="",
            peak_exc=peak_exc,
            peak_ap=peak_ap,
            peak_ml=peak_ml,
            settle_sd=settle_sd,
            baseline_fz=baseline_fz,
            min_fz=min_fz,
            base_cop=base_cop,
            n_samples=len(win),
            t_settle_s=t_settle_s,
            timed_out=timed_out,
            packet_loss_pct=packet_loss_pct,
            window_end_sg_t=post_end_t,
            invalid_reason="unloaded",
        )

    # 3. Quiet stance check (0 mm / quiet_stance trial -> no spoken grade)
    if quiet:
        base_score = int(round(100.0 * float(np.clip(1.0 - peak_exc / l_axis, 0.0, 1.0))))
        return _make_result(
            grade="Quiet stance",
            score=base_score,
            spoken_text="",
            stepped=False,
            peak_exc=peak_exc,
            peak_ap=peak_ap,
            peak_ml=peak_ml,
            settle_sd=settle_sd,
            baseline_fz=baseline_fz,
            min_fz=min_fz,
            base_cop=base_cop,
            n_samples=len(win),
            t_settle_s=t_settle_s,
            timed_out=timed_out,
            packet_loss_pct=packet_loss_pct,
            window_end_sg_t=post_end_t,
        )

    # 4. Step detection (requires loaded stance >= 200 N)
    stepped = False
    step_min_base = float(thr.get("step_min_baseline_fz_n", _STEP_MIN_BASELINE_FZ_N))
    if baseline_fz >= step_min_base and bool(np.any(post_mask)):
        fz_post = fz_total[post_mask]
        dt_post = dt[post_mask]

        # (a) Catastrophic total unload (harness catch / jump)
        if bool(np.any(fz_post < float(thr["step_fz_ratio"]) * baseline_fz)):
            stepped = True

        # (b) Foot landed off the force plates: total Fz < 0.85 * BW for >= 100 ms
        if not stepped:
            off_plate_thr = float(thr.get("off_plate_fz_ratio", 0.85)) * baseline_fz
            off_plate_s = float(thr.get("off_plate_unload_ms", 100.0)) / 1000.0
            if _max_contiguous_true_duration_s(fz_post < off_plate_thr, dt_post) >= (off_plate_s - 1e-9):
                stepped = True

        # (c) Single-plate foot lift: one plate Fz < max(20 N, 3% BW) for >= 40 ms
        single_loaded = float(thr.get("single_plate_loaded_fz_n", _SINGLE_PLATE_LOADED_FZ_N))
        if (
            not stepped
            and float(baseline_fz_plates[0]) >= single_loaded
            and float(baseline_fz_plates[1]) >= single_loaded
        ):
            single_unload_thr = max(
                float(thr.get("single_plate_min_fz_n", 20.0)),
                float(thr.get("single_plate_bw_ratio", 0.03)) * baseline_fz,
            )
            single_unload_s = float(thr.get("single_plate_unload_ms", 40.0)) / 1000.0
            fz_pl_post = fz_plates[post_mask]
            for plate_idx in (0, 1):
                if _max_contiguous_true_duration_s(fz_pl_post[:, plate_idx] < single_unload_thr, dt_post) >= (
                    single_unload_s - 1e-9
                ):
                    stepped = True
                    break

    # 5. Dimensionless CoP deviation + dimensionless return time -> score & band classification
    scales_with_fz = compute_subject_scales(subject, baseline_fz, trial_spec, thr)
    mass_kg = scales_with_fz["mass_kg"]
    cop_nd = float(peak_exc / max(l_axis, 1e-6))
    ret_nd = float(max(0.0, t_settle_s or 0.0) / max(t_ref_s, 1e-6))
    score_cop = int(round(100.0 * float(np.clip(1.0 - cop_nd, 0.0, 1.0))))
    score_time = int(round(100.0 * float(np.clip(1.0 - ret_nd, 0.0, 1.0))))

    if mode == "cop":
        score = score_cop
    elif mode == "time":
        score = score_time
    else:
        # Simple combined dimensionless rubric: CoP excursion + 0.30 * return time
        score = int(round(100.0 * float(np.clip(1.0 - (cop_nd + 0.30 * ret_nd), 0.0, 1.0))))
    score = max(0, min(100, score))

    exc_score = float(thr.get("excellent_score", 80.0))
    good_score = float(thr.get("good_score", 55.0))

    if stepped:
        grade = "Stepped"
        score = min(score, 20)
        spoken_text = "Stepped"
    else:
        if score >= exc_score:
            grade = "Excellent"
        elif score >= good_score:
            grade = "Good"
        else:
            grade = "Fair"
        if timed_out and grade in ("Excellent", "Good"):
            grade = "Fair"
            score = min(score, int(good_score) - 1)
        spoken_text = grade

    return _make_result(
        grade=grade,
        score=score,
        spoken_text=spoken_text,
        stepped=stepped,
        peak_exc=peak_exc,
        peak_ap=peak_ap,
        peak_ml=peak_ml,
        settle_sd=settle_sd,
        baseline_fz=baseline_fz,
        min_fz=min_fz,
        base_cop=base_cop,
        n_samples=len(win),
        t_settle_s=t_settle_s,
        timed_out=timed_out,
        packet_loss_pct=packet_loss_pct,
        window_end_sg_t=post_end_t,
        cop_nd=cop_nd,
        ret_nd=ret_nd,
        score_cop=score_cop,
        score_time=score_time,
        mass_kg=mass_kg,
    )
