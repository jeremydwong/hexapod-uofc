"""Accelerometer & unloaded plate-inertia calibration (pre- & post-experiment mount verification).

Uses rest-to-rest horizontal sweeps (e.g. `experiments/accel_cal_sweep.json`, empty force plates)
to fit:
  1. `S_ms2_per_v` (2x3): maps demeaned `[ai13, ai14, ai15]` volts -> platform `[a_sway, a_surge]` (m/s²),
     calibrated in the **displacement domain** by double-integrating the 1 kHz accelerometer across
     each rest-to-rest move and fitting directly against the actual SDK pose readbacks (no noisy
     second differentiation of 20 Hz first-order-hold pose!).
  2. `pose_lag_ms`: exact ForceSeatDI pose readback lag (ms) behind physical 1 kHz motion.
  3. `K_right` / `K_left` (6x3 per plate): exact unloaded plate-top inertial cancellation matrices
     mapping `[ai13, ai14, ai15]` volts -> `[Fx, Fy, Fz (N), Mx, My, Mz (N*m)]` on the hardware-synced
     1 kHz Speedgoat clock (zero lag shifting needed).
  4. Pre- vs. Post-experiment comparison (`compare_calibrations`): checks mount rotation angle
     (`Δθ°`), per-axis gain drift (`%`), quiet DC offset shift (`mV`), pose lag shift (`ms`), and
     cross-validated force cancellation (`K_pre` applied to `post` unloaded data) to confirm the
     accelerometer did not slip or tilt during the session.

Usage:
    uv run hexapod-accel-cal pre_cal.npz
    uv run hexapod-accel-cal pre_cal.npz --post post_cal.npz
    uv run hexapod-accel-cal pre_cal.npz --out path/to/accel_cal.json
"""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import textwrap
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from uofc_hexa.expt import forces, protocol, review, svg_utils
from uofc_hexa.expt.fsm import S_MOVETGT, S_RETURN

AUX_CHANNELS = ("ai13", "ai14", "ai15")
AUX_CHANNEL_COLORS: dict[str, tuple[str, str]] = {
    "ai13": ("Red", "#dc2626"),
    "ai14": ("Green", "#16a34a"),
    "ai15": ("Blue", "#2563eb"),
}
LOAD_NAMES = ("Fx_N", "Fy_N", "Fz_N", "Mx_Nm", "My_Nm", "Mz_Nm")
BERTEC_GAINS = np.asarray(forces.GAINS, dtype=np.float64)


def _cumtrapz(y: np.ndarray, t: np.ndarray) -> np.ndarray:
    """Cumulative trapezoidal integral along axis 0 (same shape as `y`, starting at 0)."""
    out = np.zeros_like(y, dtype=np.float64)
    if len(t) < 2:
        return out
    dt = np.diff(t)
    if y.ndim == 2:
        out[1:] = np.cumsum(0.5 * (y[:-1] + y[1:]) * dt[:, None], axis=0)
    else:
        out[1:] = np.cumsum(0.5 * (y[:-1] + y[1:]) * dt)
    return out


def _detect_aux_channels(data: np.ndarray, col: dict[str, int], t_rel: np.ndarray, quiet_mask: np.ndarray) -> dict[str, Any]:
    """Inspect `ai13..ai15`, flag dead/railed channels, and return active mask & channel stats."""
    if not all(ch in col for ch in AUX_CHANNELS):
        raise ValueError("Recording does not contain v3 auxiliary accelerometer channels (ai13..ai15).")

    info: dict[str, dict[str, Any]] = {}
    warnings: list[str] = []
    active_mask = np.zeros(3, dtype=bool)

    for j, ch in enumerate(AUX_CHANNELS):
        sig = data[:, col[ch]].astype(np.float64)
        q = sig[quiet_mask] if int(np.sum(quiet_mask)) >= 50 else sig
        base_v = float(np.median(q))
        sig_min, sig_max = float(np.min(sig)), float(np.max(sig))
        sig_std = float(np.std(sig))
        poly = np.polyfit(t_rel[quiet_mask], sig[quiet_mask], 1) if int(np.sum(quiet_mask)) >= 100 else np.array([0.0, base_v])
        drift_mv_min = float(poly[0] * 60.0 * 1000.0)
        quiet_rms_mv = float(np.std(sig[quiet_mask] - np.polyval(poly, t_rel[quiet_mask])) * 1000.0) if int(np.sum(quiet_mask)) >= 50 else float(sig_std * 1000.0)

        # Detect dead/unconnected or supply-railed channels (e.g. -5.12 V rail or pinned > 2.95 V)
        railed = (base_v > 2.95) or (base_v < -4.90) or (sig_std < 1e-4)
        # Also detect channels with massive unphysical downward glitches while pegged high
        if railed:
            reason = (
                f"unplugged/negative rail ({base_v:+.2f} V)" if base_v < -4.90
                else (f"pinned near +3.3 V rail ({base_v:+.2f} V)" if base_v > 2.95 else "flat / zero variance")
            )
            warnings.append(f"{ch} excluded from fit: {reason}")
        else:
            active_mask[j] = True
            if abs(drift_mv_min) > 8.0:
                warnings.append(f"{ch} shows slow baseline drift ({drift_mv_min:+.1f} mV/min); per-move detrending applied")

        info[ch] = {
            "active": bool(active_mask[j]),
            "baseline_v": round(base_v, 5),
            "quiet_rms_mv": round(quiet_rms_mv, 3),
            "drift_mv_min": round(drift_mv_min, 2),
            "min_v": round(sig_min, 4),
            "max_v": round(sig_max, 4),
            "std_v": round(sig_std, 5),
        }

    if not bool(np.any(active_mask)):
        raise ValueError("No live non-railed accelerometer channels found on ai13..ai15.")
    return {"channels": info, "active_mask": active_mask, "warnings": warnings}


def _extract_fresh_pose_samples_arrays(
    t_sg: np.ndarray,
    pose_1k: np.ndarray,
    relay_arr: np.ndarray | None = None,
    relay_fields: list[str] | None = None,
) -> tuple[np.ndarray, np.ndarray, str]:
    """Extract unique fresh ForceSeatDI pose readback timestamps & `[sway, surge, heave]` (mm) without FOH artifacts."""
    if relay_arr is not None and len(relay_arr) > 5 and relay_fields:
        relay = np.asarray(relay_arr, dtype=np.float64)
        rcol = {str(f): i for i, f in enumerate(relay_fields)}
        if all(k in rcol for k in ("sg_t", "act_sway", "act_surge", "read_err")):
            r_t = relay[:, rcol["sg_t"]]
            r_hv = relay[:, rcol["act_heave"]] if "act_heave" in rcol else np.zeros(len(r_t), dtype=np.float64)
            r_xyz = np.column_stack([relay[:, rcol["act_sway"]], relay[:, rcol["act_surge"]], r_hv])
            r_err = relay[:, rcol["read_err"]]
            ok = np.isfinite(r_t) & np.all(np.isfinite(r_xyz), axis=1) & (r_err == 0.0)
            r_t = r_t[ok]
            r_xyz = r_xyz[ok]
            if len(r_t) >= 5:
                keep = [0]
                last_t = float(r_t[0])
                for i in range(1, len(r_t)):
                    if r_t[i] <= last_t + 1e-6:
                        continue
                    changed = bool(np.any(np.abs(r_xyz[i] - r_xyz[keep[-1]]) > 1e-6))
                    if changed or (r_t[i] - last_t >= 0.049):
                        keep.append(i)
                        last_t = float(r_t[i])
                idx = np.asarray(keep, dtype=int)
                return r_t[idx], r_xyz[idx], "relay_fresh_polls"

    if pose_1k.shape[1] >= 3:
        valid = np.all(np.isfinite(pose_1k[:, :3]), axis=1)
        idx = np.flatnonzero(valid)[::10]
        return t_sg[idx], pose_1k[idx, :3], "pose_1khz_subsampled"
    valid = np.all(np.isfinite(pose_1k[:, :2]), axis=1)
    idx = np.flatnonzero(valid)[::10]
    out_xyz = np.column_stack([pose_1k[idx, :2], np.zeros(len(idx), dtype=np.float64)])
    return t_sg[idx], out_xyz, "pose_1khz_subsampled"


def _extract_fresh_pose_samples(
    z: Any,
    t_sg: np.ndarray,
    pose_1k: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, str]:
    relay_arr = z["relay"] if ("relay" in z and len(z["relay"]) > 5) else None
    relay_fields = [str(f) for f in z["relay_fields"]] if ("relay_fields" in z) else None
    return _extract_fresh_pose_samples_arrays(t_sg, pose_1k, relay_arr=relay_arr, relay_fields=relay_fields)


def _extract_move_segments(
    t: np.ndarray,
    state: np.ndarray,
    sp_sw: np.ndarray,
    sp_su: np.ndarray,
    pose_1k: np.ndarray,
    *,
    pre_pad_s: float = 0.15,
    post_pad_s: float = 0.35,
) -> list[dict[str, Any]]:
    """Find every clean rest-to-rest horizontal move (both `S_MOVETGT` and `S_RETURN`), skipping soft-starts."""
    n = len(t)
    moves: list[dict[str, Any]] = []
    i = 0
    while i < n:
        st_i = int(state[i])
        if st_i not in (S_MOVETGT, S_RETURN):
            i += 1
            continue
        j = i + 1
        while j < n and int(state[j]) == st_i:
            j += 1
        # Move runs from index i to j-1
        end_idx = j - 1
        d_sw = float(sp_sw[end_idx] - sp_sw[i])
        d_su = float(sp_su[end_idx] - sp_su[i])
        amp = max(abs(d_sw), abs(d_su))
        dur_s = float(t[end_idx] - t[i])
        if amp >= 10.0 and dur_s >= 0.15:
            # Check arrival tracking error at +250 ms after move end to exclude idle soft-starts
            chk = min(n - 1, end_idx + 250)
            arr_err = 0.0
            if np.all(np.isfinite(pose_1k[chk, :2])):
                arr_err = float(max(abs(sp_sw[chk] - pose_1k[chk, 0]), abs(sp_su[chk] - pose_1k[chk, 1])))
            soft_start = arr_err > 12.0

            # Trim pre/post windows so they don't cross into adjacent moves
            t_start = float(t[i])
            t_end = float(t[end_idx])
            win_start = max(float(t[0]), t_start - pre_pad_s)
            win_end = min(float(t[-1]), t_end + post_pad_s)

            # Avoid overlapping next move if next move starts early
            k_next = j
            while k_next < n and int(state[k_next]) not in (S_MOVETGT, S_RETURN):
                k_next += 1
            if k_next < n:
                win_end = min(win_end, float(t[k_next]) - 0.02)
            # Avoid overlapping previous move
            if moves:
                win_start = max(win_start, moves[-1]["t_end"] + 0.05)

            if win_end - win_start > dur_s + 0.15:
                axis = "surge" if abs(d_su) >= abs(d_sw) else "sway"
                moves.append({
                    "kind": "pert" if st_i == S_MOVETGT else "return",
                    "axis": axis,
                    "d_sway_mm": round(d_sw, 2),
                    "d_surge_mm": round(d_su, 2),
                    "d_heave_mm": 0.0,
                    "duration_s": round(dur_s, 4),
                    "t_start": t_start,
                    "t_end": t_end,
                    "win_start": win_start,
                    "win_end": win_end,
                    "arr_err_mm": round(arr_err, 2),
                    "soft_start": soft_start,
                })
        i = j
    return moves


def _extract_heave_move_segments(
    t: np.ndarray,
    state: np.ndarray,
    cmd_hv: np.ndarray,
    pose_1k: np.ndarray,
    horiz_moves: list[dict[str, Any]],
    *,
    pre_pad_s: float = 0.15,
    post_pad_s: float = 0.35,
) -> list[dict[str, Any]]:
    """Find clean rest-to-rest host-commanded vertical heave calibration moves (`|Δheave| >= 15 mm`)."""
    n = len(t)
    if n < 200 or not np.any(np.isfinite(cmd_hv)):
        return []
    hv = np.where(np.isfinite(cmd_hv), cmd_hv, 0.0)
    if float(np.max(hv) - np.min(hv)) < 15.0:
        return []

    dt_med = float(np.median(np.diff(t))) if n > 1 else 0.001
    vel = np.abs(np.gradient(hv, max(dt_med, 1e-4)))
    # Smooth velocity slightly (~15 ms) so 100/200 Hz staircase steps don't fragment a move
    k_w = max(3, int(round(0.015 / max(dt_med, 1e-4))) | 1)
    vel_s = np.convolve(np.pad(vel, k_w // 2, mode="edge"), np.full(k_w, 1.0 / k_w), mode="valid")
    moving = (vel_s > 12.0) & (state != S_MOVETGT) & (state != S_RETURN)

    # Close tiny internal gaps < 50 ms
    edges = np.flatnonzero(np.diff(np.concatenate([[0], moving.astype(np.int8), [0]])))
    spans: list[list[int]] = []
    gap_max = int(round(0.05 / max(dt_med, 1e-4)))
    for a, b in zip(edges[0::2], edges[1::2]):
        if spans and (int(a) - spans[-1][1]) <= gap_max:
            spans[-1][1] = int(b)
        else:
            spans.append([int(a), int(b)])

    moves: list[dict[str, Any]] = []
    for idx_s, (i0, i1) in enumerate(spans):
        end_idx = max(i0, i1 - 1)
        d_hv = float(hv[end_idx] - hv[i0])
        dur_s = float(t[end_idx] - t[i0])
        if abs(d_hv) < 15.0 or dur_s < 0.12 or dur_s > 2.5:
            continue
        t_start = float(t[i0])
        t_end = float(t[end_idx])
        # Skip if overlapping any horizontal Speedgoat move
        if any(not (t_end + 0.05 < hm["t_start"] or t_start - 0.05 > hm["t_end"]) for hm in horiz_moves):
            continue
        chk = min(n - 1, end_idx + int(round(0.25 / max(dt_med, 1e-4))))
        arr_err = 0.0
        if pose_1k.shape[1] >= 3 and np.isfinite(pose_1k[chk, 2]):
            arr_err = float(abs(hv[chk] - pose_1k[chk, 2]))
        soft_start = arr_err > 12.0

        win_start = max(float(t[0]), t_start - pre_pad_s)
        win_end = min(float(t[-1]), t_end + post_pad_s)
        if idx_s + 1 < len(spans):
            win_end = min(win_end, float(t[spans[idx_s + 1][0]]) - 0.02)
        if moves:
            win_start = max(win_start, moves[-1]["t_end"] + 0.05)
        for hm in horiz_moves:
            if hm["t_start"] > t_end:
                win_end = min(win_end, hm["t_start"] - 0.02)
            elif hm["t_end"] < t_start:
                win_start = max(win_start, hm["t_end"] + 0.05)

        if win_end - win_start > dur_s + 0.15:
            moves.append({
                "kind": "heave_cal",
                "axis": "heave",
                "d_sway_mm": 0.0,
                "d_surge_mm": 0.0,
                "d_heave_mm": round(d_hv, 2),
                "duration_s": round(dur_s, 4),
                "t_start": t_start,
                "t_end": t_end,
                "win_start": win_start,
                "win_end": win_end,
                "arr_err_mm": round(arr_err, 2),
                "soft_start": soft_start,
            })
    return moves


def _double_integrate_move(
    t_seg: np.ndarray,
    ai_seg: np.ndarray,
    t_start: float,
    t_end: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Zero-baseline & double-integrate 1 kHz accelerometer across a rest-to-rest move.

    Returns `(ai_zeroed, D_acc)` where `D_acc` has shape `(M, 3)` in `V * s^2` (such that
    `D_acc @ S.T` predicts relative platform displacement in meters!).
    """
    pre = t_seg < (t_start - 0.005)
    # Quiet tail at the end of the segment (platform has physically stopped ~150 ms after nominal t_end)
    post = t_seg > max(t_end + 0.15, t_seg[-1] - 0.10)

    if int(np.sum(pre)) >= 10 and int(np.sum(post)) >= 10:
        t0_m = float(np.mean(t_seg[pre]))
        t1_m = float(np.mean(t_seg[post]))
        a0 = np.mean(ai_seg[pre], axis=0)
        a1 = np.mean(ai_seg[post], axis=0)
        slope = (a1 - a0) / max(t1_m - t0_m, 1e-6)
        base = a0[None, :] + (t_seg - t0_m)[:, None] * slope[None, :]
    elif int(np.sum(pre)) >= 5:
        base = np.mean(ai_seg[pre], axis=0)[None, :]
    else:
        base = np.mean(ai_seg[: min(20, len(ai_seg))], axis=0)[None, :]

    ai_z = ai_seg - base
    # First integral -> velocity (V * s), then enforce rest-to-rest v(pre)=0, v(post)=0
    v_raw = _cumtrapz(ai_z, t_seg)
    if int(np.sum(pre)) >= 5 and int(np.sum(post)) >= 5:
        t0_v = float(np.mean(t_seg[pre]))
        t1_v = float(np.mean(t_seg[post]))
        v0 = np.mean(v_raw[pre], axis=0)
        v1 = np.mean(v_raw[post], axis=0)
        v_slope = (v1 - v0) / max(t1_v - t0_v, 1e-6)
        v_clean = v_raw - (v0[None, :] + (t_seg - t0_v)[:, None] * v_slope[None, :])
    else:
        v_clean = v_raw

    # Clamp pre-move velocity to 0 so displacement starts cleanly at 0 before t_start
    v_clean[t_seg < t_start] = 0.0
    d_acc = _cumtrapz(v_clean, t_seg)
    return ai_z, d_acc


def is_calibration_protocol(protocol_name: str | None, protocol_spec: dict[str, Any] | None = None) -> bool:
    """Return True if this protocol is an accelerometer calibration sweep."""
    if isinstance(protocol_spec, dict) and bool(protocol_spec.get("calibration_sweep")):
        return True
    return "accel_cal" in str(protocol_name or "").strip().lower()


def find_calibration_jsons(folder: str | Path) -> list[Path]:
    """Return timestamped `accel_cal_*.json` (and legacy `accel_cal.json`) in `folder`, oldest -> newest."""
    root = Path(folder)
    if not root.is_dir():
        return []
    found = [
        p for p in root.glob("accel_cal*.json")
        if p.is_file() and (p.name == "accel_cal.json" or p.name.startswith("accel_cal_"))
    ]
    found.sort(key=lambda p: (p.stat().st_mtime, p.name))
    return found


DEFAULT_CALIBRATION_SETTINGS: dict[str, Any] = {
    "max_lag_ms": 200,
    "compare_thresholds": {
        "max_angle_deg": 1.5,
        "max_gain_drift_pct": 5.0,
        "max_cross_rms_n": 4.0,
    },
    "mount_health_thresholds": {
        "hf_rattle_warn_ratio": 0.80,
        "hf_rattle_warn_mg": 35.0,
        "hf_rattle_fail_ratio": 1.35,
        "hf_rattle_fail_mg": 60.0,
        "post_ring_warn_ratio": 3.5,
        "post_ring_warn_mg": 30.0,
        "post_ring_fail_ratio": 6.5,
        "post_ring_fail_mg": 55.0,
        "slip_warn_deg": 1.2,
        "slip_fail_deg": 2.5,
        "ortho_warn_deg": 4.0,
        "ortho_fail_deg": 8.0,
        "gain_spread_warn_pct": 10.0,
        "gain_spread_fail_pct": 18.0,
        "p90_rms_warn_mm": 4.5,
        "p90_rms_fail_mm": 7.5,
    },
}


def load_calibration_settings(json_path: str | Path | None = None) -> dict[str, Any]:
    """Load `calibration_settings` fresh from `experiments/accel_cal_sweep.json` (with safe defaults)."""
    out = {
        "max_lag_ms": int(DEFAULT_CALIBRATION_SETTINGS["max_lag_ms"]),
        "compare_thresholds": dict(DEFAULT_CALIBRATION_SETTINGS["compare_thresholds"]),
        "mount_health_thresholds": dict(DEFAULT_CALIBRATION_SETTINGS["mount_health_thresholds"]),
    }
    try:
        p = Path(json_path) if json_path is not None else (protocol.builtin_protocol_dir() / "accel_cal_sweep.json")
        if p.is_file():
            raw = json.loads(p.read_text(encoding="utf-8"))
            cs = raw.get("calibration_settings")
            if isinstance(cs, dict):
                if "max_lag_ms" in cs:
                    out["max_lag_ms"] = max(20, int(cs["max_lag_ms"]))
                if isinstance(cs.get("compare_thresholds"), dict):
                    for k in out["compare_thresholds"]:
                        if k in cs["compare_thresholds"]:
                            out["compare_thresholds"][k] = float(cs["compare_thresholds"][k])
                if isinstance(cs.get("mount_health_thresholds"), dict):
                    for k in out["mount_health_thresholds"]:
                        if k in cs["mount_health_thresholds"]:
                            out["mount_health_thresholds"][k] = float(cs["mount_health_thresholds"][k])
    except Exception:
        pass
    return out


def assess_mount_quality(
    move_data: list[dict[str, Any]],
    S_ms2_per_v: np.ndarray,
    *,
    axis_names: list[str] | tuple[str, ...],
    axes_excited: list[str],
    pose_lag_ms: int,
    cmd_actuation_lag_ms: int = 0,
    active_cols: np.ndarray,
    sens_mv_per_g: dict[str, float | None],
    thresholds: dict[str, float] | None = None,
) -> dict[str, Any]:
    """Detect whether the accelerometer housing/mount is wiggling, rattling, flexing, or slipping.

    Evaluates six physical indicators during the calibration sweep:
      1. High-frequency rattle ratio (>20 Hz vs <=20 Hz acceleration during moves)
      2. Post-stop ringing ratio (vibration RMS >250 ms after actuation-lagged stop vs quiet pre-move floor)
      3. Mid-sweep resting tilt slip (horizontal gravity-projected DC shift between verified-quiet rest windows)
      4. Fitted axis orthogonality error (rows of S must be ~90 deg apart for a rigid mount)
      5. Cross-axis sensitivity spread (large gain mismatch implies compliant/loose mounting)
      6. Worst single-move displacement fit RMS (catches an isolated housing clunk/slip)
    """
    S = np.asarray(S_ms2_per_v, dtype=np.float64)
    act_cols = np.asarray(active_cols, dtype=int)
    valid_sens = [float(v) for v in sens_mv_per_g.values() if v is not None and v > 1.0]
    sens_v_per_g = (float(np.median(valid_sens)) / 1000.0) if valid_sens else 0.40
    lag_s = float(pose_lag_ms) / 1000.0
    cmd_lag_s = max(0.0, float(cmd_actuation_lag_ms) / 1000.0)
    ax_idx_map = {name: i for i, name in enumerate(axis_names)}
    horiz_rows = [
        i for i, ax in enumerate(axis_names)
        if ax in ("sway", "surge") and ax in axes_excited and i < S.shape[0]
    ]

    def _window_is_quiet(a_win: np.ndarray) -> bool:
        """Verify a candidate rest window is genuinely stationary (not a deceleration tail or ringing)."""
        if len(a_win) < 20:
            return False
        centered = a_win - np.mean(a_win, axis=0, keepdims=True)
        std_mg = (float(np.sqrt(np.mean(np.sum(centered ** 2, axis=1)))) / 9.80665) * 1000.0
        half = len(a_win) // 2
        shift_mg = (
            float(np.linalg.norm(np.mean(a_win[half:], axis=0) - np.mean(a_win[:half], axis=0))) / 9.80665
        ) * 1000.0
        return (std_mg < 30.0) and (shift_mg < 15.0)

    def _slip_step_deg(dv_full: np.ndarray) -> float:
        """Convert a resting DC voltage shift into tilt angle (deg) via gravity-sensitive horizontal projection."""
        if len(horiz_rows) >= 2:
            da_horiz_ms2 = S[horiz_rows, :] @ dv_full
            sin_th = min(1.0, float(np.linalg.norm(da_horiz_ms2)) / 9.80665)
        else:
            sin_th = min(1.0, float(np.linalg.norm(dv_full[act_cols])) / max(sens_v_per_g, 1e-3))
        return float(math.degrees(math.asin(sin_th)))

    rattle_ratios: list[float] = []
    rattle_mgs: list[float] = []
    ring_ratios: list[float] = []
    ring_post_mgs: list[float] = []
    slip_degs: list[float] = []
    per_move_rms_mm: list[float] = []
    last_quiet_mean: np.ndarray | None = None
    last_quiet_t: float = float("-inf")

    for md in move_data:
        t_seg = md["t_seg"]
        if len(t_seg) < 40 or len(act_cols) == 0:
            continue
        dt_med = float(np.median(np.diff(t_seg)))
        fs_hz = 1.0 / max(dt_med, 1e-4)
        mv = md["meta"]
        t_s = float(mv["t_start"])
        t_e = float(mv["t_end"])
        ax_i = ax_idx_map.get(str(mv.get("axis", "")))

        ai_raw_full = md["ai_raw"] if "ai_raw" in md else md["ai_z"]
        a_plat = md["ai_z"] @ S.T  # (M, n_dim) in m/s²

        # 1. High-frequency rattle (>20 Hz vs <=20 Hz) along this move's excited platform axis
        m_act = (t_seg >= t_s) & (t_seg <= t_e + 0.15)
        if ax_i is not None and ax_i < a_plat.shape[1] and int(np.sum(m_act)) >= 20:
            sig = a_plat[:, ax_i]
            sig_lp = _zero_phase_lowpass(sig, fs_hz=fs_hz, cutoff_hz=20.0)
            sig_hf = sig - sig_lp
            lp_rms = float(np.sqrt(np.mean(sig_lp[m_act] ** 2)))
            hf_rms = float(np.sqrt(np.mean(sig_hf[m_act] ** 2)))
            if lp_rms > 0.05:
                rattle_ratios.append(hf_rms / lp_rms)
                rattle_mgs.append((hf_rms / 9.80665) * 1000.0)

        # 2 & 3. Post-stop ringing (>250 ms after actuation-lagged stop) & verified-quiet resting tilt slip
        pre_mask = t_seg <= (t_s - 0.02)
        post_mask = t_seg >= (t_e + cmd_lag_s + 0.25)
        if int(np.sum(post_mask)) < 20:
            post_mask = t_seg >= (t_e + cmd_lag_s + 0.18)
        n_pre = int(np.sum(pre_mask))
        n_post = int(np.sum(post_mask))
        if n_pre >= 20 and n_post >= 20:
            # Ringing measured in projected physical acceleration (m/s²) so unexcited axes don't bias it
            a_pre = a_plat[pre_mask]
            a_post = a_plat[post_mask]
            a_pre_rms = float(np.sqrt(np.mean(np.sum((a_pre - np.mean(a_pre, axis=0, keepdims=True)) ** 2, axis=1))))
            a_post_rms = float(np.sqrt(np.mean(np.sum((a_post - np.mean(a_post, axis=0, keepdims=True)) ** 2, axis=1))))
            post_mg = (a_post_rms / 9.80665) * 1000.0
            ring_post_mgs.append(post_mg)
            if post_mg > 15.0:
                floor_ms2 = max(a_pre_rms, 0.002 * 9.80665)
                ring_ratios.append(a_post_rms / floor_ms2)

        # Per-move resting tilt slip: only compare genuinely stationary windows (skip deceleration/ringing tails),
        # bridging across a non-quiet window to the next nearby quiet anchor (<=4 s) so permanent slips are still caught.
        pre_q = (n_pre >= 20) and _window_is_quiet(a_plat[pre_mask])
        post_q = (n_post >= 20) and _window_is_quiet(a_plat[post_mask])
        pre_mean: np.ndarray | None = None
        if pre_q:
            pre_mean = np.mean(ai_raw_full[pre_mask], axis=0)
            t_pre = float(np.mean(t_seg[pre_mask]))
            if last_quiet_mean is not None and 0.0 < (t_pre - last_quiet_t) <= 4.0:
                slip_degs.append(_slip_step_deg(pre_mean - last_quiet_mean))
            last_quiet_mean = pre_mean
            last_quiet_t = t_pre
        if post_q:
            post_mean = np.mean(ai_raw_full[post_mask], axis=0)
            t_post = float(np.mean(t_seg[post_mask]))
            if pre_q and pre_mean is not None:
                slip_degs.append(_slip_step_deg(post_mean - pre_mean))
            elif last_quiet_mean is not None and 0.0 < (t_post - last_quiet_t) <= 4.0:
                slip_degs.append(_slip_step_deg(post_mean - last_quiet_mean))
            last_quiet_mean = post_mean
            last_quiet_t = t_post

        # 6. Single-move displacement fit RMS at optimal pose lag
        t_q = md["t_p"] - lag_s
        pred_seg_m = md["d_acc"] @ S.T
        n_dim = pred_seg_m.shape[1]
        pred_interp = np.column_stack([
            np.interp(t_q, t_seg, pred_seg_m[:, c], left=0.0, right=pred_seg_m[-1, c])
            for c in range(n_dim)
        ])
        err_mm = (md["dp_m"] - pred_interp) * 1000.0
        per_move_rms_mm.append(float(np.sqrt(np.mean(err_mm ** 2))))

    hf_rattle = round(float(np.median(rattle_ratios)), 3) if rattle_ratios else 0.0
    hf_rattle_mg = round(float(np.median(rattle_mgs)), 1) if rattle_mgs else 0.0
    post_ring = round(float(np.median(ring_ratios)), 2) if ring_ratios else 1.0
    med_post_ring_mg = round(float(np.median(ring_post_mgs)), 1) if ring_post_mgs else 0.0
    slip_deg = round(float(max(slip_degs)), 2) if slip_degs else 0.0
    p90_move_rms = round(float(np.percentile(per_move_rms_mm, 90)), 2) if per_move_rms_mm else 0.0

    # 4. Pairwise orthogonality of excited rows of S
    axis_angles_deg: dict[str, float] = {}
    ortho_errs: list[float] = []
    excited_indices = [i for i, ax in enumerate(axis_names) if ax in axes_excited and i < S.shape[0]]
    for idx_a in range(len(excited_indices)):
        for idx_b in range(idx_a + 1, len(excited_indices)):
            i = excited_indices[idx_a]
            j = excited_indices[idx_b]
            ang = _vec_angle_deg(S[i], S[j])
            if ang is not None:
                key = f"{axis_names[i]}_{axis_names[j]}"
                axis_angles_deg[key] = round(ang, 2)
                ortho_errs.append(abs(ang - 90.0))
    ortho_err_deg = round(float(max(ortho_errs)), 2) if ortho_errs else 0.0

    # 5. Cross-axis sensitivity spread
    if len(valid_sens) >= 2:
        gain_spread_pct = round(
            ((max(valid_sens) - min(valid_sens)) / max(float(np.mean(valid_sens)), 1e-6)) * 100.0,
            1,
        )
    else:
        gain_spread_pct = 0.0

    thr = dict(load_calibration_settings()["mount_health_thresholds"])
    if isinstance(thresholds, dict):
        thr.update({k: float(v) for k, v in thresholds.items()})

    issues: list[str] = []
    fail = False
    warn = False

    if hf_rattle > thr["hf_rattle_fail_ratio"] and hf_rattle_mg > thr["hf_rattle_fail_mg"]:
        fail = True
        issues.append(f"Severe >20 Hz rattle during moves (ratio={hf_rattle:.2f}, {hf_rattle_mg:.0f} mg; mount likely loose)")
    elif hf_rattle > thr["hf_rattle_warn_ratio"] and hf_rattle_mg > thr["hf_rattle_warn_mg"]:
        warn = True
        issues.append(f"Elevated >20 Hz vibration during moves (ratio={hf_rattle:.2f}, {hf_rattle_mg:.0f} mg; check housing stiffness)")

    if post_ring > thr["post_ring_fail_ratio"] and med_post_ring_mg > thr["post_ring_fail_mg"]:
        fail = True
        issues.append(f"Post-stop ringing {post_ring:.1f}x quiet floor ({med_post_ring_mg:.0f} mg; board wiggling after stop)")
    elif post_ring > thr["post_ring_warn_ratio"] and med_post_ring_mg > thr["post_ring_warn_mg"]:
        warn = True
        issues.append(f"Mild post-stop ringing {post_ring:.1f}x quiet floor ({med_post_ring_mg:.0f} mg)")

    if slip_deg > thr["slip_fail_deg"]:
        fail = True
        issues.append(f"Resting tilt shifted {slip_deg:.2f} deg mid-sweep (board slipped in housing)")
    elif slip_deg > thr["slip_warn_deg"]:
        warn = True
        issues.append(f"Resting tilt drifted {slip_deg:.2f} deg mid-sweep (possible housing play)")

    if ortho_err_deg > thr["ortho_fail_deg"]:
        fail = True
        issues.append(f"Fitted axes non-orthogonal by {ortho_err_deg:.1f} deg ({axis_angles_deg}; mount flexing/slipping)")
    elif ortho_err_deg > thr["ortho_warn_deg"]:
        warn = True
        issues.append(f"Axis orthogonality off by {ortho_err_deg:.1f} deg ({axis_angles_deg})")

    if gain_spread_pct > thr["gain_spread_fail_pct"]:
        fail = True
        issues.append(f"Cross-axis sensitivity spread {gain_spread_pct:.1f}% ({sens_mv_per_g} mV/g; compliant axis?)")
    elif gain_spread_pct > thr["gain_spread_warn_pct"]:
        warn = True
        issues.append(f"Cross-axis sensitivity spread {gain_spread_pct:.1f}% ({sens_mv_per_g} mV/g)")

    if p90_move_rms > thr["p90_rms_fail_mm"]:
        fail = True
        issues.append(f"Per-move fit RMS (p90) {p90_move_rms:.2f} mm (possible clunk/slip during moves)")
    elif p90_move_rms > thr["p90_rms_warn_mm"]:
        warn = True
        issues.append(f"Elevated per-move fit RMS (p90) {p90_move_rms:.2f} mm")

    status = "FAIL" if fail else ("WARN" if warn else "OK")
    return {
        "status": status,
        "metrics": {
            "hf_rattle_ratio": hf_rattle,
            "hf_rattle_mg": hf_rattle_mg,
            "post_stop_ring_ratio": post_ring,
            "post_stop_ring_mg": med_post_ring_mg,
            "mid_sweep_slip_deg": slip_deg,
            "orthogonality_err_deg": ortho_err_deg,
            "gain_spread_pct": gain_spread_pct,
            "p90_move_rms_mm": p90_move_rms,
        },
        "axis_angles_deg": axis_angles_deg,
        "issues": issues,
    }


def calibrate_from_arrays(
    t: np.ndarray,
    data: np.ndarray,
    fields: list[str],
    *,
    pose_1khz_mm: np.ndarray | None = None,
    relay_arr: np.ndarray | None = None,
    relay_fields: list[str] | None = None,
    source_label: str = "live_stream",
    protocol_name: str = "accel_cal_sweep",
    max_lag_ms: int = 200,
) -> dict[str, Any]:
    """Fit accelerometer-to-platform calibration `S`, pose lag `Δt_pose`, and unloaded `K_plate` from arrays."""
    t_arr = np.asarray(t, dtype=np.float64)
    data_arr = np.asarray(data, dtype=np.float64)
    col = {str(f): i for i, f in enumerate(fields)}
    t_rel = t_arr - t_arr[0] if len(t_arr) else np.zeros(0)
    pose_1k = (
        np.asarray(pose_1khz_mm, dtype=np.float64)
        if (pose_1khz_mm is not None and len(pose_1khz_mm) == len(t_arr))
        else np.full((len(t_arr), 3), np.nan)
    )
    t_pose, xyz_pose_mm, pose_source = _extract_fresh_pose_samples_arrays(
        t_arr, pose_1k, relay_arr=relay_arr, relay_fields=relay_fields
    )
    # If pose_1k wasn't supplied directly, build it from fresh pose samples for soft-start arrival checks
    if pose_1khz_mm is None and len(t_pose) >= 2 and len(t_arr) > 0:
        pose_1k = np.full((len(t_arr), 3), np.nan, dtype=np.float64)
        for c in range(3):
            pose_1k[:, c] = np.interp(t_arr, t_pose, xyz_pose_mm[:, c], left=np.nan, right=np.nan)

    path = Path(source_label)
    t = t_arr
    data = data_arr
    meta = {"name": protocol_name}

    if len(t) < 200:
        raise ValueError("Recording is too short for calibration (< 200 samples).")

    state = np.rint(data[:, col["state"]]).astype(int)
    sp_sw = data[:, col["sp_sway"]].astype(np.float64)
    sp_su = data[:, col["sp_surge"]].astype(np.float64)
    sp_hv = data[:, col["sp_heave"]].astype(np.float64) if "sp_heave" in col else np.zeros(len(t), dtype=np.float64)

    # Host-commanded heave (e.g. Cal Accel 4-move heave sweep in relay_worker) lives in relay["cmd_heave"]
    cmd_hv = sp_hv.copy()
    if relay_arr is not None and len(relay_arr) > 5 and relay_fields:
        r_arr = np.asarray(relay_arr, dtype=np.float64)
        rcol = {str(f): i for i, f in enumerate(relay_fields)}
        if "sg_t" in rcol and "cmd_heave" in rcol:
            rt_v = r_arr[:, rcol["sg_t"]]
            rh_v = r_arr[:, rcol["cmd_heave"]]
            ok_h = np.isfinite(rt_v) & np.isfinite(rh_v)
            if int(np.sum(ok_h)) >= 5:
                order_h = np.argsort(rt_v[ok_h], kind="mergesort")
                cmd_hv_rel = np.interp(t, rt_v[ok_h][order_h], rh_v[ok_h][order_h], left=0.0, right=0.0)
                if float(np.max(cmd_hv_rel) - np.min(cmd_hv_rel)) > float(np.max(cmd_hv) - np.min(cmd_hv)):
                    cmd_hv = cmd_hv_rel

    horiz_moves = _extract_move_segments(t, state, sp_sw, sp_su, pose_1k)
    heave_moves = _extract_heave_move_segments(t, state, cmd_hv, pose_1k, horiz_moves)
    all_moves = sorted(horiz_moves + heave_moves, key=lambda m: m["t_start"])

    # Exclude both horizontal moves and heave moves from quiet_mask
    quiet_mask = (state != S_MOVETGT) & (state != S_RETURN)
    for hm in heave_moves:
        quiet_mask &= ~((t >= hm["t_start"] - 0.05) & (t <= hm["t_end"] + 0.20))

    aux_info = _detect_aux_channels(data, col, t_rel, quiet_mask)
    active_mask = aux_info["active_mask"]
    active_cols = np.flatnonzero(active_mask)
    warnings = list(aux_info["warnings"])

    ai_aux_all = np.column_stack([data[:, col[ch]] for ch in AUX_CHANNELS])
    F_r = data[:, [col[f"ai{i}"] for i in range(1, 7)]] * BERTEC_GAINS[None, :]
    F_l = data[:, [col[f"ai{i}"] for i in range(7, 13)]] * BERTEC_GAINS[None, :]
    fz_median_n = float(np.median(F_r[:, 2] + F_l[:, 2]))
    unloaded = abs(fz_median_n) < 100.0
    if not unloaded:
        warnings.append(
            f"Plates appear LOADED (median Fz = {fz_median_n:.0f} N); K_plate will include human/load mass! "
            "Run accel_cal_sweep.json with empty plates for pure plate-inertia cancellation."
        )

    clean_moves = [m for m in all_moves if not m["soft_start"]]
    skipped_soft = len(all_moves) - len(clean_moves)
    if skipped_soft > 0:
        warnings.append(f"Excluded {skipped_soft} soft-start move(s) with > 12 mm arrival error from calibration fit.")
    if not clean_moves:
        raise ValueError("No clean rest-to-rest calibration moves found in recording.")

    axes_excited = sorted({m["axis"] for m in clean_moves})
    has_heave = "heave" in axes_excited
    n_dim = 3 if has_heave else 2
    axis_names = ("sway", "surge", "heave") if has_heave else ("sway", "surge")
    if len(axes_excited) < 2:
        warnings.append(f"Only {axes_excited[0]} moves found; run both surge and sway for full orientation calibration.")

    # Precompute per-move double-integrated accel basis `D_acc` & fresh pose observations
    move_data: list[dict[str, Any]] = []
    for mv in clean_moves:
        m_mask = (t >= mv["win_start"] - 1e-9) & (t <= mv["win_end"] + 1e-9)
        t_seg = t[m_mask]
        if len(t_seg) < 50:
            continue
        ai_raw_seg = ai_aux_all[m_mask]
        ai_z, d_acc = _double_integrate_move(t_seg, ai_raw_seg, mv["t_start"], mv["t_end"])

        # Fresh SDK pose samples inside this move's window (relative to pre-move rest pose)
        p_pre_mask = (t_pose >= mv["win_start"]) & (t_pose <= mv["t_start"] + 0.02)
        p_win_mask = (t_pose >= mv["t_start"]) & (t_pose <= mv["win_end"])
        if int(np.sum(p_win_mask)) < 4:
            continue
        pose_cols = xyz_pose_mm[:, :n_dim]
        if int(np.sum(p_pre_mask)) >= 1:
            p0 = np.median(pose_cols[p_pre_mask], axis=0)
        else:
            p0 = pose_cols[np.flatnonzero(p_win_mask)[0]]
        t_p = t_pose[p_win_mask]
        dp_m = (pose_cols[p_win_mask] - p0[None, :]) / 1000.0  # meters [sway, surge (, heave)]

        # Commanded displacement relative to t_start (for actuation-lag cross-check)
        cmd_cols = [sp_sw[m_mask] - sp_sw[m_mask][0], sp_su[m_mask] - sp_su[m_mask][0]]
        if has_heave:
            cmd_cols.append(cmd_hv[m_mask] - cmd_hv[m_mask][0])
        cmd_xy_m = np.column_stack(cmd_cols) / 1000.0

        move_data.append({
            "meta": mv,
            "t_seg": t_seg,
            "ai_raw": ai_raw_seg,
            "ai_z": ai_z,
            "d_acc": d_acc,
            "t_p": t_p,
            "dp_m": dp_m,
            "cmd_xy_m": cmd_xy_m,
            "f_r": F_r[m_mask],
            "f_l": F_l[m_mask],
        })

    if not move_data:
        raise ValueError("Could not align any move segments with hexapod pose readbacks.")

    # When only horizontal moves are present and 3 axes are active, exclude an orthogonal vertical (Z) axis
    # whose double-integrated horizontal energy is tiny (<5% of dominant axis) so its noise cannot corrupt S.
    # When heave IS excited, all 3 axes have strong signal and fit the full 3x3 S_ms2_per_v!
    s_fit_cols = active_cols
    if (not has_heave) and len(active_cols) >= 3:
        d_stack = np.vstack([md["d_acc"][:, active_cols] for md in move_data])
        col_energy = np.sum(d_stack**2, axis=0)
        max_e = float(np.max(col_energy)) if len(col_energy) else 0.0
        if max_e > 0.0:
            strong = active_cols[col_energy >= 0.05 * max_e]
            if len(strong) >= 2:
                s_fit_cols = strong

    def _fit_for_lag(lag_ms: float) -> tuple[float, np.ndarray, np.ndarray, np.ndarray]:
        lag_s = lag_ms / 1000.0
        X_rows = []
        Y_rows = []
        for md in move_data:
            t_q = md["t_p"] - lag_s
            t_seg = md["t_seg"]
            cols_interp = np.column_stack([
                np.interp(t_q, t_seg, md["d_acc"][:, c], left=0.0, right=md["d_acc"][-1, c])
                for c in s_fit_cols
            ])
            X_rows.append(cols_interp)
            Y_rows.append(md["dp_m"])
        X = np.vstack(X_rows)
        Y = np.vstack(Y_rows)
        W, *_ = np.linalg.lstsq(X, Y, rcond=None)
        Y_hat = X @ W
        err_mm = (Y - Y_hat) * 1000.0
        rms_mm = float(np.sqrt(np.mean(err_mm**2)))
        S = np.zeros((n_dim, 3), dtype=np.float64)
        S[:, s_fit_cols] = W.T  # rows: [sway, surge (, heave)], cols: [ai13, ai14, ai15]
        return rms_mm, S, Y * 1000.0, Y_hat * 1000.0

    # Coarse 2 ms scan then fine 1 ms scan over [0, max_lag_ms]
    coarse_lags = list(range(0, int(max_lag_ms) + 1, 2))
    lag_curve_ms: list[int] = []
    lag_curve_rms: list[float] = []
    best_lag = 0
    best_rms = float("inf")
    for L in coarse_lags:
        rms_L, _, _, _ = _fit_for_lag(float(L))
        lag_curve_ms.append(L)
        lag_curve_rms.append(rms_L)
        if rms_L < best_rms:
            best_rms = rms_L
            best_lag = L

    for L in range(max(0, best_lag - 3), min(int(max_lag_ms), best_lag + 3) + 1):
        rms_L, _, _, _ = _fit_for_lag(float(L))
        if rms_L < best_rms:
            best_rms = rms_L
            best_lag = L

    pose_rms_mm, S_ms2_per_v, Y_obs_mm, Y_pred_mm = _fit_for_lag(float(best_lag))

    # Per-axis fit R² and sensitivity (mV/g)
    r2_per_axis: dict[str, float | None] = {}
    sens_mv_per_g: dict[str, float | None] = {}
    for ax_i, ax_name in enumerate(axis_names):
        if ax_name in axes_excited:
            y_true = Y_obs_mm[:, ax_i]
            y_hat = Y_pred_mm[:, ax_i]
            ss_tot = float(np.sum((y_true - np.mean(y_true))**2))
            ss_res = float(np.sum((y_true - y_hat)**2))
            r2_per_axis[ax_name] = round(1.0 - ss_res / max(ss_tot, 1e-12), 4)
            norm_s = float(np.linalg.norm(S_ms2_per_v[ax_i]))
            sens_mv_per_g[ax_name] = round((9.80665 / norm_s) * 1000.0, 1) if norm_s > 1e-6 else None
        else:
            r2_per_axis[ax_name] = None
            sens_mv_per_g[ax_name] = None

    # Actuation lag cross-check (commanded sp -> physical accel)
    best_cmd_lag = 0
    best_cmd_rms = float("inf")
    for L in range(0, 121, 2):
        lag_s = L / 1000.0
        errs = []
        for md in move_data:
            t_seg = md["t_seg"]
            pred_m = md["d_acc"] @ S_ms2_per_v.T
            cmd_shifted = np.column_stack([
                np.interp(t_seg - lag_s, t_seg, md["cmd_xy_m"][:, c], left=0.0, right=md["cmd_xy_m"][-1, c])
                for c in range(n_dim)
            ])
            errs.append((cmd_shifted - pred_m) * 1000.0)
        rms_c = float(np.sqrt(np.mean(np.vstack(errs)**2)))
        if rms_c < best_cmd_rms:
            best_cmd_rms = rms_c
            best_cmd_lag = L

    # ── Unloaded Force-Plate Inertial Matrix K_plate (6x3 per plate) ──
    # Apply matched 20 Hz zero-phase LP to eliminate errors-in-variables attenuation from >20 Hz
    # actuator buzz, and fit hardware force-plate filter lag `force_lag_ms` (e.g. +4 ms Bertec amp delay).
    k_fit_lp_hz = 20.0
    seg_x_lp: list[np.ndarray] = []
    seg_yr_lp: list[np.ndarray] = []
    seg_yl_lp: list[np.ndarray] = []
    for md in move_data:
        t_seg = md["t_seg"]
        dt_s = float(np.median(np.diff(t_seg))) if len(t_seg) > 1 else 0.001
        fs_seg = 1.0 / max(dt_s, 1e-4)
        pre = t_seg < (md["meta"]["t_start"] - 0.005)
        fr0 = np.mean(md["f_r"][pre], axis=0) if int(np.sum(pre)) >= 5 else md["f_r"][0]
        fl0 = np.mean(md["f_l"][pre], axis=0) if int(np.sum(pre)) >= 5 else md["f_l"][0]
        seg_x_lp.append(_zero_phase_lowpass(md["ai_z"][:, active_cols], fs_hz=fs_seg, cutoff_hz=k_fit_lp_hz))
        seg_yr_lp.append(_zero_phase_lowpass(md["f_r"] - fr0[None, :], fs_hz=fs_seg, cutoff_hz=k_fit_lp_hz))
        seg_yl_lp.append(_zero_phase_lowpass(md["f_l"] - fl0[None, :], fs_hz=fs_seg, cutoff_hz=k_fit_lp_hz))

    Y_r = np.vstack(seg_yr_lp)
    Y_l = np.vstack(seg_yl_lp)
    Y_tot = Y_r + Y_l

    best_force_lag = 0
    best_f_score = float("inf")
    best_Wr = best_Wl = None
    best_X_f = None
    for f_lag in range(-4, 15):
        X_cand = np.vstack([_shift_rows(xs, f_lag) for xs in seg_x_lp])
        Wr_c, *_ = np.linalg.lstsq(X_cand, Y_r, rcond=None)
        Wl_c, *_ = np.linalg.lstsq(X_cand, Y_l, rcond=None)
        res_tot = Y_tot - X_cand @ (Wr_c + Wl_c)
        # Score by sum of Fx, Fy, Fz RMS residuals (N)
        score = sum(float(np.sqrt(np.mean(res_tot[:, i] ** 2))) for i in range(3))
        if score < best_f_score:
            best_f_score = score
            best_force_lag = f_lag
            best_Wr, best_Wl = Wr_c, Wl_c
            best_X_f = X_cand

    assert best_Wr is not None and best_Wl is not None and best_X_f is not None
    Wr, Wl, X_f = best_Wr, best_Wl, best_X_f
    K_right = np.zeros((6, 3), dtype=np.float64)
    K_left = np.zeros((6, 3), dtype=np.float64)
    K_right[:, active_cols] = Wr.T
    K_left[:, active_cols] = Wl.T
    K_total = K_right + K_left

    Y_tot_hat = X_f @ (Wr + Wl)
    Y_r_hat = X_f @ Wr
    Y_l_hat = X_f @ Wl

    plate_stats: dict[str, dict[str, float]] = {}
    for ch_i, ch_name in enumerate(LOAD_NAMES):
        raw_rms = float(np.sqrt(np.mean(Y_tot[:, ch_i]**2)))
        res_rms = float(np.sqrt(np.mean((Y_tot[:, ch_i] - Y_tot_hat[:, ch_i])**2)))
        red_pct = (1.0 - res_rms / max(raw_rms, 1e-9)) * 100.0 if raw_rms > 1e-6 else 0.0
        plate_stats[ch_name] = {
            "raw_rms": round(raw_rms, 3),
            "residual_rms": round(res_rms, 3),
            "reduction_pct": round(red_pct, 1),
            "right_res_rms": round(float(np.sqrt(np.mean((Y_r[:, ch_i] - Y_r_hat[:, ch_i])**2))), 3),
            "left_res_rms": round(float(np.sqrt(np.mean((Y_l[:, ch_i] - Y_l_hat[:, ch_i])**2))), 3),
        }

    # Estimate effective apparent plate top mass along each excited axis (|K_F| / |S_a|)
    apparent_mass_kg: dict[str, float | None] = {}
    for ax_i, ax_name in enumerate(axis_names):
        if ax_name in axes_excited:
            s_vec = S_ms2_per_v[ax_i]
            s_norm2 = float(np.dot(s_vec, s_vec))
            if s_norm2 > 1e-6:
                apparent_mass_kg[ax_name] = round(abs(float(np.dot(K_total[ax_i], s_vec)) / s_norm2), 2)
            else:
                apparent_mass_kg[ax_name] = None
        else:
            apparent_mass_kg[ax_name] = None

    mount_health = assess_mount_quality(
        move_data,
        S_ms2_per_v,
        axis_names=axis_names,
        axes_excited=axes_excited,
        pose_lag_ms=best_lag,
        cmd_actuation_lag_ms=best_cmd_lag,
        active_cols=active_cols,
        sens_mv_per_g=sens_mv_per_g,
    )
    if mount_health["issues"]:
        for iss in mount_health["issues"]:
            warnings.append(f"MOUNT {mount_health['status']}: {iss}")

    cal = {
        "schema_version": 2 if has_heave else 1,
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "source_npz": str(path),
        "protocol_name": str(meta.get("name") or path.stem),
        "unloaded": unloaded,
        "fz_median_N": round(fz_median_n, 2),
        "n_moves_total": len(all_moves),
        "n_moves_used": len(move_data),
        "axes_excited": axes_excited,
        "pose_source": pose_source,
        "aux_channels": aux_info["channels"],
        "active_aux_channels": [AUX_CHANNELS[c] for c in active_cols],
        "S_ms2_per_v": [[round(float(v), 5) for v in row] for row in S_ms2_per_v],
        "S_rows": [f"{ax}_ms2" for ax in axis_names],
        "S_cols": list(AUX_CHANNELS),
        "pose_lag_ms": int(best_lag),
        "pose_fit_rms_mm": round(pose_rms_mm, 3),
        "pose_fit_r2": r2_per_axis,
        "cmd_actuation_lag_ms": int(best_cmd_lag),
        "cmd_fit_rms_mm": round(best_cmd_rms, 3),
        "force_lag_ms": int(best_force_lag),
        "k_fit_lp_hz": float(k_fit_lp_hz),
        "estimated_sens_mv_per_g": sens_mv_per_g,
        "K_right": [[round(float(v), 4) for v in row] for row in K_right],
        "K_left": [[round(float(v), 4) for v in row] for row in K_left],
        "K_total": [[round(float(v), 4) for v in row] for row in K_total],
        "K_rows": list(LOAD_NAMES),
        "K_cols": list(AUX_CHANNELS),
        "plate_cancellation": plate_stats,
        "apparent_plate_mass_kg": apparent_mass_kg,
        "mount_health": mount_health,
        "warnings": warnings,
        "_diag": {
            "lag_curve_ms": lag_curve_ms,
            "lag_curve_rms": lag_curve_rms,
            "move_data": move_data,
            "Y_tot": Y_tot,
            "Y_tot_hat": Y_tot_hat,
        },
    }
    return cal


def calibrate_from_npz(
    npz_path: str | Path,
    *,
    max_lag_ms: int = 200,
) -> dict[str, Any]:
    """Fit accelerometer-to-platform calibration `S`, pose lag `Δt_pose`, and unloaded `K_plate` from a `.npz`."""
    path = Path(npz_path).expanduser().resolve()
    if not path.is_file():
        raise FileNotFoundError(f"Calibration recording not found: {path}")

    with np.load(path, allow_pickle=False) as z:
        fields = [str(f) for f in z["fields"]]
        col = {f: i for i, f in enumerate(fields)}
        data = z["data"].astype(np.float64)
        t = z["t"].astype(np.float64) if "t" in z else data[:, col["t"]].astype(np.float64)
        pose_1k = (
            z["pose_1khz_mm"].astype(np.float64)
            if ("pose_1khz_mm" in z and len(z["pose_1khz_mm"]) == len(t))
            else None
        )
        relay_arr = z["relay"].astype(np.float64) if ("relay" in z and len(z["relay"]) > 5) else None
        relay_fields = [str(f) for f in z["relay_fields"]] if ("relay_fields" in z) else None
        meta = json.loads(str(z["meta_json"])) if "meta_json" in z else {}

    return calibrate_from_arrays(
        t,
        data,
        fields,
        pose_1khz_mm=pose_1k,
        relay_arr=relay_arr,
        relay_fields=relay_fields,
        source_label=str(path),
        protocol_name=str(meta.get("name") or path.stem),
        max_lag_ms=max_lag_ms,
    )


def calibrate_from_raw_streams(
    state_bin: str | Path,
    relay_bin: str | Path | None = None,
    *,
    sg_t_start: float | None = None,
    sg_t_end: float | None = None,
    protocol_name: str = "accel_cal_sweep",
    max_lag_ms: int = 200,
) -> dict[str, Any]:
    """Calibrate directly from live flushed `.bin` streams during an active `hexapod-expt-run` session."""
    from uofc_hexa.expt import packet, recorder, relay as relay_mod

    _state_hdr, state_rec = recorder.read_binary_stream(state_bin)
    if len(state_rec) < 200:
        raise ValueError(f"Not enough flushed state samples yet ({len(state_rec)})")
    state_fields = list(state_rec.dtype.names or packet.FIELDS)
    if state_fields and state_fields[0] == "host_t":
        pkt_fields = state_fields[1:]
    else:
        pkt_fields = list(packet.FIELDS)
    data = recorder._struct_to_2d(state_rec, pkt_fields)
    col = {f: i for i, f in enumerate(pkt_fields)}
    t = data[:, col["t"]].astype(np.float64)

    mask = np.ones(len(t), dtype=bool)
    if sg_t_start is not None:
        mask &= t >= (float(sg_t_start) - 1.0)
    if sg_t_end is not None:
        mask &= t <= (float(sg_t_end) + 1.0)
    t = t[mask]
    data = data[mask]

    relay_arr = None
    relay_fields = None
    if relay_bin is not None and Path(relay_bin).is_file():
        _r_hdr, r_rec = recorder.read_binary_stream(relay_bin)
        if len(r_rec) > 5:
            rf = list(r_rec.dtype.names or relay_mod.FIELDS)
            if rf and rf[0] == "sg_seq":
                rf = rf[1:]
            r_all = recorder._struct_to_2d(r_rec, rf)
            rcol = {f: i for i, f in enumerate(rf)}
            if "sg_t" in rcol and len(t) > 0:
                rm = np.isfinite(r_all[:, rcol["sg_t"]]) & (r_all[:, rcol["sg_t"]] >= t[0] - 0.5) & (r_all[:, rcol["sg_t"]] <= t[-1] + 0.5)
                r_all = r_all[rm]
            if len(r_all) > 5:
                relay_arr = r_all
                relay_fields = rf

    return calibrate_from_arrays(
        t,
        data,
        pkt_fields,
        relay_arr=relay_arr,
        relay_fields=relay_fields,
        source_label=str(state_bin),
        protocol_name=protocol_name,
        max_lag_ms=max_lag_ms,
    )


def compute_live_calibrated_sample(
    s_pkt: Any,
    cal: dict[str, Any],
    ai_baseline_v: np.ndarray | list[float] | None = None,
) -> tuple[float, float, float, float]:
    """Compute live `(a_sway_ms2, a_surge_ms2, fx_comp_N, fy_comp_N)` from one Speedgoat state packet."""
    ai13 = float(getattr(s_pkt, "ai13", 0.0))
    ai14 = float(getattr(s_pkt, "ai14", 0.0))
    ai15 = float(getattr(s_pkt, "ai15", 0.0))
    if ai_baseline_v is not None and len(ai_baseline_v) == 3:
        b0, b1, b2 = float(ai_baseline_v[0]), float(ai_baseline_v[1]), float(ai_baseline_v[2])
    else:
        aux = cal.get("aux_channels") or {}
        b0 = float((aux.get("ai13") or {}).get("baseline_v", 0.0))
        b1 = float((aux.get("ai14") or {}).get("baseline_v", 0.0))
        b2 = float((aux.get("ai15") or {}).get("baseline_v", 0.0))
    d0, d1, d2 = ai13 - b0, ai14 - b1, ai15 - b2

    S = cal.get("S_ms2_per_v") or [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]
    a_sway = S[0][0] * d0 + S[0][1] * d1 + S[0][2] * d2
    a_surge = S[1][0] * d0 + S[1][1] * d1 + S[1][2] * d2

    K_tot = cal.get("K_total") or [[0.0, 0.0, 0.0]] * 6
    fx_raw = (float(getattr(s_pkt, "ai1", 0.0)) + float(getattr(s_pkt, "ai7", 0.0))) * float(BERTEC_GAINS[0])
    fy_raw = (float(getattr(s_pkt, "ai2", 0.0)) + float(getattr(s_pkt, "ai8", 0.0))) * float(BERTEC_GAINS[1])
    fx_art = K_tot[0][0] * d0 + K_tot[0][1] * d1 + K_tot[0][2] * d2
    fy_art = K_tot[1][0] * d0 + K_tot[1][1] * d1 + K_tot[1][2] * d2
    return (float(a_sway), float(a_surge), float(fx_raw - fx_art), float(fy_raw - fy_art))


def strip_cal_diagnostics(cal: dict[str, Any]) -> dict[str, Any]:
    """Return a clean JSON-serializable copy of `cal` without large internal plot arrays."""
    return {k: v for k, v in cal.items() if not k.startswith("_")}


def save_calibration_json(cal: dict[str, Any], out_path: str | Path) -> Path:
    p = Path(out_path)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(strip_cal_diagnostics(cal), indent=2) + "\n", encoding="utf-8")
    return p


def load_calibration_json(path: str | Path) -> dict[str, Any]:
    return json.loads(Path(path).read_text(encoding="utf-8"))


def _shift_rows(x: np.ndarray, shift_samples: int) -> np.ndarray:
    """Delay `x` by `shift_samples` (>0 delays `x` so `x(t - shift)` aligns with a lagged signal)."""
    arr = np.asarray(x, dtype=np.float64)
    k = int(shift_samples)
    if k == 0 or len(arr) == 0:
        return arr
    out = np.zeros_like(arr)
    if k > 0:
        if k < len(arr):
            out[k:] = arr[:-k]
    else:
        n = -k
        if n < len(arr):
            out[:-n] = arr[n:]
    return out


def _zero_phase_lowpass(x: np.ndarray, *, fs_hz: float = 1000.0, cutoff_hz: float = 30.0) -> np.ndarray:
    """Zero-phase pure-NumPy low-pass filter (two-pass boxcar, -3 dB at `cutoff_hz`)."""
    arr = np.asarray(x, dtype=np.float64)
    if cutoff_hz <= 0.0 or fs_hz <= 0.0 or arr.shape[0] < 5:
        return arr.copy()
    win = int(round(0.319 * float(fs_hz) / float(cutoff_hz)))
    win = max(3, win | 1)
    if win >= arr.shape[0]:
        return arr.copy()
    kernel = np.full(win, 1.0 / win, dtype=np.float64)
    half = win // 2

    def _filt_1d(sig: np.ndarray) -> np.ndarray:
        y = np.convolve(np.pad(sig, half, mode="edge"), kernel, mode="valid")
        y = np.convolve(np.pad(y[::-1], half, mode="edge"), kernel, mode="valid")[::-1]
        return y

    if arr.ndim == 1:
        return _filt_1d(arr)
    return np.column_stack([_filt_1d(arr[:, j]) for j in range(arr.shape[1])])


def _estimate_quiet_drift_baseline(
    t: np.ndarray,
    ai_aux: np.ndarray,
    quiet_mask: np.ndarray,
    *,
    pad_s: float = 0.20,
    max_chunk_s: float = 5.0,
) -> np.ndarray:
    """Track slow accelerometer DC drift across an entire session from stationary (quiet) windows.

    Erodes `quiet_mask` by `±pad_s` around moving intervals so deceleration tails cannot bias
    the baseline, computes `(t_mid, median_v)` anchors across each quiet interval (splitting long
    quiet-stance blocks every `max_chunk_s`), and linearly interpolates `baseline_v(t)` smoothly.
    """
    n = len(t)
    q = np.asarray(quiet_mask, dtype=bool).copy()
    if n < 20 or int(np.sum(q)) < 10:
        return np.broadcast_to(np.median(ai_aux, axis=0), ai_aux.shape).copy()

    # Erode quiet mask by pad_s around any non-quiet (moving) samples
    dt_med = float(np.median(np.diff(t))) if n > 1 else 0.001
    pad_n = max(1, int(round(pad_s / max(dt_med, 1e-4))))
    moving = ~q
    if np.any(moving):
        # Fast morphological dilation of `moving` via prefix sum
        cs = np.concatenate([[0], np.cumsum(moving.astype(np.int64))])
        idx = np.arange(n)
        lo = np.maximum(0, idx - pad_n)
        hi = np.minimum(n, idx + pad_n + 1)
        eroded_q = (cs[hi] - cs[lo]) == 0
        if int(np.sum(eroded_q)) >= 20:
            q = eroded_q

    # Extract contiguous quiet spans and split long spans into max_chunk_s anchors
    anchors_t: list[float] = []
    anchors_v: list[np.ndarray] = []
    max_chunk_n = max(50, int(round(max_chunk_s / max(dt_med, 1e-4))))
    edges = np.flatnonzero(np.diff(np.concatenate([[0], q.astype(np.int8), [0]])))
    for i0, i1 in zip(edges[0::2], edges[1::2]):
        span = int(i1 - i0)
        if span < 20:
            continue
        n_chunks = max(1, int(math.ceil(span / max_chunk_n)))
        bounds = np.linspace(i0, i1, n_chunks + 1, dtype=int)
        for c0, c1 in zip(bounds[:-1], bounds[1:]):
            if c1 - c0 >= 10:
                anchors_t.append(float(0.5 * (t[c0] + t[c1 - 1])))
                anchors_v.append(np.median(ai_aux[c0:c1], axis=0))

    if len(anchors_t) < 2:
        med = np.median(ai_aux[q], axis=0) if int(np.sum(q)) >= 5 else np.median(ai_aux, axis=0)
        return np.broadcast_to(med, ai_aux.shape).copy()

    at = np.asarray(anchors_t, dtype=np.float64)
    av = np.vstack(anchors_v)
    return np.column_stack([np.interp(t, at, av[:, j]) for j in range(ai_aux.shape[1])])


def apply_plate_inertial_compensation(
    data: np.ndarray,
    col: dict[str, int],
    cal: dict[str, Any],
    *,
    baseline_mask: np.ndarray | None = None,
    t: np.ndarray | None = None,
    track_drift: bool = True,
    lp_hz: float | None = 30.0,
    fs_hz: float = 1000.0,
) -> dict[str, np.ndarray]:
    """Post-hoc, non-destructive subtraction of calibrated unloaded plate-top inertia `K_plate * ai_aux`.

    Parameters
    ----------
    data, col : 1 kHz `(N, K)` state array and `{field: col_idx}` map from a `.npz` bundle.
    cal : dict loaded from `accel_cal_*.json` (or returned by `calibrate_from_npz`).
    baseline_mask : optional boolean `(N,)` mask marking stationary samples; defaults to
        `state not in (S_MOVETGT, S_RETURN)` when `state` is present.
    t : optional `(N,)` timestamps in seconds (defaults to `data[:, col["t"]]` or `arange / fs_hz`).
    track_drift : if True (default), smoothly interpolates the quiet accelerometer DC baseline
        across the entire session to remove slow thermal/electrical drift without distorting moves.
    lp_hz : optional zero-phase low-pass cutoff (Hz) applied to the accelerometer before multiplying
        by `K_plate` (default 30 Hz, matching Bertec plate bandwidth and preventing high-frequency
        accel noise injection). Pass `None` to disable filtering.

    Returns dict with untouched raw forces, compensated forces (`F_right_comp`, `F_left_comp`,
    `F_total_comp`), subtracted inertial forces, recomputed `cop_comp_mm`, drift-removed
    `accel_ms2` (`(N, 3)` `[sway, surge, heave]` when 3D calibrated, or `(N, 2)` `[sway, surge]`),
    and the subtracted `accel_baseline_v` (`(N, 3)` V).
    """
    arr = np.asarray(data, dtype=np.float64)
    n = len(arr)
    ai_aux = np.column_stack([arr[:, col[ch]] for ch in AUX_CHANNELS])

    if t is not None and len(t) == n:
        t_arr = np.asarray(t, dtype=np.float64)
    elif "t" in col:
        t_arr = arr[:, col["t"]].astype(np.float64)
    else:
        t_arr = np.arange(n, dtype=np.float64) / max(float(fs_hz), 1.0)

    if baseline_mask is not None and int(np.sum(baseline_mask)) >= 5:
        q_mask = np.asarray(baseline_mask, dtype=bool)
    elif "state" in col:
        st = np.rint(arr[:, col["state"]]).astype(int)
        q_mask = (st != S_MOVETGT) & (st != S_RETURN)
    else:
        q_mask = np.ones(n, dtype=bool)

    if track_drift and baseline_mask is None:
        base_curve = _estimate_quiet_drift_baseline(t_arr, ai_aux, q_mask)
    else:
        med = np.median(ai_aux[q_mask], axis=0) if int(np.sum(q_mask)) >= 5 else np.median(ai_aux, axis=0)
        base_curve = np.broadcast_to(med, ai_aux.shape).copy()

    ai_d = ai_aux - base_curve
    ai_for_k = (
        _zero_phase_lowpass(ai_d, fs_hz=fs_hz, cutoff_hz=float(lp_hz))
        if (lp_hz is not None and float(lp_hz) > 0.0)
        else ai_d
    )
    force_lag_ms = int(cal.get("force_lag_ms", 0) or 0)
    shift_n = int(round(force_lag_ms * float(fs_hz) / 1000.0))
    ai_for_k_aligned = _shift_rows(ai_for_k, shift_n)

    K_r = np.asarray(cal["K_right"], dtype=np.float64)
    K_l = np.asarray(cal["K_left"], dtype=np.float64)
    S = np.asarray(cal["S_ms2_per_v"], dtype=np.float64)

    F_r_raw = arr[:, [col[f"ai{i}"] for i in range(1, 7)]] * BERTEC_GAINS[None, :]
    F_l_raw = arr[:, [col[f"ai{i}"] for i in range(7, 13)]] * BERTEC_GAINS[None, :]
    F_r_raw[:, 2] *= float(forces.FZ_SIGN)
    F_l_raw[:, 2] *= float(forces.FZ_SIGN)

    F_r_art = ai_for_k_aligned @ K_r.T
    F_l_art = ai_for_k_aligned @ K_l.T
    F_r_comp = F_r_raw - F_r_art
    F_l_comp = F_l_raw - F_l_art

    # Recompute combined CoP from compensated per-plate loads
    loads_comp = np.stack([F_r_comp, F_l_comp], axis=1)  # (N, 2, 6)
    pc, loaded = forces.plate_cops(loads_comp)
    fz_p = loads_comp[:, :, 2]
    w = np.where(loaded, fz_p, 0.0)
    wsum = w.sum(axis=-1)
    with np.errstate(invalid="ignore", divide="ignore"):
        cop_comp_mm = (np.nan_to_num(pc) * w[:, :, None]).sum(axis=1) / wsum[:, None]
    cop_comp_mm[wsum <= 0.0] = np.nan

    return {
        "F_right_raw": F_r_raw,
        "F_left_raw": F_l_raw,
        "F_total_raw": F_r_raw + F_l_raw,
        "F_right_inertial": F_r_art,
        "F_left_inertial": F_l_art,
        "F_total_inertial": F_r_art + F_l_art,
        "F_right_comp": F_r_comp,
        "F_left_comp": F_l_comp,
        "F_total_comp": F_r_comp + F_l_comp,
        "cop_comp_mm": cop_comp_mm,
        "accel_ms2": ai_for_k @ S.T,
        "accel_raw_ms2": ai_d @ S.T,
        "accel_baseline_v": base_curve,
    }


def _vec_angle_deg(u: np.ndarray, v: np.ndarray) -> float | None:
    nu, nv = float(np.linalg.norm(u)), float(np.linalg.norm(v))
    if nu < 1e-6 or nv < 1e-6:
        return None
    cos_a = float(np.clip(np.dot(u, v) / (nu * nv), -1.0, 1.0))
    return float(math.degrees(math.acos(cos_a)))


def describe_accel_alignment(cal: dict[str, Any]) -> dict[str, Any]:
    """Compute physical 3D unit vectors, sensitivities, and plain-English orientation for ai13/ai14/ai15.

    Interprets columns of `S_ms2_per_v` (rows `[sway(+X), surge(+Y), heave(+Z)]`, cols `[ai13, ai14, ai15]`)
    as each sensor channel's direction in platform coordinates `[+Sway (Right), +Surge (Forward), +Heave (Up)]`.
    Handles both 3x3 (with heave) and 2x3 (horizontal-only) calibrations.
    """
    S = np.asarray(cal.get("S_ms2_per_v") or [], dtype=np.float64)
    s_cols = list(cal.get("S_cols") or AUX_CHANNELS)
    aux_meta = cal.get("aux_channels") or {}
    has_heave_row = (S.ndim == 2 and S.shape[0] >= 3 and float(np.linalg.norm(S[2])) > 1e-6)

    def _horiz_dir_phrase(ux: float, uy: float) -> tuple[str, str]:
        """Return `(full_phrase, short_dir)` describing a horizontal projection `(ux=sway, uy=surge)`."""
        sx_full, sx_short = ("+Sway (right)", "right") if ux >= 0.0 else ("−Sway (left)", "left")
        sy_full, sy_short = ("+Surge (forward)", "forward") if uy >= 0.0 else ("−Surge (backward)", "backward")
        if abs(uy) >= abs(ux):
            off_deg = math.degrees(math.atan2(abs(ux), max(abs(uy), 1e-12)))
            if off_deg < 5.0:
                return f"aligned with {sy_full} ({off_deg:.1f}° off-axis)", sy_short
            return f"mostly {sy_full} & {sx_full}, ~{off_deg:.0f}° {sx_short} of {sy_short}", f"{sy_short}-{sx_short}"
        off_deg = math.degrees(math.atan2(abs(uy), max(abs(ux), 1e-12)))
        if off_deg < 5.0:
            return f"aligned with {sx_full} ({off_deg:.1f}° off-axis)", sx_short
        return f"mostly {sx_full} & {sy_full}, ~{off_deg:.0f}° {sy_short} of {sx_short}", f"{sx_short}-{sy_short}"

    channels: dict[str, dict[str, Any]] = {}
    unit_vecs: dict[str, np.ndarray] = {}
    calibrated_chs: list[str] = []

    for j, ch in enumerate(s_cols):
        cname, chex = AUX_CHANNEL_COLORS.get(ch, ("Gray", "#64748b"))
        is_active = bool((aux_meta.get(ch) or {}).get("active", True))
        if S.ndim == 2 and j < S.shape[1] and S.shape[0] >= 2:
            vx = float(S[0, j])
            vy = float(S[1, j])
            vz = float(S[2, j]) if has_heave_row else 0.0
            v3 = np.array([vx, vy, vz], dtype=np.float64)
            norm = float(np.linalg.norm(v3))
        else:
            v3 = np.zeros(3, dtype=np.float64)
            norm = 0.0

        if norm > 1e-3:
            u = v3 / norm
            ux, uy, uz = float(u[0]), float(u[1]), float(u[2])
            u_h = math.hypot(ux, uy)
            sens = round((9.80665 / norm) * 1000.0, 1)
            elev_deg = math.degrees(math.atan2(uz, u_h))
            tilt_horiz = round(abs(elev_deg), 1)
            tilt_vert = round(math.degrees(math.acos(min(1.0, abs(uz)))), 1)
            az_deg = round(math.degrees(math.atan2(ux, uy)), 1) if u_h > 1e-3 else None

            if abs(uz) >= 0.85:
                orient = "vertical"
                v_dir = "UP (+Heave)" if uz >= 0.0 else "DOWN (−Heave)"
                if tilt_vert <= 5.0:
                    desc = f"{ch} ({cname}): vertical, straight {v_dir}, {tilt_vert:.1f}° from vertical, {sens:.0f} mV/g"
                else:
                    _, lean_short = _horiz_dir_phrase(ux, uy)
                    desc = (
                        f"{ch} ({cname}): vertical, {v_dir}, tilted {tilt_vert:.1f}° toward {lean_short}, "
                        f"{sens:.0f} mV/g"
                    )
            elif abs(uz) <= 0.35:
                orient = "horizontal"
                h_phrase, _ = _horiz_dir_phrase(ux, uy)
                if has_heave_row:
                    desc = f"{ch} ({cname}): horizontal, {h_phrase} ({tilt_horiz:.1f}° from horizontal), {sens:.0f} mV/g"
                else:
                    desc = f"{ch} ({cname}): horizontal, {h_phrase} (2D fit; vertical tilt uncalibrated), {sens:.0f} mV/g"
            else:
                orient = "tilted"
                h_phrase, _ = _horiz_dir_phrase(ux, uy)
                v_dir = "+Heave (up)" if uz >= 0.0 else "−Heave (down)"
                desc = (
                    f"{ch} ({cname}): tilted 3D ({elev_deg:+.1f}° from horizontal, {v_dir}), "
                    f"horizontal {h_phrase}, {sens:.0f} mV/g"
                )

            unit_vecs[ch] = u
            calibrated_chs.append(ch)
            channels[ch] = {
                "channel": ch,
                "color_name": cname,
                "color_hex": chex,
                "calibrated": True,
                "inferred": False,
                "active": is_active,
                "unit_vec": [round(ux, 4), round(uy, 4), round(uz, 4)],
                "sens_mv_per_g": sens,
                "orientation": orient,
                "tilt_from_horiz_deg": tilt_horiz if has_heave_row else None,
                "tilt_from_vert_deg": tilt_vert if has_heave_row else None,
                "azimuth_deg": az_deg,
                "description": desc,
            }
        else:
            channels[ch] = {
                "channel": ch,
                "color_name": cname,
                "color_hex": chex,
                "calibrated": False,
                "inferred": False,
                "active": is_active,
                "unit_vec": None,
                "sens_mv_per_g": None,
                "orientation": "uncalibrated",
                "tilt_from_horiz_deg": None,
                "tilt_from_vert_deg": None,
                "azimuth_deg": None,
                "description": (
                    f"{ch} ({cname}): uncalibrated "
                    f"({'channel excluded/railed' if not is_active else 'vertical axis uncalibrated'})"
                ),
            }

    # For 2x3 horizontal-only calibrations with 2 calibrated axes, infer the 3rd axis via right-handed cross product
    if len(calibrated_chs) == 2 and len(s_cols) == 3:
        cyclic_pairs = {0: (1, 2), 1: (2, 0), 2: (0, 1)}
        for k, ch in enumerate(s_cols):
            if not channels[ch]["calibrated"]:
                i_a, i_b = cyclic_pairs[k]
                ch_a, ch_b = s_cols[i_a], s_cols[i_b]
                if ch_a in unit_vecs and ch_b in unit_vecs:
                    cross = np.cross(unit_vecs[ch_a], unit_vecs[ch_b])
                    cn = float(np.linalg.norm(cross))
                    if cn > 1e-3:
                        u_inf = cross / cn
                        uz_inf = float(u_inf[2])
                        v_dir = "UP (+Heave)" if uz_inf >= 0.0 else "DOWN (−Heave)"
                        cname = channels[ch]["color_name"]
                        reason = "channel excluded/railed" if not channels[ch]["active"] else "horizontal-only sweep"
                        channels[ch].update({
                            "inferred": True,
                            "unit_vec": [round(float(u_inf[0]), 4), round(float(u_inf[1]), 4), round(uz_inf, 4)],
                            "orientation": "vertical" if abs(uz_inf) >= 0.85 else "tilted",
                            "tilt_from_vert_deg": round(math.degrees(math.acos(min(1.0, abs(uz_inf)))), 1),
                            "tilt_from_horiz_deg": round(abs(math.degrees(math.atan2(uz_inf, math.hypot(float(u_inf[0]), float(u_inf[1]))))), 1),
                            "description": (
                                f"{ch} ({cname}): vertical axis uncalibrated ({reason}; "
                                f"inferred {v_dir} via right-handed cross product)"
                            ),
                        })

    # Pairwise angles among calibrated channels
    pairwise_angles_deg: dict[str, float] = {}
    ortho_errs: list[float] = []
    for idx_a in range(len(calibrated_chs)):
        for idx_b in range(idx_a + 1, len(calibrated_chs)):
            ca, cb = calibrated_chs[idx_a], calibrated_chs[idx_b]
            ang = _vec_angle_deg(unit_vecs[ca], unit_vecs[cb])
            if ang is not None:
                pairwise_angles_deg[f"{ca}_{cb}"] = round(ang, 2)
                ortho_errs.append(abs(ang - 90.0))
    max_ortho_err = round(float(max(ortho_errs)), 2) if ortho_errs else None

    # Determinant / right-handedness (only defined when all 3 channels are directly calibrated in 3D)
    det_val: float | None = None
    right_handed: bool | None = None
    if len(calibrated_chs) == 3 and all(ch in unit_vecs for ch in s_cols[:3]):
        U = np.column_stack([unit_vecs[ch] for ch in s_cols[:3]])
        det_val = round(float(np.linalg.det(U)), 4)
        right_handed = bool(det_val > 0.0)
        handedness = "right-handed" if right_handed else "left-handed"
    else:
        handedness = "uncalibrated (2D horizontal fit)"

    summary_lines = [channels[ch]["description"] for ch in s_cols if ch in channels]
    return {
        "has_3d": bool(has_heave_row and len(calibrated_chs) == 3),
        "channels": channels,
        "pairwise_angles_deg": pairwise_angles_deg,
        "max_ortho_err_deg": max_ortho_err,
        "det": det_val,
        "right_handed": right_handed,
        "handedness": handedness,
        "summary_lines": summary_lines,
    }


def compare_calibrations(
    pre: dict[str, Any],
    post: dict[str, Any],
    *,
    max_angle_deg: float | None = None,
    max_gain_drift_pct: float | None = None,
    max_cross_rms_n: float | None = None,
) -> dict[str, Any]:
    """Compare pre- vs. post-experiment unloaded calibrations to verify the accelerometer didn't move."""
    cthr = load_calibration_settings()["compare_thresholds"]
    max_angle_deg = float(cthr["max_angle_deg"] if max_angle_deg is None else max_angle_deg)
    max_gain_drift_pct = float(cthr["max_gain_drift_pct"] if max_gain_drift_pct is None else max_gain_drift_pct)
    max_cross_rms_n = float(cthr["max_cross_rms_n"] if max_cross_rms_n is None else max_cross_rms_n)
    S_pre = np.asarray(pre["S_ms2_per_v"], dtype=np.float64)
    S_post = np.asarray(post["S_ms2_per_v"], dtype=np.float64)

    shared_axes = sorted(set(pre.get("axes_excited") or []) & set(post.get("axes_excited") or []))
    angle_shift_deg: dict[str, float | None] = {}
    gain_drift_pct: dict[str, float | None] = {}
    max_rows = min(S_pre.shape[0], S_post.shape[0])
    axis_pairs = [(0, "sway"), (1, "surge")]
    if max_rows >= 3 or "heave" in shared_axes:
        axis_pairs.append((2, "heave"))
    for ax_i, ax_name in axis_pairs:
        if ax_name in shared_axes and ax_i < max_rows:
            ang = _vec_angle_deg(S_pre[ax_i], S_post[ax_i])
            angle_shift_deg[ax_name] = round(ang, 3) if ang is not None else None
            n_pre = float(np.linalg.norm(S_pre[ax_i]))
            n_post = float(np.linalg.norm(S_post[ax_i]))
            gain_drift_pct[ax_name] = round(((n_post / n_pre) - 1.0) * 100.0, 2) if n_pre > 1e-6 else None
        else:
            angle_shift_deg[ax_name] = None
            gain_drift_pct[ax_name] = None

    valid_angles = [v for v in angle_shift_deg.values() if v is not None]
    valid_gains = [abs(v) for v in gain_drift_pct.values() if v is not None]
    max_ang = max(valid_angles) if valid_angles else 0.0
    max_gain = max(valid_gains) if valid_gains else 0.0

    dc_shift_mv: dict[str, float] = {}
    for ch in AUX_CHANNELS:
        b_pre = float(pre["aux_channels"][ch]["baseline_v"])
        b_post = float(post["aux_channels"][ch]["baseline_v"])
        dc_shift_mv[ch] = round((b_post - b_pre) * 1000.0, 2)

    lag_shift_ms = int(post["pose_lag_ms"]) - int(pre["pose_lag_ms"])

    # Cross-validate: apply K_total from PRE onto POST's unloaded move forces!
    cross_fx_rms = cross_fy_rms = cross_fz_rms = None
    post_diag = post.get("_diag") or {}
    post_moves = post_diag.get("move_data") or []
    if post_moves:
        K_pre_tot = np.asarray(pre["K_total"], dtype=np.float64)
        pre_f_lag = int(pre.get("force_lag_ms", 0) or 0)
        pre_lp = float(pre.get("k_fit_lp_hz", 20.0) or 0.0)
        X_post_rows = []
        for md in post_moves:
            t_seg = md["t_seg"]
            dt_s = float(np.median(np.diff(t_seg))) if len(t_seg) > 1 else 0.001
            fs_seg = 1.0 / max(dt_s, 1e-4)
            ax_seg = _zero_phase_lowpass(md["ai_z"], fs_hz=fs_seg, cutoff_hz=pre_lp) if pre_lp > 0.0 else md["ai_z"]
            X_post_rows.append(_shift_rows(ax_seg, pre_f_lag))
        X_post = np.vstack(X_post_rows)
        Y_post = post_diag["Y_tot"]
        Y_pred_pre = X_post @ K_pre_tot.T
        cross_fx_rms = round(float(np.sqrt(np.mean((Y_post[:, 0] - Y_pred_pre[:, 0])**2))), 3)
        cross_fy_rms = round(float(np.sqrt(np.mean((Y_post[:, 1] - Y_pred_pre[:, 1])**2))), 3)
        if "heave" in shared_axes:
            cross_fz_rms = round(float(np.sqrt(np.mean((Y_post[:, 2] - Y_pred_pre[:, 2])**2))), 3)

    issues: list[str] = []
    if max_ang > max_angle_deg:
        issues.append(f"Mount angle shifted {max_ang:.2f}° (> {max_angle_deg:g}° limit)")
    if max_gain > max_gain_drift_pct:
        issues.append(f"Sensitivity drifted {max_gain:.1f}% (> {max_gain_drift_pct:g}% limit)")
    if cross_fx_rms is not None and cross_fx_rms > max_cross_rms_n and "sway" in shared_axes:
        issues.append(f"Cross-validated Fx residual {cross_fx_rms:.2f} N (> {max_cross_rms_n:g} N)")
    if cross_fy_rms is not None and cross_fy_rms > max_cross_rms_n and "surge" in shared_axes:
        issues.append(f"Cross-validated Fy residual {cross_fy_rms:.2f} N (> {max_cross_rms_n:g} N)")
    if cross_fz_rms is not None and cross_fz_rms > max_cross_rms_n * 1.5 and "heave" in shared_axes:
        issues.append(f"Cross-validated Fz residual {cross_fz_rms:.2f} N (> {max_cross_rms_n * 1.5:g} N)")
    if abs(lag_shift_ms) > 15:
        issues.append(f"Pose lag shifted by {lag_shift_ms:+d} ms")

    status = "PASS" if not issues else ("FAIL" if (max_ang > 3.0 or max_gain > 10.0) else "WARN")
    return {
        "status": status,
        "shared_axes": shared_axes,
        "angle_shift_deg": angle_shift_deg,
        "max_angle_shift_deg": round(max_ang, 3),
        "gain_drift_pct": gain_drift_pct,
        "max_gain_drift_pct": round(max_gain, 2),
        "dc_shift_mv": dc_shift_mv,
        "pose_lag_shift_ms": lag_shift_ms,
        "cross_val_fx_rms_N": cross_fx_rms,
        "cross_val_fy_rms_N": cross_fy_rms,
        "cross_val_fz_rms_N": cross_fz_rms,
        "issues": issues,
    }


def plot_calibration(
    pre: dict[str, Any],
    out_svg: str | Path,
    *,
    post: dict[str, Any] | None = None,
    comparison: dict[str, Any] | None = None,
) -> Path:
    """Save a crisp 2x2 vector SVG diagnostic figure of lag alignment, displacement fit, and force cancellation."""
    out = svg_utils.ensure_svg_path(out_svg)
    out.parent.mkdir(parents=True, exist_ok=True)
    diag = pre["_diag"]
    S = np.asarray(pre["S_ms2_per_v"], dtype=np.float64)
    lag_s = pre["pose_lag_ms"] / 1000.0

    fig, axes = plt.subplots(2, 2, figsize=(13.5, 8.6))
    title = f"Accelerometer Calibration — {Path(pre['source_npz']).stem}"
    if comparison is not None:
        title += f"  |  Pre vs Post: {comparison['status']} (Δθ={comparison['max_angle_shift_deg']:.2f}°, Δgain={comparison['max_gain_drift_pct']:.1f}%)"
    fig.suptitle(title, fontsize=12.5, fontweight="bold")

    # Panel 1: Lag sweep curve
    ax = axes[0, 0]
    ax.set_title(f"Pose Readback Lag Sweep (Optimal Δt = {pre['pose_lag_ms']} ms, RMS = {pre['pose_fit_rms_mm']:.2f} mm)", fontsize=10, fontweight="bold")
    ax.plot(diag["lag_curve_ms"], diag["lag_curve_rms"], lw=1.8, color="#2563eb", label="Pre-cal lag RMS")
    ax.axvline(pre["pose_lag_ms"], color="#dc2626", ls="--", lw=1.2, label=f"Best Δt_pose = {pre['pose_lag_ms']} ms")
    if post is not None and "_diag" in post:
        ax.plot(post["_diag"]["lag_curve_ms"], post["_diag"]["lag_curve_rms"], lw=1.4, ls=":", color="#10b981",
                label=f"Post-cal (Δt = {post['pose_lag_ms']} ms)")
    ax.set_xlabel("Candidate SDK Pose Readback Lag Δt_pose (ms)")
    ax.set_ylabel("Displacement Fit RMS (mm)")
    ax.legend(fontsize=8)
    ax.grid(True, alpha=0.3)

    # Panel 2: Double-integrated accel vs actual fresh SDK pose polls (concatenated moves)
    ax = axes[0, 1]
    ax.set_title("Double-Integrated 1 kHz Accel vs Actual SDK Pose (Lag-Aligned)", fontsize=10, fontweight="bold")
    offset_s = 0.0
    for idx_m, md in enumerate(diag["move_data"]):
        t0 = float(md["t_seg"][0])
        t_local = (md["t_seg"] - t0) + offset_s
        pred_mm = (md["d_acc"] @ S.T) * 1000.0
        t_p_aligned = (md["t_p"] - lag_s - t0) + offset_s
        dp_mm = md["dp_m"] * 1000.0
        ax.plot(t_local, pred_mm[:, 1], lw=1.4, color="#10b981", label="∫∫ accel Surge" if idx_m == 0 else None)
        ax.plot(t_p_aligned, dp_mm[:, 1], "o", ms=2.6, color="#0f172a", alpha=0.7, label="SDK pose Surge" if idx_m == 0 else None)
        if "sway" in pre["axes_excited"]:
            ax.plot(t_local, pred_mm[:, 0], lw=1.4, color="#2563eb", label="∫∫ accel Sway" if idx_m == 0 else None)
            ax.plot(t_p_aligned, dp_mm[:, 0], "^", ms=2.6, color="#ea580c", alpha=0.7, label="SDK pose Sway" if idx_m == 0 else None)
        if "heave" in pre["axes_excited"] and pred_mm.shape[1] >= 3 and dp_mm.shape[1] >= 3:
            ax.plot(t_local, pred_mm[:, 2], lw=1.4, color="#9333ea", label="∫∫ accel Heave" if idx_m == 0 else None)
            ax.plot(t_p_aligned, dp_mm[:, 2], "s", ms=2.4, color="#db2777", alpha=0.7, label="SDK pose Heave" if idx_m == 0 else None)
        offset_s = float(t_local[-1]) + 0.15
    ax.set_xlabel("Concatenated Calibration Moves (s)")
    ax.set_ylabel("Relative Displacement (mm)")
    ax.legend(loc="best", fontsize=7.5, ncol=2)
    ax.grid(True, alpha=0.3)

    # Panel 3: Unloaded force-plate inertial cancellation (Raw vs K_plate compensated)
    ax = axes[1, 0]
    fy_st = pre["plate_cancellation"]["Fy_N"]
    fx_st = pre["plate_cancellation"]["Fx_N"]
    fz_st = pre["plate_cancellation"]["Fz_N"]
    p3_title = (
        f"Unloaded Plate Inertia Cancellation (Fy: {fy_st['raw_rms']:.1f}→{fy_st['residual_rms']:.1f} N, "
        f"Fx: {fx_st['raw_rms']:.1f}→{fx_st['residual_rms']:.1f} N"
    )
    if "heave" in pre["axes_excited"]:
        p3_title += f", Fz: {fz_st['raw_rms']:.1f}→{fz_st['residual_rms']:.1f} N"
    p3_title += ")"
    ax.set_title(p3_title, fontsize=9.3, fontweight="bold")
    Y_tot = diag["Y_tot"]
    Y_hat = diag["Y_tot_hat"]
    t_cat = np.arange(len(Y_tot)) / 1000.0
    ax.plot(t_cat, Y_tot[:, 1], lw=0.9, color="#94a3b8", alpha=0.85, label="Raw Fy_tot (Surge)")
    ax.plot(t_cat, Y_tot[:, 1] - Y_hat[:, 1], lw=1.0, color="#dc2626", label="Compensated Fy_tot")
    if "sway" in pre["axes_excited"]:
        ax.plot(t_cat, Y_tot[:, 0], lw=0.8, color="#cbd5e1", alpha=0.8, label="Raw Fx_tot (Sway)")
        ax.plot(t_cat, Y_tot[:, 0] - Y_hat[:, 0], lw=0.9, color="#2563eb", alpha=0.85, label="Compensated Fx_tot")
    if "heave" in pre["axes_excited"]:
        ax.plot(t_cat, Y_tot[:, 2], lw=0.75, color="#e9d5ff", alpha=0.85, label="Raw Fz_tot (Heave)")
        ax.plot(t_cat, Y_tot[:, 2] - Y_hat[:, 2], lw=0.9, color="#9333ea", alpha=0.85, label="Compensated Fz_tot")
    ax.axhline(0, color="#475569", lw=0.7)
    ax.set_xlabel("Concatenated Move Samples (s)")
    ax.set_ylabel("Force (N)")
    ax.legend(loc="upper right", fontsize=7.6, ncol=2 if "heave" in pre["axes_excited"] else 1)
    ax.grid(True, alpha=0.3)

    # Panel 4: Calibration Matrix, Mount Health & Pre/Post Summary Box
    ax = axes[1, 1]
    ax.axis("off")
    lines = [
        "CALIBRATION SUMMARY",
        f"  Active aux channels : {', '.join(pre['active_aux_channels'])}",
        f"  Axes excited        : {', '.join(pre['axes_excited'])}",
        f"  Median Fz (unloaded): {pre['fz_median_N']:.1f} N ({'UNLOADED' if pre['unloaded'] else 'LOADED!'})",
        f"  Pose readback lag   : {pre['pose_lag_ms']} ms (actuation lag: {pre['cmd_actuation_lag_ms']} ms)",
        f"  Displacement fit    : RMS = {pre['pose_fit_rms_mm']:.2f} mm, R² = {pre['pose_fit_r2']}",
        f"  Sensitivity (mV/g)  : {pre['estimated_sens_mv_per_g']}",
        f"  Apparent plate mass : {pre['apparent_plate_mass_kg']} kg",
        "",
        "S_ms2_per_v [ai13, ai14, ai15]:",
        f"  sway  : {pre['S_ms2_per_v'][0]}",
        f"  surge : {pre['S_ms2_per_v'][1]}",
    ]
    if len(pre["S_ms2_per_v"]) >= 3:
        lines.append(f"  heave : {pre['S_ms2_per_v'][2]}")
    mh = pre.get("mount_health")
    if isinstance(mh, dict):
        mhm = mh.get("metrics") or {}
        lines += [
            "",
            f"MOUNT HEALTH: [{mh.get('status', 'OK')}]  (angles: {mh.get('axis_angles_deg')})",
            f"  HF rattle: {mhm.get('hf_rattle_ratio', 0):.2f} | Ring: {mhm.get('post_stop_ring_ratio', 1):.1f}x ({mhm.get('post_stop_ring_mg', 0):.0f} mg) | Slip: {mhm.get('mid_sweep_slip_deg', 0):.2f}°",
        ]
    if comparison is not None:
        cv_str = f"Fx={comparison['cross_val_fx_rms_N']} N, Fy={comparison['cross_val_fy_rms_N']} N"
        if comparison.get("cross_val_fz_rms_N") is not None:
            cv_str += f", Fz={comparison['cross_val_fz_rms_N']} N"
        lines += [
            "",
            f"PRE vs POST MOUNT CHECK: [{comparison['status']}]",
            f"  Max mount rotation : {comparison['max_angle_shift_deg']:.2f}° ({comparison['angle_shift_deg']})",
            f"  Max gain drift     : {comparison['max_gain_drift_pct']:.2f}% ({comparison['gain_drift_pct']})",
            f"  DC shift (mV)      : {comparison['dc_shift_mv']}",
            f"  Pose lag shift     : {comparison['pose_lag_shift_ms']:+d} ms",
            f"  Cross-val residual : {cv_str}",
        ]
        if comparison["issues"]:
            lines.append("  Issues: " + "; ".join(comparison["issues"]))
    if pre["warnings"]:
        lines += ["", "WARNINGS:"]
        for w in pre["warnings"][:4]:
            for wl in textwrap.wrap(f"! {w}", width=66, subsequent_indent="  "):
                lines.append("  " + wl)

    wrapped_lines: list[str] = []
    for ln in lines:
        if len(ln) > 70:
            wrapped_lines.extend(textwrap.wrap(ln, width=70, subsequent_indent="    "))
        else:
            wrapped_lines.append(ln)

    ax.text(
        0.02, 0.98, "\n".join(wrapped_lines),
        transform=ax.transAxes, va="top", ha="left",
        fontfamily="monospace", fontsize=8.3, clip_on=True,
        bbox=dict(boxstyle="round,pad=0.55", facecolor="#f8fafc", edgecolor="#cbd5e1"),
    )

    fig.subplots_adjust(left=0.06, right=0.98, top=0.90, bottom=0.08, wspace=0.22, hspace=0.30)
    saved_path, _warn = svg_utils.save_svg(fig, out_svg)
    plt.close(fig)
    return saved_path


def format_calibration_summary(cal: dict[str, Any], comparison: dict[str, Any] | None = None) -> str:
    lines = [
        f"Accelerometer Calibration: {Path(cal['source_npz']).name}",
        f"  Active channels  : {', '.join(cal['active_aux_channels'])} (axes excited: {', '.join(cal['axes_excited'])})",
        f"  Moves used       : {cal['n_moves_used']} / {cal['n_moves_total']} | Fz median: {cal['fz_median_N']:.1f} N",
        f"  Pose readback lag: {cal['pose_lag_ms']} ms (RMS {cal['pose_fit_rms_mm']:.2f} mm, R² {cal['pose_fit_r2']})",
        f"  Actuation / Force: cmd lag {cal['cmd_actuation_lag_ms']} ms | Bertec amp lag {cal.get('force_lag_ms', 0):+d} ms",
        f"  Sensitivity      : {cal['estimated_sens_mv_per_g']} mV/g | Apparent plate mass: {cal['apparent_plate_mass_kg']} kg",
        f"  Plate Fx cancel  : {cal['plate_cancellation']['Fx_N']['raw_rms']:.2f} -> {cal['plate_cancellation']['Fx_N']['residual_rms']:.2f} N ({cal['plate_cancellation']['Fx_N']['reduction_pct']:.1f}%)",
        f"  Plate Fy cancel  : {cal['plate_cancellation']['Fy_N']['raw_rms']:.2f} -> {cal['plate_cancellation']['Fy_N']['residual_rms']:.2f} N ({cal['plate_cancellation']['Fy_N']['reduction_pct']:.1f}%)",
    ]
    if "heave" in (cal.get("axes_excited") or ()):
        fz_c = cal["plate_cancellation"]["Fz_N"]
        lines.append(
            f"  Plate Fz cancel  : {fz_c['raw_rms']:.2f} -> {fz_c['residual_rms']:.2f} N ({fz_c['reduction_pct']:.1f}%)"
        )
    mh = cal.get("mount_health")
    if isinstance(mh, dict):
        mhm = mh.get("metrics") or {}
        lines.append(
            f"  Mount health     : [{mh.get('status', 'OK')}] rattle={mhm.get('hf_rattle_ratio', 0):.2f}, "
            f"ring={mhm.get('post_stop_ring_ratio', 1):.1f}x ({mhm.get('post_stop_ring_mg', 0):.0f} mg), "
            f"slip={mhm.get('mid_sweep_slip_deg', 0):.2f}°, ortho_err={mhm.get('orthogonality_err_deg', 0):.1f}°"
        )
    for w in cal.get("warnings") or ():
        lines.append(f"  WARNING: {w}")
    if comparison is not None:
        cv_str = f"Fx={comparison['cross_val_fx_rms_N']} N, Fy={comparison['cross_val_fy_rms_N']} N"
        if comparison.get("cross_val_fz_rms_N") is not None:
            cv_str += f", Fz={comparison['cross_val_fz_rms_N']} N"
        lines += [
            f"Pre vs Post Mount Check: [{comparison['status']}]",
            f"  Mount rotation   : {comparison['max_angle_shift_deg']:.2f}° ({comparison['angle_shift_deg']})",
            f"  Gain drift       : {comparison['max_gain_drift_pct']:.2f}% ({comparison['gain_drift_pct']})",
            f"  DC bias shift    : {comparison['dc_shift_mv']} mV | Pose lag shift: {comparison['pose_lag_shift_ms']:+d} ms",
            f"  Cross-val cancel : {cv_str}",
        ]
        for iss in comparison.get("issues") or ():
            lines.append(f"  ISSUE: {iss}")
    return "\n".join(lines)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="hexapod-accel-cal",
        description="Calibrate AI 13-15 accelerometer & unloaded plate inertia from accel_cal_sweep .npz recordings.",
    )
    parser.add_argument(
        "pre_npz",
        nargs="?",
        type=Path,
        default=None,
        help="Pre-experiment unloaded calibration .npz (default: latest .npz in <Documents>/hexapod-data-shortterm/expt)",
    )
    parser.add_argument(
        "--post",
        type=Path,
        default=None,
        help="Optional post-experiment unloaded calibration .npz to verify mount stability (angle/gain/residual drift)",
    )
    parser.add_argument(
        "--out",
        type=Path,
        default=None,
        help="Output accel_cal.json path (default: accel_cal.json alongside pre_npz)",
    )
    parser.add_argument(
        "--svg",
        type=Path,
        default=None,
        help="Output diagnostic SVG path (default: accel_cal_report.svg alongside --out)",
    )
    parser.add_argument("--no-plot", action="store_true", help="Skip saving diagnostic SVG")
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    target = args.pre_npz
    if target is None:
        target = review.find_default_session_path()
        if target is None:
            parser.error(f"No .npz given and none found in {protocol.default_data_dir() / 'expt'}")

    pre = calibrate_from_npz(target)
    post = calibrate_from_npz(args.post) if args.post is not None else None
    comp = compare_calibrations(pre, post) if post is not None else None

    out_json = args.out if args.out is not None else (Path(pre["source_npz"]).parent / "accel_cal.json")
    payload = strip_cal_diagnostics(pre)
    if post is not None and comp is not None:
        payload["post_calibration"] = strip_cal_diagnostics(post)
        payload["pre_vs_post"] = comp
    save_calibration_json(payload, out_json)

    print(format_calibration_summary(pre, comp))
    print(f"Saved calibration JSON: {out_json}")
    if not args.no_plot:
        out_svg = args.svg if args.svg is not None else out_json.with_name("accel_cal_report.svg")
        saved_svg = plot_calibration(pre, out_svg, post=post, comparison=comp)
        print(f"Saved diagnostic SVG  : {saved_svg}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
