"""Standalone post-hoc force-plate inertial compensation & accelerometer drift removal.

Zero repo dependencies (requires only `numpy` + Python standard library), so this file can
be dropped directly into any analysis folder alongside a session `.npz` and `accel_cal_*.json`.

What it does (100% non-destructive — never modifies the raw `.npz` file):
  1. Loads raw 1 kHz force-plate voltages (`ai1..ai12`) and raw accelerometer voltages
     (`ai13..ai15`) from a session `.npz`, plus the unloaded calibration matrices
     (`K_right`, `K_left`, `S_ms2_per_v`) from `accel_cal_*.json`.
  2. Tracks and removes slow accelerometer DC drift across the entire recording using
     stationary/quiet windows (`state not in (MOVETGT=2, RETURN=4)` with a ±200 ms margin
     around every move, linearly interpolated across moves and chunked every 5 s during
     long quiet-stance blocks).
  3. Optionally applies a zero-phase low-pass filter (default 30 Hz, matching Bertec force
     plate bandwidth) to the drift-free accelerometer so high-frequency sensor noise is not
     injected into quiet force traces.
  4. Subtracts the calibrated unloaded plate-top inertia `K_right @ a_v` and `K_left @ a_v`
     from each plate's `[Fx, Fy, Fz, Mx, My, Mz]` and recomputes combined CoP `(x, y)` in mm.

Quick usage in Python:
    from compensate_forces import compensate_session

    out = compensate_session("session.npz", "accel_cal_20261216_142910.json")
    t          = out["t"]                 # (N,) seconds (1 kHz)
    F_tot_comp = out["F_total_comp"]      # (N, 6) [Fx, Fy, Fz (N), Mx, My, Mz (N*m)]
    F_r_comp   = out["F_right_comp"]      # (N, 6) right plate compensated
    F_l_comp   = out["F_left_comp"]       # (N, 6) left plate compensated
    cop_comp   = out["cop_comp_mm"]       # (N, 2) [x (+right), y (+front)] mm
    accel_ms2  = out["accel_ms2"]         # (N, 3) [a_sway, a_surge, a_heave] m/s^2 (or (N, 2) for 2D cal)
    drift_v    = out["accel_baseline_v"]  # (N, 3) subtracted [ai13, ai14, ai15] drift (V)

Quick CLI usage:
    python compensate_forces.py path/to/session.npz path/to/accel_cal.json
    python compensate_forces.py path/to/session.npz path/to/accel_cal.json --save
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

import numpy as np

# Bertec Custom 2030 gains at ±5 V output: [Fx, Fy, Fz (N/V), Mx, My, Mz (N*m/V)]
BERTEC_GAINS = np.array([500.0, 500.0, 1000.0, 150.0, 100.0, 75.0], dtype=np.float64)
PLATE_CENTERS_MM = np.array([[125.0, 0.0], [-125.0, 0.0]], dtype=np.float64)  # [right, left]
MIN_FZ_N = 20.0
AUX_CHANNELS = ("ai13", "ai14", "ai15")
S_MOVETGT = 2
S_RETURN = 4


def _zero_phase_lowpass(x: np.ndarray, *, fs_hz: float = 1000.0, cutoff_hz: float = 30.0) -> np.ndarray:
    """Zero-phase pure-NumPy low-pass filter (two-pass boxcar, -3 dB at `cutoff_hz`)."""
    arr = np.asarray(x, dtype=np.float64)
    if cutoff_hz <= 0.0 or fs_hz <= 0.0 or arr.shape[0] < 5:
        return arr.copy()
    win = max(3, int(round(0.319 * float(fs_hz) / float(cutoff_hz))) | 1)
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


def estimate_quiet_drift_baseline(
    t: np.ndarray,
    ai_aux: np.ndarray,
    quiet_mask: np.ndarray,
    *,
    pad_s: float = 0.20,
    max_chunk_s: float = 5.0,
) -> np.ndarray:
    """Track slow accelerometer DC drift across an entire session from stationary windows.

    Returns `(N, 3)` baseline voltages (`V`) linearly interpolated between quiet anchors.
    """
    n = len(t)
    q = np.asarray(quiet_mask, dtype=bool).copy()
    if n < 20 or int(np.sum(q)) < 10:
        return np.broadcast_to(np.median(ai_aux, axis=0), ai_aux.shape).copy()

    dt_med = float(np.median(np.diff(t))) if n > 1 else 0.001
    pad_n = max(1, int(round(pad_s / max(dt_med, 1e-4))))
    moving = ~q
    if np.any(moving):
        cs = np.concatenate([[0], np.cumsum(moving.astype(np.int64))])
        idx = np.arange(n)
        lo = np.maximum(0, idx - pad_n)
        hi = np.minimum(n, idx + pad_n + 1)
        eroded_q = (cs[hi] - cs[lo]) == 0
        if int(np.sum(eroded_q)) >= 20:
            q = eroded_q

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


def _combined_cop_mm(F_right: np.ndarray, F_left: np.ndarray) -> np.ndarray:
    """Compute combined CoP `(N, 2)` `[x (+right), y (+front)]` mm from `(N, 6)` per-plate loads."""
    loads = np.stack([F_right, F_left], axis=1)  # (N, 2, 6)
    fz = loads[:, :, 2]
    loaded = fz > MIN_FZ_N
    safe_fz = np.where(loaded, fz, 1.0)
    local_mm = np.stack([-loads[:, :, 4] / safe_fz, loads[:, :, 3] / safe_fz], axis=-1) * 1000.0
    plate_cop = local_mm + PLATE_CENTERS_MM[None, :, :]
    plate_cop[~loaded] = np.nan
    w = np.where(loaded, fz, 0.0)
    wsum = w.sum(axis=-1)
    with np.errstate(invalid="ignore", divide="ignore"):
        cop = (np.nan_to_num(plate_cop) * w[:, :, None]).sum(axis=1) / wsum[:, None]
    cop[wsum <= 0.0] = np.nan
    return cop


def compensate_forces(
    t: np.ndarray,
    data: np.ndarray,
    fields: list[str] | np.ndarray,
    cal: dict[str, Any],
    *,
    track_drift: bool = True,
    lp_hz: float | None = 30.0,
    fs_hz: float = 1000.0,
    baseline_mask: np.ndarray | None = None,
) -> dict[str, np.ndarray]:
    """Compute drift-corrected, plate-inertia-compensated 6-DoF forces & CoP from raw arrays.

    Columns in `F_right_*`, `F_left_*`, `F_total_*`: `[Fx, Fy, Fz (N), Mx, My, Mz (N*m)]`.
    Columns in `accel_ms2`: `[a_sway (+right), a_surge (+front)]` in `m/s^2`.
    """
    col = {str(f): i for i, f in enumerate(fields)}
    arr = np.asarray(data, dtype=np.float64)
    t_arr = np.asarray(t, dtype=np.float64)
    ai_aux = np.column_stack([arr[:, col[ch]] for ch in AUX_CHANNELS])

    if baseline_mask is not None and int(np.sum(baseline_mask)) >= 5:
        q_mask = np.asarray(baseline_mask, dtype=bool)
    elif "state" in col:
        st = np.rint(arr[:, col["state"]]).astype(int)
        q_mask = (st != S_MOVETGT) & (st != S_RETURN)
    else:
        q_mask = np.ones(len(arr), dtype=bool)

    if track_drift and baseline_mask is None:
        base_v = estimate_quiet_drift_baseline(t_arr, ai_aux, q_mask)
    else:
        med = np.median(ai_aux[q_mask], axis=0) if int(np.sum(q_mask)) >= 5 else np.median(ai_aux, axis=0)
        base_v = np.broadcast_to(med, ai_aux.shape).copy()

    ai_d = ai_aux - base_v
    ai_filt = (
        _zero_phase_lowpass(ai_d, fs_hz=fs_hz, cutoff_hz=float(lp_hz))
        if (lp_hz is not None and float(lp_hz) > 0.0)
        else ai_d
    )
    force_lag_ms = int(cal.get("force_lag_ms", 0) or 0)
    shift_n = int(round(force_lag_ms * float(fs_hz) / 1000.0))
    if shift_n > 0 and shift_n < len(ai_filt):
        ai_aligned = np.vstack([np.zeros((shift_n, ai_filt.shape[1])), ai_filt[:-shift_n]])
    elif shift_n < 0 and (-shift_n) < len(ai_filt):
        ai_aligned = np.vstack([ai_filt[-shift_n:], np.zeros((-shift_n, ai_filt.shape[1]))])
    else:
        ai_aligned = ai_filt

    K_r = np.asarray(cal["K_right"], dtype=np.float64)
    K_l = np.asarray(cal["K_left"], dtype=np.float64)
    S = np.asarray(cal["S_ms2_per_v"], dtype=np.float64)

    F_r_raw = arr[:, [col[f"ai{i}"] for i in range(1, 7)]] * BERTEC_GAINS[None, :]
    F_l_raw = arr[:, [col[f"ai{i}"] for i in range(7, 13)]] * BERTEC_GAINS[None, :]
    F_r_art = ai_aligned @ K_r.T
    F_l_art = ai_aligned @ K_l.T
    F_r_comp = F_r_raw - F_r_art
    F_l_comp = F_l_raw - F_l_art

    return {
        "t": t_arr,
        "F_right_raw": F_r_raw,
        "F_left_raw": F_l_raw,
        "F_total_raw": F_r_raw + F_l_raw,
        "F_right_inertial": F_r_art,
        "F_left_inertial": F_l_art,
        "F_total_inertial": F_r_art + F_l_art,
        "F_right_comp": F_r_comp,
        "F_left_comp": F_l_comp,
        "F_total_comp": F_r_comp + F_l_comp,
        "cop_raw_mm": _combined_cop_mm(F_r_raw, F_l_raw),
        "cop_comp_mm": _combined_cop_mm(F_r_comp, F_l_comp),
        "accel_ms2": ai_filt @ S.T,
        "accel_raw_ms2": ai_d @ S.T,
        "accel_baseline_v": base_v,
    }


def compensate_session(
    npz_path: str | Path,
    cal_json_path: str | Path | None = None,
    *,
    track_drift: bool = True,
    lp_hz: float | None = 30.0,
) -> dict[str, Any]:
    """Load a session `.npz` and calibration `.json`, returning compensated forces, CoP, and accel.

    If `cal_json_path` is omitted, looks first in `meta_json["active_accel_cal"]`, then for
    the newest `accel_cal*.json` in the same folder as `npz_path`.
    """
    npz_p = Path(npz_path).expanduser().resolve()
    with np.load(npz_p, allow_pickle=False) as z:
        fields = [str(f) for f in z["fields"]]
        data = z["data"].astype(np.float64)
        t = z["t"].astype(np.float64) if "t" in z else data[:, fields.index("t")].astype(np.float64)
        meta = json.loads(str(z["meta_json"])) if "meta_json" in z else {}

    cal: dict[str, Any] | None = None
    cal_source = ""
    if cal_json_path is not None:
        cp = Path(cal_json_path).expanduser().resolve()
        cal = json.loads(cp.read_text(encoding="utf-8"))
        cal_source = str(cp)
    elif isinstance(meta.get("active_accel_cal"), dict) and "K_right" in meta["active_accel_cal"]:
        cal = meta["active_accel_cal"]
        cal_source = "embedded meta_json.active_accel_cal"
    else:
        cands = sorted(
            [p for p in npz_p.parent.glob("accel_cal*.json") if p.is_file()],
            key=lambda p: (p.stat().st_mtime, p.name),
        )
        if not cands:
            raise FileNotFoundError(f"No accel_cal*.json found alongside {npz_p}; pass cal_json_path explicitly.")
        cal = json.loads(cands[-1].read_text(encoding="utf-8"))
        cal_source = str(cands[-1])

    out = compensate_forces(t, data, fields, cal, track_drift=track_drift, lp_hz=lp_hz)
    out["cal_source"] = cal_source
    out["pose_lag_ms"] = int(cal.get("pose_lag_ms", 0))
    return out


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Post-hoc force-plate inertial compensation & drift removal.")
    parser.add_argument("session_npz", type=Path, help="Recorded session .npz file")
    parser.add_argument("cal_json", nargs="?", type=Path, default=None,
                        help="Optional accel_cal_*.json (auto-discovered alongside session if omitted)")
    parser.add_argument("--no-drift-track", action="store_true",
                        help="Use a single static quiet median instead of continuous drift tracking")
    parser.add_argument("--lp-hz", type=float, default=30.0,
                        help="Zero-phase accelerometer low-pass cutoff in Hz (0 to disable; default: 30)")
    parser.add_argument("--save", action="store_true",
                        help="Save compensated arrays to <session>_compensated.npz alongside input")
    args = parser.parse_args(argv)

    lp = None if args.lp_hz <= 0 else float(args.lp_hz)
    res = compensate_session(args.session_npz, args.cal_json, track_drift=not args.no_drift_track, lp_hz=lp)

    f_raw = res["F_total_raw"]
    f_cmp = res["F_total_comp"]
    drift = res["accel_baseline_v"]
    drift_span_mv = (np.max(drift, axis=0) - np.min(drift, axis=0)) * 1000.0
    print(f"Session      : {args.session_npz}")
    print(f"Calibration  : {res['cal_source']} (pose_lag_ms={res['pose_lag_ms']} ms)")
    print(f"Drift tracked: ai13={drift_span_mv[0]:.2f} mV, ai14={drift_span_mv[1]:.2f} mV, ai15={drift_span_mv[2]:.2f} mV")
    for idx, lbl in ((0, "Fx (sway)"), (1, "Fy (surge)")):
        r0 = float(np.sqrt(np.mean((f_raw[:, idx] - np.median(f_raw[:, idx]))**2)))
        r1 = float(np.sqrt(np.mean((f_cmp[:, idx] - np.median(f_cmp[:, idx]))**2)))
        p0 = float(np.max(np.abs(f_raw[:, idx] - np.median(f_raw[:, idx]))))
        p1 = float(np.max(np.abs(f_cmp[:, idx] - np.median(f_cmp[:, idx]))))
        print(f"  {lbl:10s}: RMS {r0:5.2f} -> {r1:5.2f} N | Peak {p0:5.1f} -> {p1:5.1f} N")

    if args.save:
        out_p = args.session_npz.with_name(args.session_npz.stem + "_compensated.npz")
        np.savez_compressed(
            out_p,
            t=res["t"],
            F_right_comp=res["F_right_comp"].astype(np.float32),
            F_left_comp=res["F_left_comp"].astype(np.float32),
            F_total_comp=res["F_total_comp"].astype(np.float32),
            F_total_raw=res["F_total_raw"].astype(np.float32),
            F_total_inertial=res["F_total_inertial"].astype(np.float32),
            cop_comp_mm=res["cop_comp_mm"].astype(np.float32),
            accel_ms2=res["accel_ms2"].astype(np.float32),
            accel_baseline_v=res["accel_baseline_v"].astype(np.float32),
        )
        print(f"Saved: {out_p}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
