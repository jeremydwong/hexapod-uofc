"""Demo analysis script & standalone HTML report generator for recorded hexapod `.npz` sessions.

Loads any `.npz` session saved by `hexapod-expt-run` (compact v3, legacy v2, with or without
hexapod relay and AI 13-15 accelerometer channels), computes packet/command/read drop audits,
per-trial kinematics & soft-start checks, and (when AI 13-15 are live) surge inertial
compensation, then writes:
  - Vector SVG figures (`01_session_overview.svg`, `02_trial_tracking.svg`,
    `03_drops_and_timing.svg`, and `04_inertial_compensation.svg` when AI 13-15 are active,
    `05_surge_pos_and_forces.svg` (position / Fy / Fx / absolute per-plate Fz on one shared X-axis),
    `06_calibration_and_deadweight.svg`, and `07_accel_alignment.svg` when an unloaded
    `accel_cal*.json` is available)
  - A self-contained HTML report (`<session_stem>_report.html`) with embedded base64 figures
    and interactive tables that opens directly in any browser, ending with a Calibration &
    Deadweight Validation Appendix (cal matrices, empty-plate tare, static vs. dynamic load mass,
    friction cone bounds, filter properties, and data-driven next steps).

Usage:
    uv run hexapod-expt-report path/to/session.npz
    uv run hexapod-expt-report path/to/session.npz --out-dir ~/Downloads/my_report --open
    uv run hexapod-expt-report                              # latest .npz in <Documents>/hexapod-data-shortterm/expt
"""
from __future__ import annotations

import argparse
import base64
from datetime import datetime
import html
import json
from pathlib import Path
from typing import Any
import webbrowser

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from uofc_hexa.expt import protocol, review, svg_utils

# Bertec Custom 2030 force-plate gains (matching rig/speedgoat/expt_cal.m):
# [Fx, Fy, Fz (N/V), Mx, My, Mz (N*m/V)]
BERTEC_GAINS = np.array([500.0, 500.0, 1000.0, 150.0, 100.0, 75.0], dtype=np.float64)
try:  # Same Fz sign convention as accel_cal.apply_plate_inertial_compensation
    from uofc_hexa.expt.forces import FZ_SIGN as _FZ_SIGN
except Exception:  # pragma: no cover - forces.py always ships with the package
    _FZ_SIGN = 1.0
G_MS2 = 9.80665


def _smooth(x: np.ndarray, win: int = 21) -> np.ndarray:
    if win <= 1 or len(x) < win:
        return np.asarray(x, dtype=np.float64).copy()
    k = np.ones(win, dtype=np.float64) / float(win)
    return np.convolve(np.asarray(x, dtype=np.float64), k, mode="same")


def _debounced_events(ev: np.ndarray, mask: int, min_gap_samples: int = 100) -> np.ndarray:
    raw = np.flatnonzero((ev & mask) != 0)
    out: list[int] = []
    for idx in raw:
        if not out or int(idx) - out[-1] > min_gap_samples:
            out.append(int(idx))
    return np.asarray(out, dtype=int)


def _b64_svg(path: Path) -> str:
    return base64.b64encode(path.read_bytes()).decode("ascii")


def _safe_float(val: Any, default: float = float("nan")) -> float:
    try:
        v = float(val)
        return v if np.isfinite(v) else default
    except (TypeError, ValueError):
        return default


def _extract_home_xyz_mm(meta: dict[str, Any]) -> np.ndarray:
    """Read `[sway, surge, heave]` mm home pose from relay_rt / session / protocol meta (default zeros)."""
    rt_relay = ((meta.get("rt_info") or {}).get("relay_worker") or {}) if isinstance(meta, dict) else {}
    proto_meta = (meta.get("protocol") or {}) if isinstance(meta, dict) else {}
    for cand in (
        rt_relay.get("home_xyz_mm") if isinstance(rt_relay, dict) else None,
        meta.get("home_xyz_mm") if isinstance(meta, dict) else None,
        proto_meta.get("home_xyz_mm") if isinstance(proto_meta, dict) else None,
    ):
        if isinstance(cand, (list, tuple, np.ndarray)) and len(cand) == 3:
            try:
                arr = np.asarray(cand, dtype=np.float64)
                if np.all(np.isfinite(arr)):
                    return arr
            except (TypeError, ValueError):
                pass
    return np.zeros(3, dtype=np.float64)


def analyze_session(npz_path: str | Path) -> dict[str, Any]:
    """Load a recorded `.npz` session and compute drop audits, trial kinematics, and AI 13-15 analysis."""
    path = Path(npz_path).expanduser().resolve()
    if not path.is_file():
        raise FileNotFoundError(f"Session file not found: {path}")

    z = np.load(path, allow_pickle=False)
    fields = [str(f) for f in z["fields"]]
    col = {f: i for i, f in enumerate(fields)}
    data = z["data"].astype(np.float64)
    t = z["t"].astype(np.float64) if "t" in z else data[:, col["t"]].astype(np.float64)
    seq = z["seq"].astype(np.float64) if "seq" in z else data[:, col["seq"]].astype(np.float64)
    host_t = z["host_t"].astype(np.float64) if "host_t" in z else t.copy()
    t_rel = t - t[0] if len(t) else np.zeros(0, dtype=np.float64)
    meta = json.loads(str(z["meta_json"])) if "meta_json" in z else {}
    stats_meta = meta.get("stats") or {}

    n_samples = len(t)
    duration_s = float(t[-1] - t[0]) if n_samples > 1 else 0.0

    # CoP (mm)
    if "cop_mm" in z and len(z["cop_mm"]) == n_samples:
        cop_mm = z["cop_mm"].astype(np.float64)
    else:
        cop_mm = np.column_stack([data[:, col["cop_x"]], data[:, col["cop_y"]]])

    # Aligned 1 kHz pose & cmd (if hexapod relay ran)
    home_xyz = _extract_home_xyz_mm(meta)
    has_pose = "pose_1khz_mm" in z and len(z["pose_1khz_mm"]) == n_samples
    has_cmd_1k = "cmd_1khz_mm" in z and len(z["cmd_1khz_mm"]) == n_samples
    cmd_1k = z["cmd_1khz_mm"].astype(np.float64) if has_cmd_1k else np.column_stack([
        data[:, col["sp_sway"]], data[:, col["sp_surge"]], data[:, col["sp_heave"]]
    ])
    pose_1k = z["pose_1khz_mm"].astype(np.float64) if has_pose else np.full((n_samples, 3), np.nan)
    pose_rel_1k = pose_1k - home_xyz[None, :]
    cmd_rel_1k = (cmd_1k - home_xyz[None, :]) if has_cmd_1k else cmd_1k.copy()
    rpy_deg = (
        np.rad2deg(z["rpy_1khz_rad"].astype(np.float64))
        if ("rpy_1khz_rad" in z and len(z["rpy_1khz_rad"]) == n_samples)
        else np.full((n_samples, 3), np.nan)
    )

    # Raw relay stream
    has_relay = "relay" in z and len(z["relay"]) > 1 and "relay_fields" in z
    relay = z["relay"].astype(np.float64) if has_relay else np.zeros((0, 0), dtype=np.float64)
    rfields = [str(f) for f in z["relay_fields"]] if has_relay else []
    rcol = {f: i for i, f in enumerate(rfields)}

    # ── 1. Drop & Timing Audit ─────────────────────────────────────────────
    dseq = np.diff(seq) if n_samples > 1 else np.zeros(0)
    seq_gap_idx = np.flatnonzero(dseq != 1)
    missing_sg_trim = int(np.sum(dseq[seq_gap_idx] - 1)) if len(seq_gap_idx) else 0
    dt_host_ms = np.diff(host_t) * 1000.0 if n_samples > 1 else np.zeros(0)
    host_ok_drops = int(np.sum(data[:, col["host_ok"]] < 0.5)) if "host_ok" in col else 0
    n_rejected_max = int(np.max(data[:, col["n_rejected"]])) if ("n_rejected" in col and n_samples) else 0

    cmd_intervals_ms = np.zeros(0, dtype=np.float64)
    cmd_updates_n = 0
    cmd_skipped = 0
    cmd_gaps_25 = 0
    if "cmd_seq" in col and n_samples > 1:
        dcmd = np.diff(data[:, col["cmd_seq"]])
        upd = np.flatnonzero(dcmd > 0)
        cmd_updates_n = int(len(upd))
        if cmd_updates_n > 0:
            jumps = dcmd[upd]
            cmd_skipped = int(np.sum(jumps[jumps > 1] - 1))
        if cmd_updates_n > 1:
            cmd_intervals_ms = np.diff(t[upd]) * 1000.0
            cmd_gaps_25 = int(np.sum(cmd_intervals_ms > 25.0))

    rdt_ms = np.zeros(0, dtype=np.float64)
    relay_stalls_25 = 0
    relay_read_errs = 0
    dev_state_counts: dict[str, int] = {}
    read_update_ms = np.zeros(0, dtype=np.float64)
    if has_relay:
        rt = relay[:, rcol["t"]]
        rdt_ms = np.diff(rt) * 1000.0
        relay_stalls_25 = int(np.sum(rdt_ms > 25.0))
        if "read_err" in rcol:
            relay_read_errs = int(np.sum(relay[:, rcol["read_err"]] != 0))
        if "dev_state" in rcol:
            uniq, cnts = np.unique(relay[:, rcol["dev_state"]].astype(int), return_counts=True)
            dev_state_counts = {hex(int(u)): int(c) for u, c in zip(uniq, cnts)}
        if all(k in rcol for k in ("act_sway", "act_surge", "act_heave", "cmd_sway", "cmd_surge", "cmd_heave")):
            act_r = np.column_stack([relay[:, rcol["act_sway"]], relay[:, rcol["act_surge"]], relay[:, rcol["act_heave"]]])
            cmd_r = np.column_stack([relay[:, rcol["cmd_sway"]], relay[:, rcol["cmd_surge"]], relay[:, rcol["cmd_heave"]]])
            chg = np.flatnonzero(np.any(np.abs(np.diff(act_r, axis=0)) > 1e-6, axis=1)) + 1
            spd = np.linalg.norm(np.diff(cmd_r, axis=0), axis=1) / np.maximum(np.diff(rt), 1e-4)
            mv_chg = [int(i) for i in chg if (i - 1) < len(spd) and spd[i - 1] > 10.0]
            if len(mv_chg) > 2:
                raw_mv = np.diff(rt[mv_chg]) * 1000.0
                read_update_ms = raw_mv[raw_mv < 500.0]

    drops = {
        "full_packets_received": int(stats_meta.get("packets_received", n_samples)),
        "full_packets_lost": int(stats_meta.get("packets_lost", missing_sg_trim)),
        "full_seq_gaps": int(stats_meta.get("seq_gap_count", len(seq_gap_idx))),
        "full_effective_hz": _safe_float(stats_meta.get("effective_hz"), 1000.0),
        "trim_samples": n_samples,
        "trim_missing_sg": missing_sg_trim,
        "host_dt_mean_ms": float(np.mean(dt_host_ms)) if len(dt_host_ms) else 0.0,
        "host_dt_p99_ms": float(np.percentile(dt_host_ms, 99)) if len(dt_host_ms) else 0.0,
        "host_dt_max_ms": float(np.max(dt_host_ms)) if len(dt_host_ms) else 0.0,
        "cmd_updates": cmd_updates_n,
        "cmd_skipped": cmd_skipped,
        "cmd_interval_mean_ms": float(np.mean(cmd_intervals_ms)) if len(cmd_intervals_ms) else 0.0,
        "cmd_interval_max_ms": float(np.max(cmd_intervals_ms)) if len(cmd_intervals_ms) else 0.0,
        "cmd_gaps_over_25ms": cmd_gaps_25,
        "host_ok_drops": host_ok_drops,
        "n_rejected_max": n_rejected_max,
        "has_relay": has_relay,
        "full_relay_rows": int(stats_meta.get("relay_rows", len(relay))),
        "full_relay_stalls": int(stats_meta.get("relay_stalls", relay_stalls_25)),
        "full_relay_read_errors": int(stats_meta.get("relay_read_errors", relay_read_errs)),
        "trim_relay_rows": int(len(relay)),
        "relay_dt_mean_ms": float(np.mean(rdt_ms)) if len(rdt_ms) else 0.0,
        "relay_dt_p99_ms": float(np.percentile(rdt_ms, 99)) if len(rdt_ms) else 0.0,
        "relay_dt_max_ms": float(np.max(rdt_ms)) if len(rdt_ms) else 0.0,
        "relay_stalls_25ms": relay_stalls_25,
        "relay_read_errors": relay_read_errs,
        "dev_state_counts": dev_state_counts,
        "pose_update_median_ms": float(np.median(read_update_ms)) if len(read_update_ms) else float("nan"),
        "pose_update_max_ms": float(np.max(read_update_ms)) if len(read_update_ms) else float("nan"),
        "dt_host_ms": dt_host_ms,
        "cmd_intervals_ms": cmd_intervals_ms,
        "rdt_ms": rdt_ms,
        "read_update_ms": read_update_ms,
    }

    # ── 2. Forces & Trials ─────────────────────────────────────────────────
    F_r = data[:, [col[f"ai{i}"] for i in range(1, 7)]] * BERTEC_GAINS[None, :]
    F_l = data[:, [col[f"ai{i}"] for i in range(7, 13)]] * BERTEC_GAINS[None, :]
    F_tot = F_r + F_l
    fz_median_N = float(np.median(data[:, col["fz_total"]])) if "fz_total" in col else float(np.median(F_tot[:, 2]))

    ev = data[:, col["events"]].astype(int) if "events" in col else np.zeros(n_samples, dtype=int)
    st_arr = np.rint(data[:, col["state"]]).astype(int) if "state" in col else np.zeros(n_samples, dtype=int)
    tr_arr = np.rint(data[:, col["trial"]]).astype(int) if "trial" in col else np.zeros(n_samples, dtype=int)
    onsets = _debounced_events(ev, 1, 100)
    sp_sw, sp_su = data[:, col["sp_sway"]], data[:, col["sp_surge"]]
    act_sw, act_su = pose_rel_1k[:, 0], pose_rel_1k[:, 1]
    wake_detected = bool(np.nanmax(cmd_rel_1k[:, 2]) > 1.0) if n_samples else False

    trials_info: list[dict[str, Any]] = []
    for k, oi in enumerate(onsets):
        arrs = np.flatnonzero((ev[oi:] & 2) != 0)
        ai = oi + int(arrs[0]) if len(arrs) else min(n_samples - 1, oi + 600)
        # Segment trial end on WAIT_COP exit (state leaves {MOVETGT=2, WAIT_COP=3} or trial increments),
        # working identically for both return_always (S_RETURN) and return_stationkeep (no S_RETURN).
        oi_tr = int(tr_arr[oi]) if n_samples else 0
        post_st = st_arr[oi:]
        post_tr = tr_arr[oi:]
        in_act = (post_st == 2) | (post_st == 3)
        if oi_tr > 0:
            in_act = in_act & (post_tr == oi_tr)
        exits = np.flatnonzero(~in_act)
        wait_exit_idx = (oi + int(exits[0])) if len(exits) else (n_samples - 1)
        recovery_s = float(t[wait_exit_idx] - t[ai]) if wait_exit_idx >= ai else float("nan")
        dur_ms = float((t[ai] - t[oi]) * 1000.0)
        d_su = float(sp_su[ai] - sp_su[oi])
        d_sw = float(sp_sw[ai] - sp_sw[oi])
        axis_name = "surge" if abs(d_su) >= abs(d_sw) else "sway"
        sp_ax = sp_su if axis_name == "surge" else sp_sw
        act_ax = act_su if axis_name == "surge" else act_sw
        dist_mm = d_su if axis_name == "surge" else d_sw
        check_end = min(n_samples - 1, ai + 250)
        if wait_exit_idx > ai:
            check_end = min(check_end, wait_exit_idx - 1)
        check_i = max(ai, check_end)
        arr_err_mm = float(abs(sp_ax[check_i] - act_ax[check_i])) if has_pose and np.isfinite(act_ax[check_i]) else float("nan")

        win = slice(oi, min(n_samples, oi + 2500))
        lag10 = lag50 = max_roll = max_pitch = float("nan")
        if has_pose and abs(dist_mm) > 5.0:
            sgn = float(np.sign(dist_mm))
            rel_sp = (sp_ax[win] - sp_ax[oi]) * sgn
            rel_act = (act_ax[win] - act_ax[oi]) * sgn
            i10s = np.flatnonzero(rel_sp >= 0.1 * abs(dist_mm))
            i10a = np.flatnonzero(rel_act >= 0.1 * abs(dist_mm))
            i50s = np.flatnonzero(rel_sp >= 0.5 * abs(dist_mm))
            i50a = np.flatnonzero(rel_act >= 0.5 * abs(dist_mm))
            if len(i10s) and len(i10a):
                lag10 = float((t[oi + int(i10a[0])] - t[oi + int(i10s[0])]) * 1000.0)
            if len(i50s) and len(i50a):
                lag50 = float((t[oi + int(i50a[0])] - t[oi + int(i50s[0])]) * 1000.0)
            if np.any(np.isfinite(rpy_deg[win, 0])):
                max_roll = float(np.nanmax(np.abs(rpy_deg[win, 0])))
                max_pitch = float(np.nanmax(np.abs(rpy_deg[win, 1])))

        soft_start = bool(np.isfinite(arr_err_mm) and arr_err_mm > 10.0)
        trials_info.append({
            "trial": k + 1,
            "onset_idx": int(oi),
            "wait_exit_idx": int(wait_exit_idx),
            "onset_s": float(t_rel[oi]),
            "axis": axis_name,
            "distance_mm": dist_mm,
            "duration_ms": dur_ms,
            "recovery_s": recovery_s,
            "lag10_ms": lag10,
            "lag50_ms": lag50,
            "arr_err_mm": arr_err_mm,
            "max_roll_deg": max_roll,
            "max_pitch_deg": max_pitch,
            "soft_start": soft_start,
        })

    # ── 3. Trial-Aligned Epochs (-200..+1200 ms) ───────────────────────────
    pre_n, post_n = 200, 1200
    t_ep_ms = np.arange(-pre_n, post_n, dtype=np.float64)
    valid_onsets = [ti for ti in trials_info if ti["onset_idx"] >= pre_n and ti["onset_idx"] + post_n <= n_samples]

    epochs: dict[str, np.ndarray] = {}
    if valid_onsets:
        idxs = [ti["onset_idx"] for ti in valid_onsets]
        epochs["sp_surge"] = np.array([sp_su[oi - pre_n : oi + post_n] - sp_su[oi] for oi in idxs])
        epochs["act_surge"] = np.array([act_su[oi - pre_n : oi + post_n] - act_su[oi] for oi in idxs])
        epochs["sp_sway"] = np.array([sp_sw[oi - pre_n : oi + post_n] - sp_sw[oi] for oi in idxs])
        epochs["act_sway"] = np.array([act_sw[oi - pre_n : oi + post_n] - act_sw[oi] for oi in idxs])
        epochs["roll_deg"] = np.array([rpy_deg[oi - pre_n : oi + post_n, 0] for oi in idxs])
        epochs["pitch_deg"] = np.array([rpy_deg[oi - pre_n : oi + post_n, 1] for oi in idxs])
        epochs["fy"] = np.array([F_tot[oi - pre_n : oi + post_n, 1] - np.mean(F_tot[oi - pre_n : oi, 1]) for oi in idxs])
        epochs["fx"] = np.array([F_tot[oi - pre_n : oi + post_n, 0] - np.mean(F_tot[oi - pre_n : oi, 0]) for oi in idxs])
        epochs["cop_y"] = np.array([cop_mm[oi - pre_n : oi + post_n, 1] - np.nanmean(cop_mm[oi - pre_n : oi, 1]) for oi in idxs])
        epochs["cop_x"] = np.array([cop_mm[oi - pre_n : oi + post_n, 0] - np.nanmean(cop_mm[oi - pre_n : oi, 0]) for oi in idxs])

    # ── 4. Auxiliary AI 13-15 Accelerometer & Surge Inertial Compensation ──
    inertial: dict[str, Any] = {"available": False, "channels": {}, "warnings": []}
    if all(ch in col for ch in ("ai13", "ai14", "ai15")) and n_samples > 200:
        ai_aux = {ch: data[:, col[ch]] for ch in ("ai13", "ai14", "ai15")}
        live_chs = [ch for ch, arr in ai_aux.items() if float(np.std(arr)) > 1e-4]
        if live_chs:
            st = data[:, col["state"]].astype(int)
            still = ((st == 0) | (st == 1) | (st == 3) | (st == 5)) & (np.abs(cmd_rel_1k[:, 2]) < 0.1)
            if int(np.sum(still)) < 200:
                still = np.ones(n_samples, dtype=bool)

            a_cmd = _smooth(np.gradient(np.gradient(sp_su / 1000.0, 0.001), 0.001), 15)
            active = _smooth(((st == 2) | (st == 4)).astype(float), 400) > 0.01
            if int(np.sum(active)) < 100:
                active = np.ones(n_samples, dtype=bool)

            best_ch = None
            best_r = -1.0
            best_lag = 0
            best_sens = float("nan")
            detrended: dict[str, np.ndarray] = {}

            for ch in ("ai13", "ai14", "ai15"):
                sig = ai_aux[ch]
                poly = np.polyfit(t_rel[still], sig[still], 1)
                dt_sig = sig - np.polyval(poly, t_rel)
                detrended[ch] = dt_sig
                dt_s = _smooth(dt_sig, 21)
                quiet_rms_mv = float(np.std(dt_sig[still]) * 1000.0)
                base_v = float(np.median(sig[still]))
                drift_mv_min = float(poly[0] * 60.0 * 1000.0)
                sig_min, sig_max = float(np.min(sig)), float(np.max(sig))

                # Flag rail/spike issues automatically
                warn = ""
                if base_v > 2.95 or base_v < -4.95:
                    warn = f"Near supply rail ({base_v:+.2f} V) — check wiring/clipping"
                    inertial["warnings"].append(f"{ch}: {warn}")
                elif abs(drift_mv_min) > 8.0:
                    warn = f"Slow drift ({drift_mv_min:+.1f} mV/min) — per-trial baseline subtraction applied"

                # Cross-correlate with commanded surge acceleration (-20..+150 ms)
                r_peak, lag_peak = 0.0, 0
                if float(np.std(a_cmd[active])) > 1e-4 and float(np.std(dt_s[active])) > 1e-6:
                    x = a_cmd - np.mean(a_cmd)
                    y = dt_s - np.mean(dt_s)
                    for lag in range(-20, 151, 2):
                        if lag >= 0:
                            c = float(np.corrcoef(x[: n_samples - lag], y[lag:])[0, 1])
                        else:
                            c = float(np.corrcoef(x[-lag:], y[: n_samples + lag])[0, 1])
                        if np.isfinite(c) and abs(c) > abs(r_peak):
                            r_peak, lag_peak = c, lag
                    # Refine ±3 ms around lag_peak at 1 ms resolution
                    for lag in range(max(-20, lag_peak - 3), min(150, lag_peak + 4)):
                        if lag >= 0:
                            c = float(np.corrcoef(x[: n_samples - lag], y[lag:])[0, 1])
                        else:
                            c = float(np.corrcoef(x[-lag:], y[: n_samples + lag])[0, 1])
                        if np.isfinite(c) and abs(c) > abs(r_peak):
                            r_peak, lag_peak = c, lag

                inertial["channels"][ch] = {
                    "baseline_v": base_v,
                    "quiet_rms_mv": quiet_rms_mv,
                    "drift_mv_min": drift_mv_min,
                    "min_v": sig_min,
                    "max_v": sig_max,
                    "r_vs_surge_cmd": r_peak,
                    "lag_ms": lag_peak,
                    "note": warn or ("Primary surge axis" if abs(r_peak) > 0.5 else "Orthogonal / vibration"),
                }
                if abs(r_peak) > best_r:
                    best_r = abs(r_peak)
                    best_ch = ch
                    best_lag = lag_peak

            if best_ch is not None:
                a_cmd_lag = np.zeros_like(a_cmd)
                if best_lag > 0:
                    a_cmd_lag[best_lag:] = a_cmd[:-best_lag]
                elif best_lag < 0:
                    a_cmd_lag[:best_lag] = a_cmd[-best_lag:]
                else:
                    a_cmd_lag[:] = a_cmd
                dom_s = _smooth(detrended[best_ch], 21)
                denom = float(np.dot(a_cmd_lag[active], a_cmd_lag[active]))
                best_sens = float(np.dot(a_cmd_lag[active], dom_s[active]) / denom) if denom > 1e-9 else float("nan")
                r_active = float(np.corrcoef(a_cmd_lag[active], dom_s[active])[0, 1]) if denom > 1e-9 else float("nan")

                # Trial-averaged surge inertial compensation (for positive surge trials, or all surge trials sign-aligned!)
                surge_trials = [ti for ti in valid_onsets if ti["axis"] == "surge" and abs(ti["distance_mm"]) > 5.0]
                comp: dict[str, Any] = {}
                if surge_trials:
                    ep_aux = {}
                    for ch in ("ai13", "ai14", "ai15"):
                        sig = ai_aux[ch]
                        ep_aux[ch] = np.array([
                            (sig[ti["onset_idx"] - pre_n : ti["onset_idx"] + post_n] - np.mean(sig[ti["onset_idx"] - pre_n : ti["onset_idx"]]))
                            * np.sign(ti["distance_mm"])
                            for ti in surge_trials
                        ])
                    ep_fy_s = np.array([
                        (F_tot[ti["onset_idx"] - pre_n : ti["onset_idx"] + post_n, 1] - np.mean(F_tot[ti["onset_idx"] - pre_n : ti["onset_idx"], 1]))
                        * np.sign(ti["distance_mm"])
                        for ti in surge_trials
                    ])
                    ep_acmd_s = np.array([
                        a_cmd[ti["onset_idx"] - pre_n : ti["onset_idx"] + post_n] * np.sign(ti["distance_mm"])
                        for ti in surge_trials
                    ])

                    m_dom = _smooth(ep_aux[best_ch].mean(axis=0), 21)
                    other_horiz = [c for c in ("ai13", "ai14", "ai15") if c != best_ch and inertial["channels"][c]["baseline_v"] < 2.95]
                    m_orth = _smooth(ep_aux[other_horiz[0]].mean(axis=0), 21) if other_horiz else np.zeros_like(m_dom)
                    m_fy = _smooth(ep_fy_s.mean(axis=0), 21)
                    m_acmd = ep_acmd_s.mean(axis=0)

                    w_early = (t_ep_ms >= 50.0) & (t_ep_ms <= 180.0)
                    w_pert = (t_ep_ms >= 0.0) & (t_ep_ms <= 650.0)
                    k_early = float(np.dot(m_dom[w_early], m_fy[w_early]) / max(np.dot(m_dom[w_early], m_dom[w_early]), 1e-12))
                    k_full = float(np.dot(m_dom[w_pert], m_fy[w_pert]) / max(np.dot(m_dom[w_pert], m_dom[w_pert]), 1e-12))
                    norm_h = np.sqrt(m_dom**2 + m_orth**2) * np.sign(m_dom)
                    k_norm = float(np.dot(norm_h[w_pert], m_fy[w_pert]) / max(np.dot(norm_h[w_pert], norm_h[w_pert]), 1e-12))

                    fy_early = m_fy - k_early * m_dom
                    fy_full = m_fy - k_full * m_dom
                    fy_norm = m_fy - k_norm * norm_h

                    rms_raw_e = float(np.sqrt(np.mean(m_fy[w_early]**2)))
                    rms_raw_p = float(np.sqrt(np.mean(m_fy[w_pert]**2)))
                    rms_e_e = float(np.sqrt(np.mean(fy_early[w_early]**2)))
                    rms_e_p = float(np.sqrt(np.mean(fy_early[w_pert]**2)))
                    rms_f_e = float(np.sqrt(np.mean(fy_full[w_early]**2)))
                    rms_f_p = float(np.sqrt(np.mean(fy_full[w_pert]**2)))
                    rms_n_e = float(np.sqrt(np.mean(fy_norm[w_early]**2)))
                    rms_n_p = float(np.sqrt(np.mean(fy_norm[w_pert]**2)))

                    comp = {
                        "n_surge_trials": len(surge_trials),
                        "k_early_n_per_v": k_early,
                        "m_eff_early_kg": abs(k_early * best_sens) if np.isfinite(best_sens) else float("nan"),
                        "k_full_n_per_v": k_full,
                        "m_eff_full_kg": abs(k_full * best_sens) if np.isfinite(best_sens) else float("nan"),
                        "k_norm_n_per_v": k_norm,
                        "rms_raw_early": rms_raw_e,
                        "rms_raw_full": rms_raw_p,
                        "rms_early_fit_early": rms_e_e,
                        "rms_early_fit_full": rms_e_p,
                        "reduction_early_pct": (1.0 - rms_e_e / max(rms_raw_e, 1e-9)) * 100.0,
                        "rms_full_fit_early": rms_f_e,
                        "rms_full_fit_full": rms_f_p,
                        "reduction_full_pct": (1.0 - rms_f_p / max(rms_raw_p, 1e-9)) * 100.0,
                        "rms_norm_fit_early": rms_n_e,
                        "rms_norm_fit_full": rms_n_p,
                        "m_ai": {ch: _smooth(ep_aux[ch].mean(axis=0), 21) for ch in ("ai13", "ai14", "ai15")},
                        "m_acmd": m_acmd,
                        "m_fy": m_fy,
                        "fy_early": fy_early,
                        "fy_full": fy_full,
                        "fy_norm": fy_norm,
                        "ep_fy_s": ep_fy_s,
                        "ep_dom": ep_aux[best_ch],
                    }

                ao1_high = float(np.mean(data[:, col["ao1"]] > 2.5)) if "ao1" in col else 0.0
                ao2_pulses = int(np.sum(np.diff((data[:, col["ao2"]] > 2.5).astype(int)) == 1)) if "ao2" in col else 0
                inertial.update({
                    "available": True,
                    "surge_channel": best_ch,
                    "lag_ms": best_lag,
                    "r_active": r_active,
                    "sens_mv_per_ms2": best_sens * 1000.0 if np.isfinite(best_sens) else float("nan"),
                    "sens_mv_per_g": best_sens * 9.81 * 1000.0 if np.isfinite(best_sens) else float("nan"),
                    "ai_raw": ai_aux,
                    "detrended_dom": dom_s,
                    "a_cmd_lag": a_cmd_lag,
                    "ao1": data[:, col["ao1"]] if "ao1" in col else None,
                    "ao2": data[:, col["ao2"]] if "ao2" in col else None,
                    "ao1_high_frac": ao1_high,
                    "ao2_pulses": ao2_pulses,
                    "comp": comp,
                })

    proto_builder = ((meta.get("protocol") or {}).get("builder") or {}) if isinstance(meta, dict) else {}
    stationkeep_stats = proto_builder.get("stationkeep_stats") if isinstance(proto_builder, dict) else None

    return {
        "path": path,
        "stem": path.stem,
        "size_mb": path.stat().st_size / 1e6,
        "meta": meta,
        "home_xyz_mm": [float(v) for v in home_xyz],
        "stationkeep_stats": stationkeep_stats if isinstance(stationkeep_stats, dict) else None,
        "subject": meta.get("subject") or {},
        "protocol_name": str(meta.get("name") or path.stem),
        "t": t,
        "t_rel": t_rel,
        "duration_s": duration_s,
        "col": col,
        "data": data,
        "cop_mm": cop_mm,
        "cmd_1k": cmd_1k,
        "cmd_rel_1k": cmd_rel_1k,
        "pose_1k": pose_1k,
        "pose_rel_1k": pose_rel_1k,
        "rpy_deg": rpy_deg,
        "has_pose": has_pose,
        "relay": relay,
        "rcol": rcol,
        "F_r": F_r,
        "F_l": F_l,
        "F_tot": F_tot,
        "fz_median_N": fz_median_N,
        "wake_detected": wake_detected,
        "drops": drops,
        "trials": trials_info,
        "t_ep_ms": t_ep_ms,
        "valid_onsets": valid_onsets,
        "epochs": epochs,
        "inertial": inertial,
    }


def _plot_overview(res: dict[str, Any], out_svg: Path) -> Path:
    tr = res["t_rel"]
    col = res["col"]
    data = res["data"]
    fig, axes = plt.subplots(4, 1, figsize=(12.5, 9.6), sharex=True)
    fig.suptitle(f"Session Overview — {res['stem']}", fontsize=13, fontweight="bold")

    ax = axes[0]
    pose_rel = res.get("pose_rel_1k", res["pose_1k"])
    cmd_rel = res.get("cmd_rel_1k", res["cmd_1k"])
    ax.plot(tr, data[:, col["sp_surge"]], lw=1.4, color="#2563eb", label="Cmd surge (SG)")
    if res["has_pose"]:
        ax.plot(tr, pose_rel[:, 1], lw=1.2, color="#ef4444", label="Act surge − home (SDK)")
    if float(np.max(np.abs(data[:, col["sp_sway"]]))) > 1.0:
        ax.plot(tr, data[:, col["sp_sway"]], lw=1.1, ls=":", color="#0891b2", label="Cmd sway (SG)")
        if res["has_pose"]:
            ax.plot(tr, pose_rel[:, 0], lw=1.0, ls=":", color="#f97316", label="Act sway − home (SDK)")
    if res["wake_detected"]:
        ax.plot(tr, cmd_rel[:, 2] * 5.0, lw=1.0, ls="--", color="#10b981", label="Wake heave ×5 (mm)")
    for ti in res["trials"]:
        ax.axvline(ti["onset_s"], color="#94a3b8", ls=":", lw=0.8)
    ax.set_ylabel("Position (mm)")
    ax.legend(loc="upper right", fontsize=8, ncol=3)
    ax.grid(True, alpha=0.3)

    ax = axes[1]
    ax.plot(tr, _smooth(res["F_tot"][:, 1], 11), lw=1.1, color="#dc2626", label="Fy_tot (AP shear)")
    ax.plot(tr, _smooth(res["F_tot"][:, 0], 11), lw=1.0, color="#2563eb", alpha=0.8, label="Fx_tot (ML shear)")
    ax.set_ylabel("Shear Force (N)")
    ax2 = ax.twinx()
    ax2.plot(tr, _smooth(res["F_tot"][:, 2], 15), lw=0.8, color="#64748b", alpha=0.45, label="Fz_tot (Vert)")
    ax2.set_ylabel("Fz (N)", color="#64748b")
    ax.legend(loc="upper left", fontsize=8)
    ax.grid(True, alpha=0.3)

    ax = axes[2]
    ax.plot(tr, res["cop_mm"][:, 1], lw=1.1, color="#7c3aed", label="CoP AP (y)")
    ax.plot(tr, res["cop_mm"][:, 0], lw=1.0, color="#0891b2", alpha=0.85, label="CoP ML (x)")
    ax.set_ylabel("CoP (mm)")
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(True, alpha=0.3)

    ax = axes[3]
    drops = res["drops"]
    if drops["has_relay"] and len(drops["rdt_ms"]):
        rt = res["relay"][:, res["rcol"]["t"]]
        rt_rel = rt[1:] - rt[0]
        ax.plot(rt_rel, drops["rdt_ms"], lw=0.9, color="#0f766e",
                label=f"Relay dt (mean {drops['relay_dt_mean_ms']:.2f} ms, max {drops['relay_dt_max_ms']:.2f} ms)")
        ax.axhline(10.0, color="#64748b", ls="--", lw=0.8)
        ax.axhline(25.0, color="#ef4444", ls=":", lw=1.0, label="Stall threshold (25 ms)")
        ax.set_ylim(0, max(30.0, drops["relay_dt_max_ms"] * 1.15))
        ax.set_ylabel("Relay dt (ms)")
    else:
        ax.plot(tr[1:], drops["dt_host_ms"], lw=0.8, color="#0f766e", label="Host RX dt (ms)")
        ax.set_ylabel("Host RX dt (ms)")
    ax.set_xlabel("Session time (s)")
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(True, alpha=0.3)

    plt.tight_layout(rect=[0, 0, 1, 0.96])
    saved, _ = svg_utils.save_svg(fig, out_svg)
    plt.close(fig)
    return saved


def _plot_trial_tracking(res: dict[str, Any], out_svg: Path) -> Path:
    t_ep = res["t_ep_ms"]
    ep = res["epochs"]
    valid = res["valid_onsets"]
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 8.2), sharex=True)
    fig.suptitle(f"Trial-Aligned Tracking, Tilt, Shear Forces & CoP (N = {len(valid)})", fontsize=13, fontweight="bold")

    if not valid:
        for ax in axes.ravel():
            ax.text(0.5, 0.5, "No complete trials in recording window", ha="center", va="center", transform=ax.transAxes)
        plt.tight_layout(rect=[0, 0, 1, 0.95])
        saved, _ = svg_utils.save_svg(fig, out_svg)
        plt.close(fig)
        return saved

    # Determine dominant perturbation axis
    n_surge = sum(1 for ti in valid if ti["axis"] == "surge")
    dom_ax = "surge" if n_surge >= len(valid) / 2 else "sway"
    sp_arr = ep[f"sp_{dom_ax}"]
    act_arr = ep[f"act_{dom_ax}"]

    # Panel 1: Tracking (highlight Trial 1 & any soft-starts)
    ax = axes[0, 0]
    ax.set_title(f"Platform {dom_ax.title()} Tracking (Trial 1 & Soft-Start Check)", fontsize=10, fontweight="bold")
    for i, ti in enumerate(valid):
        ax.plot(t_ep, sp_arr[i], lw=1.2, ls="--", color="#0f172a", alpha=0.45, label="Cmd setpoint" if i == 0 else None)
        if res["has_pose"]:
            if ti["soft_start"]:
                ax.plot(t_ep, act_arr[i], lw=2.0, color="#dc2626", label=f"T{ti['trial']} [SOFT-START]" if i == 0 else None)
            elif ti["trial"] == 1:
                ax.plot(t_ep, act_arr[i], lw=2.0, color="#ef4444", label="Trial 1 (act)")
            else:
                ax.plot(t_ep, act_arr[i], lw=1.1, color="#2563eb", alpha=0.6, label="Trials 2+ (act)" if i == 1 else None)
    ax.axvline(0, color="#64748b", ls=":", lw=0.9)
    ax.set_ylabel("Displacement (mm)")
    ax.legend(loc="best", fontsize=8)
    ax.grid(True, alpha=0.3)

    # Panel 2: Transient Roll & Pitch
    ax = axes[0, 1]
    ax.set_title("Transient Platform Tilt (Roll & Pitch)", fontsize=10, fontweight="bold")
    if res["has_pose"] and np.any(np.isfinite(ep["roll_deg"])):
        for i in range(len(valid)):
            ax.plot(t_ep, ep["pitch_deg"][i], lw=0.9, color="#dc2626", alpha=0.55, label="Pitch (deg)" if i == 0 else None)
            ax.plot(t_ep, ep["roll_deg"][i], lw=0.9, color="#2563eb", alpha=0.55, label="Roll (deg)" if i == 0 else None)
        ax.axhline(0, color="#64748b", lw=0.7)
    else:
        ax.text(0.5, 0.5, "No hexapod pose readback", ha="center", va="center", transform=ax.transAxes)
    ax.axvline(0, color="#64748b", ls=":", lw=0.9)
    ax.set_ylabel("Angle (deg)")
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(True, alpha=0.3)

    # Panel 3: AP & ML Shear Forces (Mean ± SD + individual)
    ax = axes[1, 0]
    ax.set_title("Shear Forces (AP Fy & ML Fx, Individual + Mean ± SD)", fontsize=10, fontweight="bold")
    fy_sm = np.array([_smooth(row, 15) for row in ep["fy"]])
    fx_sm = np.array([_smooth(row, 15) for row in ep["fx"]])
    for i in range(len(valid)):
        ax.plot(t_ep, fy_sm[i], lw=0.7, color="#ef4444", alpha=0.35)
    m_fy, s_fy = np.mean(fy_sm, axis=0), np.std(fy_sm, axis=0)
    m_fx, s_fx = np.mean(fx_sm, axis=0), np.std(fx_sm, axis=0)
    ax.fill_between(t_ep, m_fy - s_fy, m_fy + s_fy, color="#ef4444", alpha=0.18)
    ax.plot(t_ep, m_fy, lw=1.8, color="#dc2626", label="Fy AP mean ± SD")
    ax.fill_between(t_ep, m_fx - s_fx, m_fx + s_fx, color="#2563eb", alpha=0.14)
    ax.plot(t_ep, m_fx, lw=1.3, color="#2563eb", label="Fx ML mean ± SD")
    ax.axvline(0, color="#64748b", ls=":", lw=0.9)
    ax.axhline(0, color="#64748b", lw=0.7)
    ax.set_xlabel("Time from onset (ms)")
    ax.set_ylabel("Force (N)")
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(True, alpha=0.3)

    # Panel 4: CoP Excursion (Mean ± SD + individual)
    ax = axes[1, 1]
    ax.set_title("CoP Excursion from Pre-Onset Baseline (Mean ± SD)", fontsize=10, fontweight="bold")
    for i in range(len(valid)):
        ax.plot(t_ep, ep["cop_y"][i], lw=0.8, color="#7c3aed", alpha=0.35)
    m_cy, s_cy = np.nanmean(ep["cop_y"], axis=0), np.nanstd(ep["cop_y"], axis=0)
    m_cx, s_cx = np.nanmean(ep["cop_x"], axis=0), np.nanstd(ep["cop_x"], axis=0)
    ax.fill_between(t_ep, m_cy - s_cy, m_cy + s_cy, color="#7c3aed", alpha=0.18)
    ax.plot(t_ep, m_cy, lw=1.8, color="#7c3aed", label="CoP AP (y) mean ± SD")
    ax.fill_between(t_ep, m_cx - s_cx, m_cx + s_cx, color="#0891b2", alpha=0.15)
    ax.plot(t_ep, m_cx, lw=1.3, color="#0891b2", label="CoP ML (x) mean ± SD")
    ax.axvline(0, color="#64748b", ls=":", lw=0.9)
    ax.axhline(0, color="#64748b", lw=0.7)
    ax.set_xlabel("Time from onset (ms)")
    ax.set_ylabel("ΔCoP (mm)")
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(True, alpha=0.3)

    plt.tight_layout(rect=[0, 0, 1, 0.95])
    saved, _ = svg_utils.save_svg(fig, out_svg)
    plt.close(fig)
    return saved


def _plot_drops_and_timing(res: dict[str, Any], out_svg: Path) -> Path:
    d = res["drops"]
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 7.6))
    fig.suptitle(f"Packet, Command & Pose-Read Timing Diagnostics — {res['stem']}", fontsize=13, fontweight="bold")

    # 1. Speedgoat 1 kHz RX dt histogram
    ax = axes[0, 0]
    ax.set_title(f"Speedgoat → Host 1 kHz RX Jitter (Lost: {d['full_packets_lost']})", fontsize=10, fontweight="bold")
    if len(d["dt_host_ms"]):
        clipped = np.clip(d["dt_host_ms"], 0.0, 5.0)
        ax.hist(clipped, bins=60, color="#2563eb", alpha=0.8)
        ax.axvline(1.0, color="#0f172a", ls="--", lw=1.0, label="Nominal 1.0 ms")
        ax.set_xlabel("Inter-packet host dt (ms, clipped at 5 ms)")
        ax.set_ylabel("Count")
        ax.legend(fontsize=8)
    ax.grid(True, alpha=0.3)

    # 2. Host -> Speedgoat 100 Hz cmd_seq interval histogram
    ax = axes[0, 1]
    ax.set_title(f"Host → Speedgoat 100 Hz Commands (Skipped: {d['cmd_skipped']})", fontsize=10, fontweight="bold")
    if len(d["cmd_intervals_ms"]):
        clipped = np.clip(d["cmd_intervals_ms"], 0.0, 30.0)
        ax.hist(clipped, bins=40, color="#7c3aed", alpha=0.8)
        ax.axvline(10.0, color="#0f172a", ls="--", lw=1.0, label="Nominal 10.0 ms")
        ax.set_xlabel("Command update interval (ms)")
        ax.set_ylabel("Count")
        ax.legend(fontsize=8)
    ax.grid(True, alpha=0.3)

    # 3. Relay 100 Hz loop dt histogram
    ax = axes[1, 0]
    ax.set_title(f"Host ↔ Hexapod Relay Loop dt (Stalls >25 ms: {d['full_relay_stalls']})", fontsize=10, fontweight="bold")
    if len(d["rdt_ms"]):
        clipped = np.clip(d["rdt_ms"], 0.0, 30.0)
        ax.hist(clipped, bins=50, color="#0f766e", alpha=0.8)
        ax.axvline(10.0, color="#0f172a", ls="--", lw=1.0, label="Nominal 10.0 ms")
        ax.axvline(25.0, color="#ef4444", ls=":", lw=1.0, label="Stall threshold (25 ms)")
        ax.set_xlabel("Relay loop dt (ms)")
        ax.set_ylabel("Count")
        ax.legend(fontsize=8)
    else:
        ax.text(0.5, 0.5, "Relay not enabled in this session", ha="center", va="center", transform=ax.transAxes)
    ax.grid(True, alpha=0.3)

    # 4. Pose readback update spacing during motion
    ax = axes[1, 1]
    ax.set_title(f"ForceSeatDI Pose Readback Updates (Read Errors: {d['full_relay_read_errors']})", fontsize=10, fontweight="bold")
    if len(d["read_update_ms"]):
        ax.hist(d["read_update_ms"], bins=30, color="#ea580c", alpha=0.82)
        ax.axvline(np.median(d["read_update_ms"]), color="#0f172a", ls="--", lw=1.0,
                   label=f"Median {np.median(d['read_update_ms']):.1f} ms ({1000.0/np.median(d['read_update_ms']):.1f} Hz)")
        ax.set_xlabel("Pose readback interval during motion (ms)")
        ax.set_ylabel("Count")
        ax.legend(fontsize=8)
    else:
        ax.text(0.5, 0.5, "No motion pose readback intervals", ha="center", va="center", transform=ax.transAxes)
    ax.grid(True, alpha=0.3)

    plt.tight_layout(rect=[0, 0, 1, 0.95])
    saved, _ = svg_utils.save_svg(fig, out_svg)
    plt.close(fig)
    return saved


def _plot_inertial(res: dict[str, Any], out_svg: Path) -> Path | None:
    inert = res["inertial"]
    if not inert.get("available"):
        return None
    tr = res["t_rel"]
    t_ep = res["t_ep_ms"]
    comp = inert.get("comp") or {}
    ch_dom = inert["surge_channel"]
    sens_v = inert["sens_mv_per_ms2"] / 1000.0

    fig, axes = plt.subplots(3, 2, figsize=(14.0, 9.8))
    fig.suptitle(f"AI 13–15 Accelerometer & Surge Inertial Compensation — {res['stem']}", fontsize=13, fontweight="bold")

    # Left-1: Raw AI 13-15 voltages
    ax = axes[0, 0]
    ax.set_title("Raw Auxiliary Voltages (AI 13–15)", fontsize=10, fontweight="bold")
    for ch, clr in (("ai13", "#2563eb"), ("ai14", "#f59e0b"), ("ai15", "#10b981")):
        info = inert["channels"][ch]
        ax.plot(tr, inert["ai_raw"][ch], lw=0.8, color=clr,
                label=f"{ch} ({info['baseline_v']:+.2f} V, {info['drift_mv_min']:+.1f} mV/min)")
    ax.set_ylabel("Voltage (V)")
    ax.legend(loc="best", fontsize=7.8)
    ax.grid(True, alpha=0.3)

    # Left-2: Detrended dominant channel vs commanded surge accel
    ax = axes[1, 0]
    ax.set_title(
        f"Detrended {ch_dom} vs Cmd Surge Accel (+{inert['lag_ms']} ms lag, r = {inert['r_active']:.3f})",
        fontsize=10, fontweight="bold",
    )
    ax.plot(tr, inert["a_cmd_lag"], lw=1.1, color="#475569", alpha=0.85, label="Cmd surge accel (lagged, m/s²)")
    if np.isfinite(sens_v) and abs(sens_v) > 1e-6:
        ax.plot(tr, inert["detrended_dom"] / sens_v, lw=1.0, color="#10b981",
                label=f"{ch_dom} / {inert['sens_mv_per_ms2']:.1f} mV/(m/s²)")
    ax.set_ylabel("Accel (m/s²)")
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(True, alpha=0.3)

    # Left-3: Wake heave + AO1/AO2 TTL
    ax = axes[2, 0]
    ax.set_title("Wake Heave (+5 mm) & Hardware TTL Sync (AO1 Gate / AO2 Onset)", fontsize=10, fontweight="bold")
    ax.plot(tr, res["cmd_1k"][:, 2], lw=1.1, color="#2563eb", label="Cmd heave (mm)")
    if res["has_pose"]:
        ax.plot(tr, res["pose_1k"][:, 2], lw=1.0, color="#ef4444", label="Act heave (mm)")
    if inert.get("ao1") is not None:
        ax.plot(tr, inert["ao1"], lw=0.9, ls="--", color="#8b5cf6", label="AO1 Delsys gate (V)")
    if inert.get("ao2") is not None:
        ax.plot(tr, inert["ao2"], lw=1.0, color="#f97316", label=f"AO2 onset ({inert['ao2_pulses']} pulses, V)")
    ax.set_xlabel("Session time (s)")
    ax.set_ylabel("mm / Volts")
    ax.legend(loc="upper right", fontsize=7.8)
    ax.grid(True, alpha=0.3)

    # Right column: Trial-averaged surge inertial compensation
    if comp:
        ax = axes[0, 1]
        ax.set_title(f"Trial-Avg (N={comp['n_surge_trials']}): Baseline-Zeroed AI 13–15 vs Cmd Accel", fontsize=10, fontweight="bold")
        for ch, clr, lw in (("ai13", "#2563eb", 1.0), ("ai14", "#f59e0b", 1.0), ("ai15", "#10b981", 1.8)):
            ax.plot(t_ep, comp["m_ai"][ch] * 1000.0, lw=lw, color=clr, label=f"{ch} (mV)")
        ax2 = ax.twinx()
        ax2.plot(t_ep, comp["m_acmd"], lw=1.2, ls="--", color="#475569", label="Cmd accel (m/s²)")
        ax2.set_ylabel("Cmd accel (m/s²)", color="#475569")
        ax.set_xlim(-150, 1100)
        ax.set_ylabel("ΔVoltage (mV)")
        ax.legend(loc="upper right", fontsize=8)
        ax.grid(True, alpha=0.3)

        ax = axes[1, 1]
        ax.set_title("Measured AP Shear Fy vs Accelerometer Inertial Fits", fontsize=10, fontweight="bold")
        ax.plot(t_ep, comp["m_fy"], lw=2.0, color="#0f172a", label="Raw Fy_tot")
        ax.plot(t_ep, comp["k_early_n_per_v"] * comp["m_ai"][ch_dom], lw=1.6, ls="--", color="#f97316",
                label=f"Early fit 50–180 ms ({comp['k_early_n_per_v']:.0f} N/V ≈ {comp['m_eff_early_kg']:.1f} kg)")
        ax.plot(t_ep, comp["k_full_n_per_v"] * comp["m_ai"][ch_dom], lw=1.4, ls=":", color="#10b981",
                label=f"Full-move OLS ({comp['k_full_n_per_v']:.0f} N/V ≈ {comp['m_eff_full_kg']:.1f} kg)")
        ax.axvspan(50, 180, color="#ffedd5", alpha=0.45, label="Early passive window")
        ax.axhline(0, color="#94a3b8", lw=0.7)
        ax.set_xlim(-150, 1100)
        ax.set_ylabel("AP Shear Fy (N)")
        ax.legend(loc="upper right", fontsize=7.6)
        ax.grid(True, alpha=0.3)

        ax = axes[2, 1]
        ax.set_title(
            f"Compensated AP Shear Fy (Early Spike {comp['rms_raw_early']:.1f} → {comp['rms_early_fit_early']:.1f} N, "
            f"-{comp['reduction_early_pct']:.1f}%)",
            fontsize=10, fontweight="bold",
        )
        ax.plot(t_ep, comp["m_fy"], lw=1.1, color="#94a3b8", alpha=0.85, label="Raw Fy_tot")
        if comp.get("fy_cal") is not None:
            ax.plot(t_ep, comp["fy_cal"], lw=2.0, color="#7c3aed", label="Fy − calibrated K_plate (unloaded cal)")
        ax.plot(t_ep, comp["fy_early"], lw=1.8, color="#f97316", label="Fy − early-onset accel (keeps human recovery)")
        ax.plot(t_ep, comp["fy_full"], lw=1.4, color="#10b981", label="Fy − full-move OLS")
        ax.plot(t_ep, comp["fy_norm"], lw=1.1, ls="--", color="#2563eb", label="Fy − signed horiz norm")
        ax.axhline(0, color="#64748b", lw=0.7)
        ax.set_xlim(-150, 1100)
        ax.set_xlabel("Time from onset (ms)")
        ax.set_ylabel("Compensated Fy (N)")
        ax.legend(loc="upper right", fontsize=7.6)
        ax.grid(True, alpha=0.3)
    else:
        for r in range(3):
            axes[r, 1].text(0.5, 0.5, "No surge trials for inertial compensation", ha="center", va="center",
                            transform=axes[r, 1].transAxes)

    plt.tight_layout(rect=[0, 0, 1, 0.95])
    saved, _ = svg_utils.save_svg(fig, out_svg)
    plt.close(fig)
    return saved


def _plot_surge_pos_and_forces(res: dict[str, Any], out_svg: Path) -> Path | None:
    """Plot time-aligned surges with Position + Raw vs. Compensated Forces stacked on ONE shared X-axis."""
    trials = res.get("trials") or []
    surge_trials = [ti for ti in trials if ti.get("axis") == "surge"]
    if not surge_trials:
        return None

    data = res["data"]
    col = res["col"]
    t_arr = res["t"]
    n = len(t_arr)
    pre_n, post_n = 200, 1100  # -200 .. +1100 ms at 1 kHz
    t_ep_ms = np.arange(-pre_n, post_n, dtype=np.float64)
    step = 3  # ~333 Hz display decimation (>> 20 Hz LP bandwidth) keeps the 4-row SVG crisp and lightweight
    t_plot = t_ep_ms[::step]

    sp_su = data[:, col["sp_surge"]].astype(np.float64)
    has_pose = bool(res.get("has_pose"))
    pose_rel = res.get("pose_rel_1k", res["pose_1k"])
    pose_su = pose_rel[:, 1].astype(np.float64) if has_pose else np.full(n, np.nan)

    cal_comp = res.get("cal_comp")
    cal_obj = res.get("cal_obj") or {}
    pose_lag_n = int(cal_obj.get("pose_lag_ms", 0) or 0)
    force_lag_ms = int(cal_obj.get("force_lag_ms", 0) or 0)

    if cal_comp is not None:
        from uofc_hexa.expt import accel_cal
        f_raw = cal_comp["F_total_raw"]
        f_comp = cal_comp["F_total_comp"]
        f_inert = cal_comp["F_total_inertial"]
        # 20 Hz matched LP view for clean visual comparison alongside raw 1 kHz
        f_raw_lp = accel_cal._zero_phase_lowpass(f_raw, fs_hz=1000.0, cutoff_hz=20.0)
        f_comp_lp = accel_cal._zero_phase_lowpass(f_comp, fs_hz=1000.0, cutoff_hz=20.0)
        comp_label = f"Calibrated K_plate (20 Hz LP, amp lag {force_lag_ms:+d} ms)"
        # Absolute per-plate vertical load (Total / Right / Left), raw vs. compensated, 20 Hz LP
        fz_abs = {
            "Total": (f_raw_lp[:, 2], f_comp_lp[:, 2]),
            "Right": tuple(accel_cal._zero_phase_lowpass(cal_comp[k][:, 2], fs_hz=1000.0, cutoff_hz=20.0)
                           for k in ("F_right_raw", "F_right_comp")),
            "Left": tuple(accel_cal._zero_phase_lowpass(cal_comp[k][:, 2], fs_hz=1000.0, cutoff_hz=20.0)
                          for k in ("F_left_raw", "F_left_comp")),
        }
    else:
        inert = res.get("inertial") or {}
        comp = inert.get("comp") or {}
        if not comp or not inert.get("available"):
            return None
        f_raw = res["F_tot"]
        ch_dom = inert["surge_channel"]
        ai_dom = inert["detrended_dom"]
        f_inert = np.zeros_like(f_raw)
        f_inert[:, 1] = float(comp.get("k_early_n_per_v", 0.0)) * ai_dom
        f_comp = f_raw - f_inert
        f_raw_lp = np.column_stack([_smooth(f_raw[:, j], 15) for j in range(3)])
        f_comp_lp = np.column_stack([_smooth(f_comp[:, j], 15) for j in range(3)])
        comp_label = f"Empirical {ch_dom} early-fit"
        # Empirical fallback only compensates Fy, so vertical "compensated" == raw (smoothed)
        fz_r_sm = _smooth(res["F_r"][:, 2] * _FZ_SIGN, 15)
        fz_l_sm = _smooth(res["F_l"][:, 2] * _FZ_SIGN, 15)
        fz_abs = {
            "Total": (f_raw_lp[:, 2], f_comp_lp[:, 2]),
            "Right": (fz_r_sm, fz_r_sm),
            "Left": (fz_l_sm, fz_l_sm),
        }

    # Classify surge trials into unloaded (Fz < 100 N) vs loaded participant (Fz >= 100 N)
    valid_surges: list[tuple[dict[str, Any], float]] = []
    for ti in surge_trials:
        oi = int(ti["onset_idx"])
        if oi >= pre_n and oi + post_n <= n:
            fz_med = float(np.median(f_raw[oi - pre_n : oi + post_n, 2]))
            valid_surges.append((ti, fz_med))
    if not valid_surges:
        return None

    unloaded_surges = [ti for ti, fz in valid_surges if fz < 100.0]
    loaded_surges = [ti for ti, fz in valid_surges if fz >= 100.0]

    # Build up to 2 columns: (Unloaded | Loaded) if both present, else (Individual | Mean)
    col_specs: list[tuple[str, list[dict[str, Any]], bool]] = []
    if unloaded_surges and loaded_surges:
        col_specs.append((f"Unloaded Calibration Surges (Fz ≈ 0 N, N={len(unloaded_surges)})", unloaded_surges[:4], False))
        col_specs.append((f"Loaded Participant Surges (Fz ≈ {np.median([fz for _, fz in valid_surges if fz >= 100.0]):.0f} N, N={len(loaded_surges)})", loaded_surges[:4], False))
    else:
        grp = loaded_surges if loaded_surges else unloaded_surges
        tag = "Loaded Participant" if loaded_surges else "Unloaded"
        col_specs.append((f"{tag} Individual Surges (first {min(4, len(grp))})", grp[:4], False))
        col_specs.append((f"{tag} Sign-Aligned Surge Average (N={len(grp)})", grp, True))

    n_cols = len(col_specs)
    fig, axes = plt.subplots(4, n_cols, figsize=(7.2 * n_cols, 12.6), sharex=True, squeeze=False)
    fig.suptitle(
        f"Time-Aligned Surges: Platform Position + Raw vs. Compensated Forces (Fy, Fx, Fz) — {res['stem']}\n({comp_label})",
        fontsize=12.2, fontweight="bold",
    )

    palette = ("#2563eb", "#ea580c", "#10b981", "#7c3aed")
    fz_colors = {"Total": "#0f172a", "Right": "#dc2626", "Left": "#2563eb"}
    for c_i, (col_title, grp, is_avg) in enumerate(col_specs):
        ax_pos = axes[0, c_i]
        ax_fy = axes[1, c_i]
        ax_fxz = axes[2, c_i]
        ax_fz = axes[3, c_i]

        # Row 4: absolute vertical load Fz (Total / Right / Left), raw dashed vs. compensated solid.
        # Individual columns show the first trial (exact load); average columns show the group mean.
        fz_trials = grp if is_avg else grp[:1]
        fz_tag = f"mean of N={len(fz_trials)}" if is_avg else f"T{fz_trials[0]['trial']}"
        for plate, (fz_raw_arr, fz_cmp_arr) in fz_abs.items():
            seg_raw = np.mean([fz_raw_arr[int(ti["onset_idx"]) - pre_n : int(ti["onset_idx"]) + post_n] for ti in fz_trials], axis=0)
            seg_cmp = np.mean([fz_cmp_arr[int(ti["onset_idx"]) - pre_n : int(ti["onset_idx"]) + post_n] for ti in fz_trials], axis=0)
            clr = fz_colors[plate]
            ax_fz.plot(t_plot, seg_raw[::step], lw=0.9, ls="--", color=clr, alpha=0.5)
            ax_fz.plot(t_plot, seg_cmp[::step], lw=1.6, color=clr,
                       label=f"{plate} {float(np.median(seg_cmp)):.1f} N (p-p {float(np.ptp(seg_cmp)):.1f} N)")
        ax_fz.plot([], [], lw=0.9, ls="--", color="#64748b", label="raw (dashed)")
        ax_fz.set_title(f"Vertical Force Fz — Absolute Load per Plate ({fz_tag}; raw dashed vs. compensated solid)",
                        fontsize=9.6, fontweight="bold")

        if not is_avg:
            rms_raw_list: list[float] = []
            rms_cmp_list: list[float] = []
            for k, ti in enumerate(grp):
                oi = int(ti["onset_idx"])
                sl = slice(oi - pre_n, oi + post_n)
                clr = palette[k % len(palette)]
                lbl = f"T{ti['trial']} ({ti['distance_mm']:+.0f} mm)"
                # Position (cmd dashed, actual solid lag-shifted if calibrated)
                ax_pos.plot(t_plot, sp_su[sl][::step], ls="--", lw=1.0, color=clr, alpha=0.65)
                if has_pose:
                    p_sl = slice(max(0, oi - pre_n + pose_lag_n), min(n, oi + post_n + pose_lag_n))
                    p_seg = pose_su[p_sl]
                    if len(p_seg) == pre_n + post_n:
                        ax_pos.plot(t_plot, p_seg[::step], lw=1.6, color=clr, label=lbl)
                    else:
                        ax_pos.plot(t_plot, pose_su[sl][::step], lw=1.6, color=clr, label=lbl)
                else:
                    ax_pos.plot(t_plot, sp_su[sl][::step], lw=1.5, color=clr, label=lbl)

                # Zero pre-onset baseline on forces for clean overlay
                fy_r0 = float(np.median(f_raw_lp[oi - pre_n : oi, 1]))
                fy_c0 = float(np.median(f_comp_lp[oi - pre_n : oi, 1]))
                fy_r = f_raw_lp[sl, 1] - fy_r0
                fy_c = f_comp_lp[sl, 1] - fy_c0
                fy_i = f_inert[sl, 1] - float(np.median(f_inert[oi - pre_n : oi, 1]))
                rms_raw_list.append(float(np.sqrt(np.mean(fy_r ** 2))))
                rms_cmp_list.append(float(np.sqrt(np.mean(fy_c ** 2))))

                ax_fy.plot(t_plot, fy_r[::step], lw=1.0, ls="--", color=clr, alpha=0.45,
                           label="Raw Fy (dashed)" if k == 0 else None)
                ax_fy.plot(t_plot, fy_c[::step], lw=1.8, color=clr,
                           label=f"Comp Fy {lbl}" if k < 2 else None)
                if k == 0:
                    ax_fy.plot(t_plot, fy_i[::step], lw=1.0, ls=":", color="#0f766e", alpha=0.85,
                               label="Subtracted K·acc (T" + str(ti["trial"]) + ")")

                # Row 3: Fx (ML shear) raw vs comp on first 2 surges (vertical Fz has its own Row 4)
                if k < 2:
                    fx_r = f_raw_lp[sl, 0] - float(np.median(f_raw_lp[oi - pre_n : oi, 0]))
                    fx_c = f_comp_lp[sl, 0] - float(np.median(f_comp_lp[oi - pre_n : oi, 0]))
                    ax_fxz.plot(t_plot, fx_r[::step], lw=0.9, ls="--", color=clr, alpha=0.45,
                                label="Raw Fx (dashed)" if k == 0 else None)
                    ax_fxz.plot(t_plot, fx_c[::step], lw=1.4, color=clr,
                                label=f"Comp Fx T{ti['trial']}")

            ax_pos.set_title(col_title + " — Position (dashed=cmd, solid=actual)", fontsize=9.8, fontweight="bold")
            ax_fy.set_title(
                f"AP Shear Fy: Raw → Compensated (mean RMS {np.mean(rms_raw_list):.1f} → {np.mean(rms_cmp_list):.1f} N)",
                fontsize=9.6, fontweight="bold",
            )
            ax_fxz.set_title("ML Shear Fx: Raw (dashed) vs. Compensated (solid)", fontsize=9.6, fontweight="bold")
        else:
            # Sign-aligned average (flip negative surges so all surges point +)
            sp_mat, act_mat, fyr_mat, fyc_mat, fyi_mat, fxr_mat, fxc_mat = [], [], [], [], [], [], []
            for ti in grp:
                oi = int(ti["onset_idx"])
                sl = slice(oi - pre_n, oi + post_n)
                sgn = 1.0 if float(ti["distance_mm"]) >= 0.0 else -1.0
                sp_mat.append(sgn * sp_su[sl])
                if has_pose:
                    p_sl = slice(max(0, oi - pre_n + pose_lag_n), min(n, oi + post_n + pose_lag_n))
                    p_seg = pose_su[p_sl]
                    act_mat.append(sgn * (p_seg if len(p_seg) == pre_n + post_n else pose_su[sl]))
                fyr_mat.append(sgn * (f_raw_lp[sl, 1] - float(np.median(f_raw_lp[oi - pre_n : oi, 1]))))
                fyc_mat.append(sgn * (f_comp_lp[sl, 1] - float(np.median(f_comp_lp[oi - pre_n : oi, 1]))))
                fyi_mat.append(sgn * (f_inert[sl, 1] - float(np.median(f_inert[oi - pre_n : oi, 1]))))
                fxr_mat.append(f_raw_lp[sl, 0] - float(np.median(f_raw_lp[oi - pre_n : oi, 0])))
                fxc_mat.append(f_comp_lp[sl, 0] - float(np.median(f_comp_lp[oi - pre_n : oi, 0])))
            m_sp = np.mean(sp_mat, axis=0)
            ax_pos.plot(t_plot, m_sp[::step], ls="--", lw=1.4, color="#2563eb", label="Mean cmd surge")
            if act_mat:
                m_act = np.nanmean(act_mat, axis=0)
                ax_pos.plot(t_plot, m_act[::step], lw=1.8, color="#dc2626", label=f"Mean actual surge (lag -{pose_lag_n} ms)")
            m_fyr = np.mean(fyr_mat, axis=0)
            m_fyc = np.mean(fyc_mat, axis=0)
            m_fyi = np.mean(fyi_mat, axis=0)
            ax_fy.plot(t_plot, m_fyr[::step], lw=1.3, ls="--", color="#64748b", label="Mean Raw Fy")
            ax_fy.plot(t_plot, m_fyc[::step], lw=2.0, color="#7c3aed", label="Mean Compensated Fy")
            ax_fy.plot(t_plot, m_fyi[::step], lw=1.2, ls=":", color="#0f766e", label="Mean Subtracted K·acc")
            ax_fxz.plot(t_plot, np.mean(fxr_mat, axis=0)[::step], lw=1.2, ls="--", color="#64748b", label="Mean Raw Fx")
            ax_fxz.plot(t_plot, np.mean(fxc_mat, axis=0)[::step], lw=1.8, color="#2563eb", label="Mean Compensated Fx")
            ax_pos.set_title(col_title + " — Position", fontsize=9.8, fontweight="bold")
            ax_fy.set_title(
                f"Mean AP Shear Fy: {np.sqrt(np.mean(m_fyr**2)):.1f} → {np.sqrt(np.mean(m_fyc**2)):.1f} N RMS",
                fontsize=9.6, fontweight="bold",
            )
            ax_fxz.set_title("Mean ML Shear Fx: Raw vs. Compensated", fontsize=9.6, fontweight="bold")

        for ax in (ax_pos, ax_fy, ax_fxz):
            ax.axvline(0.0, color="#0f172a", ls=":", lw=1.0, alpha=0.7)
            ax.axhline(0.0, color="#94a3b8", lw=0.7)
        for ax in (ax_pos, ax_fy, ax_fxz, ax_fz):
            ax.set_xlim(-pre_n, post_n)
            ax.grid(True, alpha=0.3)
            ax.legend(loc="best", fontsize=7.6, ncol=2)
        ax_fz.axvline(0.0, color="#0f172a", ls=":", lw=1.0, alpha=0.7)
        ax_pos.set_ylabel("Surge Position (mm)")
        ax_fy.set_ylabel("AP Force Fy (N)")
        ax_fxz.set_ylabel("ML Force Fx (N)")
        ax_fz.set_ylabel("Vertical Force Fz (N)")
        ax_fz.set_xlabel("Time from Speedgoat perturbation onset (ms)")

    plt.tight_layout(rect=[0, 0, 1, 0.95])
    saved, _ = svg_utils.save_svg(fig, out_svg)
    plt.close(fig)
    return saved


# ── Calibration & Deadweight Validation (Appendix + Figure 6) ──────────────────────────────────
_PLATES = ("right", "left", "total")
_PLATE_LABEL = {"right": "Right", "left": "Left", "total": "Total"}
_PLATE_COLOR = {"right": "#dc2626", "left": "#2563eb", "total": "#0f172a"}
_EMPTY_PLATE_KG = 2.0          # plates carrying less than this static mass are treated as empty
_UNLOADED_FZ_N = 100.0         # same unloaded/loaded split as Figure 5
_TARE_WARN_N = 5.0             # empty-plate Fz offset that triggers a retare_expt suggestion
_LOW_ACCEL_G = 0.15            # below this peak horizontal accel the friction cone is barely probed
_NO_SLIP_R2 = 0.85
_NO_SLIP_RATIO = (0.85, 1.15)


def _lp20(x: np.ndarray) -> np.ndarray:
    from uofc_hexa.expt import accel_cal
    return accel_cal._zero_phase_lowpass(x, fs_hz=1000.0, cutoff_hz=20.0)


def _lp_window_samples(fs_hz: float = 1000.0, cutoff_hz: float = 20.0) -> int:
    """Boxcar length used by `accel_cal._zero_phase_lowpass` (kept in sync with its formula)."""
    return max(3, int(round(0.319 * float(fs_hz) / float(cutoff_hz))) | 1)


def _through_origin_fit(x: np.ndarray, y: np.ndarray) -> tuple[float, float, float]:
    """Return `(slope, R², residual RMS)` for `y = slope * x` (no intercept)."""
    xx = float(np.dot(x, x))
    if len(x) < 10 or xx <= 1e-12:
        return float("nan"), float("nan"), float("nan")
    m = float(np.dot(x, y) / xx)
    r = y - m * x
    ss_tot = float(np.sum((y - np.mean(y)) ** 2))
    r2 = 1.0 - float(np.dot(r, r)) / ss_tot if ss_tot > 1e-12 else float("nan")
    return m, r2, float(np.sqrt(np.mean(r ** 2)))


def compute_cal_deadweight_validation(
    res: dict[str, Any],
    *,
    pre_n: int = 200,
    post_n: int = 1100,
) -> dict[str, Any]:
    """Empty-plate tare, static vs. dynamic (inertial) load mass, friction cone and filter audit.

    Uses `res["cal_obj"]` / `res["cal_comp"]` (set by `generate_html_report` when an unloaded
    `accel_cal*.json` is found). Without a calibration only the tare / static-mass part is computed.

    - Trials are split into unloaded (median total raw Fz < 100 N) and loaded moves.
    - Empty-plate tare per plate = median raw Fz over the -500..0 ms quiet windows of unloaded
      moves (fallback: quiet samples with |Fz_total| < 50 N; otherwise flagged absent).
    - Static mass `m_static = (Fz_loaded - Fz_tare) / g` from the loaded moves' pre-onset windows.
    - Dynamic inertial mass `m_dyn`: through-origin OLS of the 20 Hz LP compensated shear along each
      move's axis vs. the lag-shifted calibrated acceleration `a_al = _shift_rows(acc_lp, force_lag_ms)`,
      per-trial pre-onset baseline-zeroed over -200..+1100 ms.
    - Friction: `mu_req(t) = hypot(Fx_comp_0, Fy_comp_0) / max(Fz_comp - tare, 1 N)`.
    """
    from uofc_hexa.expt import accel_cal

    t_rel = res["t_rel"]
    n = len(t_rel)
    data, col = res["data"], res["col"]
    cal_obj = res.get("cal_obj") or {}
    cal_comp = res.get("cal_comp")
    has_cal = cal_comp is not None and bool(cal_obj)
    force_lag_ms = int(cal_obj.get("force_lag_ms", 0) or 0) if has_cal else 0

    if has_cal:
        f_raw = {p: np.asarray(cal_comp[f"F_{p}_raw"], dtype=np.float64)[:, :3] for p in _PLATES}
        f_cmp = {p: np.asarray(cal_comp[f"F_{p}_comp"], dtype=np.float64)[:, :3] for p in _PLATES}
    else:
        fr = res["F_r"][:, :3].copy()
        fl = res["F_l"][:, :3].copy()
        fr[:, 2] *= _FZ_SIGN
        fl[:, 2] *= _FZ_SIGN
        f_raw = {"right": fr, "left": fl, "total": fr + fl}
        f_cmp = f_raw
    f_raw_lp = {p: _lp20(f_raw[p]) for p in _PLATES}
    f_cmp_lp = {p: _lp20(f_cmp[p]) for p in _PLATES} if has_cal else f_raw_lp

    # ── Trial split (unloaded vs. loaded) ──
    trials = [ti for ti in (res.get("trials") or [])
              if int(ti["onset_idx"]) >= pre_n and int(ti["onset_idx"]) + post_n <= n]
    fz_tr = {ti["trial"]: float(np.median(f_raw["total"][int(ti["onset_idx"]) - pre_n: int(ti["onset_idx"]) + post_n, 2]))
             for ti in trials}
    unloaded = [ti for ti in trials if fz_tr[ti["trial"]] < _UNLOADED_FZ_N]
    loaded = [ti for ti in trials if fz_tr[ti["trial"]] >= _UNLOADED_FZ_N]

    def _pre_idx(grp: list[dict[str, Any]], q: int = 500) -> np.ndarray:
        return np.concatenate([np.arange(max(0, int(ti["onset_idx"]) - q), int(ti["onset_idx"])) for ti in grp])

    # ── 1. Empty-plate Fz tare ──
    tare = {p: 0.0 for p in _PLATES}
    tare_present = False
    tare_source = "ABSENT — no unloaded (empty-plate) samples in this session; static mass uses raw Fz (includes any amplifier offset)"
    if unloaded:
        idx = _pre_idx(unloaded)
        tare = {p: float(np.median(f_raw[p][idx, 2])) for p in _PLATES}
        tare_present = True
        tare_source = f"median of −500..0 ms quiet windows before {len(unloaded)} unloaded move(s) in this session"
    elif "state" in col:
        st = np.rint(data[:, col["state"]]).astype(int)
        q = (~np.isin(st, (2, 4))) & (np.abs(f_raw["total"][:, 2]) < 50.0)
        if int(np.sum(q)) >= 500:
            tare = {p: float(np.median(f_raw[p][q, 2])) for p in _PLATES}
            tare_present = True
            tare_source = f"median of {int(np.sum(q)):,} quiet empty-plate samples (|Fz_total| < 50 N) in this session"

    # ── 2. Static mass per plate ──
    plates: dict[str, dict[str, Any]] = {}
    for p in _PLATES:
        plates[p] = {
            "tare_n": tare[p], "fz_raw_static_n": float("nan"), "dfz_n": float("nan"),
            "m_static_kg": float("nan"), "m_dyn_kg": float("nan"), "ratio": float("nan"),
            "agreement_pct": float("nan"), "r2": float("nan"), "resid_rms_n": float("nan"),
            "mu_req_peak": float("nan"), "theta_deg": float("nan"), "empty": True,
            "verdict": "n/a", "bound_text": "—",
        }
    if loaded:
        idx = _pre_idx(loaded)
        for p in _PLATES:
            fz_s = float(np.median(f_raw[p][idx, 2]))
            dfz = fz_s - tare[p]
            plates[p].update({
                "fz_raw_static_n": fz_s, "dfz_n": dfz, "m_static_kg": dfz / G_MS2,
                "empty": bool(abs(dfz / G_MS2) < _EMPTY_PLATE_KG),
            })

    # ── 3. Dynamic inertial mass + friction cone (needs calibrated accel) ──
    plot: dict[str, Any] = {"scatter": {}, "cone": {}, "fits": {}}
    a_peak_ms2 = float("nan")
    signs = (float("nan"), float("nan"))
    if has_cal and loaded:
        acc = np.asarray(cal_comp["accel_ms2"], dtype=np.float64)
        a_al = accel_cal._shift_rows(acc, force_lag_ms)
        K = np.asarray(cal_obj["K_total"], dtype=np.float64)
        S = np.asarray(cal_obj["S_ms2_per_v"], dtype=np.float64)
        sx = float(np.sign(np.dot(K[0], S[0]))) or -1.0
        sy = float(np.sign(np.dot(K[1], S[1]))) or 1.0
        signs = (sx, sy)
        xs: list[np.ndarray] = []
        ys: dict[str, list[np.ndarray]] = {p: [] for p in _PLATES}
        mu_t: dict[str, list[np.ndarray]] = {p: [] for p in _PLATES}
        shear_t: dict[str, list[np.ndarray]] = {p: [] for p in _PLATES}
        fzc_t: dict[str, list[np.ndarray]] = {p: [] for p in _PLATES}
        a_h: list[np.ndarray] = []
        for ti in loaded:
            oi = int(ti["onset_idx"])
            sl, b = slice(oi - pre_n, oi + post_n), slice(oi - pre_n, oi)
            j, s = (1, sy) if ti["axis"] == "surge" else (0, sx)
            a0 = a_al[sl, :2] - np.median(a_al[b, :2], axis=0)
            xs.append(s * a0[:, j])
            a_h.append(np.hypot(a0[:, 0], a0[:, 1]))
            for p in _PLATES:
                fc = f_cmp_lp[p]
                f0 = fc[sl, :2] - np.median(fc[b, :2], axis=0)
                ys[p].append(f0[:, j])
                shear = np.hypot(f0[:, 0], f0[:, 1])
                fz_corr = fc[sl, 2] - tare[p]
                shear_t[p].append(shear)
                fzc_t[p].append(fz_corr)
                mu_t[p].append(shear / np.maximum(fz_corr, 1.0))
        x_all = np.concatenate(xs)
        a_peak_ms2 = float(np.max(np.concatenate(a_h)))
        for p in _PLATES:
            y_all = np.concatenate(ys[p])
            m_dyn, r2, rms = _through_origin_fit(x_all, y_all)
            pl = plates[p]
            pl.update({"m_dyn_kg": m_dyn, "r2": r2, "resid_rms_n": rms})
            plot["scatter"][p] = (x_all[::10], y_all[::10])
            plot["fits"][p] = m_dyn
            if np.isfinite(pl["m_static_kg"]) and not pl["empty"]:
                ratio = m_dyn / pl["m_static_kg"]
                mu_pk = float(np.max(np.concatenate(mu_t[p])))
                no_slip = bool(np.isfinite(r2) and r2 >= _NO_SLIP_R2 and _NO_SLIP_RATIO[0] <= ratio <= _NO_SLIP_RATIO[1])
                pl.update({
                    "ratio": ratio, "agreement_pct": ratio * 100.0,
                    "mu_req_peak": mu_pk, "theta_deg": float(np.degrees(np.arctan(mu_pk))),
                    "verdict": "no_slip" if no_slip else "possible_slip",
                    "bound_text": (
                        f"No slip → lower bound μ_s ≥ {mu_pk:.3f} (upper bound untested above {mu_pk:.3f})"
                        if no_slip else
                        f"Possible slip or non-rigid body (e.g., human sway) → peak mobilized μ ≈ {mu_pk:.3f} "
                        f"(upper ceiling on rigid coupling at this accel)"
                    ),
                })
                plot["cone"][p] = (np.concatenate(fzc_t[p])[::10], np.concatenate(shear_t[p])[::10])
            elif pl["empty"]:
                pl["bound_text"] = "Empty plate — no load to test (inertial residual only)"

    # Headline plate: the loaded plate when the other is empty (single deadweight), else Total
    headline = "total"
    non_empty = [p for p in ("right", "left") if not plates[p]["empty"]]
    if len(non_empty) == 1:
        headline = non_empty[0]

    # ── 4. In-session unloaded post-subtraction residual (Panel A) ──
    unl_resid: dict[str, tuple[float, float, float]] = {}
    if has_cal and unloaded:
        plot["unloaded"] = []
        for j, nm in enumerate(("Fx", "Fy", "ΔFz")):
            raws, cmps = [], []
            for ti in unloaded:
                oi = int(ti["onset_idx"])
                sl, b = slice(oi - pre_n, oi + post_n), slice(oi - pre_n, oi)
                raws.append(f_raw_lp["total"][sl, j] - np.median(f_raw_lp["total"][b, j]))
                cmps.append(f_cmp_lp["total"][sl, j] - np.median(f_cmp_lp["total"][b, j]))
            r_rms = float(np.sqrt(np.mean(np.concatenate(raws) ** 2)))
            c_rms = float(np.sqrt(np.mean(np.concatenate(cmps) ** 2)))
            unl_resid[nm] = (r_rms, c_rms, (1.0 - c_rms / max(r_rms, 1e-9)) * 100.0)
            plot["unloaded"].append((nm, raws, cmps))

    # Session-wide absolute Fz (Panel C), decimated to 20 Hz display rate (20 Hz LP signal)
    dec = 50
    plot["fz_t"] = t_rel[::dec]
    plot["fz"] = {p: f_cmp_lp[p][::dec, 2] for p in _PLATES}
    plot["onsets_s"] = [(float(ti["onset_s"]), ti in loaded) for ti in trials]

    # ── 5. Filter properties actually applied (accel_cal.py) ──
    win = _lp_window_samples()
    lp_hz = float(cal_obj.get("k_fit_lp_hz", 20.0) or 20.0) if has_cal else 20.0
    filters = [
        ("Sampling", "1000 Hz IO324 (Speedgoat)", "Bertec Fx/Fy/Fz/Mx/My/Mz (AI 1–12) and ADXL354 accel (AI 13–15) on one hardware clock"),
        ("Bertec amplifier delay", f"Δt_amp = {force_lag_ms:+d} ms",
         "Integer-sample shift of the accelerometer (accel_cal._shift_rows) so K·a lines up with the delayed force channels"),
        ("Low-pass (accel before K·a, forces for display/fits)",
         f"Zero-phase two-pass boxcar (triangular FIR), −3 dB at {lp_hz:.0f} Hz",
         f"{win} ms window × 2 passes = {2 * win - 1} ms symmetric kernel; 0 ms phase lag; all-positive kernel → zero ringing/overshoot; pure NumPy"),
        ("Accelerometer DC drift", "Quiet-state piecewise-linear baseline",
         "Quiet samples (state ∉ {MOVETGT, RETURN}) eroded by pad = ±0.20 s around moves, median anchors every ≤ 5 s, linear interpolation"),
        ("Plate inertia model", "K_right / K_left 6×3 (N per V) from unloaded Cal Accel",
         f"Least-squares on {lp_hz:.0f} Hz LP unloaded moves at the fitted Δt_amp; F_comp = F_raw − K·a_al"),
        ("Mass / friction fits", f"−{pre_n}..+{post_n} ms per trial, pre-onset baseline-zeroed",
         "Through-origin OLS of compensated shear vs. calibrated accel along each move's axis; μ_req from 20 Hz LP forces"),
        ("Raw data", "Untouched", "Compensation is post-hoc and in-memory; the recorded .npz is never modified"),
    ]

    a_peak_g = a_peak_ms2 / G_MS2 if np.isfinite(a_peak_ms2) else float("nan")
    out = {
        "available": True,
        "has_cal": has_cal,
        "force_lag_ms": force_lag_ms,
        "n_unloaded": len(unloaded),
        "n_loaded": len(loaded),
        "unloaded_trials": [ti["trial"] for ti in unloaded],
        "loaded_trials": [ti["trial"] for ti in loaded],
        "tare": tare,
        "tare_present": tare_present,
        "tare_source": tare_source,
        "plates": plates,
        "headline_plate": headline,
        "accel_signs": signs,
        "a_horiz_peak_ms2": a_peak_ms2,
        "a_horiz_peak_g": a_peak_g,
        "unloaded_resid": unl_resid,
        "filters": filters,
        "lp_window_ms": win,
        "plot": plot,
    }
    out["suggestions"] = _deadweight_suggestions(out, cal_obj)
    return out


def _deadweight_suggestions(dw: dict[str, Any], cal_obj: dict[str, Any]) -> list[str]:
    """Concrete, data-driven next steps for this run."""
    sug: list[str] = []
    if dw["tare_present"]:
        for p in ("right", "left"):
            tv = dw["tare"][p]
            if abs(tv) > _TARE_WARN_N:
                sug.append(
                    f"Empty-plate Fz tare offset on the {_PLATE_LABEL[p]} plate is {tv:+.1f} N (> {_TARE_WARN_N:.0f} N): "
                    f"with both plates empty, run retare_expt on the Speedgoat before the next session. "
                    f"(This report already subtracts it for static mass.)"
                )
    else:
        sug.append("No empty-plate samples were recorded: start each session with 5–10 s of empty plates (or the Cal Accel "
                   "sweep) so the Fz tare can be removed before computing static load mass.")
    mh = cal_obj.get("mount_health") or {}
    if mh and str(mh.get("status", "OK")).upper() != "OK":
        iss = "; ".join(str(s) for s in (mh.get("issues") or [])) or "see metrics"
        sug.append(f"Accelerometer mount health {mh.get('status')}: {iss}. Rigidify the ADXL354 housing (tighten/replace "
                   f"fasteners, glue or clamp the board so it cannot shift), then re-run Cal Accel.")
    if not dw["has_cal"]:
        sug.append("No unloaded accel_cal*.json found next to this session: run Cal Accel (accel_cal_sweep) with empty plates so "
                   "plate inertia can be subtracted and the dynamic mass / friction cone can be checked.")
    a_g = dw["a_horiz_peak_g"]
    if np.isfinite(a_g) and a_g < _LOW_ACCEL_G:
        sug.append(f"Peak horizontal acceleration was only {a_g:.3f} g (< {_LOW_ACCEL_G:.2f} g), so the friction cone was barely "
                   f"probed: run a faster 0.25–0.40 g deadweight test to bound μ_s at perturbation-level demand.")
    hp = dw["plates"][dw["headline_plate"]]
    if hp["verdict"] == "possible_slip":
        sug.append(f"{_PLATE_LABEL[dw['headline_plate']]} dynamic/static mass = {hp['ratio']:.2f} (R² = {hp['r2']:.3f}): "
                   f"secure the deadweight (anti-slip mat / straps) and repeat, or re-run Cal Accel if the mount moved.")
    elif hp["verdict"] == "no_slip":
        sug.append(f"Calibration validated: {_PLATE_LABEL[dw['headline_plate']]} dynamic mass {hp['m_dyn_kg']:.2f} kg vs. static "
                   f"{hp['m_static_kg']:.2f} kg ({hp['agreement_pct']:.1f}%, R² = {hp['r2']:.3f}), so K_plate subtraction is trustworthy.")
    for nm, (r_rms, c_rms, _) in (dw.get("unloaded_resid") or {}).items():
        if c_rms > 1.0:
            sug.append(f"Unloaded {nm} residual after subtraction is {c_rms:.2f} N RMS (> 1 N): re-run Cal Accel to refresh K_plate.")
    sug.append("Run Cal Accel before AND after every session (pre + post) and compare the two fits; analyse shear with the "
               "20 Hz LP compensated forces (solid traces in Figure 5) and keep the raw .npz untouched for re-analysis.")
    return sug


def _plot_cal_deadweight(res: dict[str, Any], dw: dict[str, Any], out_svg: Path) -> Path:
    """Figure 6: A unloaded residual | B F_comp vs. a mass fit | C absolute Fz | D friction cone."""
    cal_obj = res.get("cal_obj") or {}
    plot = dw["plot"]
    fig, axes = plt.subplots(2, 2, figsize=(14.0, 10.2))
    fig.suptitle(f"Calibration & Deadweight Validation — {res['stem']} (Δt_amp {dw['force_lag_ms']:+d} ms, 20 Hz LP)",
                 fontsize=12.6, fontweight="bold")
    comp_clr = {"Fx": "#2563eb", "Fy": "#dc2626", "ΔFz": "#0f172a"}

    # Panel A — post-subtraction unloaded traces (or cal cancellation bars)
    ax = axes[0, 0]
    if plot.get("unloaded"):
        step = 5
        t_ms = np.arange(-200, 1100, dtype=np.float64)[::step]
        for nm, raws, cmps in plot["unloaded"]:
            for k, (r, c) in enumerate(zip(raws, cmps)):
                ax.plot(t_ms, r[::step], lw=0.6, ls="--", color=comp_clr[nm], alpha=0.25)
                rr, cr, pct = dw["unloaded_resid"][nm]
                ax.plot(t_ms, c[::step], lw=1.1, color=comp_clr[nm], alpha=0.85,
                        label=f"{nm}: {rr:.2f} → {cr:.2f} N RMS ({-pct:+.0f}%)" if k == 0 else None)
        ax.plot([], [], lw=0.6, ls="--", color="#64748b", label="raw (dashed)")
        ax.axvline(0.0, color="#0f172a", ls=":", lw=0.9)
        ax.axhline(0.0, color="#94a3b8", lw=0.7)
        ax.set_xlim(-200, 1100)
        ax.set_xlabel("Time from onset (ms)")
        ax.set_ylabel("Total force, baseline-zeroed (N)")
        ax.set_title(f"A. Unloaded Moves After K·a Subtraction (N = {dw['n_unloaded']}, time-aligned)", fontsize=10, fontweight="bold")
    else:
        pc = cal_obj.get("plate_cancellation") or {}
        names = [k for k in ("Fx_N", "Fy_N", "Fz_N") if k in pc]
        xpos = np.arange(len(names))
        ax.bar(xpos - 0.2, [pc[k]["raw_rms"] for k in names], width=0.4, color="#94a3b8", label="Raw RMS")
        ax.bar(xpos + 0.2, [pc[k]["residual_rms"] for k in names], width=0.4, color="#10b981", label="Residual RMS")
        for i, k in enumerate(names):
            ax.text(xpos[i] + 0.2, pc[k]["residual_rms"], f"{-pc[k]['reduction_pct']:+.0f}%", ha="center", va="bottom", fontsize=8)
        ax.set_xticks(xpos, [k.replace("_N", "") for k in names])
        ax.set_ylabel("Unloaded cal force RMS (N)")
        ax.set_title("A. Unloaded Cal Cancellation (no unloaded moves in this .npz)", fontsize=10, fontweight="bold")
    ax.legend(loc="upper right", fontsize=7.8)
    ax.grid(True, alpha=0.3)

    # Panel B — F_comp vs. a regression
    ax = axes[0, 1]
    if plot["scatter"]:
        x_max = 0.0
        for p in _PLATES:
            x, y = plot["scatter"][p]
            pl = dw["plates"][p]
            x_max = max(x_max, float(np.max(np.abs(x))))
            ax.scatter(x, y, s=3, color=_PLATE_COLOR[p], alpha=0.35, linewidths=0)
            xl = np.array([-1.0, 1.0]) * float(np.max(np.abs(x)))
            st = f", static {pl['m_static_kg']:.2f} kg" if np.isfinite(pl["m_static_kg"]) else ""
            ax.plot(xl, pl["m_dyn_kg"] * xl, lw=1.8, color=_PLATE_COLOR[p],
                    label=f"{_PLATE_LABEL[p]}: m_dyn {pl['m_dyn_kg']:.2f} kg (R² {pl['r2']:.3f}){st}")
        hp = dw["plates"][dw["headline_plate"]]
        if np.isfinite(hp["m_static_kg"]):
            xl = np.array([-x_max, x_max])
            ax.plot(xl, hp["m_static_kg"] * xl, lw=1.0, ls="--", color="#64748b",
                    label=f"Static-mass slope ({_PLATE_LABEL[dw['headline_plate']]})")
        ax.axhline(0.0, color="#94a3b8", lw=0.7)
        ax.axvline(0.0, color="#94a3b8", lw=0.7)
        ax.set_xlabel(f"Calibrated accel along move axis, shifted {dw['force_lag_ms']:+d} ms (m/s²)")
        ax.set_ylabel("Compensated shear along move axis (N)")
        ax.legend(loc="upper left", fontsize=7.8)
    else:
        ax.text(0.5, 0.5, "No loaded moves with calibrated accel", ha="center", va="center", transform=ax.transAxes)
    ax.set_title(f"B. Dynamic Inertial Mass: F_comp vs. a (N = {dw['n_loaded']} loaded moves)", fontsize=10, fontweight="bold")
    ax.grid(True, alpha=0.3)

    # Panel C — absolute Fz per plate over the session
    ax = axes[1, 0]
    for p in _PLATES:
        pl = dw["plates"][p]
        lbl = f"{_PLATE_LABEL[p]} (tare {pl['tare_n']:+.1f} N"
        lbl += f", m_static {pl['m_static_kg']:.2f} kg)" if np.isfinite(pl["m_static_kg"]) else ")"
        ax.plot(plot["fz_t"], plot["fz"][p], lw=1.1, color=_PLATE_COLOR[p], label=lbl)
        if dw["tare_present"]:
            ax.axhline(pl["tare_n"], color=_PLATE_COLOR[p], ls=":", lw=0.8, alpha=0.7)
    for ts, is_loaded in plot["onsets_s"]:
        ax.axvline(ts, color="#f59e0b" if is_loaded else "#94a3b8", ls=":", lw=0.6, alpha=0.6)
    ax.set_xlabel("Session time (s)  [grey: unloaded moves, amber: loaded moves, dotted: tare]")
    ax.set_ylabel("Absolute Fz (N)")
    ax.set_title("C. Absolute Vertical Load Fz (Right / Left / Total, 20 Hz LP)", fontsize=10, fontweight="bold")
    ax.legend(loc="center left", fontsize=7.8)
    ax.grid(True, alpha=0.3)

    # Panel D — friction cone
    ax = axes[1, 1]
    if plot["cone"]:
        fz_max, sh_max, mu_pk = 1.0, 0.1, 0.0
        for p, (fz, sh) in plot["cone"].items():
            ax.scatter(fz, sh, s=3, color=_PLATE_COLOR[p], alpha=0.35, linewidths=0,
                       label=f"{_PLATE_LABEL[p]}: μ_req,peak {dw['plates'][p]['mu_req_peak']:.3f}")
            fz_max = max(fz_max, float(np.max(fz)))
            sh_max = max(sh_max, float(np.max(sh)))
            mu_pk = max(mu_pk, dw["plates"][p]["mu_req_peak"])
        fz_line = np.array([0.0, fz_max * 1.08])
        for mu in (0.02, 0.05, 0.1, 0.2, 0.4, 0.8):
            ax.plot(fz_line, mu * fz_line, lw=0.7, ls="--", color="#94a3b8")
            if mu * fz_max * 1.05 < sh_max * 1.6:
                ax.text(fz_max * 1.05, mu * fz_max * 1.05, f"μ={mu:g}", fontsize=7, color="#64748b", va="bottom")
        hp = dw["plates"][dw["headline_plate"]]
        ax.plot(fz_line, mu_pk * fz_line, lw=1.6, color="#f59e0b",
                label=f"Peak cone μ={mu_pk:.3f} (θ={np.degrees(np.arctan(mu_pk)):.1f}°), a_peak/g={dw['a_horiz_peak_g']:.3f}")
        ax.set_xlim(0.0, fz_max * 1.15)
        ax.set_ylim(0.0, sh_max * 1.6)
        ax.set_title(f"D. Friction Cone: ‖F_xy,comp‖ vs. Fz_comp — {hp['verdict'].replace('_', ' ')}", fontsize=10, fontweight="bold")
        ax.legend(loc="upper left", fontsize=7.8)
    else:
        ax.text(0.5, 0.5, "No loaded plate with calibrated accel", ha="center", va="center", transform=ax.transAxes)
        ax.set_title("D. Friction Cone", fontsize=10, fontweight="bold")
    ax.set_xlabel("Tare-corrected compensated Fz (N)")
    ax.set_ylabel("Compensated horizontal shear ‖F_xy‖ (N)")
    ax.grid(True, alpha=0.3)

    plt.tight_layout(rect=[0, 0, 1, 0.95])
    saved, _ = svg_utils.save_svg(fig, out_svg)
    plt.close(fig)
    return saved


def _box_faces_3d(
    x0: float, x1: float, y0: float, y1: float, z0: float, z1: float
) -> list[list[tuple[float, float, float]]]:
    """Return the 6 quad faces of an axis-aligned 3D rectangular prism."""
    return [
        [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0)],  # bottom
        [(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)],  # top
        [(x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)],  # front (-y)
        [(x0, y1, z0), (x1, y1, z0), (x1, y1, z1), (x0, y1, z1)],  # back (+y)
        [(x0, y0, z0), (x0, y1, z0), (x0, y1, z1), (x0, y0, z1)],  # left (-x)
        [(x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)],  # right (+x)
    ]


def _plot_accel_alignment(
    res: dict[str, Any],
    out_svg: Path,
    accel_pos_m: tuple[float, float, float] = (-0.05, 0.30, -0.05),
) -> Path | None:
    """Figure 7: Top-down XY deck view & 3D isometric view of calibrated RGB accelerometer axes vs. force plates."""
    cal_obj = res.get("cal_obj")
    if not isinstance(cal_obj, dict) or not cal_obj.get("S_ms2_per_v"):
        return None

    from matplotlib.patches import Circle, FancyBboxPatch, Rectangle
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    from uofc_hexa.expt import accel_cal

    align = res.get("accel_alignment") or accel_cal.describe_accel_alignment(cal_obj)
    channels = align.get("channels") or {}
    ax_x, ax_y, ax_z = (float(accel_pos_m[0]), float(accel_pos_m[1]), float(accel_pos_m[2]))

    fig = plt.figure(figsize=(14.0, 7.2))
    gs = fig.add_gridspec(1, 2, width_ratios=[1.0, 1.12], left=0.06, right=0.98, top=0.88, bottom=0.19, wspace=0.14)
    ax_xy = fig.add_subplot(gs[0, 0])
    ax_3d = fig.add_subplot(gs[0, 1], projection="3d")

    hand_str = align.get("handedness", "—")
    if align.get("det") is not None:
        hand_str = f"{hand_str}, det = {align['det']:+.3f}"
    fig.suptitle(
        f"Accelerometer Physical Alignment — Hexapod Deck, Force Plates & RGB Sensor Axes ({hand_str})",
        fontsize=12.2,
        fontweight="bold",
        y=0.96,
    )

    # ── Left Panel: Top-Down XY Deck View ─────────────────────────────────
    ax_xy.set_title("Top-Down XY Deck View (Looking Down −Z)", fontsize=10.2, fontweight="bold")
    # 1.0 x 1.0 m hexapod top deck
    ax_xy.add_patch(
        Rectangle((-0.50, -0.50), 1.0, 1.0, facecolor="#f8fafc", edgecolor="#94a3b8", lw=1.6, zorder=1)
    )
    ax_xy.axhline(0.0, color="#cbd5e1", ls="--", lw=0.8, zorder=1)
    ax_xy.axvline(0.0, color="#cbd5e1", ls="--", lw=0.8, zorder=1)
    ax_xy.plot(0.0, 0.0, "+", color="#334155", ms=8, mew=1.5, zorder=4)
    ax_xy.text(0.012, -0.025, "(0, 0)", fontsize=7.5, color="#475569", ha="left", va="top", zorder=4)
    ax_xy.text(0.48, -0.47, "Hexapod Deck (1.0 × 1.0 m)", fontsize=7.8, color="#64748b", ha="right", va="bottom")

    # Platform +X Sway (Right) & +Y Surge (Forward) reference arrows in lower-left corner
    ref_x, ref_y, ref_len = -0.43, -0.43, 0.16
    ax_xy.annotate(
        "", xy=(ref_x + ref_len, ref_y), xytext=(ref_x, ref_y),
        arrowprops=dict(arrowstyle="-|>,head_width=0.28,head_length=0.45", color="#334155", lw=1.6),
        zorder=5,
    )
    ax_xy.annotate(
        "", xy=(ref_x, ref_y + ref_len), xytext=(ref_x, ref_y),
        arrowprops=dict(arrowstyle="-|>,head_width=0.28,head_length=0.45", color="#334155", lw=1.6),
        zorder=5,
    )
    ax_xy.text(ref_x + ref_len + 0.01, ref_y, "+X Sway\n(Right)", fontsize=7.6, fontweight="bold",
               color="#334155", ha="left", va="center", zorder=5)
    ax_xy.text(ref_x, ref_y + ref_len + 0.015, "+Y Surge\n(Forward)", fontsize=7.6, fontweight="bold",
               color="#334155", ha="center", va="bottom", zorder=5)

    # Two grey Bertec force plates (0.20 x 0.20 m at x = ±0.125 m, y = 0)
    for fp_x, fp_lbl in ((-0.125, "Left FP"), (+0.125, "Right FP")):
        ax_xy.add_patch(
            Rectangle(
                (fp_x - 0.10, -0.10), 0.20, 0.20,
                facecolor="#9ca3af", edgecolor="#374151", lw=1.6, alpha=0.88, zorder=3,
            )
        )
        ax_xy.text(
            fp_x, 0.0, f"{fp_lbl}\n({fp_x:+.3f}, 0)", fontsize=8.2, fontweight="bold",
            color="#111827", ha="center", va="center", zorder=4,
        )

    # Accelerometer housing at accel_pos_m[:2]
    ax_xy.add_patch(
        FancyBboxPatch(
            (ax_x - 0.030, ax_y - 0.022), 0.060, 0.044,
            boxstyle="round,pad=0.005", facecolor="#1e293b", edgecolor="#0f172a", lw=1.3, zorder=5,
        )
    )
    ax_xy.text(
        ax_x - 0.02, ax_y - 0.075, f"Acc [{ax_x:+.2f}, {ax_y:+.2f}, {ax_z:+.2f}] m",
        fontsize=8.0, fontweight="bold", color="#0f172a", ha="center", va="top",
        bbox=dict(boxstyle="round,pad=0.22", facecolor="#ffffff", edgecolor="#cbd5e1", alpha=0.92),
        zorder=7,
    )

    # RGB calibrated arrows in XY (using ⊗ down / ⊙ up for near-vertical axes)
    arrow_len_xy = 0.20
    vert_count = 0
    for ch in ("ai13", "ai14", "ai15"):
        ci = channels.get(ch)
        if not ci or ci.get("unit_vec") is None:
            continue
        ux, uy, uz = (float(v) for v in ci["unit_vec"])
        clr = ci["color_hex"]
        inferred = bool(ci.get("inferred"))
        ls = "--" if inferred else "-"
        tag_inf = " (inf)" if inferred else ""
        if abs(uz) >= 0.85:
            # Near-vertical axis: draw ⊗ (into deck, DOWN -Z) or ⊙ (out of deck, UP +Z)
            r_circ = 0.024
            cx = ax_x + vert_count * 0.055
            cy = ax_y
            vert_count += 1
            ax_xy.add_patch(
                Circle((cx, cy), r_circ, facecolor="#ffffff", edgecolor=clr, lw=2.0, linestyle=ls, zorder=8)
            )
            if uz < 0.0:
                d_x = r_circ * 0.62
                ax_xy.plot([cx - d_x, cx + d_x], [cy - d_x, cy + d_x], color=clr, lw=1.8, zorder=9)
                ax_xy.plot([cx - d_x, cx + d_x], [cy + d_x, cy - d_x], color=clr, lw=1.8, zorder=9)
                sym_txt = f"{ch} ⊗ DOWN{tag_inf}"
            else:
                ax_xy.plot(cx, cy, "o", color=clr, ms=4.5, zorder=9)
                sym_txt = f"{ch} ⊙ UP{tag_inf}"
            ax_xy.annotate(
                sym_txt, xy=(cx + r_circ, cy),
                xytext=(cx + 0.14, cy - 0.02 - 0.055 * (vert_count - 1)),
                fontsize=8.2, fontweight="bold", color=clr, ha="left", va="center",
                arrowprops=dict(arrowstyle="-", color=clr, lw=0.9, ls=":"),
                bbox=dict(boxstyle="round,pad=0.18", facecolor="#ffffff", edgecolor=clr, alpha=0.92),
                zorder=9,
            )
        else:
            tx, ty = ax_x + arrow_len_xy * ux, ax_y + arrow_len_xy * uy
            ax_xy.annotate(
                "", xy=(tx, ty), xytext=(ax_x, ax_y),
                arrowprops=dict(arrowstyle="-|>,head_width=0.34,head_length=0.58", color=clr, lw=2.5, linestyle=ls),
                zorder=7,
            )
            lx, ly = ax_x + (arrow_len_xy + 0.045) * ux, ax_y + (arrow_len_xy + 0.045) * uy
            ax_xy.text(
                lx, ly, f"{ch}{tag_inf}", fontsize=8.6, fontweight="bold", color=clr,
                ha="center", va="center",
                bbox=dict(boxstyle="round,pad=0.15", facecolor="#ffffff", edgecolor="none", alpha=0.8),
                zorder=8,
            )

    ax_xy.set_xlim(-0.56, 0.56)
    ax_xy.set_ylim(-0.56, 0.56)
    ax_xy.set_aspect("equal", adjustable="box")
    ax_xy.set_xlabel("Sway X — Right (m)")
    ax_xy.set_ylabel("Surge Y — Forward (m)")
    ax_xy.grid(True, alpha=0.25)

    # ── Right Panel: 3D Isometric View ────────────────────────────────────
    ax_3d.set_title("3D Isometric View (Deck, Plates & Under-Deck Mount)", fontsize=10.2, fontweight="bold", pad=8)

    # Translucent hexapod deck slab at z = 0
    deck_poly = Poly3DCollection(
        [[(-0.50, -0.50, 0.0), (0.50, -0.50, 0.0), (0.50, 0.50, 0.0), (-0.50, 0.50, 0.0)]],
        facecolor="#cbd5e1", edgecolor="#64748b", linewidths=1.0, alpha=0.26,
    )
    ax_3d.add_collection3d(deck_poly)
    ax_3d.plot([-0.50, 0.50], [0.0, 0.0], [0.0, 0.0], color="#94a3b8", ls=":", lw=0.8)
    ax_3d.plot([0.0, 0.0], [-0.50, 0.50], [0.0, 0.0], color="#94a3b8", ls=":", lw=0.8)
    ax_3d.scatter([0.0], [0.0], [0.0], color="#334155", s=16, depthshade=False)

    # Two grey Bertec force plates on top (z = 0..0.02 m, x = ±0.125, y = 0)
    for fp_x, fp_lbl in ((-0.125, "Left FP"), (+0.125, "Right FP")):
        faces = _box_faces_3d(fp_x - 0.10, fp_x + 0.10, -0.10, 0.10, 0.0, 0.02)
        fp_poly = Poly3DCollection(faces, facecolor="#9ca3af", edgecolor="#374151", linewidths=0.8, alpha=0.90)
        ax_3d.add_collection3d(fp_poly)
        ax_3d.text(fp_x, 0.0, 0.035, fp_lbl, fontsize=7.8, fontweight="bold", color="#1f2937", ha="center", va="bottom")

    # Platform reference triad at deck corner (-0.42, -0.42, 0.0)
    rx3, ry3, rz3, rl3 = -0.42, -0.42, 0.0, 0.14
    for dx, dy, dz, lbl in ((rl3, 0.0, 0.0, "+X"), (0.0, rl3, 0.0, "+Y"), (0.0, 0.0, rl3, "+Z")):
        ax_3d.quiver(rx3, ry3, rz3, dx, dy, dz, color="#475569", lw=1.2, arrow_length_ratio=0.22)
        ax_3d.text(rx3 + dx * 1.18, ry3 + dy * 1.18, rz3 + dz * 1.18, lbl, fontsize=7.2, color="#475569", ha="center")

    # Dashed drop-line from deck projection down to accelerometer housing
    ax_3d.plot([ax_x, ax_x], [ax_y, ax_y], [0.0, ax_z], color="#334155", ls="--", lw=1.4)
    ax_3d.scatter([ax_x], [ax_y], [0.0], color="#64748b", s=18, depthshade=False)

    # 3D accelerometer housing box at accel_pos_m
    hx, hy, hz = 0.028, 0.022, 0.010
    acc_poly = Poly3DCollection(
        _box_faces_3d(ax_x - hx, ax_x + hx, ax_y - hy, ax_y + hy, ax_z - hz, ax_z + hz),
        facecolor="#1e293b", edgecolor="#0f172a", linewidths=0.9, alpha=0.95,
    )
    ax_3d.add_collection3d(acc_poly)
    ax_3d.text(
        ax_x + 0.05, ax_y - 0.05, ax_z + 0.02,
        f"Acc [{ax_x:+.2f}, {ax_y:+.2f}, {ax_z:+.2f}] m",
        fontsize=7.6, fontweight="bold", color="#0f172a", ha="left",
    )

    # 3D RGB calibrated XYZ arrows
    arrow_len_3d = 0.22
    for ch in ("ai13", "ai14", "ai15"):
        ci = channels.get(ch)
        if not ci or ci.get("unit_vec") is None:
            continue
        ux, uy, uz = (float(v) for v in ci["unit_vec"])
        clr = ci["color_hex"]
        inferred = bool(ci.get("inferred"))
        ax_3d.quiver(
            ax_x, ax_y, ax_z,
            arrow_len_3d * ux, arrow_len_3d * uy, arrow_len_3d * uz,
            color=clr, lw=2.5, arrow_length_ratio=0.18, linestyle="--" if inferred else "-",
        )
        lx = ax_x + (arrow_len_3d * 1.15) * ux
        ly = ax_y + (arrow_len_3d * 1.15) * uy
        lz = ax_z + (arrow_len_3d * 1.15) * uz
        ax_3d.text(
            lx, ly, lz, f"{ch}{' (inf)' if inferred else ''}",
            fontsize=8.4, fontweight="bold", color=clr, ha="center", va="center",
        )

    ax_3d.set_xlim(-0.52, 0.52)
    ax_3d.set_ylim(-0.52, 0.52)
    ax_3d.set_zlim(-0.35, 0.20)
    ax_3d.set_box_aspect((1.04, 1.04, 0.58))
    ax_3d.view_init(elev=25, azim=-52)
    ax_3d.set_xlabel("Sway X (m)", fontsize=8.5, labelpad=4)
    ax_3d.set_ylabel("Surge Y (m)", fontsize=8.5, labelpad=4)
    ax_3d.set_zlabel("Heave Z (m)", fontsize=8.5, labelpad=4)
    ax_3d.tick_params(labelsize=7.5)

    # Plain-English footer summary inside figure
    summary_lines = list(align.get("summary_lines") or [])
    pw = align.get("pairwise_angles_deg") or {}
    if pw:
        pw_txt = ", ".join(f"{k.replace('_', '–')} = {v:.1f}°" for k, v in pw.items())
        summary_lines.append(f"Pairwise angles: {pw_txt}  |  Frame: {hand_str}")
    if summary_lines:
        fig.text(
            0.50, 0.025, "\n".join(summary_lines),
            ha="center", va="bottom", fontsize=8.3, color="#1e293b",
            bbox=dict(boxstyle="round,pad=0.45", facecolor="#f8fafc", edgecolor="#cbd5e1"),
        )

    saved, _ = svg_utils.save_svg(fig, out_svg)
    plt.close(fig)
    return saved


def _matrix_html(mat: Any, rows: list[str], cols: list[str], fmt: str = "+.3f") -> str:
    arr = np.asarray(mat, dtype=np.float64)
    head = "".join(f"<th>{html.escape(c)}</th>" for c in cols)
    body = "".join(
        f"<tr><td><code>{html.escape(rows[i] if i < len(rows) else str(i))}</code></td>"
        + "".join(f"<td>{v:{fmt}}</td>" for v in arr[i]) + "</tr>"
        for i in range(arr.shape[0])
    )
    return f'<table class="mat"><thead><tr><th></th>{head}</tr></thead><tbody>{body}</tbody></table>'


def _cal_appendix_html(
    res: dict[str, Any],
    dw: dict[str, Any],
    fig6: Path | None,
    fig7: Path | None = None,
) -> str:
    """HTML for the Calibration & Deadweight Validation Appendix (placed right before <footer>)."""
    cal = res.get("cal_obj") or {}

    def _b(ok: bool, good: str, bad: str) -> str:
        return f'<span class="badge {"badge-ok" if ok else "badge-warn"}">{html.escape(good if ok else bad)}</span>'

    parts: list[str] = ['<section class="card appendix" id="cal-deadweight-appendix">',
                        "<h2>Appendix — Calibration &amp; Deadweight Validation</h2>"]

    # A. Calibration result & matrices
    if dw["has_cal"]:
        mh = cal.get("mount_health") or {}
        mh_status = str(mh.get("status", "—"))
        mh_metrics = ", ".join(f"{k} = {v}" for k, v in (mh.get("metrics") or {}).items()) or "—"
        mh_issues = "; ".join(str(s) for s in (mh.get("issues") or [])) or "none"
        r2s = cal.get("pose_fit_r2") or {}
        sens = cal.get("estimated_sens_mv_per_g") or {}
        parts.append(f"""
        <h3>Calibration Result (<code>{html.escape(Path(str(res.get('accel_cal_used', ''))).name)}</code>, created {html.escape(str(cal.get('created_utc', '—')))})</h3>
        <table>
          <tbody>
            <tr><td>Bertec amplifier delay <code>Δt_amp = force_lag_ms</code></td><td><strong>{int(cal.get('force_lag_ms', 0) or 0):+d} ms</strong></td></tr>
            <tr><td>Hexapod pose readback lag <code>pose_lag_ms</code></td><td>{int(cal.get('pose_lag_ms', 0) or 0):+d} ms (pose fit RMS {_safe_float(cal.get('pose_fit_rms_mm')):.2f} mm; R² {html.escape(', '.join(f'{k} {v}' for k, v in r2s.items()))})</td></tr>
            <tr><td>Command → motion actuation lag <code>cmd_actuation_lag_ms</code></td><td>{int(cal.get('cmd_actuation_lag_ms', 0) or 0):+d} ms</td></tr>
            <tr><td>Moves used / axes / unloaded</td><td>{cal.get('n_moves_used', '—')} / {cal.get('n_moves_total', '—')} moves, axes {html.escape(', '.join(cal.get('axes_excited') or []))}, unloaded = {cal.get('unloaded')} (cal Fz median {_safe_float(cal.get('fz_median_N')):.1f} N)</td></tr>
            <tr><td>Accelerometer sensitivity</td><td>{html.escape(', '.join(f'{k} {v} mV/g' for k, v in sens.items()))}</td></tr>
            <tr><td><code>mount_health</code></td><td>{_b(mh_status.upper() == 'OK', mh_status, mh_status)} &nbsp;{html.escape(mh_metrics)}<br>Issues: {html.escape(mh_issues)}</td></tr>
          </tbody>
        </table>""")
        s_rows = list(cal.get("S_rows") or ["sway_ms2", "surge_ms2", "heave_ms2"])
        k_rows = list(cal.get("K_rows") or ["Fx_N", "Fy_N", "Fz_N", "Mx_Nm", "My_Nm", "Mz_Nm"])
        k_cols = list(cal.get("K_cols") or ["ai13", "ai14", "ai15"])
        mats = [("Sensitivity S (m/s² per V)", _matrix_html(cal["S_ms2_per_v"], s_rows, list(cal.get("S_cols") or k_cols), "+.3f"))]
        for key in ("K_right", "K_left", "K_total"):
            if key in cal:
                mats.append((f"{key} (N or N·m per V)", _matrix_html(cal[key], k_rows, k_cols, "+.2f")))
        parts.append('<h3>Calibration Matrices</h3><div class="mat-grid">' + "".join(
            f'<div><div class="note"><strong>{html.escape(t)}</strong></div>{m}</div>' for t, m in mats) + "</div>")

        # Plain-English accelerometer axis orientation summary + visual alignment figure (07_accel_alignment.svg)
        from uofc_hexa.expt import accel_cal
        align = res.get("accel_alignment") or accel_cal.describe_accel_alignment(cal)
        al_rows = []
        for ch in ("ai13", "ai14", "ai15"):
            ci = (align.get("channels") or {}).get(ch)
            if not ci:
                continue
            uv = ci.get("unit_vec")
            uv_str = f"[{uv[0]:+.3f}, {uv[1]:+.3f}, {uv[2]:+.3f}]" if uv is not None else "—"
            sens_str = f"{ci['sens_mv_per_g']:.1f} mV/g" if ci.get("sens_mv_per_g") is not None else "—"
            al_rows.append(
                f'<tr><td><span class="ch-dot" style="background:{html.escape(ci["color_hex"])}"></span>'
                f'<code>{html.escape(ch)}</code> ({html.escape(ci["color_name"])})</td>'
                f"<td><code>{html.escape(uv_str)}</code></td>"
                f"<td>{html.escape(sens_str)}</td>"
                f"<td>{html.escape(ci['description'])}</td></tr>"
            )
        pw = align.get("pairwise_angles_deg") or {}
        pw_txt = ", ".join(f"{k.replace('_', '–')} = {v:.1f}°" for k, v in pw.items()) or "—"
        hand_txt = str(align.get("handedness") or "—")
        if align.get("det") is not None:
            hand_txt = f"{hand_txt} (det = {align['det']:+.4f})"
        parts.append(f"""
        <h3>Accelerometer Axis Alignment (Plain-English Orientation)</h3>
        <table>
          <thead><tr><th>Channel</th><th>Unit Vector [+Sway, +Surge, +Heave]</th><th>Sensitivity</th><th>Plain-English Direction</th></tr></thead>
          <tbody>{''.join(al_rows)}</tbody>
        </table>
        <p class="note">Pairwise sensor-axis angles: {html.escape(pw_txt)} &nbsp;|&nbsp; Triad handedness: <strong>{html.escape(hand_txt)}</strong>.</p>""")
        if fig7 is not None:
            parts.append(
                f'<h3>7. Accelerometer Physical Alignment (Hexapod Deck &amp; Bertec Force Plates)</h3>'
                f'<p class="note">Top-down XY deck view (left) and 3D isometric view (right) showing the two grey Bertec force plates '
                f'at x = ±0.125 m and the calibrated RGB sensor axes at Acc [−0.05, +0.30, −0.05] m. '
                f'(Saved as <code>{html.escape(fig7.name)}</code>)</p>'
                f'<img class="fig" src="data:image/svg+xml;base64,{_b64_svg(fig7)}" alt="Accelerometer physical alignment on hexapod deck">'
            )

        apm = cal.get("apparent_plate_mass_kg") or {}
        pc = cal.get("plate_cancellation") or {}
        pc_rows = "".join(
            f"<tr><td><code>{html.escape(k)}</code></td><td>{v.get('raw_rms', float('nan')):.3f}</td>"
            f"<td>{v.get('residual_rms', float('nan')):.3f}</td><td>{-v.get('reduction_pct', float('nan')):+.1f}%</td>"
            f"<td>{v.get('right_res_rms', float('nan')):.3f} / {v.get('left_res_rms', float('nan')):.3f}</td></tr>"
            for k, v in pc.items()
        )
        unl = dw.get("unloaded_resid") or {}
        unl_rows = "".join(
            f"<tr><td>In-session unloaded {html.escape(nm)} (Total, N = {dw['n_unloaded']} moves)</td><td>{r:.3f}</td><td>{c:.3f}</td><td>{-pct:+.1f}%</td><td>—</td></tr>"
            for nm, (r, c, pct) in unl.items()
        )
        parts.append(f"""
        <p class="note">Apparent unloaded plate-top mass (|K·S| / |S|²): {html.escape(', '.join(f'{k} {v} kg' for k, v in apm.items()) or '—')}.</p>
        <h3>Unloaded Cancellation (Raw RMS → Residual RMS)</h3>
        <table>
          <thead><tr><th>Channel</th><th>Raw RMS</th><th>Residual RMS</th><th>Reduction</th><th>Right / Left residual</th></tr></thead>
          <tbody>{pc_rows}{unl_rows}</tbody>
        </table>""")
    else:
        parts.append('<div class="callout-warn"><strong>No unloaded accel_cal*.json found for this session</strong> — '
                     "calibration matrices, dynamic mass and friction cone are unavailable; tare and static mass only.</div>")

    # B. Deadweight / load mass identification
    tare_note = html.escape(dw["tare_source"])
    tare_cls = "note" if dw["tare_present"] else "callout-warn"
    rows = []
    for p in _PLATES:
        pl = dw["plates"][p]
        ok = pl["verdict"] == "no_slip"
        verdict = _b(ok, "AGREE", "CHECK") if pl["verdict"] != "n/a" else ("empty" if pl["empty"] and np.isfinite(pl["m_static_kg"]) else "—")
        rows.append(
            f"<tr><td><strong>{_PLATE_LABEL[p]}</strong></td>"
            f"<td>{_fmt_num(pl['tare_n'], '+.2f', ' N')}</td>"
            f"<td>{_fmt_num(pl['fz_raw_static_n'], '.2f', ' N')}</td>"
            f"<td>{_fmt_num(pl['dfz_n'], '+.2f', ' N')}</td>"
            f"<td><strong>{_fmt_num(pl['m_static_kg'], '.2f', ' kg')}</strong></td>"
            f"<td><strong>{_fmt_num(pl['m_dyn_kg'], '.2f', ' kg')}</strong></td>"
            f"<td>{_fmt_num(pl['agreement_pct'], '.1f', '%')}</td>"
            f"<td>{_fmt_num(pl['r2'], '.3f')}</td>"
            f"<td>{_fmt_num(pl['resid_rms_n'], '.2f', ' N')}</td>"
            f"<td>{verdict}</td></tr>"
        )
    parts.append(f"""
    <h3>Deadweight / Load Mass Identification (unloaded moves: {dw['n_unloaded']}, loaded moves: {dw['n_loaded']})</h3>
    <div class="{tare_cls}">Empty-plate Fz tare: {tare_note}.</div>
    <table>
      <thead><tr><th>Plate</th><th>Empty Fz tare</th><th>Raw Fz (loaded)</th><th>ΔFz = Fz − tare</th><th>Static mass ΔFz/g</th>
      <th>Dynamic mass m_dyn</th><th>m_dyn / m_static</th><th>Fit R²</th><th>Residual RMS</th><th>Status</th></tr></thead>
      <tbody>{''.join(rows)}</tbody>
    </table>
    <p class="note">m_dyn: through-origin fit of 20 Hz LP compensated shear vs. calibrated acceleration shifted by Δt_amp
    (<code>a_al = accel_cal._shift_rows(acc_lp, {dw['force_lag_ms']})</code>) along each loaded move's axis, g = {G_MS2} m/s².</p>""")

    # C. Friction cone bounds
    f_rows = []
    for p in _PLATES:
        pl = dw["plates"][p]
        if not np.isfinite(pl["mu_req_peak"]):
            continue
        f_rows.append(
            f"<tr><td><strong>{_PLATE_LABEL[p]}</strong></td><td>{pl['mu_req_peak']:.3f}</td><td>{pl['theta_deg']:.2f}°</td>"
            f"<td>{dw['a_horiz_peak_g']:.3f}</td><td>{html.escape(pl['bound_text'])}</td></tr>"
        )
    if f_rows:
        parts.append(f"""
        <h3>Friction Cone Bounds (min / max)</h3>
        <table>
          <thead><tr><th>Plate</th><th>μ_req,peak</th><th>Cone half-angle θ = atan(μ)</th><th>Rigid-body demand a_horiz,peak / g</th><th>Bound</th></tr></thead>
          <tbody>{''.join(f_rows)}</tbody>
        </table>
        <p class="note">μ_req(t) = hypot(Fx_comp,0, Fy_comp,0) / max(Fz_comp − tare, 1 N). No-slip criterion: R² ≥ {_NO_SLIP_R2}
        and {_NO_SLIP_RATIO[0]} ≤ m_dyn / m_static ≤ {_NO_SLIP_RATIO[1]}.</p>""")
    else:
        parts.append('<h3>Friction Cone Bounds (min / max)</h3><p class="note">Not available (needs a loaded plate and an unloaded accel calibration).</p>')

    # D. Filter properties
    parts.append("<h3>Filter Properties (as applied in <code>accel_cal.py</code>)</h3><table><thead><tr><th>Stage</th><th>Setting</th><th>Details</th></tr></thead><tbody>"
                 + "".join(f"<tr><td>{html.escape(a)}</td><td><strong>{html.escape(b)}</strong></td><td>{html.escape(c)}</td></tr>" for a, b, c in dw["filters"])
                 + "</tbody></table>")

    # E. Suggestions
    parts.append("<h3>Suggestions / Next Steps</h3><ol class=\"suggest\">"
                 + "".join(f"<li>{html.escape(s)}</li>" for s in dw["suggestions"]) + "</ol>")

    if fig6 is not None:
        parts.append(
            f'<h3>6. Calibration &amp; Deadweight Validation Figure</h3>'
            f'<p class="note">A: unloaded post-subtraction residual; B: F_comp vs. a mass regression; C: absolute Fz per plate; '
            f'D: friction cone. (Saved as <code>{html.escape(fig6.name)}</code>)</p>'
            f'<img class="fig" src="data:image/svg+xml;base64,{_b64_svg(fig6)}" alt="Calibration and deadweight validation">'
        )
    parts.append("</section>")
    return "\n".join(parts)


def _fmt_num(val: float, fmt: str = ".1f", suffix: str = "") -> str:
    return f"{val:{fmt}}{suffix}" if np.isfinite(val) else "—"


def generate_html_report(
    npz_path: str | Path,
    out_dir: str | Path | None = None,
    *,
    cal_path: str | Path | None = None,
) -> dict[str, Any]:
    """Run full analysis, save SVG figures, and write a self-contained HTML report.

    If `cal_path` is provided (or `accel_cal.json` sits next to `npz_path`), overlays the exact
    unloaded calibrated `K_plate` inertial subtraction on `04_inertial_compensation.svg`.
    Returns dict with keys: `html_path`, `out_dir`, `figures` (list[Path]), `analysis`.
    """
    res = analyze_session(npz_path)
    # Optional unloaded accel_cal*.json overlay (newest timestamped cal in same folder if --cal omitted)
    if res["inertial"].get("available"):
        try:
            from uofc_hexa.expt import accel_cal
            if cal_path is not None:
                resolved_cal = Path(cal_path).expanduser()
            else:
                cands = accel_cal.find_calibration_jsons(res["path"].parent)
                resolved_cal = cands[-1] if cands else (res["path"].parent / "accel_cal.json")
            if resolved_cal.is_file():
                cal_obj = accel_cal.load_calibration_json(resolved_cal)
                cal_comp = accel_cal.apply_plate_inertial_compensation(
                    res["data"], res["col"], cal_obj, t=res["t"], track_drift=True, lp_hz=20.0
                )
                res["cal_obj"] = cal_obj
                res["cal_comp"] = cal_comp
                res["accel_cal_used"] = str(resolved_cal)
                if res["inertial"].get("comp"):
                    K_tot = np.asarray(cal_obj["K_total"], dtype=np.float64)
                    comp = res["inertial"]["comp"]
                    ai_stack = np.column_stack([comp["m_ai"][ch] for ch in accel_cal.AUX_CHANNELS])
                    f_lag = int(cal_obj.get("force_lag_ms", 0) or 0)
                    ai_stack = accel_cal._shift_rows(ai_stack, f_lag)
                    fy_art = ai_stack @ K_tot[1]
                    comp["fy_cal"] = comp["m_fy"] - fy_art
        except Exception:
            pass
    target_dir = Path(out_dir).expanduser() if out_dir is not None else (res["path"].parent / f"{res['stem']}_report")
    target_dir.mkdir(parents=True, exist_ok=True)

    figs: list[tuple[str, str, Path]] = []
    p1 = _plot_overview(res, target_dir / "01_session_overview.svg")
    figs.append(("1. Session Overview — Trajectory, Forces, CoP & Relay Loop",
                 "Full trimmed active session showing commanded vs. actual platform motion, AP/ML shear and vertical forces, CoP, and 100 Hz relay loop timing.", p1))

    p2 = _plot_trial_tracking(res, target_dir / "02_trial_tracking.svg")
    figs.append(("2. Trial-Aligned Tracking, Tilt, Forces & CoP",
                 "All perturbations aligned to Speedgoat onset (events bit 1), highlighting Trial 1 vs. later trials, transient platform tilt, and mean ± SD shear & CoP.", p2))

    p3 = _plot_drops_and_timing(res, target_dir / "03_drops_and_timing.svg")
    figs.append(("3. Packet, Command & Pose-Read Timing Diagnostics",
                 "Inter-packet timing distributions across all three links: 1 kHz Speedgoat RX, 100 Hz Host→Speedgoat commands, 100 Hz Hexapod relay, and 20 Hz SDK pose readbacks.", p3))

    p4 = _plot_inertial(res, target_dir / "04_inertial_compensation.svg")
    if p4 is not None:
        figs.append(("4. AI 13–15 Accelerometer & Surge Inertial Compensation",
                     "Auxiliary analog accelerometer diagnostics, kinematic lag & sensitivity fit against commanded surge acceleration, TTL sync verification, and compensated AP shear.", p4))

    p5 = _plot_surge_pos_and_forces(res, target_dir / "05_surge_pos_and_forces.svg")
    if p5 is not None:
        figs.append(("5. Time-Aligned Surges: Position + Raw vs. Compensated Forces (Shared X-Axis)",
                     "Direct stacked comparison of commanded/actual surge position above raw vs. inertia-compensated Fy, Fx, and absolute per-plate Fz (Total / Right / Left) on one shared time axis.", p5))

    # Calibration & Deadweight Validation Appendix (+ Figures 6 & 7 when an unloaded accel cal is available)
    appendix_html = ""
    p6: Path | None = None
    p7: Path | None = None
    try:
        dw = compute_cal_deadweight_validation(res)
        res["deadweight"] = dw
        if dw["has_cal"]:
            from uofc_hexa.expt import accel_cal
            res["accel_alignment"] = accel_cal.describe_accel_alignment(res["cal_obj"])
            p6 = _plot_cal_deadweight(res, dw, target_dir / "06_calibration_and_deadweight.svg")
            p7 = _plot_accel_alignment(res, target_dir / "07_accel_alignment.svg")
        appendix_html = _cal_appendix_html(res, dw, p6, p7)
    except Exception as exc:  # never lose the main report because of the appendix
        import sys
        print(f"WARNING: calibration/deadweight appendix failed: {exc!r}", file=sys.stderr)
        appendix_html = (
            '<section class="card appendix" id="cal-deadweight-appendix"><h2>Appendix — Calibration &amp; Deadweight Validation</h2>'
            f'<div class="callout-warn">Appendix could not be computed: {html.escape(repr(exc))}</div></section>'
        )

    d = res["drops"]
    subj = res["subject"]
    subj_name = str(subj.get("name") or "—")
    subj_h = f"{subj['height_cm']} cm" if subj.get("height_cm") is not None else "—"
    subj_leg = f"{subj['leg_length_cm']} cm" if subj.get("leg_length_cm") is not None else "—"
    soft_count = sum(1 for ti in res["trials"] if ti["soft_start"])
    inert = res["inertial"]
    comp = inert.get("comp") or {}

    def _badge(ok: bool, good_txt: str, warn_txt: str) -> str:
        cls = "badge-ok" if ok else "badge-warn"
        return f'<span class="badge {cls}">{html.escape(good_txt if ok else warn_txt)}</span>'

    # Per-trial rows HTML
    trial_rows_html = []
    for ti in res["trials"]:
        st_badge = _badge(not ti["soft_start"], "OK", "SOFT-START")
        trial_rows_html.append(
            f"<tr>"
            f"<td>T{ti['trial']}</td>"
            f"<td>{ti['onset_s']:.2f} s</td>"
            f"<td>{html.escape(ti['axis'])}</td>"
            f"<td>{ti['distance_mm']:+.1f} mm</td>"
            f"<td>{ti['duration_ms']:.0f} ms</td>"
            f"<td>{_fmt_num(ti['lag10_ms'], '.1f', ' ms')}</td>"
            f"<td>{_fmt_num(ti['lag50_ms'], '.1f', ' ms')}</td>"
            f"<td>{_fmt_num(ti['arr_err_mm'], '.1f', ' mm')}</td>"
            f"<td>{_fmt_num(ti['max_roll_deg'], '.2f', '°')} / {_fmt_num(ti['max_pitch_deg'], '.2f', '°')}</td>"
            f"<td>{st_badge}</td>"
            f"</tr>"
        )

    # Accelerometer & inertial compensation section HTML
    inertial_html = ""
    if inert.get("available"):
        ch_rows = []
        for ch in ("ai13", "ai14", "ai15"):
            ci = inert["channels"][ch]
            ch_rows.append(
                f"<tr><td><code>{ch}</code></td>"
                f"<td>{ci['baseline_v']:+.4f} V</td>"
                f"<td>{ci['quiet_rms_mv']:.2f} mV</td>"
                f"<td>{ci['drift_mv_min']:+.1f} mV/min</td>"
                f"<td>[{ci['min_v']:+.3f}, {ci['max_v']:+.3f}] V</td>"
                f"<td>{ci['r_vs_surge_cmd']:+.3f} ({ci['lag_ms']:+d} ms)</td>"
                f"<td>{html.escape(ci['note'])}</td></tr>"
            )
        warn_html = ""
        if inert["warnings"]:
            items = "".join(f"<li>{html.escape(w)}</li>" for w in inert["warnings"])
            warn_html = f'<div class="callout-warn"><strong>Hardware / Wiring Check:</strong><ul>{items}</ul></div>'

        comp_table = ""
        if comp:
            comp_table = f"""
            <h3>Surge Inertial Compensation Summary (<code>{html.escape(inert['surge_channel'])}</code>, N = {comp['n_surge_trials']} surge trials, per-trial baseline-zeroed)</h3>
            <table>
              <thead>
                <tr><th>Method</th><th>Gain (N/V)</th><th>Effective Mass</th><th>Early Spike RMS (50–180 ms)</th><th>Full Move RMS (0–650 ms)</th></tr>
              </thead>
              <tbody>
                <tr><td>Raw <code>Fy_tot</code> (uncompensated)</td><td>—</td><td>—</td><td>{comp['rms_raw_early']:.2f} N</td><td>{comp['rms_raw_full']:.2f} N</td></tr>
                <tr><td><strong>Early-onset <code>{html.escape(inert['surge_channel'])}</code> (50–180 ms)</strong></td><td>{comp['k_early_n_per_v']:+.1f}</td><td>~{_fmt_num(comp['m_eff_early_kg'], '.1f', ' kg')}</td><td><strong>{comp['rms_early_fit_early']:.2f} N (-{comp['reduction_early_pct']:.1f}%)</strong></td><td>{comp['rms_early_fit_full']:.2f} N</td></tr>
                <tr><td>Full-move OLS (0–650 ms)</td><td>{comp['k_full_n_per_v']:+.1f}</td><td>~{_fmt_num(comp['m_eff_full_kg'], '.1f', ' kg')}</td><td>{comp['rms_full_fit_early']:.2f} N</td><td>{comp['rms_full_fit_full']:.2f} N (-{comp['reduction_full_pct']:.1f}%)</td></tr>
                <tr><td>Signed horizontal norm</td><td>{comp['k_norm_n_per_v']:+.1f}</td><td>—</td><td>{comp['rms_norm_fit_early']:.2f} N</td><td>{comp['rms_norm_fit_full']:.2f} N</td></tr>
              </tbody>
            </table>
            <p class="note">Fitted sensitivity for <code>{html.escape(inert['surge_channel'])}</code> vs. commanded surge accel (+{inert['lag_ms']} ms lag, r = {inert['r_active']:.3f}):
            <strong>{_fmt_num(inert['sens_mv_per_ms2'], '.1f', ' mV/(m/s²)')}</strong> (~{_fmt_num(inert['sens_mv_per_g'], '.0f', ' mV/g')}).
            Median vertical load = <strong>{res['fz_median_N']:.0f} N</strong> (for an exact plate-only matrix K_plate without human body mass, record one unloaded surge+sway calibration run).</p>
            """

        inertial_html = f"""
        <section class="card">
          <h2>AI 13–15 Accelerometer &amp; Inertial Compensation</h2>
          {warn_html}
          <table>
            <thead>
              <tr><th>Channel</th><th>Quiet Baseline</th><th>Quiet RMS</th><th>Drift</th><th>Range</th><th>Corr vs Cmd Surge Accel</th><th>Diagnostic</th></tr>
            </thead>
            <tbody>{''.join(ch_rows)}</tbody>
          </table>
          {comp_table}
        </section>
        """

    # Figure gallery HTML (embedded base64 vector SVG so HTML is 100% standalone!)
    figs_html = []
    for title, caption, fpath in figs:
        b64 = _b64_svg(fpath)
        figs_html.append(
            f'<section class="card">'
            f'<h2>{html.escape(title)}</h2>'
            f'<p class="note">{html.escape(caption)} (Saved as <code>{html.escape(fpath.name)}</code>)</p>'
            f'<img class="fig" src="data:image/svg+xml;base64,{b64}" alt="{html.escape(title)}">'
            f'</section>'
        )

    inertial_kpi = (
        f'<div class="kpi"><div class="kpi-lbl">Inertial Spike Cut</div>'
        f'<div class="kpi-val ok">-{comp["reduction_early_pct"]:.1f}%</div>'
        f'<div class="kpi-sub">{html.escape(inert["surge_channel"])} r={inert["r_active"]:.3f} (+{inert["lag_ms"]} ms)</div></div>'
        if (inert.get("available") and comp)
        else '<div class="kpi"><div class="kpi-lbl">AI 13–15 Accel</div><div class="kpi-val muted">Unplugged</div><div class="kpi-sub">No live aux accel</div></div>'
    )

    home_xyz_list = res.get("home_xyz_mm") or [0.0, 0.0, 0.0]
    home_meta_html = (
        f" &nbsp;|&nbsp; Home: <strong>[{home_xyz_list[0]:g}, {home_xyz_list[1]:g}, {home_xyz_list[2]:g}] mm</strong>"
        if any(abs(float(v)) > 1e-6 for v in home_xyz_list)
        else ""
    )
    sk_stats = res.get("stationkeep_stats")
    sk_html = ""
    if isinstance(sk_stats, dict) and sk_stats:
        sk_rows = []
        for blk_name, st_d in sk_stats.items():
            if not isinstance(st_d, dict):
                continue
            sk_rows.append(
                f"<tr><td>{html.escape(str(blk_name))}</td>"
                f"<td>{st_d.get('n', '—')}</td>"
                f"<td>{st_d.get('boundary_forced_n', 0)} ({_fmt_num(_safe_float(st_d.get('boundary_forced_pct')), '.1f', '%')})</td>"
                f"<td>{_fmt_num(_safe_float(st_d.get('max_excursion_mm')), '.1f', ' mm')}</td>"
                f"<td>{_fmt_num(_safe_float(st_d.get('min_margin_mm')), '.1f', ' mm')}</td>"
                f"<td>{st_d.get('nodes', '—')} / {st_d.get('backtracks', '—')}</td></tr>"
            )
        if sk_rows:
            sk_html = (
                '<section class="card"><h2>Stationkeep Walk Summary</h2>'
                "<table><thead><tr><th>Block</th><th>Trials</th><th>Boundary-Forced</th>"
                "<th>Max Excursion</th><th>Min Reach Margin</th><th>Nodes / Backtracks</th></tr></thead>"
                f"<tbody>{''.join(sk_rows)}</tbody></table></section>"
            )

    doc_html = f"""<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Hexapod Session Report — {html.escape(res['stem'])}</title>
  <style>
    :root {{
      --bg: #0f172a; --panel: #1e293b; --border: #334155;
      --text: #e2e8f0; --muted: #94a3b8; --accent: #38bdf8;
      --ok: #22c55e; --warn: #f59e0b; --err: #ef4444;
    }}
    * {{ box-sizing: border-box; }}
    body {{
      margin: 0; padding: 24px; background: var(--bg); color: var(--text);
      font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
      line-height: 1.45;
    }}
    .wrap {{ max-width: 1360px; margin: 0 auto; }}
    header {{
      display: flex; flex-wrap: wrap; justify-content: space-between; align-items: baseline;
      border-bottom: 1px solid var(--border); padding-bottom: 14px; margin-bottom: 20px;
    }}
    h1 {{ margin: 0; font-size: 22px; color: #f8fafc; }}
    h2 {{ margin: 0 0 12px 0; font-size: 16px; color: #f1f5f9; }}
    h3 {{ margin: 16px 0 8px 0; font-size: 14px; color: #cbd5e1; }}
    .meta-line {{ color: var(--muted); font-size: 13px; margin-top: 6px; }}
    .kpis {{
      display: grid; grid-template-columns: repeat(auto-fit, minmax(180px, 1fr));
      gap: 12px; margin-bottom: 20px;
    }}
    .kpi {{
      background: var(--panel); border: 1px solid var(--border); border-radius: 10px; padding: 14px;
    }}
    .kpi-lbl {{ font-size: 11px; text-transform: uppercase; letter-spacing: 0.06em; color: var(--muted); }}
    .kpi-val {{ font-size: 24px; font-weight: 700; margin: 4px 0 2px 0; }}
    .kpi-val.ok {{ color: var(--ok); }}
    .kpi-val.warn {{ color: var(--warn); }}
    .kpi-val.muted {{ color: var(--muted); }}
    .kpi-sub {{ font-size: 12px; color: var(--muted); }}
    .card {{
      background: var(--panel); border: 1px solid var(--border); border-radius: 10px;
      padding: 18px; margin-bottom: 18px;
    }}
    table {{ width: 100%; border-collapse: collapse; font-size: 13px; margin-top: 6px; }}
    th, td {{ text-align: left; padding: 7px 10px; border-bottom: 1px solid var(--border); }}
    th {{ color: #cbd5e1; font-weight: 600; background: rgba(15, 23, 42, 0.45); }}
    tr:hover td {{ background: rgba(56, 189, 248, 0.05); }}
    code {{ background: rgba(15, 23, 42, 0.65); padding: 1px 5px; border-radius: 4px; font-size: 12px; }}
    .badge {{
      display: inline-block; padding: 2px 8px; border-radius: 999px; font-size: 11px; font-weight: 700;
    }}
    .badge-ok {{ background: rgba(34, 197, 94, 0.18); color: #4ade80; border: 1px solid rgba(34, 197, 94, 0.4); }}
    .badge-warn {{ background: rgba(245, 158, 11, 0.22); color: #fbbf24; border: 1px solid rgba(245, 158, 11, 0.45); }}
    .callout-warn {{
      background: rgba(245, 158, 11, 0.14); border-left: 4px solid var(--warn);
      padding: 10px 14px; border-radius: 6px; margin-bottom: 12px; font-size: 13px;
    }}
    .callout-warn ul {{ margin: 6px 0 0 18px; padding: 0; }}
    .note {{ color: var(--muted); font-size: 13px; margin: 6px 0 12px 0; }}
    img.fig {{ width: 100%; height: auto; border-radius: 8px; background: #ffffff; display: block; }}
    footer {{ text-align: center; color: var(--muted); font-size: 12px; margin-top: 24px; }}
    .mat-grid {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(300px, 1fr)); gap: 12px; }}
    .ch-dot {{ display: inline-block; width: 10px; height: 10px; border-radius: 50%; margin-right: 6px; vertical-align: middle; }}
    table.mat td, table.mat th {{ padding: 4px 8px; font-variant-numeric: tabular-nums; text-align: right; }}
    table.mat td:first-child, table.mat th:first-child {{ text-align: left; }}
    ol.suggest li {{ margin: 4px 0; font-size: 13px; }}
  </style>
</head>
<body>
  <div class="wrap">
    <header>
      <div>
        <h1>Hexapod Session Report — {html.escape(res['stem'])}</h1>
        <div class="meta-line">
          Protocol: <strong>{html.escape(res['protocol_name'])}</strong>{home_meta_html} &nbsp;|&nbsp;
          Subject: <strong>{html.escape(subj_name)}</strong> (Height: {html.escape(subj_h)}, Leg: {html.escape(subj_leg)}) &nbsp;|&nbsp;
          Load: <strong>{res['fz_median_N']:.0f} N</strong> &nbsp;|&nbsp;
          Active window: <strong>{res['duration_s']:.1f} s</strong> ({res['size_mb']:.2f} MB)
        </div>
      </div>
      <div class="meta-line">Generated {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}</div>
    </header>

    <div class="kpis">
      <div class="kpi">
        <div class="kpi-lbl">1 kHz SG Packets Lost</div>
        <div class="kpi-val {'ok' if d['full_packets_lost'] == 0 else 'warn'}">{d['full_packets_lost']}</div>
        <div class="kpi-sub">{d['full_packets_received']:,} rx ({d['full_effective_hz']:.2f} Hz)</div>
      </div>
      <div class="kpi">
        <div class="kpi-lbl">Host→SG Cmd Drops</div>
        <div class="kpi-val {'ok' if d['cmd_skipped'] == 0 and d['host_ok_drops'] == 0 else 'warn'}">{d['cmd_skipped']}</div>
        <div class="kpi-sub">{d['cmd_updates']:,} cmds, max dt {d['cmd_interval_max_ms']:.1f} ms</div>
      </div>
      <div class="kpi">
        <div class="kpi-lbl">Relay Stalls (&gt;25 ms)</div>
        <div class="kpi-val {'ok' if d['full_relay_stalls'] == 0 else 'warn'}">{d['full_relay_stalls']}</div>
        <div class="kpi-sub">mean {d['relay_dt_mean_ms']:.2f} ms, max {d['relay_dt_max_ms']:.2f} ms</div>
      </div>
      <div class="kpi">
        <div class="kpi-lbl">Pose Read Errors</div>
        <div class="kpi-val {'ok' if d['full_relay_read_errors'] == 0 else 'warn'}">{d['full_relay_read_errors']}</div>
        <div class="kpi-sub">{d['full_relay_rows']:,} relay rows ({_fmt_num(d['pose_update_median_ms'], '.1f', ' ms')} median)</div>
      </div>
      <div class="kpi">
        <div class="kpi-lbl">Trials / Soft-Starts</div>
        <div class="kpi-val {'ok' if soft_count == 0 else 'warn'}">{len(res['trials'])} / {soft_count}</div>
        <div class="kpi-sub">Wake motion: {'Yes (+5 mm heave)' if res['wake_detected'] else 'No'}</div>
      </div>
      {inertial_kpi}
    </div>

    <section class="card">
      <h2>Drop &amp; Timing Integrity Audit</h2>
      <table>
        <thead>
          <tr><th>Link</th><th>Full-Run Count</th><th>Drops / Errors</th><th>Timing (Mean / p99 / Max)</th><th>Status</th></tr>
        </thead>
        <tbody>
          <tr>
            <td><strong>Speedgoat → Host (1 kHz UDP)</strong></td>
            <td>{d['full_packets_received']:,} packets ({d['trim_samples']:,} kept)</td>
            <td>{d['full_packets_lost']} lost, {d['full_seq_gaps']} seq gaps</td>
            <td>{d['host_dt_mean_ms']:.3f} / {d['host_dt_p99_ms']:.2f} / {d['host_dt_max_ms']:.2f} ms</td>
            <td>{_badge(d['full_packets_lost'] == 0, 'PASS', 'DROPS')}</td>
          </tr>
          <tr>
            <td><strong>Host → Speedgoat (100 Hz Commands)</strong></td>
            <td>{d['cmd_updates']:,} updates</td>
            <td>{d['cmd_skipped']} skipped seq, {d['host_ok_drops']} host_ok drops, {d['n_rejected_max']} rejected</td>
            <td>{d['cmd_interval_mean_ms']:.2f} / — / {d['cmd_interval_max_ms']:.1f} ms ({d['cmd_gaps_over_25ms']} &gt;25 ms)</td>
            <td>{_badge(d['cmd_skipped'] == 0 and d['host_ok_drops'] == 0, 'PASS', 'CHECK')}</td>
          </tr>
          <tr>
            <td><strong>Host ↔ Hexapod Relay (100 Hz)</strong></td>
            <td>{d['full_relay_rows']:,} rows ({d['trim_relay_rows']:,} kept)</td>
            <td>{d['full_relay_stalls']} stalls (&gt;25 ms)</td>
            <td>{d['relay_dt_mean_ms']:.2f} / {d['relay_dt_p99_ms']:.2f} / {d['relay_dt_max_ms']:.2f} ms</td>
            <td>{_badge(d['full_relay_stalls'] == 0, 'PASS', 'STALLS')}</td>
          </tr>
          <tr>
            <td><strong>Hexapod Pose Readback (20 Hz SDK)</strong></td>
            <td>states: <code>{html.escape(str(d['dev_state_counts']))}</code></td>
            <td>{d['full_relay_read_errors']} SDK read errors</td>
            <td>median {_fmt_num(d['pose_update_median_ms'], '.1f', ' ms')} / max {_fmt_num(d['pose_update_max_ms'], '.1f', ' ms')}</td>
            <td>{_badge(d['full_relay_read_errors'] == 0, 'PASS', 'ERRORS')}</td>
          </tr>
        </tbody>
      </table>
    </section>

    <section class="card">
      <h2>Per-Trial Kinematics &amp; Tracking</h2>
      <table>
        <thead>
          <tr><th>Trial</th><th>Onset</th><th>Axis</th><th>Amplitude</th><th>Cmd Dur</th><th>Lag 10%</th><th>Lag 50%</th><th>Err @ +250 ms</th><th>Peak |Roll| / |Pitch|</th><th>Status</th></tr>
        </thead>
        <tbody>{''.join(trial_rows_html) if trial_rows_html else '<tr><td colspan="10">No perturbation trials detected</td></tr>'}</tbody>
      </table>
    </section>

    {sk_html}
    {inertial_html}
    {''.join(figs_html)}
    {appendix_html}

    <footer>Generated by <code>uv run hexapod-expt-report</code> &mdash; source: <code>{html.escape(str(res['path']))}</code></footer>
  </div>
</body>
</html>
"""
    html_path = target_dir / f"{res['stem']}_report.html"
    html_path.write_text(doc_html, encoding="utf-8")
    return {
        "html_path": html_path,
        "out_dir": target_dir,
        "figures": [fp for _, _, fp in figs] + [fp for fp in (p6, p7) if fp is not None],
        "analysis": res,
    }


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Generate figures and a standalone HTML report for a recorded hexapod .npz session."
    )
    parser.add_argument(
        "npz",
        nargs="?",
        type=Path,
        default=None,
        help="Path to recorded .npz session (default: latest .npz in <Documents>/hexapod-data-shortterm/expt)",
    )
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=None,
        help="Directory to save PNG figures and HTML report (default: <npz_dir>/<stem>_report/)",
    )
    parser.add_argument(
        "--cal",
        type=Path,
        default=None,
        help="Optional unloaded accel_cal.json path (auto-detected alongside .npz if omitted)",
    )
    parser.add_argument(
        "--open",
        action="store_true",
        help="Open the generated HTML report in the default web browser",
    )
    return parser


def main(argv: list[str] | None = None) -> None:
    parser = build_parser()
    args = parser.parse_args(argv)

    target = args.npz
    if target is None:
        target = review.find_default_session_path()
        if target is None:
            parser.error(f"No .npz argument given and no sessions found in {protocol.default_data_dir() / 'expt'}")
    elif target.is_dir():
        found = review._find_latest_session_in(target)
        if found is None:
            parser.error(f"No .npz files found in directory: {target}")
        target = found

    out = generate_html_report(target, out_dir=args.out_dir, cal_path=args.cal)
    print(f"HTML report : {out['html_path']}")
    for fp in out["figures"]:
        print(f"  Figure    : {fp}")
    if args.open:
        webbrowser.open(out["html_path"].as_uri())


if __name__ == "__main__":
    main()
