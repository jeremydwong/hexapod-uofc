"""Unit tests for unloaded accelerometer & plate-inertia calibration (`uofc_hexa.expt.accel_cal`)."""
from __future__ import annotations

import json
import math
from pathlib import Path
import tempfile
import unittest

import numpy as np

from uofc_hexa.expt import accel_cal, forces, packet, protocol, relay
from uofc_hexa.expt.fsm import S_HOMED, S_IDLE, S_MOVETGT, S_RETURN, S_WAIT_COP

REPO_ROOT = Path(__file__).resolve().parents[1]
_COL = {f: i for i, f in enumerate(packet.FIELDS)}
_RCOL = {f: i for i, f in enumerate(relay.FIELDS)}


def _smoothstep(u: np.ndarray) -> np.ndarray:
    uc = np.clip(u, 0.0, 1.0)
    return uc**3 * (10.0 - 15.0 * uc + 6.0 * uc**2)


def _make_unloaded_cal_npz(
    path: Path,
    *,
    mount_yaw_deg: float = 25.0,
    sens_v_per_ms2: float = 0.040,
    pose_lag_ms: int = 64,
    cmd_lag_ms: int = 40,
    plate_mass_kg_each: float = 9.0,
    dc_bias_v: tuple[float, float, float] = (1.30, 3.09, 1.48),
    drift_mv_min: float = 12.0,
    seed: int = 42,
) -> None:
    """Synthesize a realistic 1 kHz unloaded Surge+Sway sweep with 20 Hz lagged SDK pose and rotated accel."""
    rng = np.random.default_rng(seed)
    dt = 0.001
    n = 14000  # 14 s at 1 kHz
    t = np.arange(n, dtype=np.float64) * dt
    seq = np.arange(n, dtype=np.float64)

    data = np.zeros((n, len(packet.FIELDS)), dtype=np.float64)
    data[:, _COL["magic"]] = packet.MAGIC
    data[:, _COL["version"]] = packet.VERSION
    data[:, _COL["seq"]] = seq
    data[:, _COL["t"]] = t
    data[:, _COL["state"]] = S_IDLE

    sp_sw = np.zeros(n, dtype=np.float64)
    sp_su = np.zeros(n, dtype=np.float64)

    # 4 moves (Surge +60, Surge -60, Sway +60, Sway -60) + returns
    moves = [
        (1000, 1, +60.0, 500),   # Surge +60 in 0.5 s -> return at 2200
        (3800, 1, -60.0, 400),   # Surge -60 in 0.4 s -> return at 4900
        (6800, 2, +60.0, 500),   # Sway +60 in 0.5 s  -> return at 8000
        (9800, 2, -60.0, 400),   # Sway -60 in 0.4 s  -> return at 10900
    ]
    data[500:, _COL["state"]] = S_HOMED
    for k, (i0, ax, dist, dur_ms) in enumerate(moves, 1):
        arr_i = i0 + dur_ms
        ret_i = arr_i + 700
        ret_end = ret_i + 600
        u_p = np.linspace(0.0, 1.0, dur_ms)
        u_r = np.linspace(0.0, 1.0, 600)
        data[i0:arr_i, _COL["state"]] = S_MOVETGT
        data[arr_i:ret_i, _COL["state"]] = S_WAIT_COP
        data[ret_i:ret_end, _COL["state"]] = S_RETURN
        data[i0:ret_end, _COL["trial"]] = float(k)
        target = sp_su if ax == 1 else sp_sw
        target[i0:arr_i] = dist * _smoothstep(u_p)
        target[arr_i:ret_i] = dist
        target[ret_i:ret_end] = dist * (1.0 - _smoothstep(u_r))

    data[:, _COL["sp_sway"]] = sp_sw
    data[:, _COL["sp_surge"]] = sp_su

    # True physical platform position lags command by cmd_lag_ms
    phys_sw = np.zeros(n, dtype=np.float64)
    phys_su = np.zeros(n, dtype=np.float64)
    phys_sw[cmd_lag_ms:] = sp_sw[:-cmd_lag_ms]
    phys_su[cmd_lag_ms:] = sp_su[:-cmd_lag_ms]

    # Exact physical acceleration (m/s²)
    a_sw = np.gradient(np.gradient(phys_sw / 1000.0, dt), dt)
    a_su = np.gradient(np.gradient(phys_su / 1000.0, dt), dt)

    # Rotate [a_sw, a_su] into sensor [ai13, ai15] with mount_yaw_deg; ai14 pegged near +3.09 V rail!
    th = math.radians(mount_yaw_deg)
    s13 = math.cos(th) * a_sw + math.sin(th) * a_su
    s15 = -math.sin(th) * a_sw + math.cos(th) * a_su
    drift_v = (drift_mv_min / 1000.0) * (t / 60.0)
    data[:, _COL["ai13"]] = dc_bias_v[0] + sens_v_per_ms2 * s13 + 0.5 * drift_v + rng.normal(0.0, 0.0015, n)
    data[:, _COL["ai14"]] = dc_bias_v[1] + rng.normal(0.0, 0.002, n)  # railed!
    data[:, _COL["ai15"]] = dc_bias_v[2] + sens_v_per_ms2 * s15 + drift_v + rng.normal(0.0, 0.0015, n)

    # Pure unloaded plate-top inertial forces (N -> V via Bertec gains) on Right (ai1..6) and Left (ai7..12)
    gains = forces.GAINS
    for base_ch in ("ai1", "ai7"):
        i_ch = _COL[base_ch]
        data[:, i_ch + 0] = (plate_mass_kg_each * a_sw + rng.normal(0.0, 0.4, n)) / gains[0]
        data[:, i_ch + 1] = (plate_mass_kg_each * a_su + rng.normal(0.0, 0.4, n)) / gains[1]
        data[:, i_ch + 2] = rng.normal(0.0, 0.5, n) / gains[2]

    # Build realistic 100 Hz relay stream with 20 Hz (50 ms) staircase SDK pose lagging phys by pose_lag_ms!
    r_n = n // 10
    rel = np.zeros((r_n, len(relay.FIELDS)), dtype=np.float64)
    last_sw = 0.0
    last_su = 0.0
    for rk in range(r_n):
        sg_i = rk * 10
        rel[rk, _RCOL["t"]] = t[sg_i]
        rel[rk, _RCOL["sg_t"]] = t[sg_i]
        rel[rk, _RCOL["sg_state"]] = data[sg_i, _COL["state"]]
        rel[rk, _RCOL["sp_sway"]] = sp_sw[sg_i]
        rel[rk, _RCOL["sp_surge"]] = sp_su[sg_i]
        rel[rk, _RCOL["cmd_sway"]] = sp_sw[sg_i]
        rel[rk, _RCOL["cmd_surge"]] = sp_su[sg_i]
        if rk % 5 == 0:  # 20 Hz fresh poll!
            src_i = max(0, sg_i - pose_lag_ms)
            last_sw = phys_sw[src_i] + rng.normal(0.0, 0.05)
            last_su = phys_su[src_i] + rng.normal(0.0, 0.05)
        rel[rk, _RCOL["act_sway"]] = last_sw
        rel[rk, _RCOL["act_surge"]] = last_su
        rel[rk, _RCOL["dev_state"]] = 0x10
        rel[rk, _RCOL["read_err"]] = 0.0

    # Also store ZOH/interpolated pose_1khz_mm
    pose_1k = np.zeros((n, 3), dtype=np.float32)
    pose_1k[:, 0] = np.interp(t, rel[:, _RCOL["sg_t"]], rel[:, _RCOL["act_sway"]])
    pose_1k[:, 1] = np.interp(t, rel[:, _RCOL["sg_t"]], rel[:, _RCOL["act_surge"]])

    np.savez_compressed(
        path,
        t=t,
        seq=seq,
        host_t=t,
        data=data.astype(np.float32),
        fields=np.array(packet.FIELDS),
        cop_mm=np.full((n, 2), np.nan, dtype=np.float32),
        relay=rel.astype(np.float32),
        relay_fields=np.array(relay.FIELDS),
        relay_sg_seq=np.arange(0, n, 10, dtype=np.float64),
        cmd_1khz_mm=np.column_stack([sp_sw, sp_su, np.zeros(n)]).astype(np.float32),
        pose_1khz_mm=pose_1k,
        rpy_1khz_rad=np.zeros((n, 3), dtype=np.float32),
        dev_state_1khz=np.full(n, 0x10, dtype=np.int32),
        read_err_1khz=np.zeros(n, dtype=np.int32),
        meta_json=json.dumps({"name": "accel_cal_sweep"}),
    )


class TestAccelCalibration(unittest.TestCase):
    def test_builtin_accel_cal_sweep_protocol_validates(self):
        sweep_path = REPO_ROOT / "experiments" / "accel_cal_sweep.json"
        self.assertTrue(sweep_path.is_file())
        name, trials, _ = protocol.load_full(sweep_path)
        self.assertEqual(name, "accel_cal_sweep")
        self.assertEqual(len(trials), 8)
        axes = {int(tr["axis"]) for tr in trials}
        self.assertEqual(axes, {1, 2})

    def test_double_integration_calibration_lag_plate_cancel_and_pre_post_check(self):
        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            pre_npz = td_p / "pre_cal.npz"
            post_ok_npz = td_p / "post_ok.npz"
            post_shifted_npz = td_p / "post_shifted.npz"

            _make_unloaded_cal_npz(pre_npz, mount_yaw_deg=25.0, pose_lag_ms=64, plate_mass_kg_each=9.0, seed=1)
            _make_unloaded_cal_npz(
                post_ok_npz, mount_yaw_deg=25.3, pose_lag_ms=64, plate_mass_kg_each=9.0,
                dc_bias_v=(1.308, 3.09, 1.490), seed=2,
            )
            _make_unloaded_cal_npz(post_shifted_npz, mount_yaw_deg=31.5, pose_lag_ms=64, plate_mass_kg_each=9.0, seed=3)

            pre = accel_cal.calibrate_from_npz(pre_npz)
            self.assertTrue(pre["unloaded"])
            self.assertEqual(pre["axes_excited"], ["surge", "sway"])
            # Railed ai14 automatically excluded; ai13 & ai15 kept
            self.assertEqual(pre["active_aux_channels"], ["ai13", "ai15"])
            self.assertEqual(pre["S_ms2_per_v"][0][1], 0.0)
            self.assertEqual(pre["S_ms2_per_v"][1][1], 0.0)
            # Recovers exact 64 ms pose lag (within ±2 ms) from 20 Hz staircase polls!
            self.assertAlmostEqual(pre["pose_lag_ms"], 64, delta=2)
            self.assertGreater(pre["pose_fit_r2"]["surge"], 0.99)
            self.assertGreater(pre["pose_fit_r2"]["sway"], 0.99)
            self.assertLess(pre["pose_fit_rms_mm"], 1.5)
            # Recovers apparent plate mass (~18 kg total for two 9 kg plate tops) and cancels >90% shear
            self.assertAlmostEqual(pre["apparent_plate_mass_kg"]["surge"], 18.0, delta=1.5)
            self.assertAlmostEqual(pre["apparent_plate_mass_kg"]["sway"], 18.0, delta=1.5)
            self.assertGreater(pre["plate_cancellation"]["Fy_N"]["reduction_pct"], 90.0)
            self.assertGreater(pre["plate_cancellation"]["Fx_N"]["reduction_pct"], 90.0)

            # Pre vs Post (stable mount, 0.3 deg) -> PASS
            post_ok = accel_cal.calibrate_from_npz(post_ok_npz)
            cmp_ok = accel_cal.compare_calibrations(pre, post_ok)
            self.assertEqual(cmp_ok["status"], "PASS")
            self.assertLess(cmp_ok["max_angle_shift_deg"], 1.0)
            self.assertLess(cmp_ok["cross_val_fy_rms_N"], 2.0)

            # Pre vs Post (rotated +6.5 deg) -> FAIL
            post_bad = accel_cal.calibrate_from_npz(post_shifted_npz)
            cmp_bad = accel_cal.compare_calibrations(pre, post_bad)
            self.assertEqual(cmp_bad["status"], "FAIL")
            self.assertAlmostEqual(cmp_bad["max_angle_shift_deg"], 6.5, delta=0.8)

            # Save JSON, apply compensation helper, and test CLI + PNG
            out_json = td_p / "accel_cal.json"
            out_png = td_p / "accel_cal_report.png"
            rc = accel_cal.main([str(pre_npz), "--post", str(post_ok_npz), "--out", str(out_json), "--png", str(out_png)])
            self.assertEqual(rc, 0)
            self.assertTrue(out_json.is_file() and out_json.stat().st_size > 200)
            self.assertTrue(out_png.is_file() and out_png.stat().st_size > 5000)

            loaded_cal = accel_cal.load_calibration_json(out_json)
            with np.load(post_ok_npz, allow_pickle=False) as z:
                comp = accel_cal.apply_plate_inertial_compensation(
                    z["data"], {str(f): i for i, f in enumerate(z["fields"])}, loaded_cal
                )
            raw_rms = float(np.sqrt(np.mean(comp["F_total_raw"][:, 1]**2)))
            comp_rms = float(np.sqrt(np.mean(comp["F_total_comp"][:, 1]**2)))
            self.assertLess(comp_rms, raw_rms * 0.15)


if __name__ == "__main__":
    unittest.main()
