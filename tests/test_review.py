"""Unit & headless rendering tests for the interactive trial reviewer (`uofc_hexa.expt.review`)."""
from __future__ import annotations

import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from uofc_hexa.expt import packet, recorder, review


def _write_synthetic_session(path: Path) -> None:
    """Write a compact 1 kHz .npz with 4 trials across 2 shared trial types (including 1 soft-start)."""
    n = 16000  # 16 s at 1 kHz
    t = np.arange(n, dtype=np.float64) * 0.001
    seq = np.arange(n, dtype=np.float64)
    col = {f: i for i, f in enumerate(packet.FIELDS)}
    data = np.zeros((n, len(packet.FIELDS)), dtype=np.float32)
    data[:, col["magic"]] = packet.MAGIC
    data[:, col["version"]] = packet.VERSION
    data[:, col["seq"]] = seq.astype(np.float32)
    data[:, col["t"]] = t.astype(np.float32)
    data[:, col["ai3"]] = 0.35
    data[:, col["ai9"]] = 0.35

    cmd = np.zeros((n, 3), dtype=np.float32)
    pose = np.zeros((n, 3), dtype=np.float32)
    cop = np.zeros((n, 2), dtype=np.float32)

    # 4 trials at t = 2s, 5s, 8s, 11s:
    # Trial 1 (surge +60, PD-PT) -> simulated soft-start (only reaches +15 mm by end of move)
    # Trial 2 (surge +60, PD-PT) -> normal (+60 mm)
    # Trial 3 (surge -60, PD-PT) -> normal (-60 mm)
    # Trial 4 (surge +60, UD-UT) -> normal (+60 mm, different block, same type!)
    trial_defs = [
        (2000, 1, "surge", 60.0, "PD-PT", "Anterior Surge (+60 mm)", "surge_ant_60", True),
        (5000, 2, "surge", 60.0, "PD-PT", "Anterior Surge (+60 mm)", "surge_ant_60", False),
        (8000, 3, "surge", -60.0, "PD-PT", "Posterior Surge (-60 mm)", "surge_post_60", False),
        (11000, 4, "surge", 60.0, "UD-UT", "Anterior Surge (+60 mm)", "surge_ant_60", False),
    ]
    proto_trials = []
    for idx0, tr_num, axis, dist, blk, lbl, ttype, slow in trial_defs:
        data[idx0, col["events"]] = 1.0
        data[idx0:idx0 + 1500, col["trial"]] = float(tr_num)
        data[idx0:idx0 + 600, col["state"]] = 2.0
        u = np.linspace(0.0, 1.0, 600)
        s = u**3 * (10 - 15 * u + 6 * u**2)
        cmd[idx0:idx0 + 600, 1] = dist * s
        cmd[idx0 + 600:idx0 + 1500, 1] = dist
        if slow:
            pose[idx0:idx0 + 1500, 1] = np.linspace(0.0, dist * 0.25, 1500)
        else:
            pose[idx0 + 50:idx0 + 650, 1] = dist * s
            pose[idx0 + 650:idx0 + 1500, 1] = dist
            # Add shear force Fy impulse on normal trials
            data[idx0 + 50:idx0 + 650, col["ai2"]] = (0.12 if dist > 0 else -0.12) * np.sin(np.pi * u)
            cop[idx0 + 100:idx0 + 1000, 1] = (20.0 if dist > 0 else -20.0) * np.sin(np.pi * np.linspace(0, 1, 900))
        proto_trials.append({
            "axis": axis,
            "distance_mm": dist,
            "peak_speed_mm_s": 180.0,
            "block": blk,
            "label": lbl,
            "trial_type": ttype,
        })

    meta = {
        "name": "review_unit_test",
        "subject": {"name": "P09", "height_cm": 175.0, "leg_length_cm": 90.0},
        "protocol": {"name": "review_unit_test", "defaults": {"peak_speed_mm_s": 180.0}, "trials": proto_trials},
        "stats": {"packets_received": n, "packets_lost": 0},
    }
    np.savez_compressed(
        path,
        t=t,
        seq=seq,
        host_t=t,
        data=data,
        fields=np.array(packet.FIELDS),
        cop_mm=cop,
        pose_1khz_mm=pose,
        cmd_1khz_mm=cmd,
        rpy_1khz_rad=np.zeros((n, 3), dtype=np.float32),
        meta_json=np.array(json.dumps(meta)),
    )


# Deadweight synthetic session constants (shared by the writer and the assertions)
DW_PLATE_KG = 5.0          # unloaded plate-top inertia per plate (in the K_plate calibration)
DW_LOAD_KG = 20.0          # deadweight placed on the RIGHT plate after the unloaded moves
DW_TARE_R, DW_TARE_L = 4.0, -20.0   # empty-plate Fz offsets (N); Left exceeds the 5 N retare threshold
DW_S_GAIN = 25.0           # accelerometer sensitivity (m/s² per V) on each axis
DW_FORCE_LAG = 4           # Bertec amplifier delay (ms)


def _write_deadweight_session(folder: Path) -> Path:
    """Write a 1 kHz session with 4 unloaded + 4 loaded (20 kg on Right) surges and a matching accel_cal json."""
    g = 9.80665
    n = 32000
    t = np.arange(n, dtype=np.float64) * 0.001
    col = {f: i for i, f in enumerate(packet.FIELDS)}
    data = np.zeros((n, len(packet.FIELDS)), dtype=np.float64)
    data[:, col["magic"]] = packet.MAGIC
    data[:, col["version"]] = packet.VERSION
    data[:, col["seq"]] = np.arange(n)
    data[:, col["t"]] = t

    cmd = np.zeros(n)
    T = 400  # 0.4 s quintic moves -> ~0.22 g peak for 60 mm
    u = np.linspace(0.0, 1.0, T)
    s = u**3 * (10 - 15 * u + 6 * u**2)
    onsets = [2000, 5000, 8000, 11000, 17000, 20000, 23000, 26000]
    pos = 0.0
    for k, oi in enumerate(onsets):
        d = 60.0 if k % 2 == 0 else -60.0
        data[oi, col["events"]] = 1.0
        data[oi + T, col["events"]] = 2.0
        data[oi : oi + T, col["state"]] = 2.0
        cmd[oi : oi + T] = pos + d * s
        cmd[oi + T :] = pos + d
        pos += d
    pose = np.zeros_like(cmd)
    pose[9:] = cmd[:-9]  # 9 ms pose lag
    a_surge = np.gradient(np.gradient(pose / 1000.0, 0.001), 0.001)
    a_f = np.zeros_like(a_surge)
    a_f[DW_FORCE_LAG:] = a_surge[:-DW_FORCE_LAG]  # forces lag the accel by the amp delay

    rng = np.random.default_rng(11)
    data[:, col["sp_surge"]] = cmd
    data[:, col["ai13"]] = 0.90 + rng.normal(0.0, 0.0005, n)
    data[:, col["ai14"]] = 0.50 + a_surge / DW_S_GAIN + rng.normal(0.0, 0.0005, n)
    data[:, col["ai15"]] = 0.93 + rng.normal(0.0, 0.0005, n)

    loaded = t >= 14.0
    m_right = DW_PLATE_KG + DW_LOAD_KG * loaded
    fy_r = m_right * a_f + rng.normal(0.0, 0.05, n)
    fy_l = DW_PLATE_KG * a_f + rng.normal(0.0, 0.05, n)
    fz_r = DW_TARE_R + DW_LOAD_KG * g * loaded + rng.normal(0.0, 0.1, n)
    fz_l = DW_TARE_L + rng.normal(0.0, 0.1, n)
    data[:, col["ai2"]] = fy_r / 500.0
    data[:, col["ai3"]] = fz_r / 1000.0
    data[:, col["ai8"]] = fy_l / 500.0
    data[:, col["ai9"]] = fz_l / 1000.0

    folder.mkdir(parents=True, exist_ok=True)
    npz_path = folder / "deadweight_session.npz"
    meta = {"name": "deadweight_unit_test", "subject": {"name": "DW"}, "stats": {"packets_received": n, "packets_lost": 0}}
    np.savez_compressed(
        npz_path, t=t, seq=np.arange(n, dtype=np.float64), host_t=t, data=data.astype(np.float32),
        fields=np.array(packet.FIELDS), cop_mm=np.zeros((n, 2), dtype=np.float32),
        pose_1khz_mm=np.column_stack([np.zeros(n), pose, np.zeros(n)]).astype(np.float32),
        cmd_1khz_mm=np.column_stack([np.zeros(n), cmd, np.zeros(n)]).astype(np.float32),
        rpy_1khz_rad=np.zeros((n, 3), dtype=np.float32), meta_json=np.array(json.dumps(meta)),
    )

    kp = DW_PLATE_KG * DW_S_GAIN
    k_plate = [[-kp, 0.0, 0.0], [0.0, kp, 0.0], [0.0, 0.0, 0.0], [0.0] * 3, [0.0] * 3, [0.0] * 3]
    cal = {
        "created_utc": "2026-12-18T00:00:00+00:00", "unloaded": True, "fz_median_N": DW_TARE_R + DW_TARE_L,
        "n_moves_total": 8, "n_moves_used": 8, "axes_excited": ["surge", "sway"],
        "S_ms2_per_v": [[-DW_S_GAIN, 0.0, 0.0], [0.0, DW_S_GAIN, 0.0], [0.0, 0.0, DW_S_GAIN]],
        "S_rows": ["sway_ms2", "surge_ms2", "heave_ms2"], "S_cols": ["ai13", "ai14", "ai15"],
        "pose_lag_ms": 9, "pose_fit_rms_mm": 0.5, "pose_fit_r2": {"sway": 0.999, "surge": 0.999},
        "cmd_actuation_lag_ms": 50, "force_lag_ms": DW_FORCE_LAG, "k_fit_lp_hz": 20.0,
        "estimated_sens_mv_per_g": {"sway": 392.3, "surge": 392.3},
        "K_right": k_plate, "K_left": k_plate, "K_total": [[2 * v for v in row] for row in k_plate],
        "K_rows": ["Fx_N", "Fy_N", "Fz_N", "Mx_Nm", "My_Nm", "Mz_Nm"], "K_cols": ["ai13", "ai14", "ai15"],
        "plate_cancellation": {
            "Fx_N": {"raw_rms": 4.0, "residual_rms": 0.4, "reduction_pct": 90.0, "right_res_rms": 0.2, "left_res_rms": 0.2},
            "Fy_N": {"raw_rms": 4.0, "residual_rms": 0.4, "reduction_pct": 90.0, "right_res_rms": 0.2, "left_res_rms": 0.2},
            "Fz_N": {"raw_rms": 1.0, "residual_rms": 0.5, "reduction_pct": 50.0, "right_res_rms": 0.3, "left_res_rms": 0.3},
        },
        "apparent_plate_mass_kg": {"sway": 2 * DW_PLATE_KG, "surge": 2 * DW_PLATE_KG},
        "mount_health": {"status": "OK", "metrics": {"mid_sweep_slip_deg": 0.1}, "issues": []},
        "warnings": [],
    }
    (folder / "accel_cal_20261218_000000.json").write_text(json.dumps(cal), encoding="utf-8")
    return npz_path


class TestTrialReviewer(unittest.TestCase):
    def test_load_group_average_exclude_and_render(self):
        import matplotlib
        matplotlib.use("Agg")

        with tempfile.TemporaryDirectory() as td:
            npz_path = Path(td) / "sess.npz"
            _write_synthetic_session(npz_path)

            sess = review.load_session(npz_path, pre_s=0.4, post_s=1.4, auto_exclude_soft_start=True)
            self.assertEqual(len(sess.trials), 4)
            self.assertEqual(sess.subject["name"], "P09")
            # Trial 1 flagged & auto-excluded as soft-start; Trials 2, 3, 4 clean
            self.assertTrue(sess.trials[0].soft_start_flag)
            self.assertTrue(sess.trials[0].excluded)
            for tr in sess.trials[1:]:
                self.assertFalse(tr.soft_start_flag)
                self.assertFalse(tr.excluded)

            # Group by condition (PD-PT vs UD-UT separated -> 3 groups)
            g_cond = review.group_trials(sess.trials, group_by="condition")
            self.assertEqual(len(g_cond), 3)

            # Group by shared perturbation type (merges PD-PT + UD-UT Anterior Surge -> 2 groups)
            g_type = review.group_trials(sess.trials, group_by="type")
            self.assertEqual(len(g_type), 2)
            ant_trials = g_type["Anterior Surge (+60 mm)"]
            self.assertEqual(len(ant_trials), 3)  # Trials 1, 2, 4
            avg = review.compute_type_average("Anterior Surge (+60 mm)", ant_trials)
            self.assertEqual(avg.n_included, 2)  # Trials 2 & 4 (Trial 1 excluded!)
            self.assertEqual(avg.trial_nums_excluded, [1])
            self.assertGreater(float(np.nanmax(avg.mean["pose_active"])), 58.0)

            # Headless rendering in Trial, Single-Type Avg, and All-Types Overlay modes (vector SVG)
            app = review.TrialReviewer(sess, mode="trial", group_by="type", interactive=False)
            p_tr = app.save_current_svg(Path(td) / "trial.svg")
            self.assertTrue(p_tr.is_file() and p_tr.suffix == ".svg" and p_tr.stat().st_size > 1000)

            app.toggle_mode()  # -> single-type avg
            p_avg = app.save_current_svg(Path(td) / "avg.svg")
            self.assertTrue(p_avg.is_file() and p_avg.suffix == ".svg" and p_avg.stat().st_size > 1000)

            app.toggle_all_types()  # -> all types overlay
            p_all = app.save_current_svg(Path(td) / "all.svg")
            self.assertTrue(p_all.is_file() and p_all.suffix == ".svg" and p_all.stat().st_size > 1000)
            app.plt.close(app.fig)

            # Export per-type averages .npz
            out_avg = review.export_averages_npz(sess, "type", Path(td) / "averages.npz")
            with np.load(out_avg, allow_pickle=False) as za:
                m = json.loads(str(za["meta_json"]))
                self.assertEqual(len(m["groups"]), 2)
                self.assertIn("g0_mean_pose_active", za)
                self.assertIn("g0_sd_fy_tot", za)

    def test_session_folder_naming_and_html_report_generator(self):
        from uofc_hexa.expt import run_expt, session_report

        # Date + subject default folder naming
        self.assertEqual(run_expt.session_folder_name("2026-12-10", ""), "2026-12-10")
        self.assertEqual(run_expt.session_folder_name("2026-12-10", "S04 Alex"), "2026-12-10_S04_Alex")
        self.assertEqual(
            run_expt.resolve_session_dir("/tmp/expt", "2026-12-10", "Pilot 1", flat=False),
            Path("/tmp/expt/2026-12-10_Pilot_1"),
        )
        self.assertEqual(
            run_expt.resolve_session_dir("/tmp/expt", "2026-12-10", "Pilot 1", flat=True),
            Path("/tmp/expt"),
        )

        # Generate figures + standalone HTML report on synthetic session with live AI15 accel
        with tempfile.TemporaryDirectory() as td:
            sub = Path(td) / "2026-12-10_Pilot_1"
            sub.mkdir(parents=True, exist_ok=True)
            npz_path = sub / "demo_session.npz"
            _write_synthetic_session(npz_path)

            # Inject synthetic live AI13-15 signal proportional to surge accel on ai15
            with np.load(npz_path, allow_pickle=False) as z:
                payload = {k: z[k] for k in z.files}
            fields = [str(f) for f in payload["fields"]]
            col = {f: i for i, f in enumerate(fields)}
            data = payload["data"].astype(np.float64)
            sp_su = payload["cmd_1khz_mm"][:, 1].astype(np.float64)
            data[:, col["sp_surge"]] = sp_su
            a_cmd = np.gradient(np.gradient(sp_su / 1000.0, 0.001), 0.001)
            a_lag = np.zeros_like(a_cmd)
            a_lag[40:] = a_cmd[:-40]
            rng = np.random.default_rng(7)
            data[:, col["ai13"]] = 1.30 + rng.normal(0.0, 0.002, size=len(data))
            data[:, col["ai14"]] = 1.50 + rng.normal(0.0, 0.002, size=len(data))
            data[:, col["ai15"]] = 1.48 + 0.030 * a_lag + rng.normal(0.0, 0.002, size=len(data))
            # Add synthetic inertial Fy shear proportional to a_lag so compensation reduces RMS
            data[:, col["ai2"]] += (15.0 * a_lag) / 500.0
            payload["data"] = data.astype(np.float32)
            np.savez_compressed(npz_path, **payload)

            # Recursive latest-session lookup finds nested YYYY-MM-DD_Pilot_1/demo_session.npz
            found = review._find_latest_session_in(Path(td))
            self.assertEqual(found, npz_path)

            rep = session_report.generate_html_report(npz_path, out_dir=Path(td) / "report_out")
            self.assertTrue(rep["html_path"].is_file() and rep["html_path"].stat().st_size > 20000)
            self.assertEqual(len(rep["figures"]), 5)
            self.assertTrue(any(fp.name == "05_surge_pos_and_forces.svg" for fp in rep["figures"]))
            for fp in rep["figures"]:
                self.assertEqual(fp.suffix, ".svg")
                self.assertTrue(fp.is_file() and fp.stat().st_size > 2000)
            html_txt = rep["html_path"].read_text(encoding="utf-8")
            self.assertIn("data:image/svg+xml;base64,", html_txt)
            self.assertNotIn("data:image/png;base64,", html_txt)
            self.assertIn("ai15", html_txt)
            self.assertTrue(rep["analysis"]["inertial"]["available"])
            self.assertEqual(rep["analysis"]["inertial"]["surge_channel"], "ai15")
            # Appendix is always present (no accel_cal json here -> no Figure 6, tare flagged absent)
            self.assertIn("Appendix — Calibration &amp; Deadweight Validation", html_txt)
            self.assertLess(html_txt.find('id="cal-deadweight-appendix"'), html_txt.find("<footer>"))
            self.assertIn("No unloaded accel_cal*.json found", html_txt)
            self.assertFalse(rep["analysis"]["deadweight"]["tare_present"])

    def test_calibration_deadweight_appendix_mass_fit_friction_and_filters(self):
        """Figure 5 4th Fz row, Figure 6, tare-corrected static vs. dynamic mass, friction cone, filter table."""
        import contextlib
        import io
        from unittest import mock
        import matplotlib
        matplotlib.use("Agg")
        from uofc_hexa.expt import session_report, svg_utils

        g = 9.80665
        with tempfile.TemporaryDirectory() as td:
            npz_path = _write_deadweight_session(Path(td) / "dw")

            saved: dict[str, tuple[int, int]] = {}
            orig_save = svg_utils.save_svg

            def _spy(fig, out_path, **kw):
                saved[Path(out_path).name] = (svg_utils.count_figure_points(fig), len(fig.axes))
                return orig_save(fig, out_path, **kw)

            err = io.StringIO()
            with mock.patch.object(session_report.svg_utils, "save_svg", side_effect=_spy), contextlib.redirect_stderr(err):
                rep = session_report.generate_html_report(npz_path, out_dir=Path(td) / "rep")

            names = [fp.name for fp in rep["figures"]]
            self.assertIn("05_surge_pos_and_forces.svg", names)
            self.assertIn("06_calibration_and_deadweight.svg", names)
            for fp in rep["figures"]:
                self.assertEqual(fp.suffix, ".svg")
                self.assertTrue(fp.is_file())
            # Figure 5: 4 shared-X rows x 2 columns (unloaded | loaded); Figure 6: 2x2 panels; both lightweight
            self.assertEqual(saved["05_surge_pos_and_forces.svg"][1], 8)
            self.assertEqual(saved["06_calibration_and_deadweight.svg"][1], 4)
            for nm in ("05_surge_pos_and_forces.svg", "06_calibration_and_deadweight.svg"):
                self.assertLess(saved[nm][0], 50_000)
                self.assertNotIn(f"{nm} has", err.getvalue())

            dw = rep["analysis"]["deadweight"]
            self.assertTrue(dw["has_cal"])
            self.assertEqual((dw["n_unloaded"], dw["n_loaded"]), (4, 4))
            self.assertEqual(dw["force_lag_ms"], DW_FORCE_LAG)
            # Empty-plate tare from in-session unloaded moves
            self.assertTrue(dw["tare_present"])
            self.assertAlmostEqual(dw["tare"]["right"], DW_TARE_R, delta=0.2)
            self.assertAlmostEqual(dw["tare"]["left"], DW_TARE_L, delta=0.2)
            right, left, total = (dw["plates"][p] for p in ("right", "left", "total"))
            # Static mass = (Fz - tare) / g; Left empty plate ~0 kg despite its -20 N offset
            self.assertAlmostEqual(right["m_static_kg"], DW_LOAD_KG, delta=0.1)
            self.assertAlmostEqual(total["m_static_kg"], DW_LOAD_KG, delta=0.1)
            self.assertAlmostEqual(left["m_static_kg"], 0.0, delta=0.1)
            self.assertTrue(left["empty"])
            self.assertFalse(right["empty"])
            # Dynamic inertial mass from compensated shear vs. lag-shifted calibrated accel
            self.assertAlmostEqual(right["m_dyn_kg"], DW_LOAD_KG, delta=0.8)
            self.assertAlmostEqual(total["m_dyn_kg"], DW_LOAD_KG, delta=0.8)
            self.assertAlmostEqual(left["m_dyn_kg"], 0.0, delta=0.5)
            self.assertGreater(right["r2"], 0.95)
            self.assertAlmostEqual(right["agreement_pct"], 100.0, delta=4.0)
            self.assertLess(right["resid_rms_n"], 1.0)
            # Friction cone: rigid deadweight -> mu_req,peak ~ a_peak / g, no slip -> lower bound on mu_s
            self.assertEqual(dw["headline_plate"], "right")
            self.assertEqual(right["verdict"], "no_slip")
            self.assertIn("lower bound μ_s ≥", right["bound_text"])
            self.assertGreater(dw["a_horiz_peak_g"], 0.15)
            self.assertAlmostEqual(right["mu_req_peak"], dw["a_horiz_peak_g"], delta=0.2 * dw["a_horiz_peak_g"])
            self.assertAlmostEqual(right["theta_deg"], float(np.degrees(np.arctan(right["mu_req_peak"]))), places=6)
            # Unloaded post-subtraction residual ~0 N
            self.assertLess(dw["unloaded_resid"]["Fy"][1], 0.3 * dw["unloaded_resid"]["Fy"][0])
            # Filter table reflects accel_cal._zero_phase_lowpass exactly (17 ms x 2 = 33 ms at 20 Hz)
            self.assertEqual(dw["lp_window_ms"], 17)
            ftxt = " | ".join(" ".join(row) for row in dw["filters"])
            for frag in ("1000 Hz IO324", "Δt_amp = +4 ms", "two-pass boxcar", "17 ms window × 2 passes = 33 ms",
                         "0 ms phase lag", "±0.20 s", "Untouched"):
                self.assertIn(frag, ftxt)
            # Data-driven suggestions: Left tare -20 N -> retare; accel >= 0.15 g -> no "faster test" nag
            sug = " ".join(dw["suggestions"])
            self.assertIn("retare_expt", sug)
            self.assertIn("Left plate", sug)
            self.assertNotIn("0.25–0.40 g", sug)
            self.assertNotIn("ADXL354", sug)

            html_txt = rep["html_path"].read_text(encoding="utf-8")
            a_pos = html_txt.find('id="cal-deadweight-appendix"')
            self.assertGreater(a_pos, html_txt.find("5. Time-Aligned Surges"))
            self.assertLess(a_pos, html_txt.find("<footer>"))
            for frag in ("Bertec amplifier delay", "K_total", "K_right", "K_left", "Sensitivity S",
                         "Unloaded Cancellation", "Static mass ΔFz/g", "Dynamic mass m_dyn",
                         "Friction Cone Bounds", "Filter Properties", "Suggestions / Next Steps",
                         "06_calibration_and_deadweight.svg"):
                self.assertIn(frag, html_txt)
            self.assertNotIn("data:image/png;base64,", html_txt)

    def test_svg_utils_forces_svg_and_warns_when_too_many_points(self):
        import io
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from uofc_hexa.expt import svg_utils

        with tempfile.TemporaryDirectory() as td:
            fig, ax = plt.subplots()
            ax.plot(np.arange(1200), np.sin(np.linspace(0, 10, 1200)))
            buf = io.StringIO()
            saved, warn = svg_utils.save_svg(
                fig,
                Path(td) / "accidental.png",
                max_points_warn=500,
                warn_stream=buf,
            )
            plt.close(fig)
            self.assertEqual(saved.suffix, ".svg")
            self.assertTrue(saved.is_file())
            self.assertIsNotNone(warn)
            self.assertIn("too many points", warn)
            self.assertIn("PNG output disabled", buf.getvalue())


if __name__ == "__main__":
    unittest.main()
