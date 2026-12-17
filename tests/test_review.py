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
