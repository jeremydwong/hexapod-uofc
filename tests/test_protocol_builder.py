"""Unit tests for protocol extensions, cross-platform Documents/hexapod path, and Experiment Builder."""
from __future__ import annotations

import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest import mock

import numpy as np

from uofc_hexa.expt import builder, command, protocol


REPO_ROOT = Path(__file__).resolve().parents[1]


class TestProtocolAndBuilder(unittest.TestCase):
    def test_existing_demo_protocols_load_unchanged(self):
        for p in sorted((REPO_ROOT / "experiments").glob("demo_*.json")):
            name, trials = protocol.load(p)
            name2, trials2, spec = protocol.load_full(p)
            self.assertEqual(name, name2)
            self.assertEqual(len(trials), len(trials2))
            self.assertGreater(len(trials), 0)
            for row in trials:
                self.assertTrue(command.row_ok(row), f"{p}: bad row {row}")
            inferred = protocol.infer_builder_config(spec)
            self.assertGreater(len(inferred["trial_types"]), 0)
            self.assertGreater(len(inferred["blocks"]), 0)

    def test_default_protocol_dir_cross_platform(self):
        # macOS
        with mock.patch("sys.platform", "darwin"), mock.patch.object(Path, "home", return_value=Path("/Users/alice")):
            self.assertEqual(protocol.default_protocol_dir(create=False), Path("/Users/alice/Documents/hexapod"))

        # Linux with XDG_DOCUMENTS_DIR env
        with (
            mock.patch("sys.platform", "linux"),
            mock.patch.dict(os.environ, {"XDG_DOCUMENTS_DIR": "/home/bob/Docs"}, clear=False),
        ):
            self.assertEqual(protocol.default_protocol_dir(create=False), Path("/home/bob/Docs/hexapod"))

        # Linux via user-dirs.dirs
        with tempfile.TemporaryDirectory() as td:
            home = Path(td)
            cfg = home / ".config"
            cfg.mkdir()
            (cfg / "user-dirs.dirs").write_text('XDG_DOCUMENTS_DIR="$HOME/MyDocs"\n', encoding="utf-8")
            env = {k: v for k, v in os.environ.items() if k != "XDG_DOCUMENTS_DIR"}
            with (
                mock.patch("sys.platform", "linux"),
                mock.patch.dict(os.environ, env, clear=True),
                mock.patch.object(Path, "home", return_value=home),
            ):
                self.assertEqual(protocol.default_protocol_dir(create=False), home / "MyDocs" / "hexapod")

        # Windows fallback to Path.home() / Documents when shell32 unavailable (on non-Windows ctypes has no windll)
        with (
            mock.patch("sys.platform", "win32"),
            mock.patch.object(Path, "home", return_value=Path("/Users/winuser")),
        ):
            self.assertEqual(protocol.default_protocol_dir(create=False), Path("/Users/winuser/Documents/hexapod"))

    def test_resolve_protocol_path_checks_default_dir(self):
        with tempfile.TemporaryDirectory() as td:
            pdir = Path(td) / "hexapod"
            pdir.mkdir()
            target = pdir / "pilot_block.json"
            target.write_text("{}", encoding="utf-8")
            with mock.patch.object(protocol, "default_protocol_dir", return_value=pdir):
                self.assertEqual(protocol.resolve_protocol_path("pilot_block.json"), target)
                self.assertEqual(protocol.resolve_protocol_path("pilot_block"), target)

    def test_2x2_preset_and_per_block_export_roundtrip(self):
        cfg = protocol.preset_predictability_2x2(seed=7)
        spec = protocol.build_protocol_spec(
            name=cfg["name"],
            description=cfg["description"],
            defaults=cfg["defaults"],
            trial_types=cfg["trial_types"],
            blocks=cfg["blocks"],
            seed=cfg["seed"],
            cues=cfg["cues"],
        )
        per_block = protocol.build_per_block_specs(
            name=cfg["name"],
            description=cfg["description"],
            defaults=cfg["defaults"],
            trial_types=cfg["trial_types"],
            blocks=cfg["blocks"],
            seed=cfg["seed"],
            cues=cfg["cues"],
        )
        self.assertEqual(len(per_block), 4)

        with tempfile.TemporaryDirectory() as td:
            out = Path(td) / "study_2x2.json"
            protocol.save_protocol(spec, out)
            name, trials, loaded_spec = protocol.load_full(out)
            self.assertEqual(name, cfg["name"])
            self.assertEqual(len(trials), sum(len(s["trials"]) for _, s in per_block))

            # Check PT blocks have fixed 0.5 s delay and UT blocks vary in [0.5, 4.0] s
            pt_delays = [t["random_s"] for t in loaded_spec["trials"] if "PT" in t.get("block", "")]
            ut_delays = [t["random_s"] for t in loaded_spec["trials"] if "UT" in t.get("block", "")]
            self.assertGreater(len(pt_delays), 0)
            self.assertGreater(len(ut_delays), 0)
            self.assertTrue(all(abs(d - 0.5) < 1e-9 for d in pt_delays))
            self.assertTrue(all(0.5 <= d <= 4.0 for d in ut_delays))
            self.assertGreater(np.std(ut_delays), 0.2)

            # Every per-block JSON saves and validates cleanly
            for slug, bspec in per_block:
                bp = Path(td) / f"{slug}.json"
                protocol.save_protocol(bspec, bp)
                _, btrials = protocol.load(bp)
                self.assertEqual(len(btrials), len(bspec["trials"]))

    def test_order_and_delay_modes_and_catch_trial(self):
        trial_types = [
            {"id": "ant", "label": "Ant", "axis": "surge", "distance_mm": 60.0, "peak_speed_mm_s": 200.0},
            {"id": "post", "label": "Post", "axis": "surge", "distance_mm": -60.0, "peak_speed_mm_s": 200.0},
            {"id": "catch", "label": "Catch", "axis": "surge", "distance_mm": 0.0, "peak_speed_mm_s": 100.0},
        ]
        defaults = {
            "peak_speed_mm_s": 200.0,
            "thresh_seconds_cop_stable": 1.0,
            "cop_radius_mm": 25.0,
            "cop_sd_mm": 5.0,
            "max_wait_s": 6.0,
        }
        blocks = [
            {
                "name": "NoDelayBlocked",
                "condition": "ND-B",
                "order_mode": "predictable_blocked",
                "delay_mode": "none",
                "counts": {"ant": 2, "post": 2, "catch": 1},
            },
            {
                "name": "VarDelayPseudo",
                "condition": "VD-P",
                "order_mode": "unpredictable_pseudo",
                "delay_mode": "random_uniform",
                "delay_min_s": 0.5,
                "delay_max_s": 2.5,
                "counts": {"ant": 2, "post": 2, "catch": 1},
            },
        ]
        spec = protocol.build_protocol_spec("mixed", "", defaults, trial_types, blocks, seed=42)
        _, trials = protocol.validate_spec(spec)
        self.assertEqual(len(trials), 10)
        # First 5: blocked order (60, 60, -60, -60, 0) with 0.0 s delay
        self.assertEqual([t["distance_mm"] for t in trials[:5]], [60.0, 60.0, -60.0, -60.0, 0.0])
        self.assertEqual([t["random_s"] for t in trials[:5]], [0.0] * 5)
        # Last 5: delays in [0.5, 2.5]
        self.assertTrue(all(0.5 <= t["random_s"] <= 2.5 for t in trials[5:]))

    def test_builder_figure_renders_headlessly(self):
        from matplotlib.figure import Figure

        cfg = protocol.preset_quick_pilot(seed=1)
        spec = protocol.build_protocol_spec(
            cfg["name"], cfg["description"], cfg["defaults"], cfg["trial_types"], cfg["blocks"], seed=1
        )
        fig = Figure(figsize=(6, 3), dpi=80)
        builder.render_timeline_figure(fig, spec)
        self.assertGreaterEqual(len(fig.axes), 2)

    def test_exponential_delay_truncation_sweep_quiet_stance_and_profiles(self):
        import numpy as np
        from matplotlib.figure import Figure

        # 1. Magnitude sweep (symmetric ±) + Quiet Stance template
        mags = protocol.parse_magnitude_list("20, 60")
        sweep_tts = protocol.expand_magnitude_sweep("surge", mags, 200.0, symmetric=True)
        self.assertEqual([t["distance_mm"] for t in sweep_tts], [20.0, -20.0, 60.0, -60.0])
        qs = protocol.make_quiet_stance_template(30.0)
        self.assertEqual(qs["distance_mm"], 0.0)
        self.assertEqual(qs["thresh_seconds_cop_stable"], 30.0)
        self.assertEqual(qs["trial_kind"], "quiet_stance")

        all_tts = [qs] + sweep_tts
        blocks = [
            {
                "name": "Baseline Quiet",
                "condition": "Quiet standing",
                "order_mode": "predictable_blocked",
                "delay_mode": "none",
                "counts": {qs["id"]: 1},
            },
            {
                "name": "Exp Sweep",
                "condition": "Truncated exponential timing",
                "order_mode": "unpredictable_random",
                "delay_mode": "random_exponential",
                "delay_min_s": 0.5,
                "delay_median_s": 1.4,
                "delay_max_s": 4.0,
                "counts": {sweep_tts[0]["id"]: 50, sweep_tts[2]["id"]: 50},
            },
        ]
        spec = protocol.build_protocol_spec("exp_sweep", "test", protocol.DEFAULT_DEFAULTS, all_tts, blocks, seed=7)
        _, validated = protocol.validate_spec(spec)
        self.assertEqual(len(validated), 101)
        # Quiet stance is trial 1 with 30 s duration & 0 mm displacement
        self.assertEqual(validated[0]["distance_mm"], 0.0)
        self.assertEqual(validated[0]["thresh_seconds_cop_stable"], 30.0)
        # All 100 exponential delays strictly within [0.5, 4.0] and right-skewed around median < midpoint (2.25)
        exp_delays = np.array([t["random_s"] for t in validated[1:]])
        self.assertTrue(np.all((exp_delays >= 0.5) & (exp_delays <= 4.0)))
        self.assertLess(float(np.median(exp_delays)), 2.0)

        # Block spans
        spans = protocol.extract_block_spans(spec)
        self.assertEqual(len(spans), 2)
        self.assertEqual(spans[0]["name"], "Baseline Quiet")
        self.assertEqual(spans[1]["name"], "Exp Sweep")
        self.assertEqual((spans[1]["start"], spans[1]["end"]), (1, 101))

        # Max performance + smoothstep velocity profile figure renders cleanly
        perf = protocol.estimate_max_performance(60.0)
        self.assertGreater(perf["max_achievable_speed_mm_s"], 200.0)
        self.assertLessEqual(perf["peak_accel_g"], protocol.PLATFORM_MAX_ACCEL_G + 1e-6)
        vfig = Figure(figsize=(8, 3), dpi=80)
        builder.render_velocity_profile_figure(vfig, all_tts, protocol.DEFAULT_DEFAULTS)
        self.assertEqual(len(vfig.axes), 3)
        tfig = Figure(figsize=(8, 3), dpi=80)
        builder.render_timeline_figure(tfig, spec)
        self.assertEqual(len(tfig.axes), 2)

    def test_random_normal_bounds_mean_sd_validation_and_plot(self):
        from matplotlib.figure import Figure

        self.assertIn("random_normal", protocol.DELAY_MODES)
        self.assertEqual(set(builder.DELAY_LABELS.keys()), set(protocol.DELAY_MODES))

        # 1. Statistical accuracy & strict bounds over large sample (symmetric & asymmetric)
        rng1 = np.random.default_rng(123)
        rng2 = np.random.default_rng(123)
        blk_sym = {
            "delay_mode": "random_normal",
            "delay_min_s": 0.5,
            "delay_max_s": 4.0,
            "delay_mean_s": 2.25,
            "delay_sd_s": 0.5,
        }
        samples1 = np.array([protocol._sample_delay(blk_sym, rng1) for _ in range(2500)])
        samples2 = np.array([protocol._sample_delay(blk_sym, rng2) for _ in range(2500)])
        np.testing.assert_array_equal(samples1, samples2)  # deterministic with seed
        self.assertTrue(np.all((samples1 >= 0.5) & (samples1 <= 4.0)))
        self.assertAlmostEqual(float(np.mean(samples1)), 2.25, delta=0.05)
        self.assertAlmostEqual(float(np.std(samples1)), 0.5, delta=0.05)

        # Asymmetric truncation: mean near lower bound -> mean pulled upward, strictly within [0.5, 4.0]
        blk_asym = {
            "delay_mode": "random_normal",
            "delay_min_s": 0.5,
            "delay_max_s": 4.0,
            "delay_mean_s": 0.8,
            "delay_sd_s": 0.6,
        }
        rng3 = np.random.default_rng(99)
        asym_samples = np.array([protocol._sample_delay(blk_asym, rng3) for _ in range(2000)])
        self.assertTrue(np.all((asym_samples >= 0.5) & (asym_samples <= 4.0)))
        self.assertGreater(float(np.mean(asym_samples)), 0.85)
        self.assertLess(float(np.std(asym_samples)), 0.6)

        # Extreme tail (10 SDs away): loop-free, instant, finite, strictly within [min, max]
        blk_tail = {
            "delay_mode": "random_normal",
            "delay_min_s": 0.5,
            "delay_max_s": 4.0,
            "delay_mean_s": 20.0,
            "delay_sd_s": 0.5,
        }
        tail_samples = [protocol._sample_delay(blk_tail, np.random.default_rng(k)) for k in range(20)]
        self.assertTrue(all(0.5 <= s <= 4.0 for s in tail_samples))
        self.assertLess(protocol.truncated_normal_mass(0.5, 4.0, 20.0, 0.5), 0.05)
        self.assertGreater(protocol.truncated_normal_mass(0.5, 4.0, 2.25, 0.5), 0.99)

        # Validation errors: sd <= 0, min >= max, min < 0
        with self.assertRaises(ValueError):
            protocol._sample_delay(
                {"delay_mode": "random_normal", "delay_min_s": 0.5, "delay_max_s": 4.0, "delay_mean_s": 2.0, "delay_sd_s": 0.0},
                np.random.default_rng(0),
            )
        with self.assertRaises(ValueError):
            protocol._sample_delay(
                {"delay_mode": "random_normal", "delay_min_s": 2.0, "delay_max_s": 2.0, "delay_mean_s": 2.0, "delay_sd_s": 0.5},
                np.random.default_rng(0),
            )
        with self.assertRaises(ValueError):
            protocol._sample_delay(
                {"delay_mode": "random_normal", "delay_min_s": -0.5, "delay_max_s": 2.0, "delay_mean_s": 1.0, "delay_sd_s": 0.5},
                np.random.default_rng(0),
            )

        # Builder formatting & timeline rendering with distinct color (#d97706)
        self.assertIn("norm", builder.format_block_delay(blk_sym))
        tts = [{"id": "ant", "label": "Ant", "axis": "surge", "distance_mm": 50.0, "peak_speed_mm_s": 150.0}]
        blocks = [{**blk_sym, "name": "NormalBlock", "condition": "Normal timing", "order_mode": "predictable_blocked", "counts": {"ant": 12}}]
        spec = protocol.build_protocol_spec("norm_test", "", protocol.DEFAULT_DEFAULTS, tts, blocks, seed=5)
        _, validated = protocol.validate_spec(spec)
        self.assertEqual(len(validated), 12)
        self.assertTrue(all(0.5 <= t["random_s"] <= 4.0 for t in validated))
        fig = Figure(figsize=(8, 3), dpi=80)
        builder.render_timeline_figure(fig, spec)
        self.assertEqual(len(fig.axes), 2)
        del_legend = fig.axes[1].get_legend()
        self.assertIsNotNone(del_legend)
        self.assertIn("Random normal", [txt.get_text() for txt in del_legend.get_texts()])

    def test_random_exponential_lambda_median_equivalence_and_exact_stats(self):
        import math

        # 1. Exact truncated median vs untruncated median (lo=0.5, hi=4.0, lam=ln2 -> ~1.3778 s, ~1.38 s)
        tmed = protocol.truncated_exp_median(0.5, 4.0, math.log(2.0))
        expected_tmed = 0.5 - math.log(0.5 + 0.5 * math.exp(-math.log(2.0) * 3.5)) / math.log(2.0)
        self.assertAlmostEqual(tmed, expected_tmed, places=12)
        self.assertAlmostEqual(tmed, 1.3778, places=4)

        # 2. Exact bisection round-trip across multiple (lo, hi, lam)
        for lo, hi, lam in [(0.5, 4.0, 0.4), (0.5, 4.0, 0.8), (0.2, 3.0, 1.5), (1.0, 5.0, 0.2)]:
            med = protocol.truncated_exp_median(lo, hi, lam)
            lam_back = protocol.truncated_exp_lambda_from_median(med, lo, hi)
            self.assertAlmostEqual(lam_back, lam, places=10)

        # 3. Block with ONLY delay_lambda vs block with ONLY matching delay_median_s -> identical trials!
        tts = [{"id": "ant", "label": "Ant", "axis": "surge", "distance_mm": 60.0, "peak_speed_mm_s": 200.0}]
        lam_target = 0.85
        med_exact = protocol.truncated_exp_median(0.5, 4.0, lam_target)
        blk_lam = {
            "name": "ExpLam",
            "order_mode": "predictable_blocked",
            "delay_mode": "random_exponential",
            "delay_min_s": 0.5,
            "delay_max_s": 4.0,
            "delay_lambda": lam_target,
            "counts": {"ant": 40},
        }
        blk_med = {
            "name": "ExpMed",
            "order_mode": "predictable_blocked",
            "delay_mode": "random_exponential",
            "delay_min_s": 0.5,
            "delay_max_s": 4.0,
            "delay_median_s": med_exact,
            "counts": {"ant": 40},
        }
        spec_lam = protocol.build_protocol_spec("exp_lam", "", protocol.DEFAULT_DEFAULTS, tts, [blk_lam], seed=17)
        spec_med = protocol.build_protocol_spec("exp_med", "", protocol.DEFAULT_DEFAULTS, tts, [blk_med], seed=17)
        delays_lam = [t["random_s"] for t in spec_lam["trials"]]
        delays_med = [t["random_s"] for t in spec_med["trials"]]
        self.assertEqual(delays_lam, delays_med)

        # 4. Empirical median & mean match exact truncated formulas over large draw
        rng = np.random.default_rng(314)
        blk_15 = {"delay_mode": "random_exponential", "delay_min_s": 0.5, "delay_max_s": 4.0, "delay_median_s": 1.5}
        _, _, med_res, lam_res = protocol.resolve_exp_delay_params(blk_15)
        self.assertAlmostEqual(med_res, 1.5, places=9)
        draws = np.array([protocol._sample_delay(blk_15, rng) for _ in range(3000)])
        self.assertTrue(np.all((draws >= 0.5) & (draws <= 4.0)))
        self.assertAlmostEqual(float(np.median(draws)), 1.5, delta=0.06)
        self.assertAlmostEqual(float(np.mean(draws)), protocol.truncated_exp_mean(0.5, 4.0, lam_res), delta=0.06)

        # 5. Canonical delay_lambda precedence when both delay_lambda and stale delay_median_s are present
        _, _, med_canon, lam_canon = protocol.resolve_exp_delay_params({
            "delay_mode": "random_exponential",
            "delay_min_s": 0.5,
            "delay_max_s": 4.0,
            "delay_lambda": 1.2,
            "delay_median_s": 1.9,
        })
        self.assertAlmostEqual(lam_canon, 1.2, places=9)
        self.assertAlmostEqual(med_canon, protocol.truncated_exp_median(0.5, 4.0, 1.2), places=9)

        # 6. Validation: median >= midpoint or lambda <= 0 must raise
        with self.assertRaises(ValueError):
            protocol.resolve_exp_delay_params({"delay_min_s": 0.5, "delay_max_s": 4.0, "delay_median_s": 2.5})
        with self.assertRaises(ValueError):
            protocol.resolve_exp_delay_params({"delay_min_s": 0.5, "delay_max_s": 4.0, "delay_lambda": 0.0})

        # Builder formatting displays both λ and exact median
        fmt = builder.format_block_delay(blk_lam)
        self.assertIn("λ=", fmt)
        self.assertIn("med=", fmt)

    def test_audio_cues_and_grading_fields_roundtrip_and_backward_compat(self):
        tts = [
            {"id": "ant", "label": "Anterior Surge (+60 mm)", "axis": "surge", "distance_mm": 60.0, "peak_speed_mm_s": 200.0},
            {"id": "post", "label": "Posterior Surge (-60 mm)", "axis": "surge", "distance_mm": -60.0, "peak_speed_mm_s": 200.0},
        ]
        blocks = [
            {
                "name": "SilentBlock",
                "condition": "No cues",
                "order_mode": "predictable_blocked",
                "delay_mode": "fixed",
                "delay_s": 0.5,
                "counts": {"ant": 2},
            },
            {
                "name": "BeepsAutoGrade",
                "condition": "2 beeps + auto voice + grade",
                "order_mode": "alternating",
                "delay_mode": "random_normal",
                "delay_min_s": 1.0,
                "delay_max_s": 3.5,
                "delay_mean_s": 2.2,
                "delay_sd_s": 0.5,
                "beeps": 2,
                "beep_gap_s": 0.4,
                "voice_cue": "auto",
                "grade_feedback": True,
                "counts": {"ant": 2, "post": 2},
            },
            {
                "name": "OneBeepCustom",
                "condition": "1 beep + custom voice",
                "order_mode": "predictable_blocked",
                "delay_mode": "fixed",
                "delay_s": 1.5,
                "beeps": 1,
                "beep_gap_s": 0.5,
                "voice_cue": "Get ready",
                "grade_feedback": False,
                "counts": {"post": 2},
            },
        ]
        spec = protocol.build_protocol_spec("audio_grade_study", "test", protocol.DEFAULT_DEFAULTS, tts, blocks, seed=11)
        self.assertTrue(spec.get("grade_feedback"))

        # Check compiled per-trial fields
        t_silent = spec["trials"][:2]
        t_b2 = spec["trials"][2:6]
        t_b3 = spec["trials"][6:8]

        for t in t_silent:
            self.assertNotIn("beeps", t)
            self.assertNotIn("voice_cue", t)
            self.assertNotIn("grade_feedback", t)
        for t in t_b2:
            self.assertEqual(t["beeps"], 2)
            self.assertAlmostEqual(t["beep_gap_s"], 0.4)
            self.assertEqual(t["voice_cue"], "auto")
            self.assertTrue(t["grade_feedback"])
            self.assertEqual(t["delay_mode"], "random_normal")
        for t in t_b3:
            self.assertEqual(t["beeps"], 1)
            self.assertEqual(t["voice_cue"], "Get ready")
            self.assertNotIn("grade_feedback", t)

        # Disk save -> load / load_full -> infer_builder_config round-trip (with & without builder section)
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "audio_grade.json"
            protocol.save_protocol(spec, p)
            name, numeric_trials, loaded = protocol.load_full(p)
            self.assertEqual(name, "audio_grade_study")
            self.assertEqual(len(numeric_trials), 8)
            self.assertEqual(loaded["trials"][2]["beeps"], 2)
            self.assertEqual(loaded["trials"][2]["voice_cue"], "auto")
            self.assertTrue(loaded["trials"][2]["grade_feedback"])

            # Round-trip with builder section preserved
            cfg_exact = protocol.infer_builder_config(loaded)
            self.assertFalse(cfg_exact["inferred"])
            self.assertEqual(cfg_exact["blocks"][1]["beeps"], 2)
            self.assertEqual(cfg_exact["blocks"][1]["voice_cue"], "auto")
            self.assertTrue(cfg_exact["blocks"][1]["grade_feedback"])

            # Round-trip from stripped hand-edited JSON (without builder section)
            stripped = {k: v for k, v in loaded.items() if k != "builder"}
            cfg_inf = protocol.infer_builder_config(stripped)
            self.assertTrue(cfg_inf["inferred"])
            self.assertEqual(cfg_inf["blocks"][1]["delay_mode"], "random_normal")
            self.assertEqual(cfg_inf["blocks"][1]["beeps"], 2)
            self.assertAlmostEqual(cfg_inf["blocks"][1]["beep_gap_s"], 0.4)
            self.assertEqual(cfg_inf["blocks"][1]["voice_cue"], "auto")
            self.assertTrue(cfg_inf["blocks"][1]["grade_feedback"])
            self.assertEqual(cfg_inf["blocks"][2]["beeps"], 1)
            self.assertEqual(cfg_inf["blocks"][2]["voice_cue"], "Get ready")

        # Per-block specs preserve grade_feedback and audio cue fields
        per_block = protocol.build_per_block_specs("audio_grade_study", "", protocol.DEFAULT_DEFAULTS, tts, blocks, seed=11)
        self.assertEqual(len(per_block), 3)
        self.assertNotIn("grade_feedback", per_block[0][1])
        self.assertTrue(per_block[1][1].get("grade_feedback"))
        self.assertNotIn("grade_feedback", per_block[2][1])

        # preset_predictability_2x2 preserves beeps=2 on compiled trials
        cfg_2x2 = protocol.preset_predictability_2x2(seed=0)
        spec_2x2 = protocol.build_protocol_spec(
            cfg_2x2["name"], cfg_2x2["description"], cfg_2x2["defaults"],
            cfg_2x2["trial_types"], cfg_2x2["blocks"], seed=0, cues=cfg_2x2["cues"],
        )
        self.assertTrue(all(t.get("beeps") == 2 and t.get("beep_gap_s") == 0.5 for t in spec_2x2["trials"]))

        # Invalid beeps / negative beep_gap_s raise ValueError
        with self.assertRaises(ValueError):
            protocol.build_protocol_spec(
                "bad_beeps", "", protocol.DEFAULT_DEFAULTS, tts,
                [{"name": "B", "order_mode": "predictable_blocked", "delay_mode": "none", "beeps": 3, "counts": {"ant": 1}}],
            )
        with self.assertRaises(ValueError):
            protocol.build_protocol_spec(
                "bad_gap", "", protocol.DEFAULT_DEFAULTS, tts,
                [{"name": "B", "order_mode": "predictable_blocked", "delay_mode": "none", "beeps": 2, "beep_gap_s": -0.2, "counts": {"ant": 1}}],
            )

    def test_builder_ui_exp_sync_normal_warning_and_audio_controls(self):
        import tkinter as tk

        try:
            root = tk.Tk()
        except tk.TclError:
            self.skipTest("Tk display unavailable in headless environment")
        root.withdraw()
        try:
            app = builder.ExperimentBuilderApp(root)
            # Switch selected block to Random Exponential and test bidirectional λ <-> Median sync
            app.var_blk_delay_mode.set(builder.DELAY_LABELS["random_exponential"])
            app.var_blk_delay_min.set("0.5")
            app.var_blk_delay_max.set("4.0")
            app.var_blk_delay_lambda.set("0.8")
            blk0 = app.blocks[0]
            self.assertAlmostEqual(blk0["delay_lambda"], 0.8, places=5)
            self.assertAlmostEqual(
                blk0["delay_median_s"], protocol.truncated_exp_median(0.5, 4.0, 0.8), places=3
            )
            self.assertAlmostEqual(
                float(app.var_blk_delay_median.get()), protocol.truncated_exp_median(0.5, 4.0, 0.8), places=2
            )

            # Edit Median -> λ updates to exact bisection solution
            app.var_blk_delay_median.set("1.5")
            expected_lam = protocol.truncated_exp_lambda_from_median(1.5, 0.5, 4.0)
            self.assertAlmostEqual(blk0["delay_lambda"], expected_lam, places=4)
            self.assertAlmostEqual(float(app.var_blk_delay_lambda.get()), expected_lam, places=3)

            # Switch to Random Normal -> rising hazard note, then low-mass warning
            app.var_blk_delay_mode.set(builder.DELAY_LABELS["random_normal"])
            app.var_blk_delay_mean.set("2.2")
            app.var_blk_delay_sd.set("0.5")
            self.assertIn("rising hazard", app.lbl_blk_delay_info.cget("text").lower())
            app.var_blk_delay_mean.set("20.0")
            self.assertIn("warning", app.lbl_blk_delay_info.cget("text").lower())

            # Per-block audio cues & post-trial grading controls
            app.var_blk_beeps.set("2")
            app.var_blk_beep_gap.set("0.4")
            app.var_blk_voice_mode.set("Auto direction")
            app.var_blk_grade_feedback.set(True)
            self.assertEqual(blk0["beeps"], 2)
            self.assertAlmostEqual(blk0["beep_gap_s"], 0.4, places=3)
            self.assertEqual(blk0["voice_cue"], "auto")
            self.assertTrue(blk0["grade_feedback"])

            # Custom voice cue
            app.var_blk_voice_mode.set("Custom")
            app.var_blk_voice_custom.set("Brace now")
            self.assertEqual(blk0["voice_cue"], "Brace now")
            self.assertIsNotNone(app.current_spec)
            self.assertTrue(app.current_spec.get("grade_feedback"))
            self.assertEqual(app.current_spec["trials"][0]["voice_cue"], "Brace now")
        finally:
            root.destroy()


if __name__ == "__main__":
    unittest.main()
