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


if __name__ == "__main__":
    unittest.main()
