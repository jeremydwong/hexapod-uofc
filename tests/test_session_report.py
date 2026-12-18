"""Unit tests for session report accelerometer alignment visualization & appendix HTML."""
from __future__ import annotations

import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest import mock
import xml.etree.ElementTree as ET

import numpy as np

from uofc_hexa.expt import accel_cal, session_report, svg_utils
from tests.test_review import _write_deadweight_session


class TestSessionReportAccelAlignment(unittest.TestCase):
    def test_plot_accel_alignment_3d_and_2d_vector_svg(self):
        cal_3d = {
            "S_ms2_per_v": [
                [11.70943, -0.47139, -21.52912],
                [21.66435, -0.22703, 12.17130],
                [-0.39386, -25.44239, 0.61114],
            ],
            "S_rows": ["sway_ms2", "surge_ms2", "heave_ms2"],
            "S_cols": ["ai13", "ai14", "ai15"],
            "axes_excited": ["heave", "surge", "sway"],
            "aux_channels": {
                "ai13": {"active": True},
                "ai14": {"active": True},
                "ai15": {"active": True},
            },
        }
        cal_2d = {
            "S_ms2_per_v": [
                [21.65, 0.0, -12.50],
                [12.50, 0.0, 21.65],
            ],
            "S_rows": ["sway_ms2", "surge_ms2"],
            "S_cols": ["ai13", "ai14", "ai15"],
            "axes_excited": ["surge", "sway"],
            "aux_channels": {
                "ai13": {"active": True},
                "ai14": {"active": False},
                "ai15": {"active": True},
            },
        }

        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            for tag, cal in (("3d", cal_3d), ("2d", cal_2d)):
                out_svg = td_p / f"07_accel_alignment_{tag}.svg"
                err = io.StringIO()
                with contextlib.redirect_stderr(err):
                    saved = session_report._plot_accel_alignment(
                        {"cal_obj": cal},
                        out_svg,
                        accel_pos_m=(-0.05, 0.30, -0.05),
                    )
                self.assertIsNotNone(saved)
                assert saved is not None
                self.assertEqual(saved.suffix, ".svg")
                self.assertTrue(saved.is_file())
                size_mb = saved.stat().st_size / (1024.0 * 1024.0)
                self.assertGreater(saved.stat().st_size, 5_000)
                self.assertLess(size_mb, 3.0)
                self.assertEqual(err.getvalue(), "")

                root = ET.fromstring(saved.read_text(encoding="utf-8"))
                self.assertTrue(root.tag.endswith("svg"))
                # Pure vector SVG: zero embedded raster <image> elements
                self.assertEqual(len(root.findall(".//{http://www.w3.org/2000/svg}image")), 0)

            # Returns None cleanly when no calibration is attached
            self.assertIsNone(session_report._plot_accel_alignment({}, td_p / "missing.svg"))

    def test_generate_html_report_embeds_alignment_svg_and_plain_english_appendix(self):
        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            npz_path = _write_deadweight_session(td_p / "dw_session")

            # Upgrade the calibration JSON to a 3D rotated calibration matching real rig geometry
            cal_json = accel_cal.find_calibration_jsons(npz_path.parent)[-1]
            cal = json.loads(cal_json.read_text(encoding="utf-8"))
            cal["S_ms2_per_v"] = [
                [11.70943, -0.47139, -21.52912],
                [21.66435, -0.22703, 12.17130],
                [-0.39386, -25.44239, 0.61114],
            ]
            cal["S_rows"] = ["sway_ms2", "surge_ms2", "heave_ms2"]
            cal["axes_excited"] = ["heave", "surge", "sway"]
            cal["aux_channels"] = {
                "ai13": {"active": True, "baseline_v": 0.93},
                "ai14": {"active": True, "baseline_v": 0.52},
                "ai15": {"active": True, "baseline_v": 0.94},
            }
            cal_json.write_text(json.dumps(cal, indent=2), encoding="utf-8")

            saved_axes: dict[str, tuple[int, int]] = {}
            orig_save = svg_utils.save_svg

            def _spy(fig, out_path, **kw):
                saved_axes[Path(out_path).name] = (svg_utils.count_figure_points(fig), len(fig.axes))
                return orig_save(fig, out_path, **kw)

            with mock.patch.object(session_report.svg_utils, "save_svg", side_effect=_spy):
                rep = session_report.generate_html_report(npz_path, out_dir=td_p / "rep")

            fig_names = [fp.name for fp in rep["figures"]]
            self.assertIn("07_accel_alignment.svg", fig_names)
            self.assertEqual(saved_axes["07_accel_alignment.svg"][1], 2)
            self.assertLess(saved_axes["07_accel_alignment.svg"][0], 50_000)

            html_txt = rep["html_path"].read_text(encoding="utf-8")
            self.assertNotIn("data:image/png;base64,", html_txt)
            self.assertIn("data:image/svg+xml;base64,", html_txt)

            app_start = html_txt.find('id="cal-deadweight-appendix"')
            footer_pos = html_txt.find("<footer>")
            self.assertGreater(app_start, 0)
            self.assertLess(app_start, footer_pos)
            app_html = html_txt[app_start:footer_pos]

            for frag in (
                "Accelerometer Axis Alignment (Plain-English Orientation)",
                "07_accel_alignment.svg",
                "ai13 (Red)",
                "ai14 (Green)",
                "ai15 (Blue)",
                "DOWN (−Heave)",
                "right-handed",
            ):
                self.assertIn(frag, app_html)


if __name__ == "__main__":
    unittest.main()
