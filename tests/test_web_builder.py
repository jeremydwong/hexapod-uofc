"""Unit & HTTP tests for the 3D HTML Experiment Builder backend (`web_builder.py`)."""
from __future__ import annotations

import asyncio
import errno
import json
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock
import urllib.error
import urllib.request

import numpy as np
from tornado.httputil import HTTPServerRequest

from uofc_hexa.expt import builder, command, fsm, protocol, web_builder


class _MockConnection:
    """Minimal Tornado HTTPConnection stub for in-process handler dispatch (zero sockets)."""

    def __init__(self):
        self.status_code: int | None = None
        self.headers: dict[str, str] = {}
        self.body = bytearray()
        self.context = SimpleNamespace(remote_ip="127.0.0.1", protocol="http")
        self.done = asyncio.Event()

    def write_headers(self, start_line, headers, chunk=None):
        self.status_code = start_line.code
        self.headers = {k.lower(): v for k, v in headers.get_all()}
        if chunk:
            self.body.extend(chunk)
        fut = asyncio.get_running_loop().create_future()
        fut.set_result(None)
        return fut

    def write(self, chunk):
        self.body.extend(chunk)
        fut = asyncio.get_running_loop().create_future()
        fut.set_result(None)
        return fut

    def finish(self):
        self.done.set()

    def set_close_callback(self, _cb):
        pass


def _dispatch(app, path: str, method: str = "GET", json_body: dict | None = None) -> tuple[int, dict[str, str], bytes]:
    body = json.dumps(json_body).encode("utf-8") if json_body is not None else b""

    async def _run():
        conn = _MockConnection()
        req = HTTPServerRequest(
            method=method,
            uri=path,
            version="HTTP/1.1",
            host="127.0.0.1:7075",
            connection=conn,
            body=body,
        )
        delegate = app.find_handler(req)
        res = delegate.execute()
        if res is not None:
            await res
        await asyncio.wait_for(conn.done.wait(), timeout=2.0)
        return conn.status_code, conn.headers, bytes(conn.body)

    return asyncio.run(_run())


class TestTimelineEngine(unittest.TestCase):
    def _assert_timeline_continuous(self, timeline: dict) -> None:
        segs = timeline["segments"]
        self.assertGreater(len(segs), 0)
        self.assertAlmostEqual(segs[0]["t0"], 0.0, places=6)
        self.assertAlmostEqual(segs[-1]["t1"], timeline["total_s"], places=6)
        self.assertEqual(segs[0]["p0_xyz"], timeline["home_xyz_mm"])
        self.assertEqual(segs[-1]["p1_xyz"], timeline["home_xyz_mm"])

        # Strict segment-to-segment continuity in time and pose
        for a, b in zip(segs, segs[1:]):
            self.assertAlmostEqual(a["t1"], b["t0"], places=6)
            self.assertEqual(a["p1_xyz"], b["p0_xyz"])
            self.assertGreater(a["t1"], a["t0"])
            self.assertGreater(b["t1"], b["t0"])

        # Verify C^2 smoothness (position, velocity, accel continuous across every boundary)
        eps = 1e-5
        for seg in segs:
            t0, t1 = seg["t0"], seg["t1"]
            if t1 - t0 < 4 * eps:
                continue
            p_start = web_builder.eval_timeline_pose(timeline, t0 + eps)
            p_end = web_builder.eval_timeline_pose(timeline, t1 - eps)
            for k in range(3):
                self.assertAlmostEqual(p_start["xyz_mm"][k], seg["p0_xyz"][k], places=2)
                self.assertAlmostEqual(p_end["xyz_mm"][k], seg["p1_xyz"][k], places=2)
                self.assertAlmostEqual(p_start["vel_mm_s"][k], 0.0, places=1)
                self.assertAlmostEqual(p_end["vel_mm_s"][k], 0.0, places=1)
                self.assertAlmostEqual(p_start["acc_m_s2"][k], 0.0, places=1)
                self.assertAlmostEqual(p_end["acc_m_s2"][k], 0.0, places=1)

    def test_return_always_timeline_and_smoothstep_kinematics(self):
        cfg = protocol.preset_predictability_2x2(seed=7)
        # Keep first block only for crisp check
        cfg["blocks"] = [cfg["blocks"][0]]
        cfg["blocks"][0]["counts"] = {"surge_ant_60": 2, "surge_post_60": 2}
        spec = protocol.build_protocol_spec(
            name=cfg["name"],
            description=cfg["description"],
            defaults=cfg["defaults"],
            trial_types=cfg["trial_types"],
            blocks=cfg["blocks"],
            seed=cfg["seed"],
            cues=cfg["cues"],
            home_xyz_mm=[0.0, 0.0, 0.0],
        )

        tl = web_builder.build_experiment_timeline(spec)
        self.assertEqual(tl["n_trials"], 4)
        self.assertEqual(tl["home_xyz_mm"], [0.0, 0.0, 0.0])
        self.assertEqual(len(tl["blocks"]), 1)
        self.assertEqual(tl["blocks"][0]["return_mode"], "return_always")
        self._assert_timeline_continuous(tl)

        # Every trial returns home -> 4 movetgt and 4 return segments, plus 4 homed with 2 beeps each
        moves = [s for s in tl["segments"] if s["kind"] == "movetgt"]
        rets = [s for s in tl["segments"] if s["kind"] == "return"]
        homeds = [s for s in tl["segments"] if s["kind"] == "homed"]
        self.assertEqual(len(moves), 4)
        self.assertEqual(len(rets), 4)
        self.assertEqual(len(homeds), 4)

        for hseg in homeds:
            self.assertAlmostEqual(hseg["beep1_t"], hseg["t0"], places=6)
            self.assertAlmostEqual(hseg["beep2_t"], hseg["t0"] + 0.5, places=6)

        for rseg in rets:
            self.assertEqual(rseg["p1_xyz"], [0.0, 0.0, 0.0])

        # Exact smoothstep peak velocity at midpoint u=0.5 of first movetgt
        m0 = moves[0]
        dur = m0["t1"] - m0["t0"]
        expected_dur = max(0.2, 1.875 * 60.0 / 200.0)
        self.assertAlmostEqual(dur, expected_dur, places=5)
        mid_pose = web_builder.eval_timeline_pose(tl, 0.5 * (m0["t0"] + m0["t1"]))
        self.assertAlmostEqual(mid_pose["xyz_mm"][1], 30.0, places=3)
        self.assertAlmostEqual(mid_pose["vel_mm_s"][1], 200.0, places=2)
        self.assertAlmostEqual(mid_pose["acc_m_s2"][1], 0.0, places=3)

        # Exact peak acceleration at u = 0.5 - 1/(2*sqrt(3))
        u_acc = 0.5 - 1.0 / (2.0 * math.sqrt(3.0))
        acc_pose = web_builder.eval_timeline_pose(tl, m0["t0"] + u_acc * dur)
        expected_acc_m_s2 = (protocol.SMOOTHSTEP_PEAK_ACCEL * 60.0 / (dur ** 2)) / 1000.0
        self.assertAlmostEqual(acc_pose["acc_m_s2"][1], expected_acc_m_s2, places=3)

    def test_stationkeep_lowered_home_no_intermediate_returns_and_continuous(self):
        cfg = web_builder.preset_stationkeep_demo(seed=42)
        spec = protocol.build_protocol_spec(
            name=cfg["name"],
            description=cfg["description"],
            defaults=cfg["defaults"],
            trial_types=cfg["trial_types"],
            blocks=cfg["blocks"],
            seed=cfg["seed"],
            cues=cfg["cues"],
            home_xyz_mm=cfg["home_xyz_mm"],
        )

        tl = web_builder.build_experiment_timeline(spec)
        self.assertEqual(tl["n_trials"], 20)
        self.assertEqual(tl["home_xyz_mm"], [0.0, 0.0, -20.0])
        self._assert_timeline_continuous(tl)

        # Zero glides (valid continuous stationkeep walk)
        glides = [s for s in tl["segments"] if s["kind"] == "glide"]
        self.assertEqual(len(glides), 0)

        # Only ONE return segment at the very end of the block (trial 20), ending at [0, 0, -20]
        rets = [s for s in tl["segments"] if s["kind"] == "return"]
        self.assertLessEqual(len(rets), 1)
        if rets:
            self.assertEqual(rets[0]["trial_num"], 20)
            self.assertEqual(rets[0]["p1_xyz"], [0.0, 0.0, -20.0])

        # Every segment stays at heave == -20 mm
        for seg in tl["segments"]:
            self.assertAlmostEqual(seg["p0_xyz"][2], -20.0, places=6)
            self.assertAlmostEqual(seg["p1_xyz"][2], -20.0, places=6)

        # Intermediate stationkeep trials skip pre_cop when feedback_window_s == 0
        pre_cops = [s for s in tl["segments"] if s["kind"] == "pre_cop"]
        self.assertEqual(len(pre_cops), 1)
        self.assertEqual(pre_cops[0]["trial_num"], 1)

        # Dense sampling check: no pose jump > max_speed * dt anywhere across timeline
        ts = np.linspace(0.0, tl["total_s"], 1000)
        prev = web_builder.eval_timeline_pose(tl, float(ts[0]))["xyz_mm"]
        for t in ts[1:]:
            cur = web_builder.eval_timeline_pose(tl, float(t))["xyz_mm"]
            dt = tl["total_s"] / 999.0
            step = math.hypot(cur[0] - prev[0], cur[1] - prev[1], cur[2] - prev[2])
            self.assertLessEqual(step, 250.0 * dt + 1e-3)
            prev = cur

    def test_quiet_stance_trial_timeline(self):
        qs = protocol.make_quiet_stance_template(duration_s=30.0)
        spec = protocol.build_protocol_spec(
            name="qs_test",
            description="Quiet stance baseline",
            defaults=protocol.DEFAULT_DEFAULTS,
            trial_types=[qs],
            blocks=[{
                "name": "Quiet Baseline",
                "condition": "Standing still",
                "order_mode": "predictable_blocked",
                "return_mode": "return_always",
                "delay_mode": "none",
                "counts": {qs["id"]: 1},
            }],
            seed=0,
            home_xyz_mm=[0.0, 0.0, 0.0],
        )

        tl = web_builder.build_experiment_timeline(spec)
        self.assertEqual(tl["n_trials"], 1)
        kinds = [s["kind"] for s in tl["segments"]]
        self.assertEqual(kinds, ["wait_cop"])
        self.assertTrue(tl["segments"][0]["quiet_stance"])
        self.assertAlmostEqual(tl["total_s"], 30.0, places=5)

        mid = web_builder.eval_timeline_pose(tl, 15.0)
        self.assertEqual(mid["xyz_mm"], [0.0, 0.0, 0.0])
        self.assertEqual(mid["vel_mm_s"], [0.0, 0.0, 0.0])
        self.assertEqual(mid["acc_m_s2"], [0.0, 0.0, 0.0])
        self.assertEqual(mid["kind"], "wait_cop")

    def test_explicit_start_pose_emits_glide(self):
        spec = {
            "name": "glide_test",
            "home_xyz_mm": [0.0, 0.0, -10.0],
            "defaults": protocol.DEFAULT_DEFAULTS,
            "trials": [
                {
                    "axis": "surge",
                    "distance_mm": 50.0,
                    "random_s": 0.5,
                    "start_sway_mm": 40.0,
                    "start_surge_mm": 0.0,
                    "return_mode": 0,
                }
            ],
        }
        tl = web_builder.build_experiment_timeline(spec)
        kinds = [s["kind"] for s in tl["segments"]]
        self.assertEqual(kinds, ["glide", "pre_cop", "homed", "movetgt", "wait_cop", "return"])
        self.assertEqual(tl["segments"][0]["p0_xyz"], [0.0, 0.0, -10.0])
        self.assertEqual(tl["segments"][0]["p1_xyz"], [40.0, 0.0, -10.0])
        self.assertEqual(tl["segments"][3]["p1_xyz"], [40.0, 50.0, -10.0])
        self.assertEqual(tl["segments"][-1]["p1_xyz"], [0.0, 0.0, -10.0])
        self._assert_timeline_continuous(tl)

    def test_empty_spec_timeline(self):
        tl = web_builder.build_experiment_timeline({"name": "empty", "trials": [], "home_xyz_mm": [0, 0, -20]})
        self.assertEqual(tl["total_s"], 0.0)
        self.assertEqual(tl["segments"], [])
        self.assertEqual(tl["n_trials"], 0)
        pose = web_builder.eval_timeline_pose(tl, 1.0)
        self.assertEqual(pose["kind"], "idle")
        self.assertEqual(pose["xyz_mm"], [0.0, 0.0, -20.0])

    def test_four_beep_timeline_emits_all_beep_times_and_post_beep_delay(self):
        tts = [{"id": "fwd", "label": "Forward", "axis": "surge", "distance_mm": 60.0, "peak_speed_mm_s": 200.0}]
        spec = protocol.build_protocol_spec(
            name="four_beeps",
            description="",
            defaults=protocol.DEFAULT_DEFAULTS,
            trial_types=tts,
            blocks=[{
                "name": "FourBeeps",
                "condition": "4b",
                "order_mode": "predictable_blocked",
                "delay_mode": "fixed",
                "delay_s": 0.5,
                "beeps": 4,
                "beep_gap_s": 0.5,
                "counts": {"fwd": 2},
            }],
            seed=1,
        )
        tl = web_builder.build_experiment_timeline(spec)
        homeds = [s for s in tl["segments"] if s["kind"] == "homed"]
        self.assertEqual(len(homeds), 2)
        for hseg in homeds:
            # 3 gaps * 0.5 s + 0.5 s post-beep delay = 2.0 s total HOMED wait
            self.assertAlmostEqual(hseg["t1"] - hseg["t0"], 2.0, places=5)
            self.assertEqual(len(hseg["beep_times"]), 4)
            for k, bt in enumerate(hseg["beep_times"]):
                self.assertAlmostEqual(bt, hseg["t0"] + k * 0.5, places=6)


class TestGeometryPayload(unittest.TestCase):
    def test_geometry_and_reach_payload_structure(self):
        payload = web_builder.geometry_and_reach_payload()
        # Must be strict RFC-8259 JSON (no NaN/Inf)
        encoded = json.dumps(payload, allow_nan=False)
        decoded = json.loads(encoded)

        scene = decoded["scene"]
        for key in (
            "foot", "top_z0", "top_side", "top_t", "base_t",
            "plate_side", "plate_t", "plate_x", "colors",
            "base_j", "top_j", "cam_target", "cam_offset", "triad_l",
        ):
            self.assertIn(key, scene)
        self.assertEqual(len(scene["base_j"]), 6)
        self.assertEqual(len(scene["top_j"]), 6)

        reach = decoded["reachability"]
        self.assertEqual(len(reach["angles_deg"]), 72)
        expected_heaves = [str(h) for h in range(-40, 15, 5)]
        self.assertEqual(sorted(reach["slices"].keys(), key=int), expected_heaves)
        for h_key, radii in reach["slices"].items():
            self.assertEqual(len(radii), 72, f"heave {h_key} slice length")
            self.assertTrue(all(isinstance(r, (int, float)) and r > 100.0 for r in radii))

        # Lowered -20 mm should have wider forward (+surge, 90 deg -> index 18) reach than 0 mm
        self.assertGreater(reach["slices"]["-20"][18], reach["slices"]["0"][18])

        lim = decoded["limits"]
        for key in ("LIMITS_MM", "LIMITS_LOW_MM", "HOME_HEAVE_MM", "LOW_HOME_HEAVE_MM", "HOME_XY_MAX_MM"):
            self.assertIn(key, lim)
        self.assertEqual(lim["HOME_HEAVE_MM"], list(fsm.HOME_HEAVE_MM))
        self.assertEqual(lim["LOW_HOME_HEAVE_MM"], list(fsm.LOW_HOME_HEAVE_MM))
        self.assertEqual(lim["HOME_XY_MAX_MM"], fsm.HOME_XY_MAX_MM)


class TestBuilderHttpEndpoints(unittest.TestCase):
    def test_init_preset_build_save_open_and_shutdown(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            picked_holder = {"path": None}
            srv = web_builder.BuilderWebServer(
                bind=False,
                state_path=tmp / "builder_state.json",
                open_dialog_fn=lambda _init_dir: picked_holder["path"],
            )
            app = srv.app

            # 1. GET /api/init
            code, _hdrs, raw = _dispatch(app, "/api/init", "GET")
            self.assertEqual(code, 200)
            init_data = json.loads(raw.decode("utf-8"))
            for key in ("geometry", "presets", "protocols", "default_dir", "initial_config"):
                self.assertIn(key, init_data)
            preset_ids = {p["id"] for p in init_data["presets"]}
            self.assertTrue({"quick_pilot", "predictability_2x2", "demo_surge", "stationkeep_demo"}.issubset(preset_ids))

            # 2. GET /favicon.ico
            code, hdrs, raw = _dispatch(app, "/favicon.ico", "GET")
            self.assertEqual(code, 200)
            self.assertEqual(hdrs.get("content-type"), "image/x-icon")
            self.assertGreater(len(raw), 100)

            # 3. POST /api/preset (stationkeep_demo)
            code, _hdrs, raw = _dispatch(app, "/api/preset", "POST", {"name": "stationkeep_demo"})
            self.assertEqual(code, 200)
            preset_resp = json.loads(raw.decode("utf-8"))
            self.assertTrue(preset_resp["ok"])
            self.assertEqual(preset_resp["name"], "stationkeep_demo")
            sk_cfg = preset_resp["config"]
            self.assertEqual(sk_cfg["home_xyz_mm"], [0.0, 0.0, -20.0])
            self.assertEqual(sk_cfg["blocks"][0]["return_mode"], "return_stationkeep")

            # Unknown preset -> 400
            code, _hdrs, raw = _dispatch(app, "/api/preset", "POST", {"name": "nonexistent_preset"})
            self.assertEqual(code, 400)
            self.assertFalse(json.loads(raw.decode("utf-8"))["ok"])

            # 4. POST /api/build (stationkeep_demo)
            code, _hdrs, raw = _dispatch(app, "/api/build", "POST", {"config": sk_cfg})
            self.assertEqual(code, 200)
            build_resp = json.loads(raw.decode("utf-8"))
            self.assertTrue(build_resp["ok"])
            self.assertIsNone(build_resp["error"])
            self.assertEqual(build_resp["n_trials"], 20)
            self.assertEqual(build_resp["home_xyz_mm"], [0.0, 0.0, -20.0])
            self.assertGreater(build_resp["duration_s"], 10.0)
            self.assertTrue(build_resp["stationkeep_stats"]["any_stationkeep"])
            self.assertGreaterEqual(build_resp["stationkeep_stats"]["min_margin_mm"], 24.9)

            # Verify checksum matches command.table_sum exactly
            _name, validated = protocol.validate_spec(build_resp["spec"])
            expected_csum = command.table_sum(validated, home=[0.0, 0.0, -20.0])
            self.assertAlmostEqual(build_resp["checksum"], expected_csum, places=4)

            # Invalid build config -> ok: False with clear error
            bad_cfg = dict(sk_cfg, home_xyz_mm=[0.0, 0.0, -99.0])
            code, _hdrs, raw = _dispatch(app, "/api/build", "POST", {"config": bad_cfg})
            self.assertEqual(code, 200)
            bad_resp = json.loads(raw.decode("utf-8"))
            self.assertFalse(bad_resp["ok"])
            self.assertTrue(bad_resp["error"])

            # 5. POST /api/save (single JSON)
            out_json = tmp / "my_stationkeep.json"
            code, _hdrs, raw = _dispatch(app, "/api/save", "POST", {
                "config": sk_cfg,
                "path": str(out_json),
                "per_block": False,
            })
            self.assertEqual(code, 200)
            save_resp = json.loads(raw.decode("utf-8"))
            self.assertTrue(save_resp["ok"])
            self.assertEqual(len(save_resp["paths"]), 1)
            self.assertTrue(Path(save_resp["paths"][0]).is_file())
            loaded_name, loaded_trials = protocol.load(out_json)
            self.assertEqual(loaded_name, "stationkeep_demo")
            self.assertEqual(len(loaded_trials), 20)

            # 6. POST /api/save (per_block=True with 4-block predictability_2x2)
            _pid, _lbl, p22_cfg = web_builder.get_preset_config("predictability_2x2")
            per_blk_dir = tmp / "per_block_out"
            code, _hdrs, raw = _dispatch(app, "/api/save", "POST", {
                "config": p22_cfg,
                "path": str(per_blk_dir),
                "per_block": True,
            })
            self.assertEqual(code, 200)
            pb_resp = json.loads(raw.decode("utf-8"))
            self.assertTrue(pb_resp["ok"])
            self.assertEqual(len(pb_resp["paths"]), 4)
            for p_str in pb_resp["paths"]:
                _bn, b_trials = protocol.load(p_str)
                self.assertEqual(len(b_trials), 20)

            # 7. POST /api/open (explicit path)
            code, _hdrs, raw = _dispatch(app, "/api/open", "POST", {"path": str(out_json)})
            self.assertEqual(code, 200)
            open_resp = json.loads(raw.decode("utf-8"))
            self.assertTrue(open_resp["ok"])
            self.assertEqual(open_resp["config"]["name"], "stationkeep_demo")
            self.assertEqual(open_resp["timeline"]["n_trials"], 20)
            self.assertEqual(open_resp["home_xyz_mm"], [0.0, 0.0, -20.0])

            # 8. POST /api/open (native dialog cancelled, then picked)
            picked_holder["path"] = None
            code, _hdrs, raw = _dispatch(app, "/api/open", "POST", {})
            self.assertEqual(code, 200)
            cancel_resp = json.loads(raw.decode("utf-8"))
            self.assertFalse(cancel_resp["ok"])
            self.assertTrue(cancel_resp["cancelled"])

            picked_holder["path"] = str(out_json)
            code, _hdrs, raw = _dispatch(app, "/api/open", "POST", {})
            self.assertEqual(code, 200)
            picked_resp = json.loads(raw.decode("utf-8"))
            self.assertTrue(picked_resp["ok"])
            self.assertEqual(picked_resp["config"]["name"], "stationkeep_demo")

            # 9. Init with initial protocol_path preloaded
            srv_pre = web_builder.BuilderWebServer(protocol_path=out_json, bind=False)
            code, _hdrs, raw = _dispatch(srv_pre.app, "/api/init", "GET")
            self.assertEqual(code, 200)
            pre_init = json.loads(raw.decode("utf-8"))
            self.assertEqual(pre_init["initial_config"]["name"], "stationkeep_demo")
            self.assertEqual(pre_init["initial_timeline"]["n_trials"], 20)

            # 10. POST /api/shutdown
            self.assertFalse(srv.close_requested.is_set())
            code, _hdrs, raw = _dispatch(app, "/api/shutdown", "POST", {})
            self.assertEqual(code, 200)
            self.assertTrue(json.loads(raw.decode("utf-8"))["ok"])
            self.assertTrue(srv.close_requested.is_set())

    def test_loopback_http_smoke(self):
        try:
            srv = web_builder.BuilderWebServer(port=7089, bind=True)
        except OSError as exc:
            if exc.errno in (errno.EPERM, errno.EACCES):
                self.skipTest(f"loopback socket bind blocked in sandbox: {exc}")
            raise
        try:
            try:
                with urllib.request.urlopen(f"{srv.url}api/init", timeout=3.0) as resp:
                    self.assertEqual(resp.status, 200)
                    data = json.loads(resp.read().decode("utf-8"))
                    self.assertIn("geometry", data)
                    self.assertIn("presets", data)
            except urllib.error.URLError as exc:
                reason = getattr(exc, "reason", None)
                if isinstance(reason, OSError) and reason.errno in (errno.EPERM, errno.EACCES):
                    self.skipTest(f"loopback socket connect blocked in sandbox: {reason}")
                raise
        finally:
            srv.close()

    def test_builder_state_stub_persistence_and_restore(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            tmp = Path(tmpdir)
            st_path = tmp / "expt_builder_state.json"

            srv1 = web_builder.BuilderWebServer(bind=False, state_path=st_path)
            code, _hdrs, raw = _dispatch(srv1.app, "/api/state", "POST", {
                "preset": "predictability_2x2",
                "home_xyz_mm": [0.0, 0.0, -20.0],
                "defaults": {"peak_speed_mm_s": 225.0, "cop_radius_mm": 35.0},
                "seed": 42,
                "subject": {"leg_length_cm": 96.0, "body_mass_kg": 82.0},
                "view": {"show_kite": False, "camera_preset": "top"},
            })
            self.assertEqual(code, 200)
            self.assertTrue(json.loads(raw.decode("utf-8"))["ok"])
            self.assertTrue(st_path.is_file())

            # Fresh server restores remembered defaults, subject mechanics, and view
            srv2 = web_builder.BuilderWebServer(bind=False, state_path=st_path)
            code, _hdrs, raw = _dispatch(srv2.app, "/api/init", "GET")
            self.assertEqual(code, 200)
            init2 = json.loads(raw.decode("utf-8"))
            self.assertEqual(init2["initial_config"]["home_xyz_mm"], [0.0, 0.0, -20.0])
            self.assertEqual(init2["initial_config"]["defaults"]["peak_speed_mm_s"], 225.0)
            self.assertEqual(init2["initial_config"]["defaults"]["cop_radius_mm"], 35.0)
            self.assertEqual(init2["initial_config"]["seed"], 42)
            self.assertEqual(init2["builder_state"]["subject"]["leg_length_cm"], 96.0)
            self.assertEqual(init2["builder_state"]["subject"]["body_mass_kg"], 82.0)
            self.assertFalse(init2["builder_state"]["view"]["show_kite"])
            self.assertEqual(init2["builder_state"]["view"]["camera_preset"], "top")

    def test_builder_cli_defaults_to_web_ui(self):
        with mock.patch("uofc_hexa.expt.web_builder.run_web_builder") as mock_run:
            builder.main(["--port", "7080", "--no-browser", "--preset", "stationkeep_demo"])
            mock_run.assert_called_once_with(
                protocol_path=None,
                port=7080,
                open_browser=False,
                preset_name="stationkeep_demo",
            )

    def test_predictability_2x2_protocol_stationkeep_applies_only_to_randomized_blocks(self):
        # Verify presets use unpredictable_random rather than unpredictable_pseudo
        p22_raw = protocol.preset_predictability_2x2(seed=7)
        self.assertEqual(p22_raw["blocks"][2]["order_mode"], "unpredictable_random")
        self.assertEqual(p22_raw["blocks"][3]["order_mode"], "unpredictable_random")
        self.assertEqual(protocol.preset_quick_pilot(seed=0)["blocks"][0]["order_mode"], "unpredictable_random")
        self.assertEqual(web_builder.preset_stationkeep_demo(seed=0)["blocks"][0]["order_mode"], "unpredictable_random")

        with tempfile.TemporaryDirectory() as tmpdir:
            srv = web_builder.BuilderWebServer(bind=False, state_path=Path(tmpdir) / "state.json")
            app = srv.app

            # Test both raw preset and /api/preset config with protocol-level return_stationkeep
            code, _hdrs, raw = _dispatch(app, "/api/preset", "POST", {"name": "predictability_2x2", "seed": 7})
            self.assertEqual(code, 200)
            api_cfg = json.loads(raw.decode("utf-8"))["config"]

            for label, base_cfg in (("raw_preset", p22_raw), ("api_preset", api_cfg)):
                cfg = json.loads(json.dumps(base_cfg))
                cfg["return_mode"] = "return_stationkeep"
                code, _hdrs, raw = _dispatch(app, "/api/build", "POST", {"config": cfg})
                self.assertEqual(code, 200, label)
                resp = json.loads(raw.decode("utf-8"))
                self.assertTrue(resp["ok"], f"{label}: {resp.get('error')}")
                self.assertIsNone(resp["error"])
                self.assertEqual(resp["n_trials"], 80)

                trials = resp["spec"]["trials"]
                by_block: dict[str, list[dict]] = {}
                for tr in trials:
                    by_block.setdefault(tr["block"], []).append(tr)

                self.assertEqual(list(by_block.keys()), ["PD-PT", "PD-UT", "UD-PT", "UD-UT"])
                # Blocks 1-2 (blocked): every trial returns home (return_mode == 0)
                for bname in ("PD-PT", "PD-UT"):
                    b_trials = by_block[bname]
                    self.assertEqual(len(b_trials), 20, f"{label} {bname}")
                    self.assertTrue(all(int(t["return_mode"]) == 0 for t in b_trials), f"{label} {bname}")

                # Blocks 3-4 (randomized): stationkeep (return_mode == 1), last trial of each block == 0
                for bname in ("UD-PT", "UD-UT"):
                    b_trials = by_block[bname]
                    self.assertEqual(len(b_trials), 20, f"{label} {bname}")
                    self.assertTrue(all(int(t["return_mode"]) == 1 for t in b_trials[:-1]), f"{label} {bname}")
                    self.assertEqual(int(b_trials[-1]["return_mode"]), 0, f"{label} {bname}")

                tl_blocks = resp["timeline"]["blocks"]
                self.assertEqual(
                    [b["return_mode"] for b in tl_blocks],
                    ["return_always", "return_always", "return_stationkeep", "return_stationkeep"],
                )

            # Per-block explicit opt-out on UD-PT + quiet stance block + alternating opt-in + legacy unpredictable_pseudo
            qs = protocol.make_quiet_stance_template(duration_s=10.0)
            mixed_cfg = json.loads(json.dumps(p22_raw))
            mixed_cfg["trial_types"].append(qs)
            mixed_cfg["return_mode"] = "return_stationkeep"
            mixed_cfg["blocks"][0]["return_mode"] = "default"
            mixed_cfg["blocks"][2]["return_mode"] = "return_always"  # explicit opt-out on UD-PT
            mixed_cfg["blocks"][3]["order_mode"] = "unpredictable_pseudo"  # silent backward compat
            mixed_cfg["blocks"].append({
                "name": "QuietBase",
                "condition": "Quiet",
                "order_mode": "unpredictable_random",
                "delay_mode": "none",
                "counts": {qs["id"]: 1},
            })
            mixed_cfg["blocks"].append({
                "name": "AltDefault",
                "condition": "Alternating default",
                "order_mode": "alternating",
                "delay_mode": "none",
                "counts": {"surge_ant_60": 2, "surge_post_60": 2},
            })
            mixed_cfg["blocks"].append({
                "name": "AltOptIn",
                "condition": "Alternating opt-in",
                "order_mode": "alternating",
                "return_mode": "return_stationkeep",
                "delay_mode": "none",
                "counts": {"surge_ant_60": 2, "surge_post_60": 2},
            })
            code, _hdrs, raw = _dispatch(app, "/api/build", "POST", {"config": mixed_cfg})
            self.assertEqual(code, 200)
            mresp = json.loads(raw.decode("utf-8"))
            self.assertTrue(mresp["ok"], mresp.get("error"))
            m_by_blk: dict[str, list[dict]] = {}
            for tr in mresp["spec"]["trials"]:
                m_by_blk.setdefault(tr["block"], []).append(tr)
            self.assertTrue(all(int(t["return_mode"]) == 0 for t in m_by_blk["PD-PT"]))
            self.assertTrue(all(int(t["return_mode"]) == 0 for t in m_by_blk["UD-PT"]))
            self.assertTrue(all(int(t["return_mode"]) == 1 for t in m_by_blk["UD-UT"][:-1]))
            self.assertEqual(int(m_by_blk["UD-UT"][-1]["return_mode"]), 0)
            self.assertEqual([int(t["return_mode"]) for t in m_by_blk["QuietBase"]], [0])
            self.assertTrue(all(int(t["return_mode"]) == 0 for t in m_by_blk["AltDefault"]))
            self.assertEqual([int(t["return_mode"]) for t in m_by_blk["AltOptIn"]], [1, 1, 1, 0])

    def test_tk_builder_hides_unpredictable_pseudo_and_applies_stationkeep_to_randomized_only(self):
        self.assertNotIn("unpredictable_pseudo", builder.ORDER_LABELS)
        self.assertEqual(builder.normalize_order_mode("unpredictable_pseudo"), "unpredictable_random")

        import tkinter as tk
        try:
            root = tk.Tk()
        except tk.TclError:
            self.skipTest("Tk display unavailable in headless environment")
        root.withdraw()
        try:
            app = builder.ExperimentBuilderApp(root)
            legacy_cfg = protocol.preset_predictability_2x2(seed=3)
            legacy_cfg["blocks"][2]["order_mode"] = "unpredictable_pseudo"
            app._apply_config(legacy_cfg)
            self.assertEqual(app.blocks[2]["order_mode"], "unpredictable_random")

            # Toggle protocol-level Stationkeep in Tk Setup -> only randomized blocks switch to stationkeep
            app.var_return_mode.set("return_stationkeep")
            app._on_return_mode_radio()
            self.assertEqual(app.blocks[0]["return_mode"], "return_always")
            self.assertEqual(app.blocks[1]["return_mode"], "return_always")
            self.assertEqual(app.blocks[2]["return_mode"], "return_stationkeep")
            self.assertEqual(app.blocks[3]["return_mode"], "return_stationkeep")
            self.assertIsNotNone(app.current_spec)
        finally:
            root.destroy()

    def test_builder_auto_closes_when_client_disconnects_and_window_flags(self):
        import asyncio
        import threading
        import time
        from unittest import mock
        from tornado.websocket import websocket_connect
        from uofc_hexa.expt import dashboard

        # 1. Verify open_dashboard_window passes --start-maximized / --start-fullscreen & isolated profile
        launched_cmds: list[list[str]] = []

        def _fake_popen(cmd, **_kw):
            launched_cmds.append(list(cmd))
            return mock.MagicMock()

        with (
            mock.patch.object(dashboard, "_find_app_browser", return_value="/usr/bin/msedge"),
            mock.patch.object(dashboard.subprocess, "Popen", side_effect=_fake_popen),
        ):
            dashboard.open_dashboard_window("http://127.0.0.1:7070/", maximized=True, profile_name="hexapod_expt_app")
            dashboard.open_dashboard_window("http://127.0.0.1:7070/", fullscreen=True, profile_name="hexapod_expt_app")

        self.assertIn("--start-maximized", launched_cmds[0])
        self.assertIn("--no-first-run", launched_cmds[0])
        self.assertTrue(any(a.startswith("--user-data-dir=") and "hexapod_expt_app" in a for a in launched_cmds[0]))
        self.assertIn("--start-fullscreen", launched_cmds[1])

        # 2. Verify run_web_builder exits cleanly once /ws/alive disconnects past grace window
        opened_url: list[str] = []
        done = threading.Event()

        def _fake_open(url, **_kw):
            opened_url.append(url)
            return {"mode": "app", "proc": None, "exe": None}

        def _runner():
            with mock.patch.object(dashboard, "open_dashboard_window", side_effect=_fake_open):
                web_builder.run_web_builder(
                    port=7125,
                    open_browser=True,
                    preset_name="predictability_2x2",
                    disconnect_grace_s=0.25,
                )
            done.set()

        t = threading.Thread(target=_runner, daemon=True)
        t.start()

        deadline = time.monotonic() + 5.0
        while not opened_url and time.monotonic() < deadline:
            time.sleep(0.05)
        self.assertTrue(opened_url, "Builder server did not start")

        ws_url = opened_url[0].replace("http://", "ws://").rstrip("/") + "/ws/alive"

        async def _connect_and_close():
            ws = await websocket_connect(ws_url)
            await asyncio.sleep(0.1)
            ws.close()

        asyncio.run(_connect_and_close())
        self.assertTrue(done.wait(timeout=3.0), "run_web_builder did not exit after browser window closed")


if __name__ == "__main__":
    unittest.main()
