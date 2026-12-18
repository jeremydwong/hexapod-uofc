"""Unit tests for persistent experiment GUI state and Accelerometer Scope (g) backend."""
from __future__ import annotations

import asyncio
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

import numpy as np
from tornado.httputil import HTTPServerRequest

from uofc_hexa.expt import command, dashboard, gui_state, packet, protocol, run_expt
from uofc_hexa.expt.fsm import S_IDLE


class _MockConnection:
    """Minimal Tornado HTTPConnection stub for in-process GET dispatch (zero sockets)."""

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


def _dispatch_get(app, path: str) -> tuple[int, dict[str, str], bytes]:
    async def _run():
        conn = _MockConnection()
        req = HTTPServerRequest(
            method="GET",
            uri=path,
            version="HTTP/1.1",
            host="127.0.0.1:7070",
            connection=conn,
            body=b"",
        )
        delegate = app.find_handler(req)
        res = delegate.execute()
        if res is not None:
            await res
        await asyncio.wait_for(conn.done.wait(), timeout=2.0)
        return conn.status_code, conn.headers, bytes(conn.body)

    return asyncio.run(_run())


def _make_rx_with_accel(
    t_arr: np.ndarray,
    ai13: np.ndarray,
    ai14: np.ndarray,
    ai15: np.ndarray,
) -> SimpleNamespace:
    col = {f: i for i, f in enumerate(packet.FIELDS)}
    n = len(t_arr)
    arr = np.zeros((n, len(packet.FIELDS)), dtype="<f8")
    arr[:, col["magic"]] = packet.MAGIC
    arr[:, col["version"]] = packet.VERSION
    arr[:, col["t"]] = t_arr
    arr[:, col["state"]] = float(S_IDLE)
    arr[:, col["ai13"]] = ai13
    arr[:, col["ai14"]] = ai14
    arr[:, col["ai15"]] = ai15
    last = packet.State(*[float(arr[-1, i]) for i in range(len(packet.FIELDS))])
    return SimpleNamespace(
        last=last,
        rate=1000.0,
        lost=0,
        bad=0,
        snapshot=lambda n_last=None: arr[-int(n_last):].copy() if n_last else arr.copy(),
    )


class TestGuiStatePersistence(unittest.TestCase):
    def test_defaults_and_path(self):
        self.assertAlmostEqual(gui_state.ADXL354_DEFAULT_V_PER_G, 0.400, places=6)
        p = gui_state.default_gui_state_path(create=False)
        self.assertEqual(p.name, "expt_gui_state.json")
        self.assertEqual(p.parent, protocol.default_protocol_dir(create=False))

        with tempfile.TemporaryDirectory() as td:
            missing = Path(td) / "nonexistent.json"
            loaded = gui_state.load_gui_state(missing)
            self.assertEqual(loaded, gui_state.DEFAULT_GUI_STATE)
            # Returned dict must be a fresh deep copy
            loaded["options"]["wake_motion"] = False
            self.assertTrue(gui_state.DEFAULT_GUI_STATE["options"]["wake_motion"])

    def test_save_deep_merge_and_atomic_write(self):
        with tempfile.TemporaryDirectory() as td:
            state_path = Path(td) / "nested" / "expt_gui_state.json"
            s1 = gui_state.save_gui_state(
                {
                    "protocol_path": "/tmp/my_proto.json",
                    "options": {"wake_motion": False, "start_delay_s": 2.5},
                    "scope": {"open": True, "channels": ["sg:ai13", "sg:ai14", "", ""]},
                },
                state_path,
            )
            self.assertTrue(state_path.is_file())
            self.assertFalse(state_path.with_name(f"{state_path.name}.tmp").exists())
            self.assertEqual(s1["protocol_path"], "/tmp/my_proto.json")
            self.assertFalse(s1["options"]["wake_motion"])
            self.assertEqual(s1["options"]["start_delay_s"], 2.5)
            # Untouched keys keep defaults
            self.assertTrue(s1["options"]["hold_delsys_on_pause"])
            self.assertEqual(s1["scope"]["colors"], gui_state.DEFAULT_GUI_STATE["scope"]["colors"])
            self.assertFalse(s1["accel_scope"]["open"])

            # Second partial patch preserves prior fields
            s2 = gui_state.save_gui_state(
                {
                    "accel_scope": {"open": True, "ylim_mode": "-1.0,1.0", "ymin": -1.0, "ymax": 1.0},
                    "options": {"compensate_forces": False},
                },
                state_path,
            )
            self.assertEqual(s2["protocol_path"], "/tmp/my_proto.json")
            self.assertFalse(s2["options"]["wake_motion"])
            self.assertFalse(s2["options"]["compensate_forces"])
            self.assertTrue(s2["scope"]["open"])
            self.assertEqual(s2["scope"]["channels"], ["sg:ai13", "sg:ai14", "", ""])
            self.assertTrue(s2["accel_scope"]["open"])
            self.assertEqual(s2["accel_scope"]["ymin"], -1.0)
            self.assertEqual(s2["accel_scope"]["colors"], gui_state.DEFAULT_GUI_STATE["accel_scope"]["colors"])

            reloaded = gui_state.load_gui_state(state_path)
            self.assertEqual(reloaded, s2)

    def test_corrupt_json_and_malformed_sections_fallback(self):
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "corrupt.json"
            p.write_text("{not valid json", encoding="utf-8")
            self.assertEqual(gui_state.load_gui_state(p), gui_state.DEFAULT_GUI_STATE)

            p.write_text("[1, 2, 3]", encoding="utf-8")
            self.assertEqual(gui_state.load_gui_state(p), gui_state.DEFAULT_GUI_STATE)

            # Malformed section type should fall back to default dict for that section
            p.write_text(json.dumps({"scope": "bad", "options": {"wake_motion": False}}), encoding="utf-8")
            loaded = gui_state.load_gui_state(p)
            self.assertEqual(loaded["scope"], gui_state.DEFAULT_GUI_STATE["scope"])
            self.assertFalse(loaded["options"]["wake_motion"])

            # Non-finite floats sanitized cleanly
            saved = gui_state.save_gui_state({"accel_scope": {"ymin": float("nan")}}, p)
            self.assertIsNone(saved["accel_scope"]["ymin"])


class TestAccelScopeFrame(unittest.TestCase):
    def test_calibrated_3x3_exact_g(self):
        t = np.linspace(0.0, 2.0, 500)
        # Baseline at [0.9, 0.9, 1.3] V; known delta voltages -> exact known g via 3x3 S
        base = [0.9, 0.9, 1.3]
        d_sway_v = 0.20 * np.sin(2.0 * np.pi * t)      # peak +/- 0.20 V
        d_surge_v = -0.10 * np.ones_like(t)            # constant -0.10 V
        d_heave_v = 0.40 * np.cos(2.0 * np.pi * t)     # peak +/- 0.40 V
        rx = _make_rx_with_accel(t, base[0] + d_sway_v, base[1] + d_surge_v, base[2] + d_heave_v)

        g0 = 9.80665
        # S_ms2_per_v maps [ai13, ai14, ai15] -> [a_sway, a_surge, a_heave] in m/s^2
        # Suppose sensitivity is 0.40 V/g on X, 0.50 V/g on Y, -0.40 V/g on Z (with swapped/inverted sign)
        S = np.array([
            [g0 / 0.40, 0.0, 0.0],
            [0.0, g0 / 0.50, 0.0],
            [0.0, 0.0, -g0 / 0.40],
        ])
        cal_obj = {"S_ms2_per_v": S.tolist()}

        frame = dashboard.build_accel_scope_frame(
            rx,
            window_s=2.0,
            max_points=200,
            cal_obj=cal_obj,
            aux_baseline_v=base,
        )
        self.assertIsNotNone(frame)
        self.assertEqual(frame["cal_mode"], "calibrated")
        self.assertEqual(frame["scale_note"], "Calibrated 3×3 S (g)")
        self.assertLessEqual(len(frame["t"]), 200)
        self.assertEqual(frame["t"][-1], 0.0)

        traces = frame["traces"]
        self.assertEqual([(tr["id"], tr["label"], tr["unit"]) for tr in traces], [
            ("sway_g", "Sway", "g"),
            ("surge_g", "Surge", "g"),
            ("heave_g", "Heave", "g"),
        ])
        # Sway: peak 0.20 / 0.40 = 0.50 g; Surge: constant -0.10 / 0.50 = -0.20 g; Heave at t=2.0: -0.40 / 0.40 = -1.00 g
        self.assertAlmostEqual(traces[0]["max"], 0.5, delta=0.01)
        self.assertAlmostEqual(traces[0]["min"], -0.5, delta=0.01)
        self.assertAlmostEqual(traces[1]["last"], -0.2, places=4)
        self.assertAlmostEqual(traces[1]["min"], -0.2, places=4)
        self.assertAlmostEqual(traces[1]["max"], -0.2, places=4)
        self.assertAlmostEqual(traces[2]["last"], -1.0, places=4)

        # Strict JSON encodable
        json.dumps(frame, allow_nan=False)

    def test_calibrated_2x3_plus_ai15_fallback(self):
        t = np.linspace(0.0, 1.0, 100)
        base = [0.9, 0.9, 1.3]
        rx = _make_rx_with_accel(
            t,
            np.full_like(t, base[0] + 0.40),
            np.full_like(t, base[1] - 0.20),
            np.full_like(t, base[2] + 0.20),
        )
        g0 = 9.80665
        S2 = np.array([
            [g0 / 0.40, 0.0, 0.0],
            [0.0, g0 / 0.40, 0.0],
        ])
        frame = dashboard.build_accel_scope_frame(
            rx,
            window_s=2.0,
            max_points=100,
            cal_obj={"S_ms2_per_v": S2.tolist()},
            aux_baseline_v=base,
        )
        self.assertIsNotNone(frame)
        self.assertEqual(frame["cal_mode"], "calibrated_2d")
        self.assertEqual(frame["scale_note"], "Calibrated 2×3 S + AI15 0.40 V/g")
        self.assertEqual([tr["id"] for tr in frame["traces"]], ["sway_g", "surge_g", "ai15_g"])
        self.assertAlmostEqual(frame["traces"][0]["last"], 1.0, places=4)
        self.assertAlmostEqual(frame["traces"][1]["last"], -0.5, places=4)
        self.assertAlmostEqual(frame["traces"][2]["last"], 0.5, places=4)

    def test_uncalibrated_adxl354_fallback_and_median_baseline(self):
        t = np.linspace(0.0, 5.0, 501)
        # Resting DC offsets (0.90 V, 0.92 V, 1.30 V) with a short pulse at the end of +0.40 V on AI13, -0.20 V on AI14
        ai13 = np.full_like(t, 0.90)
        ai14 = np.full_like(t, 0.92)
        ai15 = np.full_like(t, 1.30)
        ai13[-20:] = 1.30  # +0.40 V -> +1.00 g
        ai14[-20:] = 0.72  # -0.20 V -> -0.50 g
        rx = _make_rx_with_accel(t, ai13, ai14, ai15)

        frame = dashboard.build_accel_scope_frame(rx, window_s=5.0, max_points=300, cal_obj=None, aux_baseline_v=None)
        self.assertIsNotNone(frame)
        self.assertEqual(frame["cal_mode"], "uncalibrated")
        self.assertEqual(frame["scale_note"], "Uncalibrated 0.40 V/g (ADXL354 ±2g)")
        self.assertEqual([(tr["id"], tr["label"]) for tr in frame["traces"]], [
            ("ai13_g", "AI 13 (X)"),
            ("ai14_g", "AI 14 (Y)"),
            ("ai15_g", "AI 15 (Z)"),
        ])
        self.assertAlmostEqual(frame["traces"][0]["last"], 1.0, places=4)
        self.assertAlmostEqual(frame["traces"][1]["last"], -0.5, places=4)
        self.assertAlmostEqual(frame["traces"][2]["last"], 0.0, places=4)

    def test_build_payload_zero_overhead_when_closed(self):
        t = np.linspace(0.0, 1.0, 100)
        rx = _make_rx_with_accel(t, np.full_like(t, 0.9), np.full_like(t, 0.9), np.full_like(t, 1.3))

        p_closed = dashboard.build_payload(rx, include_history=True, accel_scope_open=False)
        self.assertIsNone(p_closed["accel_scope"])

        p_no_hist = dashboard.build_payload(rx, include_history=False, accel_scope_open=True)
        self.assertIsNone(p_no_hist["accel_scope"])

        p_open = dashboard.build_payload(rx, include_history=True, accel_scope_open=True)
        self.assertIsNotNone(p_open["accel_scope"])
        self.assertEqual(p_open["accel_scope"]["cal_mode"], "uncalibrated")
        self.assertEqual(len(p_open["accel_scope"]["traces"]), 3)


class TestDashboardServerGuiStateAndWS(unittest.TestCase):
    def test_geometry_initial_scope_restore_and_ws_commands(self):
        t = np.linspace(0.0, 1.0, 100)
        rx = _make_rx_with_accel(t, np.full_like(t, 0.9), np.full_like(t, 0.9), np.full_like(t, 1.3))
        saved_patches: list[dict] = []

        init_gs = {
            "scope": {
                "open": True,
                "channels": ["sg:ao1", "sg:ai13", "", ""],
                "ylim_mode": "-1.0,1.0",
                "ymin": -1.0,
                "ymax": 1.0,
            },
            "accel_scope": {
                "open": True,
                "ylim_mode": "-0.25,0.25",
                "ymin": -0.25,
                "ymax": 0.25,
            },
        }
        srv = dashboard.DashboardServer(
            rx,
            gui_state=init_gs,
            on_gui_state_save=saved_patches.append,
            open_window=False,
            bind=False,
        )
        # Scope channels and accel_scope_open initialized from gui_state
        self.assertEqual(srv._scope_channels, ["sg:ao1", "sg:ai13"])
        self.assertTrue(srv._accel_scope_open)

        # GET /api/geometry exposes gui_state
        code, _hdrs, body = _dispatch_get(srv.make_app(), "/api/geometry")
        self.assertEqual(code, 200)
        geom = json.loads(body.decode("utf-8"))
        self.assertIn("gui_state", geom)
        self.assertTrue(geom["gui_state"]["accel_scope"]["open"])
        self.assertEqual(geom["gui_state"]["scope"]["channels"], ["sg:ao1", "sg:ai13", "", ""])
        self.assertEqual(geom["gui_state"]["accel_scope"]["ymin"], -0.25)

        # Payload includes accel_scope when open
        p1 = srv.build_current_payload(include_history=True)
        self.assertIsNotNone(p1["accel_scope"])
        self.assertIsNotNone(p1["scope"])

        # Mock client + loop to verify accel_scope_toggle triggers immediate frame push
        scheduled: list[tuple] = []

        class _DummyClient:
            def write_message(self, _m):
                return None

        fake_client = _DummyClient()
        srv.clients.add(fake_client)
        srv.loop = SimpleNamespace(add_callback=lambda fn, *a: scheduled.append((fn, a)))

        self.assertTrue(srv.handle_message({"cmd": "accel_scope_toggle", "open": False}))
        self.assertFalse(srv._accel_scope_open)
        self.assertEqual(len(scheduled), 1)
        pushed_payload = json.loads(scheduled[0][1][0])
        self.assertIsNone(pushed_payload["accel_scope"])

        self.assertTrue(srv.handle_message({"cmd": "accel_scope_toggle", "open": True}))
        self.assertTrue(srv._accel_scope_open)
        self.assertEqual(len(scheduled), 2)
        pushed_payload_open = json.loads(scheduled[1][1][0])
        self.assertIsNotNone(pushed_payload_open["accel_scope"])

        # save_gui_state merges patch into server geometry & invokes callback
        patch = {"accel_scope": {"colors": ["#111111", "#222222", "#333333"], "ymin": -2.0, "ymax": 2.0}}
        self.assertTrue(srv.handle_message({"cmd": "save_gui_state", "patch": patch}))
        self.assertEqual(saved_patches, [patch])
        geom2 = srv.geometry()
        self.assertEqual(geom2["gui_state"]["accel_scope"]["colors"], ["#111111", "#222222", "#333333"])
        self.assertEqual(geom2["gui_state"]["accel_scope"]["ymin"], -2.0)

        # Invalid patch rejected cleanly
        self.assertFalse(srv.handle_message({"cmd": "save_gui_state", "patch": "not_a_dict"}))
        self.assertEqual(len(saved_patches), 1)

        # When scope.open is False on init, _scope_channels starts empty (zero overhead)
        srv_closed = dashboard.DashboardServer(
            rx,
            gui_state={"scope": {"open": False, "channels": ["sg:ao1", "sg:ao2", "", ""]}},
            open_window=False,
            bind=False,
        )
        self.assertEqual(srv_closed._scope_channels, [])
        self.assertFalse(srv_closed._accel_scope_open)


class TestRunExptGuiStateRestoreAndPersist(unittest.TestCase):
    def test_parse_args_backward_compatibility_and_explicit_tracking(self):
        args_default = run_expt.parse_args([])
        self.assertEqual(args_default.protocol, "experiments/demo_surge.json")
        self.assertTrue(args_default.wake_motion)
        self.assertEqual(args_default.start_delay, 5.0)
        self.assertFalse(args_default.pause_between_blocks)
        self.assertTrue(args_default.hold_delsys_on_pause)
        self.assertIsNone(args_default.audio_cues)
        self.assertIsNone(args_default.grade_feedback)
        self.assertEqual(args_default._explicit_flags, set())

        args_explicit = run_expt.parse_args([
            "--protocol", "custom.json",
            "--no-wake-motion",
            "--start-delay", "0",
            "--pause-between-blocks",
            "--no-hold-delsys-on-pause",
            "--no-audio-cues",
            "--grade-feedback",
        ])
        self.assertEqual(args_explicit.protocol, "custom.json")
        self.assertFalse(args_explicit.wake_motion)
        self.assertEqual(args_explicit.start_delay, 0.0)
        self.assertTrue(args_explicit.pause_between_blocks)
        self.assertFalse(args_explicit.hold_delsys_on_pause)
        self.assertFalse(args_explicit.audio_cues)
        self.assertTrue(args_explicit.grade_feedback)
        self.assertEqual(
            args_explicit._explicit_flags,
            {
                "protocol", "wake_motion", "start_delay", "pause_between_blocks",
                "hold_delsys_on_pause", "audio_cues", "grade_feedback",
            },
        )

    def test_restore_saved_state_vs_cli_overrides_and_non_interactive_skip(self):
        with tempfile.TemporaryDirectory() as td:
            saved_proto = Path(td) / "saved_proto.json"
            saved_proto.write_text(json.dumps({
                "name": "saved_proto",
                "defaults": {"random_s": 0.5, "peak_speed_mm_s": 150, "thresh_seconds_cop_stable": 1.0,
                             "cop_radius_mm": 30, "cop_sd_mm": 10, "max_wait_s": 3.0},
                "trials": [{"axis": "surge", "distance_mm": 40}],
            }), encoding="utf-8")
            state_file = Path(td) / "expt_gui_state.json"
            gui_state.save_gui_state({
                "protocol_path": str(saved_proto),
                "options": {
                    "start_delay_s": 2.0,
                    "wake_motion": False,
                    "pause_between_blocks": True,
                    "hold_delsys_on_pause": False,
                    "audio_cues": True,
                    "grade_feedback": False,
                    "compensate_forces": False,
                },
            }, state_file)

            # 1. Interactive launch without CLI overrides restores everything
            args1 = run_expt.parse_args(["--gui-state-file", str(state_file)])
            loaded_gs, enabled = run_expt.apply_gui_state_defaults(args1)
            self.assertTrue(enabled)
            self.assertEqual(loaded_gs["protocol_path"], str(saved_proto))
            self.assertEqual(args1.protocol, str(saved_proto))
            self.assertEqual(args1.start_delay, 2.0)
            self.assertFalse(args1.wake_motion)
            self.assertTrue(args1.pause_between_blocks)
            self.assertFalse(args1.hold_delsys_on_pause)
            self.assertTrue(args1.audio_cues)
            self.assertFalse(args1.grade_feedback)
            self.assertFalse(args1.compensate_forces)

            # 2. Explicit CLI flags win over saved state; omitted flags still restore
            args2 = run_expt.parse_args([
                "--gui-state-file", str(state_file),
                "--protocol", "experiments/demo_surge.json",
                "--wake-motion",
                "--start-delay", "7.5",
                "--no-pause-between-blocks",
                "--hold-delsys-on-pause",
            ])
            _, enabled2 = run_expt.apply_gui_state_defaults(args2)
            self.assertTrue(enabled2)
            self.assertEqual(args2.protocol, "experiments/demo_surge.json")
            self.assertTrue(args2.wake_motion)
            self.assertEqual(args2.start_delay, 7.5)
            self.assertFalse(args2.pause_between_blocks)
            self.assertTrue(args2.hold_delsys_on_pause)
            # Unspecified flags still restored from saved state
            self.assertTrue(args2.audio_cues)
            self.assertFalse(args2.grade_feedback)
            self.assertFalse(args2.compensate_forces)

            # 3. --no-gui-state, --no-plot, --headless, --auto-start skip restoration
            for extra in (["--no-gui-state"], ["--no-plot"], ["--headless", "out.svg"], ["--auto-start"]):
                args_skip = run_expt.parse_args(["--gui-state-file", str(state_file), *extra])
                _, enabled_skip = run_expt.apply_gui_state_defaults(args_skip)
                self.assertFalse(enabled_skip)
                self.assertEqual(args_skip.protocol, "experiments/demo_surge.json")
                self.assertTrue(args_skip.wake_motion)
                self.assertEqual(args_skip.start_delay, 5.0)
                self.assertTrue(args_skip.compensate_forces)

            # 4. Deleted saved protocol falls back cleanly to default
            saved_proto.unlink()
            args_missing = run_expt.parse_args(["--gui-state-file", str(state_file)])
            run_expt.apply_gui_state_defaults(args_missing)
            self.assertEqual(args_missing.protocol, "experiments/demo_surge.json")

    def test_session_persists_protocol_reload_and_options_but_skips_cal_accel(self):
        with tempfile.TemporaryDirectory() as td:
            state_file = Path(td) / "expt_gui_state.json"
            p1 = Path(td) / "proto_one.json"
            p2 = Path(td) / "proto_two.json"
            base_defaults = {
                "random_s": 0.5, "peak_speed_mm_s": 150, "thresh_seconds_cop_stable": 1.0,
                "cop_radius_mm": 30, "cop_sd_mm": 10, "max_wait_s": 3.0,
            }
            p1.write_text(json.dumps({"name": "proto_one", "defaults": base_defaults,
                                      "trials": [{"axis": "surge", "distance_mm": 40}]}), encoding="utf-8")
            p2.write_text(json.dumps({"name": "proto_two", "defaults": base_defaults,
                                      "trials": [{"axis": "sway", "distance_mm": 30}]}), encoding="utf-8")

            _, trials1, spec1 = protocol.load_full(p1)
            vals = {f: 0.0 for f in packet.FIELDS}
            vals.update({
                "magic": packet.MAGIC, "version": packet.VERSION, "t": 1.0, "state": float(S_IDLE),
                "n_trials": 1.0, "n_loaded": 1.0, "table_sum": command.table_sum(trials1), "host_ok": 1.0,
            })
            st = packet.State(*[vals[f] for f in packet.FIELDS])
            rx = SimpleNamespace(last=st, bad=0, snapshot=lambda _n=None: None)
            cmd = SimpleNamespace(start_flag=False, start_code=0)

            session = run_expt.Session(
                rx,
                cmd,
                trials1,
                auto_start=False,
                exit_when_done=False,
                protocol_name="proto_one",
                protocol_path=p1,
                protocol_spec=spec1,
                on_gui_state_save=lambda patch: gui_state.save_gui_state(patch, state_file),
                no_audio=True,
            )

            # Normal reload persists protocol_path
            ok, _ = session.reload_protocol(p2)
            self.assertTrue(ok)
            saved = gui_state.load_gui_state(state_file)
            self.assertEqual(saved["protocol_path"], str(p2.resolve()))

            # Temporary Cal Accel sweep must NOT overwrite persisted protocol_path
            cal_proto = protocol.builtin_protocol_dir() / "accel_cal_sweep.json"
            ok_cal, _ = session.reload_protocol(cal_proto)
            self.assertTrue(ok_cal)
            saved_after_cal = gui_state.load_gui_state(state_file)
            self.assertEqual(saved_after_cal["protocol_path"], str(p2.resolve()))

            # set_options persists updated options
            session.set_options({
                "wake_motion": False,
                "start_delay_s": 3.0,
                "pause_between_blocks": True,
                "hold_delsys_on_pause": False,
                "audio_cues": True,
                "grade_feedback": True,
                "compensate_forces": False,
            })
            saved_opts = gui_state.load_gui_state(state_file)["options"]
            self.assertFalse(saved_opts["wake_motion"])
            self.assertEqual(saved_opts["start_delay_s"], 3.0)
            self.assertTrue(saved_opts["pause_between_blocks"])
            self.assertFalse(saved_opts["hold_delsys_on_pause"])
            self.assertTrue(saved_opts["audio_cues"])
            self.assertTrue(saved_opts["grade_feedback"])
            self.assertFalse(saved_opts["compensate_forces"])

    def test_cop_person_guard_stops_on_step_off_and_allows_unloaded_test(self):
        import types
        from uofc_hexa.expt import command as cmd_mod
        from uofc_hexa.expt.fsm import S_IDLE, S_PRE_COP

        trials = protocol.validate_spec({
            "name": "guard_demo",
            "defaults": dict(protocol.DEFAULT_DEFAULTS),
            "trials": [{"axis": "surge", "distance_mm": 50, "random_s": 0.5}],
        })[1]
        exp_sum = cmd_mod.table_sum(trials, [0.0, 0.0, 0.0])

        class _Pkt:
            def __init__(self, state, fz):
                self.state = state
                self.t = 10.0
                self.t_state = 0.5
                self.trial = 1
                self.n_trials = len(trials)
                self.n_loaded = len(trials)
                self.n_rejected = 0
                self.table_sum = exp_sum
                self.fz_total = fz
                self.ai3 = 0.0
                self.ai9 = 0.0
                self.ai13 = self.ai14 = self.ai15 = 0.0
                self.sp_sway = self.sp_surge = self.sp_heave = 0.0

        rx = types.SimpleNamespace(last=_Pkt(S_IDLE, 0.0), snapshot=lambda n: None)
        cmd_codes = []
        cmd = types.SimpleNamespace(
            start=0,
            set_start=lambda c: (cmd_codes.append(c), setattr(cmd, "start", c)),
            set_trials=lambda t, home=None: None,
            set_cop_center=lambda x, y: None,
        )
        cop_est = types.SimpleNamespace(active=False, result=None, center_mm=None, poll=lambda _rx: "")

        session = run_expt.Session(
            rx, cmd, trials, auto_start=False, exit_when_done=False,
            cop_est=cop_est, wake_motion=False, start_delay_s=0.0, no_audio=True,
        )

        # 1. Measure CoP with a person standing (~740 N) -> arms person guard
        cop_est.result = {"measured_utc": "2026-12-18T14:00:00Z", "fz_mean_N": 740.0, "cop_mean_mm": [0.0, 0.0]}
        session.poll()
        self.assertTrue(session._person_expected)
        self.assertAlmostEqual(session._person_fz_min_N, 740.0 * 0.35, places=1)

        # 2. Attempting to Start while plates are empty is blocked
        rx.last = _Pkt(S_IDLE, 5.0)
        session.start()
        self.assertFalse(session.started)
        self.assertIn("Start blocked", session.status)

        # 3. Step onto plates -> Start succeeds
        rx.last = _Pkt(S_IDLE, 740.0)
        session.start()
        self.assertTrue(session.started)
        self.assertEqual(cmd.start_code, 1)

        # 4. Mid-run step-off (Fz drops to 10 N for >= 0.25 s) -> automatically stops!
        rx.last = _Pkt(S_PRE_COP, 10.0)
        session.poll()
        self.assertEqual(cmd.start_code, 1)  # debounced (< 0.25 s)
        session._step_off_since -= 0.30
        session.poll()
        self.assertEqual(cmd.start_code, 0)
        self.assertTrue(session._stopped_mid_trial)
        self.assertIn("stepped off plates", session.status)

        # 5. Re-measuring CoP unloaded (2 N) switches to unloaded test mode -> empty-plate Start allowed
        cop_est.result = {"measured_utc": "2026-12-18T14:01:00Z", "fz_mean_N": 2.0, "cop_mean_mm": None}
        rx.last = _Pkt(S_IDLE, 2.0)
        session.poll()
        self.assertFalse(session._person_expected)
        session.start()
        self.assertEqual(cmd.start_code, 1)

        # 6. chart_ylims persists in gui_state
        with tempfile.TemporaryDirectory() as td:
            sf = Path(td) / "gui_state.json"
            gui_state.save_gui_state({"chart_ylims": {"fz": [-10.0, 900.0]}}, sf)
            loaded = gui_state.load_gui_state(sf)
            self.assertEqual(loaded["chart_ylims"]["fz"], [-10.0, 900.0])


if __name__ == "__main__":
    unittest.main()
