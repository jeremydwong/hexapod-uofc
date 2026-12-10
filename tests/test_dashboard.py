"""Unit & integration tests for the unified 2D + 3D + Controls web dashboard."""
from __future__ import annotations

import asyncio
import concurrent.futures
import errno
import json
import math
from pathlib import Path
import queue
import subprocess
import sys
import threading
from types import SimpleNamespace
import unittest
import urllib.error
import urllib.request

import numpy as np
from tornado.httputil import HTTPServerRequest

from uofc_hexa.expt import audio, command, dashboard, forces, live_view, packet, run_expt
from uofc_hexa.expt.fsm import S_DONE, S_IDLE, S_MOVETGT
from uofc_hexa.expt.shm_bus import ShmBus, ShmReceiverView
from uofc_hexa.hexapod import level_move as lm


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


def _dispatch_tornado_get(app, path: str) -> tuple[int, dict[str, str], bytes]:
    """Run a Tornado Application GET request completely in-process without opening sockets."""

    async def _run():
        conn = _MockConnection()
        req = HTTPServerRequest(
            method="GET",
            uri=path,
            version="HTTP/1.1",
            host="127.0.0.1:7070",
            connection=conn,
        )
        delegate = app.find_handler(req)
        res = delegate.execute()
        if res is not None:
            await res
        await asyncio.wait_for(conn.done.wait(), timeout=2.0)
        return conn.status_code, conn.headers, bytes(conn.body)

    return asyncio.run(_run())


def _populate_shm_1khz(bus: ShmBus, n_rows: int = 1500, *, state: float = 1.0) -> None:
    """Push n_rows synthetic 1 kHz loaded-plate packets into a ShmBus."""
    for i in range(n_rows):
        t = i * 0.001
        raw = packet.pack({
            "magic": packet.MAGIC,
            "version": packet.VERSION,
            "seq": float(i + 1),
            "t": t,
            "state": state,
            "trial": 2.0,
            "n_trials": 10.0,
            "n_loaded": 10.0,
            "n_rejected": 0.0,
            "host_ok": 1.0,
            "sp_sway": 15.0 * math.sin(2.0 * math.pi * 0.5 * t),
            "sp_surge": 40.0 * math.cos(2.0 * math.pi * 0.5 * t),
            "sp_heave": 0.0,
            "cop_sd": 3.2,
            "sd_thr": 5.0,
            "stable_s": 1.4,
            "stable_need": 3.0,
            "t_state": 0.75,
            "center_x": 1.5,
            "center_y": -2.0,
            "radius": 25.0,
            # Right plate: Fz = 360 N, Fx = 10 N, Fy = -5 N, small Mx/My
            "ai1": 10.0 / forces.GAINS[0],
            "ai2": -5.0 / forces.GAINS[1],
            "ai3": 360.0 / forces.GAINS[2],
            "ai4": 3.6 / forces.GAINS[3],
            "ai5": -3.6 / forces.GAINS[4],
            "ai6": 1.5 / forces.GAINS[5],
            # Left plate: Fz = 340 N
            "ai7": -8.0 / forces.GAINS[0],
            "ai8": 6.0 / forces.GAINS[1],
            "ai9": 340.0 / forces.GAINS[2],
            "ai10": -3.4 / forces.GAINS[3],
            "ai11": 3.4 / forces.GAINS[4],
            "ai12": -1.2 / forces.GAINS[5],
        })
        bus.push_ring_bytes(raw)
        bus.write_state(
            raw,
            host_mono_s=100.0 + t,
            received=i + 1,
            lost=0,
            bad=0,
            rate_hz=1000.0,
            max_gap_ms=1.1,
            seq_gaps=0,
            cmd_sent=10,
            io_alive=1,
        )


class TestDashboardPayload(unittest.TestCase):
    def test_build_payload_empty_stream(self):
        empty_rx = SimpleNamespace(last=None, rate=0.0, lost=0, bad=0, snapshot=lambda _n=None: None)
        payload = dashboard.build_payload(
            empty_rx,
            pose_src=None,
            status="waiting for Speedgoat",
            cop_baseline_mm=(3.5, -1.2),
            cop_measuring=False,
            running=False,
            can_start=False,
            include_history=True,
        )
        encoded = json.dumps(payload, allow_nan=False)
        decoded = json.loads(encoded)

        self.assertIsNone(decoded["history"])
        s = decoded["summary"]
        self.assertFalse(s["has_data"])
        self.assertEqual(s["status"], "waiting for Speedgoat")
        self.assertEqual(s["cop_baseline_mm"], [3.5, -1.2])
        self.assertIsNone(s["cop_now_mm"])
        self.assertEqual(s["plate_cops_mm"], [None, None])
        self.assertFalse(s["kneel_pressed"])
        self.assertIn("T", decoded["scene"])
        self.assertEqual(len(decoded["scene"]["T"]), 16)

    def test_build_payload_populated_1khz_decimation_and_forces(self):
        bus = ShmBus.create(window_s=10.0, ring_capacity=5000)
        try:
            _populate_shm_1khz(bus, n_rows=1500, state=float(S_MOVETGT))
            rx = ShmReceiverView(bus, 25000)
            pose_src = SimpleNamespace(
                pose=(np.array([12.5, -30.0, 2.0]), np.radians([0.2, -0.1, 0.05]), lm.STATE_REF_RUN_DONE)
            )

            payload = dashboard.build_payload(
                rx,
                pose_src,
                window_s=10.0,
                trail_s=0.5,
                status="running",
                cop_baseline_mm=(2.25, -4.75),
                cop_measuring=False,
                running=True,
                can_start=False,
                include_history=True,
            )
            encoded = json.dumps(payload, allow_nan=False)
            decoded = json.loads(encoded)

            s = decoded["summary"]
            self.assertTrue(s["has_data"])
            self.assertEqual(s["trial"], 2)
            self.assertEqual(s["n_trials"], 10)
            self.assertEqual(s["state"], int(S_MOVETGT))
            self.assertEqual(s["state_name"], "MOVETGT")
            self.assertAlmostEqual(s["fz_total_N"], 700.0, delta=1.0)
            self.assertIsNotNone(s["cop_now_mm"])
            self.assertIsNotNone(s["plate_cops_mm"][0])
            self.assertIsNotNone(s["plate_cops_mm"][1])
            self.assertEqual(s["cop_baseline_mm"], [2.2, -4.8])
            self.assertTrue(s["host_ok"])
            self.assertTrue(s["running"])
            self.assertFalse(s["can_start"])
            self.assertFalse(s["kneel_pressed"])

            h = decoded["history"]
            self.assertIsNotNone(h)
            self.assertLessEqual(len(h["t"]), dashboard.MAX_HISTORY_POINTS)
            self.assertGreater(len(h["t"]), 50)
            # Newest sample must be preserved at t == 0.0
            self.assertEqual(h["t"][-1], 0.0)
            self.assertAlmostEqual(h["fz_sum"][-1], 700.0, delta=1.0)
            self.assertLessEqual(len(h["cop_trail_x"]), dashboard.MAX_HISTORY_POINTS)
            self.assertEqual(len(h["cop_trail_x"]), len(h["cop_trail_y"]))

            # include_history=False omits history cleanly
            payload_no_hist = dashboard.build_payload(rx, pose_src, include_history=False)
            self.assertIsNone(payload_no_hist["history"])
        finally:
            bus.close()
            bus.unlink()

    def test_kneel_0xb2_detection(self):
        empty_rx = SimpleNamespace(last=None, rate=0.0, lost=0, bad=0, snapshot=lambda _n=None: None)
        kneel_pose = SimpleNamespace(pose=(np.zeros(3), np.zeros(3), lm.STATE_KNEEL_BUTTON))
        park_pose = SimpleNamespace(pose=(np.zeros(3), np.zeros(3), 0x52))

        p_kneel = dashboard.build_payload(empty_rx, kneel_pose)
        self.assertTrue(p_kneel["summary"]["kneel_pressed"])
        self.assertEqual(p_kneel["scene"]["state"], 0xB2)

        p_park = dashboard.build_payload(empty_rx, park_pose)
        self.assertFalse(p_park["summary"]["kneel_pressed"])
        self.assertEqual(p_park["scene"]["state"], 0x52)

    def test_nan_and_inf_sanitization_json_safety(self):
        # Construct a packet and snapshot containing NaN, +inf, -inf across fields
        nan = float("nan")
        inf = float("inf")
        vals = {f: 0.0 for f in packet.FIELDS}
        vals.update({
            "magic": packet.MAGIC,
            "version": packet.VERSION,
            "t": nan,
            "state": nan,
            "sp_sway": nan,
            "sp_surge": inf,
            "sp_heave": -inf,
            "cop_sd": nan,
            "sd_thr": inf,
            "stable_s": nan,
            "stable_need": -inf,
            "center_x": nan,
            "center_y": inf,
            "radius": nan,
            "ai1": nan,
            "ai3": 0.0,  # unloaded -> NaN CoP
            "ai9": nan,
        })
        st = packet.State(*[vals[f] for f in packet.FIELDS])
        row = np.array([[vals[f] for f in packet.FIELDS]], dtype="<f8")
        fake_rx = SimpleNamespace(last=st, rate=nan, lost=0, bad=1, snapshot=lambda _n=None: row)
        bad_pose = SimpleNamespace(pose=(np.array([nan, 0.0, 0.0]), np.array([0.0, inf, 0.0]), 0xB2))

        payload = dashboard.build_payload(
            fake_rx,
            bad_pose,
            cop_baseline_mm=(nan, inf),
            include_history=True,
        )
        encoded = json.dumps(payload, allow_nan=False)
        decoded = json.loads(encoded)
        self.assertIsNone(decoded["summary"]["cop_now_mm"])
        self.assertIsNone(decoded["summary"]["cop_baseline_mm"])
        self.assertTrue(decoded["summary"]["kneel_pressed"])
        self.assertEqual(decoded["scene"]["state"], 0xB2)
        self.assertIsNone(decoded["scene"]["pose"])
        self.assertIsNone(decoded["scene"]["sp"])
        self.assertIsNone(decoded["history"]["cop_x"][0])
        self.assertIsNone(decoded["history"]["sp_surge"][0])


class TestDashboardServerRoutesAndWS(unittest.TestCase):
    def test_tornado_http_routes_direct(self):
        empty_rx = SimpleNamespace(last=None, rate=0.0, lost=0, bad=0, snapshot=lambda _n=None: None)
        srv = dashboard.DashboardServer(
            empty_rx,
            controls_enabled=True,
            protocol_name="demo_surge",
            window_s=15.0,
            open_window=False,
            bind=False,
        )
        app = srv.make_app()

        # GET /
        code, headers, body = _dispatch_tornado_get(app, "/")
        self.assertEqual(code, 200)
        self.assertEqual(headers.get("cache-control"), "no-store")
        html = body.decode("utf-8")
        for marker in ("cv-cop", "scene3d-wrap", "kneel-banner", "btn-start", "/web/dashboard.js", "/web/three.min.js"):
            self.assertIn(marker, html)

        # GET /api/geometry
        code, headers, body = _dispatch_tornado_get(app, "/api/geometry")
        self.assertEqual(code, 200)
        geom = json.loads(body.decode("utf-8"))
        self.assertTrue(geom["controls_enabled"])
        self.assertEqual(geom["protocol_name"], "demo_surge")
        self.assertEqual(geom["window_s"], 15.0)
        self.assertEqual(geom["plate_side_mm"], 200.0)
        self.assertEqual(geom["plate_names"], ["right", "left"])
        self.assertIn("scene", geom)
        self.assertIn("force_ylim", geom)
        self.assertIn("state_colors", geom)

        # GET /favicon.ico -> serves hexapod.ico
        code, headers, body = _dispatch_tornado_get(app, "/favicon.ico")
        self.assertEqual(code, 200)
        self.assertEqual(headers.get("content-type"), "image/x-icon")
        self.assertTrue(body.startswith(b"\x00\x00\x01\x00"))

        # GET /web/*
        for asset in ("/web/dashboard.js", "/web/dashboard.css", "/web/three.min.js", "/web/OrbitControls.js"):
            code, headers, body = _dispatch_tornado_get(app, asset)
            self.assertEqual(code, 200, f"asset {asset} failed")
            self.assertGreater(len(body), 100, f"asset {asset} empty")
            self.assertEqual(headers.get("cache-control"), "no-store")

    def test_loopback_http_server_live(self):
        empty_rx = SimpleNamespace(last=None, rate=0.0, lost=0, bad=0, snapshot=lambda _n=None: None)
        try:
            srv = dashboard.DashboardServer(
                empty_rx,
                controls_enabled=False,
                protocol_name="LIVE",
                port=7090,
                open_window=False,
                bind=True,
            ).start()
        except OSError as exc:
            if exc.errno in (errno.EPERM, errno.EACCES):
                self.skipTest(f"Loopback bind blocked by sandbox ({exc})")
            raise

        try:
            self.assertTrue(srv.url.startswith("http://127.0.0.1:"))
            for path, expected_sub in (
                ("/", b"Hexapod"),
                ("/api/geometry", b"plate_centers_mm"),
                ("/web/dashboard.js", b"connectWS"),
                ("/web/dashboard.css", b"kneel-banner"),
                ("/web/three.min.js", b"THREE"),
            ):
                try:
                    with urllib.request.urlopen(srv.url.rstrip("/") + path, timeout=3.0) as resp:
                        self.assertEqual(resp.status, 200)
                        data = resp.read()
                        self.assertIn(expected_sub, data)
                except urllib.error.URLError as exc:
                    reason = exc.reason
                    if isinstance(reason, PermissionError) or getattr(reason, "errno", None) in (errno.EPERM, errno.EACCES):
                        self.skipTest(f"Loopback connect blocked by sandbox ({exc})")
                    raise
                except OSError as exc:
                    if getattr(exc, "errno", None) in (errno.EPERM, errno.EACCES):
                        self.skipTest(f"Loopback connect blocked by sandbox ({exc})")
                    raise
        finally:
            srv.close()

    def test_ws_command_routing_and_backpressure(self):
        received_cmds: list[str] = []
        empty_rx = SimpleNamespace(last=None, rate=0.0, lost=0, bad=0, snapshot=lambda _n=None: None)
        srv = dashboard.DashboardServer(
            empty_rx,
            history_every=2,
            on_command=received_cmds.append,
            open_window=False,
            bind=False,
        )

        # Commands
        self.assertTrue(srv.handle_command("measure_cop"))
        self.assertTrue(srv.handle_command("start"))
        self.assertTrue(srv.handle_command("stop"))
        self.assertFalse(srv.close_requested.is_set())
        self.assertTrue(srv.handle_command("close"))
        self.assertTrue(srv.close_requested.is_set())
        self.assertFalse(srv.handle_command("unknown_cmd"))
        self.assertFalse(srv.handle_command(None))
        self.assertEqual(received_cmds, ["measure_cop", "start", "stop", "close"])

        # Step + backpressure + guaranteed first history to new client
        srv.set_state(status="ready", running=False, can_start=True)
        first_msg = srv.step()
        first_data = json.loads(first_msg)
        self.assertEqual(first_data["summary"]["status"], "ready")
        self.assertTrue(first_data["summary"]["can_start"])

        class _FakeWSClient:
            def __init__(self, hold: bool = False):
                self.msgs: list[str] = []
                self.hold = hold
                self.futs: list[concurrent.futures.Future] = []

            def write_message(self, msg: str):
                self.msgs.append(msg)
                f: concurrent.futures.Future = concurrent.futures.Future()
                if not self.hold:
                    f.set_result(None)
                else:
                    self.futs.append(f)
                return f

        fast_client = _FakeWSClient(hold=False)
        slow_client = _FakeWSClient(hold=True)
        srv._on_client_open(fast_client)
        srv._on_client_open(slow_client)
        self.assertTrue(srv.client_ever_connected)
        self.assertEqual(srv.client_count, 2)
        # Opening immediately delivered cached _last_full_msg to both
        self.assertEqual(len(fast_client.msgs), 1)
        self.assertEqual(len(slow_client.msgs), 1)
        # Slow client is still pending -> next broadcast is skipped for slow, delivered to fast
        srv._broadcast('{"frame":2}', has_history=False)
        self.assertEqual(len(fast_client.msgs), 2)
        self.assertEqual(len(slow_client.msgs), 1)
        # Complete slow client's future -> now receives next frame
        slow_client.futs[0].set_result(None)
        srv._broadcast('{"frame":3}', has_history=False)
        self.assertEqual(len(slow_client.msgs), 2)
        srv._on_client_close(fast_client)
        srv._on_client_close(slow_client)
        self.assertEqual(srv.client_count, 0)


class TestRunExptAndLiveViewIntegration(unittest.TestCase):
    def test_cli_help_and_ui_arg_parsing(self):
        # run_expt parser defaults and flags
        args_default = run_expt.parse_args([])
        self.assertEqual(args_default.ui, "web")
        self.assertEqual(args_default.dashboard_port, 7070)
        self.assertEqual(args_default.window, 20.0)
        self.assertEqual(args_default.window_mode, "app")
        self.assertFalse(args_default.no_browser)

        args_mpl = run_expt.parse_args(["--ui", "matplotlib"])
        self.assertEqual(args_mpl.ui, "matplotlib")

        args_mpl_alias = run_expt.parse_args(["--matplotlib"])
        self.assertEqual(args_mpl_alias.ui, "matplotlib")

        args_custom = run_expt.parse_args([
            "--ui", "web", "--dashboard-port", "7088", "--no-browser", "--window", "15.5", "--window-mode", "pywebview"
        ])
        self.assertEqual(args_custom.dashboard_port, 7088)
        self.assertTrue(args_custom.no_browser)
        self.assertEqual(args_custom.window, 15.5)
        self.assertEqual(args_custom.window_mode, "pywebview")

        # Literal `--window pywebview` also supported cleanly without breaking float `--window`
        args_win_pyw = run_expt.parse_args(["--window", "pywebview"])
        self.assertEqual(args_win_pyw.window, 20.0)
        self.assertEqual(args_win_pyw.window_mode, "pywebview")

        # live_view parser defaults and flags
        lv_default = live_view.parse_args([])
        self.assertEqual(lv_default.ui, "web")
        self.assertEqual(lv_default.dashboard_port, 7070)
        self.assertEqual(lv_default.window, 20.0)
        self.assertEqual(lv_default.window_mode, "app")

        lv_mpl = live_view.parse_args(["--ui", "matplotlib", "--window", "30"])
        self.assertEqual(lv_mpl.ui, "matplotlib")
        self.assertEqual(lv_mpl.window, 30.0)

        lv_alias = live_view.parse_args(["--matplotlib", "--no-browser", "--dashboard-port", "7091"])
        self.assertEqual(lv_alias.ui, "matplotlib")
        self.assertTrue(lv_alias.no_browser)
        self.assertEqual(lv_alias.dashboard_port, 7091)

        # Subprocess --help sanity check for both entrypoints
        for mod in ("uofc_hexa.expt.run_expt", "uofc_hexa.expt.live_view"):
            res = subprocess.run([sys.executable, "-m", mod, "--help"], capture_output=True, text=True, timeout=15)
            self.assertEqual(res.returncode, 0, res.stderr)
            self.assertIn("--ui", res.stdout)
            self.assertIn("--dashboard-port", res.stdout)
            self.assertIn("--no-browser", res.stdout)

    def test_threadsafe_command_queue_dispatch_and_session_ui_state(self):
        trials = [{
            "axis": 1,
            "distance_mm": 40.0,
            "peak_speed_mm_s": 200.0,
            "random_s": 0.5,
            "thresh_seconds_cop_stable": 1.0,
            "cop_radius_mm": 30.0,
            "cop_sd_mm": 10.0,
            "max_wait_s": 5.0,
        }]
        expected_sum = command.table_sum(trials)
        vals = {f: 0.0 for f in packet.FIELDS}
        vals.update({
            "magic": packet.MAGIC,
            "version": packet.VERSION,
            "t": 1.0,
            "state": float(S_IDLE),
            "n_trials": 1.0,
            "n_loaded": 1.0,
            "n_rejected": 0.0,
            "table_sum": expected_sum,
            "host_ok": 1.0,
            "ai3": 0.35,
            "ai9": 0.35,
        })
        st = packet.State(*[vals[f] for f in packet.FIELDS])
        rx = SimpleNamespace(
            last=st,
            bad=0,
            sock=SimpleNamespace(getsockname=lambda: ("0.0.0.0", 25000)),
            snapshot=lambda _n=None: np.array([[vals[f] for f in packet.FIELDS]], dtype="<f8"),
        )
        cmd = SimpleNamespace(start_flag=False)
        cop_est = audio.CoPBaselineEstimator(countdown_s=1, measure_s=1.0, audio=False)
        session = run_expt.Session(rx, cmd, trials, auto_start=False, exit_when_done=False, cop_est=cop_est)

        session.poll()
        ui0 = session.ui_state()
        self.assertTrue(ui0["can_start"])
        self.assertFalse(ui0["running"])
        self.assertFalse(ui0["cop_measuring"])

        cmd_q: queue.SimpleQueue[str] = queue.SimpleQueue()

        # Enqueue from a worker thread (simulating Tornado IOLoop WebSocket on_message)
        def push_from_thread(name: str):
            t = threading.Thread(target=cmd_q.put, args=(name,))
            t.start()
            t.join()

        # 1. measure_cop
        push_from_thread("measure_cop")
        self.assertFalse(run_expt.drain_commands(cmd_q, session))
        self.assertTrue(cop_est.active)
        ui_cop = session.ui_state()
        self.assertTrue(ui_cop["cop_measuring"])
        self.assertFalse(ui_cop["can_start"])

        # 2. stop cancels CoP measurement
        push_from_thread("stop")
        self.assertFalse(run_expt.drain_commands(cmd_q, session))
        self.assertFalse(cop_est.active)
        self.assertTrue(session.ui_state()["can_start"])

        # 3. start sets start_flag
        push_from_thread("start")
        self.assertFalse(run_expt.drain_commands(cmd_q, session))
        self.assertTrue(cmd.start_flag)
        self.assertTrue(session.started)
        ui_run = session.ui_state()
        self.assertTrue(ui_run["running"])
        self.assertFalse(ui_run["can_start"])

        # 4. stop clears start_flag
        push_from_thread("stop")
        self.assertFalse(run_expt.drain_commands(cmd_q, session))
        self.assertFalse(cmd.start_flag)

        # 5. close returns True from drain_commands
        push_from_thread("close")
        self.assertTrue(run_expt.drain_commands(cmd_q, session))

    def test_scope_registry_and_dashboard_api_endpoints(self):
        from uofc_hexa.expt import scope as scope_mod

        # 1. Circular buffer wraparound & monotonic pointer
        reg = scope_mod.ScopeRegistry(default_capacity=32)
        reg.register("my_metric", unit="N", label="Inertial Correction")
        for i in range(60):
            reg.push("my_metric", i * 0.05, float(i) * 0.5)
        buf = reg.get("my_metric")
        self.assertIsNotNone(buf)
        self.assertEqual(buf.written, 60)
        self.assertEqual(buf.count, 32)
        t_arr, v_arr = buf.snapshot()
        self.assertEqual(len(t_arr), 32)
        self.assertAlmostEqual(float(v_arr[0]), 28 * 0.5, places=6)
        self.assertAlmostEqual(float(v_arr[-1]), 59 * 0.5, places=6)

        # 2. Zero-overhead None when no channels selected; slices only requested channels when active
        rx = dashboard._SyntheticReceiver(window_s=10.0)
        rx.advance()
        self.assertIsNone(reg.build_frame(rx, []))
        frame = reg.build_frame(rx, ["sg:ao1", "sg:ai13", "py:my_metric"], window_s=10.0)
        self.assertIsNotNone(frame)
        self.assertEqual([tr["id"] for tr in frame["traces"]], ["sg:ao1", "sg:ai13", "py:my_metric"])
        self.assertGreater(len(frame["traces"][2]["v"]), 5)

        # 3. DashboardServer routes (/api/protocols, /api/scope) & WS message routing
        loaded_paths: list[str] = []
        meta_updates: list[dict] = []
        srv = dashboard.DashboardServer(
            rx,
            controls_enabled=True,
            protocol_name="demo_surge",
            scope_registry=reg,
            on_protocol_load=loaded_paths.append,
            on_metadata=meta_updates.append,
            open_window=False,
            bind=False,
        )
        self.assertTrue(srv.handle_message({"cmd": "scope_set", "channels": ["sg:ao1", "py:my_metric"]}))
        payload = srv.build_current_payload(include_history=True)
        self.assertIsNotNone(payload["scope"])
        self.assertEqual([t["id"] for t in payload["scope"]["traces"]], ["sg:ao1", "py:my_metric"])

        self.assertTrue(srv.handle_message({"cmd": "scope_set", "channels": []}))
        self.assertIsNone(srv.build_current_payload(include_history=True)["scope"])

        self.assertTrue(srv.handle_message({
            "cmd": "set_metadata",
            "subject": {"name": "S01", "height_cm": 180.0, "leg_length_cm": 94.5},
        }))
        self.assertEqual(meta_updates[-1]["name"], "S01")

        self.assertTrue(srv.handle_message({"cmd": "load_protocol", "path": "/tmp/foo.json"}))
        self.assertEqual(loaded_paths, ["/tmp/foo.json"])

        self.assertTrue(srv.handle_message({"cmd": "scope_clear"}))
        self.assertEqual(buf.count, 0)

        # Verify /api/protocols and /api/scope HTTP handlers directly (zero sockets)
        app = srv.make_app()
        code_p, _hdr_p, body_p = _dispatch_tornado_get(app, "/api/protocols")
        self.assertEqual(code_p, 200)
        j_proto = json.loads(body_p.decode("utf-8"))
        self.assertIn("protocols", j_proto)
        self.assertGreater(len(j_proto["protocols"]), 0)

        code_s, _hdr_s, body_s = _dispatch_tornado_get(app, "/api/scope")
        self.assertEqual(code_s, 200)
        j_scope = json.loads(body_s.decode("utf-8"))
        ids = {c["id"] for c in j_scope["catalog"]}
        self.assertIn("sg:ao1", ids)
        self.assertIn("sg:ao2", ids)
        self.assertIn("sg:ai13", ids)
        self.assertIn("py:my_metric", ids)

    def test_protocol_reload_gating_subject_metadata_and_5s_countdown(self):
        import tempfile
        from uofc_hexa.expt.fsm import S_MOVETGT

        # Default CoP countdown is now 5 s for solo testing
        self.assertEqual(audio.CoPBaselineEstimator(audio=False).countdown_s, 5)
        self.assertEqual(run_expt.parse_args([]).cop_countdown, 5)

        with tempfile.TemporaryDirectory() as td:
            p1 = Path(td) / "proto_a.json"
            p2 = Path(td) / "proto_b.json"
            spec_a = {
                "name": "proto_a",
                "defaults": {"random_s": 0.5, "peak_speed_mm_s": 150, "thresh_seconds_cop_stable": 1.0,
                             "cop_radius_mm": 30, "cop_sd_mm": 10, "max_wait_s": 3.0},
                "trials": [{"axis": "surge", "distance_mm": 40}],
            }
            spec_b = {
                "name": "proto_b",
                "defaults": spec_a["defaults"],
                "trials": [{"axis": "sway", "distance_mm": 30}, {"axis": "sway", "distance_mm": -30}],
            }
            p1.write_text(json.dumps(spec_a), encoding="utf-8")
            p2.write_text(json.dumps(spec_b), encoding="utf-8")

            _, trials_a, loaded_a = run_expt.protocol.load_full(p1)
            vals = {f: 0.0 for f in packet.FIELDS}
            vals.update({"magic": packet.MAGIC, "version": packet.VERSION, "state": float(S_IDLE)})
            rx = SimpleNamespace(
                last=packet.State(*[vals[f] for f in packet.FIELDS]),
                bad=0,
                sock=SimpleNamespace(getsockname=lambda: ("0.0.0.0", 25000)),
            )
            cmd = SimpleNamespace(start_flag=False)
            tq: queue.SimpleQueue = queue.SimpleQueue()
            subj_path = Path(td) / "subject.json"
            session = run_expt.Session(
                rx, cmd, trials_a, False, False,
                protocol_name="proto_a", protocol_path=p1, protocol_spec=loaded_a,
                trial_queue=tq, subject_out_path=subj_path,
            )

            # Allowed when IDLE: reload to proto_b
            self.assertTrue(session.can_load_protocol())
            ok, _ = session.reload_protocol(p2)
            self.assertTrue(ok)
            self.assertEqual(session.protocol_name, "proto_b")
            self.assertEqual(len(session.trials), 2)
            pushed = tq.get_nowait()
            self.assertEqual(len(pushed), 2)

            # Force-reload same file after editing on disk
            spec_b["trials"].append({"axis": "surge", "distance_mm": -40})
            p2.write_text(json.dumps(spec_b), encoding="utf-8")
            ok_force, _ = session.reload_protocol(p2)
            self.assertTrue(ok_force)
            self.assertEqual(len(session.trials), 3)

            # Blocked while running!
            vals["state"] = float(S_MOVETGT)
            rx.last = packet.State(*[vals[f] for f in packet.FIELDS])
            self.assertFalse(session.can_load_protocol())
            ok_blocked, _ = session.reload_protocol(p1)
            self.assertFalse(ok_blocked)
            self.assertEqual(session.protocol_name, "proto_b")

            # Subject metadata normalization & persistence
            saved = session.set_subject({"name": "  Jane Doe ", "height_cm": "172.4", "leg_length_cm": "89.5"})
            self.assertEqual(saved, {"name": "Jane Doe", "height_cm": 172.4, "leg_length_cm": 89.5})
            self.assertEqual(json.loads(subj_path.read_text(encoding="utf-8")), saved)

    def test_wake_motion_unpause_check_and_pause_between_blocks_resume(self):
        from uofc_hexa.expt import relay_worker
        from uofc_hexa.expt.fsm import S_RETURN

        # 1. Verify gentle heave wake trajectory: 0 at start/end, +5 mm peak at midpoint
        self.assertAlmostEqual(relay_worker.unpause_motion_heave_mm(0.0, 2.0, 5.0), 0.0, places=6)
        self.assertAlmostEqual(relay_worker.unpause_motion_heave_mm(1.0, 2.0, 5.0), 5.0, places=6)
        self.assertAlmostEqual(relay_worker.unpause_motion_heave_mm(2.0, 2.0, 5.0), 0.0, places=6)

        # 2. Multi-block protocol (2 blocks of 2 trials each) with Wake motion + Pause between blocks
        spec = {
            "name": "two_block_test",
            "defaults": {"random_s": 0.5, "peak_speed_mm_s": 150, "thresh_seconds_cop_stable": 1.0,
                         "cop_radius_mm": 30, "cop_sd_mm": 10, "max_wait_s": 3.0},
            "trials": [
                {"axis": "surge", "distance_mm": 40, "block": "BlockA"},
                {"axis": "surge", "distance_mm": -40, "block": "BlockA"},
                {"axis": "sway", "distance_mm": 30, "block": "BlockB"},
                {"axis": "sway", "distance_mm": -30, "block": "BlockB"},
            ],
        }
        _, trials = run_expt.protocol.validate_spec(spec)

        class _FakeRelay:
            ready = True
            fault = None
            blind = None
            wake_ack = 0
            wake_active = False

            def __init__(self):
                self.req_count = 0

            def request_wake(self):
                self.req_count += 1
                self.wake_active = True
                return self.req_count

        def _make_state(state_code, tr_num, cur_trials):
            vals = {f: 0.0 for f in packet.FIELDS}
            vals.update({
                "magic": packet.MAGIC,
                "version": packet.VERSION,
                "state": float(state_code),
                "trial": float(tr_num),
                "n_trials": float(len(cur_trials)),
                "n_loaded": float(len(cur_trials)),
                "n_rejected": 0.0,
                "table_sum": command.table_sum(cur_trials),
                "host_ok": 1.0,
            })
            return packet.State(*[vals[f] for f in packet.FIELDS])

        rx = SimpleNamespace(
            last=_make_state(S_IDLE, 1, trials),
            bad=0,
            sock=SimpleNamespace(getsockname=lambda: ("0.0.0.0", 25000)),
        )
        cmd = SimpleNamespace(start_flag=False)
        relay_stub = _FakeRelay()
        tq: queue.SimpleQueue = queue.SimpleQueue()
        session = run_expt.Session(
            rx, cmd, trials, False, False,
            relay=relay_stub,
            protocol_name="two_block_test",
            protocol_spec=spec,
            trial_queue=tq,
            wake_motion=True,
            pause_between_blocks=True,
        )

        # Start triggers unpause_check -> wake heave (cmd.start_flag stays False until wake finishes!)
        session.start()
        self.assertEqual(relay_stub.req_count, 1)
        self.assertFalse(cmd.start_flag)
        self.assertTrue(session.ui_state()["wake_active"])

        # Complete wake heave -> poll() immediately asserts start_flag = True
        relay_stub.wake_ack = 1
        relay_stub.wake_active = False
        session.poll()
        self.assertTrue(cmd.start_flag)
        self.assertFalse(session.ui_state()["wake_active"])

        # Reach last trial of BlockA (trial 2) entering S_RETURN -> auto-pause pulls start_flag = False
        rx.last = _make_state(S_RETURN, 2, trials)
        session.poll()
        self.assertFalse(cmd.start_flag)

        # Speedgoat returns home -> S_IDLE -> Session loads BlockB onto trial_queue & sets paused_between_blocks
        rx.last = _make_state(S_IDLE, 2, trials)
        session.poll()
        self.assertTrue(session.paused_between_blocks)
        self.assertEqual(len(session.trials), 2)
        pushed_b = tq.get_nowait()
        self.assertEqual(len(pushed_b), 2)
        self.assertIn("BlockB", session.ui_state()["next_block_name"])

        # Once Speedgoat finishes loading BlockB, clicking Resume (start()) triggers wake motion #2 -> Start!
        rx.last = _make_state(S_IDLE, 1, pushed_b)
        session.poll()
        self.assertTrue(session.ui_state()["can_start"])
        self.assertTrue(session.ui_state()["paused_between_blocks"])

        session.start()
        self.assertEqual(relay_stub.req_count, 2)
        self.assertFalse(cmd.start_flag)
        relay_stub.wake_ack = 2
        relay_stub.wake_active = False
        session.poll()
        self.assertTrue(cmd.start_flag)
        self.assertFalse(session.paused_between_blocks)

        # DashboardServer set_options WS routing
        opts_seen: list[dict] = []
        srv = dashboard.DashboardServer(
            dashboard._SyntheticReceiver(window_s=5.0),
            on_options=opts_seen.append,
            open_window=False,
            bind=False,
        )
        self.assertTrue(srv.handle_message({
            "cmd": "set_options",
            "options": {"wake_motion": False, "pause_between_blocks": True},
        }))
        self.assertEqual(opts_seen[-1], {"wake_motion": False, "pause_between_blocks": True})

    def test_list_available_protocols_scans_user_subfolders(self):
        import tempfile
        from unittest import mock
        from uofc_hexa.expt import protocol

        def _write_proto(path: Path, name: str):
            path.parent.mkdir(parents=True, exist_ok=True)
            spec = {
                "name": name,
                "defaults": {"random_s": 0.5, "peak_speed_mm_s": 100, "thresh_seconds_cop_stable": 1.0,
                             "cop_radius_mm": 30, "cop_sd_mm": 10, "max_wait_s": 2.0},
                "trials": [{"axis": "surge", "distance_mm": 40}],
            }
            path.write_text(json.dumps(spec), encoding="utf-8")

        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            user_dir = root / "Documents" / "hexapod"
            builtin_dir = root / "experiments"
            extra_dir = root / "external_folder"

            _write_proto(user_dir / "top_level.json", "top_level")
            _write_proto(user_dir / "michael" / "pilot_a.json", "pilot_a")
            _write_proto(user_dir / "michael" / "day2" / "pilot_b.json", "pilot_b")
            # Hidden & underscore folders must be skipped
            _write_proto(user_dir / ".hidden" / "skip_me.json", "skip_hidden")
            _write_proto(user_dir / "_raw" / "skip_raw.json", "skip_raw")
            # Invalid JSON file in subfolder must be ignored silently
            (user_dir / "michael" / "not_a_protocol.json").write_text('{"foo": 1}', encoding="utf-8")
            # Builtin + subfolder
            _write_proto(builtin_dir / "demo.json", "demo")
            _write_proto(builtin_dir / "sweeps" / "sweep.json", "sweep")
            # Extra dir is shallow (top file discovered, nested dir NOT crawled)
            _write_proto(extra_dir / "picked.json", "picked")
            _write_proto(extra_dir / "deep" / "should_not_crawl.json", "deep_skip")

            with (
                mock.patch.object(protocol, "default_protocol_dir", return_value=user_dir),
                mock.patch.object(protocol, "builtin_protocol_dir", return_value=builtin_dir),
            ):
                items = protocol.list_available_protocols([extra_dir])

            by_name = {it["name"]: it for it in items}
            self.assertIn("top_level", by_name)
            self.assertEqual(by_name["top_level"]["group"], "Documents/hexapod")
            self.assertIn("pilot_a", by_name)
            self.assertEqual(by_name["pilot_a"]["group"], "Documents/hexapod/michael")
            self.assertIn("pilot_b", by_name)
            self.assertEqual(by_name["pilot_b"]["group"], "Documents/hexapod/michael/day2")
            self.assertIn("demo", by_name)
            self.assertEqual(by_name["demo"]["group"], "experiments")
            self.assertIn("sweep", by_name)
            self.assertEqual(by_name["sweep"]["group"], "experiments/sweeps")
            self.assertIn("picked", by_name)
            self.assertEqual(by_name["picked"]["group"], "external_folder")
            # Skipped folders & shallow extra_dir check
            self.assertNotIn("skip_hidden", by_name)
            self.assertNotIn("skip_raw", by_name)
            self.assertNotIn("deep_skip", by_name)

    def test_browse_protocol_endpoint_and_locking(self):
        import tempfile
        import urllib.error
        import urllib.request

        with tempfile.TemporaryDirectory() as td:
            td_path = Path(td)
            valid_proto = td_path / "custom_study" / "my_proto.json"
            valid_proto.parent.mkdir(parents=True, exist_ok=True)
            valid_proto.write_text(json.dumps({
                "name": "my_custom_proto",
                "defaults": {"random_s": 0.5, "peak_speed_mm_s": 120, "thresh_seconds_cop_stable": 1.0,
                             "cop_radius_mm": 30, "cop_sd_mm": 10, "max_wait_s": 2.0},
                "trials": [{"axis": "surge", "distance_mm": 50}, {"axis": "sway", "distance_mm": -40}],
            }), encoding="utf-8")
            bad_proto = td_path / "bad.json"
            bad_proto.write_text('{"not": "a protocol"}', encoding="utf-8")

            picker_result: list[str | None] = [str(valid_proto)]
            picker_calls: list[Path] = []
            loaded_paths: list[str] = []

            def fake_picker(init_dir):
                picker_calls.append(Path(init_dir))
                return picker_result[0]

            srv = dashboard.DashboardServer(
                dashboard._SyntheticReceiver(window_s=5.0),
                port=7160,
                controls_enabled=True,
                protocol_picker=fake_picker,
                on_protocol_load=loaded_paths.append,
                open_window=False,
                bind=True,
            ).start()
            try:
                def _post_browse():
                    req = urllib.request.Request(f"{srv.url}api/protocols/browse", data=b"", method="POST")
                    try:
                        with urllib.request.urlopen(req, timeout=5.0) as resp:
                            return resp.status, json.loads(resp.read().decode("utf-8"))
                    except urllib.error.HTTPError as err:
                        return err.code, json.loads(err.read().decode("utf-8"))

                # 1. Valid selection -> 200, loads protocol, remembers directory
                code, body = _post_browse()
                self.assertEqual(code, 200)
                self.assertFalse(body["cancelled"])
                self.assertEqual(body["name"], "my_custom_proto")
                self.assertEqual(body["n_trials"], 2)
                self.assertEqual(len(loaded_paths), 1)
                self.assertEqual(Path(loaded_paths[0]).resolve(), valid_proto.resolve())
                self.assertTrue(any(Path(p["path"]).resolve() == valid_proto.resolve() for p in body["protocols"]))

                # 2. Cancel -> 200 cancelled=True, does not call on_protocol_load again
                picker_result[0] = None
                code, body = _post_browse()
                self.assertEqual(code, 200)
                self.assertTrue(body["cancelled"])
                self.assertEqual(len(loaded_paths), 1)

                # 3. Invalid JSON -> 400 with descriptive error
                picker_result[0] = str(bad_proto)
                code, body = _post_browse()
                self.assertEqual(code, 400)
                self.assertIn("Invalid protocol", body["error"])
                self.assertEqual(len(loaded_paths), 1)

                # 4. Locked while running -> 409 Conflict and picker NOT invoked
                calls_before = len(picker_calls)
                srv.set_state(running=True, can_load_protocol=False)
                code, body = _post_browse()
                self.assertEqual(code, 409)
                self.assertEqual(len(picker_calls), calls_before)
            finally:
                srv.close()


if __name__ == "__main__":
    unittest.main()
