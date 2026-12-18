"""Unit + end-to-end 1 kHz multi-process realtime stress tests."""
from __future__ import annotations

import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from unittest import mock

import numpy as np

from uofc_hexa import vendor
from uofc_hexa.expt import command, packet, protocol, recorder, rt_os
from uofc_hexa.expt.shm_bus import ShmBus, ShmCommanderView, ShmPoseView, ShmReceiverView


def _free_udp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class TestRealtimeStack(unittest.TestCase):
    def test_vendor_library_discovery_linux_and_windows(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            so_file = root / "ForceSeatDI64.LinuxPC.so"
            so_file.write_bytes(b"ELF")
            env = {k: v for k, v in os.environ.items() if k != vendor.LIBRARY_ENV}
            with (
                mock.patch("sys.platform", "linux"),
                mock.patch.dict(os.environ, env, clear=True),
                mock.patch.object(vendor, "REPO_ROOT", root),
                mock.patch.object(Path, "home", return_value=root / "nohome"),
            ):
                found = vendor.default_library()
                self.assertEqual(found, str(so_file))

    def test_vendor_warns_on_forceseatpm_ownership(self):
        import io
        from types import SimpleNamespace

        def fake_run(cmd, **_kw):
            if cmd[0] == "sc":
                return SimpleNamespace(stdout="STATE : 4 RUNNING" if "Com64" in cmd[2] else "STATE : 1 STOPPED")
            if cmd[0] == "tasklist":
                return SimpleNamespace(stdout="ForceSeatPM.exe   1234 Console   1   50,000 K\n")
            return SimpleNamespace(stdout="")

        buf = io.StringIO()
        with mock.patch("sys.platform", "win32"), mock.patch("subprocess.run", side_effect=fake_run):
            busy = vendor.warn_if_ms_running(stream=buf)
        self.assertIn("MotionSystems Com64", busy)
        self.assertIn("ForceSeatPM.exe", busy)
        self.assertIn("stop_ms_processes.bat", buf.getvalue())

    def test_rt_os_context_and_sleep(self):
        with rt_os.RealtimeContext("worker", disable_gc=True) as info:
            self.assertIn("os", info)
            self.assertTrue(info["gc_disabled"])
            t0 = time.monotonic()
            rt_os.precise_sleep_until(t0 + 0.02, spin_s=0.0005)
            elapsed = time.monotonic() - t0
            self.assertGreaterEqual(elapsed, 0.018)
            self.assertEqual(rt_os.precise_sleep_until(t0, spin_s=0.0001) >= t0, True)

    def test_read_timing_mock(self):
        from uofc_hexa.expt.relay_worker import MockDevice
        from uofc_hexa.hexapod import read_timing

        dev = MockDevice(bound=170.0, run_byte=0)
        try:
            summary, rows = read_timing.run_rate(
                dev,
                200.0,
                0.25,
                paused_send=True,
                parked_cmd=np.array([0.0, 0.0, -165.0]),
            )
            self.assertEqual(summary["read_errors"], 0)
            self.assertEqual(summary["send_errors"], 0)
            self.assertEqual(summary["stalls"], 0)
            self.assertGreaterEqual(len(rows), 45)
        finally:
            dev.close()

    def test_kneel_0xb2_feedback(self):
        from uofc_hexa.hexapod import level_move as lm
        from uofc_hexa.hexapod import test_from_park as tfp

        self.assertTrue(lm.is_kneel_button_pressed(0xB2))
        self.assertFalse(lm.is_kneel_button_pressed(0x52))
        self.assertIn("KNEEL yellow button", lm.format_state(0xB2))
        with self.assertRaises(RuntimeError) as ctx:
            tfp.check_liftable(0xB2)
        self.assertIn("yellow button", str(ctx.exception).lower())

    def test_cop_baseline_estimator_and_window_layout(self):
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from types import SimpleNamespace
        from uofc_hexa.expt import audio, live_view

        # Verify WAV tone generation works cleanly
        wav_bytes = audio._make_sine_wav_bytes(660.0, 100)
        self.assertTrue(wav_bytes.startswith(b"RIFF"))

        # Feed synthetic loaded plate packets into ShmBus and run CoPBaselineEstimator (audio=False)
        bus = ShmBus.create(window_s=2.0, ring_capacity=5000)
        try:
            rx = ShmReceiverView(bus, 25000)
            # Load both plates equally with +0.35 V on Fz (ch 3 and ch 9 -> 350 N each = 700 N total, CoP near 0,0)
            for i in range(600):
                raw = packet.pack({
                    "magic": packet.MAGIC,
                    "version": packet.VERSION,
                    "seq": float(i),
                    "t": i * 0.001,
                    "state": 0.0,
                    "ai3": 0.35,
                    "ai9": 0.35,
                    "ai4": 0.01,  # small Mx
                    "ai10": 0.01,
                })
                bus.push_ring_bytes(raw)
                bus.write_state(
                    raw, host_mono_s=10.0 + i * 0.001, received=i + 1, lost=0, bad=0,
                    rate_hz=1000.0, max_gap_ms=1.0, seq_gaps=0, cmd_sent=1, io_alive=1,
                )

            est = audio.CoPBaselineEstimator(countdown_s=0, measure_s=0.5, audio=False)
            self.assertTrue(est.start(rx))
            self.assertEqual(est.phase, "measuring")
            # Simulate measurement completion
            est._phase_t0 -= 1.0
            est.poll(rx)
            self.assertEqual(est.phase, "done")
            self.assertIsNotNone(est.result)
            self.assertIsNotNone(est.center_mm)
            self.assertAlmostEqual(est.result["fz_mean_N"], 700.0, delta=5.0)
            self.assertAlmostEqual(est.center_mm[0], 0.0, delta=1.0)

            # Verify live_view.update renders cop_center and 0xB2 kneel warning cleanly
            fig, ax, lines, circles, title = live_view.build_figure()
            try:
                fake_pose = SimpleNamespace(pose=(np.zeros(3), np.zeros(3), 0xB2))
                live_view.update(rx, fig, ax, lines, circles, title, 2.0,
                                 status="ready", pose=fake_pose, cop_center=est.center_mm)
                self.assertIn("KNEEL YELLOW BUTTON PRESSED", title.get_text())
            finally:
                plt.close(fig)

            # Verify position_window_left_half sets 1/2 display width at +0+0 on Tk-like window
            geom_calls = []

            class FakeTkWin:
                def update_idletasks(self): pass
                def winfo_screenwidth(self): return 1920
                def winfo_screenheight(self): return 1080
                def geometry(self, g): geom_calls.append(g)

            fake_fig = SimpleNamespace(canvas=SimpleNamespace(manager=SimpleNamespace(window=FakeTkWin())))
            self.assertTrue(live_view.position_window_left_half(fake_fig))
            self.assertEqual(geom_calls, ["960x1004+0+0"])
        finally:
            bus.close()
            bus.unlink()

    def test_shm_bus_roundtrip_and_ring_wraparound(self):
        bus = ShmBus.create(window_s=1.0, ring_capacity=5000)
        try:
            rx = ShmReceiverView(bus, 25000)
            pose = ShmPoseView(bus)
            cmd = ShmCommanderView(bus)

            cmd.start_flag = True
            self.assertTrue(bus.start_flag)
            for i in range(120):
                raw = packet.pack({
                    "magic": packet.MAGIC,
                    "version": packet.VERSION,
                    "seq": float(i),
                    "t": i * 0.001,
                    "state": 1.0,
                    "sp_surge": float(i),
                })
                bus.push_ring_bytes(raw)
                bus.write_state(
                    raw,
                    host_mono_s=100.0 + i * 0.001,
                    received=i + 1,
                    lost=0,
                    bad=0,
                    rate_hz=1000.0,
                    max_gap_ms=1.1,
                    seq_gaps=0,
                    cmd_sent=10,
                    io_alive=1,
                )
            self.assertEqual(rx.received, 120)
            self.assertEqual(rx.lost, 0)
            self.assertEqual(rx.last.seq, 119.0)
            snap = rx.snapshot(last=50)
            self.assertEqual(snap.shape, (50, len(packet.FIELDS)))
            self.assertEqual(snap[0, 2], 70.0)
            self.assertEqual(snap[-1, 2], 119.0)
            self.assertEqual(rx.sock.getsockname()[1], 25000)

            bus.write_relay(
                relay_t=1.23,
                sg_t=0.119,
                sg_seq=119.0,
                cmd_xyz=(1.0, 2.0, 0.0),
                act_xyz=(0.9, 1.9, 0.0),
                act_rpy=(0.001, 0.0, 0.0),
                dev_state=0x10,
                read_err=0,
                ready=1,
                has_pose=1,
                stalls=0,
                rate_hz=100.0,
                max_dt_ms=10.5,
                read_failures=0,
                fault_msg=None,
                blind_msg=None,
                relay_alive=1,
            )
            self.assertTrue(pose.ready)
            self.assertIsNone(pose.fault)
            self.assertIsNotNone(pose.pose)
            np.testing.assert_allclose(pose.pose[0], [0.9, 1.9, 0.0])

            # Lock-free Kneel / Ready Position / Cancel / PlatformMode control fields
            self.assertEqual(bus.platform_mode, "init")
            self.assertEqual(pose.platform_mode, "init")
            bus.platform_mode = "ready"
            self.assertEqual(pose.platform_mode, "ready")
            k1 = pose.request_kneel()
            self.assertEqual(k1, 1)
            self.assertEqual(bus.kneel_req, 1)
            bus.kneel_ack = k1
            self.assertEqual(pose.kneel_ack, 1)
            l1 = pose.request_ready_position()
            self.assertEqual(l1, 1)
            self.assertEqual(bus.lift_req, 1)
            bus.lift_ack = l1
            self.assertEqual(pose.lift_ack, 1)
            c1 = pose.cancel_platform_transition()
            self.assertEqual(c1, 1)
            self.assertEqual(bus.cancel_transition, 1)
            for mode_name in ("ready", "kneeling", "knelt", "lifting", "held"):
                bus.platform_mode = mode_name
                self.assertEqual(pose.platform_mode, mode_name)
        finally:
            bus.close()
            bus.unlink()

    def test_end_to_end_1khz_multiprocess_run_expt_cli(self):
        """Full 3-process CLI run: 1 kHz emulator + run_expt (IO worker + mock relay + headless PNG + CSV)."""
        state_port = _free_udp_port()
        cmd_port = _free_udp_port()

        with tempfile.TemporaryDirectory() as td:
            td_path = Path(td)
            proto_path = td_path / "pilot_short.json"
            out_dir = td_path / "runs"
            svg_path = td_path / "last_frame.svg"

            spec = {
                "name": "pilot_short",
                "defaults": {
                    "peak_speed_mm_s": 250.0,
                    "thresh_seconds_cop_stable": 0.4,
                    "cop_radius_mm": 40.0,
                    "cop_sd_mm": 15.0,
                    "max_wait_s": 1.0,
                },
                "trials": [
                    {"axis": "surge", "distance_mm": 50.0, "random_s": 0.3},
                    {"axis": "surge", "distance_mm": -50.0, "random_s": 0.3},
                    {"axis": "sway", "distance_mm": 40.0, "random_s": 0.3},
                ],
            }
            protocol.save_protocol(spec, proto_path)

            env = dict(os.environ)
            env["MPLCONFIGDIR"] = str(td_path / "mpl")

            emu = subprocess.Popen(
                [
                    sys.executable,
                    "-m",
                    "uofc_hexa.expt.emulator",
                    "--host", "127.0.0.1",
                    "--port", str(state_port),
                    "--cmd-port", str(cmd_port),
                    "--fz", "0",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                env=env,
            )
            try:
                time.sleep(0.4)
                res = subprocess.run(
                    [
                        sys.executable,
                        "-m",
                        "uofc_hexa.expt.run_expt",
                        "--protocol", str(proto_path),
                        "--target", "127.0.0.1",
                        "--port", str(state_port),
                        "--cmd-port", str(cmd_port),
                        "--mock-hexapod",
                        "--read-every", "1",
                        "--lift-rate", "150",
                        "--auto-start",
                        "--exit-when-done",
                        "--headless", str(svg_path),
                        "--out", str(out_dir),
                        "--export-csv",
                        "--timeout", "45",
                    ],
                    capture_output=True,
                    text=True,
                    timeout=60,
                    env=env,
                )
            finally:
                emu.terminate()
                try:
                    emu.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    emu.kill()

            self.assertEqual(res.returncode, 0, f"run_expt failed:\nSTDOUT:\n{res.stdout}\nSTDERR:\n{res.stderr}")
            self.assertTrue(svg_path.exists() and svg_path.stat().st_size > 1000)

            npz_files = list(out_dir.rglob("pilot_short_*.npz"))
            csv_files = list(out_dir.rglob("pilot_short_*.csv"))
            self.assertEqual(len(npz_files), 1, f"Expected 1 npz, got {npz_files}\n{res.stdout}")
            self.assertEqual(len(csv_files), 1, f"Expected 1 csv, got {csv_files}")
            # Saved inside YYYY-MM-DD date subfolder by default (no subject name provided)
            self.assertEqual(npz_files[0].parent.parent, out_dir)
            self.assertRegex(npz_files[0].parent.name, r"^\d{4}-\d{2}-\d{2}$")

            with np.load(npz_files[0], allow_pickle=False) as z:
                for key in ("t", "seq", "host_t", "data", "fields", "cop_mm", "relay", "relay_fields",
                            "pose_1khz_mm", "rpy_1khz_rad", "meta_json"):
                    self.assertIn(key, z, f"Missing key {key}")
                self.assertNotIn("forces_N", z)
                self.assertNotIn("sp_1khz_mm", z)
                self.assertEqual(z["t"].dtype, np.float64)
                self.assertEqual(z["seq"].dtype, np.float64)
                self.assertEqual(z["data"].dtype, np.float32)
                self.assertEqual(z["cop_mm"].dtype, np.float32)
                self.assertEqual(z["cop_mm"].shape[1], 2)
                meta = json.loads(str(z["meta_json"]))
                stats = meta["stats"]
                data = z["data"]
                pose_1khz = z["pose_1khz_mm"]

                # Zero dropped packets at 1 kHz, zero relay stalls, raw .bin cleaned up!
                self.assertGreater(stats["packets_received"], 4000)
                self.assertEqual(stats["packets_lost"], 0, f"Dropped packets! {stats}")
                self.assertEqual(stats["seq_gap_count"], 0, f"Seq gaps! {stats}")
                self.assertGreater(stats["relay_rows"], 200)
                self.assertEqual(stats["relay_stalls"], 0, f"Relay stalls! {stats}")
                self.assertEqual(pose_1khz.shape, (len(data), 3))
                self.assertEqual(list(out_dir.rglob("*_raw")), [])
                # Verify peak platform motion tracked the +/-50 mm surge and +40 mm sway targets
                self.assertGreater(np.nanmax(pose_1khz[:, 1]), 45.0)
                self.assertLess(np.nanmin(pose_1khz[:, 1]), -45.0)
                self.assertGreater(np.nanmax(pose_1khz[:, 0]), 35.0)

    def test_recorder_trim_idle_float32_and_cleanup(self):
        import struct

        p8 = struct.Struct("<d").pack
        with tempfile.TemporaryDirectory() as td:
            raw_dir = Path(td) / "sess_raw"
            raw_dir.mkdir()
            sb = raw_dir / "state_stream.bin"
            w = recorder.BinaryStreamWriter(sb, recorder.STATE_REC_DTYPE)
            # 10 s IDLE, 5 s active (state=1..4), 10 s IDLE = 25,000 samples
            for i in range(25000):
                st = 2.0 if 10000 <= i < 15000 else 0.0
                w.write_parts(
                    p8(i * 0.001),
                    packet.pack({
                        "magic": packet.MAGIC,
                        "version": packet.VERSION,
                        "seq": float(i),
                        "t": i * 0.001,
                        "state": st,
                        "ai3": 0.35,
                        "ai9": 0.35,
                    }),
                )
            w.close()

            out_npz = Path(td) / "sess.npz"
            stats = recorder.export_session(sb, out_npz, "sess", trim_idle=True, pre_pad_s=2.0, post_pad_s=1.0)
            self.assertTrue(stats["trimmed"])
            self.assertEqual(stats["packets_received"], 25000)
            self.assertEqual(stats["trimmed_from_samples"], 25000)
            # 2 s pre + 5 s active + 1 s post ~= 8000 samples
            self.assertGreaterEqual(stats["trimmed_to_samples"], 7995)
            self.assertLessEqual(stats["trimmed_to_samples"], 8005)

            with np.load(out_npz, allow_pickle=False) as z:
                self.assertEqual(z["t"].dtype, np.float64)
                self.assertEqual(z["data"].dtype, np.float32)
                self.assertEqual(z["cop_mm"].dtype, np.float32)
                self.assertEqual(z["cop_mm"].shape, (stats["trimmed_to_samples"], 2))
                self.assertNotIn("forces_N", z)

            self.assertTrue(recorder.cleanup_raw_dir(raw_dir))
            self.assertFalse(raw_dir.exists())

    def test_packet_v2_backward_compat_and_v3_aux_dac_fields(self):
        # v3 roundtrip with ai13..ai16 + ao1 + ao2
        raw_v3 = packet.pack({
            "magic": packet.MAGIC,
            "version": packet.VERSION,
            "seq": 42.0,
            "t": 0.042,
            "state": 2.0,
            "ai13": 0.91,
            "ai14": 0.89,
            "ai15": 1.30,
            "ai16": 0.02,
            "ao1": 5.0,
            "ao2": 5.0,
        })
        self.assertEqual(len(raw_v3), packet.SIZE)
        st3 = packet.unpack(raw_v3)
        self.assertIsNotNone(st3)
        self.assertAlmostEqual(st3.ai13, 0.91, places=6)
        self.assertAlmostEqual(st3.ai15, 1.30, places=6)
        self.assertAlmostEqual(st3.ao1, 5.0, places=6)
        self.assertAlmostEqual(st3.ao2, 5.0, places=6)

        # Legacy v2 (312 B) unpack + in-place promote_raw
        raw_v2 = packet.pack_v2({"seq": 7.0, "t": 0.007, "state": 1.0, "ai3": 0.4})
        self.assertEqual(len(raw_v2), packet.SIZE_V2)
        st2 = packet.unpack(raw_v2)
        self.assertIsNotNone(st2)
        self.assertAlmostEqual(st2.seq, 7.0)
        self.assertAlmostEqual(st2.ai3, 0.4)
        self.assertEqual(st2.ao1, 0.0)
        self.assertEqual(st2.ai13, 0.0)

        buf = bytearray(4096)
        buf[:len(raw_v2)] = raw_v2
        self.assertTrue(packet.promote_raw(buf, len(raw_v2)))
        st2p = packet.unpack(bytes(buf[:packet.SIZE]))
        self.assertIsNotNone(st2p)
        self.assertEqual(int(st2p.version), packet.VERSION)
        self.assertAlmostEqual(st2p.ai3, 0.4)
        self.assertEqual(st2p.ao1, 0.0)

    def test_session_log_tee_captures_stdout_stderr(self):
        from uofc_hexa.expt import run_expt

        with tempfile.TemporaryDirectory() as td:
            log_path = Path(td) / "test_run.log"
            with run_expt._SessionLogTee(log_path):
                print("hello stdout line")
                print("hello stderr line", file=sys.stderr)
            text = log_path.read_text(encoding="utf-8")
            self.assertIn("hello stdout line", text)
            self.assertIn("hello stderr line", text)
            self.assertIn("log started", text)
            self.assertIn("log closed", text)

    def test_live_web_dashboard_reload_metadata_and_scope_smoke(self):
        """Full live smoke test: emulator + run_expt --ui web + HTTP/WS reload, metadata, scope, export."""
        import asyncio
        import urllib.request
        from tornado.websocket import websocket_connect

        try:
            state_port = _free_udp_port()
            cmd_port = _free_udp_port()
            probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                probe.sendto(b"x", ("127.0.0.1", state_port))
            finally:
                probe.close()
        except PermissionError:
            self.skipTest("Loopback UDP send blocked by sandbox environment")

        # Pick an unused TCP port for dashboard
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as tsock:
            tsock.bind(("127.0.0.1", 0))
            dash_port = tsock.getsockname()[1]

        with tempfile.TemporaryDirectory() as td:
            td_path = Path(td)
            proto_a = td_path / "smoke_a.json"
            proto_b = td_path / "smoke_b.json"
            out_dir = td_path / "out"
            proto_a.write_text(json.dumps({
                "name": "smoke_a",
                "defaults": {"random_s": 0.4, "peak_speed_mm_s": 250, "thresh_seconds_cop_stable": 0.4,
                             "cop_radius_mm": 60, "cop_sd_mm": 25, "max_wait_s": 1.0},
                "trials": [{"axis": "surge", "distance_mm": 40}],
            }), encoding="utf-8")
            proto_b.write_text(json.dumps({
                "name": "smoke_b",
                "defaults": {"random_s": 0.3, "peak_speed_mm_s": 250, "thresh_seconds_cop_stable": 0.3,
                             "cop_radius_mm": 60, "cop_sd_mm": 25, "max_wait_s": 1.0},
                "trials": [{"axis": "sway", "distance_mm": 35}, {"axis": "surge", "distance_mm": -35}],
            }), encoding="utf-8")

            env = os.environ.copy()
            env["PYTHONPATH"] = str(Path(__file__).resolve().parents[1] / "rig")
            emu = subprocess.Popen(
                [sys.executable, "-m", "uofc_hexa.expt.emulator",
                 "--host", "127.0.0.1", "--port", str(state_port), "--cmd-port", str(cmd_port),
                 "--fz", "700", "--speed", "1.0"],
                env=env,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            )
            runner = subprocess.Popen(
                [sys.executable, "-m", "uofc_hexa.expt.run_expt",
                 "--protocol", str(proto_a),
                 "--target", "127.0.0.1",
                 "--port", str(state_port),
                 "--cmd-port", str(cmd_port),
                 "--dashboard-port", str(dash_port),
                 "--ui", "web",
                 "--no-browser",
                 "--start-delay", "0",
                 "--mock-hexapod",
                 "--out", str(out_dir)],
                env=env,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            )

            async def _exercise_dashboard():
                base = f"http://127.0.0.1:{dash_port}"
                # Wait for HTTP dashboard to come up
                deadline = time.perf_counter() + 20.0
                geom_data = None
                while time.perf_counter() < deadline:
                    try:
                        with urllib.request.urlopen(f"{base}/api/geometry", timeout=1.0) as r:
                            geom_data = json.loads(r.read().decode("utf-8"))
                            break
                    except Exception:
                        await asyncio.sleep(0.15)
                self.assertIsNotNone(geom_data, "Dashboard HTTP server did not start")
                self.assertEqual(geom_data["protocol_name"], "smoke_a")

                with urllib.request.urlopen(f"{base}/api/protocols", timeout=2.0) as r:
                    pinfo = json.loads(r.read().decode("utf-8"))
                pnames = {p["name"] for p in pinfo["protocols"]}
                self.assertIn("smoke_a", pnames)
                self.assertIn("smoke_b", pnames)

                ws = await websocket_connect(f"ws://127.0.0.1:{dash_port}/ws")
                try:
                    # 1. Set subject metadata
                    await ws.write_message(json.dumps({
                        "cmd": "set_metadata",
                        "subject": {"name": "P01_smoke", "height_cm": 176.5, "leg_length_cm": 91.2},
                    }))
                    # 2. Enable Scope for DAC 1, DAC 2, Aux AI 13, and Python custom variable
                    await ws.write_message(json.dumps({
                        "cmd": "scope_set",
                        "channels": ["sg:ao1", "sg:ao2", "sg:ai13", "py:dac1_expected_v"],
                    }))
                    # 3. Hot-reload protocol from smoke_a -> smoke_b while IDLE
                    await ws.write_message(json.dumps({
                        "cmd": "load_protocol",
                        "path": str(proto_b),
                    }))

                    reloaded_ok = False
                    scope_seen = False
                    t_wait = time.perf_counter()
                    while time.perf_counter() - t_wait < 12.0:
                        raw_msg = await asyncio.wait_for(ws.read_message(), timeout=3.0)
                        frame = json.loads(raw_msg)
                        summ = frame.get("summary") or {}
                        if (summ.get("protocol_name") == "smoke_b"
                                and summ.get("n_trials") == 2
                                and summ.get("n_loaded") == 2
                                and summ.get("can_start")):
                            reloaded_ok = True
                        sc = frame.get("scope")
                        if sc and len(sc.get("traces", [])) == 4:
                            by_id = {tr["id"]: tr for tr in sc["traces"]}
                            if by_id["sg:ai13"]["last"] is not None and by_id["py:dac1_expected_v"]["last"] is not None:
                                scope_seen = True
                        if reloaded_ok and scope_seen:
                            break
                    self.assertTrue(reloaded_ok, "Protocol hot-reload to smoke_b did not complete")
                    self.assertTrue(scope_seen, "Live Scope did not stream Speedgoat + Python channels")

                    # 4. Start run -> verify can_load_protocol locks False AND ao1 rises to 5.0 V in Scope!
                    await ws.write_message(json.dumps({"cmd": "start"}))
                    saw_running_lock = False
                    saw_ao1_high = False
                    t_wait = time.perf_counter()
                    while time.perf_counter() - t_wait < 10.0:
                        raw_msg = await asyncio.wait_for(ws.read_message(), timeout=3.0)
                        frame = json.loads(raw_msg)
                        summ = frame.get("summary") or {}
                        if summ.get("running") and not summ.get("can_load_protocol"):
                            saw_running_lock = True
                        sc = frame.get("scope")
                        if sc:
                            for tr in sc.get("traces", []):
                                if tr["id"] == "sg:ao1" and tr["max"] is not None and tr["max"] >= 4.5:
                                    saw_ao1_high = True
                        if saw_running_lock and saw_ao1_high:
                            break
                    self.assertTrue(saw_running_lock, "Protocol dropdown was not locked while running")
                    self.assertTrue(saw_ao1_high, "DAC 1 (sg:ao1) did not rise to +5 V during run")

                    # 5. Stop & close cleanly
                    await ws.write_message(json.dumps({"cmd": "stop"}))
                    await asyncio.sleep(0.3)
                    await ws.write_message(json.dumps({"cmd": "close"}))
                finally:
                    ws.close()

            try:
                asyncio.run(_exercise_dashboard())
                runner_out, runner_err = runner.communicate(timeout=30.0)
            finally:
                if runner.poll() is None:
                    runner.terminate()
                    runner.wait(timeout=5.0)
                emu.terminate()
                try:
                    emu.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    emu.kill()
                    emu.wait(timeout=2.0)

            self.assertEqual(runner.returncode, 0, f"run_expt failed:\n{runner_out}\n{runner_err}")

            # Verify .log file + .npz landed together in the YYYY-MM-DD_P01_smoke date+subject folder
            npz_files = list(out_dir.rglob("smoke_b_*.npz"))
            self.assertEqual(len(npz_files), 1, f"Expected smoke_b_*.npz, got {list(out_dir.rglob('*'))}")
            sess_dir = npz_files[0].parent
            self.assertEqual(sess_dir.parent, out_dir)
            self.assertTrue(sess_dir.name.endswith("_P01_smoke"), f"Unexpected session folder: {sess_dir.name}")

            log_files = list(sess_dir.glob("*.log"))
            self.assertEqual(len(log_files), 1, f"Expected 1 log file in {sess_dir}, got {list(out_dir.rglob('*.log'))}")
            log_txt = log_files[0].read_text(encoding="utf-8")
            self.assertIn("Protocol reloaded: smoke_b", log_txt)
            with np.load(npz_files[0], allow_pickle=False) as z:
                meta = json.loads(str(z["meta_json"]))
                self.assertEqual(meta["subject"], {"name": "P01_smoke", "height_cm": 176.5, "leg_length_cm": 91.2})
                self.assertEqual([p["name"] for p in meta["protocol_history"]], ["smoke_a", "smoke_b"])
                fields = list(z["fields"])
                self.assertIn("ao1", fields)
                self.assertIn("ao2", fields)
                self.assertIn("ai13", fields)
                ao1_col = z["data"][:, fields.index("ao1")]
                self.assertGreaterEqual(float(np.max(ao1_col)), 4.9)

    def test_startup_troubleshooting_messages(self):
        from uofc_hexa.expt import run_expt

        t1, b1 = run_expt._format_startup_troubleshooting(
            "No state packets on UDP 25000 after 30 s", port=25000, target_ip="192.168.7.5"
        )
        self.assertIn("Speedgoat", t1)
        self.assertIn("192.168.7.5", b1)
        self.assertIn("--start-target", b1)

        t2, b2 = run_expt._format_startup_troubleshooting(
            "Hexapod prepare failed: ForceSeatDI connect error", log_path=Path("/tmp/test.log")
        )
        self.assertIn("Hexapod", t2)
        self.assertIn("power-cycle", b2)
        self.assertIn("stop_ms_processes.bat", b2)
        self.assertIn("/tmp/test.log", b2)

    def test_start_countdown_delay_and_cancel(self):
        from types import SimpleNamespace
        from uofc_hexa.expt import command, run_expt
        from uofc_hexa.expt.fsm import S_IDLE

        trials = [{"axis": 1, "distance_mm": 50.0, "peak_speed_mm_s": 200.0, "random_s": 0.5,
                   "thresh_seconds_cop_stable": 0.5, "cop_radius_mm": 40.0, "cop_sd_mm": 15.0, "max_wait_s": 2.0}]
        vals = {f: 0.0 for f in packet.FIELDS}
        vals.update({
            "magic": packet.MAGIC, "version": packet.VERSION, "t": 1.0, "state": float(S_IDLE),
            "n_trials": 1.0, "n_loaded": 1.0, "table_sum": command.table_sum(trials), "host_ok": 1.0,
        })
        pkt = packet.State(*[vals[f] for f in packet.FIELDS])
        rx = SimpleNamespace(last=pkt, bad=0, sock=SimpleNamespace(getsockname=lambda: ("0.0.0.0", 25000)))
        cmd = SimpleNamespace(start_flag=False)

        sess = run_expt.Session(rx, cmd, trials, False, False, wake_motion=False, start_delay_s=0.18, no_audio=True)
        # 1. Start initiates countdown without asserting start_flag yet
        sess.start()
        self.assertFalse(cmd.start_flag)
        ui = sess.ui_state()
        self.assertGreater(ui["start_countdown_s"], 0.0)
        self.assertTrue(ui["running"])
        self.assertFalse(ui["can_start"])
        # 2. Stop cancels countdown cleanly
        sess.stop()
        self.assertEqual(sess.ui_state()["start_countdown_s"], 0.0)
        self.assertFalse(cmd.start_flag)
        # 3. Start again -> wait for countdown expiry -> asserts start_flag!
        sess.start()
        time.sleep(0.22)
        sess.poll()
        self.assertTrue(cmd.start_flag)
        self.assertEqual(sess.ui_state()["start_countdown_s"], 0.0)
        # 4. Option toggle works via set_options
        sess.set_options({"start_delay_s": False})
        self.assertEqual(sess.start_delay_s, 0.0)
        sess.set_options({"start_delay_s": True})
        self.assertEqual(sess.start_delay_s, 5.0)

    def test_shm_bus_home_xyz_and_start_code_compat(self):
        bus = ShmBus.create(window_s=1.0, ring_capacity=500)
        try:
            cmd = ShmCommanderView(bus)
            pose = ShmPoseView(bus)
            # Defaults
            self.assertEqual(bus.home_xyz_mm, (0.0, 0.0, 0.0))
            self.assertEqual(cmd.home_xyz_mm, (0.0, 0.0, 0.0))
            self.assertEqual(pose.home_xyz_mm, (0.0, 0.0, 0.0))
            self.assertEqual(bus.start_code, 0)
            self.assertFalse(bus.start_flag)

            # home_xyz_mm roundtrip
            cmd.home_xyz_mm = (12.5, -8.25, -20.0)
            self.assertEqual(bus.home_xyz_mm, (12.5, -8.25, -20.0))
            self.assertEqual(pose.home_xyz_mm, (12.5, -8.25, -20.0))

            # start_code 0/1/2 + backward-compatible start_flag
            cmd.start_code = 2
            self.assertEqual(bus.start_code, 2)
            self.assertTrue(bus.start_flag)
            self.assertTrue(cmd.start_flag)
            cmd.start_flag = False
            self.assertEqual(bus.start_code, 0)
            self.assertFalse(cmd.start_flag)
            cmd.start_flag = True
            self.assertEqual(bus.start_code, 1)
            self.assertTrue(cmd.start_flag)
        finally:
            bus.close()
            bus.unlink()

    def test_protocol_waypoints_home_bound_and_two_stage_relay_worker(self):
        import threading
        from uofc_hexa.expt import relay, relay_worker
        from uofc_hexa.expt.fsm import S_IDLE
        from uofc_hexa.hexapod import test_from_park as tfp

        # 1. protocol_waypoints with stationkeep + custom home [0, 0, -20]
        sk_trials = [
            {"axis": 1, "distance_mm": 60.0, "return_mode": 1, "start_sway_mm": 0.0, "start_surge_mm": 0.0},
            {"axis": 2, "distance_mm": 50.0, "return_mode": 1, "start_sway_mm": 0.0, "start_surge_mm": 60.0},
            {"axis": 1, "distance_mm": -60.0, "return_mode": 1, "start_sway_mm": 50.0, "start_surge_mm": 60.0},
        ]
        wps = relay.protocol_waypoints(sk_trials, home=(0.0, 0.0, -20.0))
        names = [n for n, _ in wps]
        # Intermediate stationkeep rows have NO "home", last row forces "home"!
        self.assertEqual(names, ["trial 1", "trial 2", "trial 3", "home"])
        np.testing.assert_allclose(wps[0][1], [0.0, 60.0, -20.0])
        np.testing.assert_allclose(wps[1][1], [50.0, 60.0, -20.0])
        np.testing.assert_allclose(wps[2][1], [50.0, 0.0, -20.0])
        np.testing.assert_allclose(wps[3][1], [0.0, 0.0, -20.0])

        # Resumed slice starting off-home adds "start 1"; non-zero home_xy adds ("home z", (0,0,z)) + ("home", home)
        wps_xy = relay.protocol_waypoints(sk_trials[1:], home=(20.0, -10.0, -20.0))
        names_xy = [n for n, _ in wps_xy]
        self.assertEqual(names_xy[0], "start 1")
        np.testing.assert_allclose(wps_xy[0][1], [20.0, 50.0, -20.0])
        self.assertEqual(names_xy[-2:], ["home z", "home"])
        np.testing.assert_allclose(wps_xy[-2][1], [0.0, 0.0, -20.0])
        np.testing.assert_allclose(wps_xy[-1][1], [20.0, -10.0, -20.0])

        # 2. Bound safety fix: |home_z| + cal_heave_amp (20 + 45 = 65) + margin (15) = 80 mm even for tiny protocols!
        tiny_trials = [{"axis": 1, "distance_mm": 20.0, "return_mode": 0}]
        tiny_wps = relay.protocol_waypoints(tiny_trials, home=(0.0, 0.0, -20.0))
        b = relay.compute_relay_bound(tiny_wps, home=(0.0, 0.0, -20.0), margin_mm=15.0, wake_heave_mm=5.0, cal_heave_amp_mm=45.0)
        self.assertGreaterEqual(b, 80.0)

        # 3. precheck_path origin parameter starts & ends paused at origin
        dev = relay_worker.MockDevice(bound=b, run_byte=0)
        try:
            sent_poses = []
            orig_send = dev.send

            def _rec_send(xyz, pause=False):
                sent_poses.append((np.asarray(xyz, float).copy(), bool(pause)))
                return orig_send(xyz, pause=pause)

            dev.send = _rec_send
            rej = tfp.precheck_path(dev, tiny_wps, origin=(0.0, 0.0, -20.0))
            self.assertEqual(rej, [])
            np.testing.assert_allclose(sent_poses[0][0], [0.0, 0.0, -20.0])
            np.testing.assert_allclose(sent_poses[-1][0], [0.0, 0.0, -20.0])
            self.assertTrue(sent_poses[-1][1])
        finally:
            dev.close()

        # 4. Two-stage lift with non-zero home_xy, cmd = home + sp, kneel -> change home -> lift to new home, relay_rt.json
        with tempfile.TemporaryDirectory() as td:
            rt_json = Path(td) / "relay_rt.json"
            bus = ShmBus.create(window_s=2.0, ring_capacity=500)
            pose_view = ShmPoseView(bus)
            stop_feeder = threading.Event()
            sp_holder = [0.0, 0.0, 0.0]

            def _feed():
                seq = 0
                while not stop_feeder.is_set():
                    seq += 1
                    raw = packet.pack({
                        "magic": packet.MAGIC, "version": packet.VERSION,
                        "seq": float(seq), "t": seq * 0.01, "state": float(S_IDLE),
                        "host_ok": 1.0, "sp_sway": sp_holder[0], "sp_surge": sp_holder[1], "sp_heave": sp_holder[2],
                    })
                    bus.write_state(
                        raw, host_mono_s=time.monotonic(), received=seq, lost=0, bad=0,
                        rate_hz=100.0, max_gap_ms=10.0, seq_gaps=0, cmd_sent=1, io_alive=1,
                    )
                    time.sleep(0.01)

            feeder = threading.Thread(target=_feed, daemon=True)
            feeder.start()
            worker = threading.Thread(
                target=relay_worker.run_relay_worker,
                kwargs={
                    "shm_name": bus.name,
                    "ring_capacity": bus.ring_capacity,
                    "trials": tiny_trials,
                    "home_xyz_mm": (20.0, -10.0, -20.0),
                    "lift_rate": 600.0,
                    "rate_hz": 100.0,
                    "read_every": 1,
                    "mock_device": True,
                    "lift_hold_s": 0.05,
                    "rt_info_path": str(rt_json),
                    "disable_gc": False,
                },
                daemon=True,
            )
            worker.start()

            def _wait(pred, timeout_s=8.0):
                t0 = time.perf_counter()
                while time.perf_counter() - t0 < timeout_s:
                    if pred():
                        return True
                    time.sleep(0.02)
                return False

            try:
                self.assertTrue(_wait(lambda: pose_view.ready and pose_view.platform_mode == "ready"))
                self.assertIsNone(pose_view.fault)
                # At home (20, -10, -20)
                snap0 = bus.read_relay()
                np.testing.assert_allclose(snap0["cmd_xyz"], [20.0, -10.0, -20.0], atol=0.5)
                # relay_rt.json has home_xyz_mm
                rt_data = json.loads(rt_json.read_text(encoding="utf-8"))
                self.assertEqual(rt_data["home_xyz_mm"], [20.0, -10.0, -20.0])

                # Apply relative Speedgoat sp = (0, +25, 0) -> cmd = home + sp = (20, +15, -20)
                sp_holder[1] = 25.0
                self.assertTrue(_wait(lambda: abs(bus.read_relay()["cmd_xyz"][1] - 15.0) < 0.5))
                sp_holder[1] = 0.0
                self.assertTrue(_wait(lambda: abs(bus.read_relay()["cmd_xyz"][1] - (-10.0)) < 0.5))

                # Cal heave (±45 mm around home_z=-20 -> reaches -65 mm) must NOT fault!
                tok_h = pose_view.request_heave_cal()
                self.assertTrue(_wait(lambda: pose_view.wake_ack == tok_h))
                self.assertIsNone(pose_view.fault)

                # Kneel -> update bus.home_xyz_mm to (0, 0, -15) -> Ready Position lifts to new home!
                tok_k = pose_view.request_kneel()
                self.assertTrue(_wait(lambda: pose_view.kneel_ack == tok_k and pose_view.platform_mode == "knelt"))
                bus.home_xyz_mm = (0.0, 0.0, -15.0)
                tok_l = pose_view.request_ready_position()
                self.assertTrue(_wait(lambda: pose_view.lift_ack == tok_l and pose_view.platform_mode == "ready"))
                np.testing.assert_allclose(bus.read_relay()["cmd_xyz"], [0.0, 0.0, -15.0], atol=0.5)
                rt_data2 = json.loads(rt_json.read_text(encoding="utf-8"))
                self.assertEqual(rt_data2["home_xyz_mm"], [0.0, 0.0, -15.0])
            finally:
                bus.relay_stop = True
                stop_feeder.set()
                worker.join(timeout=5.0)
                feeder.join(timeout=2.0)
                bus.close()
                bus.unlink()

    def test_session_report_home_offset_and_stationkeep_segmentation(self):
        from uofc_hexa.expt import session_report
        from uofc_hexa.expt.fsm import S_HOMED, S_MOVETGT, S_PRE_COP, S_WAIT_COP

        with tempfile.TemporaryDirectory() as td:
            npz_path = Path(td) / "sk_home_session.npz"
            n = 3000
            t = np.arange(n, dtype=np.float64) * 0.001
            seq = np.arange(1, n + 1, dtype=np.float64)
            fields = list(packet.FIELDS)
            col = {f: i for i, f in enumerate(fields)}
            data = np.zeros((n, len(fields)), dtype=np.float32)
            data[:, col["t"]] = t.astype(np.float32)
            data[:, col["seq"]] = seq.astype(np.float32)
            data[:, col["host_ok"]] = 1.0
            data[:, col["state"]] = float(S_HOMED)
            data[:, col["trial"]] = 1.0
            # Stationkeep Trial 1: onset @ 500 ms, arrival @ 900 ms, WAIT_COP 900..1500 ms -> Trial 2 S_PRE_COP (no S_RETURN!)
            data[500:900, col["state"]] = float(S_MOVETGT)
            data[500, col["events"]] = 1.0
            data[900:1500, col["state"]] = float(S_WAIT_COP)
            data[900, col["events"]] = 2.0
            data[1500:, col["state"]] = float(S_PRE_COP)
            data[1500:, col["trial"]] = 2.0

            sp_su = np.zeros(n, dtype=np.float64)
            sp_su[500:900] = np.linspace(0.0, 60.0, 400)
            sp_su[900:] = 60.0
            data[:, col["sp_surge"]] = sp_su.astype(np.float32)

            home = np.array([15.0, -10.0, -20.0], dtype=np.float64)
            pose_abs = np.zeros((n, 3), dtype=np.float32)
            pose_abs[:, 0] = home[0]
            pose_abs[:, 1] = home[1] + sp_su
            pose_abs[:, 2] = home[2]
            cmd_abs = pose_abs.copy()
            cmd_abs[100:200, 2] = home[2] + 5.0  # wake heave around home_z = -20 -> -15 mm!

            meta = {
                "name": "sk_home_session",
                "home_xyz_mm": home.tolist(),
                "rt_info": {"relay_worker": {"home_xyz_mm": home.tolist()}},
                "protocol": {
                    "home_xyz_mm": home.tolist(),
                    "builder": {
                        "stationkeep_stats": {
                            "Block1": {
                                "n": 2, "boundary_forced_n": 0, "boundary_forced_pct": 0.0,
                                "max_excursion_mm": 60.0, "min_margin_mm": 120.0, "nodes": 4, "backtracks": 0,
                            }
                        }
                    },
                },
            }
            np.savez(
                npz_path,
                t=t, seq=seq, host_t=t, data=data, fields=np.array(fields),
                pose_1khz_mm=pose_abs, cmd_1khz_mm=cmd_abs,
                meta_json=json.dumps(meta),
            )
            res = session_report.analyze_session(npz_path)
            self.assertEqual(res["home_xyz_mm"], [15.0, -10.0, -20.0])
            self.assertTrue(res["wake_detected"])
            self.assertEqual(len(res["trials"]), 1)
            self.assertAlmostEqual(res["trials"][0]["arr_err_mm"], 0.0, delta=0.1)
            self.assertFalse(res["trials"][0]["soft_start"])
            self.assertEqual(res["trials"][0]["wait_exit_idx"], 1500)
            self.assertAlmostEqual(res["trials"][0]["recovery_s"], 0.6, delta=0.01)


if __name__ == "__main__":
    unittest.main()
