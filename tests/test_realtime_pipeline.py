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
            png_path = td_path / "last_frame.png"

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
                        "--headless", str(png_path),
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
            self.assertTrue(png_path.exists() and png_path.stat().st_size > 1000)

            npz_files = list(out_dir.glob("pilot_short_*.npz"))
            csv_files = list(out_dir.glob("pilot_short_*.csv"))
            self.assertEqual(len(npz_files), 1, f"Expected 1 npz, got {npz_files}\n{res.stdout}")
            self.assertEqual(len(csv_files), 1, f"Expected 1 csv, got {csv_files}")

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
                self.assertEqual(list(out_dir.glob("*_raw")), [])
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


if __name__ == "__main__":
    unittest.main()
