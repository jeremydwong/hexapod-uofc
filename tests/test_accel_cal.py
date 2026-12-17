"""Unit tests for unloaded accelerometer & plate-inertia calibration (`uofc_hexa.expt.accel_cal`)."""
from __future__ import annotations

import json
import math
from pathlib import Path
import queue
import tempfile
import time
from types import SimpleNamespace
import unittest

import numpy as np

from uofc_hexa.expt import accel_cal, command, dashboard, forces, packet, protocol, recorder, relay, run_expt
from uofc_hexa.expt.fsm import S_DONE, S_HOMED, S_IDLE, S_MOVETGT, S_RETURN, S_WAIT_COP

REPO_ROOT = Path(__file__).resolve().parents[1]
_COL = {f: i for i, f in enumerate(packet.FIELDS)}
_RCOL = {f: i for i, f in enumerate(relay.FIELDS)}


def _smoothstep(u: np.ndarray) -> np.ndarray:
    uc = np.clip(u, 0.0, 1.0)
    return uc**3 * (10.0 - 15.0 * uc + 6.0 * uc**2)


def _make_unloaded_cal_npz(
    path: Path,
    *,
    mount_yaw_deg: float = 25.0,
    sens_v_per_ms2: float = 0.040,
    pose_lag_ms: int = 64,
    cmd_lag_ms: int = 40,
    plate_mass_kg_each: float = 9.0,
    dc_bias_v: tuple[float, float, float] = (1.30, 3.09, 1.48),
    drift_mv_min: float = 12.0,
    seed: int = 42,
) -> None:
    """Synthesize a realistic 1 kHz unloaded Surge+Sway sweep with 20 Hz lagged SDK pose and rotated accel."""
    rng = np.random.default_rng(seed)
    dt = 0.001
    n = 14000  # 14 s at 1 kHz
    t = np.arange(n, dtype=np.float64) * dt
    seq = np.arange(n, dtype=np.float64)

    data = np.zeros((n, len(packet.FIELDS)), dtype=np.float64)
    data[:, _COL["magic"]] = packet.MAGIC
    data[:, _COL["version"]] = packet.VERSION
    data[:, _COL["seq"]] = seq
    data[:, _COL["t"]] = t
    data[:, _COL["state"]] = S_IDLE

    sp_sw = np.zeros(n, dtype=np.float64)
    sp_su = np.zeros(n, dtype=np.float64)

    # 4 moves (Surge +60, Surge -60, Sway +60, Sway -60) + returns
    moves = [
        (1000, 1, +60.0, 500),   # Surge +60 in 0.5 s -> return at 2200
        (3800, 1, -60.0, 400),   # Surge -60 in 0.4 s -> return at 4900
        (6800, 2, +60.0, 500),   # Sway +60 in 0.5 s  -> return at 8000
        (9800, 2, -60.0, 400),   # Sway -60 in 0.4 s  -> return at 10900
    ]
    data[500:, _COL["state"]] = S_HOMED
    for k, (i0, ax, dist, dur_ms) in enumerate(moves, 1):
        arr_i = i0 + dur_ms
        ret_i = arr_i + 700
        ret_end = ret_i + 600
        u_p = np.linspace(0.0, 1.0, dur_ms)
        u_r = np.linspace(0.0, 1.0, 600)
        data[i0:arr_i, _COL["state"]] = S_MOVETGT
        data[arr_i:ret_i, _COL["state"]] = S_WAIT_COP
        data[ret_i:ret_end, _COL["state"]] = S_RETURN
        data[i0:ret_end, _COL["trial"]] = float(k)
        target = sp_su if ax == 1 else sp_sw
        target[i0:arr_i] = dist * _smoothstep(u_p)
        target[arr_i:ret_i] = dist
        target[ret_i:ret_end] = dist * (1.0 - _smoothstep(u_r))

    data[:, _COL["sp_sway"]] = sp_sw
    data[:, _COL["sp_surge"]] = sp_su

    # True physical platform position lags command by cmd_lag_ms
    phys_sw = np.zeros(n, dtype=np.float64)
    phys_su = np.zeros(n, dtype=np.float64)
    phys_sw[cmd_lag_ms:] = sp_sw[:-cmd_lag_ms]
    phys_su[cmd_lag_ms:] = sp_su[:-cmd_lag_ms]

    # Exact physical acceleration (m/s²)
    a_sw = np.gradient(np.gradient(phys_sw / 1000.0, dt), dt)
    a_su = np.gradient(np.gradient(phys_su / 1000.0, dt), dt)

    # Rotate [a_sw, a_su] into sensor [ai13, ai15] with mount_yaw_deg; ai14 pegged near +3.09 V rail!
    th = math.radians(mount_yaw_deg)
    s13 = math.cos(th) * a_sw + math.sin(th) * a_su
    s15 = -math.sin(th) * a_sw + math.cos(th) * a_su
    drift_v = (drift_mv_min / 1000.0) * (t / 60.0)
    data[:, _COL["ai13"]] = dc_bias_v[0] + sens_v_per_ms2 * s13 + 0.5 * drift_v + rng.normal(0.0, 0.0015, n)
    data[:, _COL["ai14"]] = dc_bias_v[1] + rng.normal(0.0, 0.002, n)  # railed!
    data[:, _COL["ai15"]] = dc_bias_v[2] + sens_v_per_ms2 * s15 + drift_v + rng.normal(0.0, 0.0015, n)

    # Pure unloaded plate-top inertial forces (N -> V via Bertec gains) on Right (ai1..6) and Left (ai7..12)
    gains = forces.GAINS
    for base_ch in ("ai1", "ai7"):
        i_ch = _COL[base_ch]
        data[:, i_ch + 0] = (plate_mass_kg_each * a_sw + rng.normal(0.0, 0.4, n)) / gains[0]
        data[:, i_ch + 1] = (plate_mass_kg_each * a_su + rng.normal(0.0, 0.4, n)) / gains[1]
        data[:, i_ch + 2] = rng.normal(0.0, 0.5, n) / gains[2]

    # Build realistic 100 Hz relay stream with 20 Hz (50 ms) staircase SDK pose lagging phys by pose_lag_ms!
    r_n = n // 10
    rel = np.zeros((r_n, len(relay.FIELDS)), dtype=np.float64)
    last_sw = 0.0
    last_su = 0.0
    for rk in range(r_n):
        sg_i = rk * 10
        rel[rk, _RCOL["t"]] = t[sg_i]
        rel[rk, _RCOL["sg_t"]] = t[sg_i]
        rel[rk, _RCOL["sg_state"]] = data[sg_i, _COL["state"]]
        rel[rk, _RCOL["sp_sway"]] = sp_sw[sg_i]
        rel[rk, _RCOL["sp_surge"]] = sp_su[sg_i]
        rel[rk, _RCOL["cmd_sway"]] = sp_sw[sg_i]
        rel[rk, _RCOL["cmd_surge"]] = sp_su[sg_i]
        if rk % 5 == 0:  # 20 Hz fresh poll!
            src_i = max(0, sg_i - pose_lag_ms)
            last_sw = phys_sw[src_i] + rng.normal(0.0, 0.05)
            last_su = phys_su[src_i] + rng.normal(0.0, 0.05)
        rel[rk, _RCOL["act_sway"]] = last_sw
        rel[rk, _RCOL["act_surge"]] = last_su
        rel[rk, _RCOL["dev_state"]] = 0x10
        rel[rk, _RCOL["read_err"]] = 0.0

    # Also store ZOH/interpolated pose_1khz_mm
    pose_1k = np.zeros((n, 3), dtype=np.float32)
    pose_1k[:, 0] = np.interp(t, rel[:, _RCOL["sg_t"]], rel[:, _RCOL["act_sway"]])
    pose_1k[:, 1] = np.interp(t, rel[:, _RCOL["sg_t"]], rel[:, _RCOL["act_surge"]])

    np.savez_compressed(
        path,
        t=t,
        seq=seq,
        host_t=t,
        data=data.astype(np.float32),
        fields=np.array(packet.FIELDS),
        cop_mm=np.full((n, 2), np.nan, dtype=np.float32),
        relay=rel.astype(np.float32),
        relay_fields=np.array(relay.FIELDS),
        relay_sg_seq=np.arange(0, n, 10, dtype=np.float64),
        cmd_1khz_mm=np.column_stack([sp_sw, sp_su, np.zeros(n)]).astype(np.float32),
        pose_1khz_mm=pose_1k,
        rpy_1khz_rad=np.zeros((n, 3), dtype=np.float32),
        dev_state_1khz=np.full(n, 0x10, dtype=np.int32),
        read_err_1khz=np.zeros(n, dtype=np.int32),
        meta_json=json.dumps({"name": "accel_cal_sweep"}),
    )


def _write_raw_bins_from_npz(npz_path: Path, state_bin: Path, relay_bin: Path) -> tuple[np.ndarray, np.ndarray]:
    with np.load(npz_path, allow_pickle=False) as z:
        data = z["data"].astype(np.float64)
        rel = z["relay"].astype(np.float64)
        rel_seq = z["relay_sg_seq"].astype(np.float64)

    sw = recorder.BinaryStreamWriter(state_bin, recorder.STATE_REC_DTYPE, flush_rows=5000)
    s_rec = np.zeros(len(data), dtype=recorder.STATE_REC_DTYPE)
    s_rec["host_t"] = data[:, _COL["t"]]
    for j, fname in enumerate(packet.FIELDS):
        s_rec[fname] = data[:, j]
    sw._fp.write(s_rec.tobytes())
    sw.rows_written += len(s_rec)
    sw.close()

    rw = recorder.BinaryStreamWriter(relay_bin, recorder.RELAY_REC_DTYPE, flush_rows=2000)
    r_rec = np.zeros(len(rel), dtype=recorder.RELAY_REC_DTYPE)
    r_rec["sg_seq"] = rel_seq
    for j, fname in enumerate(relay.FIELDS):
        r_rec[fname] = rel[:, j]
    rw._fp.write(r_rec.tobytes())
    rw.rows_written += len(r_rec)
    rw.close()
    return data, rel


class TestAccelCalibration(unittest.TestCase):
    def test_builtin_accel_cal_sweep_protocol_validates(self):
        sweep_path = REPO_ROOT / "experiments" / "accel_cal_sweep.json"
        self.assertTrue(sweep_path.is_file())
        name, trials, _ = protocol.load_full(sweep_path)
        self.assertEqual(name, "accel_cal_sweep")
        self.assertEqual(len(trials), 8)
        axes = {int(tr["axis"]) for tr in trials}
        self.assertEqual(axes, {1, 2})

    def test_double_integration_calibration_lag_plate_cancel_and_pre_post_check(self):
        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            pre_npz = td_p / "pre_cal.npz"
            post_ok_npz = td_p / "post_ok.npz"
            post_shifted_npz = td_p / "post_shifted.npz"

            _make_unloaded_cal_npz(pre_npz, mount_yaw_deg=25.0, pose_lag_ms=64, plate_mass_kg_each=9.0, seed=1)
            _make_unloaded_cal_npz(
                post_ok_npz, mount_yaw_deg=25.3, pose_lag_ms=64, plate_mass_kg_each=9.0,
                dc_bias_v=(1.308, 3.09, 1.490), seed=2,
            )
            _make_unloaded_cal_npz(post_shifted_npz, mount_yaw_deg=31.5, pose_lag_ms=64, plate_mass_kg_each=9.0, seed=3)

            pre = accel_cal.calibrate_from_npz(pre_npz)
            self.assertTrue(pre["unloaded"])
            self.assertEqual(pre["axes_excited"], ["surge", "sway"])
            # Railed ai14 automatically excluded; ai13 & ai15 kept
            self.assertEqual(pre["active_aux_channels"], ["ai13", "ai15"])
            self.assertEqual(pre["S_ms2_per_v"][0][1], 0.0)
            self.assertEqual(pre["S_ms2_per_v"][1][1], 0.0)
            # Recovers exact 64 ms pose lag (within ±2 ms) from 20 Hz staircase polls!
            self.assertAlmostEqual(pre["pose_lag_ms"], 64, delta=2)
            self.assertGreater(pre["pose_fit_r2"]["surge"], 0.99)
            self.assertGreater(pre["pose_fit_r2"]["sway"], 0.99)
            self.assertLess(pre["pose_fit_rms_mm"], 1.5)
            # Recovers apparent plate mass (~18 kg total for two 9 kg plate tops) and cancels >90% shear
            self.assertAlmostEqual(pre["apparent_plate_mass_kg"]["surge"], 18.0, delta=1.5)
            self.assertAlmostEqual(pre["apparent_plate_mass_kg"]["sway"], 18.0, delta=1.5)
            self.assertGreater(pre["plate_cancellation"]["Fy_N"]["reduction_pct"], 90.0)
            self.assertGreater(pre["plate_cancellation"]["Fx_N"]["reduction_pct"], 90.0)

            # Pre vs Post (stable mount, 0.3 deg) -> PASS
            post_ok = accel_cal.calibrate_from_npz(post_ok_npz)
            cmp_ok = accel_cal.compare_calibrations(pre, post_ok)
            self.assertEqual(cmp_ok["status"], "PASS")
            self.assertLess(cmp_ok["max_angle_shift_deg"], 1.0)
            self.assertLess(cmp_ok["cross_val_fy_rms_N"], 2.0)

            # Pre vs Post (rotated +6.5 deg) -> FAIL
            post_bad = accel_cal.calibrate_from_npz(post_shifted_npz)
            cmp_bad = accel_cal.compare_calibrations(pre, post_bad)
            self.assertEqual(cmp_bad["status"], "FAIL")
            self.assertAlmostEqual(cmp_bad["max_angle_shift_deg"], 6.5, delta=0.8)

            # Save JSON, apply compensation helper, and test CLI + PNG
            out_json = td_p / "accel_cal.json"
            out_png = td_p / "accel_cal_report.png"
            rc = accel_cal.main([str(pre_npz), "--post", str(post_ok_npz), "--out", str(out_json), "--png", str(out_png)])
            self.assertEqual(rc, 0)
            self.assertTrue(out_json.is_file() and out_json.stat().st_size > 200)
            self.assertTrue(out_png.is_file() and out_png.stat().st_size > 5000)

            loaded_cal = accel_cal.load_calibration_json(out_json)
            with np.load(post_ok_npz, allow_pickle=False) as z:
                comp = accel_cal.apply_plate_inertial_compensation(
                    z["data"], {str(f): i for i, f in enumerate(z["fields"])}, loaded_cal
                )
            raw_rms = float(np.sqrt(np.mean(comp["F_total_raw"][:, 1]**2)))
            comp_rms = float(np.sqrt(np.mean(comp["F_total_comp"][:, 1]**2)))
            self.assertLess(comp_rms, raw_rms * 0.15)

    def test_raw_streams_live_sample_and_timestamped_lookup(self):
        self.assertTrue(accel_cal.is_calibration_protocol("accel_cal_sweep", None))
        self.assertTrue(accel_cal.is_calibration_protocol("custom", {"calibration_sweep": True}))
        self.assertFalse(accel_cal.is_calibration_protocol("predictability_2x2", {"name": "predictability_2x2"}))

        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            npz_path = td_p / "synth.npz"
            _make_unloaded_cal_npz(npz_path, mount_yaw_deg=25.0, pose_lag_ms=64, plate_mass_kg_each=9.0, seed=11)

            state_bin = td_p / "state_stream.bin"
            relay_bin = td_p / "relay_stream.bin"
            data, _ = _write_raw_bins_from_npz(npz_path, state_bin, relay_bin)

            cal = accel_cal.calibrate_from_raw_streams(state_bin, relay_bin, sg_t_start=0.5, sg_t_end=13.5)
            self.assertAlmostEqual(cal["pose_lag_ms"], 64, delta=2)
            self.assertGreater(cal["pose_fit_r2"]["surge"], 0.99)
            self.assertGreater(cal["plate_cancellation"]["Fy_N"]["reduction_pct"], 90.0)

            # Live per-sample computation cancels inertial plate shear to near 0 N
            # Pick a sample right in the middle of the first surge move (i=1120)
            row = data[1120]
            pkt = packet.State(*[float(v) for v in row])
            base_v = [float(np.median(data[:400, _COL[c]])) for c in accel_cal.AUX_CHANNELS]
            a_sw, a_su, fx_c, fy_c = accel_cal.compute_live_calibrated_sample(pkt, cal, base_v)
            raw_fy = (pkt.ai2 + pkt.ai8) * float(forces.GAINS[1])
            self.assertGreater(abs(a_su), 0.2)
            self.assertLess(abs(fy_c), abs(raw_fy) * 0.25)

            # Timestamped lookup orders oldest -> newest
            f1 = accel_cal.save_calibration_json(cal, td_p / "accel_cal_20261216_090000.json")
            time.sleep(0.02)
            f2 = accel_cal.save_calibration_json(cal, td_p / "accel_cal_20261216_093000.json")
            found = accel_cal.find_calibration_jsons(td_p)
            self.assertEqual([p.name for p in found], [f1.name, f2.name])

    def test_session_live_cal_accel_interlock_autosave_and_pre_post(self):
        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            npz_path = td_p / "synth.npz"
            _make_unloaded_cal_npz(npz_path, mount_yaw_deg=20.0, pose_lag_ms=52, plate_mass_kg_each=9.0, seed=7)
            state_bin = td_p / "state_stream.bin"
            relay_bin = td_p / "relay_stream.bin"
            _write_raw_bins_from_npz(npz_path, state_bin, relay_bin)

            demo_path = REPO_ROOT / "experiments" / "demo_surge.json"
            demo_name, demo_trials, demo_spec = protocol.load_full(demo_path)

            def _make_pkt(state_code, cur_trials, t_val, fz_n=0.0):
                vals = {f: 0.0 for f in packet.FIELDS}
                vals.update({
                    "magic": packet.MAGIC, "version": packet.VERSION, "t": float(t_val),
                    "state": float(state_code), "trial": 1.0,
                    "n_trials": float(len(cur_trials)), "n_loaded": float(len(cur_trials)),
                    "n_rejected": 0.0, "table_sum": command.table_sum(cur_trials), "host_ok": 1.0,
                    "fz_total": float(fz_n),
                    "ai3": float(fz_n) * 0.5 / float(forces.GAINS[2]),
                    "ai9": float(fz_n) * 0.5 / float(forces.GAINS[2]),
                    "ai13": 1.30, "ai14": 3.09, "ai15": 1.48,
                })
                return packet.State(*[vals[f] for f in packet.FIELDS])

            rx = SimpleNamespace(
                last=_make_pkt(S_IDLE, demo_trials, 0.5, fz_n=740.0),
                bad=0,
                sock=SimpleNamespace(getsockname=lambda: ("0.0.0.0", 25000)),
            )
            cmd = SimpleNamespace(start_flag=False)
            tq: queue.SimpleQueue = queue.SimpleQueue()
            out_root = td_p / "expt_out"
            session = run_expt.Session(
                rx, cmd, demo_trials, False, False,
                protocol_name=demo_name,
                protocol_path=demo_path,
                protocol_spec=demo_spec,
                trial_queue=tq,
                subject={"name": "S07"},
                wake_motion=False,
                no_audio=True,
                state_bin_path=state_bin,
                relay_bin_path=relay_bin,
                base_out_dir=out_root,
                date_str="2026-12-16",
                cal_flush_wait_s=0.0,
            )

            # 1. Empty-plate safety interlock blocks Cal Accel when participant is standing on plates (740 N)
            ok, msg = session.start_accel_cal()
            self.assertFalse(ok)
            self.assertIn("empty force plates", msg.lower())
            self.assertEqual(session.protocol_name, demo_name)

            # 2. Unloaded plates -> Cal Accel via dashboard command queue runs, saves JSON+PNG, restores demo_surge!
            rx.last = _make_pkt(S_IDLE, demo_trials, 0.5, fz_n=0.0)
            cq: queue.SimpleQueue = queue.SimpleQueue()
            cq.put("cal_accel")
            run_expt.drain_commands(cq, session)
            self.assertEqual(session.protocol_name, "accel_cal_sweep")
            self.assertTrue(session._cal_auto_start_pending)

            # Speedgoat confirms accel_cal_sweep table -> poll() auto-starts it!
            cal_trials = list(session.trials)
            rx.last = _make_pkt(S_IDLE, cal_trials, 0.6, fz_n=0.0)
            session.poll()
            self.assertTrue(cmd.start_flag)
            self.assertTrue(session.started)

            # Sweep runs and hits S_DONE -> triggers immediate live calibration!
            rx.last = _make_pkt(S_MOVETGT, cal_trials, 1.0, fz_n=0.0)
            session.poll()
            rx.last = _make_pkt(S_DONE, cal_trials, 13.5, fz_n=0.0)
            session.poll()
            self.assertIsNotNone(session._cal_thread)
            session._cal_thread.join(timeout=10.0)
            session.poll()

            subj_dir = out_root / "2026-12-16_S07"
            cal_jsons = accel_cal.find_calibration_jsons(subj_dir)
            self.assertEqual(len(cal_jsons), 1)
            self.assertTrue(cal_jsons[0].with_suffix(".png").is_file())
            self.assertIsNotNone(session.active_accel_cal)
            self.assertEqual(session.accel_cal_status["status"], "OK")
            self.assertAlmostEqual(session.accel_cal_status["pose_lag_ms"], 52, delta=2)
            # Restored original protocol automatically!
            self.assertEqual(session.protocol_name, demo_name)

            # 3. Second (post-experiment) Cal Accel automatically compares against pre-cal -> PASS!
            rx.last = _make_pkt(S_IDLE, demo_trials, 0.5, fz_n=0.0)
            ok2, _ = session.start_accel_cal()
            self.assertTrue(ok2)
            rx.last = _make_pkt(S_IDLE, cal_trials, 0.6, fz_n=0.0)
            session.poll()
            rx.last = _make_pkt(S_MOVETGT, cal_trials, 1.0, fz_n=0.0)
            session.poll()
            rx.last = _make_pkt(S_DONE, cal_trials, 13.5, fz_n=0.0)
            session.poll()
            session._cal_thread.join(timeout=10.0)
            session.poll()

            cal_jsons2 = accel_cal.find_calibration_jsons(subj_dir)
            self.assertEqual(len(cal_jsons2), 2)
            self.assertEqual(session.accel_cal_status["status"], "PASS")
            post_saved = accel_cal.load_calibration_json(cal_jsons2[-1])
            self.assertEqual(post_saved["pre_vs_post"]["status"], "PASS")

            # 4. Dashboard payload & command validation
            ui = session.ui_state()
            payload = dashboard.build_payload(rx, None, **ui)
            decoded = json.loads(json.dumps(payload, allow_nan=False))
            self.assertEqual(decoded["summary"]["accel_cal"]["status"], "PASS")
            cmds_seen: list[str] = []
            srv = dashboard.DashboardServer(rx, on_command=cmds_seen.append, open_window=False, bind=False)
            self.assertTrue(srv.handle_command("cal_accel"))
            self.assertEqual(cmds_seen, ["cal_accel"])

    def test_continuous_drift_removal_and_standalone_compensate_forces(self):
        import importlib.util

        spec = importlib.util.spec_from_file_location(
            "compensate_forces_standalone", REPO_ROOT / "examples" / "compensate_forces.py"
        )
        mod = importlib.util.module_from_spec(spec)
        assert spec is not None and spec.loader is not None
        spec.loader.exec_module(mod)

        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            cal_npz = td_p / "cal.npz"
            drift_npz = td_p / "drifting_session.npz"
            _make_unloaded_cal_npz(cal_npz, mount_yaw_deg=15.0, pose_lag_ms=10, plate_mass_kg_each=9.0, drift_mv_min=0.0, seed=5)
            # Heavy +300 mV/min thermal drift (70 mV over 14 s!)
            _make_unloaded_cal_npz(drift_npz, mount_yaw_deg=15.0, pose_lag_ms=10, plate_mass_kg_each=9.0, drift_mv_min=300.0, seed=6)

            cal = accel_cal.calibrate_from_npz(cal_npz)
            cal_json = accel_cal.save_calibration_json(cal, td_p / "accel_cal_20261216_150000.json")

            with np.load(drift_npz, allow_pickle=False) as z:
                fields = [str(f) for f in z["fields"]]
                col = {f: i for i, f in enumerate(fields)}
                t = z["t"].astype(np.float64)
                data = z["data"].astype(np.float64)

            comp_static = accel_cal.apply_plate_inertial_compensation(data, col, cal, t=t, track_drift=False, lp_hz=30.0)
            comp_drift = accel_cal.apply_plate_inertial_compensation(data, col, cal, t=t, track_drift=True, lp_hz=30.0)
            standalone = mod.compensate_session(drift_npz, cal_json, track_drift=True, lp_hz=30.0)

            # Static median leaves a big baseline error under 300 mV/min drift; continuous tracking eliminates it!
            rms_static = float(np.sqrt(np.mean(comp_static["F_total_comp"][:, 1]**2)))
            rms_drift = float(np.sqrt(np.mean(comp_drift["F_total_comp"][:, 1]**2)))
            self.assertLess(rms_drift, rms_static * 0.4)
            self.assertLess(rms_drift, 1.5)

            # Standalone script matches accel_cal to machine precision
            np.testing.assert_allclose(standalone["F_total_comp"], comp_drift["F_total_comp"], atol=1e-9)
            np.testing.assert_allclose(standalone["accel_ms2"], comp_drift["accel_ms2"], atol=1e-9)
            np.testing.assert_allclose(standalone["accel_baseline_v"], comp_drift["accel_baseline_v"], atol=1e-9)


if __name__ == "__main__":
    unittest.main()
