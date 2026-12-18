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

from uofc_hexa.expt import (
    accel_cal,
    command,
    dashboard,
    forces,
    packet,
    protocol,
    recorder,
    relay,
    relay_worker,
    run_expt,
    shm_bus,
)
from uofc_hexa.expt.fsm import S_DONE, S_HOMED, S_IDLE, S_MOVETGT, S_RETURN, S_WAIT_COP

REPO_ROOT = Path(__file__).resolve().parents[1]
_COL = {f: i for i, f in enumerate(packet.FIELDS)}
_RCOL = {f: i for i, f in enumerate(relay.FIELDS)}


def _smoothstep(u: np.ndarray) -> np.ndarray:
    uc = np.clip(u, 0.0, 1.0)
    return uc**3 * (10.0 - 15.0 * uc + 6.0 * uc**2)


def _rot3(yaw_deg: float, pitch_deg: float, roll_deg: float) -> np.ndarray:
    cy, sy = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    cp, sp = math.cos(math.radians(pitch_deg)), math.sin(math.radians(pitch_deg))
    cr, sr = math.cos(math.radians(roll_deg)), math.sin(math.radians(roll_deg))
    rz = np.array([[cy, sy, 0.0], [-sy, cy, 0.0], [0.0, 0.0, 1.0]])
    ry = np.array([[cp, 0.0, -sp], [0.0, 1.0, 0.0], [sp, 0.0, cp]])
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, sr], [0.0, -sr, cr]])
    return rx @ ry @ rz


def _make_unloaded_cal_npz(
    path: Path,
    *,
    mount_yaw_deg: float = 25.0,
    mount_pitch_deg: float = 0.0,
    mount_roll_deg: float = 0.0,
    include_heave: bool = False,
    sens_v_per_ms2: float = 0.040,
    pose_lag_ms: int = 64,
    cmd_lag_ms: int = 40,
    plate_mass_kg_each: float = 9.0,
    dc_bias_v: tuple[float, float, float] | None = None,
    drift_mv_min: float = 12.0,
    wiggle_rattle_g: float = 0.0,
    wiggle_ring_g: float = 0.0,
    wiggle_slip_deg: float = 0.0,
    seed: int = 42,
) -> None:
    """Synthesize a realistic 1 kHz unloaded calibration sweep (2D or 3D with heave) + optional loose-mount artifacts."""
    rng = np.random.default_rng(seed)
    dt = 0.001
    heave_offset = 7000 if include_heave else 0
    n = 14000 + heave_offset
    t = np.arange(n, dtype=np.float64) * dt
    seq = np.arange(n, dtype=np.float64)

    if dc_bias_v is None:
        dc_bias_v = (0.90, 0.92, 1.32) if include_heave else (1.30, 3.09, 1.48)

    data = np.zeros((n, len(packet.FIELDS)), dtype=np.float64)
    data[:, _COL["magic"]] = packet.MAGIC
    data[:, _COL["version"]] = packet.VERSION
    data[:, _COL["seq"]] = seq
    data[:, _COL["t"]] = t
    data[:, _COL["state"]] = S_IDLE

    sp_sw = np.zeros(n, dtype=np.float64)
    sp_su = np.zeros(n, dtype=np.float64)
    cmd_hv = np.zeros(n, dtype=np.float64)

    # Optional host-side vertical heave sweep during IDLE right before the horizontal sweep
    if include_heave:
        t_hv_start = 0.30
        for i in range(n):
            el = t[i] - t_hv_start
            if 0.0 <= el <= relay_worker.CAL_HEAVE_DURATION_S:
                cmd_hv[i] = relay_worker.cal_heave_sweep_mm(el)

    # 4 horizontal moves (Surge +60, Surge -60, Sway +60, Sway -60) + returns
    moves = [
        (heave_offset + 1000, 1, +60.0, 500),
        (heave_offset + 3800, 1, -60.0, 400),
        (heave_offset + 6800, 2, +60.0, 500),
        (heave_offset + 9800, 2, -60.0, 400),
    ]
    data[heave_offset + 500:, _COL["state"]] = S_HOMED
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
    phys_hv = np.zeros(n, dtype=np.float64)
    phys_sw[cmd_lag_ms:] = sp_sw[:-cmd_lag_ms]
    phys_su[cmd_lag_ms:] = sp_su[:-cmd_lag_ms]
    phys_hv[cmd_lag_ms:] = cmd_hv[:-cmd_lag_ms]

    # Exact physical acceleration (m/s²)
    a_sw = np.gradient(np.gradient(phys_sw / 1000.0, dt), dt)
    a_su = np.gradient(np.gradient(phys_su / 1000.0, dt), dt)
    a_hv = np.gradient(np.gradient(phys_hv / 1000.0, dt), dt)

    # Optional loose-mount artifacts (38 Hz rattle during moves, 28 Hz post-stop ringing, mid-sweep tilt slip)
    rattle_mask = (np.abs(a_sw) + np.abs(a_su) + np.abs(a_hv)) > 0.15
    if wiggle_rattle_g > 0.0:
        rattle_sig = wiggle_rattle_g * 9.80665 * np.sin(2.0 * math.pi * 38.0 * t) * rattle_mask
        a_sw = a_sw + rattle_sig
        a_su = a_su + rattle_sig
        if include_heave:
            a_hv = a_hv + rattle_sig

    if wiggle_ring_g > 0.0:
        # Add persistent post-stop vibration across moves
        for i0, _ax, _dist, dur_ms in moves:
            stop_i = i0 + dur_ms
            ring_sl = slice(stop_i, min(n, stop_i + 650))
            tr = np.arange(ring_sl.stop - ring_sl.start) * dt
            ring = wiggle_ring_g * 9.80665 * np.exp(-tr / 0.6) * np.sin(2.0 * math.pi * 28.0 * tr)
            a_sw[ring_sl] += ring
            a_su[ring_sl] += ring

    drift_v = (drift_mv_min / 1000.0) * (t / 60.0)
    if include_heave:
        R = _rot3(mount_yaw_deg, mount_pitch_deg, mount_roll_deg)
        a_sens = np.column_stack([a_sw, a_su, a_hv]) @ R.T
        for ch_i, ch_name in enumerate(("ai13", "ai14", "ai15")):
            data[:, _COL[ch_name]] = (
                dc_bias_v[ch_i]
                + sens_v_per_ms2 * a_sens[:, ch_i]
                + (0.5 + 0.25 * ch_i) * drift_v
                + rng.normal(0.0, 0.0012, n)
            )
    else:
        # Rotate [a_sw, a_su] into sensor [ai13, ai15] with mount_yaw_deg; ai14 pegged near +3.09 V rail!
        th = math.radians(mount_yaw_deg)
        s13 = math.cos(th) * a_sw + math.sin(th) * a_su
        s15 = -math.sin(th) * a_sw + math.cos(th) * a_su
        data[:, _COL["ai13"]] = dc_bias_v[0] + sens_v_per_ms2 * s13 + 0.5 * drift_v + rng.normal(0.0, 0.0015, n)
        data[:, _COL["ai14"]] = dc_bias_v[1] + rng.normal(0.0, 0.002, n)  # railed!
        data[:, _COL["ai15"]] = dc_bias_v[2] + sens_v_per_ms2 * s15 + drift_v + rng.normal(0.0, 0.0015, n)

    if wiggle_slip_deg > 0.0:
        # Permanent resting tilt shift right in the middle of move 2
        slip_i = moves[1][0] + 200
        step_v = sens_v_per_ms2 * 9.80665 * math.sin(math.radians(wiggle_slip_deg))
        data[slip_i:, _COL["ai13"]] += step_v

    # Pure unloaded plate-top inertial forces (N -> V via Bertec gains) on Right (ai1..6) and Left (ai7..12)
    gains = forces.GAINS
    for base_ch in ("ai1", "ai7"):
        i_ch = _COL[base_ch]
        data[:, i_ch + 0] = (plate_mass_kg_each * a_sw + rng.normal(0.0, 0.4, n)) / gains[0]
        data[:, i_ch + 1] = (plate_mass_kg_each * a_su + rng.normal(0.0, 0.4, n)) / gains[1]
        data[:, i_ch + 2] = ((plate_mass_kg_each * a_hv if include_heave else 0.0) + rng.normal(0.0, 0.5, n)) / (
            gains[2] * float(forces.FZ_SIGN)
        )

    # Build realistic 100 Hz relay stream with 20 Hz (50 ms) staircase SDK pose lagging phys by pose_lag_ms!
    r_n = n // 10
    rel = np.zeros((r_n, len(relay.FIELDS)), dtype=np.float64)
    last_sw = 0.0
    last_su = 0.0
    last_hv = 0.0
    for rk in range(r_n):
        sg_i = rk * 10
        rel[rk, _RCOL["t"]] = t[sg_i]
        rel[rk, _RCOL["sg_t"]] = t[sg_i]
        rel[rk, _RCOL["sg_state"]] = data[sg_i, _COL["state"]]
        rel[rk, _RCOL["sp_sway"]] = sp_sw[sg_i]
        rel[rk, _RCOL["sp_surge"]] = sp_su[sg_i]
        rel[rk, _RCOL["cmd_sway"]] = sp_sw[sg_i]
        rel[rk, _RCOL["cmd_surge"]] = sp_su[sg_i]
        rel[rk, _RCOL["cmd_heave"]] = cmd_hv[sg_i]
        if rk % 5 == 0:  # 20 Hz fresh poll!
            src_i = max(0, sg_i - pose_lag_ms)
            last_sw = phys_sw[src_i] + rng.normal(0.0, 0.05)
            last_su = phys_su[src_i] + rng.normal(0.0, 0.05)
            last_hv = phys_hv[src_i] + rng.normal(0.0, 0.05)
        rel[rk, _RCOL["act_sway"]] = last_sw
        rel[rk, _RCOL["act_surge"]] = last_su
        rel[rk, _RCOL["act_heave"]] = last_hv
        rel[rk, _RCOL["dev_state"]] = 0x10
        rel[rk, _RCOL["read_err"]] = 0.0

    # Also store ZOH/interpolated pose_1khz_mm
    pose_1k = np.zeros((n, 3), dtype=np.float32)
    pose_1k[:, 0] = np.interp(t, rel[:, _RCOL["sg_t"]], rel[:, _RCOL["act_sway"]])
    pose_1k[:, 1] = np.interp(t, rel[:, _RCOL["sg_t"]], rel[:, _RCOL["act_surge"]])
    pose_1k[:, 2] = np.interp(t, rel[:, _RCOL["sg_t"]], rel[:, _RCOL["act_heave"]])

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
        cmd_1khz_mm=np.column_stack([sp_sw, sp_su, cmd_hv]).astype(np.float32),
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

            # Save JSON, apply compensation helper, and test CLI + SVG
            out_json = td_p / "accel_cal.json"
            out_svg = td_p / "accel_cal_report.svg"
            rc = accel_cal.main([str(pre_npz), "--post", str(post_ok_npz), "--out", str(out_json), "--svg", str(out_svg)])
            self.assertEqual(rc, 0)
            self.assertTrue(out_json.is_file() and out_json.stat().st_size > 200)
            self.assertTrue(out_svg.is_file() and out_svg.stat().st_size > 5000)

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
            self.assertTrue(cal_jsons[0].with_suffix(".svg").is_file())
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

            # 4. Dashboard payload & command validation (including live compensated force-plate plotting!)
            ui = session.ui_state()
            payload_comp = dashboard.build_payload(rx, None, **ui)
            decoded = json.loads(json.dumps(payload_comp, allow_nan=False))
            self.assertEqual(decoded["summary"]["accel_cal"]["status"], "PASS")
            self.assertTrue(decoded["summary"]["compensate_forces"])
            self.assertTrue(decoded["summary"]["compensate_forces_active"])
            # Verify live subtraction actually cancels inertial Fy on a moving packet!
            with np.load(npz_path, allow_pickle=False) as z_mv:
                mv_row = z_mv["data"][1120]
            mv_pkt = packet.State(*[float(v) for v in mv_row])
            mv_rx = SimpleNamespace(last=mv_pkt, bad=0, received=100, lost=0, snapshot=lambda n: np.tile(mv_row, (5, 1)))
            p_raw = dashboard.build_payload(mv_rx, None, active_accel_cal=session.active_accel_cal, compensate_forces=False)
            p_cmp = dashboard.build_payload(mv_rx, None, active_accel_cal=session.active_accel_cal, compensate_forces=True)
            self.assertLess(abs(p_cmp["history"]["fy_r"][-1]), abs(p_raw["history"]["fy_r"][-1]) * 0.25)
            cmds_seen: list[str] = []
            srv = dashboard.DashboardServer(rx, on_command=cmds_seen.append, open_window=False, bind=False)
            srv.set_state(**ui)
            self.assertTrue(srv.build_current_payload()["summary"]["compensate_forces_active"])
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

    def test_3d_tilted_heave_calibration_and_fz_compensation(self):
        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            pre_npz = td_p / "pre_3d.npz"
            post_ok_npz = td_p / "post_3d_ok.npz"
            post_tilted_npz = td_p / "post_3d_tilted.npz"

            # Arbitrary 3D tilted housing: yaw=25 deg, pitch=12 deg, roll=-8 deg
            _make_unloaded_cal_npz(
                pre_npz,
                include_heave=True,
                mount_yaw_deg=25.0,
                mount_pitch_deg=12.0,
                mount_roll_deg=-8.0,
                pose_lag_ms=20,
                plate_mass_kg_each=9.0,
                seed=101,
            )
            _make_unloaded_cal_npz(
                post_ok_npz,
                include_heave=True,
                mount_yaw_deg=25.2,
                mount_pitch_deg=12.1,
                mount_roll_deg=-8.2,
                pose_lag_ms=20,
                plate_mass_kg_each=9.0,
                seed=102,
            )
            _make_unloaded_cal_npz(
                post_tilted_npz,
                include_heave=True,
                mount_yaw_deg=25.0,
                mount_pitch_deg=18.5,  # +6.5 deg pitch shift!
                mount_roll_deg=-8.0,
                pose_lag_ms=20,
                plate_mass_kg_each=9.0,
                seed=103,
            )

            pre = accel_cal.calibrate_from_npz(pre_npz)
            self.assertEqual(pre["schema_version"], 2)
            self.assertEqual(pre["axes_excited"], ["heave", "surge", "sway"])
            self.assertEqual(pre["S_rows"], ["sway_ms2", "surge_ms2", "heave_ms2"])
            self.assertEqual(np.asarray(pre["S_ms2_per_v"]).shape, (3, 3))
            self.assertAlmostEqual(pre["pose_lag_ms"], 20, delta=2)
            for ax in ("sway", "surge", "heave"):
                self.assertGreater(pre["pose_fit_r2"][ax], 0.99)
                self.assertAlmostEqual(pre["apparent_plate_mass_kg"][ax], 18.0, delta=2.0)
            # Cancels >85% of Fx, Fy, AND Fz plate inertia across all 12 3D moves!
            self.assertGreater(pre["plate_cancellation"]["Fx_N"]["reduction_pct"], 85.0)
            self.assertGreater(pre["plate_cancellation"]["Fy_N"]["reduction_pct"], 85.0)
            self.assertGreater(pre["plate_cancellation"]["Fz_N"]["reduction_pct"], 85.0)
            # Rigid tilted mount still passes orthogonality and mount health!
            self.assertEqual(pre["mount_health"]["status"], "OK")
            self.assertLess(pre["mount_health"]["metrics"]["orthogonality_err_deg"], 2.0)

            # Pre vs Post 3D comparison catches pitch shift even when yaw is unchanged!
            post_ok = accel_cal.calibrate_from_npz(post_ok_npz)
            cmp_ok = accel_cal.compare_calibrations(pre, post_ok)
            self.assertEqual(cmp_ok["status"], "PASS")
            self.assertIsNotNone(cmp_ok["cross_val_fz_rms_N"])
            self.assertLess(cmp_ok["cross_val_fz_rms_N"], 3.0)

            post_tilted = accel_cal.calibrate_from_npz(post_tilted_npz)
            cmp_bad = accel_cal.compare_calibrations(pre, post_tilted)
            self.assertEqual(cmp_bad["status"], "FAIL")
            self.assertGreater(cmp_bad["max_angle_shift_deg"], 5.0)

            # Compensation returns 3D accel_ms2 and cancels Fz during heave moves
            with np.load(post_ok_npz, allow_pickle=False) as z:
                comp = accel_cal.apply_plate_inertial_compensation(
                    z["data"], {str(f): i for i, f in enumerate(z["fields"])}, pre, t=z["t"]
                )
            self.assertEqual(comp["accel_ms2"].shape[1], 3)
            fz_raw_rms = float(np.sqrt(np.mean(comp["F_total_raw"][:4800, 2] ** 2)))
            fz_comp_rms = float(np.sqrt(np.mean(comp["F_total_comp"][:4800, 2] ** 2)))
            self.assertLess(fz_comp_rms, fz_raw_rms * 0.2)

            # 3D diagnostic plot & summary render cleanly
            out_svg = td_p / "cal_3d.svg"
            accel_cal.plot_calibration(pre, out_svg, post=post_ok, comparison=cmp_ok)
            self.assertTrue(out_svg.is_file() and out_svg.stat().st_size > 5000)
            summary = accel_cal.format_calibration_summary(pre, cmp_ok)
            self.assertIn("Plate Fz cancel", summary)
            self.assertIn("Mount health", summary)

    def test_loose_mount_wiggle_detector_flags_rattle_ring_and_slip(self):
        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            loose_npz = td_p / "loose_mount.npz"
            _make_unloaded_cal_npz(
                loose_npz,
                include_heave=True,
                mount_yaw_deg=15.0,
                mount_pitch_deg=5.0,
                pose_lag_ms=20,
                wiggle_rattle_g=0.25,
                wiggle_ring_g=0.14,
                wiggle_slip_deg=3.5,
                seed=77,
            )
            cal = accel_cal.calibrate_from_npz(loose_npz)
            mh = cal["mount_health"]
            self.assertEqual(mh["status"], "FAIL")
            self.assertGreater(mh["metrics"]["hf_rattle_ratio"], 1.0)
            self.assertGreater(mh["metrics"]["post_stop_ring_ratio"], 3.5)
            self.assertGreater(mh["metrics"]["mid_sweep_slip_deg"], 2.5)
            self.assertTrue(len(mh["issues"]) >= 2)
            self.assertTrue(any("MOUNT FAIL" in w for w in cal["warnings"]))

    def test_cal_heave_sweep_profile_and_shm_bus_handshake(self):
        # Verify smoothstep vertical calibration profile bounds and rest tails
        self.assertAlmostEqual(relay_worker.cal_heave_sweep_mm(-0.1), 0.0)
        self.assertAlmostEqual(relay_worker.cal_heave_sweep_mm(0.0), 0.0)
        self.assertAlmostEqual(relay_worker.cal_heave_sweep_mm(0.30), 0.0)  # pre-rest tail
        self.assertAlmostEqual(relay_worker.cal_heave_sweep_mm(relay_worker.CAL_HEAVE_DURATION_S), 0.0)
        ts = np.linspace(0.0, relay_worker.CAL_HEAVE_DURATION_S, 4101)
        vals = np.array([relay_worker.cal_heave_sweep_mm(float(x)) for x in ts])
        self.assertAlmostEqual(float(np.max(vals)), relay_worker.CAL_HEAVE_AMPLITUDE_MM, places=2)
        self.assertAlmostEqual(float(np.min(vals)), -relay_worker.CAL_HEAVE_AMPLITUDE_MM, places=2)
        # Final >=0.50 s is stationary at 0 mm for post-stop settling
        self.assertTrue(np.allclose(vals[ts >= relay_worker.CAL_HEAVE_DURATION_S - 0.50], 0.0, atol=1e-6))

        # Verify JSON-driven heave & calibration settings loader from experiments/accel_cal_sweep.json
        hv_cfg = relay_worker.load_cal_heave_config()
        self.assertTrue(hv_cfg["enabled"])
        self.assertAlmostEqual(hv_cfg["amplitude_mm"], 45.0)
        self.assertAlmostEqual(hv_cfg["hold_s"], 1.0)
        self.assertEqual(hv_cfg["move_durations_s"], [0.45, 0.30])
        cal_cfg = accel_cal.load_calibration_settings()
        self.assertEqual(cal_cfg["max_lag_ms"], 200)
        self.assertAlmostEqual(cal_cfg["compare_thresholds"]["max_angle_deg"], 1.5)
        self.assertAlmostEqual(cal_cfg["mount_health_thresholds"]["slip_fail_deg"], 2.5)

        # Verify custom JSON override works without touching code
        with tempfile.TemporaryDirectory() as td:
            custom_json = Path(td) / "custom_cal.json"
            custom_json.write_text(json.dumps({
                "heave_sweep": {"enabled": False, "amplitude_mm": 30.0, "hold_s": 1.25, "move_durations_s": [0.5]},
                "calibration_settings": {
                    "max_lag_ms": 120,
                    "compare_thresholds": {"max_angle_deg": 3.0},
                    "mount_health_thresholds": {"slip_fail_deg": 4.0},
                },
            }), encoding="utf-8")
            hv2 = relay_worker.load_cal_heave_config(custom_json)
            self.assertFalse(hv2["enabled"])
            self.assertAlmostEqual(hv2["amplitude_mm"], 30.0)
            self.assertAlmostEqual(hv2["hold_s"], 1.25)
            cs2 = accel_cal.load_calibration_settings(custom_json)
            self.assertEqual(cs2["max_lag_ms"], 120)
            self.assertAlmostEqual(cs2["compare_thresholds"]["max_angle_deg"], 3.0)
            self.assertAlmostEqual(cs2["mount_health_thresholds"]["slip_fail_deg"], 4.0)

        # Verify ShmBus wake_mode distinguishes normal wake (0) vs heave cal sweep (1)
        bus = shm_bus.ShmBus.create()
        try:
            view = shm_bus.ShmPoseView(bus)
            view.request_wake()
            self.assertEqual(bus.wake_mode, 0)
            self.assertEqual(bus.wake_req, 1)
            view.request_heave_cal()
            self.assertEqual(bus.wake_mode, 1)
            self.assertEqual(bus.wake_req, 2)
        finally:
            bus.close()
            bus.unlink()

    def test_mount_slip_ignores_non_quiet_heave_tail_and_catches_real_tilt_slip(self):
        """A deceleration tail / vertical Z transient on Move 1 must not cause MOUNT FAIL; real >=2.5 deg tilt must."""
        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            clean_npz = td_p / "heave_tail.npz"
            _make_unloaded_cal_npz(
                clean_npz,
                include_heave=True,
                mount_yaw_deg=28.0,
                mount_pitch_deg=0.5,
                mount_roll_deg=-0.5,
                pose_lag_ms=10,
                cmd_lag_ms=52,
                seed=201,
            )
            # Inject a strong vertical-only (ai15=heave in rot3) deceleration transient right at Move 1's post window
            # (mirroring real Move 1 soft-start heave settling), leaving horizontal channels quiet & unslipped.
            with np.load(clean_npz, allow_pickle=False) as z:
                payload = {k: z[k] for k in z.files}
            data = payload["data"].astype(np.float64)
            t = payload["t"].astype(np.float64)
            # Move 1 of heave sweep starts near t=0.80 s and ends ~1.25 s; disturb pre & post of Move 1 on Z only
            m_tail = (t >= 0.65) & (t <= 1.65)
            rng = np.random.default_rng(202)
            # High-variance Z oscillation (>80 mg) + -25 mV transient offset in the unlagged post window (1.45..1.55 s)
            data[m_tail, _COL["ai15"]] += rng.normal(0.0, 0.040, int(np.sum(m_tail)))
            data[(t >= 1.48) & (t <= 1.54), _COL["ai15"]] -= 0.025
            payload["data"] = data.astype(np.float32)
            np.savez_compressed(clean_npz, **payload)

            cal_ok = accel_cal.calibrate_from_npz(clean_npz)
            self.assertEqual(cal_ok["mount_health"]["status"], "OK")
            self.assertLess(cal_ok["mount_health"]["metrics"]["mid_sweep_slip_deg"], 0.5)
            self.assertFalse(any("MOUNT FAIL" in w for w in cal_ok["warnings"]))

            # Genuine mid-sweep horizontal tilt slip (2.8 deg) without rattle/ringing must still be caught as FAIL!
            slip_npz = td_p / "real_slip.npz"
            _make_unloaded_cal_npz(
                slip_npz,
                include_heave=True,
                mount_yaw_deg=28.0,
                mount_pitch_deg=0.5,
                pose_lag_ms=10,
                cmd_lag_ms=52,
                wiggle_slip_deg=2.8,
                seed=203,
            )
            cal_slip = accel_cal.calibrate_from_npz(slip_npz)
            self.assertEqual(cal_slip["mount_health"]["status"], "FAIL")
            self.assertGreater(cal_slip["mount_health"]["metrics"]["mid_sweep_slip_deg"], 2.5)
            self.assertTrue(any("MOUNT FAIL" in w for w in cal_slip["warnings"]))

    def test_describe_accel_alignment_3d_and_2d_horizontal(self):
        """Verify plain-English descriptions, unit vectors, sensitivities, pairwise angles & handedness."""
        # 1. Exact 3x3 calibration matching real session geometry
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
        al3 = accel_cal.describe_accel_alignment(cal_3d)
        self.assertTrue(al3["has_3d"])
        self.assertTrue(al3["right_handed"])
        self.assertAlmostEqual(al3["det"], 1.0, delta=0.02)
        self.assertEqual(al3["handedness"], "right-handed")
        self.assertEqual(set(al3["pairwise_angles_deg"].keys()), {"ai13_ai14", "ai13_ai15", "ai14_ai15"})
        for ang in al3["pairwise_angles_deg"].values():
            self.assertAlmostEqual(ang, 90.0, delta=1.5)

        c13, c14, c15 = al3["channels"]["ai13"], al3["channels"]["ai14"], al3["channels"]["ai15"]
        self.assertEqual(c13["orientation"], "horizontal")
        self.assertAlmostEqual(c13["sens_mv_per_g"], 398.2, delta=0.5)
        self.assertIn("ai13 (Red)", c13["description"])
        self.assertIn("+Surge (forward)", c13["description"])
        self.assertIn("28° right of forward", c13["description"])

        self.assertEqual(c14["orientation"], "vertical")
        self.assertAlmostEqual(c14["sens_mv_per_g"], 385.4, delta=0.5)
        self.assertIn("ai14 (Green)", c14["description"])
        self.assertIn("DOWN (−Heave)", c14["description"])

        self.assertEqual(c15["orientation"], "horizontal")
        self.assertAlmostEqual(c15["sens_mv_per_g"], 396.4, delta=0.5)
        self.assertIn("ai15 (Blue)", c15["description"])
        self.assertIn("−Sway (left)", c15["description"])
        self.assertIn("29° forward of left", c15["description"])

        # 2. 2x3 horizontal-only calibration (railed ai14 -> inferred vertical axis via cross product)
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
        al2 = accel_cal.describe_accel_alignment(cal_2d)
        self.assertFalse(al2["has_3d"])
        self.assertIsNone(al2["det"])
        self.assertIsNone(al2["right_handed"])
        self.assertEqual(set(al2["pairwise_angles_deg"].keys()), {"ai13_ai15"})
        self.assertAlmostEqual(al2["pairwise_angles_deg"]["ai13_ai15"], 90.0, delta=0.5)
        self.assertFalse(al2["channels"]["ai14"]["calibrated"])
        self.assertTrue(al2["channels"]["ai14"]["inferred"])
        self.assertIsNotNone(al2["channels"]["ai14"]["unit_vec"])
        self.assertAlmostEqual(abs(al2["channels"]["ai14"]["unit_vec"][2]), 1.0, delta=1e-3)
        self.assertIn("uncalibrated", al2["channels"]["ai14"]["description"])


if __name__ == "__main__":
    unittest.main()
