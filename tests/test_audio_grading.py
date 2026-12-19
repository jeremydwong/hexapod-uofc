"""Unit tests for voice cue engine, Kore voice generator CLI, trial cue scheduler, and post-trial grading."""
from __future__ import annotations

import base64
import contextlib
import io
import json
import math
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest import mock
import wave

import numpy as np

from uofc_hexa.expt import audio, forces, generate_voices, grading, packet
from uofc_hexa.expt.fsm import S_FAULT, S_HOMED, S_IDLE, S_MOVETGT, S_RETURN, S_WAIT_COP

_COL = {f: i for i, f in enumerate(packet.FIELDS)}
_AI0 = _COL["ai1"]


def _make_bertec_ai12(
    cop_x_mm: np.ndarray,
    cop_y_mm: np.ndarray,
    fz_right_n: np.ndarray,
    fz_left_n: np.ndarray,
) -> np.ndarray:
    """Invert forces.py equations so forces.combined_many(ai12) reproduces exact (Fz, CoP_x, CoP_y)."""
    n = len(cop_x_mm)
    ai = np.zeros((n, 12), dtype=float)
    # Place each plate's local CoP at (cop_x_mm, cop_y_mm) relative to platform center:
    # plate_cop_x = -My/Fz * 1000 + center_x  =>  My = -(cop_x - center_x)/1000 * Fz
    # plate_cop_y =  Mx/Fz * 1000 + center_y  =>  Mx =  (cop_y - center_y)/1000 * Fz
    gains = forces.GAINS
    fz_sign = forces.FZ_SIGN
    for plate_idx, (fz_arr, (cx, cy)) in enumerate(
        [(fz_right_n, forces.PLATE_CENTERS_MM[0]), (fz_left_n, forces.PLATE_CENTERS_MM[1])]
    ):
        base = plate_idx * 6
        mx_nm = ((cop_y_mm - cy) / 1000.0) * fz_arr
        my_nm = -((cop_x_mm - cx) / 1000.0) * fz_arr
        ai[:, base + 2] = (fz_arr * fz_sign) / gains[2]
        ai[:, base + 3] = mx_nm / gains[3]
        ai[:, base + 4] = my_nm / gains[4]
    return ai


def _make_trial_seg(
    *,
    onset_t: float = 10.0,
    pre_s: float = 0.6,
    move_s: float = 0.4,
    wait_s: float = 1.4,
    return_s: float = 0.5,
    peak_ap_mm: float = 15.0,
    peak_ml_mm: float = 0.0,
    peak_at_rel_s: float = 0.35,
    base_cop: tuple[float, float] = (5.0, 12.0),
    fz_right_base: float = 350.0,
    fz_left_base: float = 350.0,
    return_artifact_mm: float = 0.0,
    timed_out: bool = False,
    stable_need: float = 1.0,
    populate_states: bool = True,
    populate_seq: bool = True,
    drop_every_n: int | None = None,
    fz_modifier=None,
) -> tuple[np.ndarray, float, float]:
    """Synthesize a 1 kHz Speedgoat (N, K) packet array for one trial; returns (seg, arrival_t, return_t)."""
    dt = 0.001
    t_start = onset_t - pre_s
    arrival_t = onset_t + move_s
    return_t = arrival_t + wait_s
    t_end = return_t + return_s
    t = np.arange(t_start, t_end + 1e-9, dt)
    n = len(t)
    seg = np.zeros((n, len(packet.FIELDS)), dtype=float)
    seg[:, _COL["t"]] = t
    if populate_seq:
        seg[:, _COL["seq"]] = np.arange(1000, 1000 + n, dtype=float)
    seg[:, _COL["trial"]] = 1.0

    # Gaussian-shaped postural CoP response peaking at onset_t + peak_at_rel_s
    rel = t - onset_t
    pulse = np.where(rel >= 0.0, np.exp(-0.5 * ((rel - peak_at_rel_s) / 0.14) ** 2), 0.0)
    cop_x = base_cop[0] + peak_ml_mm * pulse
    cop_y = base_cop[1] + peak_ap_mm * pulse
    if return_artifact_mm != 0.0:
        cop_y = np.where(t >= return_t, base_cop[1] + return_artifact_mm, cop_y)

    fz_r = np.full(n, float(fz_right_base), dtype=float)
    fz_l = np.full(n, float(fz_left_base), dtype=float)
    if fz_modifier is not None:
        fz_r, fz_l = fz_modifier(rel, fz_r, fz_l)

    seg[:, _AI0:_AI0 + 12] = _make_bertec_ai12(cop_x, cop_y, fz_r, fz_l)
    seg[:, _COL["fz_total"]] = fz_r + fz_l
    seg[:, _COL["cop_x"]] = cop_x
    seg[:, _COL["cop_y"]] = cop_y

    if populate_states:
        st = np.full(n, S_HOMED, dtype=float)
        st[(t >= onset_t) & (t < arrival_t)] = S_MOVETGT
        st[(t >= arrival_t) & (t < return_t)] = S_WAIT_COP
        st[t >= return_t] = S_RETURN
        seg[:, _COL["state"]] = st
        seg[:, _COL["stable_need"]] = float(stable_need)
        wait_mask = st == S_WAIT_COP
        if np.any(wait_mask):
            wt = t[wait_mask] - arrival_t
            if timed_out:
                seg[wait_mask, _COL["stable_s"]] = np.minimum(wt, max(0.0, stable_need - 0.4))
            else:
                seg[wait_mask, _COL["stable_s"]] = np.minimum(wt, stable_need)

    if drop_every_n is not None and drop_every_n > 1:
        keep = (np.arange(n) % drop_every_n) != 0
        seg = seg[keep]

    return seg, arrival_t, return_t


class TestVoiceCueEngine(unittest.TestCase):
    def test_kore_wav_lookup_and_disabled_mode(self):
        with tempfile.TemporaryDirectory() as td:
            kore_dir = Path(td) / "kore"
            kore_dir.mkdir(parents=True)
            wav_bytes = audio._make_sine_wav_bytes(440.0, 40)
            (kore_dir / "forward.wav").write_bytes(wav_bytes)
            (kore_dir / "quiet_stance.wav").write_bytes(wav_bytes)

            played: list[Path] = []

            def _fake_play(p):
                played.append(Path(p))
                return True

            with mock.patch.object(audio, "play_wav_sync", side_effect=_fake_play):
                eng = audio.VoiceCueEngine(voice="kore", enabled=True, assets_dir=Path(td))
                t0 = time.monotonic()
                res1 = eng.speak("Forward", blocking=False)
                dt_ms = (time.monotonic() - t0) * 1000.0
                self.assertEqual(res1["source"], "kore_wav")
                self.assertEqual(res1["text"], "Forward")
                self.assertIn("ts_monotonic", res1)
                self.assertLess(dt_ms, 50.0)

                res2 = eng.speak("quiet_stance", blocking=True)
                self.assertEqual(res2["source"], "kore_wav")
                self.assertEqual(res2["text"], "Quiet stance")
                eng._queue.drain(timeout_s=2.0)

            self.assertEqual([p.name for p in played], ["forward.wav", "quiet_stance.wav"])

            # Flat WAV directly inside Documents/hexapod-audio/ is also resolved cleanly
            flat_wav = Path(td) / "excellent.wav"
            flat_wav.write_bytes(audio._make_sine_wav_bytes(880.0, 20))
            eng_flat = audio.VoiceCueEngine(voice="kore", enabled=True, assets_dir=Path(td))
            self.assertEqual(eng_flat.resolve_wav("Excellent"), flat_wav)

            # Default assets_dir points to <User Documents>/hexapod-audio
            from uofc_hexa.expt import protocol
            with mock.patch.object(protocol, "_resolve_documents_dir", return_value=Path(td) / "Docs"):
                self.assertEqual(audio.default_voices_dir(), Path(td) / "Docs" / "hexapod-audio")
                eng_def = audio.VoiceCueEngine(voice="kore", enabled=False)
                self.assertEqual(eng_def.assets_dir, Path(td) / "Docs" / "hexapod-audio")

            # Disabled engine must silently no-op
            played.clear()
            with mock.patch.object(audio, "play_wav_sync", side_effect=_fake_play):
                off = audio.VoiceCueEngine(voice="kore", enabled=False, assets_dir=Path(td))
                res_off = off.speak("Forward", blocking=True)
                self.assertEqual(res_off["source"], "disabled")
                self.assertEqual(res_off["text"], "Forward")
                self.assertEqual(played, [])

    def test_os_tts_fallback_caches_wav(self):
        with tempfile.TemporaryDirectory() as td:
            assets_dir = Path(td) / "assets"
            cache_dir = Path(td) / "cache"
            wav_bytes = audio._make_sine_wav_bytes(520.0, 30)
            synth_calls: list[str] = []
            play_calls: list[Path] = []

            def _fake_synth(text: str, out_wav: Path) -> bool:
                synth_calls.append(text)
                out_wav.parent.mkdir(parents=True, exist_ok=True)
                out_wav.write_bytes(wav_bytes)
                return True

            def _fake_play(p):
                play_calls.append(Path(p))
                return True

            with (
                mock.patch.object(audio, "_synthesize_os_tts_wav", side_effect=_fake_synth),
                mock.patch.object(audio, "play_wav_sync", side_effect=_fake_play),
            ):
                eng = audio.VoiceCueEngine(voice="kore", enabled=True, assets_dir=assets_dir, cache_dir=cache_dir)
                r1 = eng.speak("Custom balance cue", blocking=True)
                r2 = eng.speak("Custom balance cue", blocking=True)

            self.assertEqual(r1["source"], "os_tts")
            self.assertEqual(r2["source"], "os_tts")
            self.assertEqual(len(synth_calls), 1)  # Second call reused cached WAV
            self.assertEqual(len(play_calls), 2)

    def test_priority_queue_drops_stale_feedback(self):
        q = audio._AudioQueue(name="test-audio-q")
        gate = threading.Event()
        ran: list[str] = []

        # Hold worker busy on first task while we enqueue droppable feedback + urgent cue
        q.submit(lambda: (gate.wait(1.0), ran.append("blocker")), priority=0, droppable=False)
        time.sleep(0.02)
        q.submit(lambda: ran.append("stale_grade"), priority=1, droppable=True, max_age_s=5.0)
        # High-priority cue should purge queued droppable feedback immediately
        q.submit(lambda: ran.append("urgent_cue"), priority=0, droppable=False)
        gate.set()
        self.assertTrue(q.drain(timeout_s=2.0))
        self.assertEqual(ran, ["blocker", "urgent_cue"])
        self.assertGreaterEqual(q.dropped_count, 1)

    def test_direction_cue_for_trial(self):
        fn = audio.VoiceCueEngine.direction_cue_for_trial
        self.assertEqual(fn({"axis": "surge", "distance_mm": 60.0}), "Forward")
        self.assertEqual(fn({"axis": "surge", "distance_mm": -60.0}), "Backward")
        self.assertEqual(fn({"axis": 1.0, "distance_mm": 50.0}), "Forward")
        self.assertEqual(fn({"axis": "sway", "distance_mm": 40.0}), "Right")
        self.assertEqual(fn({"axis": "sway", "distance_mm": -40.0}), "Left")
        self.assertEqual(fn({"axis": 2, "distance_mm": -40.0}), "Left")
        self.assertEqual(fn({"axis": "surge", "distance_mm": 0.0}), "Quiet stance")
        self.assertEqual(fn({"axis": "surge", "distance_mm": 50.0, "trial_kind": "quiet_stance"}), "Quiet stance")

    def test_play_wav_sync_missing_never_raises_and_double_beep_wav_exact(self):
        self.assertFalse(audio.play_wav_sync(Path("/nonexistent/does_not_exist_12345.wav")))
        wav_bytes = audio._make_double_beep_wav_bytes(gap_s=0.5, freq1_hz=660.0, dur1_ms=110, freq2_hz=880.0, dur2_ms=130)
        with wave.open(io.BytesIO(wav_bytes), "rb") as wf:
            self.assertEqual(wf.getnchannels(), 1)
            self.assertEqual(wf.getsampwidth(), 2)
            rate = wf.getframerate()
            frames = np.frombuffer(wf.readframes(wf.getnframes()), dtype="<i2")
        # Exact total length: onset1(0) + gap(0.5s) + dur2(0.13s) = 0.630 s
        self.assertAlmostEqual(len(frames) / rate, 0.630, delta=0.002)
        # Beep 1 active around 50 ms, silence around 300 ms, beep 2 active around 560 ms
        self.assertGreater(int(np.max(np.abs(frames[int(0.03 * rate):int(0.08 * rate)]))), 1000)
        self.assertEqual(int(np.max(np.abs(frames[int(0.20 * rate):int(0.45 * rate)]))), 0)
        self.assertGreater(int(np.max(np.abs(frames[int(0.53 * rate):int(0.60 * rate)]))), 1000)


class TestTrialCueScheduler(unittest.TestCase):
    def test_two_beep_single_wav_and_honest_onset_timing(self):
        double_calls: list[tuple] = []
        spoken: list[str] = []

        class _MockVoice:
            def __init__(self):
                self._queue = audio._AudioQueue(name="test-sched-q")

            def speak(self, text, **kwargs):
                spoken.append(text)
                return {"text": text, "source": "kore_wav", "ts_monotonic": time.monotonic()}

        sched = audio.TrialCueScheduler(
            voice_engine=_MockVoice(),
            enabled=True,
            play_double_beep_fn=lambda *args: double_calls.append(args),
        )
        spec = {
            "axis": "surge",
            "distance_mm": 60.0,
            "random_s": 1.5,
            "beeps": 2,
            "beep_gap_s": 0.5,
            "voice_cue": "auto",
        }

        # Enter S_HOMED at t_state = 0.02, sg_t = 10.02 -> entry_sg_t = 10.00
        f0 = sched.on_state(S_HOMED, trial_idx=1, t_state=0.02, sg_t=10.02, trial_spec=spec)
        self.assertEqual([e["kind"] for e in f0], ["voice_cue", "beep_1"])
        self.assertEqual(spoken, ["Forward"])
        self.assertEqual(len(double_calls), 1)  # Single combined sample-exact WAV!
        self.assertAlmostEqual(double_calls[0][0], 0.5, places=6)
        self.assertAlmostEqual(f0[1]["entry_sg_t"], 10.0, places=6)
        self.assertAlmostEqual(f0[1]["sg_t_cmd"], 10.02, places=6)

        # Mid-gap: nothing new fires
        self.assertEqual(sched.on_state(S_HOMED, trial_idx=1, t_state=0.45, sg_t=10.45, trial_spec=spec), [])

        # Past beep_gap_s (0.02 + 0.50 = 0.52): beep_2 logged with sample-exact offset, no 2nd WAV spawn
        f2 = sched.on_state(S_HOMED, trial_idx=1, t_state=0.53, sg_t=10.53, trial_spec=spec)
        self.assertEqual([e["kind"] for e in f2], ["beep_2"])
        self.assertAlmostEqual(f2[0]["sg_t"], 10.52, places=6)
        self.assertAlmostEqual(f2[0]["sg_t_cmd"], 10.02, places=6)
        self.assertEqual(len(double_calls), 1)

        # Repeated poll in S_HOMED does not duplicate
        self.assertEqual(sched.on_state(S_HOMED, trial_idx=1, t_state=0.90, sg_t=10.90, trial_spec=spec), [])

        # Enter S_MOVETGT at sg_t = 11.72, t_state = 0.02 -> onset_sg_t = 11.70 (0.20 s gate delay!)
        self.assertEqual(sched.on_state(S_MOVETGT, trial_idx=1, t_state=0.02, sg_t=11.72, trial_spec=spec), [])
        self.assertEqual(len(sched.trial_timing), 1)
        tt = sched.trial_timing[0]
        self.assertAlmostEqual(tt["entry_sg_t"], 10.0, places=6)
        self.assertAlmostEqual(tt["onset_sg_t"], 11.7, places=6)
        self.assertAlmostEqual(tt["gate_delay_s"], 0.2, places=6)
        self.assertTrue(tt["gate_delayed"])
        self.assertAlmostEqual(tt["foreperiod_actual_s"], 11.7 - 10.52, places=6)

        # Events backfilled and strictly JSON-serializable
        for ev in sched.events:
            self.assertAlmostEqual(ev["onset_sg_t"], 11.7, places=6)
            self.assertAlmostEqual(ev["gate_delay_s"], 0.2, places=6)
        sched.record_grade_event(1, 13.5, "Excellent")
        dumped = json.dumps(sched.events, allow_nan=False)
        self.assertIn("Excellent", dumped)

        sched.reset()
        self.assertEqual(sched.events, [])
        self.assertEqual(sched.trial_timing, [])

    def test_beep_gap_clamped_inside_short_random_s(self):
        beeps: list[tuple[float, int]] = []
        sched = audio.TrialCueScheduler(enabled=True, play_beep_fn=lambda f, d: beeps.append((f, d)))
        spec = {"axis": "surge", "distance_mm": 50.0, "random_s": 0.4, "beeps": 2, "beep_gap_s": 0.5}
        f1 = sched.on_state(S_HOMED, 1, 0.0, 5.0, spec)
        self.assertEqual([e["kind"] for e in f1], ["beep_1"])
        # Clamped max_gap = 0.4 - 0.15 = 0.25 s
        self.assertEqual(sched.on_state(S_HOMED, 1, 0.20, 5.20, spec), [])
        f2 = sched.on_state(S_HOMED, 1, 0.26, 5.26, spec)
        self.assertEqual([e["kind"] for e in f2], ["beep_2"])
        self.assertEqual(len(beeps), 2)
        self.assertEqual(beeps[0][0], 660.0)
        self.assertEqual(beeps[1][0], 880.0)


class TestGenerateVoicesCLI(unittest.TestCase):
    def test_list_and_dry_run_without_network(self):
        with tempfile.TemporaryDirectory() as td:
            proto_path = Path(td) / "proto.json"
            proto_path.write_text(
                json.dumps({
                    "name": "test_proto",
                    "trials": [
                        {"axis": "surge", "distance_mm": 50, "voice_cue": "auto"},
                        {"axis": "surge", "distance_mm": -50, "voice_cue": "Brace for pull"},
                    ],
                }),
                encoding="utf-8",
            )
            out_dir = Path(td) / "voices_kore"

            buf_list = io.StringIO()
            with contextlib.redirect_stdout(buf_list):
                rc_list = generate_voices.main(["--list", "--out-dir", str(out_dir), "--protocol", str(proto_path)])
            self.assertEqual(rc_list, 0)
            list_text = buf_list.getvalue()
            for slug in ("forward", "backward", "left", "right", "quiet_stance", "excellent", "stepped", "brace_for_pull"):
                self.assertIn(slug, list_text)

            buf_dry = io.StringIO()
            with contextlib.redirect_stdout(buf_dry):
                rc_dry = generate_voices.main(["--dry-run", "--out-dir", str(out_dir), "--protocol", str(proto_path)])
            self.assertEqual(rc_dry, 0)
            self.assertIn("would_generate", buf_dry.getvalue())
            self.assertFalse(out_dir.exists())  # Dry-run creates no files

    def test_decode_tts_response_and_silence_trim(self):
        # 100 ms silence + 50 ms tone at 24 kHz
        rate = 24000
        silence = np.zeros(int(0.100 * rate), dtype="<i2")
        t = np.arange(int(0.050 * rate), dtype=float) / rate
        tone = (np.sin(2.0 * math.pi * 440.0 * t) * 12000.0).astype("<i2")
        pcm = np.concatenate([silence, tone]).tobytes()
        payload = {
            "candidates": [{
                "content": {
                    "parts": [{
                        "inlineData": {
                            "mimeType": "audio/L16;codec=pcm;rate=24000",
                            "data": base64.b64encode(pcm).decode("ascii"),
                        }
                    }]
                }
            }]
        }
        wav_bytes = generate_voices.decode_tts_response(payload)
        with wave.open(io.BytesIO(wav_bytes), "rb") as wf:
            self.assertEqual(wf.getframerate(), 24000)
            self.assertEqual(wf.getnchannels(), 1)
            dur_s = wf.getnframes() / wf.getframerate()
        # Trimmed ~100 ms silence down to ~8 ms pad + 50 ms tone ≈ 58 ms
        self.assertLess(dur_s, 0.080)
        self.assertGreater(dur_s, 0.045)

        req_body = generate_voices.build_tts_request_body("Forward", voice_name="Kore")
        self.assertEqual(req_body["generationConfig"]["responseModalities"], ["AUDIO"])
        self.assertEqual(req_body["generationConfig"]["speechConfig"]["voiceConfig"]["prebuiltVoiceConfig"]["voiceName"], "Kore")


class TestPostTrialGrading(unittest.TestCase):
    def test_excellent_good_fair_and_sway_scaling(self):
        # Surge (L_axis = 100 mm): 12 mm -> score ~88 (Excellent)
        seg_exc, arr_t, ret_t = _make_trial_seg(peak_ap_mm=12.0, wait_s=1.2)
        r_exc = grading.grade_trial_response(
            seg_exc, 10.0, arrival_sg_t=arr_t, return_sg_t=ret_t, trial_num=1,
            trial_spec={"axis": "surge", "distance_mm": 60.0},
        )
        self.assertEqual(r_exc["grade"], "Excellent")
        self.assertGreaterEqual(r_exc["score"], 80)
        self.assertFalse(r_exc["stepped"])
        self.assertEqual(r_exc["spoken_text"], "Excellent")
        self.assertAlmostEqual(r_exc["peak_cop_ap_mm"], 12.0, delta=0.5)

        # Surge: 35 mm -> score ~65 (Good)
        seg_good, arr_t, ret_t = _make_trial_seg(peak_ap_mm=35.0, wait_s=1.2)
        r_good = grading.grade_trial_response(
            seg_good, 10.0, arrival_sg_t=arr_t, return_sg_t=ret_t, trial_num=2,
            trial_spec={"axis": "surge", "distance_mm": 60.0},
        )
        self.assertEqual(r_good["grade"], "Good")
        self.assertTrue(55 <= r_good["score"] < 80)
        self.assertEqual(r_good["spoken_text"], "Good")

        # Surge: 60 mm -> score ~40 (Fair)
        seg_fair, arr_t, ret_t = _make_trial_seg(peak_ap_mm=60.0, wait_s=1.2)
        r_fair = grading.grade_trial_response(
            seg_fair, 10.0, arrival_sg_t=arr_t, return_sg_t=ret_t, trial_num=3,
            trial_spec={"axis": "surge", "distance_mm": 60.0},
        )
        self.assertEqual(r_fair["grade"], "Fair")
        self.assertLess(r_fair["score"], 55)
        self.assertEqual(r_fair["spoken_text"], "Fair")

        # Sway (L_axis = 60 mm): 30 mm ML excursion -> score ~50 (Fair), lower than 30 mm surge (~70 Good)
        seg_sway, arr_t, ret_t = _make_trial_seg(peak_ap_mm=0.0, peak_ml_mm=30.0, wait_s=1.2)
        r_sway = grading.grade_trial_response(
            seg_sway, 10.0, arrival_sg_t=arr_t, return_sg_t=ret_t, trial_num=4,
            trial_spec={"axis": "sway", "distance_mm": 40.0},
        )
        self.assertEqual(r_sway["l_axis_mm"], 60.0)
        self.assertEqual(r_sway["grade"], "Fair")
        self.assertAlmostEqual(r_sway["peak_cop_ml_mm"], 30.0, delta=0.5)

        # Strictly JSON-serializable
        json.dumps([r_exc, r_good, r_fair, r_sway], allow_nan=False)

    def test_dynamic_window_slow_move_and_excludes_return_artifact(self):
        # 100 mm @ 100 mm/s move takes ~1.9 s; peak occurs at 2.1 s (after fixed 1.5 s window!)
        # Huge 180 mm artifact during S_RETURN must NOT leak into the graded excursion.
        seg, arr_t, ret_t = _make_trial_seg(
            move_s=1.9,
            wait_s=1.5,
            peak_ap_mm=40.0,
            peak_at_rel_s=2.1,
            return_artifact_mm=180.0,
        )
        # Auto-detect arrival/return from seg states (no explicit arrival_sg_t/return_sg_t)
        res = grading.grade_trial_response(
            seg, 10.0, trial_num=5, trial_spec={"axis": "surge", "distance_mm": 100.0}
        )
        self.assertAlmostEqual(res["peak_cop_excursion_mm"], 40.0, delta=1.0)
        self.assertEqual(res["grade"], "Good")

    def test_timeout_caps_grade_at_fair(self):
        # Small 10 mm CoP excursion, but WAIT_COP timed out (stable_s < stable_need at RETURN)
        seg, arr_t, ret_t = _make_trial_seg(peak_ap_mm=10.0, wait_s=2.0, timed_out=True, stable_need=1.0)
        res = grading.grade_trial_response(
            seg, 10.0, arrival_sg_t=arr_t, return_sg_t=ret_t, trial_num=6,
            trial_spec={"axis": "surge", "distance_mm": 50.0},
        )
        self.assertTrue(res["timed_out"])
        self.assertEqual(res["grade"], "Fair")
        self.assertLess(res["score"], 55)

    def test_step_detection_single_plate_off_plate_and_brief_blip(self):
        # (a) Single-plate unload < max(20 N, 3% BW) for 60 ms -> Stepped
        def _single_step(rel, fz_r, fz_l):
            mask = (rel >= 0.30) & (rel < 0.36)
            fz_r = fz_r.copy()
            fz_l = fz_l.copy()
            fz_r[mask] = 5.0
            fz_l[mask] = 695.0  # total Fz stays ~700 N!
            return fz_r, fz_l

        seg_step1, arr_t, ret_t = _make_trial_seg(peak_ap_mm=20.0, fz_modifier=_single_step)
        r1 = grading.grade_trial_response(seg_step1, 10.0, arrival_sg_t=arr_t, return_sg_t=ret_t, trial_num=7)
        self.assertTrue(r1["stepped"])
        self.assertEqual(r1["grade"], "Stepped")
        self.assertLessEqual(r1["score"], 20)
        self.assertEqual(r1["spoken_text"], "Stepped")

        # (b) Foot landed off force plates: total Fz < 0.85 * BW for 140 ms -> Stepped
        def _off_plate(rel, fz_r, fz_l):
            mask = (rel >= 0.40) & (rel < 0.54)
            fz_r = fz_r.copy()
            fz_l = fz_l.copy()
            fz_r[mask] = 240.0
            fz_l[mask] = 240.0  # 480 N / 700 N = 0.686 < 0.85
            return fz_r, fz_l

        seg_step2, arr_t, ret_t = _make_trial_seg(peak_ap_mm=20.0, fz_modifier=_off_plate)
        r2 = grading.grade_trial_response(seg_step2, 10.0, arrival_sg_t=arr_t, return_sg_t=ret_t, trial_num=8)
        self.assertTrue(r2["stepped"])
        self.assertEqual(r2["grade"], "Stepped")
        self.assertLessEqual(r2["score"], 20)

        # (c) Brief 20 ms single-plate glitch (< 40 ms) must NOT false-trigger step
        def _brief_blip(rel, fz_r, fz_l):
            mask = (rel >= 0.30) & (rel < 0.32)
            fz_r = fz_r.copy()
            fz_r[mask] = 10.0
            return fz_r, fz_l

        seg_ok, arr_t, ret_t = _make_trial_seg(peak_ap_mm=15.0, fz_modifier=_brief_blip)
        r_ok = grading.grade_trial_response(seg_ok, 10.0, arrival_sg_t=arr_t, return_sg_t=ret_t, trial_num=9)
        self.assertFalse(r_ok["stepped"])
        self.assertEqual(r_ok["grade"], "Excellent")

    def test_unloaded_quiet_stance_and_invalid_cases(self):
        # Unloaded (< 100 N)
        seg_unloaded, arr_t, ret_t = _make_trial_seg(fz_right_base=20.0, fz_left_base=20.0)
        r_un = grading.grade_trial_response(seg_unloaded, 10.0, arrival_sg_t=arr_t, return_sg_t=ret_t, trial_num=10)
        self.assertEqual(r_un["grade"], "Unloaded")
        self.assertEqual(r_un["spoken_text"], "")
        self.assertFalse(r_un["stepped"])

        # Quiet stance (0 mm) -> Quiet stance, no spoken feedback
        seg_qs, arr_t, ret_t = _make_trial_seg(peak_ap_mm=5.0)
        r_qs = grading.grade_trial_response(
            seg_qs, 10.0, arrival_sg_t=arr_t, return_sg_t=ret_t, trial_num=11,
            trial_spec={"axis": "surge", "distance_mm": 0.0},
        )
        self.assertEqual(r_qs["grade"], "Quiet stance")
        self.assertEqual(r_qs["spoken_text"], "")

        # > 5% packet loss (drop every 10th packet = 10% loss) -> Invalid
        seg_loss, arr_t, ret_t = _make_trial_seg(peak_ap_mm=12.0, drop_every_n=10)
        r_loss = grading.grade_trial_response(seg_loss, 10.0, arrival_sg_t=arr_t, return_sg_t=ret_t, trial_num=12)
        self.assertEqual(r_loss["grade"], "Invalid")
        self.assertEqual(r_loss["spoken_text"], "")
        self.assertGreater(r_loss["packet_loss_pct"], 5.0)

        # Cut short by Stop / incomplete -> Invalid
        seg_cut, arr_t, ret_t = _make_trial_seg(peak_ap_mm=12.0)
        r_cut = grading.grade_trial_response(
            seg_cut, 10.0, arrival_sg_t=arr_t, return_sg_t=ret_t, trial_num=13,
            trial_spec={"axis": "surge", "distance_mm": 50.0, "incomplete": True},
        )
        self.assertEqual(r_cut["grade"], "Invalid")
        self.assertEqual(r_cut["spoken_text"], "")

        # Fault mid-trial -> Invalid
        seg_flt, arr_t, ret_t = _make_trial_seg(peak_ap_mm=12.0)
        seg_flt[seg_flt[:, _COL["t"]] >= 10.5, _COL["state"]] = S_FAULT
        r_flt = grading.grade_trial_response(seg_flt, 10.0, trial_num=14)
        self.assertEqual(r_flt["grade"], "Invalid")
        self.assertEqual(r_flt["spoken_text"], "")

    def test_grading_speed_under_5ms(self):
        seg, arr_t, ret_t = _make_trial_seg(peak_ap_mm=22.0)
        # Warm-up
        grading.grade_trial_response(seg, 10.0, arrival_sg_t=arr_t, return_sg_t=ret_t, trial_num=1)
        t0 = time.perf_counter()
        for _ in range(20):
            grading.grade_trial_response(seg, 10.0, arrival_sg_t=arr_t, return_sg_t=ret_t, trial_num=1)
        avg_ms = (time.perf_counter() - t0) * 1000.0 / 20.0
        self.assertLess(avg_ms, 5.0)

    def test_dimensionless_subject_scaling_modes_and_cumulative_summary(self):
        # Small person (150 cm -> L=90 mm) with 27 mm excursion == tall person (200 cm -> L=120 mm) with 36 mm
        seg_small, arr1, ret1 = _make_trial_seg(peak_ap_mm=27.0, wait_s=1.5, fz_right_base=260.0, fz_left_base=260.0)
        seg_tall, arr2, ret2 = _make_trial_seg(peak_ap_mm=36.0, wait_s=1.5, fz_right_base=440.0, fz_left_base=440.0)
        r_small = grading.grade_trial_response(
            seg_small, 10.0, arrival_sg_t=arr1, return_sg_t=ret1, trial_num=1,
            trial_spec={"axis": "surge", "distance_mm": 60.0},
            subject={"height_cm": 150.0},
            score_mode="cop",
        )
        r_tall = grading.grade_trial_response(
            seg_tall, 10.0, arrival_sg_t=arr2, return_sg_t=ret2, trial_num=2,
            trial_spec={"axis": "surge", "distance_mm": 60.0},
            subject={"height_cm": 200.0},
            score_mode="cop",
        )
        self.assertAlmostEqual(r_small["l_axis_mm"], 90.0, delta=0.1)
        self.assertAlmostEqual(r_tall["l_axis_mm"], 120.0, delta=0.1)
        self.assertAlmostEqual(r_small["cop_deviation_nd"], r_tall["cop_deviation_nd"], delta=0.01)
        self.assertEqual(r_small["score"], r_tall["score"])
        self.assertAlmostEqual(r_small["mass_kg"], 520.0 / 9.80665, delta=1.0)

        # Time-only mode scores fast return high even with larger CoP deviation, and slow return low
        seg_fast, af, rf = _make_trial_seg(peak_ap_mm=50.0, wait_s=1.1)
        seg_slow, as_, rs = _make_trial_seg(peak_ap_mm=10.0, wait_s=3.4)
        r_fast = grading.grade_trial_response(
            seg_fast, 10.0, arrival_sg_t=af, return_sg_t=rf, trial_num=3, score_mode="time"
        )
        r_slow = grading.grade_trial_response(
            seg_slow, 10.0, arrival_sg_t=as_, return_sg_t=rs, trial_num=4, score_mode="time"
        )
        self.assertGreater(r_fast["score"], 90)
        self.assertLess(r_slow["score"], 35)

        # Cumulative summary sums max CoP deviation and return time cleanly across valid trials
        summ = grading.summarize_trial_grades([r_small, r_tall, {"grade": "Invalid", "score": 0}])
        self.assertEqual(summ["n_graded"], 2)
        self.assertAlmostEqual(summ["sum_cop_deviation_mm"], r_small["peak_cop_excursion_mm"] + r_tall["peak_cop_excursion_mm"], delta=0.1)
        self.assertAlmostEqual(summ["sum_return_time_s"], r_small["t_settle_s"] + r_tall["t_settle_s"], delta=0.02)
        self.assertEqual(summ["mean_score"], float(r_small["score"]))

    def test_stationkeep_wait_cop_exit_grading_without_return(self):
        """Stationkeep trials exit WAIT_COP straight into Trial k+1 S_PRE_COP (no S_RETURN) and grade identically."""
        from uofc_hexa.expt.fsm import S_PRE_COP

        # Build a return_always segment, then replace S_RETURN samples with Trial 2 S_PRE_COP + huge CoP jump
        seg_ret, arr_t, ret_t = _make_trial_seg(
            onset_t=10.0, move_s=0.4, wait_s=1.4, return_s=0.5,
            peak_ap_mm=22.0, return_artifact_mm=160.0,
        )
        seg_sk = seg_ret.copy()
        after_mask = seg_sk[:, _COL["t"]] >= ret_t - 1e-9
        seg_sk[after_mask, _COL["state"]] = float(S_PRE_COP)
        seg_sk[after_mask, _COL["trial"]] = 2.0

        # Auto-detected markers match return_always identically (both trial_num=None and trial_num=1!)
        m_auto = grading.find_trial_markers(seg_sk, trial_num=None, onset_sg_t=10.0)
        m_tr1 = grading.find_trial_markers(seg_sk, trial_num=1)
        for m in (m_auto, m_tr1):
            self.assertAlmostEqual(m["onset_sg_t"], 10.0, delta=0.002)
            self.assertAlmostEqual(m["arrival_sg_t"], arr_t, delta=0.002)
            self.assertAlmostEqual(m["return_sg_t"], ret_t, delta=0.002)
            self.assertFalse(m["timed_out"])
            self.assertFalse(m["cut_short"])

        # Grades identically to return_always and excludes Trial 2's 160 mm artifact!
        g_ret = grading.grade_trial_response(seg_ret, 10.0, trial_num=1, trial_spec={"axis": "surge", "distance_mm": 60.0})
        g_sk = grading.grade_trial_response(seg_sk, 10.0, trial_num=1, trial_spec={"axis": "surge", "distance_mm": 60.0})
        self.assertEqual(g_sk["grade"], g_ret["grade"])
        self.assertEqual(g_sk["score"], g_ret["score"])
        self.assertAlmostEqual(g_sk["peak_cop_excursion_mm"], 22.0, delta=1.0)
        self.assertAlmostEqual(g_sk["t_settle_s"], g_ret["t_settle_s"], delta=0.005)

        # Stationkeep timeout (stable_s < stable_need at WAIT_COP exit into Trial 2 S_PRE_COP) -> Fair
        seg_to, _, ret_to = _make_trial_seg(
            onset_t=10.0, move_s=0.4, wait_s=2.0, return_s=0.4,
            peak_ap_mm=10.0, timed_out=True, stable_need=1.0,
        )
        after_to = seg_to[:, _COL["t"]] >= ret_to - 1e-9
        seg_to[after_to, _COL["state"]] = float(S_PRE_COP)
        seg_to[after_to, _COL["trial"]] = 2.0
        g_to = grading.grade_trial_response(seg_to, 10.0, trial_num=1, trial_spec={"axis": "surge", "distance_mm": 50.0})
        self.assertTrue(g_to["timed_out"])
        self.assertEqual(g_to["grade"], "Fair")

        # Verify TrialCueScheduler flushes droppable grade speech on S_HOMED entry before Beep 1
        flushed = []
        sched = audio.TrialCueScheduler(enabled=True, play_beep_fn=lambda f, d: None)
        orig_flush = sched._audio_queue.flush_droppable
        sched._audio_queue.flush_droppable = lambda: (flushed.append(True), orig_flush())[1]
        sched.on_state(S_HOMED, trial_idx=2, t_state=0.01, sg_t=12.01, trial_spec={"beeps": 1, "random_s": 1.0})
        self.assertEqual(len(flushed), 1)

    def test_win32_double_beep_never_uses_forbidden_snd_memory_async_and_direction_voice_cue(self):
        import types
        calls = []

        fake_winsound = types.SimpleNamespace(
            SND_MEMORY=4,
            SND_ASYNC=1,
            SND_FILENAME=131072,
        )

        def _play_sound(sound, flags):
            if (flags & fake_winsound.SND_MEMORY) and (flags & fake_winsound.SND_ASYNC):
                raise RuntimeError("Cannot play asynchronously from memory")
            calls.append((type(sound).__name__, flags))

        fake_winsound.PlaySound = _play_sound

        wav = audio._make_double_beep_wav_bytes(0.5)
        with tempfile.TemporaryDirectory() as td:
            cp = Path(td) / "dbeep.wav"
            with mock.patch.object(audio.sys, "platform", "win32"), mock.patch.dict("sys.modules", {"winsound": fake_winsound}):
                self.assertTrue(audio.play_wav_bytes_sync(wav, cache_path=cp, async_win=True))
                self.assertTrue(audio.play_wav_bytes_sync(wav, cache_path=cp, async_win=False))
                self.assertTrue(cp.is_file())
        # async_win=True -> SND_FILENAME|SND_ASYNC (str path); async_win=False -> SND_MEMORY (bytes)
        self.assertEqual(calls[0], ("str", fake_winsound.SND_FILENAME | fake_winsound.SND_ASYNC))
        self.assertEqual(calls[1], ("bytes", fake_winsound.SND_MEMORY))

        # Verify Builder's voice_cue="direction" maps to actual direction text ("Forward"/"Backward")
        spoken = []
        ve = mock.MagicMock()
        ve.speak.side_effect = lambda txt, **kw: spoken.append(txt)
        sched = audio.TrialCueScheduler(voice_engine=ve, enabled=True, play_double_beep_fn=lambda *a: None)
        sched.on_state(S_HOMED, trial_idx=1, t_state=0.01, sg_t=1.01,
                       trial_spec={"axis": "surge", "distance_mm": 60.0, "beeps": 2, "beep_gap_s": 0.5, "random_s": 1.0, "voice_cue": "direction"})
        self.assertEqual(spoken, ["Forward"])

    def test_multi_beep_3_and_4_beeps_wav_and_scheduler(self):
        # 4-beep WAV at 0.5 s gap: onset at 0.0, 0.5, 1.0, 1.5 s + final dur 130 ms = 1.630 s
        wav4 = audio._make_multi_beep_wav_bytes(n_beeps=4, gap_s=0.5, freq1_hz=660.0, dur1_ms=110, freq2_hz=880.0, dur2_ms=130)
        with wave.open(io.BytesIO(wav4), "rb") as wf:
            rate = wf.getframerate()
            frames = np.frombuffer(wf.readframes(wf.getnframes()), dtype="<i2")
        self.assertAlmostEqual(len(frames) / rate, 1.630, delta=0.002)
        for onset in (0.0, 0.5, 1.0, 1.5):
            seg = frames[int((onset + 0.03) * rate):int((onset + 0.08) * rate)]
            self.assertGreater(int(np.max(np.abs(seg))), 1000)
        # Quiet between beep 2 and beep 3 (~0.8 s)
        self.assertEqual(int(np.max(np.abs(frames[int(0.75 * rate):int(0.85 * rate)]))), 0)

        # TrialCueScheduler plays 1 single multi-beep WAV for 4 beeps and measures foreperiod from beep_4
        multi_calls = []
        with mock.patch.object(
            audio, "play_multi_beep_sync",
            side_effect=lambda n_beeps, gap_s, *a, **kw: (multi_calls.append((n_beeps, gap_s)), True)[1],
        ):
            sched = audio.TrialCueScheduler(enabled=True)
            tspec = {"axis": "surge", "distance_mm": 60.0, "beeps": 4, "beep_gap_s": 0.5, "random_s": 2.0, "post_beep_delay_s": 0.5}
            ev1 = sched.on_state(S_HOMED, trial_idx=1, t_state=0.01, sg_t=10.01, trial_spec=tspec)
            ev2 = sched.on_state(S_HOMED, trial_idx=1, t_state=0.51, sg_t=10.51, trial_spec=tspec)
            ev3 = sched.on_state(S_HOMED, trial_idx=1, t_state=1.01, sg_t=11.01, trial_spec=tspec)
            ev4 = sched.on_state(S_HOMED, trial_idx=1, t_state=1.51, sg_t=11.51, trial_spec=tspec)
            sched._audio_queue.drain(timeout_s=2.0)
            sched.on_state(S_MOVETGT, trial_idx=1, t_state=0.0, sg_t=12.01, trial_spec=tspec)

        all_ev = ev1 + ev2 + ev3 + ev4
        self.assertEqual([e["kind"] for e in all_ev], ["beep_1", "beep_2", "beep_3", "beep_4"])
        self.assertEqual(multi_calls, [(4, 0.5)])
        self.assertAlmostEqual(all_ev[-1]["sg_t"], 11.51, places=3)
        self.assertEqual(len(sched.trial_timing), 1)
        self.assertAlmostEqual(sched.trial_timing[0]["last_beep_sg_t"], 11.51, places=3)
        self.assertAlmostEqual(sched.trial_timing[0]["foreperiod_actual_s"], 0.50, places=3)


if __name__ == "__main__":
    unittest.main()
