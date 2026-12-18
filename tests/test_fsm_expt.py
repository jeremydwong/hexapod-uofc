"""Unit tests for the S_PRE_COP -> S_HOMED -> S_MOVETGT -> S_WAIT_COP -> S_RETURN FSM contract."""
from __future__ import annotations

from pathlib import Path
import unittest

from uofc_hexa.expt import audio, command, dashboard, live_view, packet
from uofc_hexa.expt.fsm import (
    FsmExpt,
    S_DONE,
    S_FAULT,
    S_HOMED,
    S_IDLE,
    S_MOVETGT,
    S_PRE_COP,
    S_RETURN,
    S_WAIT_COP,
    home_ok,
    in_kite,
    limits_for_home,
    load_trials,
)

REPO_ROOT = Path(__file__).resolve().parents[1]


def _trial(
    *,
    random_s: float = 2.0,
    axis: int = 1,
    distance_mm: float = 100.0,
    peak_speed_mm_s: float = 250.0,
    thresh_s: float = 1.0,
    radius_mm: float = 25.0,
    sd_mm: float = 10.0,
    max_wait_s: float = 5.0,
    return_mode: float = 0.0,
    start_sway_mm: float = 0.0,
    start_surge_mm: float = 0.0,
    min_pre_s: float = 0.0,
) -> dict[str, float]:
    return {
        "random_s": random_s,
        "axis": float(axis),
        "distance_mm": distance_mm,
        "peak_speed_mm_s": peak_speed_mm_s,
        "thresh_seconds_cop_stable": thresh_s,
        "cop_radius_mm": radius_mm,
        "cop_sd_mm": sd_mm,
        "max_wait_s": max_wait_s,
        "return_mode": float(return_mode),
        "start_sway_mm": float(start_sway_mm),
        "start_surge_mm": float(start_surge_mm),
        "min_pre_s": float(min_pre_s),
    }


def _step_for(
    fsm: FsmExpt,
    t0: float,
    dur_s: float,
    *,
    dt: float = 0.001,
    start: bool = True,
    host_ok: bool = True,
    cop_xy=(0.0, 0.0),
    fz_total: float = 700.0,
    stop_on_state: int | None = None,
):
    """Advance FSM in 1 kHz steps, returning (t_end, last_out, visited_states)."""
    steps = int(round(dur_s / dt))
    visited: list[int] = []
    out = None
    t = t0
    for i in range(steps):
        t = round(t0 + i * dt, 6)
        out = fsm.step(t, start=start, host_ok=host_ok, cop_xy=cop_xy, fz_total=fz_total)
        st = int(out["state"])
        if not visited or visited[-1] != st:
            visited.append(st)
        if stop_on_state is not None and st == stop_on_state:
            return round(t + dt, 6), out, visited
    return round(t0 + steps * dt, 6), out, visited


class TestFsmPreCopContract(unittest.TestCase):
    def test_state_metadata_includes_pre_cop(self) -> None:
        self.assertEqual(packet.STATES[S_PRE_COP], "PRE_COP")
        self.assertIn(S_PRE_COP, dashboard.STATE_ORDER)
        self.assertIn(S_PRE_COP, dashboard.STATE_COLORS)
        self.assertIn(S_PRE_COP, live_view.STATE_COLORS)
        # Logical order: IDLE -> PRE_COP -> HOMED
        self.assertLess(dashboard.STATE_ORDER.index(S_IDLE), dashboard.STATE_ORDER.index(S_PRE_COP))
        self.assertLess(dashboard.STATE_ORDER.index(S_PRE_COP), dashboard.STATE_ORDER.index(S_HOMED))

    def test_pre_beep1_waits_indefinitely_no_beeps_and_stop_aborts_cleanly(self) -> None:
        """Uncentred participant holds in S_PRE_COP indefinitely (> max_wait_s), no Beep 1 fires, Stop -> IDLE."""
        trial = _trial(random_s=1.5, thresh_s=1.0, radius_mm=25.0, max_wait_s=3.0)
        fsm = FsmExpt([trial], tare_s=0.1, cop_center_auto=False, cop_center_mm=(0.0, 0.0))
        sched = audio.TrialCueScheduler(enabled=True, play_double_beep_fn=lambda *_a, **_kw: None)

        # Tare cleanly at rest
        t, out, _ = _step_for(fsm, 0.0, 0.2, start=False, cop_xy=(0.0, 0.0))
        self.assertEqual(out["state"], S_IDLE)

        trial_spec = {**trial, "beeps": 2, "beep_gap_s": 0.5}
        # Start with participant way off-centre (60 mm > 25 mm radius) for 10 s (> 3x max_wait_s!)
        fired_events = []
        for i in range(10_000):
            cur_t = round(t + i * 0.001, 6)
            out = fsm.step(cur_t, start=True, host_ok=True, cop_xy=(60.0, 0.0), fz_total=700.0)
            if i % 50 == 0:
                fired_events.extend(
                    sched.on_state(int(out["state"]), int(out["trial"]), out["t_state"], cur_t, trial_spec)
                )
        t = round(t + 10.0, 6)

        self.assertEqual(out["state"], S_PRE_COP)
        self.assertEqual(out["stable_s"], 0.0)
        self.assertEqual(out["sp_surge"], 0.0)
        self.assertEqual(out["sp_sway"], 0.0)
        self.assertEqual(fired_events, [], "Beep 1 must NOT fire while waiting in S_PRE_COP")

        # Pressing Stop (start=False) exits cleanly to S_IDLE on the next step
        out_stop = fsm.step(t, start=False, host_ok=True, cop_xy=(60.0, 0.0), fz_total=700.0)
        self.assertEqual(out_stop["state"], S_IDLE)
        self.assertEqual(out_stop["sp_surge"], 0.0)
        self.assertEqual(out_stop["stable_s"], 0.0)

    def test_post_beep1_apa_unconstrained_fires_at_exact_random_s(self) -> None:
        """Once PRE_COP passes and Beep 1 fires in HOMED, huge CoP APA does NOT delay MOVETGT."""
        trial = _trial(random_s=1.5, thresh_s=0.5, radius_mm=25.0, max_wait_s=4.0)
        fsm = FsmExpt([trial], tare_s=0.1, cop_center_auto=False, cop_center_mm=(0.0, 0.0))
        sched = audio.TrialCueScheduler(enabled=True, play_double_beep_fn=lambda *_a, **_kw: None)

        t, _, _ = _step_for(fsm, 0.0, 0.2, start=False, cop_xy=(0.0, 0.0))
        # Enter PRE_COP and hold centred until S_HOMED
        t, out, visited = _step_for(fsm, t, 1.0, start=True, cop_xy=(0.0, 0.0), stop_on_state=S_HOMED)
        self.assertEqual(visited, [S_PRE_COP, S_HOMED])
        homed_entry_t = out["t"]
        self.assertAlmostEqual(homed_entry_t, 0.2 + 0.5, delta=0.01)

        # Fire Beep 1 on entering S_HOMED
        trial_spec = {**trial, "beeps": 2, "beep_gap_s": 0.5}
        beeps = sched.on_state(S_HOMED, 1, out["t_state"], out["t"], trial_spec)
        self.assertTrue(any(ev["kind"] == "beep_1" for ev in beeps))

        # Immediately after Beep 1, participant makes a huge 90 mm APA outside cop_radius_mm!
        t, out_move, visited_homed = _step_for(
            fsm, t, 2.5, start=True, cop_xy=(90.0, -40.0), fz_total=700.0, stop_on_state=S_MOVETGT
        )
        self.assertEqual(visited_homed, [S_HOMED, S_MOVETGT])
        self.assertTrue(int(out_move["events"]) & 1)
        # Foreperiod must equal random_s (1.5 s) with zero CoP gate delay!
        self.assertAlmostEqual(out_move["t"] - homed_entry_t, 1.5, delta=0.003)

        sched.on_state(S_MOVETGT, 1, out_move["t_state"], out_move["t"], trial_spec)
        self.assertEqual(len(sched.trial_timing), 1)
        self.assertFalse(sched.trial_timing[0]["gate_delayed"])
        self.assertAlmostEqual(sched.trial_timing[0]["gate_delay_s"], 0.0, delta=0.005)

    def test_wait_cop_still_holds_at_displaced_target_until_stable_or_max_wait(self) -> None:
        """S_WAIT_COP keeps safety gate at displaced target before S_RETURN."""
        trial = _trial(random_s=0.2, distance_mm=80.0, peak_speed_mm_s=200.0, thresh_s=0.5, max_wait_s=4.0)
        fsm = FsmExpt([trial], tare_s=0.1, cop_center_auto=False, cop_center_mm=(0.0, 0.0))

        t, _, _ = _step_for(fsm, 0.0, 0.2, start=False, cop_xy=(0.0, 0.0))
        t, out, _ = _step_for(fsm, t, 3.0, start=True, cop_xy=(0.0, 0.0), stop_on_state=S_WAIT_COP)
        self.assertEqual(out["state"], S_WAIT_COP)
        self.assertAlmostEqual(out["sp_surge"], 80.0, places=3)

        # Stay off-centre for 1.5 s -> MUST remain in S_WAIT_COP at displaced position
        t, out_hold, _ = _step_for(fsm, t, 1.5, start=True, cop_xy=(60.0, 0.0))
        self.assertEqual(out_hold["state"], S_WAIT_COP)
        self.assertAlmostEqual(out_hold["sp_surge"], 80.0, places=3)
        self.assertEqual(out_hold["stable_s"], 0.0)

        # Return CoP to centre and hold -> transitions to S_RETURN after thresh_s (0.5 s + filter settle)
        t, out_ret, visited = _step_for(fsm, t, 3.0, start=True, cop_xy=(0.0, 0.0), stop_on_state=S_RETURN)
        self.assertEqual(visited, [S_WAIT_COP, S_RETURN])
        self.assertTrue(int(out_ret["events"]) & 4)

    def test_multi_trial_sequence_visits_pre_cop_on_every_trial(self) -> None:
        trials = [
            _trial(random_s=0.3, distance_mm=60.0, thresh_s=0.3),
            _trial(random_s=0.3, distance_mm=-60.0, thresh_s=0.3),
        ]
        fsm = FsmExpt(trials, tare_s=0.1, cop_center_auto=False, cop_center_mm=(0.0, 0.0))

        t, _, _ = _step_for(fsm, 0.0, 0.2, start=False, cop_xy=(0.0, 0.0))
        per_trial_states: dict[int, list[int]] = {1: [], 2: []}
        out = None
        for i in range(15_000):
            cur_t = round(t + i * 0.001, 6)
            out = fsm.step(cur_t, start=True, host_ok=True, cop_xy=(0.0, 0.0), fz_total=700.0)
            st = int(out["state"])
            tr = int(out["trial"])
            if st == S_DONE:
                break
            if not per_trial_states[tr] or per_trial_states[tr][-1] != st:
                per_trial_states[tr].append(st)

        self.assertEqual(out["state"], S_DONE)
        expected = [S_PRE_COP, S_HOMED, S_MOVETGT, S_WAIT_COP, S_RETURN]
        self.assertEqual(per_trial_states[1], expected)
        self.assertEqual(per_trial_states[2], expected)

    def test_unloaded_and_quiet_stance_bypass_pre_cop_immediately(self) -> None:
        # 1. Unloaded (fz = 0 N): PRE_COP passes on the very first step
        trial = _trial(random_s=0.5, distance_mm=80.0, thresh_s=2.0)
        fsm_empty = FsmExpt([trial], tare_s=0.1, cop_center_auto=False)
        t, _, _ = _step_for(fsm_empty, 0.0, 0.2, start=False, fz_total=0.0)
        out1 = fsm_empty.step(t, start=True, host_ok=True, cop_xy=(0.0, 0.0), fz_total=0.0)
        self.assertEqual(out1["state"], S_PRE_COP)
        out2 = fsm_empty.step(round(t + 0.001, 6), start=True, host_ok=True, cop_xy=(0.0, 0.0), fz_total=0.0)
        self.assertEqual(out2["state"], S_HOMED)

        # 2. Quiet stance (distance_mm == 0, thresh = max_wait = 120 s, loaded & off-centre):
        #    MUST bypass PRE_COP immediately so it does NOT double-wait 120 s before recording!
        qs = _trial(random_s=0.5, distance_mm=0.0, thresh_s=120.0, max_wait_s=120.0)
        fsm_qs = FsmExpt([qs], tare_s=0.1, cop_center_auto=False)
        t, _, _ = _step_for(fsm_qs, 0.0, 0.2, start=False, cop_xy=(80.0, 0.0), fz_total=700.0)
        out1 = fsm_qs.step(t, start=True, host_ok=True, cop_xy=(80.0, 0.0), fz_total=700.0)
        self.assertEqual(out1["state"], S_PRE_COP)
        out2 = fsm_qs.step(round(t + 0.001, 6), start=True, host_ok=True, cop_xy=(80.0, 0.0), fz_total=700.0)
        self.assertEqual(out2["state"], S_HOMED)

    def test_host_loss_in_pre_cop_triggers_fault(self) -> None:
        fsm = FsmExpt([_trial()], tare_s=0.1, cop_center_auto=False)
        t, _, _ = _step_for(fsm, 0.0, 0.2, start=False, cop_xy=(0.0, 0.0))
        out1 = fsm.step(t, start=True, host_ok=True, cop_xy=(60.0, 0.0), fz_total=700.0)
        self.assertEqual(out1["state"], S_PRE_COP)
        out2 = fsm.step(round(t + 0.001, 6), start=True, host_ok=False, cop_xy=(60.0, 0.0), fz_total=700.0)
        self.assertEqual(out2["state"], S_FAULT)
        self.assertTrue(int(out2["events"]) & 16)


class TestFsmStationkeepAndCommandV2(unittest.TestCase):
    def test_stationkeep_csv_skips_intermediate_returns_respects_min_pre_and_returns_at_end(self) -> None:
        trials = load_trials(REPO_ROOT / "rig" / "speedgoat" / "trials_stationkeep.csv")
        self.assertEqual(len(trials), 5)
        fsm = FsmExpt(trials, tare_s=0.1, cop_center_auto=False, cop_center_mm=(0.0, 0.0))

        t, _, _ = _step_for(fsm, 0.0, 0.2, start=False, cop_xy=(0.0, 0.0))
        per_trial_states: dict[int, list[int]] = {k: [] for k in range(1, 6)}
        pre_times: dict[int, list[float]] = {k: [] for k in range(1, 6)}
        onset_count = 0
        done_count = 0
        out = None
        for i in range(40_000):
            cur_t = round(t + i * 0.001, 6)
            out = fsm.step(cur_t, start=1, host_ok=True, cop_xy=(0.0, 0.0), fz_total=700.0)
            st = int(out["state"])
            tr = int(out["trial"])
            ev = int(out["events"])
            if ev & 1:
                onset_count += 1
            if ev & 8:
                done_count += 1
            if st == S_DONE:
                break
            if st == S_PRE_COP:
                pre_times[tr].append(cur_t)
            if not per_trial_states[tr] or per_trial_states[tr][-1] != st:
                per_trial_states[tr].append(st)

        self.assertEqual(out["state"], S_DONE)
        self.assertAlmostEqual(out["sp_sway"], 0.0, places=6)
        self.assertAlmostEqual(out["sp_surge"], 0.0, places=6)
        self.assertEqual(onset_count, 5)
        self.assertEqual(done_count, 5)
        # Chained trials 1..4 skip S_RETURN; last trial 5 MUST return home via S_RETURN
        for k in range(1, 5):
            self.assertEqual(per_trial_states[k], [S_PRE_COP, S_HOMED, S_MOVETGT, S_WAIT_COP])
        self.assertEqual(per_trial_states[5], [S_PRE_COP, S_HOMED, S_MOVETGT, S_WAIT_COP, S_RETURN])
        # Trial 2 has min_pre_s = 0.5 s (feedback window); Trial 3 has min_pre_s = 0 s (passes in 1 ms)
        self.assertGreaterEqual(pre_times[2][-1] - pre_times[2][0], 0.49)
        self.assertLess(pre_times[3][-1] - pre_times[3][0], 0.02)

    def test_stationkeep_last_trial_forces_return_even_with_return_mode_1(self) -> None:
        trials = [
            _trial(random_s=0.1, distance_mm=60.0, thresh_s=0.2, return_mode=1),
            _trial(random_s=0.1, distance_mm=40.0, thresh_s=0.2, return_mode=1, start_surge_mm=60.0),
        ]
        fsm = FsmExpt(trials, tare_s=0.1, cop_center_auto=False)
        t, _, _ = _step_for(fsm, 0.0, 0.2, start=False, cop_xy=(0.0, 0.0))
        t, out, visited = _step_for(fsm, t, 15.0, start=1, cop_xy=(0.0, 0.0), stop_on_state=S_DONE)
        self.assertEqual(out["state"], S_DONE)
        self.assertIn(S_RETURN, visited)
        self.assertAlmostEqual(out["sp_surge"], 0.0, places=6)
        self.assertAlmostEqual(out["sp_sway"], 0.0, places=6)

    def test_stationkeep_timeout_resets_stable_credit_for_next_trial(self) -> None:
        trials = [
            _trial(random_s=0.1, distance_mm=50.0, thresh_s=0.5, max_wait_s=0.4, return_mode=1),
            _trial(random_s=0.1, distance_mm=-50.0, thresh_s=0.5, max_wait_s=5.0, return_mode=0, start_surge_mm=50.0),
        ]
        fsm = FsmExpt(trials, tare_s=0.1, cop_center_auto=False)
        t, _, _ = _step_for(fsm, 0.0, 0.2, start=False, cop_xy=(0.0, 0.0))
        # Advance to trial 1 WAIT_COP
        t, out, _ = _step_for(fsm, t, 3.0, start=1, cop_xy=(0.0, 0.0), stop_on_state=S_WAIT_COP)
        self.assertEqual(out["trial"], 1)
        # Keep participant off-centre past max_wait_s=0.4 so trial 1 exits on timeout -> trial 2 PRE_COP
        t, out2, _ = _step_for(fsm, t, 1.0, start=1, cop_xy=(60.0, 0.0), stop_on_state=S_PRE_COP)
        self.assertEqual(out2["trial"], 2)
        self.assertEqual(out2["state"], S_PRE_COP)
        self.assertEqual(out2["stable_s"], 0.0)
        # Hold off-centre for 1 s: MUST stay in PRE_COP at offset 50 mm (no premature perturbation!)
        t, out3, _ = _step_for(fsm, t, 1.0, start=1, cop_xy=(60.0, 0.0))
        self.assertEqual(out3["state"], S_PRE_COP)
        self.assertAlmostEqual(out3["sp_surge"], 50.0, places=4)

    def test_stop_in_homed_at_offset_glides_home_without_counting_trial(self) -> None:
        trials = [
            _trial(random_s=0.1, distance_mm=60.0, thresh_s=0.2, return_mode=1),
            _trial(random_s=2.0, distance_mm=40.0, thresh_s=0.2, return_mode=0, start_surge_mm=60.0),
        ]
        fsm = FsmExpt(trials, tare_s=0.1, cop_center_auto=False)
        t, _, _ = _step_for(fsm, 0.0, 0.2, start=False, cop_xy=(0.0, 0.0))
        # Reach trial 2 S_HOMED at offset +60 mm surge
        out = None
        for i in range(10_000):
            cur_t = round(t + i * 0.001, 6)
            out = fsm.step(cur_t, start=1, host_ok=True, cop_xy=(0.0, 0.0), fz_total=700.0)
            if out["trial"] == 2 and out["state"] == S_HOMED:
                t = round(cur_t + 0.001, 6)
                break
        self.assertEqual(out["trial"], 2)
        self.assertEqual(out["state"], S_HOMED)
        self.assertAlmostEqual(out["sp_surge"], 60.0, places=4)

        # Drop start -> 0: must glide home via S_RETURN before S_IDLE, trial stays 2, no event 8
        visited = []
        saw_done_ev = False
        for i in range(5_000):
            cur_t = round(t + i * 0.001, 6)
            out = fsm.step(cur_t, start=0, host_ok=True, cop_xy=(0.0, 0.0), fz_total=700.0)
            if not visited or visited[-1] != out["state"]:
                visited.append(out["state"])
            if int(out["events"]) & 8:
                saw_done_ev = True
            if out["state"] == S_IDLE:
                break
        self.assertEqual(visited, [S_RETURN, S_IDLE])
        self.assertFalse(saw_done_ev)
        self.assertEqual(out["trial"], 2)
        self.assertAlmostEqual(out["sp_surge"], 0.0, places=6)

    def test_start_code_2_pause_in_wait_cop_finishes_recovery_then_glides_home(self) -> None:
        trials = [
            _trial(random_s=0.1, distance_mm=80.0, thresh_s=0.6, max_wait_s=5.0, return_mode=1),
            _trial(random_s=0.1, distance_mm=-40.0, thresh_s=0.6, return_mode=0, start_surge_mm=80.0),
        ]
        fsm = FsmExpt(trials, tare_s=0.1, cop_center_auto=False)
        t, _, _ = _step_for(fsm, 0.0, 0.2, start=False, cop_xy=(0.0, 0.0))
        t, out, _ = _step_for(fsm, t, 3.0, start=1, cop_xy=(0.0, 0.0), stop_on_state=S_WAIT_COP)
        t_wait_enter = t

        # Issue Pause (start=2) while participant is still unsettled for 0.8 s: MUST stay in WAIT_COP!
        t, out_hold, _ = _step_for(fsm, t, 0.8, start=2, cop_xy=(60.0, 0.0))
        self.assertEqual(out_hold["state"], S_WAIT_COP)
        self.assertAlmostEqual(out_hold["sp_surge"], 80.0, places=4)

        # Participant centres CoP -> recovery completes, glides home via S_RETURN -> S_IDLE (never starts trial 2!)
        t, out_ret, visited = _step_for(fsm, t, 5.0, start=2, cop_xy=(0.0, 0.0), stop_on_state=S_IDLE)
        self.assertEqual(visited, [S_WAIT_COP, S_RETURN, S_IDLE])
        self.assertGreater(t - t_wait_enter, 1.4)
        self.assertAlmostEqual(out_ret["sp_surge"], 0.0, places=6)
        self.assertEqual(out_ret["trial"], 2)

    def test_resume_nonzero_row1_start_glides_without_onset_and_mid_glide_abort_returns_home(self) -> None:
        resumed = [_trial(random_s=0.2, axis=1, distance_mm=-60.0, thresh_s=0.3,
                          start_sway_mm=50.0, start_surge_mm=60.0, return_mode=0)]
        fsm = FsmExpt(resumed, tare_s=0.1, cop_center_auto=False)
        t, _, _ = _step_for(fsm, 0.0, 0.2, start=False, cop_xy=(0.0, 0.0))

        # Start=1: must glide from (0,0) -> (50,60) via S_RETURN without event bit 1 or 8, then S_PRE_COP
        saw_glide = False
        saw_pre = False
        out = None
        for i in range(5_000):
            cur_t = round(t + i * 0.001, 6)
            out = fsm.step(cur_t, start=1, host_ok=True, cop_xy=(0.0, 0.0), fz_total=700.0)
            if out["state"] == S_RETURN and not saw_pre:
                saw_glide = True
                self.assertEqual(int(out["events"]) & 1, 0)
                self.assertEqual(int(out["events"]) & 8, 0)
            if out["state"] == S_PRE_COP:
                saw_pre = True
                self.assertAlmostEqual(out["sp_sway"], 50.0, places=4)
                self.assertAlmostEqual(out["sp_surge"], 60.0, places=4)
                break
        self.assertTrue(saw_glide and saw_pre)

        # Mid-glide abort: start=1 for 0.1 s (still gliding), then start=0 -> finishes glide, glides home -> IDLE
        fsm2 = FsmExpt(resumed, tare_s=0.1, cop_center_auto=False)
        t2, _, _ = _step_for(fsm2, 0.0, 0.2, start=False, cop_xy=(0.0, 0.0))
        t2, out_g, _ = _step_for(fsm2, t2, 0.1, start=1, cop_xy=(0.0, 0.0))
        self.assertEqual(out_g["state"], S_RETURN)
        t2, out_i, vis2 = _step_for(fsm2, t2, 5.0, start=0, cop_xy=(0.0, 0.0), stop_on_state=S_IDLE)
        self.assertEqual(vis2, [S_RETURN, S_IDLE])
        self.assertAlmostEqual(out_i["sp_sway"], 0.0, places=6)
        self.assertAlmostEqual(out_i["sp_surge"], 0.0, places=6)

    def test_command_v2_wire_format_kite_home_and_host_rx(self) -> None:
        self.assertEqual(command.VERSION, 2)
        self.assertEqual(command.SIZE, 168)

        # Legacy 8-column row still packs, validates, and checksums with defaults
        legacy = {
            "random_s": 1.0, "axis": 1.0, "distance_mm": 100.0, "peak_speed_mm_s": 200.0,
            "thresh_seconds_cop_stable": 1.0, "cop_radius_mm": 20.0, "cop_sd_mm": 5.0, "max_wait_s": 5.0,
        }
        self.assertTrue(command.row_ok(legacy))
        pkt = command.pack(7, 2, 3, 1, legacy, home=(0.0, 0.0, -20.0))
        self.assertEqual(len(pkt), 168)
        u = command.unpack(pkt)
        self.assertIsNotNone(u)
        self.assertEqual(u["start"], 2)
        self.assertEqual(u["home"], (0.0, 0.0, -20.0))
        self.assertEqual(u["row"]["return_mode"], 0.0)
        self.assertEqual(u["row"]["min_pre_s"], 0.0)

        # Convex kite check: on-axis limits match legacy box, but corners (241, 248) and (200, 200) are rejected
        self.assertTrue(in_kite((0.0, 248.0)))
        self.assertTrue(in_kite((0.0, -281.0)))
        self.assertTrue(in_kite((241.0, 0.0)))
        self.assertFalse(in_kite((241.0, 248.0)))
        self.assertFalse(in_kite((200.0, 200.0)))
        kite_bad = _trial(axis=1, distance_mm=200.0, start_sway_mm=200.0, start_surge_mm=0.0, return_mode=1)
        self.assertFalse(command.row_ok(kite_bad))

        # Home validation & widened lowered-home limits [-30, -15]
        self.assertTrue(home_ok((0.0, 0.0, 0.0)))
        self.assertTrue(home_ok((0.0, 0.0, -20.0)))
        self.assertTrue(home_ok((0.0, 0.0, -30.0)))
        self.assertFalse(home_ok((0.0, 0.0, -35.0)))
        self.assertFalse(home_ok((0.0, 0.0, 5.0)))
        self.assertFalse(home_ok((55.0, 0.0, -20.0)))
        self.assertEqual(limits_for_home(0.0)[1], (-281.0, 248.0))
        self.assertEqual(limits_for_home(-20.0)[1], (-302.0, 268.0))

        wide = _trial(axis=1, distance_mm=265.0)
        self.assertFalse(command.row_ok(wide, home=(0.0, 0.0, 0.0)))
        self.assertTrue(command.row_ok(wide, home=(0.0, 0.0, -20.0)))
        self.assertFalse(command.row_ok(_trial(axis=1, distance_mm=50.0), home=(0.0, 0.0, -40.0)))

        # HostRx: home change clears loaded rows, table_sum includes home, start=2 passes through
        rx = command.HostRx()
        r1 = _trial(axis=1, distance_mm=100.0)
        out1 = rx.step(0.01, command.unpack(command.pack(1, 0, 1, 1, r1, home=(0.0, 0.0, 0.0))))
        self.assertEqual(out1["n_loaded"], 1)
        out2 = rx.step(0.02, command.unpack(command.pack(2, 0, 1, 0, None, home=(0.0, 0.0, -20.0))))
        self.assertEqual(out2["n_loaded"], 0)
        out3 = rx.step(0.03, command.unpack(command.pack(3, 0, 1, 1, wide, home=(0.0, 0.0, -20.0))))
        self.assertEqual(out3["n_loaded"], 1)
        self.assertTrue(command.sums_match(out3["table_sum"], command.table_sum([wide], home=(0.0, 0.0, -20.0))))
        self.assertNotAlmostEqual(out3["table_sum"], command.table_sum([wide], home=(0.0, 0.0, 0.0)))
        out4 = rx.step(0.04, command.unpack(command.pack(4, 2, 1, 0, None, home=(0.0, 0.0, -20.0))))
        self.assertEqual(out4["start"], 2)
        self.assertTrue(out4["hold_gate"])

    def test_start_code_3_paused_hold_table_editable_and_gate_safety(self) -> None:
        active_states = (S_PRE_COP, S_HOMED, S_MOVETGT, S_WAIT_COP, S_RETURN)

        def _sync_gate_v(state: int, hold_gate: bool) -> float:
            return 5.0 if (state in active_states or (hold_gate and state == S_IDLE)) else 0.0

        rx = command.HostRx(host_timeout_s=0.5)
        r1 = _trial(axis=1, distance_mm=80.0)
        r2 = _trial(axis=2, distance_mm=-60.0)

        # Load row 1 under start_code = 0 -> hold_gate is False
        out0 = rx.step(0.01, command.unpack(command.pack(1, 0, 1, 1, r1)))
        self.assertEqual(out0["n_loaded"], 1)
        self.assertEqual(out0["start"], 0)
        self.assertFalse(out0["hold_gate"])
        self.assertEqual(_sync_gate_v(S_IDLE, out0["hold_gate"]), 0.0)

        # start_code = 2 (pause-finishing): start=2, hold_gate=True, table frozen
        out2 = rx.step(0.02, command.unpack(command.pack(2, 2, 1, 1, r2)))
        self.assertEqual(out2["start"], 2)
        self.assertTrue(rx.start_flag)
        self.assertTrue(out2["hold_gate"])
        self.assertTrue(command.sums_match(out2["table_sum"], command.table_sum([r1])))  # table stayed frozen
        self.assertEqual(_sync_gate_v(S_IDLE, out2["hold_gate"]), 5.0)

        # start_code = 3 (paused-hold): wire round-trip, start=0 to FSM, start_flag=False,
        # table IS editable for next block/resume slice, and hold_gate=True keeps DAC 1 +5 V in IDLE!
        pkt3 = command.pack(3, 3, 1, 1, r2)
        self.assertEqual(len(pkt3), 168)
        u3 = command.unpack(pkt3)
        self.assertEqual(u3["start"], 3)
        out3 = rx.step(0.03, u3)
        self.assertEqual(out3["start"], 0)
        self.assertFalse(rx.start_flag)
        self.assertTrue(out3["host_ok"])
        self.assertTrue(out3["hold_gate"])
        self.assertEqual(out3["n_loaded"], 1)
        self.assertTrue(command.sums_match(out3["table_sum"], command.table_sum([r2])))
        self.assertEqual(_sync_gate_v(S_IDLE, out3["hold_gate"]), 5.0)

        # Safety: DONE and FAULT always drop DAC 1 to 0 V even if hold_gate is True
        self.assertEqual(_sync_gate_v(S_DONE, out3["hold_gate"]), 0.0)
        self.assertEqual(_sync_gate_v(S_FAULT, out3["hold_gate"]), 0.0)

        # FSM stays in IDLE when fed start=0 or raw start=3
        fsm = FsmExpt([r2], tare_s=0.0, cop_center_auto=False)
        st_fsm = fsm.step(0.03, start=3, host_ok=True, cop_xy=(0.0, 0.0), fz_total=700.0)
        self.assertEqual(st_fsm["state"], S_IDLE)

        # Safety: host timeout (~host_ok) clears hold_gate -> DAC 1 drops to 0 V
        out_to = rx.step(0.60, None)
        self.assertFalse(out_to["host_ok"])
        self.assertFalse(out_to["hold_gate"])
        self.assertEqual(_sync_gate_v(S_IDLE, out_to["hold_gate"]), 0.0)

        # Safety: explicit Stop (start_code = 0) clears hold_gate -> DAC 1 drops to 0 V
        out_hold_again = rx.step(0.65, command.unpack(command.pack(4, 3, 1, 0, None)))
        self.assertTrue(out_hold_again["hold_gate"])
        out_stop = rx.step(0.66, command.unpack(command.pack(5, 0, 1, 0, None)))
        self.assertTrue(out_stop["host_ok"])
        self.assertFalse(out_stop["hold_gate"])
        self.assertEqual(_sync_gate_v(S_IDLE, out_stop["hold_gate"]), 0.0)


if __name__ == "__main__":
    unittest.main()
