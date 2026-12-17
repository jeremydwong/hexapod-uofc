"""Unit tests for the S_PRE_COP -> S_HOMED -> S_MOVETGT -> S_WAIT_COP -> S_RETURN FSM contract."""
from __future__ import annotations

import unittest

from uofc_hexa.expt import audio, dashboard, live_view, packet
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
)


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


if __name__ == "__main__":
    unittest.main()
