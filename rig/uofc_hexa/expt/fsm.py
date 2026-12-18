"""Python mirror of rig/speedgoat/fsm_expt.m (same states, thresholds and outputs).

Used by the emulator to test the host side without a Speedgoat, and as a readable
reference. Keep it in step with the MATLAB block: same order of operations.

Also holds the workspace rules shared with host_rx.m (limits_for_home, in_kite, home_ok):
the Speedgoat setpoint sp is always relative to the protocol's home_xyz_mm; the host relay
sends home + sp to the platform. home only enters these safety checks.
"""
from __future__ import annotations

import csv
import math
from pathlib import Path

import numpy as np

S_IDLE, S_HOMED, S_MOVETGT, S_WAIT_COP, S_RETURN, S_DONE, S_PRE_COP, S_FAULT = 0, 1, 2, 3, 4, 5, 6, 9
# Return kinds of S_RETURN (internal, not in the state packet).
R_TRIAL, R_ABORT, R_GLIDE = 0, 1, 2  # trial's return home (counts) / abort to home / glide to start pose
RETURN_ALWAYS, RETURN_STATIONKEEP = 0, 1  # TT column 9 (return_mode)
POSE_TOL_MM = 0.01  # hold pose == row start pose within this: no glide

# Measured safe single-axis targets at home height (M10 limits minus 25 mm), as P.limits_mm in expt_params.m.
LIMITS_MM = {1: (-281.0, 248.0), 2: (-241.0, 241.0)}  # 1 surge, 2 sway
# Envelope at heave -20 minus 25 mm (P.limits_low_mm), used while home heave is in LOW_HOME_HEAVE_MM.
LIMITS_LOW_MM = {1: (-302.0, 268.0), 2: (-259.0, 259.0)}
LOW_HOME_HEAVE_MM = (-30.0, -15.0)  # P.low_home_heave_mm
HOME_HEAVE_MM = (-30.0, 0.0)  # P.home_heave_mm: the kite keeps >= 24.6 mm margin over this range
HOME_XY_MAX_MM = 50.0  # P.home_xy_max_mm
MAX_MIN_PRE_S = 10.0  # P.max_min_pre_s

LEGACY_COLUMNS = ["random_s", "axis", "distance_mm", "peak_speed_mm_s", "thresh_seconds_cop_stable",
                  "cop_radius_mm", "cop_sd_mm", "max_wait_s"]
EXTRA_COLUMNS = ["return_mode", "start_sway_mm", "start_surge_mm", "min_pre_s"]
COLUMNS = LEGACY_COLUMNS + EXTRA_COLUMNS  # the order of TT in fsm_expt.m and host_rx.m (12 columns)
ZERO_ROW = dict.fromkeys(COLUMNS, 0.0)


def limits_for_home(home_z=0.0):
    """Single-axis limits {1 surge, 2 sway: (low, high)} for this home heave (limits_for_home in host_rx.m)."""
    z = float(home_z)
    if LOW_HOME_HEAVE_MM[0] <= z <= LOW_HOME_HEAVE_MM[1]:
        return LIMITS_LOW_MM
    return LIMITS_MM


def in_kite(xy, lim=None):
    """True if [sway, surge] (mm, absolute) is inside the convex kite through the single-axis limits.

    The kite's vertices are the limits on each half-axis, so it is convex: if both ends of a
    straight move are inside, the whole move is. On an axis it equals the old box check.
    """
    lim = LIMITS_MM if lim is None else lim
    s, u = float(xy[0]), float(xy[1])
    ls = abs(lim[2][1] if s >= 0 else lim[2][0])
    lu = abs(lim[1][1] if u >= 0 else lim[1][0])
    return abs(s) / ls + abs(u) / lu <= 1.0 + 1e-9


def home_ok(home=(0.0, 0.0, 0.0)):
    """Same as home_ok in host_rx.m: finite, heave in HOME_HEAVE_MM, |xy| <= HOME_XY_MAX_MM, inside the kite."""
    h = [float(v) for v in home]
    if len(h) != 3 or not all(math.isfinite(v) for v in h):
        return False
    return (HOME_HEAVE_MM[0] <= h[2] <= HOME_HEAVE_MM[1] and max(abs(h[0]), abs(h[1])) <= HOME_XY_MAX_MM
            and in_kite(h[:2], limits_for_home(h[2])))


def axis_index(axis):
    """Trial axis 1 = surge, 2 = sway -> index into [sway, surge, heave]."""
    return 1 if int(axis) == 1 else 0


def load_trials(path):
    with Path(path).open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    trials = [{k: float(v) for k, v in r.items() if k in COLUMNS} for r in rows]
    for t in trials:
        t.setdefault("max_wait_s", 0.0)
        for c in EXTRA_COLUMNS:
            t.setdefault(c, 0.0)
    for i, t in enumerate(trials, 1):
        low, high = LIMITS_MM[int(t["axis"])]
        if not low <= t["distance_mm"] <= high:
            raise ValueError(f"trial {i}: {t['distance_mm']} mm on axis {int(t['axis'])} outside [{low}, {high}]")
    return trials


def smoothstep(u):
    u = min(max(u, 0.0), 1.0)
    return u ** 3 * (10 - 15 * u + 6 * u ** 2)


def start_code(start):
    """Host start value -> 0 stop, 1 run, 2 pause-finish, 3 paused-hold (table editable, hold DAC 1)."""
    if start is None:
        return 0
    if isinstance(start, bool):
        return 1 if start else 0
    try:
        v = float(start)
    except (TypeError, ValueError):
        return 1 if start else 0
    if not math.isfinite(v) or v == 0:
        return 0
    r = int(round(v))
    if r in (0, 2, 3):
        return r
    return 1


class FsmExpt:
    def __init__(self, trials, return_speed_mm_s=100.0, min_move_s=0.2, cop_tau_s=0.5, min_fz_n=200.0,
                 noise_floor_n=50.0, tare_s=2.0,
                 cop_center_auto=True, cop_center_mm=(0.0, 0.0)):
        self.trials, self.return_speed, self.min_move = trials, return_speed_mm_s, min_move_s
        self.tau, self.min_fz, self.auto, self.center0 = cop_tau_s, min_fz_n, cop_center_auto, np.array(cop_center_mm)
        self.noise_floor, self.tare_s = noise_floor_n, tare_s
        self.st, self.tr, self.t_enter, self.last_t = S_IDLE, 1, None, None
        self.p0 = self.p1 = self.sp_last = np.zeros(3)
        self.pos = np.zeros(3)  # current hold setpoint, relative to home
        self.rkind = R_TRIAL
        self.move_T, self.stable = 1.0, 0.0
        self.m, self.v, self.ctr = np.zeros(2), np.zeros(2), self.center0.copy()

    @staticmethod
    def _col(T, c):
        return float(T.get(c, 0.0))

    def _glide_T(self, a, b):
        return max(self.min_move, 1.875 * float(np.max(np.abs(b - a))) / self.return_speed)

    def _begin_trial(self, T):
        """Start a trial from the hold pose: glide to its start pose first if it differs (begin_trial in .m)."""
        q = np.array([self._col(T, "start_sway_mm"), self._col(T, "start_surge_mm"), 0.0])
        self.p0, self.p1, self.move_T, self.rkind = self.pos.copy(), q, 1.0, R_TRIAL
        if float(np.max(np.abs(q - self.pos))) > POSE_TOL_MM:
            self.move_T = self._glide_T(self.pos, q)
            self.rkind = R_GLIDE
            self.st = S_RETURN
            return 4
        self.st = S_PRE_COP
        return 0

    def _abort(self):
        """Leave a trial before its perturbation: idle at once if home, else glide home (abort in .m)."""
        if float(np.max(np.abs(self.pos))) < POSE_TOL_MM:
            self.pos = np.zeros(3)
            self.st = S_IDLE
            return 0
        self.p0, self.p1 = self.pos.copy(), np.zeros(3)
        self.move_T = self._glide_T(self.p0, self.p1)
        self.rkind = R_ABORT
        self.st = S_RETURN
        return 4

    def step(self, t, start, host_ok, cop_xy, fz_total, trials=None):
        """One 1 kHz step. trials: replace the table (as the Speedgoat's host_rx does while stopped).

        start: 0/False stop, 1/True run, 2 finish the current trial, glide home and idle.
        """
        if trials is not None:
            self.trials = trials
        raw_code = start_code(start)
        code = 0 if raw_code == 3 else raw_code
        if self.t_enter is None:
            self.t_enter = self.last_t = t
        dt = max(t - self.last_t, 0.0)
        self.last_t = t
        events = 0
        cop_xy = np.asarray(cop_xy, dtype=float)
        valid = fz_total >= self.min_fz
        if valid:
            a = min(dt / self.tau, 1.0)
            d = cop_xy - self.m
            self.m = self.m + a * d
            self.v = (1 - a) * (self.v + a * d ** 2)
        cop_sd = math.sqrt(self.v.sum())
        unloaded = fz_total < self.noise_floor
        n_trials = len(self.trials)
        n = max(n_trials, 1)
        table = self.trials or [ZERO_ROW]  # nothing loaded yet: zeros, like the padded table on the target
        k = min(max(self.tr, 1), n) - 1
        T = table[k]
        centred = unloaded or (valid and math.hypot(*(cop_xy - self.ctr)) < T["cop_radius_mm"]
                               and cop_sd < T["cop_sd_mm"])
        sp = self.sp_last.copy()

        if not host_ok and self.st in (S_PRE_COP, S_HOMED, S_MOVETGT, S_WAIT_COP, S_RETURN):
            self.st, self.t_enter = S_FAULT, t
            events += 16

        if self.st == S_IDLE:
            sp = np.zeros(3)
            if code == 1 and host_ok and t >= self.tare_s:
                self.ctr = self.m.copy() if self.auto else self.center0.copy()
                self.tr, k = 1, 0
                T = table[0]
                self.stable = 0.0
                self.pos = np.zeros(3)
                events += self._begin_trial(T)
                self.t_enter = t
        elif self.st == S_PRE_COP:
            # CoP gate at the hold pose before Beep 1: wait indefinitely until CoP is continuously
            # centred for thresh_seconds_cop_stable, and at least min_pre_s (feedback window).
            # Empty plates (unloaded) and quiet-stance trials (distance_mm == 0) skip the CoP part.
            sp = self.pos.copy()
            if code != 1:
                self.stable = 0.0
                events += self._abort()
                self.t_enter = t
            else:
                self.stable = self.stable + dt if centred else 0.0
                if (t - self.t_enter >= self._col(T, "min_pre_s")
                        and (unloaded or abs(T["distance_mm"]) < 1e-6
                             or (centred and self.stable >= T["thresh_seconds_cop_stable"]))):
                    self.stable = 0.0
                    self.st, self.t_enter = S_HOMED, t
        elif self.st == S_HOMED:
            # Foreperiod starting at Beep 1: CoP is intentionally unconstrained here so
            # anticipatory postural adjustments after the warning beeps are never gated.
            sp = self.pos.copy()
            if code != 1:
                events += self._abort()
                self.t_enter = t
            elif t - self.t_enter >= T["random_s"]:
                self.p0, self.p1 = self.pos.copy(), self.pos.copy()
                self.p1[axis_index(T["axis"])] += T["distance_mm"]
                self.move_T = max(self.min_move, 1.875 * abs(T["distance_mm"]) / T["peak_speed_mm_s"])
                self.st, self.t_enter = S_MOVETGT, t
                events += 1
        elif self.st == S_MOVETGT:
            u = (t - self.t_enter) / self.move_T
            sp = self.p0 + (self.p1 - self.p0) * smoothstep(u)
            if u >= 1:
                sp, self.stable = self.p1.copy(), 0.0
                self.st, self.t_enter = S_WAIT_COP, t
                events += 2
        elif self.st == S_WAIT_COP:
            sp = self.p1.copy()
            self.stable = self.stable + dt if centred else 0.0
            earned = self.stable >= T["thresh_seconds_cop_stable"]
            timed_out = T.get("max_wait_s", 0.0) > 0 and t - self.t_enter >= T["max_wait_s"]
            if earned or timed_out or code == 0:
                self.pos = self.p1.copy()
                if self._col(T, "return_mode") != 0 and code == 1 and self.tr < n_trials:
                    # Stationkeep: hold here, the next trial starts from this pose (no S_RETURN).
                    events += 8
                    self.tr += 1
                    k = min(self.tr, n) - 1
                    T = table[k]
                    events += self._begin_trial(T)
                    if not earned:
                        self.stable = 0.0  # keep the CoP-stable credit only if it was earned
                else:
                    self.p0, self.p1 = self.p1.copy(), np.zeros(3)
                    self.move_T = self._glide_T(self.p0, self.p1)
                    self.rkind = R_TRIAL
                    self.st = S_RETURN
                    events += 4
                self.t_enter = t
        elif self.st == S_RETURN:
            u = (t - self.t_enter) / self.move_T
            sp = self.p0 + (self.p1 - self.p0) * smoothstep(u)
            if u >= 1:
                sp = self.p1.copy()
                self.pos = self.p1.copy()
                self.stable = 0.0
                if self.rkind == R_TRIAL:
                    events += 8
                    self.tr += 1
                    if code != 1:
                        self.st = S_IDLE
                    elif self.tr > n_trials:
                        self.st = S_DONE
                    else:
                        k = min(self.tr, n) - 1
                        T = table[k]
                        events += self._begin_trial(T)
                elif self.rkind == R_ABORT:
                    self.pos = np.zeros(3)
                    self.st = S_IDLE
                else:  # R_GLIDE: reached this trial's start pose
                    if code == 1:
                        self.st = S_PRE_COP
                    else:
                        events += self._abort()
                self.t_enter = t
                k = min(self.tr, n) - 1
                T = table[k]
        elif self.st == S_DONE:
            sp = np.zeros(3)
            if code != 1:
                self.st, self.t_enter = S_IDLE, t
        else:  # S_FAULT
            sp = self.sp_last.copy()

        self.sp_last = sp.copy()
        return {"t": t, "state": self.st, "trial": min(self.tr, n), "sp_sway": sp[0], "sp_surge": sp[1],
                "sp_heave": sp[2], "cop_x": cop_xy[0], "cop_y": cop_xy[1], "cop_sd": cop_sd,
                "stable_s": self.stable, "fz_total": fz_total, "events": events, "t_state": t - self.t_enter,
                "center_x": self.ctr[0], "center_y": self.ctr[1], "radius": T["cop_radius_mm"],
                "sd_thr": T["cop_sd_mm"], "stable_need": T["thresh_seconds_cop_stable"]}
