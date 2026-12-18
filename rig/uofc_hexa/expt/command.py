"""The host -> Speedgoat command packet, and a Python mirror of rig/speedgoat/host_rx.m.

v2: 21 little-endian doubles (168 bytes), sent at ~100 Hz:
  1 magic ('HOST')  2 version (2)  3 seq (heartbeat)
  4 start: 0 stop (table editable, hold_gate = 0), 1 run (table frozen),
           2 pause-finishing (finish current trial, glide home and idle; hold_gate = 1),
           3 paused-hold (start = 0 to FSM, table editable for next block/resume slice, hold_gate = 1)
  5 n_trials  6 row (1-based, 0 = none)
  7-18 that row, in fsm.COLUMNS order (columns 1-8 at the same offsets as v1)
  19-21 home_sway, home_surge, home_heave (mm): the protocol's home_xyz_mm
The host cycles through the trial rows while start is 0 or 3 (paused-hold). The target stores each row that passes
the safe-limit checks (in the absolute frame, home + row) and echoes n_loaded, n_rejected and
table_sum in the state packet; the host sends start = 1 only once that echo matches its own table.
The Speedgoat setpoint stays relative to home: home is only used for these checks and the checksum.
"""
from __future__ import annotations

import math
import struct

from uofc_hexa.expt.fsm import (COLUMNS, HOME_HEAVE_MM, HOME_XY_MAX_MM, LIMITS_LOW_MM, LIMITS_MM,
                                MAX_MIN_PRE_S, ZERO_ROW, axis_index, home_ok, in_kite, limits_for_home,
                                start_code)

__all__ = ["MAGIC", "VERSION", "FORMAT", "SIZE", "DEFAULT_PORT", "N_MAX", "NC", "MAX_PEAK_SPEED_MM_S",
           "pack", "unpack", "row_ok", "pose_ok", "home_ok", "limits_for_home", "in_kite", "table_sum",
           "sums_match", "HostRx", "HOME_HEAVE_MM", "HOME_XY_MAX_MM", "LIMITS_LOW_MM", "LIMITS_MM",
           "MAX_MIN_PRE_S"]

MAGIC = 1213157204.0  # 'HOST' as a big-endian uint32
VERSION = 2
NC = len(COLUMNS)  # 12 trial-table columns
FORMAT = "<21d"
SIZE = struct.calcsize(FORMAT)  # 168 bytes
DEFAULT_PORT = 25001  # the Speedgoat listens here
N_MAX = 500  # rows the target can hold (host_rx.m)
MAX_PEAK_SPEED_MM_S = 500.0  # P.max_peak_speed_mm_s in expt_params.m
HOME0 = (0.0, 0.0, 0.0)


def _home3(home):
    if home is None:
        return HOME0
    h = tuple(float(v) for v in home)
    if len(h) != 3:
        raise ValueError(f"home must be [sway, surge, heave] mm, not {home!r}")
    return h


def pack(seq, start, n_trials, row_index=0, row=None, home=HOME0):
    """One command packet. start: 0/False stop, 1/True run, 2 pause-finish, 3 paused-hold. Rows may omit cols 9-12."""
    values = [float(row.get(c, 0.0)) for c in COLUMNS] if row is not None else [0.0] * NC
    return struct.pack(FORMAT, MAGIC, VERSION, seq, float(start_code(start)), n_trials, row_index, *values,
                       *_home3(home))


def unpack(data):
    """Decode one packet to a dict; None if it is the wrong size, magic or version."""
    if len(data) != SIZE:
        return None
    v = struct.unpack(FORMAT, data)
    if v[0] != MAGIC or int(v[1]) != VERSION:
        return None
    return {"seq": v[2], "start": start_code(v[3]), "n_trials": int(round(v[4])), "row_index": int(round(v[5])),
            "row": dict(zip(COLUMNS, v[6:6 + NC])), "home": tuple(v[6 + NC:6 + NC + 3])}


def pose_ok(xy, home_z=0.0):
    """Absolute [sway, surge] inside the Speedgoat's convex kite for this home heave."""
    return in_kite(xy, limits_for_home(home_z))


def row_ok(row, home=HOME0):
    """Same checks as row_ok in host_rx.m (start pose and target in the absolute frame home + row)."""
    h = _home3(home)
    vals = [float(row.get(c, 0.0)) for c in COLUMNS]
    if not all(math.isfinite(v) for v in vals) or row["axis"] not in (1, 2) or not home_ok(h):
        return False
    r = dict(zip(COLUMNS, vals))
    lim = limits_for_home(h[2])
    low, high = lim[int(r["axis"])]
    if not (low <= r["distance_mm"] <= high and 0 < r["peak_speed_mm_s"] <= MAX_PEAK_SPEED_MM_S
            and r["random_s"] >= 0 and r["thresh_seconds_cop_stable"] > 0 and r["cop_radius_mm"] > 0
            and r["cop_sd_mm"] > 0 and r["max_wait_s"] >= 0
            and r["return_mode"] in (0, 1) and 0 <= r["min_pre_s"] <= MAX_MIN_PRE_S):
        return False
    q = [h[0] + r["start_sway_mm"], h[1] + r["start_surge_mm"]]
    e = list(q)
    e[axis_index(r["axis"])] += r["distance_mm"]
    return in_kite(q, lim) and in_kite(e, lim)


def table_sum(trials, home=HOME0):
    """Checksum as host_rx.m computes it: home . [1 2 3] + sum of TT(k, j) * (12k + j), 1-based."""
    h = _home3(home)
    total = h[0] * 1 + h[1] * 2 + h[2] * 3
    for k, row in enumerate(trials, 1):
        for j, c in enumerate(COLUMNS, 1):
            total += float(row.get(c, 0.0)) * (NC * k + j)
    return total


def sums_match(a, b):
    return abs(a - b) <= 1e-9 * max(1.0, abs(a), abs(b))


class HostRx:
    """Mirror of host_rx.m for the emulator. step() returns the same outputs, with the table as a list.

    "start" is the FSM start code 0/1/2 (int; 0 unless the table is complete and the host alive;
    raw start_code == 3 yields start = 0 with table editable and hold_gate = host_ok).
    """

    def __init__(self, host_timeout_s=0.5):
        self.timeout = host_timeout_s
        self.tbl = [None] * N_MAX
        self.bad = [False] * N_MAX
        self.n, self.last_seq, self.t_seen, self.start = 0, -1.0, -1e9, 0
        self.raw_start = 0
        self.hold_l = False
        self.home = HOME0
        self._out = None  # table-derived outputs, recomputed only when the table changes

    @property
    def start_flag(self):
        return self.start in (1, 2)

    def _clear(self):
        self.tbl, self.bad = [None] * N_MAX, [False] * N_MAX
        self._out = None

    def step(self, t, cmd):
        if cmd is not None:
            if cmd["seq"] != self.last_seq:
                self.last_seq, self.t_seen = cmd["seq"], t
            rc = start_code(cmd["start"])
            self.raw_start = rc
            self.start = rc if rc in (1, 2) else 0
            self.hold_l = rc in (2, 3)
            if not self.start:
                home = tuple(float(v) for v in cmd.get("home", HOME0))
                if home != self.home:  # home changed: every row is re-validated as the host re-cycles them
                    self.home = home
                    self._clear()
                if cmd["n_trials"] != self.n and 0 <= cmd["n_trials"] <= N_MAX:
                    self.n = cmd["n_trials"]
                    self._clear()
                r = cmd["row_index"]
                if 1 <= r <= self.n:
                    ok = row_ok(cmd["row"], self.home)
                    self.tbl[r - 1] = {**ZERO_ROW, **cmd["row"]} if ok else None
                    self.bad[r - 1] = not ok
                    self._out = None
        if self._out is None:
            rows = [r if r is not None else ZERO_ROW for r in self.tbl[:self.n]]
            self._out = {"trials": rows, "n_trials": self.n, "table_sum": table_sum(rows, self.home),
                         "n_loaded": sum(r is not None for r in self.tbl[:self.n]),
                         "n_rejected": sum(self.bad[:self.n]), "home": self.home}
        host_ok = t - self.t_seen < self.timeout
        loaded = self.n >= 1 and self._out["n_loaded"] == self.n
        return {**self._out, "start": self.start if (loaded and host_ok) else 0, "host_ok": host_ok,
                "hold_gate": bool(self.hold_l and host_ok), "cmd_seq": self.last_seq}
