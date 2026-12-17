"""The Speedgoat -> host state packet: 45 little-endian doubles (rig/speedgoat/pack_state.m).

Backward compatible with legacy v2 (39 doubles, 312 bytes) packets from an un-rebuilt
Speedgoat target: `unpack()` and `promote_raw()` zero-fill `ai13..ai16`, `ao1`, `ao2`.
"""
from __future__ import annotations

from dataclasses import make_dataclass
import struct

MAGIC = 1212504129.0  # 'HEXA'
VERSION = 3
VERSION_V2 = 2
FIELDS_V2 = [
    "magic", "version", "seq", "t", "state", "trial",
    "sp_sway", "sp_surge", "sp_heave", "cop_x", "cop_y", "cop_sd", "stable_s", "fz_total",
    "events", "t_state", "center_x", "center_y", "radius", "sd_thr", "stable_need",
    "n_trials", "n_loaded", "table_sum", "host_ok", "cmd_seq", "n_rejected",
] + [f"ai{i}" for i in range(1, 13)]
FIELDS_V3_EXTRA = ["ai13", "ai14", "ai15", "ai16", "ao1", "ao2"]
FIELDS = FIELDS_V2 + FIELDS_V3_EXTRA

FORMAT = "<" + "d" * len(FIELDS)
SIZE = struct.calcsize(FORMAT)  # 360 bytes (45 doubles)
FORMAT_V2 = "<" + "d" * len(FIELDS_V2)
SIZE_V2 = struct.calcsize(FORMAT_V2)  # 312 bytes (39 doubles)
_V2_ZERO_TAIL = b"\x00" * (SIZE - SIZE_V2)
_PACK_VER3 = struct.Struct("<d").pack(float(VERSION))

DEFAULT_PORT = 25000  # outside Simulink Real-Time's reserved 1-1023 and 5500-5560

STATES = {0: "IDLE", 6: "PRE_COP", 1: "HOMED", 2: "MOVETGT", 3: "WAIT_COP", 4: "RETURN", 5: "DONE", 9: "FAULT"}
EVENTS = {1: "perturbation start", 2: "arrived", 4: "return start", 8: "trial done", 16: "fault"}


State = make_dataclass("State", [(f, float) for f in FIELDS])
State.state_name = property(lambda self: STATES.get(int(self.state), f"?{int(self.state)}"))


def pack(values):
    """Encode a dict of field values (v3, 360 bytes); missing fields are sent as 0."""
    return struct.pack(FORMAT, *[float(values.get(f, 0.0)) for f in FIELDS])


def pack_v2(values):
    """Encode a legacy v2 dict (312 bytes) for compatibility testing."""
    vals = dict(values)
    vals.setdefault("magic", MAGIC)
    vals["version"] = float(VERSION_V2)
    return struct.pack(FORMAT_V2, *[float(vals.get(f, 0.0)) for f in FIELDS_V2])


def promote_raw(buf: bytearray, n: int) -> bool:
    """Validate an incoming UDP buffer in-place, promoting legacy v2 (312 B) to v3 (360 B).

    Returns True if `buf[:SIZE]` now holds a valid v3 packet; False otherwise.
    """
    if n == SIZE:
        magic, version = struct.unpack_from("<2d", buf, 0)
        return magic == MAGIC and int(version) == VERSION
    if n == SIZE_V2:
        magic, version = struct.unpack_from("<2d", buf, 0)
        if magic != MAGIC or int(version) != VERSION_V2:
            return False
        buf[8:16] = _PACK_VER3
        buf[SIZE_V2:SIZE] = _V2_ZERO_TAIL
        return True
    return False


def unpack(data):
    """Decode one v3 (360 B) or legacy v2 (312 B) packet; None if invalid."""
    n = len(data)
    if n == SIZE:
        s = State(*struct.unpack(FORMAT, data))
        if s.magic != MAGIC or int(s.version) != VERSION:
            return None
        return s
    if n == SIZE_V2:
        vals = struct.unpack(FORMAT_V2, data)
        if vals[0] != MAGIC or int(vals[1]) != VERSION_V2:
            return None
        return State(*vals, *([0.0] * len(FIELDS_V3_EXTRA)))
    return None
