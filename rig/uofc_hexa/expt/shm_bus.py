"""Cross-platform lock-free SharedMemory IPC bus between IO, relay, and UI processes.

Single SharedMemory segment with cache-line-aligned regions and seqlock (even/odd uint64)
snapshots so the 1 kHz IO worker and 100 Hz relay worker never block on OS locks:

  [0..127]     Header + control block (UI -> workers: start_code, stop flags, n_trials, home_xyz_mm)
  [128..575]   Latest state slot (IO -> relay & UI, seqlock-protected)
  [576..1343]  Latest relay slot (relay -> UI & scene3d, seqlock-protected)
  [1344..1407] Ring buffer write counter (uint64)
  [1408..end]  State ring buffer: (ring_capacity, 39) float64
"""
from __future__ import annotations

import mmap
from multiprocessing.shared_memory import SharedMemory
import os
from pathlib import Path
import secrets
import struct
import sys
import tempfile
import time

import numpy as np

from uofc_hexa.expt import packet

MAGIC = 0x4845584153484D31  # 'HEXASHM1'
VERSION = 1
N_FIELDS = len(packet.FIELDS)  # 39
PKT_SIZE = packet.SIZE  # 312 bytes
MIN_RING_CAPACITY = 5000
MSG_BYTES = 256
_FILE_PREFIX = "file:"

# Cache-line aligned section offsets
CTRL_OFF = 0
HDR_STRUCT = struct.Struct("<QII")  # magic, version, ring_capacity (16 B)
START_FLAG_OFF = 16
CMD_STOP_OFF = 17
RELAY_STOP_OFF = 18
RX_STOP_OFF = 19
N_TRIALS_OFF = 20  # int32 (<i)
WAKE_REQ_OFF = 24  # uint32 (<I): incremented by UI/Session to trigger unpause wake heave or cal heave sweep
WAKE_ACK_OFF = 28  # uint32 (<I): set to wake_req by relay_worker once wake/cal heave finishes
WAKE_ACTIVE_OFF = 32  # uint8 (B): 1 while relay_worker is executing wake/cal heave, 0 otherwise
WAKE_MODE_OFF = 33  # uint8 (B): 0 = gentle wake heave (+5 mm, 2 s), 1 = unloaded 4-move cal heave sweep (±45 mm)
KNEEL_REQ_OFF = 36  # uint32 (<I): incremented by UI/Session to smoothly lower & park (kneel)
KNEEL_ACK_OFF = 40  # uint32 (<I): set to kneel_req by relay_worker once knelt/parked or cancelled
LIFT_REQ_OFF = 44  # uint32 (<I): incremented by UI/Session to smoothly lift back to home (ready position)
LIFT_ACK_OFF = 48  # uint32 (<I): set to lift_req by relay_worker once at home or cancelled
CANCEL_TRANSITION_OFF = 52  # uint32 (<I): incremented by Stop to abort an active lower/lift transition safely
PLATFORM_MODE_OFF = 56  # uint32 (<I): 0=INIT, 1=READY, 2=KNEELING, 3=KNELT, 4=LIFTING, 5=HELD
HOME_XYZ_OFF = 64  # 3 doubles (<3d): home_sway, home_surge, home_heave (mm)
HOME_XYZ_STRUCT = struct.Struct("<3d")

PLATFORM_MODE_INIT = 0
PLATFORM_MODE_READY = 1
PLATFORM_MODE_KNEELING = 2
PLATFORM_MODE_KNELT = 3
PLATFORM_MODE_LIFTING = 4
PLATFORM_MODE_HELD = 5

PLATFORM_MODE_NAMES: dict[int, str] = {
    PLATFORM_MODE_INIT: "init",
    PLATFORM_MODE_READY: "ready",
    PLATFORM_MODE_KNEELING: "kneeling",
    PLATFORM_MODE_KNELT: "knelt",
    PLATFORM_MODE_LIFTING: "lifting",
    PLATFORM_MODE_HELD: "held",
}
PLATFORM_MODE_CODES: dict[str, int] = {v: k for k, v in PLATFORM_MODE_NAMES.items()}

STATE_SEQ_OFF = 128
STATE_RAW_OFF = 136
STATE_RAW_END = STATE_RAW_OFF + PKT_SIZE  # 448
STATE_META_OFF = STATE_RAW_END  # 448
STATE_META_STRUCT = struct.Struct("<dQQQddQQB")  # host_mono_s, received, lost, bad, rate_hz, max_gap_ms, seq_gaps, cmd_sent, io_alive
STATE_META_END = STATE_META_OFF + STATE_META_STRUCT.size  # 513 <= 576

RELAY_SEQ_OFF = 576
RELAY_PAYLOAD_OFF = 584
RELAY_STRUCT = struct.Struct("<3d3d3d3dqddiIIBBBx256s256s")
RELAY_PAYLOAD_END = RELAY_PAYLOAD_OFF + RELAY_STRUCT.size  # 1232 <= 1344

RING_WRITTEN_OFF = 1344
RING_DATA_OFF = 1408

assert HOME_XYZ_OFF + HOME_XYZ_STRUCT.size <= STATE_SEQ_OFF
assert STATE_META_END <= RELAY_SEQ_OFF
assert RELAY_PAYLOAD_END <= RING_WRITTEN_OFF
assert RING_DATA_OFF % 64 == 0


def _encode_msg(msg: str | None) -> bytes:
    if not msg:
        return b""
    raw = msg.encode("utf-8")
    if len(raw) > MSG_BYTES:
        raw = raw[:MSG_BYTES].decode("utf-8", errors="ignore").encode("utf-8")
    return raw


def _decode_msg(raw: bytes) -> str | None:
    text = raw.split(b"\x00", 1)[0].decode("utf-8", errors="replace").strip()
    return text or None


def default_ring_capacity(window_s: float = 20.0) -> int:
    """Ring rows for `window_s` at 1 kHz with 25% headroom (minimum 5000)."""
    return max(MIN_RING_CAPACITY, int(window_s * 1000 * 1.25))


class _FileSharedMemory:
    """File-backed mmap fallback with the same interface as multiprocessing.shared_memory.SharedMemory.

    Used only when OS POSIX shm_open fails with PermissionError (e.g., restricted /dev/shm containers).
    """

    def __init__(self, path: Path, size: int, create: bool):
        self._path = path
        self.name = f"{_FILE_PREFIX}{path}"
        flags = os.O_RDWR | (os.O_CREAT | os.O_EXCL if create else 0)
        self._fd = os.open(str(path), flags, 0o600)
        try:
            if create:
                os.ftruncate(self._fd, size)
                map_size = size
            else:
                map_size = os.fstat(self._fd).st_size
            self._mm: mmap.mmap | None = mmap.mmap(self._fd, map_size, access=mmap.ACCESS_WRITE)
            self.buf: memoryview | None = memoryview(self._mm)
        except BaseException:
            os.close(self._fd)
            if create:
                try:
                    path.unlink()
                except FileNotFoundError:
                    pass
            raise

    def close(self) -> None:
        if self.buf is not None:
            self.buf.release()
            self.buf = None
        if self._mm is not None:
            self._mm.close()
            self._mm = None
        if self._fd >= 0:
            os.close(self._fd)
            self._fd = -1

    def unlink(self) -> None:
        try:
            self._path.unlink()
        except FileNotFoundError:
            pass


class ShmBus:
    """SharedMemory IPC bus with seqlock snapshots and lock-free state ring buffer."""

    def __init__(self, shm: SharedMemory | _FileSharedMemory, ring_capacity: int, owner: bool):
        self._shm: SharedMemory | _FileSharedMemory | None = shm
        self.name: str = shm.name
        self.ring_capacity: int = int(ring_capacity)
        self._owner: bool = owner
        self._closed: bool = False

        buf = shm.buf
        self._state_seq = np.ndarray((1,), dtype="<u8", buffer=buf, offset=STATE_SEQ_OFF)
        self._relay_seq = np.ndarray((1,), dtype="<u8", buffer=buf, offset=RELAY_SEQ_OFF)
        self._ring_written = np.ndarray((1,), dtype="<u8", buffer=buf, offset=RING_WRITTEN_OFF)
        self._ring = np.ndarray((self.ring_capacity, N_FIELDS), dtype="<f8", buffer=buf, offset=RING_DATA_OFF)

    @classmethod
    def create(
        cls,
        window_s: float = 20.0,
        ring_capacity: int | None = None,
        name: str | None = None,
    ) -> ShmBus:
        """Allocate and initialize a new SharedMemory bus (called by the parent/UI process)."""
        cap = default_ring_capacity(window_s) if ring_capacity is None else max(1, int(ring_capacity))
        total_bytes = RING_DATA_OFF + cap * PKT_SIZE
        shm: SharedMemory | _FileSharedMemory
        if name is not None and name.startswith(_FILE_PREFIX):
            shm = _FileSharedMemory(Path(name[len(_FILE_PREFIX):]), total_bytes, create=True)
        else:
            try:
                shm = SharedMemory(name=name, create=True, size=total_bytes)
            except PermissionError:
                tag = name or f"hexashm_{os.getpid()}_{secrets.token_hex(6)}"
                path = Path(tempfile.gettempdir()) / f"{tag}.bin"
                shm = _FileSharedMemory(path, total_bytes, create=True)
        try:
            # Zero header, control block, and both seqlock slots
            shm.buf[:RING_DATA_OFF] = bytes(RING_DATA_OFF)
            HDR_STRUCT.pack_into(shm.buf, CTRL_OFF, MAGIC, VERSION, cap)
            return cls(shm, cap, owner=True)
        except BaseException:
            shm.close()
            try:
                shm.unlink()
            except FileNotFoundError:
                pass
            raise

    @classmethod
    def attach(cls, name: str, ring_capacity: int | None = None) -> ShmBus:
        """Attach to an existing SharedMemory bus by name (called by worker processes)."""
        shm: SharedMemory | _FileSharedMemory
        if name.startswith(_FILE_PREFIX):
            shm = _FileSharedMemory(Path(name[len(_FILE_PREFIX):]), 0, create=False)
        elif sys.version_info >= (3, 13):
            shm = SharedMemory(name=name, create=False, track=False)
        else:
            shm = SharedMemory(name=name, create=False)
            if sys.platform != "win32":
                try:
                    from multiprocessing import resource_tracker
                    resource_tracker.unregister(shm._name, "shared_memory")
                except Exception:
                    pass
        try:
            magic, version, hdr_cap = HDR_STRUCT.unpack_from(shm.buf, CTRL_OFF)
            if magic != MAGIC or version != VERSION:
                raise ValueError(f"Invalid ShmBus header: magic=0x{magic:x}, version={version}")
            if ring_capacity is not None and int(ring_capacity) != hdr_cap:
                raise ValueError(f"ring_capacity mismatch: expected {ring_capacity}, header has {hdr_cap}")
            return cls(shm, hdr_cap, owner=False)
        except BaseException:
            shm.close()
            raise

    def close(self) -> None:
        """Release all buffer views and close this process's SharedMemory handle."""
        if self._closed:
            return
        self._closed = True
        # Drop all ndarray buffer views BEFORE calling SharedMemory.close() to avoid BufferError.
        self._state_seq = None
        self._relay_seq = None
        self._ring_written = None
        self._ring = None
        if self._shm is not None:
            self._shm.close()

    def unlink(self) -> None:
        """Remove the SharedMemory segment from the OS (call once from the creator after workers exit)."""
        if self._shm is not None:
            try:
                self._shm.unlink()
            except FileNotFoundError:
                pass

    def __enter__(self) -> ShmBus:
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()
        if self._owner:
            self.unlink()

    # --- Control block (UI -> workers) ---

    @property
    def start_code(self) -> int:
        v = int(self._shm.buf[START_FLAG_OFF])
        return v if v in (0, 2, 3) else (1 if v else 0)

    @start_code.setter
    def start_code(self, value: int) -> None:
        v = int(value)
        self._shm.buf[START_FLAG_OFF] = v if v in (0, 2, 3) else (1 if v else 0)

    @property
    def start_flag(self) -> bool:
        return self.start_code in (1, 2)

    @start_flag.setter
    def start_flag(self, value: bool) -> None:
        self.start_code = 1 if value else 0

    @property
    def home_xyz_mm(self) -> tuple[float, float, float]:
        return HOME_XYZ_STRUCT.unpack_from(self._shm.buf, HOME_XYZ_OFF)

    @home_xyz_mm.setter
    def home_xyz_mm(self, value) -> None:
        h = tuple(float(v) for v in value)
        if len(h) != 3:
            raise ValueError(f"home_xyz_mm must have 3 elements [sway, surge, heave], got {value!r}")
        HOME_XYZ_STRUCT.pack_into(self._shm.buf, HOME_XYZ_OFF, h[0], h[1], h[2])

    @property
    def cmd_stop(self) -> bool:
        return bool(self._shm.buf[CMD_STOP_OFF])

    @cmd_stop.setter
    def cmd_stop(self, value: bool) -> None:
        self._shm.buf[CMD_STOP_OFF] = 1 if value else 0

    @property
    def relay_stop(self) -> bool:
        return bool(self._shm.buf[RELAY_STOP_OFF])

    @relay_stop.setter
    def relay_stop(self, value: bool) -> None:
        self._shm.buf[RELAY_STOP_OFF] = 1 if value else 0

    @property
    def rx_stop(self) -> bool:
        return bool(self._shm.buf[RX_STOP_OFF])

    @rx_stop.setter
    def rx_stop(self, value: bool) -> None:
        self._shm.buf[RX_STOP_OFF] = 1 if value else 0

    @property
    def n_trials(self) -> int:
        return struct.unpack_from("<i", self._shm.buf, N_TRIALS_OFF)[0]

    @n_trials.setter
    def n_trials(self, value: int) -> None:
        struct.pack_into("<i", self._shm.buf, N_TRIALS_OFF, int(value))

    @property
    def wake_req(self) -> int:
        return struct.unpack_from("<I", self._shm.buf, WAKE_REQ_OFF)[0]

    @wake_req.setter
    def wake_req(self, value: int) -> None:
        struct.pack_into("<I", self._shm.buf, WAKE_REQ_OFF, int(value) & 0xFFFFFFFF)

    @property
    def wake_mode(self) -> int:
        return int(self._shm.buf[WAKE_MODE_OFF])

    @wake_mode.setter
    def wake_mode(self, value: int) -> None:
        self._shm.buf[WAKE_MODE_OFF] = int(value) & 0xFF

    def request_wake(self) -> int:
        self.wake_mode = 0
        nxt = (self.wake_req + 1) & 0xFFFFFFFF
        if nxt == 0:
            nxt = 1
        self.wake_req = nxt
        return nxt

    def request_heave_cal(self) -> int:
        """Trigger the unloaded 4-move vertical heave calibration sweep (±45 mm) on relay_worker."""
        self.wake_mode = 1
        nxt = (self.wake_req + 1) & 0xFFFFFFFF
        if nxt == 0:
            nxt = 1
        self.wake_req = nxt
        return nxt

    @property
    def wake_ack(self) -> int:
        return struct.unpack_from("<I", self._shm.buf, WAKE_ACK_OFF)[0]

    @wake_ack.setter
    def wake_ack(self, value: int) -> None:
        struct.pack_into("<I", self._shm.buf, WAKE_ACK_OFF, int(value) & 0xFFFFFFFF)

    @property
    def wake_active(self) -> bool:
        return bool(self._shm.buf[WAKE_ACTIVE_OFF])

    @wake_active.setter
    def wake_active(self, value: bool) -> None:
        self._shm.buf[WAKE_ACTIVE_OFF] = 1 if value else 0

    @property
    def kneel_req(self) -> int:
        return struct.unpack_from("<I", self._shm.buf, KNEEL_REQ_OFF)[0]

    @kneel_req.setter
    def kneel_req(self, value: int) -> None:
        struct.pack_into("<I", self._shm.buf, KNEEL_REQ_OFF, int(value) & 0xFFFFFFFF)

    def request_kneel(self) -> int:
        nxt = (self.kneel_req + 1) & 0xFFFFFFFF
        if nxt == 0:
            nxt = 1
        self.kneel_req = nxt
        return nxt

    @property
    def kneel_ack(self) -> int:
        return struct.unpack_from("<I", self._shm.buf, KNEEL_ACK_OFF)[0]

    @kneel_ack.setter
    def kneel_ack(self, value: int) -> None:
        struct.pack_into("<I", self._shm.buf, KNEEL_ACK_OFF, int(value) & 0xFFFFFFFF)

    @property
    def lift_req(self) -> int:
        return struct.unpack_from("<I", self._shm.buf, LIFT_REQ_OFF)[0]

    @lift_req.setter
    def lift_req(self, value: int) -> None:
        struct.pack_into("<I", self._shm.buf, LIFT_REQ_OFF, int(value) & 0xFFFFFFFF)

    def request_ready_position(self) -> int:
        nxt = (self.lift_req + 1) & 0xFFFFFFFF
        if nxt == 0:
            nxt = 1
        self.lift_req = nxt
        return nxt

    @property
    def lift_ack(self) -> int:
        return struct.unpack_from("<I", self._shm.buf, LIFT_ACK_OFF)[0]

    @lift_ack.setter
    def lift_ack(self, value: int) -> None:
        struct.pack_into("<I", self._shm.buf, LIFT_ACK_OFF, int(value) & 0xFFFFFFFF)

    @property
    def cancel_transition(self) -> int:
        return struct.unpack_from("<I", self._shm.buf, CANCEL_TRANSITION_OFF)[0]

    @cancel_transition.setter
    def cancel_transition(self, value: int) -> None:
        struct.pack_into("<I", self._shm.buf, CANCEL_TRANSITION_OFF, int(value) & 0xFFFFFFFF)

    def cancel_platform_transition(self) -> int:
        nxt = (self.cancel_transition + 1) & 0xFFFFFFFF
        if nxt == 0:
            nxt = 1
        self.cancel_transition = nxt
        return nxt

    @property
    def platform_mode_code(self) -> int:
        return struct.unpack_from("<I", self._shm.buf, PLATFORM_MODE_OFF)[0]

    @platform_mode_code.setter
    def platform_mode_code(self, value: int) -> None:
        struct.pack_into("<I", self._shm.buf, PLATFORM_MODE_OFF, int(value) & 0xFFFFFFFF)

    @property
    def platform_mode(self) -> str:
        return PLATFORM_MODE_NAMES.get(self.platform_mode_code, "init")

    @platform_mode.setter
    def platform_mode(self, value: int | str) -> None:
        if isinstance(value, str):
            code = PLATFORM_MODE_CODES.get(value.strip().lower())
            if code is None:
                raise ValueError(f"Unknown platform_mode {value!r}")
            self.platform_mode_code = code
        else:
            self.platform_mode_code = int(value)

    # --- Latest state slot (single writer: IO worker) ---

    def write_state(
        self,
        raw_packet: bytes | bytearray | memoryview | None,
        *,
        host_mono_s: float,
        received: int,
        lost: int,
        bad: int,
        rate_hz: float,
        max_gap_ms: float,
        seq_gaps: int,
        cmd_sent: int,
        io_alive: int | bool = 1,
    ) -> None:
        """Seqlock-protected write of the latest state packet and IO counters."""
        buf = self._shm.buf
        seq = int(self._state_seq[0])
        self._state_seq[0] = seq + 1  # odd: writer active
        if raw_packet is not None:
            buf[STATE_RAW_OFF:STATE_RAW_END] = raw_packet
        STATE_META_STRUCT.pack_into(
            buf,
            STATE_META_OFF,
            float(host_mono_s),
            int(received),
            int(lost),
            int(bad),
            float(rate_hz),
            float(max_gap_ms),
            int(seq_gaps),
            int(cmd_sent),
            1 if io_alive else 0,
        )
        self._state_seq[0] = seq + 2  # even: committed

    def read_state_raw(self, max_retries: int = 64) -> tuple[bytes, tuple] | None:
        """Lock-free consistent snapshot -> (raw_312_bytes, meta_tuple) or None if never written."""
        buf = self._shm.buf
        for attempt in range(max_retries):
            s1 = int(self._state_seq[0])
            if s1 == 0:
                return None
            if s1 & 1:
                if attempt >= 8:
                    time.sleep(0.0)
                continue
            blob = bytes(buf[STATE_RAW_OFF:STATE_META_END])
            s2 = int(self._state_seq[0])
            if s1 == s2:
                raw_pkt = blob[:PKT_SIZE]
                meta = STATE_META_STRUCT.unpack_from(blob, PKT_SIZE)
                return raw_pkt, meta
        return None

    def read_state(self, unpack_state: bool = True) -> dict | None:
        """Lock-free consistent read of the latest state slot as a dict."""
        snap = self.read_state_raw()
        if snap is None:
            return None
        raw_pkt, meta = snap
        host_mono_s, received, lost, bad, rate_hz, max_gap_ms, seq_gaps, cmd_sent, io_alive = meta
        state_obj = packet.unpack(raw_pkt) if (unpack_state and received > 0) else None
        return {
            "raw": raw_pkt,
            "state": state_obj,
            "host_mono_s": host_mono_s,
            "received": received,
            "lost": lost,
            "bad": bad,
            "rate_hz": rate_hz,
            "max_gap_ms": max_gap_ms,
            "seq_gaps": seq_gaps,
            "cmd_sent": cmd_sent,
            "io_alive": bool(io_alive),
        }

    # --- State ring buffer (single writer: IO worker) ---

    def push_ring_bytes(self, raw_packet: bytes | bytearray | memoryview) -> int:
        """Write one raw 312-byte packet into the next ring slot and advance ring_written."""
        n = int(self._ring_written[0])
        slot = n % self.ring_capacity
        off = RING_DATA_OFF + slot * PKT_SIZE
        self._shm.buf[off:off + PKT_SIZE] = raw_packet
        self._ring_written[0] = n + 1
        return n + 1

    @property
    def ring_written(self) -> int:
        return int(self._ring_written[0])

    def snapshot(self, last: int | None = None) -> np.ndarray | None:
        """Lock-free copy of the newest `last` ring rows (oldest first), shape (m, 39), or None."""
        size = self.ring_capacity
        out = None
        for _ in range(8):
            n1 = int(self._ring_written[0])
            if n1 == 0:
                return None
            m = min(n1, size) if last is None else min(n1, size, int(last))
            if m <= 0:
                return None
            idx = n1 % size
            if m <= idx:
                out = self._ring[idx - m:idx].copy()
            else:
                tail = m - idx
                out = np.empty((m, N_FIELDS), dtype="<f8")
                out[:tail] = self._ring[size - tail:]
                out[tail:] = self._ring[:idx]
            n2 = int(self._ring_written[0])
            delta = n2 - n1
            if delta <= size - m:
                return out
            # Writer lapped the oldest `overlap` rows during copy; drop those rows if partial
            overlap = delta - (size - m)
            if 0 < overlap < m:
                out = out[overlap:]
        return out

    # --- Latest relay slot (single writer: relay worker) ---

    def write_relay(
        self,
        *,
        relay_t: float,
        sg_t: float,
        sg_seq: float,
        cmd_xyz,
        act_xyz,
        act_rpy,
        dev_state: int,
        read_err: int,
        ready: bool | int,
        has_pose: bool | int,
        stalls: int,
        rate_hz: float,
        max_dt_ms: float,
        read_failures: int,
        fault_msg: str | None = None,
        blind_msg: str | None = None,
        relay_alive: bool | int = 1,
    ) -> None:
        """Seqlock-protected write of the latest relay status and pose."""
        buf = self._shm.buf
        seq = int(self._relay_seq[0])
        self._relay_seq[0] = seq + 1  # odd: writer active
        RELAY_STRUCT.pack_into(
            buf,
            RELAY_PAYLOAD_OFF,
            float(relay_t),
            float(sg_t),
            float(sg_seq),
            float(cmd_xyz[0]),
            float(cmd_xyz[1]),
            float(cmd_xyz[2]),
            float(act_xyz[0]),
            float(act_xyz[1]),
            float(act_xyz[2]),
            float(act_rpy[0]),
            float(act_rpy[1]),
            float(act_rpy[2]),
            int(dev_state),
            float(rate_hz),
            float(max_dt_ms),
            int(read_err),
            int(stalls),
            int(read_failures),
            1 if ready else 0,
            1 if has_pose else 0,
            1 if relay_alive else 0,
            _encode_msg(fault_msg),
            _encode_msg(blind_msg),
        )
        self._relay_seq[0] = seq + 2  # even: committed

    def read_relay(self, max_retries: int = 64) -> dict | None:
        """Lock-free consistent read of the latest relay slot as a dict, or None if unwritten."""
        buf = self._shm.buf
        for attempt in range(max_retries):
            s1 = int(self._relay_seq[0])
            if s1 == 0:
                return None
            if s1 & 1:
                if attempt >= 8:
                    time.sleep(0.0)
                continue
            blob = bytes(buf[RELAY_PAYLOAD_OFF:RELAY_PAYLOAD_END])
            s2 = int(self._relay_seq[0])
            if s1 == s2:
                v = RELAY_STRUCT.unpack(blob)
                return {
                    "relay_t": v[0],
                    "sg_t": v[1],
                    "sg_seq": v[2],
                    "cmd_xyz": np.array(v[3:6], dtype=float),
                    "act_xyz": np.array(v[6:9], dtype=float),
                    "act_rpy": np.array(v[9:12], dtype=float),
                    "dev_state": int(v[12]),
                    "rate_hz": v[13],
                    "max_dt_ms": v[14],
                    "read_err": int(v[15]),
                    "stalls": int(v[16]),
                    "read_failures": int(v[17]),
                    "ready": bool(v[18]),
                    "has_pose": bool(v[19]),
                    "relay_alive": bool(v[20]),
                    "fault_msg": _decode_msg(v[21]),
                    "blind_msg": _decode_msg(v[22]),
                }
        return None


class _SockProxy:
    """Tiny socket-like proxy so live_view.update() / Session.poll() can call rx.sock.getsockname()[1]."""

    def __init__(self, port: int):
        self._port = int(port)

    def getsockname(self) -> tuple[str, int]:
        return ("0.0.0.0", self._port)


class ShmReceiverView:
    """Duck-typed Receiver view backed by ShmBus for live_view, scene3d, and Session."""

    def __init__(self, bus: ShmBus, port: int = packet.DEFAULT_PORT):
        self._bus = bus
        self.port = int(port)
        self.sock = _SockProxy(self.port)
        self._last_snap_meta: dict | None = None
        self._last_snap_full: dict | None = None

    def _snap(self, unpack_state: bool = False) -> dict | None:
        snap = self._bus.read_state(unpack_state=unpack_state)
        if snap is not None:
            self._last_snap_meta = snap
            if unpack_state:
                self._last_snap_full = snap
            return snap
        return self._last_snap_full if unpack_state else (self._last_snap_meta or self._last_snap_full)

    @property
    def last(self) -> packet.State | None:
        snap = self._snap(unpack_state=True)
        return None if snap is None else snap["state"]

    def snapshot(self, last: int | None = None) -> np.ndarray | None:
        return self._bus.snapshot(last=last)

    @property
    def received(self) -> int:
        snap = self._snap()
        return 0 if snap is None else snap["received"]

    @property
    def lost(self) -> int:
        snap = self._snap()
        return 0 if snap is None else snap["lost"]

    @property
    def bad(self) -> int:
        snap = self._snap()
        return 0 if snap is None else snap["bad"]

    @property
    def rate(self) -> float:
        snap = self._snap()
        return 0.0 if snap is None else snap["rate_hz"]

    @property
    def max_gap_ms(self) -> float:
        snap = self._snap()
        return 0.0 if snap is None else snap["max_gap_ms"]

    @property
    def seq_gaps(self) -> int:
        snap = self._snap()
        return 0 if snap is None else snap["seq_gaps"]

    @property
    def cmd_sent(self) -> int:
        snap = self._snap()
        return 0 if snap is None else snap["cmd_sent"]

    @property
    def io_alive(self) -> bool:
        snap = self._snap()
        return False if snap is None else snap["io_alive"]

    @property
    def stop(self) -> bool:
        return self._bus.rx_stop

    @stop.setter
    def stop(self, value: bool) -> None:
        self._bus.rx_stop = bool(value)


class ShmPoseView:
    """Duck-typed Relay/Pose view backed by ShmBus for Session, live_view.start_scene, and run_expt."""

    def __init__(self, bus: ShmBus):
        self._bus = bus
        self._last_snap: dict | None = None

    def snapshot(self) -> dict | None:
        snap = self._bus.read_relay()
        if snap is not None:
            self._last_snap = snap
            return snap
        return self._last_snap

    @property
    def pose(self) -> tuple[np.ndarray, np.ndarray, int] | None:
        snap = self.snapshot()
        if snap is None or not snap["has_pose"]:
            return None
        return (snap["act_xyz"], snap["act_rpy"], snap["dev_state"])

    @property
    def ready(self) -> bool:
        snap = self.snapshot()
        return False if snap is None else snap["ready"]

    @property
    def fault(self) -> str | None:
        snap = self.snapshot()
        return None if snap is None else snap["fault_msg"]

    @property
    def blind(self) -> str | None:
        snap = self.snapshot()
        return None if snap is None else snap["blind_msg"]

    @property
    def stalls(self) -> int:
        snap = self.snapshot()
        return 0 if snap is None else snap["stalls"]

    @property
    def rate_hz(self) -> float:
        snap = self.snapshot()
        return 0.0 if snap is None else snap["rate_hz"]

    @property
    def max_dt_ms(self) -> float:
        snap = self.snapshot()
        return 0.0 if snap is None else snap["max_dt_ms"]

    @property
    def read_failures(self) -> int:
        snap = self.snapshot()
        return 0 if snap is None else snap["read_failures"]

    def request_wake(self) -> int:
        return self._bus.request_wake()

    def request_heave_cal(self) -> int:
        return self._bus.request_heave_cal()

    @property
    def wake_ack(self) -> int:
        return self._bus.wake_ack

    @property
    def wake_active(self) -> bool:
        return self._bus.wake_active

    def request_kneel(self) -> int:
        return self._bus.request_kneel()

    def request_ready_position(self) -> int:
        return self._bus.request_ready_position()

    def cancel_platform_transition(self) -> int:
        return self._bus.cancel_platform_transition()

    @property
    def kneel_ack(self) -> int:
        return self._bus.kneel_ack

    @property
    def lift_ack(self) -> int:
        return self._bus.lift_ack

    @property
    def platform_mode_code(self) -> int:
        return self._bus.platform_mode_code

    @property
    def platform_mode(self) -> str:
        return self._bus.platform_mode

    @property
    def home_xyz_mm(self) -> tuple[float, float, float]:
        return self._bus.home_xyz_mm

    @home_xyz_mm.setter
    def home_xyz_mm(self, value) -> None:
        self._bus.home_xyz_mm = value

    @property
    def alive(self) -> bool:
        snap = self.snapshot()
        return False if snap is None else snap["relay_alive"]


class ShmCommanderView:
    """Duck-typed Commander view backed by ShmBus for Session and shutdown helpers."""

    def __init__(self, bus: ShmBus):
        self._bus = bus

    @property
    def start_code(self) -> int:
        return self._bus.start_code

    @start_code.setter
    def start_code(self, value: int) -> None:
        self._bus.start_code = int(value)

    @property
    def start_flag(self) -> bool:
        return self._bus.start_flag

    @start_flag.setter
    def start_flag(self, value: bool) -> None:
        self._bus.start_flag = bool(value)

    @property
    def home_xyz_mm(self) -> tuple[float, float, float]:
        return self._bus.home_xyz_mm

    @home_xyz_mm.setter
    def home_xyz_mm(self, value) -> None:
        self._bus.home_xyz_mm = value

    @property
    def running(self) -> bool:
        return not self._bus.cmd_stop

    @running.setter
    def running(self, value: bool) -> None:
        self._bus.cmd_stop = not bool(value)

    @property
    def sent(self) -> int:
        snap = self._bus.read_state(unpack_state=False)
        return 0 if snap is None else snap["cmd_sent"]
