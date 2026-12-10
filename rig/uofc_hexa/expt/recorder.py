"""Crash-safe binary stream recording, recovery, and 1 kHz aligned session export.

Binary stream format (.bin):
  [0..8)            magic = b"HXSTRM01"
  [8..12)           uint32 little-endian header_len
  [12..12+hlen)     UTF-8 JSON header: format, version, record_size, fields, meta
  [12+hlen..EOF)    contiguous fixed-size little-endian binary records

Records are buffered in a bytearray and flushed every `flush_rows` rows (and on close),
so even a hard kill or power loss preserves every flushed record and read_binary_stream()
cleanly ignores any truncated trailing bytes.
"""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import struct
from typing import Any

import numpy as np

from uofc_hexa.expt import forces, packet, relay
from uofc_hexa.hexapod import level_move as lm

STREAM_MAGIC = b"HXSTRM01"
STREAM_VERSION = 1
_HDR_LEN_STRUCT = struct.Struct("<I")

STATE_REC_FIELDS = ["host_t"] + list(packet.FIELDS)  # 46 float64 = 368 B (v3)
STATE_REC_DTYPE = np.dtype([(f, "<f8") for f in STATE_REC_FIELDS])
assert STATE_REC_DTYPE.itemsize == 8 + packet.SIZE

RELAY_REC_FIELDS = ["sg_seq"] + list(relay.FIELDS)  # 18 float64 = 144 B
RELAY_REC_DTYPE = np.dtype([(f, "<f8") for f in RELAY_REC_FIELDS])
assert RELAY_REC_DTYPE.itemsize == 144

_COL = {f: i for i, f in enumerate(packet.FIELDS)}
_RCOL = {f: i for i, f in enumerate(relay.FIELDS)}
_AI0 = _COL["ai1"]

CSV_COLUMNS = [
    "t", "seq", "state", "trial", "events",
    "sp_sway", "sp_surge", "sp_heave",
    "pose_sway", "pose_surge", "pose_heave",
    "rpy_roll", "rpy_pitch", "rpy_yaw",
    "cop_x", "cop_y",
    "R_Fx", "R_Fy", "R_Fz", "R_Mx", "R_My", "R_Mz",
    "L_Fx", "L_Fy", "L_Fz", "L_Mx", "L_My", "L_Mz",
]
_CSV_FMT = (
    ["%.6f", "%.0f", "%.0f", "%.0f", "%.0f"]
    + ["%.4f"] * 6
    + ["%.6f"] * 3
    + ["%.4f"] * 2
    + ["%.4f"] * 12
)


def _dtype_to_spec(dt: np.dtype) -> list[list[str]]:
    if not dt.names:
        raise ValueError("record_dtype must be a structured numpy dtype with named fields")
    return [[name, dt.fields[name][0].str] for name in dt.names]


class BinaryStreamWriter:
    """Crash-safe buffered binary writer for fixed-size structured records."""

    def __init__(
        self,
        path: str | Path,
        record_dtype: np.dtype,
        flush_rows: int = 1000,
        meta: dict[str, Any] | None = None,
    ):
        self.path = Path(path)
        self.dtype = np.dtype(record_dtype)
        self.record_size = self.dtype.itemsize
        self.flush_rows = max(1, int(flush_rows))
        self.rows_written = 0
        self._buffered_rows = 0
        self._buf = bytearray()
        self._closed = False

        # Fast struct packer when all fields are scalar '<f8' (true for state and relay streams)
        self._f8_struct: struct.Struct | None = None
        if self.dtype.names and all(self.dtype.fields[n][0] == np.dtype("<f8") for n in self.dtype.names):
            self._f8_struct = struct.Struct("<" + "d" * len(self.dtype.names))

        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._fp = self.path.open("wb")
        header = {
            "format": "uofc_hexa_stream",
            "version": STREAM_VERSION,
            "record_size": self.record_size,
            "fields": _dtype_to_spec(self.dtype),
            "created_utc": datetime.now(timezone.utc).isoformat(),
        }
        if meta:
            header["meta"] = meta
        hdr_bytes = json.dumps(header, separators=(",", ":")).encode("utf-8")
        self._fp.write(STREAM_MAGIC)
        self._fp.write(_HDR_LEN_STRUCT.pack(len(hdr_bytes)))
        self._fp.write(hdr_bytes)
        self._fp.flush()

    def write_bytes(self, raw: bytes | bytearray | memoryview) -> None:
        """Append one exact-size binary record."""
        if len(raw) != self.record_size:
            raise ValueError(f"Expected {self.record_size} bytes, got {len(raw)}")
        self._buf.extend(raw)
        self.rows_written += 1
        self._buffered_rows += 1
        if self._buffered_rows >= self.flush_rows:
            self.flush()

    def write_parts(self, *parts: bytes | bytearray | memoryview) -> None:
        """Append one binary record split across chunks (e.g. 8-byte host_t + 312-byte packet)."""
        total = sum(len(p) for p in parts)
        if total != self.record_size:
            raise ValueError(f"Expected {self.record_size} bytes total, got {total}")
        for p in parts:
            self._buf.extend(p)
        self.rows_written += 1
        self._buffered_rows += 1
        if self._buffered_rows >= self.flush_rows:
            self.flush()

    def write_row(self, *values: float) -> None:
        """Pack and append one record from positional field values."""
        if self._f8_struct is not None:
            self._buf.extend(self._f8_struct.pack(*values))
        else:
            rec = np.array([tuple(values)], dtype=self.dtype)
            self._buf.extend(rec.tobytes())
        self.rows_written += 1
        self._buffered_rows += 1
        if self._buffered_rows >= self.flush_rows:
            self.flush()

    def flush(self) -> None:
        """Flush buffered records to the OS file buffer."""
        if self._closed:
            return
        if self._buf:
            self._fp.write(self._buf)
            self._buf.clear()
            self._buffered_rows = 0
        self._fp.flush()

    def close(self) -> None:
        if self._closed:
            return
        self.flush()
        self._fp.close()
        self._closed = True

    def __enter__(self) -> BinaryStreamWriter:
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()


def read_binary_stream(path: str | Path) -> tuple[dict[str, Any], np.ndarray]:
    """Read a binary stream file into (header_dict, structured_ndarray).

    Gracefully discards any partial trailing record left by an abrupt crash.
    """
    p = Path(path)
    raw = p.read_bytes()
    if len(raw) < len(STREAM_MAGIC) + 4:
        raise ValueError(f"Truncated stream header in {p}")
    if raw[:len(STREAM_MAGIC)] != STREAM_MAGIC:
        raise ValueError(f"Invalid stream magic in {p}: {raw[:8]!r}")
    (hdr_len,) = _HDR_LEN_STRUCT.unpack_from(raw, len(STREAM_MAGIC))
    hdr_start = len(STREAM_MAGIC) + 4
    hdr_end = hdr_start + hdr_len
    if hdr_end > len(raw):
        raise ValueError(f"Truncated JSON header in {p}")
    header: dict[str, Any] = json.loads(raw[hdr_start:hdr_end].decode("utf-8"))
    if header.get("version") != STREAM_VERSION:
        raise ValueError(f"Unsupported stream version {header.get('version')} in {p}")

    dtype = np.dtype([(name, fmt) for name, fmt in header["fields"]])
    rec_size = dtype.itemsize
    if rec_size != int(header["record_size"]):
        raise ValueError(f"Record size mismatch in {p}: header={header['record_size']}, dtype={rec_size}")

    payload = memoryview(raw)[hdr_end:]
    n_complete = len(payload) // rec_size
    remainder = len(payload) % rec_size
    header["truncated_bytes"] = remainder
    header["rows"] = n_complete
    if n_complete == 0:
        return header, np.empty(0, dtype=dtype)
    arr = np.frombuffer(payload[:n_complete * rec_size], dtype=dtype).copy()
    return header, arr


def _dedup_sorted_by_t(t_arr: np.ndarray, y_arr: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Keep finite rows sorted by timestamp; for duplicate timestamps keep the latest sample."""
    finite_t = np.isfinite(t_arr)
    if y_arr.ndim == 1:
        finite_y = np.isfinite(y_arr)
    else:
        finite_y = np.all(np.isfinite(y_arr), axis=tuple(range(1, y_arr.ndim)))
    mask = finite_t & finite_y
    if not np.any(mask):
        return np.empty(0, dtype=float), np.empty((0,) + y_arr.shape[1:], dtype=float)
    t_f = t_arr[mask]
    y_f = y_arr[mask]
    order = np.argsort(t_f, kind="mergesort")
    t_s = t_f[order]
    y_s = y_f[order]
    keep = np.empty(len(t_s), dtype=bool)
    keep[:-1] = np.diff(t_s) > 0.0
    keep[-1] = True
    return t_s[keep], y_s[keep]


def _interp_2d_with_gaps(
    grid_t: np.ndarray,
    src_t: np.ndarray,
    src_y: np.ndarray,
    max_gap_s: float | None = None,
    bad_t: np.ndarray | None = None,
) -> np.ndarray:
    """Linearly interpolate (M, K) onto `grid_t` (N,), leaving NaN outside span or across dead gaps."""
    n = len(grid_t)
    k = src_y.shape[1]
    out = np.full((n, k), np.nan, dtype=float)
    if n == 0 or len(src_t) == 0:
        return out
    if len(src_t) == 1:
        exact = grid_t == src_t[0]
        if np.any(exact):
            out[exact] = src_y[0]
        return out

    for j in range(k):
        out[:, j] = np.interp(grid_t, src_t, src_y[:, j], left=np.nan, right=np.nan)

    # Mask out dead spans where adjacent valid samples are too far apart or bracket an error reading
    gap_indices: set[int] = set()
    if max_gap_s is not None:
        dt = np.diff(src_t)
        gap_indices.update(int(i) for i in np.flatnonzero(dt > max_gap_s))
    if bad_t is not None and len(bad_t) > 0:
        # For each bad timestamp, find the interval (src_t[i], src_t[i+1]) containing it
        pos = np.searchsorted(src_t, bad_t, side="right") - 1
        valid_pos = pos[(pos >= 0) & (pos < len(src_t) - 1)]
        for i in np.unique(valid_pos):
            gap_indices.add(int(i))
    for i in gap_indices:
        t0, t1 = src_t[i], src_t[i + 1]
        out[(grid_t > t0) & (grid_t < t1)] = np.nan
    return out


def _zoh_1d(grid_t: np.ndarray, src_t: np.ndarray, src_y: np.ndarray) -> np.ndarray:
    """Zero-order hold onto `grid_t` within [src_t[0], src_t[-1]], NaN outside."""
    out = np.full(len(grid_t), np.nan, dtype=float)
    if len(grid_t) == 0 or len(src_t) == 0:
        return out
    idx = np.searchsorted(src_t, grid_t, side="right") - 1
    inside = (grid_t >= src_t[0]) & (grid_t <= src_t[-1]) & (idx >= 0)
    out[inside] = src_y[idx[inside]]
    return out


def _align_relay_to_1khz(
    sg_t_grid: np.ndarray,
    relay_data: np.ndarray,
) -> dict[str, np.ndarray]:
    """Align 100 Hz relay rows onto the exact 1 kHz Speedgoat `t` grid."""
    n = len(sg_t_grid)
    cmd_1khz = np.full((n, 3), np.nan, dtype=float)
    pose_1khz = np.full((n, 3), np.nan, dtype=float)
    rpy_1khz = np.full((n, 3), np.nan, dtype=float)
    dev_state_1khz = np.full(n, np.nan, dtype=float)
    read_err_1khz = np.full(n, np.nan, dtype=float)

    if n == 0 or len(relay_data) == 0:
        return {
            "cmd_1khz_mm": cmd_1khz,
            "pose_1khz_mm": pose_1khz,
            "rpy_1khz_rad": rpy_1khz,
            "dev_state_1khz": dev_state_1khz,
            "read_err_1khz": read_err_1khz,
        }

    r_sg_t = relay_data[:, _RCOL["sg_t"]]
    cmd_raw = relay_data[:, [_RCOL["cmd_sway"], _RCOL["cmd_surge"], _RCOL["cmd_heave"]]]
    act_raw = relay_data[:, [_RCOL["act_sway"], _RCOL["act_surge"], _RCOL["act_heave"]]]
    rpy_raw = relay_data[:, [_RCOL["roll"], _RCOL["pitch"], _RCOL["yaw"]]]
    dev_raw = relay_data[:, _RCOL["dev_state"]]
    err_raw = relay_data[:, _RCOL["read_err"]]

    # Command alignment (valid wherever sg_t and cmd are finite)
    t_cmd, y_cmd = _dedup_sorted_by_t(r_sg_t, cmd_raw)
    cmd_1khz = _interp_2d_with_gaps(sg_t_grid, t_cmd, y_cmd, max_gap_s=1.0)

    # Pose & RPY alignment: only alive readbacks (read_err == 0 and finite pose+rpy)
    alive_mask = np.isfinite(r_sg_t) & (err_raw == 0.0)
    bad_mask = np.isfinite(r_sg_t) & (err_raw != 0.0)
    bad_t = r_sg_t[bad_mask]

    pose_rpy = np.hstack([act_raw, rpy_raw])
    t_pose, y_pose_rpy = _dedup_sorted_by_t(r_sg_t[alive_mask], pose_rpy[alive_mask])
    interp_pr = _interp_2d_with_gaps(sg_t_grid, t_pose, y_pose_rpy, max_gap_s=0.5, bad_t=bad_t)
    pose_1khz = interp_pr[:, :3]
    rpy_1khz = interp_pr[:, 3:6]

    # Discrete device status & read error via zero-order hold
    t_dev, y_dev = _dedup_sorted_by_t(r_sg_t, dev_raw)
    dev_state_1khz = _zoh_1d(sg_t_grid, t_dev, y_dev)
    t_err, y_err = _dedup_sorted_by_t(r_sg_t, err_raw)
    read_err_1khz = _zoh_1d(sg_t_grid, t_err, y_err)

    return {
        "cmd_1khz_mm": cmd_1khz,
        "pose_1khz_mm": pose_1khz,
        "rpy_1khz_rad": rpy_1khz,
        "dev_state_1khz": dev_state_1khz,
        "read_err_1khz": read_err_1khz,
    }


def compute_integrity_stats(
    data: np.ndarray,
    host_t: np.ndarray | None = None,
    relay_data: np.ndarray | None = None,
) -> dict[str, Any]:
    """Compute packet, timing, and relay integrity metrics from session arrays."""
    n = len(data)
    packets_lost = 0
    seq_gap_count = 0
    max_seq_gap = 0
    mean_dt_ms = 0.0
    max_dt_ms = 0.0
    effective_hz = 0.0
    sg_duration_s = 0.0
    host_duration_s = 0.0

    if n >= 2:
        seq = data[:, _COL["seq"]]
        seq_diff = np.diff(seq)
        gaps = seq_diff[seq_diff > 1.0]
        if len(gaps):
            missing = np.rint(gaps - 1.0).astype(np.int64)
            packets_lost = int(np.sum(missing))
            seq_gap_count = int(len(missing))
            max_seq_gap = int(np.max(missing))

        sg_t = data[:, _COL["t"]]
        sg_duration_s = float(sg_t[-1] - sg_t[0])

        use_host = (
            host_t is not None
            and len(host_t) == n
            and np.all(np.isfinite(host_t))
            and (host_t[-1] - host_t[0]) > 0.0
        )
        t_ref = host_t if use_host else sg_t
        if use_host:
            host_duration_s = float(host_t[-1] - host_t[0])
        dts = np.diff(t_ref)
        if len(dts):
            mean_dt_ms = float(np.mean(dts) * 1000.0)
            max_dt_ms = float(np.max(dts) * 1000.0)
        span = float(t_ref[-1] - t_ref[0])
        if span > 0.0:
            effective_hz = float((n - 1) / span)

    relay_rows = 0 if relay_data is None else int(len(relay_data))
    relay_stalls = 0
    relay_max_dt_ms = 0.0
    relay_mean_dt_ms = 0.0
    relay_read_errors = 0
    if relay_data is not None and len(relay_data) > 0:
        relay_read_errors = int(np.sum(relay_data[:, _RCOL["read_err"]] != 0.0))
        if len(relay_data) >= 2:
            r_dts = np.diff(relay_data[:, _RCOL["t"]])
            relay_mean_dt_ms = float(np.mean(r_dts) * 1000.0)
            relay_max_dt_ms = float(np.max(r_dts) * 1000.0)
            relay_stalls = int(np.sum(r_dts > lm.DEADLINE_S))

    return {
        "packets_received": int(n),
        "packets_lost": packets_lost,
        "seq_gap_count": seq_gap_count,
        "max_seq_gap": max_seq_gap,
        "mean_dt_ms": mean_dt_ms,
        "max_dt_ms": max_dt_ms,
        "effective_hz": effective_hz,
        "sg_duration_s": sg_duration_s,
        "host_duration_s": host_duration_s,
        "relay_rows": relay_rows,
        "relay_stalls": relay_stalls,
        "relay_mean_dt_ms": relay_mean_dt_ms,
        "relay_max_dt_ms": relay_max_dt_ms,
        "relay_read_errors": relay_read_errors,
    }


def _write_flat_csv(
    csv_path: Path,
    data: np.ndarray,
    pose_1khz_mm: np.ndarray,
    rpy_1khz_rad: np.ndarray,
    cop_mm: np.ndarray,
    forces_N: np.ndarray,
) -> None:
    """Write a flat 1 kHz CSV with Speedgoat state, aligned pose, CoP, and plate loads."""
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    n = len(data)
    if n == 0:
        csv_path.write_text(",".join(CSV_COLUMNS) + "\n", encoding="utf-8")
        return

    table = np.empty((n, len(CSV_COLUMNS)), dtype=float)
    table[:, 0] = data[:, _COL["t"]]
    table[:, 1] = data[:, _COL["seq"]]
    table[:, 2] = data[:, _COL["state"]]
    table[:, 3] = data[:, _COL["trial"]]
    table[:, 4] = data[:, _COL["events"]]
    table[:, 5] = data[:, _COL["sp_sway"]]
    table[:, 6] = data[:, _COL["sp_surge"]]
    table[:, 7] = data[:, _COL["sp_heave"]]
    table[:, 8:11] = pose_1khz_mm
    table[:, 11:14] = rpy_1khz_rad
    table[:, 14:16] = cop_mm
    table[:, 16:22] = forces_N[:, 0, :]  # Right plate Fx..Mz
    table[:, 22:28] = forces_N[:, 1, :]  # Left plate Fx..Mz

    with csv_path.open("w", encoding="utf-8", newline="") as fp:
        np.savetxt(
            fp,
            table,
            delimiter=",",
            header=",".join(CSV_COLUMNS),
            comments="",
            fmt=_CSV_FMT,
        )


def _struct_to_2d(arr: np.ndarray, field_names: list[str]) -> np.ndarray:
    """Extract named float64 fields from a structured 1D array into a contiguous (N, K) float64 array."""
    n = len(arr)
    if n == 0:
        return np.zeros((0, len(field_names)), dtype=float)
    present = set(arr.dtype.names or ())
    out = np.zeros((n, len(field_names)), dtype=float)
    for j, name in enumerate(field_names):
        if name in present:
            out[:, j] = arr[name]
    return out


def _trim_idle_window(
    data: np.ndarray,
    host_t: np.ndarray | None,
    relay_data: np.ndarray,
    relay_sg_seq: np.ndarray,
    *,
    pre_pad_s: float = 5.0,
    post_pad_s: float = 2.0,
) -> tuple[np.ndarray, np.ndarray | None, np.ndarray, np.ndarray, dict[str, Any]]:
    """Trim leading/trailing S_IDLE padding while keeping pre_pad_s before first active state
    and post_pad_s after last active state. Leaves quiet-stance (all-IDLE) runs untouched."""
    n = len(data)
    info: dict[str, Any] = {
        "trimmed": False,
        "trimmed_from_samples": int(n),
        "trimmed_to_samples": int(n),
        "trim_window_sg_t": None,
    }
    if n == 0:
        return data, host_t, relay_data, relay_sg_seq, info

    st = np.rint(data[:, _COL["state"]]).astype(int)
    active = np.flatnonzero(st != 0)
    if len(active) == 0:
        # Quiet-stance or record-only session with no Start: keep everything intact.
        return data, host_t, relay_data, relay_sg_seq, info

    sg_t = data[:, _COL["t"]]
    t_lo = float(sg_t[active[0]]) - max(0.0, float(pre_pad_s))
    t_hi = float(sg_t[active[-1]]) + max(0.0, float(post_pad_s))
    mask = (sg_t >= t_lo) & (sg_t <= t_hi)
    if not np.any(mask):
        return data, host_t, relay_data, relay_sg_seq, info

    idx = np.flatnonzero(mask)
    i0, i1 = int(idx[0]), int(idx[-1]) + 1
    data_t = data[i0:i1]
    host_t_out = host_t[i0:i1] if (host_t is not None and len(host_t) == n) else host_t

    if len(relay_data) > 0:
        r_sgt = relay_data[:, _RCOL["sg_t"]]
        rmask = np.isfinite(r_sgt) & (r_sgt >= t_lo - 0.5) & (r_sgt <= t_hi + 0.5)
        relay_out = relay_data[rmask]
        relay_seq_out = relay_sg_seq[rmask] if len(relay_sg_seq) == len(relay_data) else relay_sg_seq
    else:
        relay_out, relay_seq_out = relay_data, relay_sg_seq

    info = {
        "trimmed": (i0 > 0 or i1 < n),
        "trimmed_from_samples": int(n),
        "trimmed_to_samples": int(len(data_t)),
        "trim_window_sg_t": [round(float(data_t[0, _COL["t"]]), 6), round(float(data_t[-1, _COL["t"]]), 6)],
    }
    return data_t, host_t_out, relay_out, relay_seq_out, info


def cleanup_raw_dir(raw_dir: str | Path) -> bool:
    """Remove bulky raw .bin streams after a verified .npz export.

    If no relay_fault.txt exists in raw_dir, removes the entire raw_dir (all JSON metadata is
    already embedded inside meta_json of the .npz). Returns True if raw_dir itself was removed.
    """
    rdir = Path(raw_dir)
    if not rdir.is_dir():
        return False
    for bin_name in ("state_stream.bin", "relay_stream.bin"):
        bp = rdir / bin_name
        if bp.is_file():
            try:
                bp.unlink()
            except OSError:
                pass
    if (rdir / "relay_fault.txt").is_file():
        return False
    for meta_name in ("io_rt.json", "relay_rt.json", "cop_baseline.json"):
        mp = rdir / meta_name
        if mp.is_file():
            try:
                mp.unlink()
            except OSError:
                pass
    try:
        rdir.rmdir()
        return True
    except OSError:
        return False


def _save_compact_npz(
    out_path: Path,
    *,
    data: np.ndarray,
    host_t: np.ndarray,
    relay_data: np.ndarray,
    relay_sg_seq: np.ndarray,
    cop_mm: np.ndarray,
    aligned: dict[str, np.ndarray],
    meta: dict[str, Any],
) -> None:
    """Write compact compressed .npz: float64 for t/seq/host_t, float32 for analog/pose/CoP."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    t_f64 = data[:, _COL["t"]].astype(np.float64, copy=True) if len(data) else np.zeros(0, dtype=np.float64)
    seq_f64 = data[:, _COL["seq"]].astype(np.float64, copy=True) if len(data) else np.zeros(0, dtype=np.float64)
    dev_state_i32 = np.where(
        np.isfinite(aligned["dev_state_1khz"]),
        np.rint(np.nan_to_num(aligned["dev_state_1khz"], nan=0.0)),
        -1,
    ).astype(np.int32)
    read_err_i16 = np.where(
        np.isfinite(aligned["read_err_1khz"]),
        np.rint(np.nan_to_num(aligned["read_err_1khz"], nan=0.0)),
        -1,
    ).astype(np.int16)

    fields_out = list(packet.FIELDS[:data.shape[1]]) if (data.ndim == 2 and data.shape[1] <= len(packet.FIELDS)) else list(packet.FIELDS)
    np.savez_compressed(
        out_path,
        t=t_f64,
        seq=seq_f64,
        host_t=np.asarray(host_t, dtype=np.float64),
        data=np.asarray(data, dtype=np.float32),
        fields=np.array(fields_out),
        cop_mm=np.asarray(cop_mm, dtype=np.float32),
        relay=np.asarray(relay_data, dtype=np.float32),
        relay_fields=np.array(relay.FIELDS),
        relay_sg_seq=np.asarray(relay_sg_seq, dtype=np.float64),
        cmd_1khz_mm=np.asarray(aligned["cmd_1khz_mm"], dtype=np.float32),
        pose_1khz_mm=np.asarray(aligned["pose_1khz_mm"], dtype=np.float32),
        rpy_1khz_rad=np.asarray(aligned["rpy_1khz_rad"], dtype=np.float32),
        dev_state_1khz=dev_state_i32,
        read_err_1khz=read_err_i16,
        meta_json=np.array(json.dumps(meta, indent=2)),
    )


def export_session(
    state_bin: str | Path,
    out_npz: str | Path,
    name: str,
    relay_bin: str | Path | None = None,
    protocol_spec: dict[str, Any] | None = None,
    rt_info: dict[str, Any] | None = None,
    subject: dict[str, Any] | None = None,
    extra_meta: dict[str, Any] | None = None,
    export_csv: bool = False,
    trim_idle: bool = True,
    pre_pad_s: float = 5.0,
    post_pad_s: float = 2.0,
) -> dict[str, Any]:
    """Load binary stream(s), align to 1 kHz Speedgoat grid, save compact .npz (and optional .csv)."""
    state_path = Path(state_bin)
    state_hdr, state_rec = read_binary_stream(state_path)
    host_t = state_rec["host_t"].astype(float, copy=True) if len(state_rec) else np.zeros(0, dtype=float)
    data = _struct_to_2d(state_rec, list(packet.FIELDS))

    relay_path = Path(relay_bin) if relay_bin is not None else None
    relay_hdr: dict[str, Any] | None = None
    if relay_path is not None and relay_path.is_file():
        relay_hdr, relay_rec = read_binary_stream(relay_path)
        relay_data = _struct_to_2d(relay_rec, list(relay.FIELDS))
        relay_sg_seq = relay_rec["sg_seq"].astype(float, copy=True) if len(relay_rec) else np.zeros(0, dtype=float)
    else:
        relay_data = np.zeros((0, len(relay.FIELDS)), dtype=float)
        relay_sg_seq = np.zeros(0, dtype=float)

    # Full-session integrity stats computed BEFORE any IDLE trimming.
    stats = compute_integrity_stats(data, host_t=host_t, relay_data=relay_data)
    stats["state_truncated_bytes"] = int(state_hdr.get("truncated_bytes", 0))
    stats["relay_truncated_bytes"] = int(relay_hdr.get("truncated_bytes", 0)) if relay_hdr else 0

    if trim_idle:
        data, host_t_trimmed, relay_data, relay_sg_seq, trim_info = _trim_idle_window(
            data, host_t, relay_data, relay_sg_seq, pre_pad_s=pre_pad_s, post_pad_s=post_pad_s
        )
        host_t = host_t_trimmed if host_t_trimmed is not None else np.zeros(len(data), dtype=float)
        stats.update(trim_info)
    else:
        stats.update({
            "trimmed": False,
            "trimmed_from_samples": int(len(data)),
            "trimmed_to_samples": int(len(data)),
            "trim_window_sg_t": None,
        })

    ai = data[:, _AI0:_AI0 + 12] if len(data) else np.zeros((0, 12), dtype=float)
    _, cop_mm = forces.combined_many(ai)
    sg_t_grid = data[:, _COL["t"]] if len(data) else np.zeros(0, dtype=float)
    aligned = _align_relay_to_1khz(sg_t_grid, relay_data)

    out_path = Path(out_npz)
    meta: dict[str, Any] = {
        "name": name,
        "format_version": 2,
        "exported_utc": datetime.now(timezone.utc).isoformat(),
        "stats": stats,
        "protocol": protocol_spec,
        "subject": subject or {},
        "rt_info": rt_info,
        "state_bin": str(state_path),
        "relay_bin": str(relay_path) if relay_path is not None else None,
    }
    if extra_meta:
        meta.update(extra_meta)
    _save_compact_npz(
        out_path,
        data=data,
        host_t=host_t,
        relay_data=relay_data,
        relay_sg_seq=relay_sg_seq,
        cop_mm=cop_mm,
        aligned=aligned,
        meta=meta,
    )

    stats["out_npz"] = str(out_path)
    stats["out_npz_mb"] = round(out_path.stat().st_size / 1e6, 3)
    if export_csv:
        forces_N = forces.plate_loads(ai)
        csv_path = out_path.with_suffix(".csv")
        _write_flat_csv(
            csv_path,
            data=data,
            pose_1khz_mm=aligned["pose_1khz_mm"],
            rpy_1khz_rad=aligned["rpy_1khz_rad"],
            cop_mm=cop_mm,
            forces_N=forces_N,
        )
        stats["out_csv"] = str(csv_path)

    return stats


def _export_from_npz(
    src_npz: Path,
    out_npz: Path | None,
    export_csv: bool,
    trim_idle: bool = True,
    pre_pad_s: float = 5.0,
    post_pad_s: float = 2.0,
) -> dict[str, Any]:
    """Inspect an existing .npz session, compute integrity report, and optionally write CSV / compact .npz."""
    with np.load(src_npz, allow_pickle=False) as z:
        data = np.asarray(z["data"], dtype=float)
        if "t" in z and len(z["t"]) == len(data):
            data[:, _COL["t"]] = np.asarray(z["t"], dtype=float)
        if "seq" in z and len(z["seq"]) == len(data):
            data[:, _COL["seq"]] = np.asarray(z["seq"], dtype=float)
        host_t = np.asarray(z["host_t"], dtype=float) if "host_t" in z else None
        relay_data = np.asarray(z["relay"], dtype=float) if "relay" in z else np.zeros((0, len(relay.FIELDS)))
        relay_sg_seq = np.asarray(z["relay_sg_seq"], dtype=float) if "relay_sg_seq" in z else np.zeros(len(relay_data))
        meta_existing = json.loads(str(z["meta_json"])) if "meta_json" in z else {}

    stats = compute_integrity_stats(data, host_t=host_t, relay_data=relay_data)
    if trim_idle and (out_npz is not None or export_csv):
        data, host_t, relay_data, relay_sg_seq, trim_info = _trim_idle_window(
            data, host_t, relay_data, relay_sg_seq, pre_pad_s=pre_pad_s, post_pad_s=post_pad_s
        )
        stats.update(trim_info)

    ai = data[:, _AI0:_AI0 + 12] if len(data) else np.zeros((0, 12), dtype=float)
    _, cop_mm = forces.combined_many(ai)
    sg_t_grid = data[:, _COL["t"]] if len(data) else np.zeros(0, dtype=float)
    aligned = _align_relay_to_1khz(sg_t_grid, relay_data)

    if out_npz is not None:
        meta = {
            **meta_existing,
            "name": meta_existing.get("name", src_npz.stem),
            "format_version": 2,
            "exported_utc": datetime.now(timezone.utc).isoformat(),
            "stats": stats,
        }
        _save_compact_npz(
            out_npz,
            data=data,
            host_t=host_t if host_t is not None else np.zeros(len(data), dtype=float),
            relay_data=relay_data,
            relay_sg_seq=relay_sg_seq,
            cop_mm=cop_mm,
            aligned=aligned,
            meta=meta,
        )
        stats["out_npz"] = str(out_npz)
        stats["out_npz_mb"] = round(out_npz.stat().st_size / 1e6, 3)

    if export_csv:
        forces_N = forces.plate_loads(ai)
        csv_path = (out_npz or src_npz).with_suffix(".csv")
        _write_flat_csv(
            csv_path,
            data=data,
            pose_1khz_mm=aligned["pose_1khz_mm"],
            rpy_1khz_rad=aligned["rpy_1khz_rad"],
            cop_mm=cop_mm,
            forces_N=forces_N,
        )
        stats["out_csv"] = str(csv_path)

    return stats


def format_integrity_report(stats: dict[str, Any]) -> str:
    """Format a compact human-readable session integrity report."""
    lines = [
        "Session integrity report:",
        f"  packets received : {stats['packets_received']} "
        f"(lost {stats['packets_lost']}, seq gaps {stats['seq_gap_count']}, max gap {stats['max_seq_gap']})",
        f"  timing (1 kHz)   : effective {stats['effective_hz']:.2f} Hz, "
        f"mean dt {stats['mean_dt_ms']:.3f} ms, max dt {stats['max_dt_ms']:.2f} ms",
    ]
    if stats.get("trimmed"):
        lines.append(
            f"  idle trimmed     : kept {stats['trimmed_to_samples']} of {stats['trimmed_from_samples']} samples "
            f"({stats['trimmed_to_samples'] / 1000.0:.1f} s active window)"
        )
    if stats.get("relay_rows", 0) > 0:
        lines.append(
            f"  hexapod relay    : {stats['relay_rows']} rows, stalls {stats['relay_stalls']}, "
            f"mean dt {stats.get('relay_mean_dt_ms', 0.0):.2f} ms, "
            f"max dt {stats['relay_max_dt_ms']:.2f} ms, read errors {stats.get('relay_read_errors', 0)}"
        )
    if stats.get("state_truncated_bytes") or stats.get("relay_truncated_bytes"):
        lines.append(
            f"  recovery notice  : ignored truncated trailing bytes "
            f"(state={stats.get('state_truncated_bytes', 0)}, relay={stats.get('relay_truncated_bytes', 0)})"
        )
    if stats.get("out_npz"):
        sz = f" ({stats['out_npz_mb']:.2f} MB)" if "out_npz_mb" in stats else ""
        lines.append(f"  saved npz        : {stats['out_npz']}{sz}")
    if stats.get("out_csv"):
        lines.append(f"  saved csv        : {stats['out_csv']}")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(
        description="Convert or recover hexapod session binary streams (.bin) or .npz to aligned .npz / .csv."
    )
    parser.add_argument("source", type=Path, help="Session directory, state_stream.bin, or existing .npz file")
    parser.add_argument("--out", type=Path, help="Output .npz path (default: alongside source)")
    parser.add_argument("--name", help="Session name stored in meta_json (default: derived from source)")
    parser.add_argument("--relay", type=Path, help="Explicit relay_stream.bin path (auto-detected if omitted)")
    parser.add_argument("--csv", action="store_true", help="Also write a flat 1 kHz .csv file")
    parser.add_argument("--keep-idle", action="store_true", help="Do not trim leading/trailing IDLE padding")
    args = parser.parse_args(argv)

    src: Path = args.source
    if not src.exists():
        parser.error(f"Source path not found: {src}")

    if src.is_file() and src.suffix.lower() == ".npz":
        stats = _export_from_npz(src, args.out, export_csv=args.csv, trim_idle=not args.keep_idle)
        print(format_integrity_report(stats))
        return

    if src.is_dir():
        state_bin = src / "state_stream.bin"
        if not state_bin.is_file():
            parser.error(f"No state_stream.bin found in directory {src}")
        relay_bin = args.relay if args.relay is not None else (src / "relay_stream.bin")
        if not relay_bin.is_file():
            relay_bin = None
        name = args.name or src.name
        out_npz = args.out or (src / f"{name}.npz")
        proto_path = src / "protocol.json"
        protocol_spec = json.loads(proto_path.read_text(encoding="utf-8")) if proto_path.is_file() else None
        rt_path = src / "rt_info.json"
        rt_info = json.loads(rt_path.read_text(encoding="utf-8")) if rt_path.is_file() else None
    else:
        state_bin = src
        sibling_relay = src.parent / "relay_stream.bin"
        relay_bin = args.relay if args.relay is not None else (sibling_relay if sibling_relay.is_file() else None)
        name = args.name or src.parent.name or src.stem
        out_npz = args.out or src.with_suffix(".npz")
        protocol_spec = None
        rt_info = None

    stats = export_session(
        state_bin=state_bin,
        out_npz=out_npz,
        name=name,
        relay_bin=relay_bin,
        protocol_spec=protocol_spec,
        rt_info=rt_info,
        export_csv=args.csv,
        trim_idle=not args.keep_idle,
    )
    print(format_integrity_report(stats))


if __name__ == "__main__":
    main()
