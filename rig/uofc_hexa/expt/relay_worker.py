"""Isolated OS process for driving ForceSeatDI cleanly off the UI process.

Runs under `multiprocessing.get_context("spawn")` with `rt_os.RealtimeContext("relay")`:
  - Connects to `level_move.Device` (or `MockDevice` for hardware-free testing).
  - Runs paused FullMatch `precheck_path` and `stream` lift from park to home (0, 0, 0).
  - Streams Speedgoat setpoints read lock-free from `ShmBus` at `rate_hz` (default 100 Hz),
    polling `soft_read` every `read_every` cycles (default 5 = 20 Hz; 1 = 100 Hz on Linux).
  - Writes every cycle to `relay_stream.bin` via `BinaryStreamWriter` and publishes pose/status
    to `ShmBus`.
  - On `relay_stop`: lowers smoothly to park height and invokes `ForceSeatDI_Park`.
  - On any fault: immediately sends `pause=True`, publishes `fault_msg` to `ShmBus`, flushes
    `relay_stream.bin`, and exits without lowering.
"""
from __future__ import annotations

import ctypes as ct
import json
import math
import multiprocessing as mp
from pathlib import Path
import struct
import sys
import time
from typing import Any

import numpy as np

from uofc_hexa import vendor
from uofc_hexa.expt import relay, rt_os
from uofc_hexa.expt.fsm import S_DONE, S_FAULT, S_IDLE
from uofc_hexa.expt.recorder import RELAY_REC_DTYPE, BinaryStreamWriter
from uofc_hexa.expt.shm_bus import (
    PLATFORM_MODE_HELD,
    PLATFORM_MODE_INIT,
    PLATFORM_MODE_KNEELING,
    PLATFORM_MODE_KNELT,
    PLATFORM_MODE_LIFTING,
    PLATFORM_MODE_READY,
    ShmBus,
)
from uofc_hexa.hexapod import level_move as lm
from uofc_hexa.hexapod import test_from_park as tfp

# First 9 doubles of Speedgoat state packet: magic, version, seq, t, state, trial, sp_sway, sp_surge, sp_heave
_PKT_SP_UNPACK = struct.Struct("<9d").unpack_from
_STALE_HOLD_S = relay.STALE_HOLD_S
_STALE_FAULT_S = relay.STALE_FAULT_S
_MAX_SLEW_MM_S = relay.MAX_SLEW_MM_S

WAKE_HEAVE_MM = 5.0       # gentle vertical heave (+5 mm up and back to 0) to wake all 6 actuators
WAKE_DURATION_S = 2.0     # total duration (1 s up + 1 s back, deterministic smoothstep, ~9.4 mm/s peak)
CAL_HEAVE_AMPLITUDE_MM = 45.0
CAL_HEAVE_PRE_REST_S = 0.50
CAL_HEAVE_HOLD_S = 1.00
CAL_HEAVE_POST_REST_S = 1.00
CAL_HEAVE_MOVE_DURATIONS_S = (0.45, 0.30)


def cal_heave_total_duration_s(
    *,
    pre_rest_s: float = CAL_HEAVE_PRE_REST_S,
    hold_s: float = CAL_HEAVE_HOLD_S,
    post_rest_s: float = CAL_HEAVE_POST_REST_S,
    move_durations_s: tuple[float, ...] | list[float] = CAL_HEAVE_MOVE_DURATIONS_S,
) -> float:
    """Total duration (s) of the JSON-configurable unloaded vertical heave calibration sweep."""
    durs = [max(0.05, float(d)) for d in move_durations_s] or [0.45, 0.30]
    # Each speed entry does 2 moves (out + return), with a `hold_s` rest after every move except the last (`post_rest_s`)
    n_moves = 2 * len(durs)
    return float(pre_rest_s) + 2.0 * sum(durs) + max(0, n_moves - 1) * float(hold_s) + float(post_rest_s)


CAL_HEAVE_DURATION_S = cal_heave_total_duration_s()


def load_cal_heave_config(json_path: str | Path | None = None) -> dict:
    """Read `heave_sweep` parameters fresh from `experiments/accel_cal_sweep.json` (with safe defaults)."""
    cfg = {
        "enabled": True,
        "amplitude_mm": CAL_HEAVE_AMPLITUDE_MM,
        "pre_rest_s": CAL_HEAVE_PRE_REST_S,
        "hold_s": CAL_HEAVE_HOLD_S,
        "post_rest_s": CAL_HEAVE_POST_REST_S,
        "move_durations_s": list(CAL_HEAVE_MOVE_DURATIONS_S),
    }
    try:
        from uofc_hexa.expt import protocol as _proto_mod
        p = Path(json_path) if json_path is not None else (_proto_mod.builtin_protocol_dir() / "accel_cal_sweep.json")
        if p.is_file():
            raw = json.loads(p.read_text(encoding="utf-8"))
            hv = raw.get("heave_sweep")
            if isinstance(hv, dict):
                if "enabled" in hv:
                    cfg["enabled"] = bool(hv["enabled"])
                if "amplitude_mm" in hv:
                    cfg["amplitude_mm"] = max(5.0, min(100.0, float(hv["amplitude_mm"])))
                if "pre_rest_s" in hv:
                    cfg["pre_rest_s"] = max(0.1, float(hv["pre_rest_s"]))
                if "hold_s" in hv:
                    cfg["hold_s"] = max(0.2, float(hv["hold_s"]))
                if "post_rest_s" in hv:
                    cfg["post_rest_s"] = max(0.2, float(hv["post_rest_s"]))
                if isinstance(hv.get("move_durations_s"), list) and hv["move_durations_s"]:
                    cfg["move_durations_s"] = [max(0.10, float(d)) for d in hv["move_durations_s"]]
    except Exception:
        pass
    cfg["total_duration_s"] = cal_heave_total_duration_s(
        pre_rest_s=cfg["pre_rest_s"],
        hold_s=cfg["hold_s"],
        post_rest_s=cfg["post_rest_s"],
        move_durations_s=cfg["move_durations_s"],
    )
    return cfg


def cal_heave_sweep_mm(
    elapsed_s: float,
    amplitude_mm: float = CAL_HEAVE_AMPLITUDE_MM,
    *,
    pre_rest_s: float = CAL_HEAVE_PRE_REST_S,
    hold_s: float = CAL_HEAVE_HOLD_S,
    post_rest_s: float = CAL_HEAVE_POST_REST_S,
    move_durations_s: tuple[float, ...] | list[float] = CAL_HEAVE_MOVE_DURATIONS_S,
) -> float:
    """Unloaded vertical heave calibration trajectory (mm) driven by `experiments/accel_cal_sweep.json`.

    For each duration `d` in `move_durations_s`, alternates positive (`0 -> +A -> 0`) and negative
    (`0 -> -A -> 0`) smoothstep moves separated by `hold_s` dead-still pauses, with `pre_rest_s`
    at the start and `post_rest_s` at the end.
    """
    t = float(elapsed_s)
    A = float(amplitude_mm)
    durs = [max(0.05, float(d)) for d in move_durations_s] or [0.45, 0.30]
    if t <= float(pre_rest_s):
        return 0.0
    cur = float(pre_rest_s)
    for idx, d in enumerate(durs):
        sgn = +1.0 if (idx % 2 == 0) else -1.0
        # Move out: 0 -> sgn * A
        if t < cur + d:
            return sgn * A * float(lm.smoothstep((t - cur) / d))
        cur += d
        # Hold at target
        if t < cur + float(hold_s):
            return sgn * A
        cur += float(hold_s)
        # Move back: sgn * A -> 0
        if t < cur + d:
            return sgn * A * (1.0 - float(lm.smoothstep((t - cur) / d)))
        cur += d
        # Hold at 0 (or post_rest_s on final move)
        rest_after = float(post_rest_s) if (idx == len(durs) - 1) else float(hold_s)
        if t < cur + rest_after:
            return 0.0
        cur += rest_after
    return 0.0


def unpause_motion_heave_mm(
    elapsed_s: float,
    duration_s: float = WAKE_DURATION_S,
    amplitude_mm: float = WAKE_HEAVE_MM,
) -> float:
    """Deterministic gentle heave-up-and-back smoothstep trajectory (mm) for `unpause_motion()`.

    Moves smoothly 0 -> +amplitude_mm over the first half and +amplitude_mm -> 0 over the second half,
    waking all 6 actuators simultaneously without horizontal sway/surge disturbance.
    """
    if duration_s <= 0.0 or elapsed_s <= 0.0 or elapsed_s >= duration_s:
        return 0.0
    half = 0.5 * duration_s
    if elapsed_s <= half:
        u = elapsed_s / half
        s = u * u * u * (10.0 - 15.0 * u + 6.0 * u * u)
    else:
        u = (elapsed_s - half) / half
        s = 1.0 - (u * u * u * (10.0 - 15.0 * u + 6.0 * u * u))
    return float(amplitude_mm) * s


class _MockLib:
    """Pure-Python stand-in for the ForceSeatDI ctypes CDLL used by MockDevice."""

    def __init__(self, dev: MockDevice):
        self._dev = dev

        # Plain functions (not bound methods) so ctypes-style `.restype` / `.argtypes` assignment works.
        def get_platform_info(_api, info_ptr):
            return dev._fill_platform_info(info_ptr._obj)

        def get_top_table_pos_phy(_api, pose_ptr):
            return dev._fill_pose(pose_ptr._obj)

        def get_actuators_pos_log(_api, act_ptr):
            return dev._fill_actuators(act_ptr._obj)

        def send_top_table_pos_phy(_api, cmd_ptr):
            return dev._handle_send(cmd_ptr._obj)

        def get_recent_error_code(_api):
            return dev._recent_error

        def park(_api, mode):
            return dev._handle_park(mode)

        def delete(_api):
            return None

        self.ForceSeatDI_GetPlatformInfo = get_platform_info
        self.ForceSeatDI_GetTopTablePosPhy = get_top_table_pos_phy
        self.ForceSeatDI_GetActuatorsPosLog = get_actuators_pos_log
        self.ForceSeatDI_SendTopTablePosPhy = send_top_table_pos_phy
        self.ForceSeatDI_GetRecentErrorCode = get_recent_error_code
        self.ForceSeatDI_Park = park
        self.ForceSeatDI_Delete = delete


class MockDevice:
    """Hardware-free ForceSeatDI Device stand-in compatible with level_move and test_from_park.

    Simulates smooth first-order pose tracking of `send()` commands, FullMatch axis-limit
    rejection, park/pause state bits, and optional injected readback errors or tilt faults.
    """

    def __init__(
        self,
        bound: float = tfp.LIFT_BOUND_MM,
        run_byte: int = 0,
        speed: int = 65535,
        accel_profile: int = 0,
        tau_s: float = 0.015,
        initial_pose: tuple[float, float, float] = (0.0, 0.0, tfp.LOWEST_HEAVE_MM),
        fail_reads_after: int | None = None,
        fail_read_code: int = 2,
        inject_tilt_deg: float = 0.0,
        inject_pause_after_sends: int | None = None,
    ):
        self.bound = float(bound)
        self.accel_profile = int(accel_profile)
        self.s = vendor.structs()
        self.run_byte = bytes([run_byte])
        self.speed = int(speed)
        self.read_failures = 0
        self.read_error = 0

        self.tau_s = float(tau_s)
        self.pose = np.array(initial_pose, dtype=float)
        self.target = self.pose.copy()
        self.rpy = np.array([math.radians(inject_tilt_deg), 0.0, 0.0], dtype=float)
        self.state = lm.STATE_REF_RUN_DONE | 0x20  # referenced + parked initially
        self._last_t = time.monotonic()
        self._recent_error = 0
        self._read_calls = 0
        self._fail_reads_after = fail_reads_after
        self._fail_read_code = int(fail_read_code)
        self._inject_pause_after_sends = inject_pause_after_sends

        self.sent_count = 0
        self.pause_count = 0
        self.park_count = 0
        self.closed = False

        self.lib = _MockLib(self)
        self.api = 1

    def _advance(self) -> None:
        now = time.monotonic()
        dt = max(0.0, now - self._last_t)
        self._last_t = now
        if self.state & (lm.STATE_PAUSED | lm.STATE_PARK_MASK):
            return
        if self.tau_s <= 0.0:
            self.pose = self.target.copy()
        else:
            alpha = 1.0 - math.exp(-dt / self.tau_s)
            self.pose = self.pose + alpha * (self.target - self.pose)

    def _fill_platform_info(self, info) -> bytes:
        self._advance()
        info.state = self.state
        info.moduleErrorCode = 0
        info.moduleErrorIndex = 0
        return b"\x01"

    def _fill_pose(self, pose) -> bytes:
        self._advance()
        self._read_calls += 1
        if self._fail_reads_after is not None and self._read_calls > self._fail_reads_after:
            self._recent_error = self._fail_read_code
            return b"\x00"
        pose.state = self.state
        pose.sway, pose.surge, pose.heave = map(float, self.pose)
        pose.roll, pose.pitch, pose.yaw = map(float, self.rpy)
        self._recent_error = 0
        return b"\x01"

    def _fill_actuators(self, act) -> bytes:
        self._advance()
        act.state = self.state
        for i in range(6):
            act.actualMotorPosition[i] = 32768
        return b"\x01"

    def _handle_send(self, cmd) -> bytes:
        xyz = np.array([cmd.sway, cmd.surge, cmd.heave], dtype=float)
        # Simulate FullMatch rejection outside tech-sheet axis limits
        for axis, (low, high) in tfp.AXIS_LIMITS_MM.items():
            val = xyz[lm.AXES[axis]]
            if not (low <= val <= high):
                self._recent_error = 100
                return b"\x00"

        is_paused = cmd.pause != self.run_byte
        if is_paused:
            self.state |= lm.STATE_PAUSED
            self.pause_count += 1
        else:
            self.state &= ~(lm.STATE_PAUSED | lm.STATE_PARK_MASK)
            self.target = xyz.copy()
            self._advance()
            self.sent_count += 1
            if (
                self._inject_pause_after_sends is not None
                and self.sent_count >= self._inject_pause_after_sends
            ):
                self.state |= lm.STATE_PAUSED
        self._recent_error = 0
        return b"\x01"

    def _handle_park(self, _mode) -> bytes:
        self.state = lm.STATE_REF_RUN_DONE | 0x20
        self.park_count += 1
        self._recent_error = 0
        return b"\x01"

    def call(self, name: str, *args) -> None:
        result = getattr(self.lib, "ForceSeatDI_" + name)(self.api, *args)
        if result != b"\x01":
            raise RuntimeError(f"{name} failed; SDK error {self._recent_error}")

    def send(self, xyz, pause: bool = False) -> None:
        xyz = np.asarray(xyz, dtype=float)
        if not np.all(np.isfinite(xyz)) or np.max(np.abs(xyz)) > self.bound:
            raise ValueError(f"Command exceeds ±{self.bound} mm bound")
        p = lm.sized(self.s.FSDI_TopTablePositionPhysical)
        p.sway, p.surge, p.heave = map(float, xyz)
        p.roll = p.pitch = p.yaw = 0.0
        p.pause = bytes([1 - self.run_byte[0]]) if pause else self.run_byte
        p.maxSpeed = self.speed
        p.strategy = 0
        p.accelerationProfile = self.accel_profile
        self.call("SendTopTablePosPhy", ct.byref(p))

    def park(self, mode: int = 0) -> bool:
        """Invoke ForceSeatDI_Park on the mock platform."""
        return self._handle_park(mode) == b"\x01"

    def close(self) -> None:
        self.api = None
        self.closed = True


def _park_device(device: lm.Device | MockDevice) -> bool:
    """Invoke `device.park()` if available, else call `ForceSeatDI_Park(api, 0)` directly."""
    if hasattr(device, "park") and callable(device.park):
        return bool(device.park())
    park_fn = device.lib.ForceSeatDI_Park
    park_fn.restype, park_fn.argtypes = ct.c_char, [ct.c_void_p, ct.c_uint8]
    return park_fn(device.api, 0) == b"\x01"


def run_relay_worker(
    shm_name: str,
    ring_capacity: int,
    trials: list[dict[str, float]],
    library: str | None = None,
    ip: str | None = None,
    serial: str = "any",
    run_byte: int = 0,
    max_speed: int = 65535,
    accel_profile: str | int = "auto",
    lift_rate: float = 50.0,
    margin_mm: float = tfp.BOUND_MARGIN_MM,
    tilt_limit_deg: float = 1.0,
    rate_hz: float = 100.0,
    read_every: int = tfp.READ_EVERY,
    relay_bin_path: str | None = None,
    flush_rows: int = 100,
    mock_device: bool = False,
    mock_kwargs: dict[str, Any] | None = None,
    lift_hold_s: float = 2.0,
    rt_info_path: str | None = None,
    disable_gc: bool = True,
    home_xyz_mm: tuple[float, float, float] | list[float] | None = None,
) -> None:
    """Target function for the isolated hexapod relay process (safe under 'spawn')."""
    bus = ShmBus.attach(shm_name, ring_capacity=ring_capacity)
    writer: BinaryStreamWriter | None = None
    device: lm.Device | MockDevice | None = None

    if home_xyz_mm is not None:
        home = relay._as_home3(home_xyz_mm)
        bus.home_xyz_mm = (float(home[0]), float(home[1]), float(home[2]))
    else:
        home = relay._as_home3(bus.home_xyz_mm)

    clock0 = time.perf_counter()
    t_fn = lambda: time.perf_counter() - clock0

    command = home.copy()
    actual = np.full(3, np.nan, dtype=float)
    rpy = np.full(3, np.nan, dtype=float)
    dev_state = 0
    read_err = 0
    has_pose = 0
    stalls = 0
    max_dt_ms = 0.0
    measured_rate_hz = 0.0
    fault_msg: str | None = None
    blind_msg: str | None = None
    sg_t = float("nan")
    sg_seq = float("nan")
    lifted = False
    streaming = False
    target_park = np.array([0.0, 0.0, tfp.LOWEST_HEAVE_MM], dtype=float)

    def _publish(ready_flag: int, alive_flag: int = 1) -> None:
        read_fails = 0 if device is None else int(device.read_failures)
        bus.write_relay(
            relay_t=t_fn(),
            sg_t=sg_t,
            sg_seq=sg_seq,
            cmd_xyz=command,
            act_xyz=actual,
            act_rpy=rpy,
            dev_state=dev_state,
            read_err=read_err,
            ready=ready_flag,
            has_pose=has_pose,
            stalls=stalls,
            rate_hz=measured_rate_hz,
            max_dt_ms=max_dt_ms,
            read_failures=read_fails,
            fault_msg=fault_msg,
            blind_msg=blind_msg,
            relay_alive=alive_flag,
        )

    def _write_rt_info(rt_info_dict: dict[str, Any]) -> None:
        if rt_info_path is not None:
            rt_info_dict["home_xyz_mm"] = [float(home[0]), float(home[1]), float(home[2])]
            p = Path(rt_info_path)
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text(json.dumps(rt_info_dict, indent=2) + "\n", encoding="utf-8")

    try:
        with rt_os.RealtimeContext("relay", disable_gc=disable_gc) as rt_info:
            _write_rt_info(rt_info)

            waypoints = relay.protocol_waypoints(trials, home)
            too_close = tfp.check_axis_limits(waypoints)
            if too_close:
                raise ValueError("protocol targets too close to the platform's limits: " + "; ".join(too_close))
            out_of_reach = relay.check_waypoint_reachability(waypoints, margin_mm=relay.REACH_MARGIN_MM)
            if out_of_reach:
                raise ValueError("protocol targets outside reachable envelope: " + "; ".join(out_of_reach))
            cal_cfg_init = load_cal_heave_config()
            cal_amp_need = float(cal_cfg_init["amplitude_mm"]) if cal_cfg_init.get("enabled", True) else 0.0
            bound = relay.compute_relay_bound(
                waypoints,
                home,
                margin_mm=margin_mm,
                wake_heave_mm=WAKE_HEAVE_MM,
                cal_heave_amp_mm=cal_amp_need,
            )

            if relay_bin_path is not None:
                writer = BinaryStreamWriter(relay_bin_path, RELAY_REC_DTYPE, flush_rows=flush_rows)

            accel_code = lm.ACCEL_PROFILES[accel_profile] if isinstance(accel_profile, str) else int(accel_profile)
            if mock_device:
                mk = dict(mock_kwargs or {})
                device = MockDevice(
                    bound=tfp.LIFT_BOUND_MM,
                    run_byte=run_byte,
                    speed=max_speed,
                    accel_profile=accel_code,
                    **mk,
                )
            else:
                if not library:
                    raise ValueError("ForceSeatDI library path is required when mock_device=False")
                device = lm.Device(library, ip, serial, run_byte, max_speed, accel_code, tfp.LIFT_BOUND_MM)

            bus.platform_mode_code = PLATFORM_MODE_INIT
            _publish(ready_flag=0, alive_flag=1)

            # Prepare: lenient read, paused FullMatch precheck, lift to home
            parked, init_rpy, _, st = tfp.lenient_read(device, tilt_limit_deg=tilt_limit_deg)
            actual = parked.copy()
            rpy = init_rpy.copy()
            dev_state = int(st)
            has_pose = 1
            _publish(ready_flag=0, alive_flag=1)

            print(f"Hexapod start: pose {np.round(parked, 2)} mm, {lm.format_state(dev_state)}")
            tfp.check_liftable(dev_state)
            parked[2] = max(parked[2], tfp.LOWEST_HEAVE_MM)

            device.bound = bound
            rejected = tfp.precheck_path(device, waypoints, origin=home)
            device.bound = tfp.LIFT_BOUND_MM
            if rejected:
                raise RuntimeError(
                    f"{len(rejected)} protocol poses unreachable, nothing moved. First: "
                    + "; ".join(f"{n} at {p}" for n, p in rejected[:3])
                )
            print(
                f"Hexapod path check: all {len(waypoints)} targets reachable; "
                f"home {np.round(home, 1).tolist()} mm; bound ±{bound:g} mm"
            )

            log: list = []
            states: list = []
            bus.platform_mode_code = PLATFORM_MODE_LIFTING
            if relay.has_xy_offset(home):
                mid = np.array([0.0, 0.0, home[2]], dtype=float)
                mid_hold = 0.05 if mock_device else min(float(lift_hold_s), 0.2)
                tfp.stream(device, parked, mid, lift_rate, "lift", t_fn, log, states, hold=mid_hold)
                tfp.stream(device, mid, home, lift_rate, "lift_xy", t_fn, log, states, hold=lift_hold_s)
            else:
                tfp.stream(device, parked, home, lift_rate, "lift", t_fn, log, states, hold=lift_hold_s)
            device.bound = bound
            command = home.copy()
            lifted = True

            # Refresh pose immediately after lift before announcing ready
            xyz0, r0, st0, err0 = tfp.soft_read(device, tilt_limit_deg)
            if st0 is not None:
                dev_state = int(st0)
            if xyz0 is not None:
                actual, rpy, has_pose = xyz0, r0, 1
            read_err = int(err0)

            # Streaming loop at rate_hz
            dt_nom = 1.0 / max(1.0, float(rate_hz))
            read_step = max(1, int(read_every))
            begin = previous = time.perf_counter()
            init_snap = bus.read_state(unpack_state=False)
            last_count = 0 if init_snap is None else init_snap["received"]
            last_new = begin
            dead_since: float | None = None
            rate_count = 0
            rate_t = begin

            mode = PLATFORM_MODE_READY
            actually_parked = False
            bus.platform_mode_code = mode
            streaming = True
            _publish(ready_flag=1, alive_flag=1)

            wake_dur = 0.4 if mock_device else WAKE_DURATION_S
            wake_running = False
            cal_heave_cfg = None
            cal_heave_dur_full = CAL_HEAVE_DURATION_S
            wake_t0 = 0.0
            wake_cur_req = int(bus.wake_ack)
            bus.wake_active = False
            wake_is_cal = False
            active_wake_dur = wake_dur

            kneel_seen = int(bus.kneel_ack)
            lift_seen = int(bus.lift_ack)
            cancel_seen = int(bus.cancel_transition)
            trans_start = home.copy()
            trans_end = home.copy()
            trans_queue: list[tuple[np.ndarray, np.ndarray]] = []
            trans_t0 = 0.0
            trans_dur = 0.0
            trans_hold = 0.0
            trans_far = False
            trans_t_read: float | None = None

            def _begin_trans_segment(start_xyz: np.ndarray, end_xyz: np.ndarray, now_t: float, *, is_final: bool) -> None:
                nonlocal trans_start, trans_end, trans_t0, trans_dur, trans_hold, trans_far, trans_t_read
                trans_start = np.asarray(start_xyz, dtype=float).copy()
                trans_end = np.asarray(end_xyz, dtype=float).copy()
                trans_t0 = now_t
                dist = float(np.max(np.abs(trans_end - trans_start)))
                min_dur = 0.15 if mock_device else (3.0 if is_final else 1.0)
                trans_dur = max(min_dur, 1.875 * dist / max(float(lift_rate), 1.0))
                trans_hold = (0.05 if mock_device else min(float(lift_hold_s), 1.0)) if is_final else (0.02 if mock_device else 0.15)
                trans_far = dist > 5.0
                trans_t_read = None
                command[:] = trans_start

            def _start_transition_path(new_mode: int, points: list[np.ndarray], now_t: float) -> None:
                nonlocal mode, trans_queue
                device.bound = max(tfp.LIFT_BOUND_MM, bound)
                segs = [(np.asarray(points[i], dtype=float).copy(), np.asarray(points[i + 1], dtype=float).copy())
                        for i in range(len(points) - 1)]
                first_start, first_end = segs[0]
                trans_queue = segs[1:]
                _begin_trans_segment(first_start, first_end, now_t, is_final=(len(trans_queue) == 0))
                mode = new_mode
                bus.platform_mode_code = new_mode

            def _kneel_path(start_xyz: np.ndarray) -> list[np.ndarray]:
                s0 = np.asarray(start_xyz, dtype=float).copy()
                if relay.has_xy_offset(s0):
                    mid = np.array([0.0, 0.0, s0[2]], dtype=float)
                    return [s0, mid, target_park.copy()]
                return [s0, target_park.copy()]

            def _lift_path(start_xyz: np.ndarray, dest_home: np.ndarray) -> list[np.ndarray]:
                s0 = np.asarray(start_xyz, dtype=float).copy()
                dst = np.asarray(dest_home, dtype=float).copy()
                if relay.has_xy_offset(dst) and abs(float(s0[2]) - float(dst[2])) > 0.5:
                    mid = np.array([0.0, 0.0, dst[2]], dtype=float)
                    if relay.has_xy_offset(s0):
                        return [s0, np.array([0.0, 0.0, s0[2]], dtype=float), mid, dst]
                    return [s0, mid, dst]
                return [s0, dst]

            k = 0
            while not bus.relay_stop:
                k += 1
                rt_os.precise_sleep_until(begin + k * dt_nom, spin_s=0.0008, clock=time.perf_counter)
                now = time.perf_counter()
                gap = now - previous
                gap_ms = gap * 1000.0
                if gap_ms > max_dt_ms:
                    max_dt_ms = gap_ms
                if gap > tfp.STALL_ABORT_S:
                    raise RuntimeError(f"relay loop stalled {gap_ms:.0f} ms")
                if gap > lm.DEADLINE_S:
                    stalls += 1
                    print(f"relay: loop stalled {gap_ms:.0f} ms; command held, continuing", file=sys.stderr)
                dt, previous = min(gap, 2.0 * dt_nom), now

                if k % read_step == 0:
                    xyz, r, st, err = tfp.soft_read(device, tilt_limit_deg)
                    if st is not None:
                        dev_state = int(st)
                        if mode == PLATFORM_MODE_READY and (dev_state & (lm.STATE_PAUSED | lm.STATE_PARK_MASK)):
                            raise RuntimeError(f"hexapod paused or parked during the run; {lm.format_state(dev_state)}")
                        if mode == PLATFORM_MODE_LIFTING and (
                            lm.is_kneel_button_pressed(dev_state)
                            or (dev_state & lm.STATE_PARK_MASK) >= tfp.OPERATOR_PARK
                        ):
                            print(
                                f"relay: operator park/KNEEL active during lift ({lm.format_state(dev_state)}); holding",
                                file=sys.stderr,
                            )
                            actually_parked = False
                            trans_queue = []
                            mode = PLATFORM_MODE_HELD
                            bus.platform_mode_code = PLATFORM_MODE_HELD
                            bus.lift_ack = lift_seen
                    if xyz is None:
                        if err != device.read_error:
                            print(
                                f"relay: platform readback failed (SDK error {err}); streaming on "
                                "unmonitored (pose, tilt and 3D view frozen)",
                                file=sys.stderr,
                            )
                            device.read_error = err
                        dead_since = dead_since or now
                        if mode == PLATFORM_MODE_READY and now - dead_since > tfp.READ_DEAD_S and not blind_msg:
                            blind_msg = f"platform readback dead {tfp.READ_DEAD_S:g} s (SDK error {err})"
                            print(f"relay: {blind_msg}; stopping after the current trial", file=sys.stderr)
                    else:
                        actual, rpy, dead_since, has_pose = xyz, r, None, 1
                        if mode in (PLATFORM_MODE_KNEELING, PLATFORM_MODE_LIFTING):
                            trans_t_read = now - trans_t0
                        if mode == PLATFORM_MODE_READY and np.max(np.abs(actual)) > bound:
                            raise RuntimeError(f"reported pose {np.round(actual, 2)} outside ±{bound:g} mm")
                    read_err = int(err)

                st_raw = bus.read_state_raw()
                if st_raw is not None:
                    raw_pkt, meta = st_raw
                    recv_count = meta[1]
                else:
                    raw_pkt, recv_count = None, 0

                if recv_count != last_count:
                    last_count, last_new = recv_count, now
                age = now - last_new

                if raw_pkt is not None and recv_count > 0:
                    _, _, sg_seq, sg_t, sg_state_f, _, sp0, sp1, sp2 = _PKT_SP_UNPACK(raw_pkt, 0)
                    sg_state_i = int(sg_state_f)
                    sp = np.array([sp0, sp1, sp2], dtype=float)
                else:
                    sg_seq = float("nan")
                    sg_t = float("nan")
                    sg_state_f = float("nan")
                    sg_state_i = S_IDLE
                    sp = np.zeros(3, dtype=float)

                # Check Stop / cancel_transition request first (highest priority during KNEELING/LIFTING).
                # Enters HELD mode and keeps actively streaming `command` at current height (no pause=True).
                cancel_tok = bus.cancel_transition
                if cancel_tok != cancel_seen:
                    cancel_seen = cancel_tok
                    if mode in (PLATFORM_MODE_KNEELING, PLATFORM_MODE_LIFTING):
                        prev_mode = mode
                        actually_parked = False
                        trans_queue = []
                        mode = PLATFORM_MODE_HELD
                        bus.platform_mode_code = PLATFORM_MODE_HELD
                        if prev_mode == PLATFORM_MODE_KNEELING:
                            bus.kneel_ack = kneel_seen
                        else:
                            bus.lift_ack = lift_seen
                        print(f"relay: platform transition cancelled at {np.round(command, 2)} mm (HELD)")

                # Check Kneel / Ready Position transition requests
                if mode == PLATFORM_MODE_READY:
                    k_tok = bus.kneel_req
                    if k_tok != kneel_seen:
                        kneel_seen = k_tok
                        if wake_running:
                            wake_running = False
                            bus.wake_active = False
                            bus.wake_ack = wake_cur_req
                        actually_parked = False
                        _start_transition_path(PLATFORM_MODE_KNEELING, _kneel_path(command), now)
                        print(f"relay: kneeling {np.round(command, 2)} -> {np.round(target_park, 2)} mm (stages={1 + len(trans_queue)})")
                    l_tok = bus.lift_req
                    if l_tok != lift_seen:
                        lift_seen = l_tok
                        bus.lift_ack = lift_seen
                elif mode in (PLATFORM_MODE_KNELT, PLATFORM_MODE_HELD):
                    l_tok = bus.lift_req
                    if l_tok != lift_seen:
                        lift_seen = l_tok
                        # Re-check liftable + tilt before lifting from KNELT or HELD
                        lift_ok = True
                        try:
                            if mode == PLATFORM_MODE_KNELT:
                                xyz_l, r_l, _, st_l = tfp.lenient_read(device, tilt_limit_deg=tilt_limit_deg)
                                actual, rpy, dev_state, has_pose, read_err = xyz_l, r_l, int(st_l), 1, 0
                            else:
                                xyz_l, r_l, st_l, err_l = tfp.soft_read(device, tilt_limit_deg)
                                if st_l is not None:
                                    dev_state = int(st_l)
                                if xyz_l is not None:
                                    actual, rpy, has_pose = xyz_l, r_l, 1
                                read_err = int(err_l)
                            tfp.check_liftable(dev_state)
                        except Exception as exc:
                            print(f"relay: cannot lift to ready position — {exc}", file=sys.stderr)
                            lift_ok = False
                            bus.lift_ack = lift_seen
                        if lift_ok:
                            # Sync active home from ShmBus so Ready Position always lifts to the current home
                            new_home = relay._as_home3(bus.home_xyz_mm)
                            if not np.allclose(new_home, home, atol=1e-6):
                                home = new_home
                                bound = max(
                                    bound,
                                    relay.compute_relay_bound(
                                        [("home", home)],
                                        home,
                                        margin_mm=margin_mm,
                                        wake_heave_mm=WAKE_HEAVE_MM,
                                        cal_heave_amp_mm=cal_amp_need,
                                    ),
                                )
                                _write_rt_info(rt_info)
                            start_xyz = (
                                actual.copy()
                                if (mode == PLATFORM_MODE_KNELT and has_pose and np.all(np.isfinite(actual)))
                                else command.copy()
                            )
                            start_xyz[2] = max(start_xyz[2], tfp.LOWEST_HEAVE_MM)
                            actually_parked = False
                            _start_transition_path(PLATFORM_MODE_LIFTING, _lift_path(start_xyz, home), now)
                            print(
                                f"relay: lifting {np.round(start_xyz, 2)} -> {np.round(home, 2)} mm "
                                f"(stages={1 + len(trans_queue)})"
                            )
                    k_tok = bus.kneel_req
                    if k_tok != kneel_seen:
                        kneel_seen = k_tok
                        if mode == PLATFORM_MODE_KNELT and actually_parked:
                            bus.kneel_ack = kneel_seen
                        else:
                            start_xyz = command.copy()
                            start_xyz[2] = max(start_xyz[2], tfp.LOWEST_HEAVE_MM)
                            actually_parked = False
                            _start_transition_path(PLATFORM_MODE_KNEELING, _kneel_path(start_xyz), now)
                            print(f"relay: kneeling from HELD {np.round(start_xyz, 2)} -> {np.round(target_park, 2)} mm")

                # Execute per-mode cycle action (ignore Speedgoat sp whenever mode != READY!)
                if mode == PLATFORM_MODE_READY:
                    if age > _STALE_FAULT_S:
                        raise RuntimeError(f"no state packets for {age:.2f} s")
                    if raw_pkt is not None and recv_count > 0 and sg_state_i == S_FAULT:
                        raise RuntimeError("Speedgoat FAULT (host link lost)")
                    target = home + sp
                    if not np.all(np.isfinite(target)) or np.max(np.abs(target)) > bound:
                        raise RuntimeError(f"Speedgoat target {np.round(target, 2)} (home+sp) outside ±{bound:g} mm")

                    # Handle optional gentle wake heave (`unpause_motion()`) or unloaded cal heave sweep
                    req_tok = bus.wake_req
                    if not wake_running and req_tok != wake_cur_req:
                        wake_running = True
                        wake_t0 = now
                        wake_cur_req = req_tok
                        wake_is_cal = (bus.wake_mode == 1)
                        if wake_is_cal:
                            cal_heave_cfg = load_cal_heave_config()
                            cal_heave_dur_full = float(cal_heave_cfg["total_duration_s"])
                            active_wake_dur = 0.6 if mock_device else cal_heave_dur_full
                            # Ensure bound covers live-edited cal heave amplitude around home_z
                            cal_need_now = abs(float(home[2])) + float(cal_heave_cfg["amplitude_mm"]) + float(margin_mm)
                            if cal_need_now > bound:
                                bound = cal_need_now
                                device.bound = bound
                        else:
                            cal_heave_cfg = None
                            cal_heave_dur_full = CAL_HEAVE_DURATION_S
                            active_wake_dur = wake_dur
                        bus.wake_active = True
                        if wake_is_cal:
                            print(
                                f"relay: running unloaded heave calibration sweep "
                                f"(±{cal_heave_cfg['amplitude_mm']:g} mm around home_z={home[2]:g} mm, "
                                f"hold {cal_heave_cfg['hold_s']:g} s, {active_wake_dur:g} s)"
                            )
                        else:
                            print(
                                f"relay: running unpause_motion() wake heave "
                                f"(+{WAKE_HEAVE_MM:g} mm around home_z={home[2]:g} mm, {active_wake_dur:g} s)"
                            )
                    if wake_running:
                        el_w = now - wake_t0
                        if el_w >= active_wake_dur:
                            wake_running = False
                            bus.wake_active = False
                            bus.wake_ack = wake_cur_req
                            print("relay: unloaded heave calibration sweep complete" if wake_is_cal else "relay: unpause_motion() wake heave complete")
                        else:
                            if wake_is_cal and cal_heave_cfg is not None:
                                t_scaled = el_w * (cal_heave_dur_full / max(active_wake_dur, 1e-6))
                                heave_off = cal_heave_sweep_mm(
                                    t_scaled,
                                    cal_heave_cfg["amplitude_mm"],
                                    pre_rest_s=cal_heave_cfg["pre_rest_s"],
                                    hold_s=cal_heave_cfg["hold_s"],
                                    post_rest_s=cal_heave_cfg["post_rest_s"],
                                    move_durations_s=cal_heave_cfg["move_durations_s"],
                                )
                            else:
                                heave_off = unpause_motion_heave_mm(el_w, active_wake_dur, WAKE_HEAVE_MM)
                            target = target.copy()
                            target[2] = float(np.clip(target[2] + heave_off, -bound, bound))

                    if age <= _STALE_HOLD_S:
                        step = _MAX_SLEW_MM_S * dt
                        command = command + np.clip(target - command, -step, step)

                    device.send(command)
                    ready_out = 1
                elif mode == PLATFORM_MODE_KNEELING:
                    t_tr = now - trans_t0
                    ref = trans_start + (trans_end - trans_start) * lm.smoothstep(t_tr / trans_dur)
                    step = float(lift_rate) * dt
                    command = command + np.clip(ref - command, -step, step)
                    device.send(command)
                    if t_tr >= trans_dur + trans_hold:
                        if trans_queue:
                            nxt_s, nxt_e = trans_queue.pop(0)
                            _begin_trans_segment(nxt_s, nxt_e, now, is_final=(len(trans_queue) == 0))
                        else:
                            command = target_park.copy()
                            device.send(target_park, pause=True)
                            ok = _park_device(device)
                            print(f"relay: kneel park request: {'ok' if ok else 'FAILED'}")
                            xyz_p, r_p, st_p, err_p = tfp.soft_read(device, tilt_limit_deg)
                            if err_p == 0:
                                actual, rpy, dev_state, read_err = xyz_p, r_p, st_p, 0
                            actually_parked = True
                            mode = PLATFORM_MODE_KNELT
                            _publish(ready_flag=0, alive_flag=1)
                            bus.platform_mode_code = PLATFORM_MODE_KNELT
                            bus.kneel_ack = kneel_seen
                    ready_out = 0
                elif mode == PLATFORM_MODE_KNELT:
                    # Stay alive & connected, reporting status/pose, NOT sending motion commands!
                    ready_out = 0
                elif mode == PLATFORM_MODE_HELD:
                    # Actively hold current height (no pause=True so resume to Ready or Kneel is seamless)
                    device.send(command)
                    ready_out = 0
                elif mode == PLATFORM_MODE_LIFTING:
                    t_tr = now - trans_t0
                    ref = trans_start + (trans_end - trans_start) * lm.smoothstep(t_tr / trans_dur)
                    step = float(lift_rate) * dt
                    command = command + np.clip(ref - command, -step, step)
                    device.send(command)
                    if (
                        not mock_device
                        and trans_far
                        and t_tr > tfp.STALL_S
                        and trans_t_read is not None
                        and trans_t_read > tfp.STALL_S
                        and np.max(np.abs(actual - trans_start)) < 1.0
                    ):
                        raise RuntimeError(f"Platform did not leave park after {tfp.STALL_S:g} s; {lm.format_state(dev_state)}")
                    if t_tr >= trans_dur + trans_hold:
                        if trans_queue:
                            nxt_s, nxt_e = trans_queue.pop(0)
                            _begin_trans_segment(nxt_s, nxt_e, now, is_final=(len(trans_queue) == 0))
                            ready_out = 0
                        else:
                            command = home.copy()
                            # Require Speedgoat IDLE/DONE and |sp| < 0.5 mm before handing control back to READY
                            sg_safe_handoff = (
                                raw_pkt is None
                                or recv_count == 0
                                or (sg_state_i in (S_IDLE, S_DONE) and np.all(np.isfinite(sp)) and float(np.max(np.abs(sp))) < 0.5)
                            )
                            if sg_safe_handoff:
                                device.bound = bound
                                mode = PLATFORM_MODE_READY
                                bus.platform_mode_code = PLATFORM_MODE_READY
                                bus.lift_ack = lift_seen
                                last_new = now
                                print(f"relay: platform lifted to ready position {np.round(home, 1).tolist()} mm")
                                ready_out = 1
                            else:
                                ready_out = 0
                    else:
                        ready_out = 0
                else:
                    ready_out = 0

                rate_count += 1
                elapsed = now - rate_t
                if elapsed >= 0.5:
                    measured_rate_hz = rate_count / elapsed
                    rate_count = 0
                    rate_t = now

                rel_t = now - clock0
                if writer is not None and mode != PLATFORM_MODE_KNELT:
                    writer.write_row(
                        sg_seq,
                        rel_t,
                        sg_t,
                        sg_state_f,
                        sp[0],
                        sp[1],
                        sp[2],
                        command[0],
                        command[1],
                        command[2],
                        actual[0],
                        actual[1],
                        actual[2],
                        rpy[0],
                        rpy[1],
                        rpy[2],
                        float(dev_state),
                        float(read_err),
                    )
                _publish(ready_flag=ready_out, alive_flag=1)

            streaming = False
            _publish(ready_flag=0, alive_flag=1)

            # Clean shutdown: skip redundant lowering if already knelt & parked
            if mode == PLATFORM_MODE_KNELT and actually_parked:
                print("Hexapod already knelt/parked; skipping shutdown lower")
            else:
                bus.platform_mode_code = PLATFORM_MODE_KNEELING
                device.bound = max(tfp.LIFT_BOUND_MM, bound)
                start_lower = command.copy()
                start_lower[2] = max(start_lower[2], tfp.LOWEST_HEAVE_MM)
                if relay.has_xy_offset(start_lower):
                    mid = np.array([0.0, 0.0, start_lower[2]], dtype=float)
                    mid_hold = 0.05 if mock_device else min(float(lift_hold_s), 0.2)
                    tfp.stream(device, start_lower, mid, lift_rate, "lower_xy", t_fn, log, states, hold=mid_hold)
                    tfp.stream(device, mid, target_park, lift_rate, "lower", t_fn, log, states, hold=lift_hold_s)
                else:
                    tfp.stream(device, start_lower, target_park, lift_rate, "lower", t_fn, log, states, hold=lift_hold_s)
                device.send(target_park, pause=True)
                ok = _park_device(device)
                bus.platform_mode_code = PLATFORM_MODE_KNELT
                print(f"Hexapod park request: {'ok' if ok else 'FAILED'}")

    except BaseException as error:
        fault_msg = str(error)
        print(f"RELAY FAULT: {error}; pausing the hexapod", file=sys.stderr)
        if device is not None and (streaming or lifted):
            try:
                device.send(command, pause=True)
            except Exception as exc:
                print(f"Pause request failed: {exc} (use the E-stop)", file=sys.stderr)
        try:
            _publish(ready_flag=0, alive_flag=0)
        except Exception:
            pass
    finally:
        try:
            _publish(ready_flag=0, alive_flag=0)
        except Exception:
            pass
        if writer is not None:
            writer.close()
        if device is not None:
            try:
                device.close()
            except Exception:
                pass
        bus.close()


def start_relay_worker(
    bus: ShmBus,
    trials: list[dict[str, float]],
    *,
    library: str | None = None,
    ip: str | None = None,
    serial: str = "any",
    run_byte: int = 0,
    max_speed: int = 65535,
    accel_profile: str | int = "auto",
    lift_rate: float = 50.0,
    margin_mm: float = tfp.BOUND_MARGIN_MM,
    tilt_limit_deg: float = 1.0,
    rate_hz: float = 100.0,
    read_every: int = tfp.READ_EVERY,
    relay_bin_path: str | Path | None = None,
    flush_rows: int = 100,
    mock_device: bool = False,
    mock_kwargs: dict[str, Any] | None = None,
    lift_hold_s: float = 2.0,
    rt_info_path: str | Path | None = None,
    disable_gc: bool = True,
    home_xyz_mm: tuple[float, float, float] | list[float] | None = None,
) -> mp.Process:
    """Spawn the isolated relay worker process using the cross-platform 'spawn' context."""
    ctx = mp.get_context("spawn")
    proc = ctx.Process(
        target=run_relay_worker,
        name="hexapod-relay-worker",
        kwargs={
            "shm_name": bus.name,
            "ring_capacity": bus.ring_capacity,
            "trials": trials,
            "library": library,
            "ip": ip,
            "serial": serial,
            "run_byte": int(run_byte),
            "max_speed": int(max_speed),
            "accel_profile": accel_profile,
            "lift_rate": float(lift_rate),
            "margin_mm": float(margin_mm),
            "tilt_limit_deg": float(tilt_limit_deg),
            "rate_hz": float(rate_hz),
            "read_every": int(read_every),
            "relay_bin_path": None if relay_bin_path is None else str(relay_bin_path),
            "flush_rows": int(flush_rows),
            "mock_device": bool(mock_device),
            "mock_kwargs": mock_kwargs,
            "lift_hold_s": float(lift_hold_s),
            "rt_info_path": None if rt_info_path is None else str(rt_info_path),
            "disable_gc": bool(disable_gc),
            "home_xyz_mm": None if home_xyz_mm is None else tuple(float(v) for v in home_xyz_mm),
        },
    )
    proc.start()
    return proc


def stop_relay_worker(bus: ShmBus, proc: mp.Process, join_timeout_s: float = 30.0) -> None:
    """Signal the relay worker to lower & park cleanly, then wait for exit."""
    bus.relay_stop = True
    proc.join(timeout=join_timeout_s)
    if proc.is_alive():
        proc.terminate()
        proc.join(timeout=2.0)
