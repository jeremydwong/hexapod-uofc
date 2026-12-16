"""Delta-read SDK timing test (NO MOTION): measure ForceSeatDI pose readback rate, dt jitter, and stalls.

Sweeps one or more poll rates (default: 100, 250, 500, 1000 Hz) while the platform stays parked,
measuring inter-read delta-t (p50/p95/p99/max ms), SDK call duration, stalls, and read failures
(e.g. SDK error 2). With --paused-send, also sends paused commands at the parked pose (still no
motion) to verify whether USB/Ethernet readback stays healthy alongside active sends.

Run: uv run hexapod-read-timing --serial any
     uv run hexapod-read-timing --serial any --paused-send --rates 100,250 --seconds 20
     uv run hexapod-read-timing --ip 10.1.1.75 --rates 100,250,500,1000 --seconds 10
     uv run hexapod-read-timing --mock --rates 100,1000 --seconds 2
"""
from __future__ import annotations

import argparse
import csv
import ctypes as ct
from pathlib import Path
import sys
import time

import numpy as np

from uofc_hexa import vendor
from uofc_hexa.expt import rt_os
from uofc_hexa.hexapod import level_move as lm
from uofc_hexa.hexapod import test_from_park as tfp


def run_rate(
    device,
    rate_hz: float,
    seconds: float,
    *,
    paused_send: bool = False,
    with_info: bool = False,
    parked_cmd: np.ndarray | None = None,
) -> tuple[dict, list[tuple]]:
    """Run one delta-read timing sweep at `rate_hz` for `seconds`. Returns (summary, rows)."""
    lib, api, s = device.lib, device.api, device.s
    period = 1.0 / float(rate_hz)
    n_target = max(2, int(round(rate_hz * seconds)))

    pose_struct = lm.sized(s.FSDI_ActualTopTablePositionPhysical)
    info_struct = lm.sized(s.FSDI_PlatformInfo)

    call_ms = np.empty(n_target, dtype=float)
    t_stamp = np.empty(n_target, dtype=float)
    errors = np.zeros(n_target, dtype=np.int32)
    rows: list[tuple] = []

    send_errors = 0
    pose_changes = 0
    last_pose: tuple[float, float, float, float, float, float] | None = None
    first_err = 0

    with rt_os.RealtimeContext("read_timing", disable_gc=True):
        t0 = time.perf_counter()
        next_t = t0
        for k in range(n_target):
            if k > 0:
                next_t += period
                now_pre = time.perf_counter()
                if next_t > now_pre:
                    rt_os.precise_sleep_until(next_t, spin_s=min(0.0005, period * 0.25), clock=time.perf_counter)
                else:
                    # Resync schedule when a blocking call exceeds period so we don't accumulate debt
                    next_t = now_pre

            c0 = time.perf_counter()
            if paused_send and parked_cmd is not None:
                try:
                    device.send(parked_cmd, pause=True)
                except Exception:
                    send_errors += 1

            err = 0
            if with_info:
                if lib.ForceSeatDI_GetPlatformInfo(api, ct.byref(info_struct)) != b"\x01":
                    err = int(lib.ForceSeatDI_GetRecentErrorCode(api))
            if err == 0:
                if lib.ForceSeatDI_GetTopTablePosPhy(api, ct.byref(pose_struct)) != b"\x01":
                    err = int(lib.ForceSeatDI_GetRecentErrorCode(api))
            c1 = time.perf_counter()

            t_stamp[k] = c1 - t0
            call_ms[k] = (c1 - c0) * 1000.0
            errors[k] = err
            if err and not first_err:
                first_err = err

            if err == 0:
                cur = (
                    float(pose_struct.sway),
                    float(pose_struct.surge),
                    float(pose_struct.heave),
                    float(pose_struct.roll),
                    float(pose_struct.pitch),
                    float(pose_struct.yaw),
                )
                if last_pose is not None and cur != last_pose:
                    pose_changes += 1
                last_pose = cur
            else:
                cur = (float("nan"),) * 6

            rows.append((rate_hz, k, t_stamp[k], call_ms[k], err, *cur))

    dts_ms = np.diff(t_stamp) * 1000.0
    period_ms = period * 1000.0
    overrun_thr_ms = max(period_ms * 1.5, period_ms + 0.5)
    stall_thr_ms = max(20.0, 2.0 * period_ms)
    span = float(t_stamp[-1] - t_stamp[0])
    achieved_hz = (len(t_stamp) - 1) / span if span > 0 else 0.0
    n_err = int(np.sum(errors != 0))
    summary = {
        "target_hz": float(rate_hz),
        "achieved_hz": achieved_hz,
        "samples": len(t_stamp),
        "dt_p50_ms": float(np.percentile(dts_ms, 50)),
        "dt_p95_ms": float(np.percentile(dts_ms, 95)),
        "dt_p99_ms": float(np.percentile(dts_ms, 99)),
        "dt_max_ms": float(np.max(dts_ms)),
        "call_p50_ms": float(np.percentile(call_ms, 50)),
        "call_p99_ms": float(np.percentile(call_ms, 99)),
        "call_max_ms": float(np.max(call_ms)),
        "overruns": int(np.sum(dts_ms > overrun_thr_ms)),
        "overrun_thr_ms": overrun_thr_ms,
        "stalls": int(np.sum(dts_ms > stall_thr_ms)),
        "stall_thr_ms": stall_thr_ms,
        "read_errors": n_err,
        "first_error": first_err,
        "send_errors": send_errors,
        "pose_changes": pose_changes,
    }
    return summary, rows


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--rates", default="100,250,500,1000", help="comma-separated read rates in Hz")
    parser.add_argument("--seconds", type=float, default=10.0, help="seconds per rate (default: 10)")
    parser.add_argument("--paused-send", action="store_true",
                        help="also send paused commands at the parked pose each cycle (still no motion)")
    parser.add_argument("--with-info", action="store_true", help="also call GetPlatformInfo each cycle")
    parser.add_argument("--mock", action="store_true", help="use in-process MockDevice (no hardware)")
    parser.add_argument("--library", default=vendor.default_library(),
                        help=f"ForceSeatDI native library (default: ${vendor.LIBRARY_ENV})")
    transport = parser.add_mutually_exclusive_group()
    transport.add_argument("--serial", default="any", help="USB controller S/N (default: any)")
    transport.add_argument("--ip", help="controller IP address (Ethernet)")
    parser.add_argument("--run-byte", type=int, choices=[0, 1], default=0)
    parser.add_argument("--out", type=Path, help="optional CSV path to save every per-sample delta")
    args = parser.parse_args()

    rates = [float(x.strip()) for x in args.rates.split(",") if x.strip()]
    if not rates or any(r <= 0 for r in rates):
        parser.error("--rates must be positive comma-separated numbers")
    if not args.mock and not args.library:
        parser.error(f"Needs --library (or ${vendor.LIBRARY_ENV}), or pass --mock")

    if not args.mock and not args.ip:
        vendor.warn_if_ms_running()

    if args.mock:
        from uofc_hexa.expt.relay_worker import MockDevice
        device = MockDevice(bound=tfp.LIFT_BOUND_MM, run_byte=args.run_byte)
    else:
        device = lm.Device(args.library, args.ip, args.serial, args.run_byte, 65535, 0, tfp.LIFT_BOUND_MM)

    all_rows: list[tuple] = []
    any_read_err = False
    try:
        parked, rpy, _, state = tfp.lenient_read(device)
        parked_cmd = parked.copy()
        parked_cmd[2] = max(parked_cmd[2], tfp.LOWEST_HEAVE_MM)
        mode = "paused-send + read (NO MOTION)" if args.paused_send else "read-only (NO MOTION)"
        print(f"Delta-read timing test [{mode}] on {sys.platform}")
        print(f"Initial pose: {np.round(parked, 2)} mm, rpy {np.round(np.rad2deg(rpy), 3)} deg, {lm.format_state(state)}")
        print(
            f"{'Target':>8} {'Actual':>8} | {'dt p50':>7} {'dt p95':>7} {'dt p99':>7} {'dt max':>7} | "
            f"{'call p50':>8} {'call max':>8} | {'ovrrun':>6} {'stalls':>6} {'rd_err':>6} {'snd_err':>7} {'chg':>5}"
        )
        print("-" * 116)
        for r in rates:
            s, rows = run_rate(
                device,
                r,
                args.seconds,
                paused_send=args.paused_send,
                with_info=args.with_info,
                parked_cmd=parked_cmd,
            )
            all_rows.extend(rows)
            if s["read_errors"] > 0:
                any_read_err = True
            err_str = f"{s['read_errors']}(e{s['first_error']})" if s["read_errors"] else "0"
            print(
                f"{s['target_hz']:6.0f}Hz {s['achieved_hz']:6.1f}Hz | "
                f"{s['dt_p50_ms']:5.2f}ms {s['dt_p95_ms']:5.2f}ms {s['dt_p99_ms']:5.2f}ms {s['dt_max_ms']:5.2f}ms | "
                f"{s['call_p50_ms']:6.3f}ms {s['call_max_ms']:6.3f}ms | "
                f"{s['overruns']:6d} {s['stalls']:6d} {err_str:>6} {s['send_errors']:7d} {s['pose_changes']:5d}"
            )
    finally:
        device.close()

    if args.out and all_rows:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        with args.out.open("w", newline="", encoding="utf-8") as fp:
            w = csv.writer(fp)
            w.writerow(["target_hz", "k", "t_s", "call_ms", "err", "sway", "surge", "heave", "roll", "pitch", "yaw"])
            w.writerows(all_rows)
        print(f"Saved {len(all_rows)} rows to {args.out}")

    if any_read_err and not args.mock:
        print("Read errors occurred during timing test; resetting USB link if possible...")
        vendor.reset_platform_usb()


if __name__ == "__main__":
    main()
