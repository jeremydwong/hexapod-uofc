"""OS-agnostic realtime process helpers for Linux, Windows, and macOS.

Best-effort priority elevation, 1 ms timer resolution (Windows), memory locking (Linux),
optional GC suspension, and hybrid sleep + busy-wait pacing. Missing privileges never raise;
applied settings and notes are returned in a JSON-serializable dict for session metadata.
"""
from __future__ import annotations

import atexit
import ctypes
import gc
import os
import sys
import time
from typing import Callable

# Linux SCHED_FIFO priorities per worker role (1..99; 50 stays below kernel IRQ/watchdog threads)
ROLE_FIFO_PRIO: dict[str, int] = {
    "io": 50,
    "relay": 45,
    "worker": 40,
}

# Windows constants
HIGH_PRIORITY_CLASS = 0x00000080
THREAD_PRIORITY_HIGHEST = 2

# Linux mlockall flags (<sys/mman.h>)
MCL_CURRENT = 1
MCL_FUTURE = 2


def _apply_realtime(role: str, disable_gc: bool) -> tuple[dict, list[Callable[[], None]]]:
    """Apply OS-appropriate realtime tuning; returns (info_dict, cleanup_callbacks)."""
    info: dict = {
        "os": sys.platform,
        "role": role,
        "pid": os.getpid(),
        "timer_1ms": False,
        "priority": "default",
        "thread_priority": "default",
        "mlockall": False,
        "gc_disabled": False,
        "notes": [],
    }
    cleanups: list[Callable[[], None]] = []

    if sys.platform == "win32":
        # 1. Request 1 ms multimedia timer resolution (reduces time.sleep granularity from 15.6 ms)
        try:
            winmm = ctypes.WinDLL("winmm")
            if winmm.timeBeginPeriod(1) == 0:
                info["timer_1ms"] = True

                def _end_period(lib=winmm):
                    try:
                        lib.timeEndPeriod(1)
                    except Exception:
                        pass

                cleanups.append(_end_period)
            else:
                info["notes"].append("timeBeginPeriod(1) returned non-zero")
        except Exception as exc:
            info["notes"].append(f"winmm timer skipped: {exc}")

        # 2. Elevate process and current thread priority
        try:
            kernel32 = ctypes.WinDLL("kernel32")
            kernel32.GetCurrentProcess.restype = ctypes.c_void_p
            kernel32.SetPriorityClass.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
            kernel32.SetPriorityClass.restype = ctypes.c_int
            if kernel32.SetPriorityClass(kernel32.GetCurrentProcess(), HIGH_PRIORITY_CLASS):
                info["priority"] = "HIGH_PRIORITY_CLASS"
            else:
                info["notes"].append("SetPriorityClass(HIGH_PRIORITY_CLASS) denied")

            kernel32.GetCurrentThread.restype = ctypes.c_void_p
            kernel32.SetThreadPriority.argtypes = [ctypes.c_void_p, ctypes.c_int]
            kernel32.SetThreadPriority.restype = ctypes.c_int
            if kernel32.SetThreadPriority(kernel32.GetCurrentThread(), THREAD_PRIORITY_HIGHEST):
                info["thread_priority"] = "THREAD_PRIORITY_HIGHEST"
            else:
                info["notes"].append("SetThreadPriority(THREAD_PRIORITY_HIGHEST) denied")
        except Exception as exc:
            info["notes"].append(f"kernel32 priority skipped: {exc}")

    elif sys.platform.startswith("linux"):
        # 1. Attempt SCHED_FIFO, falling back to nice(-10)
        prio = ROLE_FIFO_PRIO.get(role, 40)
        fifo_ok = False
        if hasattr(os, "sched_setscheduler") and hasattr(os, "SCHED_FIFO"):
            try:
                os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(prio))
                info["priority"] = f"SCHED_FIFO({prio})"
                fifo_ok = True
            except (PermissionError, OSError) as exc:
                info["notes"].append(f"SCHED_FIFO({prio}) unavailable: {exc}")
        if not fifo_ok:
            try:
                new_nice = os.nice(-10)
                info["priority"] = f"nice({new_nice})"
            except (PermissionError, OSError) as exc:
                info["notes"].append(f"nice(-10) unavailable: {exc}")

        # 2. Attempt mlockall(MCL_CURRENT | MCL_FUTURE) to prevent page faults in hot loops
        try:
            libc = ctypes.CDLL("libc.so.6", use_errno=True)
            libc.mlockall.argtypes = [ctypes.c_int]
            libc.mlockall.restype = ctypes.c_int
            if libc.mlockall(MCL_CURRENT | MCL_FUTURE) == 0:
                info["mlockall"] = True
            else:
                err = ctypes.get_errno()
                info["notes"].append(f"mlockall skipped (errno={err})")
        except Exception as exc:
            info["notes"].append(f"mlockall skipped: {exc}")

    elif sys.platform == "darwin":
        # Best-effort nice(-5) on macOS (typically requires elevated privileges; never fails)
        try:
            new_nice = os.nice(-5)
            info["priority"] = f"nice({new_nice})"
        except (PermissionError, OSError) as exc:
            info["notes"].append(f"nice(-5) unavailable: {exc}")

    # Optional GC pause to avoid stop-the-world collection stalls in 100 Hz / 1 kHz loops
    if disable_gc:
        was_enabled = gc.isenabled()
        gc.collect()
        gc.disable()
        info["gc_disabled"] = True
        if was_enabled:
            cleanups.append(gc.enable)

    return info, cleanups


def configure_realtime(role: str = "worker", disable_gc: bool = True) -> dict:
    """Apply OS-appropriate realtime process tuning and return a summary dict.

    Registers atexit cleanup for Windows multimedia timer resolution. Prefer
    `RealtimeContext` when scoped cleanup (including re-enabling GC) is desired.
    """
    info, cleanups = _apply_realtime(role, disable_gc=disable_gc)
    for fn in cleanups:
        if fn is not gc.enable:
            atexit.register(fn)
    return info


class RealtimeContext:
    """Context manager applying realtime settings on enter and restoring them on exit."""

    def __init__(self, role: str = "worker", disable_gc: bool = True):
        self.role = role
        self.disable_gc = disable_gc
        self.info: dict = {}
        self._cleanups: list[Callable[[], None]] = []

    def __enter__(self) -> dict:
        self.info, self._cleanups = _apply_realtime(self.role, disable_gc=self.disable_gc)
        return self.info

    def __exit__(self, exc_type, exc, tb) -> None:
        while self._cleanups:
            fn = self._cleanups.pop()
            try:
                fn()
            except Exception:
                pass


def precise_sleep_until(
    target_monotonic: float,
    spin_s: float = 0.0008,
    clock: Callable[[], float] = time.monotonic,
) -> float:
    """Sleep coarsely then busy-wait the final `spin_s` seconds until `target_monotonic`.

    Avoids Windows 15.6 ms sleep overshoot and achieves sub-millisecond wakeup jitter
    across Windows, Linux, and macOS. Returns the clock reading at wakeup.
    """
    spin_s = max(0.0, float(spin_s))
    now = clock()
    remaining = target_monotonic - now
    if remaining <= 0.0:
        return now

    if sys.platform == "win32":
        # On Windows, perf_counter() is always sub-microsecond (QPC), whereas monotonic()
        # tracks the system timer tick. Anchor remaining time to perf_counter() for the spin.
        perf_target = target_monotonic if clock is time.perf_counter else time.perf_counter() + remaining
        # Keep a slightly wider spin cushion on Windows where sleep can overshoot by ~1-2 ms.
        win_spin = max(spin_s, 0.0015)
        coarse = (perf_target - time.perf_counter()) - win_spin
        if coarse > 0.0:
            time.sleep(coarse)
        while time.perf_counter() < perf_target:
            pass
        return clock()

    coarse = remaining - spin_s
    if coarse > 0.0:
        time.sleep(coarse)
    while (now := clock()) < target_monotonic:
        pass
    return now
