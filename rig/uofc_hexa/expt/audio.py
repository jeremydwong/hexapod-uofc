"""Cross-platform non-blocking audio cues and CoP baseline measurement with audio countdown.

Zero external dependencies:
  - Windows: winsound.Beep (stdlib)
  - macOS:   generated PCM WAV played via afplay
  - Linux:   generated PCM WAV played via pw-play / paplay / aplay (fallback: terminal bell)
"""
from __future__ import annotations

from datetime import datetime, timezone
import io
import math
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
import time
from typing import Any
import wave

import numpy as np

from uofc_hexa.expt import forces, packet

_COL = {f: i for i, f in enumerate(packet.FIELDS)}
_AI0 = _COL["ai1"]
_WAV_CACHE: dict[tuple[int, int, int], Path] = {}
_WAV_LOCK = threading.Lock()


def _make_sine_wav_bytes(freq_hz: float, duration_ms: int, volume: float = 0.45, sample_rate: int = 44100) -> bytes:
    """Generate a smooth cosine-tapered sine tone as 16-bit mono PCM WAV bytes."""
    n = max(1, int(sample_rate * duration_ms / 1000.0))
    fade = min(n // 8, int(sample_rate * 0.008))  # 8 ms click-free edge ramp
    t = np.arange(n, dtype=float) / sample_rate
    sig = np.sin(2.0 * math.pi * float(freq_hz) * t) * float(volume)
    if fade > 1:
        ramp = 0.5 * (1.0 - np.cos(np.linspace(0.0, math.pi, fade)))
        sig[:fade] *= ramp
        sig[-fade:] *= ramp[::-1]
    pcm = np.clip(np.rint(sig * 32767.0), -32768, 32767).astype("<i2")
    buf = io.BytesIO()
    with wave.open(buf, "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(sample_rate)
        wf.writeframes(pcm.tobytes())
    return buf.getvalue()


def _cached_wav_path(freq_hz: float, duration_ms: int, volume: float = 0.45) -> Path:
    key = (int(round(freq_hz)), int(round(duration_ms)), int(round(volume * 100)))
    with _WAV_LOCK:
        path = _WAV_CACHE.get(key)
        if path is not None and path.exists():
            return path
        cache_dir = Path(tempfile.gettempdir()) / "uofc_hexa_audio"
        cache_dir.mkdir(parents=True, exist_ok=True)
        path = cache_dir / f"beep_{key[0]}hz_{key[1]}ms_{key[2]}.wav"
        if not path.exists():
            path.write_bytes(_make_sine_wav_bytes(freq_hz, duration_ms, volume))
        _WAV_CACHE[key] = path
        return path


def play_beep_sync(freq_hz: float = 660.0, duration_ms: int = 130, volume: float = 0.45) -> None:
    """Play a single tone synchronously (best-effort, never raises)."""
    freq = max(37, min(32767, int(round(freq_hz))))
    dur = max(20, int(round(duration_ms)))
    try:
        if sys.platform == "win32":
            import winsound
            winsound.Beep(freq, dur)
            return
        wav = _cached_wav_path(freq, dur, volume)
        if sys.platform == "darwin" and shutil.which("afplay"):
            subprocess.run(["afplay", str(wav)], check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return
        for player in ("pw-play", "paplay", "aplay"):
            exe = shutil.which(player)
            if exe:
                cmd = [exe, "-q", str(wav)] if player == "aplay" else [exe, str(wav)]
                subprocess.run(cmd, check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                return
        sys.stdout.write("\a")
        sys.stdout.flush()
    except Exception:
        pass


def play_beep(freq_hz: float = 660.0, duration_ms: int = 130, volume: float = 0.45) -> None:
    """Play a single tone asynchronously in a daemon thread (non-blocking)."""
    threading.Thread(target=play_beep_sync, args=(freq_hz, duration_ms, volume), daemon=True).start()


def play_chime(notes: list[tuple[float, int, float]] | None = None) -> None:
    """Play a short sequence of (freq_hz, duration_ms, pause_after_s) asynchronously."""
    seq = notes or [(880.0, 110, 0.05), (1175.0, 180, 0.0)]

    def _run():
        for freq, dur, pause in seq:
            play_beep_sync(freq, dur)
            if pause > 0:
                time.sleep(pause)

    threading.Thread(target=_run, daemon=True).start()


class CoPBaselineEstimator:
    """Non-blocking GUI state machine: audio countdown (5..4..3..2..1..GO) -> 1 kHz CoP baseline estimate.

    Polled from the GUI frame timer (`poll(rx)`) so it never blocks plotting or worker processes.
    """

    def __init__(self, countdown_s: int = 5, measure_s: float = 3.0, audio: bool = True):
        self.countdown_s = max(0, int(countdown_s))
        self.measure_s = max(0.5, float(measure_s))
        self.audio = bool(audio)
        self.phase: str = "idle"  # idle | countdown | measuring | done
        self._phase_t0: float = 0.0
        self._last_beep_count: int | None = None
        self._sg_t_start: float | None = None
        self.result: dict[str, Any] | None = None
        self.message: str = ""

    @property
    def active(self) -> bool:
        return self.phase in ("countdown", "measuring")

    @property
    def center_mm(self) -> tuple[float, float] | None:
        if self.result is None:
            return None
        cm = self.result.get("cop_mean_mm")
        if cm is None or not all(math.isfinite(v) for v in cm):
            return None
        return (float(cm[0]), float(cm[1]))

    def start(self, rx) -> bool:
        """Start countdown + CoP measurement. Returns False if no packets are arriving yet."""
        if rx is None or rx.last is None:
            self.message = "Measure CoP: waiting for Speedgoat stream"
            print(self.message)
            return False
        now = time.perf_counter()
        self._phase_t0 = now
        self._last_beep_count = None
        self._sg_t_start = None
        if self.countdown_s > 0:
            self.phase = "countdown"
            self.message = f"CoP baseline: stand still in {self.countdown_s}..."
            print(f"CoP baseline started: {self.countdown_s} s countdown, then {self.measure_s:g} s measurement")
        else:
            self._enter_measuring(rx, now)
        return True

    def cancel(self) -> None:
        if self.active:
            self.phase = "idle"
            self.message = "CoP baseline cancelled"
            print(self.message)

    def _enter_measuring(self, rx, now: float) -> None:
        self.phase = "measuring"
        self._phase_t0 = now
        self._sg_t_start = float(rx.last.t) if rx.last is not None else None
        self.message = f"Measuring CoP (0.0 / {self.measure_s:.1f} s) — stand still..."
        print(f"CoP baseline: measuring for {self.measure_s:g} s (stand still)")
        if self.audio:
            play_beep(990.0, 220)

    def _finish(self, rx) -> dict[str, Any]:
        n_pull = int((self.measure_s + 2.0) * 1000)
        d = rx.snapshot(n_pull) if rx is not None else None
        if d is None or len(d) == 0:
            self.phase = "idle"
            self.message = "CoP baseline failed: no samples received"
            print(self.message)
            return {}

        t_col = d[:, _COL["t"]]
        sg_t_end = float(t_col[-1])
        sg_t_start = self._sg_t_start if self._sg_t_start is not None else (sg_t_end - self.measure_s)
        seg = d[(t_col >= sg_t_start) & (t_col <= sg_t_end)]
        if len(seg) < 10:
            seg = d[t_col >= sg_t_end - self.measure_s]

        fz_arr, cop_arr = forces.combined_many(seg[:, _AI0:_AI0 + 12])
        valid = np.isfinite(cop_arr[:, 0]) & np.isfinite(cop_arr[:, 1])
        n_samples = int(len(seg))
        n_loaded = int(np.sum(valid))
        fz_mean = float(np.mean(fz_arr)) if n_samples else 0.0

        sg_cop_x = float(np.mean(seg[:, _COL["cop_x"]])) if n_samples else float("nan")
        sg_cop_y = float(np.mean(seg[:, _COL["cop_y"]])) if n_samples else float("nan")

        if n_loaded >= 5:
            cx = float(np.mean(cop_arr[valid, 0]))
            cy = float(np.mean(cop_arr[valid, 1]))
            sx = float(np.std(cop_arr[valid, 0]))
            sy = float(np.std(cop_arr[valid, 1]))
            s_tot = float(math.hypot(sx, sy))
            cop_mean = [round(cx, 3), round(cy, 3)]
            cop_sd = [round(sx, 3), round(sy, 3), round(s_tot, 3)]
            summary = f"CoP measured: ({cx:+.1f}, {cy:+.1f}) mm, SD {s_tot:.1f} mm, Fz {fz_mean:.0f} N ({n_loaded} samples)"
        else:
            cop_mean = None
            cop_sd = None
            summary = f"CoP measured: unloaded (Fz {fz_mean:.0f} N, {n_loaded}/{n_samples} loaded samples)"

        self.result = {
            "measured_utc": datetime.now(timezone.utc).isoformat(),
            "countdown_s": self.countdown_s,
            "measure_s": self.measure_s,
            "sg_t_start": round(float(seg[0, _COL["t"]]), 6) if n_samples else None,
            "sg_t_end": round(sg_t_end, 6) if n_samples else None,
            "n_samples": n_samples,
            "n_loaded": n_loaded,
            "fz_mean_N": round(fz_mean, 2),
            "cop_mean_mm": cop_mean,
            "cop_sd_mm": cop_sd,
            "speedgoat_cop_mean_mm": [round(sg_cop_x, 3), round(sg_cop_y, 3)],
        }
        self.phase = "done"
        self.message = summary
        print(summary)
        if self.audio:
            play_chime()
        return self.result

    def poll(self, rx) -> str:
        """Advance countdown / measurement state; return current status string (or '' when idle)."""
        if self.phase == "idle":
            return ""
        now = time.perf_counter()
        if self.phase == "countdown":
            rem = self.countdown_s - (now - self._phase_t0)
            if rem <= 0.0:
                self._enter_measuring(rx, now)
            else:
                sec = int(math.ceil(rem))
                if sec != self._last_beep_count:
                    self._last_beep_count = sec
                    self.message = f"CoP baseline: stand still in {sec}..."
                    if self.audio:
                        play_beep(660.0, 120)
            return self.message

        if self.phase == "measuring":
            elapsed = now - self._phase_t0
            if elapsed >= self.measure_s:
                self._finish(rx)
            else:
                self.message = f"Measuring CoP ({elapsed:.1f} / {self.measure_s:.1f} s) — stand still..."
            return self.message

        return self.message
