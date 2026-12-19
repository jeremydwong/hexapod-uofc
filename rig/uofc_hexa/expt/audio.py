"""Cross-platform non-blocking audio cues, voice feedback, and CoP baseline measurement.

Zero external dependencies:
  - Windows: winsound.Beep / winsound.PlaySound (stdlib) + PowerShell System.Speech fallback
  - macOS:   generated/pre-rendered PCM WAV played via afplay + `say` fallback
  - Linux:   generated/pre-rendered PCM WAV played via pw-play / paplay / aplay + `espeak-ng` fallback
"""
from __future__ import annotations

from datetime import datetime, timezone
import hashlib
import io
import math
import os
from pathlib import Path
import queue
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
import time
from typing import Any, Callable
import wave

import numpy as np

from uofc_hexa.expt import forces, packet, protocol
from uofc_hexa.expt.fsm import S_HOMED, S_MOVETGT

_COL = {f: i for i, f in enumerate(packet.FIELDS)}
_AI0 = _COL["ai1"]
_WAV_CACHE: dict[tuple[int, int, int], Path] = {}
_WAV_LOCK = threading.Lock()

def default_voices_dir(create: bool = False) -> Path:
    """Default folder for pre-rendered voice cue WAV files: `<User Documents>/hexapod-audio`."""
    return protocol.default_audio_dir(create=create)


DEFAULT_VOICES_DIR = default_voices_dir(create=False)

STANDARD_VOICE_PHRASES: dict[str, str] = {
    "forward": "Forward",
    "backward": "Backward",
    "left": "Left",
    "right": "Right",
    "ready": "Ready",
    "quiet_stance": "Quiet stance",
    "excellent": "Excellent",
    "good": "Good",
    "fair": "Fair",
    "poor": "Poor",
    "stepped": "Stepped",
    "trial_complete": "Trial complete",
    "block_complete": "Block complete",
    "stand_still": "Stand still",
    "lowering": "Lowering",
    "lifting": "Lifting",
}


def phrase_slug(text: str) -> str:
    """Normalize a cue string or slug to lowercase snake_case (e.g. 'Quiet stance' -> 'quiet_stance')."""
    return re.sub(r"[^a-z0-9]+", "_", str(text or "").strip().lower()).strip("_")


def _make_sine_pcm(freq_hz: float, duration_ms: int, volume: float = 0.45, sample_rate: int = 44100) -> np.ndarray:
    """Generate a smooth cosine-tapered sine tone as 16-bit signed mono PCM samples."""
    n = max(1, int(sample_rate * duration_ms / 1000.0))
    fade = min(n // 8, int(sample_rate * 0.008))  # 8 ms click-free edge ramp
    t = np.arange(n, dtype=float) / sample_rate
    sig = np.sin(2.0 * math.pi * float(freq_hz) * t) * float(volume)
    if fade > 1:
        ramp = 0.5 * (1.0 - np.cos(np.linspace(0.0, math.pi, fade)))
        sig[:fade] *= ramp
        sig[-fade:] *= ramp[::-1]
    return np.clip(np.rint(sig * 32767.0), -32768, 32767).astype("<i2")


def _pcm_samples_to_wav_bytes(pcm: np.ndarray, sample_rate: int = 44100) -> bytes:
    buf = io.BytesIO()
    with wave.open(buf, "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(int(sample_rate))
        wf.writeframes(np.asarray(pcm, dtype="<i2").tobytes())
    return buf.getvalue()


def _make_sine_wav_bytes(freq_hz: float, duration_ms: int, volume: float = 0.45, sample_rate: int = 44100) -> bytes:
    """Generate a smooth cosine-tapered sine tone as 16-bit mono PCM WAV bytes."""
    return _pcm_samples_to_wav_bytes(_make_sine_pcm(freq_hz, duration_ms, volume, sample_rate), sample_rate)


def _make_multi_beep_wav_bytes(
    n_beeps: int = 2,
    gap_s: float = 0.5,
    freq1_hz: float = 660.0,
    dur1_ms: int = 110,
    freq2_hz: float = 880.0,
    dur2_ms: int = 130,
    volume: float = 0.35,
    sample_rate: int = 44100,
) -> bytes:
    """Pre-render `n_beeps` evenly-spaced tones into ONE sample-exact 16-bit mono WAV.

    Beeping cadence: `n_beeps - 1` tones at `freq1_hz` followed by the final tone at `freq2_hz`,
    with exact onset-to-onset spacing `gap_s` (clamped so silence >= 10 ms between tones).
    """
    n = max(1, min(8, int(n_beeps)))
    if n == 1:
        return _make_sine_wav_bytes(freq1_hz, dur1_ms, volume, sample_rate)
    p1 = _make_sine_pcm(freq1_hz, dur1_ms, volume, sample_rate)
    p_last = _make_sine_pcm(freq2_hz, dur2_ms, volume, sample_rate)
    silence_s = max(0.01, float(gap_s) - (len(p1) / float(sample_rate)))
    silence = np.zeros(max(1, int(round(silence_s * sample_rate))), dtype="<i2")
    parts: list[np.ndarray] = []
    for _ in range(n - 1):
        parts.append(p1)
        parts.append(silence)
    parts.append(p_last)
    return _pcm_samples_to_wav_bytes(np.concatenate(parts), sample_rate)


def _make_double_beep_wav_bytes(
    gap_s: float = 0.5,
    freq1_hz: float = 660.0,
    dur1_ms: int = 110,
    freq2_hz: float = 880.0,
    dur2_ms: int = 130,
    volume: float = 0.35,
    sample_rate: int = 44100,
) -> bytes:
    """Pre-render beep1 + silence + beep2 into ONE sample-exact 16-bit mono WAV."""
    return _make_multi_beep_wav_bytes(2, gap_s, freq1_hz, dur1_ms, freq2_hz, dur2_ms, volume, sample_rate)


_DOUBLE_WAV_CACHE: dict[tuple[int, int, int, int, int, int, int], tuple[bytes, Path]] = {}


def _cached_multi_beep_wav(
    n_beeps: int = 2,
    gap_s: float = 0.5,
    freq1_hz: float = 660.0,
    dur1_ms: int = 110,
    freq2_hz: float = 880.0,
    dur2_ms: int = 130,
    volume: float = 0.35,
) -> tuple[bytes, Path]:
    """Return `(wav_bytes, cached_path)` for a sample-exact pre-rendered `n_beeps` WAV."""
    n = max(1, min(8, int(n_beeps)))
    key = (
        n,
        int(round(gap_s * 1000)),
        int(round(freq1_hz)),
        int(round(dur1_ms)),
        int(round(freq2_hz)),
        int(round(dur2_ms)),
        int(round(volume * 100)),
    )
    with _WAV_LOCK:
        cached = _DOUBLE_WAV_CACHE.get(key)
        if cached is not None and cached[1].exists():
            return cached
        wav_bytes = _make_multi_beep_wav_bytes(n, gap_s, freq1_hz, dur1_ms, freq2_hz, dur2_ms, volume)
        cache_dir = Path(tempfile.gettempdir()) / "uofc_hexa_audio"
        cache_dir.mkdir(parents=True, exist_ok=True)
        path = cache_dir / f"mbeep_{n}x_{key[2]}hz_{key[3]}ms_gap{key[1]}ms_{key[4]}hz_{key[5]}ms_{key[6]}.wav"
        if not path.exists():
            path.write_bytes(wav_bytes)
        _DOUBLE_WAV_CACHE[key] = (wav_bytes, path)
        return wav_bytes, path


def _cached_double_beep_wav(
    gap_s: float = 0.5,
    freq1_hz: float = 660.0,
    dur1_ms: int = 110,
    freq2_hz: float = 880.0,
    dur2_ms: int = 130,
    volume: float = 0.35,
) -> tuple[bytes, Path]:
    """Return `(wav_bytes, cached_path)` for a sample-exact pre-rendered two-beep WAV."""
    return _cached_multi_beep_wav(2, gap_s, freq1_hz, dur1_ms, freq2_hz, dur2_ms, volume)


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


def play_wav_sync(path: Path | str) -> bool:
    """Play a WAV file synchronously (cross-platform, best-effort, never raises)."""
    try:
        wav_path = Path(path)
        if not wav_path.is_file():
            return False
        if sys.platform == "win32":
            import winsound
            winsound.PlaySound(str(wav_path), winsound.SND_FILENAME)
            return True
        if sys.platform == "darwin":
            exe = shutil.which("afplay")
            if exe:
                subprocess.run([exe, str(wav_path)], check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                return True
        for player in ("pw-play", "paplay", "aplay"):
            exe = shutil.which(player)
            if exe:
                cmd = [exe, "-q", str(wav_path)] if player == "aplay" else [exe, str(wav_path)]
                subprocess.run(cmd, check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                return True
        return False
    except Exception:
        return False


def play_wav(path: Path | str) -> None:
    """Play a WAV file asynchronously in a daemon thread (non-blocking, never raises)."""
    try:
        threading.Thread(target=play_wav_sync, args=(Path(path),), daemon=True).start()
    except Exception:
        pass


def play_wav_bytes_sync(wav_bytes: bytes, *, cache_path: Path | None = None, async_win: bool = False) -> bool:
    """Play WAV bytes directly (`SND_MEMORY` sync or `SND_FILENAME|SND_ASYNC` on Windows; never raises)."""
    try:
        if not wav_bytes:
            return False
        if sys.platform == "win32":
            import winsound
            if async_win:
                # CPython winsound forbids combining SND_MEMORY | SND_ASYNC (raises RuntimeError);
                # use the cached file path with SND_FILENAME | SND_ASYNC for non-blocking playback.
                target = cache_path
                if target is None:
                    digest = hashlib.sha1(wav_bytes).hexdigest()[:12]
                    target = Path(tempfile.gettempdir()) / "uofc_hexa_audio" / f"mem_{digest}.wav"
                if not target.is_file():
                    target.parent.mkdir(parents=True, exist_ok=True)
                    target.write_bytes(wav_bytes)
                winsound.PlaySound(str(target), winsound.SND_FILENAME | winsound.SND_ASYNC)
                return True
            winsound.PlaySound(wav_bytes, winsound.SND_MEMORY)
            return True
        if cache_path is not None:
            if not cache_path.is_file():
                cache_path.parent.mkdir(parents=True, exist_ok=True)
                cache_path.write_bytes(wav_bytes)
            return play_wav_sync(cache_path)
        digest = hashlib.sha1(wav_bytes).hexdigest()[:12]
        tmp = Path(tempfile.gettempdir()) / "uofc_hexa_audio" / f"mem_{digest}.wav"
        if not tmp.is_file():
            tmp.parent.mkdir(parents=True, exist_ok=True)
            tmp.write_bytes(wav_bytes)
        return play_wav_sync(tmp)
    except Exception:
        return False


def play_multi_beep_sync(
    n_beeps: int = 2,
    gap_s: float = 0.5,
    freq1_hz: float = 660.0,
    dur1_ms: int = 110,
    freq2_hz: float = 880.0,
    dur2_ms: int = 130,
    volume: float = 0.35,
    *,
    async_win: bool = False,
) -> bool:
    """Play a sample-exact pre-rendered multi-beep WAV synchronously (with per-tone fallback, never raises)."""
    n = max(1, min(8, int(n_beeps)))
    try:
        wav_bytes, path = _cached_multi_beep_wav(n, gap_s, freq1_hz, dur1_ms, freq2_hz, dur2_ms, volume)
        if play_wav_bytes_sync(wav_bytes, cache_path=path, async_win=async_win):
            return True
    except Exception:
        pass
    try:
        for i in range(n):
            is_last = (i == n - 1) and (n >= 2)
            play_beep_sync(freq2_hz if is_last else freq1_hz, dur2_ms if is_last else dur1_ms, volume)
            if i < n - 1:
                wait_s = max(0.01, float(gap_s) - (float(dur1_ms) / 1000.0))
                time.sleep(wait_s)
        return True
    except Exception:
        return False


def play_double_beep_sync(
    gap_s: float = 0.5,
    freq1_hz: float = 660.0,
    dur1_ms: int = 110,
    freq2_hz: float = 880.0,
    dur2_ms: int = 130,
    volume: float = 0.35,
    *,
    async_win: bool = False,
) -> bool:
    """Play a sample-exact pre-rendered two-beep WAV synchronously (with two-tone fallback, never raises)."""
    return play_multi_beep_sync(2, gap_s, freq1_hz, dur1_ms, freq2_hz, dur2_ms, volume, async_win=async_win)


def play_double_beep(
    gap_s: float = 0.5,
    freq1_hz: float = 660.0,
    dur1_ms: int = 110,
    freq2_hz: float = 880.0,
    dur2_ms: int = 130,
    volume: float = 0.35,
) -> None:
    """Play a sample-exact pre-rendered two-beep WAV asynchronously (non-blocking, never raises)."""
    try:
        if sys.platform == "win32":
            # SND_MEMORY|SND_ASYNC returns immediately on Windows without spawning a thread
            play_double_beep_sync(gap_s, freq1_hz, dur1_ms, freq2_hz, dur2_ms, volume, async_win=True)
            return
        threading.Thread(
            target=play_double_beep_sync,
            args=(gap_s, freq1_hz, dur1_ms, freq2_hz, dur2_ms, volume),
            daemon=True,
        ).start()
    except Exception:
        pass


class _AudioQueue:
    """Single prioritized audio worker thread: cues (priority 0) preempt droppable feedback (priority 1)."""

    def __init__(self, name: str = "uofc-hexa-audio"):
        self._name = name
        self._pq: queue.PriorityQueue[tuple[int, int, float | None, bool, Callable[[], None]]] = queue.PriorityQueue()
        self._lock = threading.Lock()
        self._seq = 0
        self._thread: threading.Thread | None = None
        self._dropped_count = 0

    def _ensure_started(self) -> None:
        if self._thread is None or not self._thread.is_alive():
            self._thread = threading.Thread(target=self._worker, name=self._name, daemon=True)
            self._thread.start()

    def _purge_droppable_locked(self) -> int:
        """Drop any queued droppable feedback items so urgent cues never wait behind stale grades."""
        kept = []
        dropped = 0
        while True:
            try:
                item = self._pq.get_nowait()
            except queue.Empty:
                break
            if item[3]:  # droppable
                dropped += 1
                self._pq.task_done()
            else:
                kept.append(item)
        for item in kept:
            self._pq.put_nowait(item)
        self._dropped_count += dropped
        return dropped

    def flush_droppable(self) -> int:
        with self._lock:
            return self._purge_droppable_locked()

    @property
    def dropped_count(self) -> int:
        return self._dropped_count

    def submit(
        self,
        fn: Callable[[], None],
        *,
        priority: int = 0,
        droppable: bool = False,
        max_age_s: float | None = None,
    ) -> None:
        deadline = (time.monotonic() + float(max_age_s)) if max_age_s is not None else None
        with self._lock:
            if int(priority) == 0 and not droppable:
                self._purge_droppable_locked()
            self._seq += 1
            self._pq.put_nowait((int(priority), self._seq, deadline, bool(droppable), fn))
            self._ensure_started()

    def drain(self, timeout_s: float = 2.0) -> bool:
        """Wait up to `timeout_s` for currently queued tasks to complete (useful in tests)."""
        end = time.monotonic() + float(timeout_s)
        while self._pq.unfinished_tasks > 0 and time.monotonic() < end:
            time.sleep(0.005)
        return self._pq.unfinished_tasks == 0

    def _worker(self) -> None:
        while True:
            prio, _seq, deadline, droppable, fn = self._pq.get()
            try:
                if droppable and deadline is not None and time.monotonic() > deadline:
                    self._dropped_count += 1
                else:
                    fn()
            except Exception:
                pass
            finally:
                self._pq.task_done()


_DEFAULT_AUDIO_QUEUE = _AudioQueue()


def _synthesize_os_tts_wav(text: str, out_wav: Path) -> bool:
    """Synthesize `text` to a WAV file using built-in OS TTS tools (offline fallback, never raises)."""
    spoken = str(text or "").strip()
    if not spoken:
        return False
    tmp_path: Path | None = None
    try:
        out_wav.parent.mkdir(parents=True, exist_ok=True)
        tmp_path = out_wav.with_name(f".{out_wav.stem}.{os.getpid()}.{threading.get_ident()}.tmp.wav")
        if sys.platform == "win32":
            ps = shutil.which("powershell") or shutil.which("pwsh")
            if not ps:
                return False
            script = (
                "Add-Type -AssemblyName System.Speech; "
                "$s = New-Object System.Speech.Synthesis.SpeechSynthesizer; "
                "$s.SetOutputToWaveFile($env:UOFC_HEXA_TTS_OUT); "
                "$s.Speak($env:UOFC_HEXA_TTS_TEXT); "
                "$s.Dispose()"
            )
            env = dict(os.environ)
            env["UOFC_HEXA_TTS_TEXT"] = spoken
            env["UOFC_HEXA_TTS_OUT"] = str(tmp_path)
            subprocess.run(
                [ps, "-NoProfile", "-NonInteractive", "-Command", script],
                env=env,
                check=False,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=15.0,
            )
        elif sys.platform == "darwin":
            say_exe = shutil.which("say")
            if not say_exe:
                return False
            subprocess.run(
                [say_exe, "-o", str(tmp_path), "--data-format=LEI16@24000", "--", spoken],
                check=False,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=15.0,
            )
        else:
            tts_exe = shutil.which("espeak-ng") or shutil.which("espeak")
            if not tts_exe:
                return False
            subprocess.run(
                [tts_exe, "-w", str(tmp_path), "--", spoken],
                check=False,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=15.0,
            )

        if tmp_path.is_file() and tmp_path.stat().st_size > 44:
            os.replace(tmp_path, out_wav)
            return True
        if tmp_path.exists():
            tmp_path.unlink(missing_ok=True)
        return False
    except Exception:
        if tmp_path is not None:
            try:
                tmp_path.unlink(missing_ok=True)
            except OSError:
                pass
        return False


class VoiceCueEngine:
    """Zero-stutter voice cue player: pre-rendered Kore WAV clips with offline OS TTS fallback.

    Looks up pre-rendered `.wav` clips in `assets_dir/<voice>/<slug>.wav` first (instant playback),
    falling back to cached OS TTS synthesis when a clip is absent. Routes asynchronous playback
    through a single prioritized audio queue thread (trial cues take priority; post-trial spoken
    feedback can be marked `droppable=True` so it never delays or collides with incoming cues).
    Silently no-ops when `enabled=False`.
    """

    def __init__(
        self,
        voice: str = "kore",
        enabled: bool = True,
        assets_dir: Path | None = None,
        *,
        cache_dir: Path | None = None,
        audio_queue: _AudioQueue | None = None,
    ):
        self.voice = str(voice or "kore").strip().lower()
        self.enabled = bool(enabled)
        self.assets_dir = Path(assets_dir) if assets_dir is not None else default_voices_dir(create=False)
        self.cache_dir = (
            Path(cache_dir)
            if cache_dir is not None
            else (Path(tempfile.gettempdir()) / "uofc_hexa_tts_cache")
        )
        self._synth_lock = threading.Lock()
        self._play_lock = threading.Lock()
        self._queue = audio_queue if audio_queue is not None else _AudioQueue(name="uofc-hexa-voice")

    def flush_droppable(self) -> int:
        """Drop any pending droppable feedback items (e.g. stale post-trial grades)."""
        return self._queue.flush_droppable()

    @staticmethod
    def canonical_text(text_or_slug: str) -> tuple[str, str]:
        """Return `(spoken_text, normalized_slug)` for a phrase or standard slug."""
        raw = str(text_or_slug or "").strip()
        slug = phrase_slug(raw)
        if raw.lower() in STANDARD_VOICE_PHRASES:
            return STANDARD_VOICE_PHRASES[raw.lower()], slug
        if slug in STANDARD_VOICE_PHRASES and "_" in raw:
            return STANDARD_VOICE_PHRASES[slug], slug
        return raw, slug

    def resolve_wav(self, text_or_slug: str) -> Path | None:
        """Return the pre-rendered WAV path for `text_or_slug` if present on disk, else None.

        Checks `<assets_dir>/<voice>/<slug>.wav` first, then `<assets_dir>/<slug>.wav` directly
        so `.wav` clips can live either in `Documents/hexapod-audio/kore/` or flat in
        `Documents/hexapod-audio/`.
        """
        _, slug = self.canonical_text(text_or_slug)
        if not slug:
            return None
        cand = self.assets_dir / self.voice / f"{slug}.wav"
        if cand.is_file():
            return cand
        direct = self.assets_dir / f"{slug}.wav"
        if direct.is_file():
            return direct
        return None

    def _os_tts_cache_path(self, text: str, slug: str) -> Path:
        digest = hashlib.sha1(text.encode("utf-8")).hexdigest()[:8]
        stem = (slug[:40] or "cue")
        return self.cache_dir / f"{stem}_{digest}.wav"

    def speak(
        self,
        text_or_slug: str,
        *,
        blocking: bool = False,
        priority: int = 0,
        droppable: bool = False,
        max_age_s: float | None = None,
    ) -> dict[str, Any]:
        """Speak a phrase or slug asynchronously via the single audio queue (or synchronously if `blocking=True`).

        Returns a JSON-serializable metadata dict:
            {"text": str, "slug": str, "source": "kore_wav"|"os_tts"|"disabled", "ts_monotonic": float}
        """
        ts = float(time.monotonic())
        text, slug = self.canonical_text(text_or_slug)
        if not self.enabled or not text:
            return {"text": text, "slug": slug, "source": "disabled", "ts_monotonic": ts}

        wav = self.resolve_wav(text_or_slug)
        if wav is not None:
            def _play_pre() -> None:
                with self._play_lock:
                    play_wav_sync(wav)

            if blocking:
                _play_pre()
            else:
                self._queue.submit(_play_pre, priority=priority, droppable=droppable, max_age_s=max_age_s)
            return {
                "text": text,
                "slug": slug,
                "source": "kore_wav",
                "ts_monotonic": ts,
                "path": str(wav),
            }

        cache_wav = self._os_tts_cache_path(text, slug)

        def _synth_and_play() -> None:
            with self._synth_lock:
                ready = cache_wav.is_file() and cache_wav.stat().st_size > 44
                if not ready:
                    ready = _synthesize_os_tts_wav(text, cache_wav)
            if ready:
                with self._play_lock:
                    play_wav_sync(cache_wav)

        if blocking:
            _synth_and_play()
        else:
            self._queue.submit(_synth_and_play, priority=priority, droppable=droppable, max_age_s=max_age_s)
        return {
            "text": text,
            "slug": slug,
            "source": "os_tts",
            "ts_monotonic": ts,
            "path": str(cache_wav),
        }

    @staticmethod
    def direction_cue_for_trial(trial_spec: dict[str, Any] | None) -> str:
        """Map a trial dict to a concise spoken direction cue."""
        if not isinstance(trial_spec, dict):
            return "Ready"
        kind = str(trial_spec.get("trial_kind") or "").strip().lower()
        try:
            dist = float(trial_spec.get("distance_mm", 0.0))
        except (TypeError, ValueError):
            dist = 0.0
        if kind == "quiet_stance" or abs(dist) < 1e-9:
            return "Quiet stance"

        axis = trial_spec.get("axis")
        axis_str = str(axis).strip().lower() if axis is not None else ""
        if axis in (1, 1.0) or axis_str == "surge":
            return "Forward" if dist > 0.0 else "Backward"
        if axis in (2, 2.0) or axis_str == "sway":
            return "Right" if dist > 0.0 else "Left"
        return "Ready"


class TrialCueScheduler:
    """Non-blocking per-trial warning beep & voice cue scheduler polled from the GUI/session loop.

    Pre-renders 2-beep warning pairs (`beep-gap-beep`) as a single sample-exact WAV routed through
    the single prioritized audio queue (cues preempt droppable post-trial grade speech), and logs
    every fired cue with honest Speedgoat & host timing fields (`sg_t`, `sg_t_cmd`, `entry_sg_t`,
    `onset_sg_t`, `foreperiod_actual_s`, `gate_delay_s`, `host_t`, `t_state`, `label`) in
    `self.events` (JSON-serializable for `meta_json["audio_events"]` and `.npz` export).
    """

    BEEP1_FREQ_HZ: float = 660.0
    BEEP1_DURATION_MS: int = 110
    BEEP2_FREQ_HZ: float = 880.0
    BEEP2_DURATION_MS: int = 130
    BEEP_VOLUME: float = 0.35

    def __init__(
        self,
        voice_engine: VoiceCueEngine | None = None,
        enabled: bool = True,
        *,
        default_cues: dict[str, Any] | None = None,
        play_beep_fn: Callable[[float, int], Any] | None = None,
        play_double_beep_fn: Callable[[float, float, int, float, int], Any] | None = None,
    ):
        self.voice_engine = voice_engine
        self.enabled = bool(enabled)
        self.default_cues = dict(default_cues) if isinstance(default_cues, dict) else {}
        self._play_beep_fn = play_beep_fn
        self._play_double_beep_fn = play_double_beep_fn
        self._audio_queue = voice_engine._queue if voice_engine is not None else _DEFAULT_AUDIO_QUEUE
        self.events: list[dict[str, Any]] = []
        self.trial_timing: list[dict[str, Any]] = []
        self._in_homed: bool = False
        self._active_trial: int | None = None
        self._n_beeps: int = 0
        self._beep_gap_s: float = 0.5
        self._random_s: float = 0.0
        self._voice_text: str = ""
        self._beep1_fired: bool = False
        self._beep2_fired: bool = False
        self._beeps_fired_count: int = 0
        self._voice_fired: bool = False
        self._double_wav_issued: bool = False
        self._beep1_t_state: float = 0.0
        self._beep1_sg_t: float | None = None
        self._beep2_sg_t: float | None = None
        self._last_beep_sg_t: float | None = None
        self._entry_sg_t: float | None = None
        self._onset_recorded_for_trial: int | None = None
        self._active_trial_events: list[dict[str, Any]] = []

    def reset(self) -> None:
        """Clear recorded events and internal per-trial cue state."""
        self.events.clear()
        self.trial_timing.clear()
        self._in_homed = False
        self._active_trial = None
        self._n_beeps = 0
        self._beep_gap_s = 0.5
        self._random_s = 0.0
        self._voice_text = ""
        self._beep1_fired = False
        self._beep2_fired = False
        self._beeps_fired_count = 0
        self._voice_fired = False
        self._double_wav_issued = False
        self._beep1_t_state = 0.0
        self._beep1_sg_t = None
        self._beep2_sg_t = None
        self._last_beep_sg_t = None
        self._entry_sg_t = None
        self._onset_recorded_for_trial = None
        self._active_trial_events = []

    def _emit_single_beep(self, freq_hz: float, duration_ms: int) -> None:
        if self._play_beep_fn is not None:
            self._play_beep_fn(freq_hz, duration_ms)
        else:
            self._audio_queue.submit(
                lambda: play_beep_sync(freq_hz, duration_ms, self.BEEP_VOLUME),
                priority=0,
                droppable=False,
            )

    def _emit_multi_beep(self, n_beeps: int, gap_s: float) -> bool:
        """Emit a single pre-rendered sample-exact `n_beeps` WAV; returns True if combined WAV was used."""
        n = max(2, min(8, int(n_beeps)))
        if self._play_double_beep_fn is not None:
            self._play_double_beep_fn(
                gap_s,
                self.BEEP1_FREQ_HZ,
                self.BEEP1_DURATION_MS,
                self.BEEP2_FREQ_HZ,
                self.BEEP2_DURATION_MS,
            )
            return True
        if self._play_beep_fn is not None:
            # Explicit single-beep hook injected (e.g. unit test verifying per-beep callback)
            self._play_beep_fn(self.BEEP1_FREQ_HZ, self.BEEP1_DURATION_MS)
            return False
        self._audio_queue.submit(
            lambda: play_multi_beep_sync(
                n,
                gap_s,
                self.BEEP1_FREQ_HZ,
                self.BEEP1_DURATION_MS,
                self.BEEP2_FREQ_HZ,
                self.BEEP2_DURATION_MS,
                self.BEEP_VOLUME,
                async_win=False,
            ),
            priority=0,
            droppable=False,
        )
        return True

    def _emit_double_beep(self, gap_s: float) -> bool:
        return self._emit_multi_beep(2, gap_s)

    def _resolve_trial_cue_cfg(self, trial_spec: dict[str, Any] | None) -> tuple[int, float, float, str]:
        spec = trial_spec if isinstance(trial_spec, dict) else {}
        defaults_enabled = bool(self.default_cues.get("enabled", True)) if self.default_cues else False

        raw_beeps = spec.get("beeps")
        if raw_beeps is None and defaults_enabled:
            raw_beeps = self.default_cues.get("beeps", 0)
        try:
            n_beeps = max(0, min(4, int(raw_beeps or 0)))
        except (TypeError, ValueError):
            n_beeps = 0

        raw_gap = spec.get("beep_gap_s")
        if raw_gap is None:
            raw_gap = spec.get("interval_s")
        if raw_gap is None and defaults_enabled:
            raw_gap = self.default_cues.get("beep_gap_s", self.default_cues.get("interval_s", 0.5))
        if raw_gap is None:
            raw_gap = 0.5
        try:
            gap = float(raw_gap)
            if not math.isfinite(gap) or gap <= 0.0:
                gap = 0.5
        except (TypeError, ValueError):
            gap = 0.5

        try:
            random_s = float(spec.get("random_s", 0.0))
            if not math.isfinite(random_s):
                random_s = 0.0
        except (TypeError, ValueError):
            random_s = 0.0

        gap = max(0.05, gap)
        if n_beeps >= 2 and random_s > 0.2:
            # Safety clamp ONLY if the total beep train would overflow random_s (legacy protocols).
            n_gaps = n_beeps - 1
            if n_gaps * gap > (random_s - 0.15):
                max_gap = max(0.12, (random_s - 0.15) / n_gaps)
                gap = min(gap, max_gap)

        raw_vc = spec.get("voice_cue")
        if raw_vc is None and defaults_enabled:
            raw_vc = self.default_cues.get("voice_cue", "")
        vc_str = str(raw_vc or "").strip()
        if vc_str.lower() in ("auto", "direction"):
            voice_text = VoiceCueEngine.direction_cue_for_trial(spec)
        elif vc_str.lower() in ("", "none", "off"):
            voice_text = ""
        else:
            voice_text = vc_str

        return n_beeps, gap, random_s, voice_text

    def _record_onset(self, trial_idx: int, t_state: float, sg_t: float) -> None:
        """Compute honest perturbation-onset timing and backfill active trial cue events."""
        if self._onset_recorded_for_trial == trial_idx or self._active_trial != trial_idx:
            return
        self._onset_recorded_for_trial = trial_idx
        onset_sg_t = round(float(sg_t) - float(t_state), 6)
        entry_t = self._entry_sg_t
        gate_delay_s = round(onset_sg_t - (entry_t + self._random_s), 6) if entry_t is not None else None

        ref_cue_t = self._last_beep_sg_t
        if ref_cue_t is None and self._beep1_sg_t is not None:
            if self._n_beeps >= 2 and self._double_wav_issued:
                ref_cue_t = round(self._beep1_sg_t + (self._n_beeps - 1) * self._beep_gap_s, 6)
            else:
                ref_cue_t = self._beep1_sg_t
        foreperiod_actual_s = round(onset_sg_t - ref_cue_t, 6) if ref_cue_t is not None else None
        gate_delayed = bool(gate_delay_s is not None and gate_delay_s > 0.05)

        for ev in self._active_trial_events:
            ev["onset_sg_t"] = onset_sg_t
            ev["foreperiod_actual_s"] = foreperiod_actual_s
            ev["gate_delay_s"] = gate_delay_s
            ev["gate_delayed"] = gate_delayed

        self.trial_timing.append({
            "trial": int(trial_idx),
            "entry_sg_t": entry_t,
            "onset_sg_t": onset_sg_t,
            "random_s": round(self._random_s, 6),
            "n_beeps": int(self._n_beeps),
            "beep_gap_s": round(self._beep_gap_s, 6),
            "beep1_sg_t_cmd": self._beep1_sg_t,
            "beep2_sg_t": self._beep2_sg_t,
            "last_beep_sg_t": ref_cue_t,
            "foreperiod_actual_s": foreperiod_actual_s,
            "gate_delay_s": gate_delay_s,
            "gate_delayed": gate_delayed,
        })

    def on_state(
        self,
        state: int,
        trial_idx: int,
        t_state: float,
        sg_t: float,
        trial_spec: dict[str, Any] | None,
        *,
        entry_sg_t: float | None = None,
    ) -> list[dict[str, Any]]:
        """Poll scheduler with latest Speedgoat state; fire any due cues and return newly fired events."""
        st = int(state)
        tr = int(trial_idx)
        t_st = float(t_state)
        t_sg = float(sg_t)

        if st == S_MOVETGT:
            self._in_homed = False
            self._record_onset(tr, t_st, t_sg)
            return []

        if st != S_HOMED:
            self._in_homed = False
            return []

        if not self._in_homed or self._active_trial != tr:
            self._in_homed = True
            self._active_trial = tr
            self._n_beeps, self._beep_gap_s, self._random_s, self._voice_text = self._resolve_trial_cue_cfg(trial_spec)
            self._beep1_fired = False
            self._beep2_fired = False
            self._beeps_fired_count = 0
            self._voice_fired = False
            self._double_wav_issued = False
            self._beep1_t_state = t_st
            self._beep1_sg_t = None
            self._beep2_sg_t = None
            self._last_beep_sg_t = None
            self._entry_sg_t = round(float(entry_sg_t) if entry_sg_t is not None else (t_sg - t_st), 6)
            self._onset_recorded_for_trial = None
            self._active_trial_events = []
            # Drop any stale post-trial grade feedback queued from the previous trial
            self._audio_queue.flush_droppable()

        if not self.enabled:
            return []

        fired: list[dict[str, Any]] = []

        if not self._voice_fired and self._voice_text:
            self._voice_fired = True
            if self.voice_engine is not None:
                self.voice_engine.speak(self._voice_text, blocking=False, priority=0, droppable=False)
            ev = {
                "trial": tr,
                "kind": "voice_cue",
                "sg_t": round(t_sg, 6),
                "sg_t_cmd": round(t_sg, 6),
                "entry_sg_t": self._entry_sg_t,
                "onset_sg_t": None,
                "foreperiod_actual_s": None,
                "gate_delay_s": None,
                "host_t": round(float(time.monotonic()), 6),
                "t_state": round(t_st, 6),
                "label": self._voice_text,
            }
            self.events.append(ev)
            self._active_trial_events.append(ev)
            fired.append(ev)

        if not self._beep1_fired and self._n_beeps >= 1:
            self._beep1_fired = True
            self._beeps_fired_count = 1
            self._beep1_t_state = t_st
            self._beep1_sg_t = round(t_sg, 6)
            self._last_beep_sg_t = self._beep1_sg_t
            if self._n_beeps >= 2:
                self._double_wav_issued = self._emit_multi_beep(self._n_beeps, self._beep_gap_s)
            else:
                self._emit_single_beep(self.BEEP1_FREQ_HZ, self.BEEP1_DURATION_MS)
            ev = {
                "trial": tr,
                "kind": "beep_1",
                "sg_t": round(t_sg, 6),
                "sg_t_cmd": round(t_sg, 6),
                "entry_sg_t": self._entry_sg_t,
                "onset_sg_t": None,
                "foreperiod_actual_s": None,
                "gate_delay_s": None,
                "host_t": round(float(time.monotonic()), 6),
                "t_state": round(t_st, 6),
                "label": f"{int(self.BEEP1_FREQ_HZ)} Hz",
            }
            if self._double_wav_issued:
                ev["combined_wav"] = True
                ev["beep_gap_s"] = round(self._beep_gap_s, 6)
                ev["n_beeps"] = int(self._n_beeps)
            self.events.append(ev)
            self._active_trial_events.append(ev)
            fired.append(ev)

        while self._beep1_fired and self._beeps_fired_count < self._n_beeps:
            next_k = self._beeps_fired_count + 1  # 2, 3, 4
            due_offset = (next_k - 1) * self._beep_gap_s
            if (t_st - self._beep1_t_state) < (due_offset - 1e-9):
                break
            self._beeps_fired_count = next_k
            is_final = (next_k == self._n_beeps)
            freq_k = self.BEEP2_FREQ_HZ if is_final else self.BEEP1_FREQ_HZ
            dur_k = self.BEEP2_DURATION_MS if is_final else self.BEEP1_DURATION_MS
            if not self._double_wav_issued:
                self._emit_single_beep(freq_k, dur_k)
                beep_k_sg_t = round(t_sg, 6)
                beep_k_cmd_t = round(t_sg, 6)
            else:
                beep_k_sg_t = round((self._beep1_sg_t or t_sg) + due_offset, 6)
                beep_k_cmd_t = self._beep1_sg_t
            if next_k == 2:
                self._beep2_fired = True
                self._beep2_sg_t = beep_k_sg_t
            self._last_beep_sg_t = beep_k_sg_t
            ev = {
                "trial": tr,
                "kind": f"beep_{next_k}",
                "sg_t": beep_k_sg_t,
                "sg_t_cmd": beep_k_cmd_t,
                "entry_sg_t": self._entry_sg_t,
                "onset_sg_t": None,
                "foreperiod_actual_s": None,
                "gate_delay_s": None,
                "host_t": round(float(time.monotonic()), 6),
                "t_state": round(t_st, 6),
                "label": f"{int(freq_k)} Hz",
            }
            if self._double_wav_issued:
                ev["combined_wav"] = True
            self.events.append(ev)
            self._active_trial_events.append(ev)
            fired.append(ev)

        return fired

    def speak_grade_feedback(
        self,
        trial_idx: int,
        sg_t: float,
        label: str,
        *,
        t_state: float = 0.0,
        max_age_s: float = 1.2,
    ) -> dict[str, Any]:
        """Queue droppable low-priority post-trial spoken feedback and log the grade event."""
        if self.enabled and self.voice_engine is not None and label:
            self.voice_engine.speak(label, blocking=False, priority=1, droppable=True, max_age_s=max_age_s)
        return self.record_grade_event(trial_idx, sg_t, label, t_state=t_state)

    def record_grade_event(
        self,
        trial_idx: int,
        sg_t: float,
        label: str,
        *,
        t_state: float = 0.0,
    ) -> dict[str, Any]:
        """Record a post-trial grade announcement event into `self.events`."""
        ev = {
            "trial": int(trial_idx),
            "kind": "grade",
            "sg_t": round(float(sg_t), 6),
            "sg_t_cmd": round(float(sg_t), 6),
            "host_t": round(float(time.monotonic()), 6),
            "t_state": round(float(t_state), 6),
            "label": str(label),
        }
        self.events.append(ev)
        return ev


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
