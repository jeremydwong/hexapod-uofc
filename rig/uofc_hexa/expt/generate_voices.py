"""Pre-render Gemini Kore voice cue WAV clips for zero-stutter offline experiment playback.

Uses only the Python standard library (`urllib.request`, `wave`, `json`, `base64`) to call the
Gemini TTS API (`gemini-2.5-flash-preview-tts`, voiceName="Kore") with `GEMINI_API_KEY` and
save 16-bit mono PCM `.wav` clips into `<User Documents>/hexapod-audio/<voice>/<slug>.wav`
(and optionally ship them directly over SSH/SCP to the hexapod PC).

Run:
    uv run hexapod-generate-voices --list
    uv run hexapod-generate-voices --dry-run
    GEMINI_API_KEY=... uv run hexapod-generate-voices
    GEMINI_API_KEY=... uv run hexapod-generate-voices --deploy-ssh isnl@100.96.186.105
    GEMINI_API_KEY=... uv run hexapod-generate-voices --protocol experiments/my_protocol.json
"""
from __future__ import annotations

import argparse
import base64
import io
import json
import os
from pathlib import Path
import re
import subprocess
import sys
from typing import Any
import urllib.error
import urllib.request
import wave

from uofc_hexa.expt import audio

DEFAULT_MODEL = "gemini-2.5-flash-preview-tts"
DEFAULT_VOICE = "Kore"
DEFAULT_STYLE_PROMPT = "Say clearly and concisely in a calm, neutral laboratory instruction tone"
API_BASE_URL = "https://generativelanguage.googleapis.com/v1beta/models"


def parse_pcm_sample_rate(mime_type: str | None, default: int = 24000) -> int:
    """Extract sample rate from a MIME string like 'audio/L16;codec=pcm;rate=24000'."""
    if not mime_type:
        return int(default)
    m = re.search(r"rate\s*=\s*(\d+)", str(mime_type), flags=re.IGNORECASE)
    if m:
        rate = int(m.group(1))
        if 8000 <= rate <= 192000:
            return rate
    return int(default)


def trim_leading_silence_pcm16(
    pcm_bytes: bytes,
    sample_rate: int = 24000,
    *,
    threshold: int = 250,
    keep_pad_ms: int = 8,
) -> bytes:
    """Trim leading near-silence from 16-bit mono PCM bytes so speech starts crisply (< 10 ms)."""
    n_samples = len(pcm_bytes) // 2
    if n_samples < 4:
        return pcm_bytes
    import array
    samples = array.array("h")
    samples.frombytes(pcm_bytes[: n_samples * 2])
    if sys.byteorder == "big":
        samples.byteswap()
    first = 0
    thr = max(1, int(threshold))
    for i, val in enumerate(samples):
        if abs(val) >= thr:
            first = i
            break
    else:
        return pcm_bytes
    pad = int(round(sample_rate * max(0, int(keep_pad_ms)) / 1000.0))
    start = max(0, first - pad)
    if start <= 0:
        return pcm_bytes
    return pcm_bytes[start * 2 :]


def pcm_to_wav_bytes(
    pcm_bytes: bytes,
    sample_rate: int = 24000,
    channels: int = 1,
    sampwidth: int = 2,
    *,
    trim_silence: bool = True,
) -> bytes:
    """Wrap raw little-endian PCM frames in a standard RIFF WAV header (no-op if already RIFF)."""
    if pcm_bytes[:4] == b"RIFF" and pcm_bytes[8:12] == b"WAVE":
        return pcm_bytes
    frames = pcm_bytes
    if trim_silence and channels == 1 and sampwidth == 2:
        frames = trim_leading_silence_pcm16(frames, sample_rate=sample_rate)
    buf = io.BytesIO()
    with wave.open(buf, "wb") as wf:
        wf.setnchannels(int(channels))
        wf.setsampwidth(int(sampwidth))
        wf.setframerate(int(sample_rate))
        wf.writeframes(frames)
    return buf.getvalue()


def extract_protocol_custom_cues(protocol_path: str | Path) -> dict[str, str]:
    """Read a protocol JSON file and collect any custom `voice_cue` strings as `{slug: text}`."""
    p = Path(protocol_path)
    spec = json.loads(p.read_text(encoding="utf-8"))
    found: dict[str, str] = {}

    def _add(raw_val: Any) -> None:
        text = str(raw_val or "").strip()
        if not text or text.lower() in ("auto", "none", "off"):
            return
        slug = audio.phrase_slug(text)
        if slug and slug not in found:
            found[slug] = text

    if isinstance(spec, dict):
        cues = spec.get("cues")
        if isinstance(cues, dict):
            _add(cues.get("voice_cue"))
        for tr in spec.get("trials") or ():
            if isinstance(tr, dict):
                _add(tr.get("voice_cue"))
        builder = spec.get("builder")
        if isinstance(builder, dict):
            for blk in builder.get("blocks") or ():
                if isinstance(blk, dict):
                    _add(blk.get("voice_cue"))
    return found


def collect_phrases(
    protocol_paths: list[str | Path] | None = None,
    *,
    only: list[str] | None = None,
) -> dict[str, str]:
    """Return ordered `{slug: spoken_text}` mapping standard phrases + any protocol custom cues."""
    phrases: dict[str, str] = dict(audio.STANDARD_VOICE_PHRASES)
    for proto in protocol_paths or ():
        for slug, text in extract_protocol_custom_cues(proto).items():
            phrases.setdefault(slug, text)
    if only:
        wanted = {audio.phrase_slug(s) for s in only if audio.phrase_slug(s)}
        phrases = {k: v for k, v in phrases.items() if k in wanted}
    return phrases


def build_tts_request_body(
    text: str,
    *,
    voice_name: str = DEFAULT_VOICE,
    style_prompt: str = DEFAULT_STYLE_PROMPT,
) -> dict[str, Any]:
    """Build the Gemini `generateContent` JSON request body for TTS audio synthesis."""
    prompt = f"{style_prompt.strip()}: {text.strip()}" if style_prompt and style_prompt.strip() else text.strip()
    return {
        "contents": [
            {
                "parts": [
                    {"text": prompt},
                ]
            }
        ],
        "generationConfig": {
            "responseModalities": ["AUDIO"],
            "speechConfig": {
                "voiceConfig": {
                    "prebuiltVoiceConfig": {
                        "voiceName": str(voice_name),
                    }
                }
            },
        },
    }


def decode_tts_response(payload: dict[str, Any]) -> bytes:
    """Extract and decode WAV bytes from a Gemini TTS JSON response payload."""
    candidates = payload.get("candidates") or []
    if not candidates:
        raise ValueError("Gemini TTS response contained no candidates")
    parts = ((candidates[0].get("content") or {}).get("parts")) or []
    for part in parts:
        inline = part.get("inlineData") or part.get("inline_data")
        if isinstance(inline, dict) and inline.get("data"):
            raw = base64.b64decode(inline["data"])
            mime = inline.get("mimeType") or inline.get("mime_type") or ""
            rate = parse_pcm_sample_rate(mime, default=24000)
            return pcm_to_wav_bytes(raw, sample_rate=rate, channels=1, sampwidth=2)
    raise ValueError("Gemini TTS response contained no audio inlineData")


def synthesize_gemini_tts(
    text: str,
    *,
    api_key: str,
    voice_name: str = DEFAULT_VOICE,
    model: str = DEFAULT_MODEL,
    style_prompt: str = DEFAULT_STYLE_PROMPT,
    timeout_s: float = 30.0,
) -> bytes:
    """Call the Gemini TTS REST endpoint via stdlib `urllib.request` and return WAV bytes."""
    url = f"{API_BASE_URL}/{model}:generateContent"
    body = build_tts_request_body(text, voice_name=voice_name, style_prompt=style_prompt)
    req = urllib.request.Request(
        url,
        data=json.dumps(body).encode("utf-8"),
        headers={
            "Content-Type": "application/json",
            "x-goog-api-key": api_key,
        },
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=float(timeout_s)) as resp:
            resp_json = json.loads(resp.read().decode("utf-8"))
    except urllib.error.HTTPError as exc:
        detail = ""
        try:
            detail = exc.read().decode("utf-8", errors="replace")[:400]
        except Exception:
            pass
        raise RuntimeError(f"Gemini TTS HTTP {exc.code} for {text!r}: {detail}") from exc
    return decode_tts_response(resp_json)


def generate_voice_pack(
    *,
    voice_name: str = DEFAULT_VOICE,
    model: str = DEFAULT_MODEL,
    out_dir: Path | str | None = None,
    protocol_paths: list[str | Path] | None = None,
    only: list[str] | None = None,
    api_key: str | None = None,
    dry_run: bool = False,
    force: bool = False,
    style_prompt: str = DEFAULT_STYLE_PROMPT,
) -> list[dict[str, Any]]:
    """Generate (or plan, if `dry_run=True`) a directory of pre-rendered voice WAV clips."""
    voice_slug = str(voice_name or DEFAULT_VOICE).strip().lower()
    target_dir = Path(out_dir) if out_dir is not None else (audio.default_voices_dir(create=False) / voice_slug)
    phrases = collect_phrases(protocol_paths, only=only)

    if not dry_run:
        key = (api_key or os.environ.get("GEMINI_API_KEY") or "").strip()
        if not key:
            raise RuntimeError(
                "GEMINI_API_KEY environment variable is required (or pass --dry-run / --list)."
            )
        target_dir.mkdir(parents=True, exist_ok=True)
    else:
        key = ""

    results: list[dict[str, Any]] = []
    for slug, text in phrases.items():
        wav_path = target_dir / f"{slug}.wav"
        exists = wav_path.is_file() and wav_path.stat().st_size > 44
        if exists and not force:
            results.append({
                "slug": slug,
                "text": text,
                "path": str(wav_path),
                "status": "skipped_exists",
            })
            continue
        if dry_run:
            results.append({
                "slug": slug,
                "text": text,
                "path": str(wav_path),
                "status": "would_generate",
                "voice": voice_name,
                "model": model,
            })
            continue
        wav_bytes = synthesize_gemini_tts(
            text,
            api_key=key,
            voice_name=voice_name,
            model=model,
            style_prompt=style_prompt,
        )
        tmp_path = wav_path.with_suffix(".tmp.wav")
        tmp_path.write_bytes(wav_bytes)
        os.replace(tmp_path, wav_path)
        results.append({
            "slug": slug,
            "text": text,
            "path": str(wav_path),
            "status": "generated",
            "bytes": len(wav_bytes),
        })
    return results


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="hexapod-generate-voices",
        description="Pre-render Gemini Kore voice cue WAV clips for offline zero-stutter playback.",
    )
    parser.add_argument("--voice", default=DEFAULT_VOICE, help=f"Gemini voice name (default: {DEFAULT_VOICE})")
    parser.add_argument("--model", default=DEFAULT_MODEL, help=f"Gemini TTS model (default: {DEFAULT_MODEL})")
    parser.add_argument(
        "--out-dir",
        default=None,
        help="Output folder for .wav files (default: <User Documents>/hexapod-audio/<voice>)",
    )
    parser.add_argument(
        "--deploy-ssh",
        default="",
        help="Optional SSH target (e.g. isnl@100.96.186.105) to copy generated .wav clips to over SSH/SCP",
    )
    parser.add_argument(
        "--remote-dir",
        default="",
        help="Remote destination folder on --deploy-ssh (default: C:/Users/<user>/Documents/hexapod-audio/<voice>)",
    )
    parser.add_argument(
        "--protocol",
        action="append",
        default=[],
        help="Optional protocol JSON path(s) to include any custom `voice_cue` phrases (repeatable)",
    )
    parser.add_argument(
        "--only",
        default="",
        help="Comma-separated list of phrase slugs to process (default: all)",
    )
    parser.add_argument("--force", action="store_true", help="Overwrite existing .wav clips")
    parser.add_argument("--list", action="store_true", help="List phrases and target WAV status without network")
    parser.add_argument("--dry-run", action="store_true", help="Show planned generation actions without network")
    parser.add_argument("--style", default=DEFAULT_STYLE_PROMPT, help="Optional Gemini TTS style instruction")
    return parser


def deploy_voice_pack_ssh(
    local_dir: Path,
    ssh_target: str,
    *,
    voice_slug: str = "kore",
    remote_dir: str = "",
) -> list[Path]:
    """Create `<Documents>/hexapod-audio/<voice>` on `ssh_target` and copy all `.wav` clips via SCP."""
    wavs = sorted(p for p in Path(local_dir).glob("*.wav") if p.is_file() and p.stat().st_size > 44)
    if not wavs:
        raise RuntimeError(f"No .wav files found in {local_dir} to deploy")
    user = ssh_target.split("@", 1)[0] if "@" in ssh_target else "isnl"
    dest = remote_dir.strip() or f"C:/Users/{user}/Documents/hexapod-audio/{voice_slug}"
    dest_win = dest.replace("/", "\\")
    # Ensure remote directory exists (works on Windows PowerShell SSH targets)
    mkdir_cmd = f'powershell -NoProfile -Command "New-Item -ItemType Directory -Force -Path \'{dest_win}\' | Out-Null"'
    res_mk = subprocess.run(["ssh", ssh_target, mkdir_cmd], check=False, capture_output=True, text=True)
    if res_mk.returncode != 0:
        # POSIX fallback (Linux/macOS SSH target)
        subprocess.run(["ssh", ssh_target, f"mkdir -p '{dest}'"], check=True)
    scp_cmd = ["scp", *[str(w) for w in wavs], f"{ssh_target}:{dest}/"]
    subprocess.run(scp_cmd, check=True)
    return wavs


def main(argv: list[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    only_list = [s.strip() for s in args.only.split(",") if s.strip()] if args.only else None
    voice_slug = str(args.voice or DEFAULT_VOICE).strip().lower()
    target_dir = Path(args.out_dir) if args.out_dir else (audio.default_voices_dir(create=False) / voice_slug)

    if args.list:
        phrases = collect_phrases(args.protocol, only=only_list)
        print(f"Voice pack: {args.voice} ({target_dir})")
        for slug, text in phrases.items():
            wav_path = target_dir / f"{slug}.wav"
            state = "present" if (wav_path.is_file() and wav_path.stat().st_size > 44) else "missing"
            print(f"  {slug:16s}  [{state:7s}]  {text!r} -> {wav_path}")
        print(f"Total: {len(phrases)} phrases")
        return 0

    try:
        items = generate_voice_pack(
            voice_name=args.voice,
            model=args.model,
            out_dir=target_dir,
            protocol_paths=args.protocol,
            only=only_list,
            dry_run=bool(args.dry_run),
            force=bool(args.force),
            style_prompt=args.style,
        )
    except Exception as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1

    for it in items:
        extra = f" ({it['bytes']} B)" if "bytes" in it else ""
        print(f"[{it['status']}] {it['slug']}: {it['text']!r} -> {it['path']}{extra}")

    if args.deploy_ssh and not args.dry_run:
        try:
            sent = deploy_voice_pack_ssh(
                target_dir,
                args.deploy_ssh,
                voice_slug=voice_slug,
                remote_dir=args.remote_dir,
            )
            print(f"Deployed {len(sent)} .wav files to {args.deploy_ssh} ({args.remote_dir or f'Documents/hexapod-audio/{voice_slug}'})")
        except Exception as exc:
            print(f"SSH deploy failed: {exc}", file=sys.stderr)
            return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
