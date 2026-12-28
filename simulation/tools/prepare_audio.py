"""Extract clean, non-clipping seamless engine audio loops and cold-start clip from
the recorded Mk5 GLI audio files in '../Audio from Jan 23/' into simulation/public/audio/*.wav.

Usage:
    python3 tools/prepare_audio.py
"""

from __future__ import annotations

import json
import subprocess
import wave
from pathlib import Path

import numpy as np

SAMPLE_RATE = 32000


def decode_segment(
    src: Path,
    start_s: float,
    duration_s: float,
    highpass_hz: float = 0.0,
    lowpass_hz: float = 0.0,
) -> np.ndarray:
    filters = []
    if highpass_hz > 0:
        filters.append(f"highpass=f={highpass_hz}")
    if lowpass_hz > 0:
        filters.append(f"lowpass=f={lowpass_hz}")

    cmd = [
        "ffmpeg",
        "-v",
        "quiet",
        "-ss",
        f"{start_s:.3f}",
        "-t",
        f"{duration_s:.3f}",
        "-i",
        str(src),
        "-ac",
        "1",
        "-ar",
        str(SAMPLE_RATE),
    ]
    if filters:
        cmd += ["-af", ",".join(filters)]
    cmd += ["-f", "f32le", "-"]

    raw = subprocess.check_output(cmd)
    y = np.frombuffer(raw, dtype=np.float32).copy()
    y -= float(np.mean(y))
    return y


def normalize_rms(y: np.ndarray, target_rms_db: float = -15.0, max_peak_db: float = -4.0) -> np.ndarray:
    """RMS-normalize loops so crossfades match loudness evenly and never digitally clip."""
    rms = float(np.sqrt(np.mean(y * y)))
    if rms < 1e-6:
        return y
    target_rms = 10.0 ** (target_rms_db / 20.0)
    gain = target_rms / rms
    peak_after = float(np.max(np.abs(y))) * gain
    max_peak = 10.0 ** (max_peak_db / 20.0)
    if peak_after > max_peak:
        gain *= max_peak / peak_after
    return np.clip(y * gain, -1.0, 1.0)


def normalize_peak(y: np.ndarray, target_db: float = -4.0) -> np.ndarray:
    peak = float(np.max(np.abs(y)))
    if peak < 1e-6:
        return y
    gain = (10.0 ** (target_db / 20.0)) / peak
    return np.clip(y * gain, -1.0, 1.0)


def make_seamless_loop(y: np.ndarray, xfade_s: float = 0.35) -> np.ndarray:
    """Overlap-crossfade tail into head using equal-power cosine curve for click-free looping."""
    xf = int(round(xfade_s * SAMPLE_RATE))
    if len(y) <= xf * 2:
        return y
    body = y[:-xf].copy()
    tail = y[-xf:]
    theta = np.linspace(0.0, 0.5 * np.pi, xf, dtype=np.float32)
    fade_in = np.sin(theta)
    fade_out = np.cos(theta)
    body[:xf] = body[:xf] * fade_in + tail * fade_out
    return body


def apply_oneshot_fades(y: np.ndarray, fade_in_s: float = 0.02, fade_out_s: float = 0.28) -> np.ndarray:
    out = y.copy()
    fi = min(len(out) // 4, int(round(fade_in_s * SAMPLE_RATE)))
    fo = min(len(out) // 4, int(round(fade_out_s * SAMPLE_RATE)))
    if fi > 1:
        out[:fi] *= np.linspace(0.0, 1.0, fi, dtype=np.float32)
    if fo > 1:
        out[-fo:] *= np.linspace(1.0, 0.0, fo, dtype=np.float32)
    return out


def write_wav(path: Path, y: np.ndarray) -> float:
    pcm = (np.clip(y, -1.0, 1.0) * 32767.0).astype("<i2")
    with wave.open(str(path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(SAMPLE_RATE)
        wf.writeframes(pcm.tobytes())
    return len(y) / float(SAMPLE_RATE)


def main() -> None:
    sim_dir = Path(__file__).resolve().parent.parent
    audio_src_dir = sim_dir.parent / "Audio from Jan 23"
    out_dir = sim_dir / "public" / "audio"
    out_dir.mkdir(parents=True, exist_ok=True)

    cold_start = audio_src_dir / "cold start.flac"
    clean_rev_src = audio_src_dir / "Voice 006.m4a"

    for p in (cold_start, clean_rev_src):
        if not p.exists():
            raise FileNotFoundError(f"Missing audio source: {p}")

    # 1. Cold start crank + bark (13.8s .. 17.0s)
    y_start = decode_segment(cold_start, 13.8, 3.2, highpass_hz=30.0, lowpass_hz=4500.0)
    y_start = normalize_peak(apply_oneshot_fades(y_start, 0.02, 0.28), target_db=-4.0)
    dur_start = write_wav(out_dir / "startup.wav", y_start)

    # 2. Warm steady idle loop (~800 RPM, warmth=1.00, tonality=46.8, cv=0.01)
    y_idle = decode_segment(cold_start, 122.0, 3.0, highpass_hz=30.0, lowpass_hz=2400.0)
    y_idle = normalize_rms(make_seamless_loop(y_idle, 0.35), target_rms_db=-16.0, max_peak_db=-5.0)
    dur_idle = write_wav(out_dir / "idle_loop.wav", y_idle)

    # 3. Clean steady mid-RPM exhaust loop from Voice 006.m4a (165.6s..168.4s, fdom=115.5Hz, warmth=1.00, tonality=52.4)
    y_mid = decode_segment(clean_rev_src, 165.6, 2.8, highpass_hz=35.0, lowpass_hz=2800.0)
    y_mid = normalize_rms(make_seamless_loop(y_mid, 0.35), target_rms_db=-15.0, max_peak_db=-4.0)
    dur_mid = write_wav(out_dir / "mid_loop.wav", y_mid)

    # 4. Clean steady high-RPM exhaust loop from Voice 006.m4a (372.6s..375.2s, fdom=171.0Hz, warmth=0.99, zero clip)
    y_high = decode_segment(clean_rev_src, 372.6, 2.6, highpass_hz=45.0, lowpass_hz=3400.0)
    y_high = normalize_rms(make_seamless_loop(y_high, 0.35), target_rms_db=-15.0, max_peak_db=-4.0)
    dur_high = write_wav(out_dir / "high_loop.wav", y_high)

    manifest = {
        "sourceFolder": "Audio from Jan 23",
        "sampleRate": SAMPLE_RATE,
        "clips": {
            "startup": {"url": "/audio/startup.wav", "durationSec": round(dur_start, 3), "source": cold_start.name},
            "idle": {"url": "/audio/idle_loop.wav", "durationSec": round(dur_idle, 3), "refRpm": 800, "source": cold_start.name},
            "mid": {"url": "/audio/mid_loop.wav", "durationSec": round(dur_mid, 3), "refRpm": 3200, "source": clean_rev_src.name},
            "high": {"url": "/audio/high_loop.wav", "durationSec": round(dur_high, 3), "refRpm": 5100, "source": clean_rev_src.name},
        },
    }

    manifest_path = out_dir / "audio_manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")

    print("=== Prepared Clean Mk5 GLI Real Audio ===")
    for k, c in manifest["clips"].items():
        fp = out_dir / Path(c["url"]).name
        kb = fp.stat().st_size / 1024
        print(f"  {k:8s}: {fp.name:16s} dur={c['durationSec']:.2f}s  size={kb:6.1f} KB  (from {c['source']})")
    print(f"Wrote manifest: {manifest_path}")


if __name__ == "__main__":
    main()
