#!/usr/bin/env python3
"""Synthesizes short 16-bit PCM WAV sound cues for STORMY SEAS (game_2027)."""
from __future__ import annotations

import math
import struct
import wave
from pathlib import Path

SR = 22050


def write_wav(path: Path, samples: list[float]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with wave.open(str(path), "wb") as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(SR)
        frames = bytearray()
        for s in samples:
            v = max(-1.0, min(1.0, s))
            frames += struct.pack("<h", int(v * 32767.0))
        wf.writeframes(bytes(frames))


def tone(freq: float, dur: float, amp: float = 0.45, harmonic: float = 0.2) -> list[float]:
    n = int(SR * dur)
    out = []
    for i in range(n):
        t = i / SR
        env = min(1.0, i / (SR * 0.01)) * min(1.0, (n - i) / (SR * 0.03))
        v = math.sin(2.0 * math.pi * freq * t) + harmonic * math.sin(4.0 * math.pi * freq * t)
        out.append(amp * env * v)
    return out


def main() -> int:
    sfx = Path(__file__).resolve().parent.parent / "assets" / "sfx"
    # Flag raised: bright ascending triad (C5-E5-G5)
    write_wav(sfx / "flag_raised.wav", tone(523.25, 0.11) + tone(659.25, 0.11) + tone(783.99, 0.22))
    # Plank balanced: triumphant major chord arpeggio (C5-E5-G5-C6)
    write_wav(
        sfx / "plank_balanced.wav",
        tone(523.25, 0.09) + tone(659.25, 0.09) + tone(783.99, 0.09) + tone(1046.5, 0.32),
    )
    # Diamond unlocked: shimmering high chime (A5-E6)
    write_wav(sfx / "diamond_unlocked.wav", tone(880.0, 0.14, 0.4, 0.35) + tone(1318.5, 0.28, 0.4, 0.35))
    # Foul: short low double-buzz (190 Hz)
    write_wav(sfx / "foul.wav", tone(190.0, 0.12, 0.45, 0.5) + [0.0] * int(SR * 0.05) + tone(155.0, 0.18, 0.45, 0.5))
    print("Generated WAV cues in", sfx)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
