#!/usr/bin/env python3
"""Writes the short HOME Menu banner sound: a soft two-note rise, standard library only."""

import math
import struct
import sys
import wave

RATE = 32000
NOTES = [(660.0, 0.14), (880.0, 0.32)]
VOLUME = 0.18


def main():
    samples = []
    for freq, seconds in NOTES:
        count = int(RATE * seconds)
        for i in range(count):
            t = i / RATE
            envelope = min(1.0, i / 300.0) * (1.0 - i / count)
            samples.append(int(32767 * VOLUME * envelope * math.sin(2.0 * math.pi * freq * t)))

    with wave.open(sys.argv[1], "wb") as out:
        out.setnchannels(2)
        out.setsampwidth(2)
        out.setframerate(RATE)
        out.writeframes(b"".join(struct.pack("<hh", s, s) for s in samples))


if __name__ == "__main__":
    main()
