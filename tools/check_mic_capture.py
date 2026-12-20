#!/usr/bin/env python3
# Copyright (c) 2026 The Aurora Silicon Contributors
# SPDX-License-Identifier: MIT
"""Screen a complete, saved mono s16 microphone take before speaker analysis."""

import argparse
import sys
import wave
from array import array


def scan(blocks, *, little_endian=False):
    frames = positive = negative = peak = 0
    for block in blocks:
        if len(block) % 2:
            raise ValueError("incomplete s16 sample")
        samples = array("h", block)
        # wave.readframes returns native-endian PCM. Raw captures are s16le.
        if little_endian and sys.byteorder != "little":
            samples.byteswap()
        frames += len(samples)
        positive += samples.count(32767)
        negative += samples.count(-32768)
        peak = max(peak, max(samples), -min(samples))
    if not frames:
        raise ValueError("empty recording")
    if not peak:
        raise ValueError("silent recording")
    return frames, peak, positive, negative


def check(path, raw):
    with open(path, "rb") as stream:
        if raw:
            header = stream.peek(12)
            if header[:4] == b"RIFF" and header[8:12] == b"WAVE":
                raise ValueError("WAV header found, omit --raw-s16le")
            return scan(iter(lambda: stream.read(65536), b""), little_endian=True)
        with wave.open(stream, "rb") as wav:
            if wav.getnchannels() != 1 or wav.getsampwidth() != 2:
                raise ValueError("expected mono 16-bit PCM WAV")
            result = scan(iter(lambda: wav.readframes(32768), b""))
            if result[0] != wav.getnframes():
                raise ValueError("truncated WAV recording")
            return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--raw-s16le", action="store_true", help="headerless mono s16le instead of WAV")
    parser.add_argument("take", nargs="+", help="one or more recordings, including any independent reference")
    args = parser.parse_args()
    refused = False
    for path in args.take:
        try:
            frames, peak, positive, negative = check(path, args.raw_s16le)
        except (OSError, EOFError, ValueError, RuntimeError, wave.Error) as err:
            print(f"{path}: refused: {err or 'incomplete WAV header'}", file=sys.stderr)
            refused = True
            continue
        print(
            f"{path}: {frames} frames, peak magnitude {peak}, "
            f"{positive + negative} full-scale samples (+32767: {positive}, -32768: {negative})"
        )
        if positive or negative:
            print(
                f"{path}: refused: recording reached full scale. Repeat with an independent reference "
                "with verified headroom before attributing distortion to the speakers.",
                file=sys.stderr,
            )
            refused = True
    return int(refused)


if __name__ == "__main__":
    sys.exit(main())
