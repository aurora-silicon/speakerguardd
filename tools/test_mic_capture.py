# Copyright (c) 2026 The Aurora Silicon Contributors
# SPDX-License-Identifier: MIT
"""Synthetic recordings only. No playback or capture device is opened."""

import struct
import subprocess
import sys
import tempfile
import unittest
import wave
from pathlib import Path

CHECK = Path(__file__).with_name("check_mic_capture.py")


class MicCapture(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def take(self, samples, name="take.wav", channels=1, width=2):
        path = self.root / name
        with wave.open(str(path), "wb") as wav:
            wav.setparams((channels, width, 48000, 0, "NONE", ""))
            wav.writeframes(struct.pack(f"<{len(samples)}h", *samples))
        return path

    def run_check(self, *args):
        return subprocess.run(
            [sys.executable, "-I", CHECK, *args], check=False, text=True, capture_output=True
        )

    def test_neighbours_are_not_endpoints(self):
        result = self.run_check(self.take([-32767, 32766, 0]))
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("0 full-scale samples", result.stdout)

    def test_each_endpoint_refuses_the_take(self):
        for sample in (32767, -32768):
            with self.subTest(sample=sample):
                result = self.run_check(self.take([0, sample]))
                self.assertEqual(result.returncode, 1)
                self.assertIn("independent reference", result.stderr)

    def test_count_whole_recording_across_blocks(self):
        result = self.run_check(self.take([32767] * 1351 + [0] * 32768 + [-32768] * 1337))
        self.assertEqual(result.returncode, 1)
        self.assertIn("2688 full-scale samples (+32767: 1351, -32768: 1337)", result.stdout)

    def test_clean_reference_does_not_clear_a_bad_take(self):
        result = self.run_check(self.take([32767]), self.take([1], "reference.wav"))
        self.assertEqual(result.returncode, 1)
        self.assertIn("reference.wav", result.stdout)

    def test_raw_s16le(self):
        path = self.root / "take.raw"
        path.write_bytes(b"\x00\x80\xff\x7f")
        result = self.run_check("--raw-s16le", path)
        self.assertEqual(result.returncode, 1)
        self.assertIn("2 full-scale samples", result.stdout)
        path.write_bytes(b"\x01\x00")
        self.assertEqual(self.run_check("--raw-s16le", path).returncode, 0)
        path.write_bytes(b"\x01\x00\x01")
        self.assertIn("incomplete", self.run_check("--raw-s16le", path).stderr)

    def test_empty_silent_or_truncated(self):
        for samples in ([], [0, 0]):
            self.assertIn("refused", self.run_check(self.take(samples)).stderr)
        path = self.take([1, 2])
        path.write_bytes(path.read_bytes()[:-2])
        self.assertIn("truncated", self.run_check(path).stderr)

    def test_missing_or_invalid_file(self):
        path = self.root / "bad.wav"
        for data in (None, b"not a WAV file", b"RIFF"):
            if data is not None:
                path.write_bytes(data)
            result = self.run_check(path)
            self.assertEqual(result.returncode, 1)
            self.assertIn("refused", result.stderr)
            self.assertNotIn("Traceback", result.stderr)

    def test_wrong_format(self):
        self.assertIn("mono", self.run_check(self.take([1, 2], channels=2)).stderr)
        self.assertIn("16-bit", self.run_check(self.take([1, 2], width=4)).stderr)
        self.assertIn("WAV header", self.run_check("--raw-s16le", self.take([1])).stderr)


if __name__ == "__main__":
    unittest.main()
