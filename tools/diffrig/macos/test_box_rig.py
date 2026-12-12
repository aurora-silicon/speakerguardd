#!/usr/bin/env python3
# Copyright (c) 2026 The Aurora Silicon Contributors
# SPDX-License-Identifier: MIT
"""Exercise both box comparison paths with synthetic, offline renders."""

import contextlib
import importlib.util
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

spec = importlib.util.spec_from_file_location("box_rig", Path(__file__).with_name("box_rig.py"))
rig = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rig)


class SineWindows(unittest.TestCase):
    def compare(self, split, seconds=0.04, quieter="reference", **options):
        # Halve channel 1 for the first 10 ms on just one side.
        def render(cmd, **kwargs):
            if cmd[0] == "reference":
                src, dst = cmd[cmd.index("--in") + 1], cmd[cmd.index("--out") + 1]
            else:
                self.assertEqual(cmd[0], "candidate")
                src, dst = cmd[-2:]
            samples = np.fromfile(src, "<f4").reshape(-1, 2)
            if cmd[0] == quieter:
                samples[:rig.FS // 100, 1] *= 0.5
            samples.tofile(dst)
            return subprocess.CompletedProcess(cmd, 0)

        with tempfile.TemporaryDirectory() as work, patch.object(rig.subprocess, "run", render), \
                contextlib.redirect_stdout(io.StringIO()):
            result = Path(work) / "result.json"
            args = ["box_rig", "--tunings", work, "--aid", "1", "--box", "test", "--ch", "2",
                    "--box-host", "reference", "--v2", "candidate", "--work", work,
                    "--json", str(result), "--frequencies", "1000", "--levels", "0", "--seconds", str(seconds)]
            for key, value in options.items():
                args.extend(["--" + key.replace("_", "-"), str(value)])
            if split:
                args.extend(["--reference-dir", work])
                with patch.object(sys, "argv", args + ["--mac-only"]):
                    self.assertEqual(rig.main(), 0)
                args.append("--v2-only")
            with patch.object(sys, "argv", args), patch.object(rig, "np", None if split else np):
                status = rig.main()
            return status, json.loads(result.read_text())

    def test_sine_onset_exceeds_tolerance_but_steady_levels_match(self):
        for split in (False, True):
            with self.subTest(split=split):
                status, report = self.compare(split)
                sine, pink = report["rows"]
                self.assertEqual(sine["diff_db"], [0, 0])
                self.assertEqual(sine["window_diff_db"][0], 0)
                self.assertAlmostEqual(sine["window_diff_db"][1], 6.0206, places=4)
                self.assertEqual(pink["window_diff_db"], pink["diff_db"])
                self.assertEqual(report["summary"]["over"], 1)
                self.assertEqual(status, 1)

    def test_quieter_onset_is_reported_without_failing_the_excess_check(self):
        for split in (False, True):
            with self.subTest(split=split):
                status, report = self.compare(split, quieter="candidate")
                sine, pink = report["rows"]
                self.assertEqual(sine["diff_db"], [0, 0])
                self.assertEqual(sine["window_diff_db"], [0, 0])
                self.assertAlmostEqual(report["summary"]["min_diff_db"], -6.0206, places=4)
                self.assertEqual(sine["window_min_diff_db"][0], 0)
                self.assertAlmostEqual(sine["window_min_diff_db"][1], -6.0206, places=4)
                self.assertEqual(pink["window_min_diff_db"], pink["diff_db"])
                self.assertEqual(report["summary"]["over"], 0)
                self.assertEqual(status, 0)

    def test_windows_below_floor_are_ignored(self):
        for split in (False, True):
            with self.subTest(split=split):
                status, report = self.compare(split, window_floor_db=-1)
                self.assertEqual(status, 0)
                self.assertEqual(report["rows"][0]["window_diff_db"], [0, 0])
                self.assertEqual(report["rows"][0]["window_min_diff_db"], [0, 0])
                self.assertEqual(report["summary"]["min_diff_db"], 0)

    def test_quieter_onset_below_reference_floor_is_excluded(self):
        for split in (False, True):
            with self.subTest(split=split):
                status, report = self.compare(split, quieter="candidate", window_floor_db=-1)
                self.assertEqual(status, 0)
                self.assertEqual(report["rows"][0]["window_min_diff_db"], [0, 0])
                self.assertEqual(report["summary"]["min_diff_db"], 0)

    def test_short_render_uses_nonzero_steady_difference(self):
        for split in (False, True):
            with self.subTest(split=split):
                status, report = self.compare(split, seconds=0.01, window_ms=50)
                sine = report["rows"][0]
                self.assertAlmostEqual(sine["diff_db"][1], 6.0206, places=4)
                self.assertEqual(sine["window_diff_db"], sine["diff_db"])
                self.assertEqual(sine["window_min_diff_db"], sine["diff_db"])
                self.assertEqual(status, 1)


if __name__ == "__main__":
    unittest.main()
