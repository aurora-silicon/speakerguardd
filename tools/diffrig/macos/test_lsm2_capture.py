#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Exercise the offline LSM2 capture path with a synthetic host and binary logs."""
import gzip
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import capture_lsm2atsp_laws as laws
import capture


class Lsm2Capture(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        for obj in (laws, capture):
            self.enterContext(patch.object(obj, "SIG", self.root))
        self.enterContext(patch.object(capture, "propstrip_props",
                                       lambda unit: ([f"1={capture.AID[unit]}"], [])))
        self.host = self.enterContext(patch.object(capture, "run_host", side_effect=self.render))
        self.case = dict(name="lsm2-law-step", unit="lsm2", q=128, runtime=False,
                         gen=lambda n: np.ones((256, n), dtype=np.float32))
        self.thermal_width = None
        self.frame_count = 2
        self.thermal_lengths = [4, 4]

    def render(self, args, env, cwd):
        d = Path(cwd)
        n = int(args[args.index("--ch") + 1])
        meta = dict(unit="lsm2", channels=n, frames=256, quantum=128, sr=48000, latency_s=0)
        (d / "run.meta.json").write_text(json.dumps(meta))
        (d / "run.state.csv").write_text(
            "frame,s0.e0.p1073741824:ModeledAmplifierPower,"
            "s0.e0.p1073741826:AmplifierInputPowerPerSpeaker,s0.e0.p1073741825:LoudspeakerHealthBitField\n"
            "128,0,0,0\n256,0,0,0\n")
        np.tile(np.arange(1, n + 1, dtype="<f4"), (256, 1)).tofile(d / "run.out.f32")
        if "RIGPREF_LSMv2EnableLogging" in env:
            # Every axis, lane and controller frame has a distinct marker.
            frame = [n]
            for base in range(0, 100 * self.frame_count, 100):
                frame.append(128)
                for axis in (10, 20, 30, 40):
                    frame.extend(base + axis + ch for ch in range(n))
                frame.extend([1, 2, 3, 4, base + 50])
                frame.extend(base + 60 + ch for ch in range(n))
            np.asarray(frame, "<f4").tofile(d / "logs/test_ControllerFrameLog.bin")
            if self.thermal_lengths is None:
                return 0, "", "", 1
            width = self.thermal_width or n
            thermal = [width]
            for i, frames in enumerate(self.thermal_lengths):
                thermal.append(frames)
                for ch in range(width):
                    thermal.extend([0, ch, 10, 20 + ch, 30 + 100 * i + ch])
            np.asarray(thermal, "<f4").tofile(d / "logs/test_ControllerThermalLog.bin")
        return 0, "", "", 1

    def test_default_and_explicit_width(self):
        for case, n in ((self.case, 2), (dict(self.case, ch=4), 4)):
            with self.subTest(n=n):
                d = Path(laws.run_case(case, self.root))
                args = self.host.call_args.args[0]
                self.assertEqual(args[args.index("--ch") + 1], str(n))
                with gzip.open(d / "trace.jsonl.gz", "rt") as f:
                    rows = [json.loads(line) for line in f]
                self.assertEqual(len(rows), 2)
                with np.load(d / "lsm2.npz") as logs:
                    self.assertEqual(logs["thermal"].shape, (2, 5 * n))
                    self.assertEqual(logs["frame"].shape, (2, 5 * n + 5))
                for base, row in zip((0, 100), rows):
                    self.assertEqual(row["global"]["power_hard_limit_w"], [1, 2, 3, 4])
                    self.assertEqual(row["global"]["power_gain"], base + 50)
                    self.assertEqual(len(row["channels"]), n)
                    for ch, s in enumerate(row["channels"]):
                        v = base + ch
                        self.assertEqual(s["axis_gain"], [v + 10, v + 20, v + 30, base + 50, v + 60])
                        self.assertEqual(s["velocity_limit_m_s"], v + 40)
                        self.assertEqual(s["coil_temp_c"], 20 + ch)
                        self.assertEqual(s["magnet_temp_c"], 10 + ch)
                        self.assertEqual(s["control_temp_c"], v + 30)
                        self.assertEqual(s["audio_gain"], ch + 1)
                laws.run_case(case, self.root)
        self.assertEqual(self.host.call_count, 2)

    def test_use_only_completed_controller_frames_at_onset(self):
        # The host can report twice before one controller record completes.
        # A future temperature decision would make the onset look early.
        case = dict(self.case, ch=4, signal="step")
        meta = dict(channels=4, quantum=64, latency_s=0, sr=48000, frames=256)
        np.ones((256, 4), dtype="<f4").tofile(self.root / "step.4ch.f32")
        (self.root / "logs").mkdir()
        self.render(["--ch", "4"], {"RIGPREF_LSMv2EnableLogging": "1"}, self.root)
        state = self.root / "run.state.csv"
        header = state.read_text().splitlines()[0]
        state.write_text(header + "\n64,0,0,0\n128,0,0,0\n192,0,0,0\n256,0,0,0\n")
        capture.write_trace(self.root, case, meta)
        rows = [json.loads(line) for line in (self.root / "trace.jsonl").read_text().splitlines()]
        lane = [row["channels"][3] for row in rows]
        self.assertEqual([s.get("control_temp_c") for s in lane], [None, 33, 33, 133])
        self.assertNotIn("axis_gain", lane[0])
        self.assertEqual([s["axis_gain"][4] for s in lane[1:]], [63, 63, 163])

    def test_propstrip_follows_strip_without_logs(self):
        d = Path(laws.run_case(dict(self.case, aid=123, ch=4, logs=False), self.root))
        args = self.host.call_args.args[0]
        self.assertIn("/AID123/", args[args.index("--strip") + 1])
        self.assertEqual(args[args.index("--prop") + 1], "1=123")
        with gzip.open(d / "trace.jsonl.gz", "rt") as f:
            self.assertEqual(json.loads(next(f))["channels"], [{"audio_gain": i} for i in range(1, 5)])

    def test_substep_sizes_match_controller_geometry(self):
        for rate, frames in ((32000, 24), (44100, 32), (48000, 32),
                             (88200, 64), (96000, 64), (176400, 64), (192000, 64)):
            with self.subTest(rate=rate):
                self.assertEqual(capture.thermal_substep_frames(rate), frames)

    def test_thermal_substeps_follow_the_sample_rate(self):
        case = dict(self.case, ch=4, signal="step")
        np.ones((256, 4), dtype="<f4").tofile(self.root / "step.4ch.f32")
        (self.root / "logs").mkdir()
        meta = dict(channels=4, quantum=128, latency_s=0, sr=96000, frames=256)
        self.thermal_lengths = [2, 2]
        self.render(["--ch", "4"], {"RIGPREF_LSMv2EnableLogging": "1"}, self.root)
        capture.write_trace(self.root, case, meta, require_full_controller=True)
        with self.assertRaisesRegex(ValueError, "mismatched LSM2"):
            capture.write_trace(self.root, case, dict(meta, sr=48000), require_full_controller=True)

    def test_refuse_mismatched_controller_records(self):
        for width, lengths in ((3, [4, 4]), (None, [3, 5]), (None, [4]), (None, [128, 128])):
            with self.subTest(width=width, lengths=lengths):
                self.thermal_width, self.thermal_lengths = width, lengths
                with self.assertRaises(ValueError):
                    laws.run_case(self.case, self.root)
                self.assertFalse((self.root / self.case["name"] / "trace.jsonl").exists())

    def test_missing_thermal_log_is_only_allowed_for_partial_captures(self):
        self.thermal_lengths = None
        with self.assertRaisesRegex(ValueError, "missing LSM2 thermal"):
            laws.run_case(self.case, self.root)
        laws.run_case(dict(self.case, logmask="2"), self.root)

    def test_paired_controller_logs_must_cover_the_render(self):
        # A shared truncation would carry the first decision through the step.
        for count in (1, 3):
            with self.subTest(records=count):
                self.frame_count = count
                self.thermal_lengths = [4] * count
                with self.assertRaisesRegex(ValueError, "controller coverage"):
                    laws.run_case(dict(self.case, ch=4), self.root, force=True)
                self.assertFalse((self.root / self.case["name"] / "trace.jsonl").exists())

    def test_invalid_width_preserves_previous_capture(self):
        d = Path(laws.run_case(self.case, self.root))
        for width in (0, -1, 2.5, True, 9):
            with self.subTest(width=width), self.assertRaises(ValueError):
                laws.run_case(dict(self.case, ch=width), self.root)
        self.assertTrue((d / "trace.jsonl.gz").is_file())
        with self.assertRaises(ValueError):
            laws.run_case(dict(self.case, ch=4, gen=lambda n: np.ones((8, 2))), self.root)
        self.assertEqual(self.host.call_count, 1)

    def test_retrace_preserves_trace_on_invalid_input(self):
        case = dict(self.case, ch=4, signal="test")
        meta = dict(channels=4, quantum=128, latency_s=0, sr=48000, frames=256)
        np.ones((256, 4), dtype="<f4").tofile(self.root / "test.4ch.f32")
        logs = self.root / "logs"
        logs.mkdir()
        self.render(["--ch", "4"], {"RIGPREF_LSMv2EnableLogging": "1"}, self.root)
        trace = self.root / "trace.jsonl"
        trace.write_text("original")
        with self.assertRaisesRegex(ValueError, "channel count"):
            capture.write_trace(self.root, case, dict(meta, channels=2))
        marker = logs / "test_OVERWRITE.txt"
        marker.touch()
        with self.assertRaisesRegex(ValueError, "overwritten"):
            capture.write_trace(self.root, case, meta)
        marker.unlink()
        np.ones((255, 4), dtype="<f4").tofile(self.root / "run.out.f32")
        with self.assertRaisesRegex(ValueError, "audio length"):
            capture.write_trace(self.root, case, meta)
        self.assertEqual(trace.read_text(), "original")


if __name__ == "__main__":
    unittest.main()
