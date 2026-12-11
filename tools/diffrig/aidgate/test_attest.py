#!/usr/bin/env python3
# Copyright (c) 2026 The Aurora Silicon Contributors
# SPDX-License-Identifier: MIT
"""attest.py verdicts on recorded gate cases (numbers only: no Apple data).

Each case is a worst cell the 25G83 gate measured (gate2 / attest.py, 2026-11-09)
on a tuning v2 then rendered louder or quieter than macOS. All but the lab
boards must be refused until their law is fixed and the gate measures them
within tolerance again.
"""
import os, sys, unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.dont_write_bytecode = True
import attest  # noqa: E402

# (case, segment, lane, louder dB, quieter dB, expected verdict)
CASES = [
    ("AID14 j414s mstk onset", "step_up_125", 0, 4.352, -1.06, "refused"),
    ("AID8 mstk onset", "step_up_125", 0, 4.352, -1.06, "refused"),
    ("AID3 mstk onset", "step_up_125", 0, 4.678, -1.80, "refused"),
    ("AID18 mstk onset", "step_up_125", 2, 4.750, -1.79, "refused"),
    ("AID19 burst", "burst_1000", 1, 21.001, -2.84, "refused"),
    ("AID2/6/12 Tone2", "tone_160_-12", 0, 12.311, -54.45, "refused"),
    ("AID26 Buzz", "step_down_2000", 0, 11.811, -51.79, "refused"),
    ("AID49 Tone2", "tone_4000_0", 1, 3.228, -4.59, "refused"),
    ("AID4 Comp", "burst_1000", 0, 1.685, -44.98, "refused"),
    ("main-band cell quieter only", "tone_16000_0", 2, -0.089, -4.84, "refused"),
    ("just over the louder bound", "pink_-6", 0, 0.251, 0.0, "refused"),
    ("lab AID9", "step_down_2000", 0, 0.120, -0.377, "pass"),
    ("lab AID13", "tone_20_-12", 0, 0.106, -0.247, "pass"),
    ("lab AID35 spid 0", "tone_4000_0", 0, 0.061, -0.251, "pass"),
    ("lab AID44", "tone_16000_0", 0, 0.002, -0.024, "pass"),
]


class Verdicts(unittest.TestCase):
    def test_cases(self):
        for name, seg, lane, louder, quieter, want in CASES:
            # the worst cell among ordinary ones
            rows = [{"seg": "pink_-30", "lane": 0, "louder": 0.01, "quieter": -0.01},
                    {"seg": seg, "lane": lane, "louder": louder, "quieter": quieter}]
            v = attest.verdict(rows)
            self.assertEqual(v["verdict"], want, f"{name}: {v}")
            if want == "refused":
                self.assertIn(seg, v["reason"])

    def test_floor_residue(self):
        # (delta dB, macOS RMS) measurements on a lane whose own peak is 0.5 (about -6 dBFS)
        peak = 0.5
        deep = peak * 10 ** (-64 / 20)      # 64 dB under the lane's peak
        edge = peak * 10 ** (-55 / 20)      # exactly at the edge: still main band
        main = peak * 10 ** (-40 / 20)
        ok = {"seg": "pink_-30", "lane": 0, "louder": 0.01, "quieter": -0.01, "floor_quieter": None,
              "chaotic": None}
        # quieter than macOS deep under the lane's peak: reported, not refused
        v = attest.verdict([ok, attest.cell("tone_16000_0", 2, [(-4.84, deep)], peak)])
        self.assertEqual(v["verdict"], "pass", v)
        self.assertEqual(v["floor_residue_cells"], 1)
        self.assertEqual(v["worst_floor_residue_db"], -4.84)
        self.assertIn("not refused", v["reason"])
        # louder than macOS is refused at any level
        v = attest.verdict([ok, attest.cell("tone_16000_0", 2, [(0.30, deep)], peak)])
        self.assertEqual(v["verdict"], "refused", v)
        # the same quieter delta in the main band is refused
        for lv in (main, edge):
            v = attest.verdict([ok, attest.cell("tone_16000_0", 2, [(-4.84, lv)], peak)])
            self.assertEqual(v["verdict"], "refused", v)
        # a cell with a deep quieter window and a main-band louder window keeps the louder one
        c = attest.cell("burst_1000", 1, [(-3.0, deep), (0.4, main)], peak)
        self.assertEqual((c["louder"], c["quieter"], c["floor_quieter"]), (0.4, 0.4, -3.0))
        self.assertEqual(attest.verdict([ok, c])["verdict"], "refused")

    def test_arithmetic_chaotic_cells(self):
        # (delta dB, macOS RMS) on a lane whose own peak is -26 dBFS; synthetic numbers only
        peak = 0.05
        deep = 10 ** (-70 / 20)            # -70 dBFS, 44 dB under the peak (not floor residue)
        shallow = 10 ** (-50 / 20)         # -50 dBFS: above the -60 dBFS ceiling
        near = 10 ** (-61 / 20)            # under -60 dBFS but only 35 dB under the peak
        ok = {"seg": "pink_-30", "lane": 0, "louder": 0.01, "quieter": -0.01, "floor_quieter": None,
              "chaotic": None}
        # louder by 0.30 dB in a deep cell where macOS itself moves by 0.40 dB: held, passes
        c = attest.cell("tone_20_-12", 0, [(0.30, deep)], peak, 0.40)
        v = attest.verdict([ok, c])
        self.assertEqual(v["verdict"], "pass", v)
        self.assertEqual(v["chaotic_cells"], 1)
        self.assertIn("macOS's own", v["reason"])
        # outside macOS's own spread: refused, louder or quieter
        for db in (0.45, -1.50):
            v = attest.verdict([ok, attest.cell("tone_20_-12", 0, [(db, deep)], peak, 0.40)])
            self.assertEqual(v["verdict"], "refused", (db, v))
        # the ceiling: main-band measurements get at most a 0.25 dB allowance whatever the spread
        for lv in (shallow, near):
            v = attest.verdict([ok, attest.cell("tone_20_-12", 0, [(0.30, lv)], peak, 0.40)])
            self.assertEqual(v["verdict"], "refused", (lv, v))
        # main band: at most the 0.25 dB cap, even where macOS's own spread is larger
        self.assertEqual(attest.MAIN_SPREAD_CAP_DB, 0.25)
        v = attest.verdict([ok, attest.cell("tone_20_-12", 0, [(0.26, shallow)], peak, 2.0)])
        self.assertEqual(v["verdict"], "refused", v)
        v = attest.verdict([ok, attest.cell("tone_20_-12", 0, [(0.24, shallow)], peak, 2.0)])
        self.assertEqual(v["verdict"], "pass", v)
        # no measured spread: ordinary rule
        v = attest.verdict([ok, attest.cell("tone_20_-12", 0, [(0.30, deep)], peak, None)])
        self.assertEqual(v["verdict"], "refused", v)
        # a spread under the tolerance changes nothing
        v = attest.verdict([ok, attest.cell("tone_20_-12", 0, [(0.20, deep)], peak, 0.10)])
        self.assertEqual(v["verdict"], "pass", v)
        self.assertNotIn("chaotic_cells", v)

    def test_chaotic_tone_cell_is_held_to_its_program_tone(self):
        # (delta dB, macOS RMS, (tone dB, macOS tone RMS, v2 RMS)); synthetic numbers only
        peak = 0.5                          # -6 dBFS lane peak
        deep = 10 ** (-67 / 20)             # the cell: -67 dBFS, mostly residue
        tone = 10 ** (-79 / 20)             # its program tone: 73 dB under the peak, resolved
        lost = 10 ** (-140 / 20)            # a tone 134 dB under the peak: residue itself
        ok = {"seg": "pink_-30", "lane": 0, "louder": 0.01, "quieter": -0.01, "floor_quieter": None,
              "chaotic": None}
        # residue 2.3 dB louder, outside a 1.9 dB spread, but the tone matches: passes, reported
        c = attest.cell("tone_4000_0", 0, [(2.30, deep, (0.02, tone, deep * 1.3))], peak, 1.9)
        v = attest.verdict([ok, c])
        self.assertEqual(v["verdict"], "pass", v)
        self.assertEqual(v["tone_cells"], 1)
        self.assertIsNone(c["chaotic"])
        # the tone itself off by more than the ordinary tolerance: refused, louder or quieter
        for t in (0.30, -1.20):
            v = attest.verdict([ok, attest.cell("tone_4000_0", 0, [(0.10, deep, (t, tone, deep))], peak, 1.9)])
            self.assertEqual(v["verdict"], "refused", (t, v))
        # v2's whole level climbs out of the chaotic depth: the whole measurement, ordinary tolerance
        loud = 10 ** (-55 / 20)
        v = attest.verdict([ok, attest.cell("tone_4000_0", 0, [(12.0, deep, (0.0, tone, loud))], peak, 1.9)])
        self.assertEqual(v["verdict"], "refused", v)
        # a tone too deep to resolve keeps the spread rule
        v = attest.verdict([ok, attest.cell("tone_4000_0", 0, [(2.30, deep, (0.0, lost, deep))], peak, 1.9)])
        self.assertEqual(v["verdict"], "refused", v)
        v = attest.verdict([ok, attest.cell("tone_4000_0", 0, [(1.80, deep, (9.0, lost, deep))], peak, 1.9)])
        self.assertEqual(v["verdict"], "pass", v)
        # a main-band cell is unaffected by its tone
        main = 10 ** (-20 / 20)
        v = attest.verdict([ok, attest.cell("tone_4000_0", 0, [(0.30, main, (0.0, main, main))], peak, None)])
        self.assertEqual(v["verdict"], "refused", v)

    def test_tone_part_measures_the_segment_frequency(self):
        import numpy as np
        t = np.arange(24000) / attest.FS
        x = 0.01 * np.sin(2 * np.pi * 4000 * t) + 0.05 * np.sin(2 * np.pi * 60 * t)
        y = 0.0102 * np.sin(2 * np.pi * 4000 * t + 0.3) + 0.08 * np.sin(2 * np.pi * 61 * t)
        db, tx, ry = attest.tone_part(x, y, 4000.0, np)
        self.assertAlmostEqual(db, 20 * np.log10(1.02), places=3)
        self.assertAlmostEqual(tx, 0.01 / np.sqrt(2), places=5)
        self.assertGreater(ry, 0.05)
        self.assertEqual(attest.tone_hz({"name": "tone_31.5_-12", "kind": "steady"}), 31.5)
        self.assertIsNone(attest.tone_hz({"name": "pink_-30", "kind": "steady"}))
        self.assertIsNone(attest.tone_hz({"name": "step_down_2000", "kind": "dynamic"}))

    def test_nothing_measured_is_refused(self):
        self.assertEqual(attest.verdict([])["verdict"], "refused")


class Releases(unittest.TestCase):
    """One block per macOS release; a release is never inherited from another."""

    def test_merge_keeps_other_releases_of_the_same_law(self):
        import json, tempfile
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "parity.json")
            r = lambda b: {"build": b, "reference": f"macOS {b} Audio Units", "rev": "x", "entries": []}
            json.dump(attest.merge(p, "L1", r("25G83")), open(p, "w"))
            doc = attest.merge(p, "L1", r("26A428"))
            self.assertEqual([x["build"] for x in doc["releases"]], ["25G83", "26A428"])
            json.dump(doc, open(p, "w"))
            # re-gating one release replaces only that block
            self.assertEqual([x["build"] for x in attest.merge(p, "L1", r("26A428"))["releases"]], ["25G83", "26A428"])
            # other rendering code: every older block is stale and dropped
            self.assertEqual([x["build"] for x in attest.merge(p, "L2", r("26A428"))["releases"]], ["26A428"])


class Sliders(unittest.TestCase):
    """Every tuning is gated at volume sliders below full scale too (README, "Volume sliders")."""

    # Releases attested without a host for slider references. Each needs a re-run with sliders
    # once a host on that build exists; a new block may not join this list silently.
    FULL_VOLUME_ONLY = {"26A428"}

    def test_lane_worst(self):
        rows = [{"lane": 0, "louder": 0.1, "quieter": -0.2}, {"lane": 0, "louder": -0.1, "quieter": -0.4},
                {"lane": 1, "louder": 0.3, "quieter": 0.1}]
        self.assertEqual(attest.lane_worst(rows), [[0.1, -0.4], [0.3, 0.0]])

    def test_sliders_are_below_full_scale_and_ordered(self):
        self.assertTrue(all(0.0 < s < 1.0 for s in attest.SLIDERS))
        self.assertEqual(list(attest.SLIDERS), sorted(attest.SLIDERS, reverse=True))

    def test_packaged_attestations_carry_every_slider(self):
        import json
        p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "packaging", "session", "parity.json")
        doc = json.load(open(p))
        for r in doc["releases"]:
            if not r.get("sliders"):
                self.assertIn(r["build"], self.FULL_VOLUME_ONLY, f"{r['build']}: no volume-slider verdicts")
                continue
            self.assertEqual(sorted(r["sliders"]), sorted(attest.SLIDERS), r["build"])
            for e in r["entries"]:
                if e.get("reason", "").startswith(("no tuning key", "no macOS reference", "the macOS reference")):
                    continue
                got = {round(v["slider"], 6): v["verdict"] for v in e.get("sliders", [])}
                if e["verdict"] == "pass":
                    self.assertEqual(set(got), {round(s, 6) for s in attest.SLIDERS}, (r["build"], e["aid"]))
                    self.assertTrue(all(v == "pass" for v in got.values()), (r["build"], e["aid"], got))


FAKE_TUNING = """#!/usr/bin/env python3
import json, os, sys
a = sys.argv[1:]
aid = a[a.index("--aid") + 1]
print(json.dumps({"key": "k" + aid, "law": os.environ["FAKE_LAW"], "aid": int(aid),
                  "steps": [{"name": "compiler-gaps", "result": "pass", "detail": ""}]}))
"""
FAKE_RENDER = """#!/usr/bin/env python3
import os, sys
a = sys.argv[1:]
if os.environ.get("FAKE_RENDER_FAILS"):
    sys.exit(3)
mvsc = a[a.index("--mvsc") + 1]
if a[a.index("--mvol") + 1] == "auto":
    print(f"mvol auto: {mvsc} -> {-10.0 * (1 - float(mvsc)):.3f} dB", file=sys.stderr)
    sys.exit(0)
out = a[a.index("--out") + 1]
open(out, "w").write(f"{a[a.index('--aid') + 1]} {mvsc} {os.environ.get('FAKE_SKEW', '')}")
"""


class Relaw(unittest.TestCase):
    """attest.py relaw carries parity.json to new code only when every tuning gates identically."""

    def setUp(self):
        import json, tempfile
        self.tmp = tempfile.TemporaryDirectory()
        d = self.d = self.tmp.name
        self.bins = {}
        for name, law in (("old", "L1"), ("new", "L2")):
            b = os.path.join(d, name)
            os.makedirs(b)
            for tool, src in (("aurora-speaker-tuning", FAKE_TUNING), ("voicing-render", FAKE_RENDER)):
                f = os.path.join(b, tool)
                with open(f, "w") as fh:
                    fh.write(src)
                os.chmod(f, 0o755)
            self.bins[name] = (b, law)
        open(os.path.join(d, "prog.f32"), "wb").close()
        self.parity = os.path.join(d, "parity.json")
        entry = lambda aid: {"key": f"k{aid}", "aid": aid, "verdict": "pass"}
        json.dump({"format": 2, "law": "L1", "tolerance": {}, "releases": [
            {"build": "25G83", "entries": [entry(3), entry(4)]},
            {"build": "26B8125", "entries": [entry(49)]}]}, open(self.parity, "w"))
        self.variants = {}
        for build, aids in (("25G83", (3, 4)), ("26B8125", (49,))):
            p = os.path.join(d, f"v-{build}.json")
            json.dump({"build": build, "variants": [{"aid": x, "speaker_id": None, "tree": d, "key": f"k{x}"}
                                                    for x in aids]}, open(p, "w"))
            self.variants[build] = p

    def tearDown(self):
        self.tmp.cleanup()

    def run_relaw(self, builds=("25G83", "26B8125"), **env):
        import types
        from unittest import mock
        out = os.path.join(self.d, "out.json")
        a = types.SimpleNamespace(parity=self.parity, old_bin=self.bins["old"][0], new_bin=self.bins["new"][0],
                                  prog=os.path.join(self.d, "prog"), out=out, work=os.path.join(self.d, "w"),
                                  jobs=2, variants=[f"{b}={self.variants[b]}" for b in builds])
        real = attest.relaw_side

        def side(bin_dir, *rest):
            law = "L1" if bin_dir == self.bins["old"][0] else "L2"
            extra = {k: v for k, v in env.items() if k != "FAKE_SKEW" or bin_dir == self.bins["new"][0]}
            with mock.patch.dict(os.environ, {"FAKE_LAW": law, **extra}):
                return real(bin_dir, *rest)

        def law_env(cmd):
            law = "L1" if cmd[0].startswith(self.bins["old"][0]) else "L2"
            with mock.patch.dict(os.environ, {"FAKE_LAW": law}):
                return real_run_json(cmd)
        real_run_json = attest.run_json
        with mock.patch.object(attest, "relaw_side", side), mock.patch.object(attest, "run_json", law_env):
            try:
                attest.relaw(a)
            except SystemExit as e:
                return None, str(e)
        import json
        return json.load(open(out)), None

    def test_identical_rendering_carries_only_the_law(self):
        import json
        doc, err = self.run_relaw()
        self.assertIsNone(err)
        before = json.load(open(self.parity))
        self.assertEqual(doc["law"], "L2")
        self.assertEqual({**doc, "law": "L1"}, before)

    def test_a_render_difference_refuses(self):
        doc, err = self.run_relaw(FAKE_SKEW="1")
        self.assertIsNone(doc)
        self.assertIn("render or check differently", err)

    def test_renders_failing_on_both_sides_are_no_evidence(self):
        doc, err = self.run_relaw(FAKE_RENDER_FAILS="1")
        self.assertIsNone(doc)
        self.assertIn("render or check differently", err)

    def test_every_release_block_needs_its_variants(self):
        doc, err = self.run_relaw(builds=("25G83",))
        self.assertIsNone(doc)
        self.assertIn("every release block", err)

    def test_the_old_build_must_be_the_files_law(self):
        import json
        doc = json.load(open(self.parity))
        doc["law"] = "L0"
        json.dump(doc, open(self.parity, "w"))
        doc, err = self.run_relaw()
        self.assertIsNone(doc)
        self.assertIn("relaw only carries a file from the code that produced it", err)


if __name__ == "__main__":
    unittest.main()
