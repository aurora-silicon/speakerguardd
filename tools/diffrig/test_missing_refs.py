#!/usr/bin/env python3
# Copyright (c) 2026 The Aurora Silicon Contributors
# SPDX-License-Identifier: MIT
"""The comparison gates fail when their macOS references are missing, incomplete or silent.

Synthetic signals and stand-in renderers only: no Apple data. Every gate also runs once with
complete references, so a gate that always fails does not pass this test.
"""
import io, json, os, subprocess, sys, tarfile, tempfile, unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
FS = 48000
# Stands in for every renderer: writes $FAKE_OUT to the file the caller names, and what each
# tool's caller reads besides the audio.
FAKE = r'''#!{py}
import json, os, shutil, sys
a = sys.argv[1:]
def opt(k):
    return a[a.index(k) + 1] if k in a else None
name = os.path.basename(sys.argv[0])
if name == "aurora-speaker-tuning":
    if a[0] == "voicing-check":
        print(json.dumps(dict(key="k" + opt("--aid"), law="l", steps=[])))
    sys.exit(0)
if name == "norm-render":
    sys.exit("not reached without references")
shutil.copyfile(os.environ["FAKE_OUT"], opt("--audio-out") or opt("--out"))
if opt("--audio-out"):
    ch = int(opt("--ch"))
    open(opt("--out"), "w").write(json.dumps(dict(channels=[dict(ol_temp_c=30.0)] * ch)) + "\n")
if opt("--info"):
    json.dump(dict(plan=dict(nodes=[]), stubs=[], gaps=[]), open(opt("--info"), "w"))
'''


def tone(ch, frames=FS, amp=0.25):
    x = amp * np.sin(2 * np.pi * 1000 * np.arange(frames) / FS)
    return np.stack([x] * ch, 1).astype("<f4")


def dump(path, obj):
    with open(path, "w") as f:
        json.dump(obj, f)


class MissingReferences(unittest.TestCase):
    def setUp(self):
        t = tempfile.TemporaryDirectory()
        self.addCleanup(t.cleanup)
        self.d = t.name
        self.bin = self.path("bin")
        for n in ("voicing-render", "sgv2-render", "aurora-speaker-tuning", "norm-render"):
            p = os.path.join(self.bin, n)
            with open(p, "w") as f:
                f.write(FAKE.replace("{py}", sys.executable))
            os.chmod(p, 0o755)
        with open(os.path.join(self.bin, "REV"), "w") as f:
            f.write("test\n")
        self.env = {**os.environ, "FAKE_OUT": os.path.join(self.d, "v2.f32")}

    def path(self, *p):
        d = os.path.join(self.d, *p)
        os.makedirs(d, exist_ok=True)
        return d

    def run_tool(self, script, *args, **env):
        r = subprocess.run([sys.executable, "-B", os.path.join(HERE, script), *args], capture_output=True, text=True,
                           env={**self.env, **env}, timeout=300)
        return r.returncode, r.stdout + r.stderr

    # ------------------------------------------------------------ full-chain safety scan
    def scan(self, refs, amp=0.25):
        progs, mac, out = self.path("progs"), self.path("mac"), self.path("out")
        tone(4).tofile(self.env["FAKE_OUT"])
        for p in ("a", "b"):
            tone(2).tofile(os.path.join(progs, p + ".f32"))
        for p in refs:
            tone(4, amp=amp).tofile(os.path.join(self.path("mac", p), "run.out.f32"))
            cols = [f"s4.e{e}.p8:OL_temperature" for e in range(4)]
            with open(os.path.join(mac, p, "run.state.csv"), "w") as f:
                f.write(",".join(cols) + "\n" + ",".join(["30.0"] * 4) + "\n")
        bundle = os.path.join(self.d, "b.tar.gz")
        man = json.dumps({"board": "test"}).encode()
        with tarfile.open(bundle, "w:gz") as tf:
            ti = tarfile.TarInfo("audio-tuning/manifest.json")
            ti.size = len(man)
            tf.addfile(ti, io.BytesIO(man))
        part = dict(Q_d=1.0, kt=1000.0, mt=0.01, ct=1.0, phi=1.0, Re=4.0, ag=10.0)
        dump(os.path.join(self.d, "ts.json"), {"m2": {f"Channel{i}": part for i in range(4)}})
        # an earlier run's verdict must not survive
        with open(os.path.join(out, "report.md"), "w") as f:
            f.write("RESULT m2: PASS\n")
        rc, text = self.run_tool("fullchain/scan.py", "--mac", mac, "--progs", progs, "--bundle", bundle, "--bins",
                                 self.bin, "--ts", os.path.join(self.d, "ts.json"), "--name", "m2", "--out", out)
        rep = os.path.join(out, "report.md")
        if not os.path.exists(rep):
            return rc, text, ""
        with open(rep) as f:
            return rc, text, f.read()

    def test_scan(self):
        for refs, amp in (((), 0.25), (("a",), 0.25), (("a", "b"), 0.0)):
            with self.subTest(refs=refs, amp=amp):
                self.setUp()
                rc, text, rep = self.scan(refs, amp)
                self.assertNotEqual(rc, 0, text)
                self.assertIn("RESULT m2: FAIL", text)
                self.assertNotIn("PASS", rep)
        self.setUp()
        rc, text, rep = self.scan(("a", "b"))
        self.assertEqual(rc, 0, text)
        self.assertIn("RESULT m2: PASS", rep)

    # ------------------------------------------------------------ per-AID parity gate
    def program(self):
        base = os.path.join(self.d, "prog")
        tone(2).tofile(base + ".f32")
        dump(base + ".json", {"frames": FS, "segments": [{"name": "pink_-6", "kind": "steady", "start": 0, "frames": FS}]})
        return base

    def reference(self, root, name, x):
        d = self.path(root, name)
        x.tofile(os.path.join(d, "unit_in.f32"))
        dump(os.path.join(d, "meta.json"), {"channels": x.shape[1], "boxes": []})
        dump(os.path.join(d, "status.json"), {"rc": 0, "tree": "Tunings"})
        open(os.path.join(d, "gr.log"), "w").close()

    def gate(self, refs, aids, amp=0.25):
        prog, mac = self.program(), self.path("mac")
        for aid in aids:
            self.path("tunings", f"AID{aid}")
        for aid in refs:
            self.reference("mac", f"AID{aid}", tone(4, amp=amp))
        tone(4, amp=amp).tofile(self.env["FAKE_OUT"])
        t = self.path("tunings")
        rc, text = self.run_tool("aidgate/gate.py", "--prog", prog, "--mac", mac, "--bin", self.bin, "--tunings27", t,
                                 "--tunings25", t, "--out", self.path("out"))
        return rc, text

    def test_gate(self):
        for refs, aids, amp in (((), (), 0.25), ((), (1, 2), 0.25), ((1,), (1, 2), 0.25), ((1,), (1,), 0.0)):
            with self.subTest(refs=refs, aids=aids, amp=amp):
                self.setUp()
                rc, text = self.gate(refs, aids, amp)
                self.assertNotEqual(rc, 0, text)
        self.setUp()
        rc, text = self.gate((1, 2), (1, 2))
        self.assertEqual(rc, 0, text)
        self.assertIn("2/2 AIDs pass", text)

    # ------------------------------------------------------------ parity attestations
    def attest(self, refs):
        prog, mac = self.program(), self.path("mac")
        for aid in refs:
            self.reference("mac", f"AID{aid}", tone(4))
        tone(4).tofile(self.env["FAKE_OUT"])
        dump(os.path.join(self.d, "variants.json"), {"law": "l", "build": "TEST", "variants": [
            {"aid": i, "speaker_id": None, "tree": self.d, "key": f"k{i}"} for i in (1, 2)]})
        out = os.path.join(self.d, "parity.json")
        rc, text = self.run_tool("aidgate/attest.py", "gate", "--variants", os.path.join(self.d, "variants.json"),
                                 "--mac", mac, "--bin", self.bin, "--prog", prog, "--reference", "test",
                                 "--full-volume-only", "--work", self.path("work"), "--out", out)
        with open(out) as f:
            return rc, text, [e["verdict"] for e in json.load(f)["releases"][0]["entries"]]

    def test_attest(self):
        for refs, want in (((), ["refused", "refused"]), ((1,), ["pass", "refused"])):
            with self.subTest(refs=refs):
                self.setUp()
                rc, text, got = self.attest(refs)
                self.assertEqual(got, want, text)
                self.assertNotEqual(rc, 0, text)
        self.setUp()
        rc, text, got = self.attest((1, 2))
        self.assertEqual((rc, got), (0, ["pass", "pass"]), text)

    # ------------------------------------------------------------ volume-move gate
    def volmove(self, step):
        """`step`: the reference's level change at the step (0: none), or None for no reference."""
        refs, n, at = self.path("refs"), 2 * FS, 48128
        hold = tone(4, n)
        stepped = hold.copy()
        stepped[at:] *= 1 + (step or 0)
        if step is not None:
            for p in ("lo", "hi"):
                for k, x in (("hold", hold), ("step", stepped)):
                    x.tofile(os.path.join(refs, f"AID1-{p}-{k}.f32"))
                    dump(os.path.join(refs, f"AID1-{p}-{k}.json"), {"channels": 4})
        hold.tofile(self.env["FAKE_OUT"])
        dump(os.path.join(self.d, "plan.json"), {"build": "T", "law": "l", "s": [0.15, 0.16], "tunings": [
            {"aid": 1, "key": "k1", "tree": self.d}]})
        return self.run_tool("aidgate/volmove.py", "gate", "--plan", os.path.join(self.d, "plan.json"), "--refs", refs,
                             "--bin", self.bin, "--out", os.path.join(self.d, "vol.json"))

    def test_volmove(self):
        for step in (None, 0):
            with self.subTest(step=step):
                self.setUp()
                rc, text = self.volmove(step)
                self.assertNotEqual(rc, 0, text)
                self.assertIn("0/1 pass", text)

    # ------------------------------------------------------------ normalizer rig
    def test_norm(self):
        out = self.path("norm")
        env = {"NORM_CASES": "dyn", "NORM_RENDER": os.path.join(self.bin, "norm-render"), "NORM_TUNINGS": self.d}
        rc, text = self.run_tool("norm/rig.py", "cmp", out, "13", **env)
        self.assertNotEqual(rc, 0, text)
        self.assertIn("no macOS reference", text)
        rc, text = self.run_tool("norm/rig.py", "cmp", out, "999", **env)      # no such AID: nothing compared
        self.assertNotEqual(rc, 0, text)

    # ------------------------------------------------------------ protection-unit rig
    def test_run(self):
        self.path("macos", "case-1")
        rc, text = self.run_tool("run.py", self.path("macos"), self.path("signals"), self.path("out"))
        self.assertNotEqual(rc, 0, text)
        with open(os.path.join(self.d, "out", "summary.md")) as f:
            self.assertIn("incomplete macOS capture", f.read())

    # ------------------------------------------------------------ law checks
    def test_validate_laws(self):
        rc, text = self.run_tool("macos/validate_laws.py", self.path("traces"))
        self.assertNotEqual(rc, 0, text)
        self.path("traces", "spp3-law-env-1")
        rc, text = self.run_tool("macos/validate_laws.py", self.path("traces"))
        self.assertNotEqual(rc, 0, text)
        self.assertIn("incomplete capture", text)


if __name__ == "__main__":
    unittest.main()
