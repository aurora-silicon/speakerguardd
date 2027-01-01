#!/usr/bin/python3
# Copyright (c) 2026 The Aurora Silicon Contributors
# SPDX-License-Identifier: MIT
"""speakerguardd-selfcheck verify: the proof aurora-speaker-upgrade asks for.

Synthetic only: no Apple data. The voicing step's tool output is faked; the
real tool and the macOS parity gate are covered by the crate's tests and by
tools/diffrig/aidgate/attest.py.
"""
import importlib.machinery
import importlib.util
import json
import os
import subprocess
import sys
import tempfile
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.dont_write_bytecode = True
_loader = importlib.machinery.SourceFileLoader("sgsc_verify", os.path.join(HERE, "speakerguardd-selfcheck"))
_spec = importlib.util.spec_from_loader("sgsc_verify", _loader)
sgsc = importlib.util.module_from_spec(_spec)
_loader.exec_module(sgsc)

KERNEL = os.uname().release


def voicing(result="pass", steps=None, key="ab" * 32, aid=14):
    steps = steps if steps is not None else [
        {"name": "compiler-gaps", "result": "pass", "detail": "none"},
        {"name": "finite", "result": "pass", "detail": "every sample finite"},
        {"name": "macos-parity", "result": "pass", "detail": "within tolerance"},
    ]
    return json.dumps({"result": result, "key": key, "aid": aid, "law": "cd" * 32, "steps": steps})


# The j414s case, as the gate records it (numbers only).
J414S_LIKE = [
    {"name": "compiler-gaps", "result": "pass", "detail": "none"},
    {"name": "finite", "result": "pass", "detail": "every sample finite"},
    {"name": "macos-parity", "result": "refused",
     "detail": "macOS parity gate (macOS 26.6.2 25G83 Audio Units) refused this tuning: 10 cell(s) louder than macOS "
               "by more than 0.25 dB, worst +4.35 dB (lane 0, step_up_125)"},
]


class Verify(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.d = self.tmp.name
        self.state = os.path.join(self.d, "state")
        os.makedirs(self.state)
        self.params = os.path.join(self.d, "params.bin")
        with open(self.params, "wb") as f:
            f.write(b"SGV2PRM\0" + bytes(64))
        self.graph = os.path.join(self.d, "graph")
        os.makedirs(os.path.join(self.graph, "pipewire"))
        self.conf = os.path.join(self.d, "speakerguardd.conf")
        with open(self.conf, "w") as f:
            f.write("SGV2_MACHINE=j414\nSGV2_UID=4242\nSGV2_TUNING=--bundle /x\n")
        self.out = os.path.join(self.d, "verify.json")
        self.patches = [
            mock.patch.object(sgsc.wiring, "read_dt", lambda *a, **k: {"board": "j414s"}),
            mock.patch.object(sgsc, "CONF", self.conf),
            mock.patch.object(sgsc, "kernel_interface", lambda wait=5.0: (self.iface, "AppleJ414")),
        ]
        self.iface = "dual"
        for p in self.patches:
            p.start()

    def tearDown(self):
        for p in self.patches:
            p.stop()
        self.tmp.cleanup()

    def bind(self, result="pass"):
        rec = {"schema": 1, "version": sgsc.VERSION, "result": result, "board": "j414s", "kernel": KERNEL,
               "params_sha256": sgsc.sha256(self.params), "wiring": "w1", "card": "c", "speaker_dev": 1, "sense_dev": 2, "amps": 6, "sense": 12,
               "family": "sn012776", "key": "j414", "method": "derived",
               "reasons": [] if result == "pass" else ["sense channel 3 stayed live"]}
        with open(os.path.join(self.state, "selfcheck.bind"), "w") as f:
            f.write(sgsc.bind_lines(rec))
        with open(os.path.join(self.state, "selfcheck.json"), "w") as f:
            json.dump({"record": rec, "machine": rec}, f)

    def graph_conf(self, quantum=512, lock=True):
        with open(os.path.join(self.graph, "pipewire", "sgv2-j414.conf"), "w") as f:
            f.write(f"node.force-quantum = {quantum}\n" + ("node.lock-quantum = true\n" if lock else ""))

    def run_verify(self, tool_out, tool_rc=0):
        argv = ["speakerguardd-selfcheck", "verify", "--params", self.params, "--state", self.state,
                "--json", self.out, "--graph-dir", self.graph, "--tuning-cli", "/nonexistent/ast"]
        real_run = subprocess.run

        def fake_run(cmd, *a, **k):
            if cmd and cmd[0] == "/nonexistent/ast":
                self.tool_cmd = cmd
                return subprocess.CompletedProcess(cmd, tool_rc, tool_out, "")
            return real_run(cmd, *a, **k)

        with mock.patch.object(sys, "argv", argv), mock.patch.object(sgsc.subprocess, "run", fake_run), \
                mock.patch.object(sgsc.os.path, "exists",
                                  lambda p, _e=os.path.exists: False if str(p).startswith("/run/user/") else _e(p)):
            code = sgsc.main()
        with open(self.out) as f:
            return code, json.load(f)

    def test_pass(self):
        self.bind()
        self.graph_conf()
        code, out = self.run_verify(voicing())
        self.assertEqual((code, out["result"]), (0, "pass"), out)
        self.assertEqual([s["name"] for s in out["steps"]], ["kernel", "hardware", "voicing", "graph"])
        self.assertEqual(out["wiring_hash"], "w1")
        # the tuning source comes from the units' configuration
        self.assertEqual(self.tool_cmd[-2:], ["--bundle", "/x"])
        self.assertIn("no session PipeWire", out["steps"][-1]["detail"])
        # the microphone's verdict is beside the result: no blob here
        self.assertEqual(out["mic"]["result"], "absent")

    def test_the_microphone_verdict_never_changes_the_speakers(self):
        self.bind()
        self.graph_conf()
        for mic in ("refused", "pass"):
            with mock.patch.object(sgsc, "mic_verdict", lambda blob, dt="/proc/device-tree", _m=mic: {"result": _m, "detail": "x"}) as _:
                code, out = self.run_verify(voicing())
            self.assertEqual((code, out["result"], out["mic"]["result"]), (0, "pass", mic), out)
            self.assertEqual([s["name"] for s in out["steps"]], ["kernel", "hardware", "voicing", "graph"])
        # and a speaker step that cannot run is not rescued by it
        os.unlink(os.path.join(self.state, "selfcheck.bind"))
        with mock.patch.object(sgsc, "mic_verdict", lambda blob, dt="/proc/device-tree": {"result": "pass", "detail": "x"}):
            code, out = self.run_verify(voicing())
        self.assertNotEqual((code, out["result"]), (0, "pass"))
        self.assertEqual(out["mic"]["result"], "pass")

    def test_j414s_like_tuning_is_refused(self):
        self.bind()
        self.graph_conf()
        code, out = self.run_verify(voicing("refused", J414S_LIKE), tool_rc=1)
        self.assertEqual((code, out["result"]), (1, "refused"))
        self.assertIn("+4.35 dB", out["steps"][-1]["detail"])
        self.assertEqual(out["steps"][-1]["name"], "voicing")

    def test_compiler_gap_is_refused(self):
        self.bind()
        self.graph_conf()
        steps = [{"name": "compiler-gaps", "result": "refused", "detail": "Tone2: parity pending"}]
        code, out = self.run_verify(voicing("refused", steps), tool_rc=1)
        self.assertEqual(code, 1)
        self.assertIn("parity pending", out["steps"][-1]["detail"])

    def test_old_reader_without_voicing_check_refuses(self):
        self.bind()
        self.graph_conf()
        code, out = self.run_verify("", tool_rc=2)
        self.assertEqual((code, out["result"]), (3, "error"))

    def test_no_record_cannot_run(self):
        self.graph_conf()
        code, out = self.run_verify(voicing())
        self.assertEqual((code, out["result"]), (2, "cannot-run"))

    def test_failed_record_is_refused(self):
        self.bind("fail")
        self.graph_conf()
        code, out = self.run_verify(voicing())
        self.assertEqual(code, 1)
        self.assertEqual(out["steps"][-1]["name"], "hardware")

    def test_unlocked_quantum_is_refused(self):
        self.bind()
        self.graph_conf(lock=False)
        code, out = self.run_verify(voicing())
        self.assertEqual(code, 1)
        self.assertIn("512-frame quantum", out["steps"][-1]["detail"])

    def test_quantum_must_agree_across_the_graph(self):
        self.bind()
        for quantum, lock, want in ((512, "true", 0), (1024, "true", 1), (512, "false", 1)):
            with self.subTest(quantum=quantum, lock=lock):
                self.graph_conf()
                with open(os.path.join(self.graph, "pipewire", "sgv2-j414.conf"), "a") as f:
                    f.write('node.name = "sgv2.hold.j414"\n'
                            f'node.force-quantum = {quantum}\nnode.lock-quantum = {lock}\n')
                code, out = self.run_verify(voicing())
                self.assertEqual(code, want, out)
                self.assertEqual(out["steps"][-1]["name"], "graph")
                self.assertIn("512-frame quantum", out["steps"][-1]["detail"])

    def test_commented_lock_does_not_lock_the_graph(self):
        self.bind()
        self.graph_conf(lock=False)
        with open(os.path.join(self.graph, "pipewire", "sgv2-j414.conf"), "a") as f:
            f.write("# node.lock-quantum = true\n")
        code, out = self.run_verify(voicing())
        self.assertEqual((code, out["result"]), (1, "refused"))
        self.assertEqual(out["steps"][-1]["name"], "graph")

    def test_legacy_only_kernel_cannot_run(self):
        self.bind()
        self.graph_conf()
        self.iface = "legacy"
        code, out = self.run_verify(voicing())
        self.assertEqual((code, out["result"]), (2, "cannot-run"))
        self.assertEqual(out["steps"][0]["name"], "kernel")

    def test_no_graph_cannot_run(self):
        self.bind()
        code, out = self.run_verify(voicing())
        self.assertEqual(code, 2)


class LeaseInterface(unittest.TestCase):
    """The switch test takes "Speaker Protection" itself: on a dual kernel
    it first needs the interface, which it switches only on a Mac
    aurora-speaker-upgrade switched (or when that tool asks)."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.setting = os.path.join(self.tmp.name, "interface")
        self.trial = os.path.join(self.tmp.name, "trial")
        self.lock = os.path.join(self.tmp.name, "upgrade.lock")
        self.state = os.path.join(self.tmp.name, "state")
        os.makedirs(self.state)
        self.dt = os.path.join(self.tmp.name, "dt")
        os.makedirs(self.dt)
        with open(os.path.join(self.dt, "compatible"), "wb") as f:
            f.write(b"apple,j416s\0")
        with open(os.path.join(self.dt, "serial-number"), "wb") as f:
            f.write(b"C02VERIFY01\0")
        self.unit = sgsc.wiring.unit_id(self.dt)
        self.cur, self.sets = "Speaker Volume Unlock", []

        def amix(card, *a):
            if a[0] == "cget":
                if self.cur is None:
                    return subprocess.CompletedProcess(a, 1, "", "no control")
                n = 1 if self.cur == "Speaker Protection" else 0
                return subprocess.CompletedProcess(
                    a, 0, "numid=40,iface=MIXER,name='Speaker Protection Interface'\n"
                          "  ; type=ENUMERATED,access=rw------,values=1,items=2\n"
                          "  ; Item #0 'Speaker Volume Unlock'\n  ; Item #1 'Speaker Protection'\n"
                          f"  : values={n}\n", "")
            self.sets.append(a[-1])
            self.cur = a[-1]
            return subprocess.CompletedProcess(a, 0, "", "")
        self.patches = [mock.patch.object(sgsc.wiring, "_amixer", amix),
                        mock.patch.object(sgsc.wiring, "UPGRADE_SETTING", self.setting),
                        mock.patch.object(sgsc.wiring, "TRIAL_SETTING", self.trial),
                        mock.patch.object(sgsc.wiring, "UPGRADE_LOCK", self.lock),
                        mock.patch.object(sgsc.wiring, "DT", self.dt),
                        mock.patch.object(sgsc, "STATE", self.state)]
        for p in self.patches:
            p.start()

    def tearDown(self):
        for p in self.patches:
            p.stop()
        self.tmp.cleanup()

    def test_v2_only_kernel_is_left_alone(self):
        self.cur = None
        self.assertIsNone(sgsc.lease_interface(0))
        self.assertEqual(self.sets, [])

    def test_not_upgraded_refuses_and_leaves_the_volume_lock(self):
        with self.assertRaises(sgsc.wiring.Refused):
            sgsc.lease_interface(0)
        self.assertEqual(self.sets, [])

    def test_upgraded_switches_once(self):
        with open(self.setting, "w") as f:
            f.write(f"v2\nboard=j416s\nunit={self.unit}\n")
        self.assertEqual(sgsc.lease_interface(0, dt=self.dt, state=self.state), "dual")
        self.assertEqual(sgsc.lease_interface(0, dt=self.dt, state=self.state), "dual")
        self.assertEqual(self.sets, ["Speaker Protection"])

    def test_copied_interface_from_another_mac_is_refused(self):
        with open(self.setting, "w") as f:
            f.write(f"v2\nboard=j416s\nunit={'a' * 64}\n")
        with self.assertRaises(sgsc.wiring.Refused):
            sgsc.lease_interface(0, dt=self.dt, state=self.state)
        self.assertEqual(self.sets, [])
        # Bare legacy 'v2\n' with no local corroboration for this Mac is also refused.
        with open(self.setting, "w") as f:
            f.write("v2\n")
        with self.assertRaises(sgsc.wiring.Refused):
            sgsc.lease_interface(0, dt=self.dt, state=self.state)
        self.assertEqual(self.sets, [])

    def test_active_trial_requires_held_upgrade_lock(self):
        import fcntl
        bid = sgsc.wiring.boot_id()
        pid = os.getpid()
        st = sgsc.wiring.proc_start_time(pid)
        self.assertIsNotNone(st)
        admit = sgsc.wiring.admit_lock_path(self.trial)
        with open(self.trial, "w") as f:
            f.write(f"interface=v2\nboard=j416s\nunit={self.unit}\nboot_id={bid}\npid={pid}\nstart_time={st}\n")
        # No ADMIT_LOCK held (even if UPGRADE_LOCK is held!) -> refused (R1).
        lfd = os.open(self.lock, os.O_RDWR | os.O_CREAT, 0o600)
        try:
            fcntl.flock(lfd, fcntl.LOCK_EX)
            with self.assertRaises(sgsc.wiring.Refused):
                sgsc.lease_interface(0, dt=self.dt, state=self.state)
            self.assertEqual(self.sets, [])
            # With ADMIT_LOCK held exclusively -> admitted (R2).
            afd = os.open(admit, os.O_RDWR | os.O_CREAT, 0o600)
            try:
                fcntl.flock(afd, fcntl.LOCK_EX)
                # Wrong boot_id must still refuse even while ADMIT_LOCK is held.
                with open(self.trial, "w") as f:
                    f.write(f"interface=v2\nboard=j416s\nunit={self.unit}\nboot_id=other-boot\npid={pid}\nstart_time={st}\n")
                with self.assertRaises(sgsc.wiring.Refused):
                    sgsc.lease_interface(0, dt=self.dt, state=self.state)
                with open(self.trial, "w") as f:
                    f.write(f"interface=v2\nboard=j416s\nunit={self.unit}\nboot_id={bid}\npid={pid}\nstart_time={st}\n")
                self.assertEqual(sgsc.lease_interface(0, dt=self.dt, state=self.state), "dual")
                self.assertEqual(self.sets, ["Speaker Protection"])
            finally:
                fcntl.flock(afd, fcntl.LOCK_UN)
                os.close(afd)
        finally:
            fcntl.flock(lfd, fcntl.LOCK_UN)
            os.close(lfd)

    def test_the_upgrade_tool_may_switch_before_its_setting(self):
        self.assertEqual(sgsc.lease_interface(0, switch=True, dt=self.dt, state=self.state), "dual")
        self.assertEqual(self.sets, ["Speaker Protection"])

    def test_a_setting_other_than_v2_does_not_switch(self):
        with open(self.setting, "w") as f:
            f.write("legacy\n")
        with self.assertRaises(sgsc.wiring.Refused):
            sgsc.lease_interface(0, dt=self.dt, state=self.state)


class Pilot(unittest.TestCase):
    """The live graph step against a fake pw-top."""

    def top(self, err_speaker, err_sense, missing=()):
        return ("S   ID  QUANT   RATE    WAIT    BUSY   W/Q   B/Q  ERR FORMAT           NAME\n"
                f"R   60    512  48000  10.1us  20.2us  0.00  0.00  {err_speaker}   S24LE 6 48000 sgv2.speaker.j414\n"
                f"R   61    512  48000  10.1us  20.2us  0.00  0.00  {err_sense}   S16LE 12 48000 sgv2.sense.j414\n"
                + "".join(f"R   {i}    512  48000  10.1us  20.2us  0.00  0.00  0   F32LE 6 48000 {name}\n"
                          for i, name in enumerate(self.stages, 62) if name not in missing))

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        g = os.path.join(self.tmp.name, "pipewire")
        os.makedirs(g)
        self.stages = ("alsa_output.platform-sound.RawSpeakers", "sgv2.protect.j414.out",
                       "sgv2.voicing.j414", "sgv2.voicing.j414.out")
        with open(os.path.join(g, "sgv2-j414.conf"), "w") as f:
            f.write("node.force-quantum = 512\nnode.lock-quantum = true\n")
            for name in (*self.stages, "sgv2.speaker.j414", "sgv2.sense.j414"):
                f.write(f'node.name = "{name}"\n')
        self.conf = os.path.join(self.tmp.name, "c.conf")
        with open(self.conf, "w") as f:
            f.write(f"SGV2_MACHINE=j414\nSGV2_UID={os.getuid()}\n")
        self.params = os.path.join(self.tmp.name, "params.bin")
        self.rate = 44100
        with open(self.params, "wb") as f:
            f.write(b"SGV2PRM\0" + bytes(16) + self.rate.to_bytes(4, "little"))
        self.args = mock.Mock(graph_dir=self.tmp.name, conf=None, params=self.params, before_start=False)
        self.refused = 0
        self.grants = 0
        self.core = json.dumps([{"info": {"props": {"application.process.id": 4242}}}])
        self.task = os.path.join(self.tmp.name, "4242", "task")
        for tid, name in [(4242, "pipewire"), (4243, "data-loop.0"), (4244, "sgv2-speakers")]:
            os.makedirs(os.path.join(self.task, str(tid)))
            with open(os.path.join(self.task, str(tid), "comm"), "w") as f:
                f.write(name + "\n")
        self.policy = mock.Mock(return_value=os.SCHED_RR)

    def tearDown(self):
        self.tmp.cleanup()

    def live(self, tops, grants=None):
        seq = iter(tops)
        pilots = []

        def fake_run(cmd, *a, **k):
            if "pw-dump" in cmd:
                self.assertEqual(cmd[-1], "0")
                return subprocess.CompletedProcess(cmd, 0, self.core, "")
            if "pw-top" in cmd:
                top = next(seq)
                return subprocess.CompletedProcess(cmd, int(top is None), top or "", "")
            if "pw-cat" in cmd:
                pilots.append((cmd, k["input"]))
                return subprocess.CompletedProcess(cmd, 0, b"", b"")
            raise AssertionError(cmd)

        with mock.patch.object(sgsc, "CONF", self.conf), mock.patch.object(sgsc.subprocess, "run", fake_run), \
                mock.patch.object(sgsc, "PROC", self.tmp.name), \
                mock.patch.object(sgsc.os, "sched_getscheduler", self.policy), \
                mock.patch.object(sgsc, "refused_starts", lambda: self.refused), \
                mock.patch.object(sgsc, "grants", return_value=self.grants, side_effect=grants), \
                mock.patch.object(sgsc.time, "sleep", lambda s: None), \
                mock.patch.object(sgsc.os.path, "exists", lambda p: True):
            try:
                return sgsc.verify_graph(self.args), pilots
            except sgsc.wiring.Refused as e:
                return e, pilots

    def test_clean(self):
        r, pilots = self.live([self.top(0, 0), self.top(0, 0), self.top(0, 0)])
        self.assertIn("no xrun", r)
        # one pilot wakes the path, then the counted ones
        self.assertEqual(len(pilots), sgsc.PILOT_STARTS + 1)
        # silent: every pilot sample is zero
        for cmd, payload in pilots:
            self.assertEqual(cmd[cmd.index("--rate") + 1], str(self.rate))
            self.assertEqual(len(payload), int(self.rate * sgsc.PILOT_S) * 2 * 4)
            self.assertFalse(any(payload))

    def test_a_graph_generated_without_a_sense_node_needs_none(self):
        # The Mac mini M2 (J473) and other units without V/I sense.
        path = os.path.join(self.tmp.name, "pipewire", "sgv2-j414.conf")
        with open(path) as f:
            text = f.read()
        with open(path, "w") as f:
            f.write(text.replace('node.name = "sgv2.sense.j414"\n', ""))

        def without_sense(top):
            return "\n".join(line for line in top.splitlines() if "sgv2.sense" not in line) + "\n"

        r, pilots = self.live([without_sense(self.top(0, 0))] * 3)
        self.assertIn("no xrun on sgv2.speaker.j414;", str(r))
        self.assertEqual(len(pilots), sgsc.PILOT_STARTS + 1)
        # the speaker node is still required, and its xruns still count
        r, _ = self.live([without_sense(self.top(0, 0)), without_sense(self.top(0, 0)), without_sense(self.top(1, 0))])
        self.assertIsInstance(r, sgsc.wiring.Refused)
        gone = "\n".join(line for line in without_sense(self.top(0, 0)).splitlines() if "sgv2.speaker" not in line)
        r, pilots = self.live([gone + "\n"])
        self.assertNotIn("no xrun", str(r))
        self.assertEqual(pilots, [])

    def test_before_start_checks_the_graph_without_a_pilot(self):
        # aurora-speaker-upgrade verifies before it starts speakerguardd v2:
        # the kernel has granted nothing in this boot.
        with self.assertRaisesRegex(sgsc.Cannot, "grant history"):
            self.live([self.top(0, 0)] * 3, grants=[None, None])
        self.args.before_start = True
        r, pilots = self.live([self.top(0, 0)], grants=[None])
        self.assertIn("no live pilot", str(r))
        self.assertEqual(pilots, [])
        self.assertIsNot(self.args.live_pilots, True)
        # a graph that did not load, has xruns or is not real-time still refuses
        for top in (self.top(0, 0, missing=("sgv2.voicing.j414",)), self.top(1, 0)):
            r, _ = self.live([top], grants=[None])
            self.assertIsInstance(r, sgsc.wiring.Refused)
        self.policy.return_value = os.SCHED_OTHER
        r, _ = self.live([self.top(0, 0)], grants=[None])
        self.assertIsInstance(r, sgsc.wiring.Refused)

    def test_wake_grant_allowed_but_regrant_during_counted_pilots_refused(self):
        tops = [self.top(0, 0)] * 3
        result, _ = self.live(tops, grants=[3, 4, 4])
        self.assertIn("no xrun", result)
        self.assertIs(self.args.live_pilots, True)
        result, _ = self.live(tops, grants=[3, 4, 5])
        self.assertIsInstance(result, sgsc.wiring.Refused)
        self.assertIn("protection re-granted", str(result))
        with self.assertRaisesRegex(sgsc.Cannot, "grant history"):
            self.live(tops, grants=[3, None])
        for lost in (None, 3):
            with self.subTest(lost=lost), self.assertRaisesRegex(sgsc.Cannot, "grant history"):
                self.live(tops, grants=[3, 4, lost])

    def test_non_rt_speaker_loop_refused_even_with_clean_counters(self):
        self.policy.return_value = os.SCHED_OTHER
        result, pilots = self.live([self.top(0, 0)] * 3)
        self.assertIsInstance(result, sgsc.wiring.Refused)
        self.assertIn("sgv2-speakers", str(result))
        self.assertIn("SCHED_OTHER", str(result))
        self.policy.assert_called_once_with(4244)
        self.assertEqual(pilots, [])

    def test_speaker_loop_must_stay_realtime_across_the_pilots(self):
        self.policy.side_effect = [os.SCHED_FIFO | os.SCHED_RESET_ON_FORK, os.SCHED_OTHER]
        result, pilots = self.live([self.top(0, 0)] * 3)
        self.assertEqual(len(pilots), sgsc.PILOT_STARTS + 1)
        self.assertIsInstance(result, sgsc.wiring.Refused)
        self.assertIn("SCHED_OTHER", str(result))

    def test_replaced_realtime_thread_invalidates_the_comparison(self):
        def replace(tid):
            if tid == 4244:
                os.rename(os.path.join(self.task, "4244"), os.path.join(self.task, "4245"))
            return os.SCHED_FIFO

        self.policy.side_effect = replace
        with self.assertRaisesRegex(sgsc.Cannot, "changed"):
            self.live([self.top(0, 0)] * 3)

    def test_missing_speaker_loop_cannot_prove_realtime(self):
        os.unlink(os.path.join(self.task, "4244", "comm"))
        with self.assertRaisesRegex(sgsc.Cannot, "sgv2-speakers"):
            self.live([self.top(0, 0)])
        self.policy.assert_not_called()

    def test_unknown_pipewire_pid_cannot_prove_realtime(self):
        for core in ("", "[]", "[{}]", '[{"info":{"props":{"application.process.id":"../4242"}}}]'):
            self.core = core
            with self.subTest(core=core), self.assertRaisesRegex(sgsc.Cannot, "PipeWire"):
                self.live([self.top(0, 0)])
        self.policy.assert_not_called()

    def test_zero_parameter_rate_is_refused_before_any_pilot(self):
        with open(self.params, "r+b") as f:
            f.seek(24)
            f.write(bytes(4))
        result, pilots = self.live([self.top(0, 0)])
        self.assertIsInstance(result, sgsc.wiring.Refused)
        self.assertIn("parameter rate 0 Hz", str(result))
        self.assertEqual(pilots, [])

    def test_missing_filter_stage_is_refused_before_any_pilot(self):
        # ALSA nodes can load even when a missing LV2 plugin prevents the
        # protection or voicing filter from being created.
        for name in self.stages:
            with self.subTest(name=name):
                result, pilots = self.live([self.top(0, 0, missing=(name,))] * 3)
                self.assertIsInstance(result, sgsc.wiring.Refused)
                self.assertIn(name, str(result))
                self.assertEqual(pilots, [])

    def test_failed_pw_top_cannot_establish_a_clean_graph(self):
        clean = self.top(0, 0)
        for index in range(3):
            with self.subTest(snapshot=index), self.assertRaisesRegex(sgsc.Cannot, "pw-top"):
                tops = [clean] * 3
                tops[index] = None
                self.live(tops)

    def test_unreadable_output_is_not_an_absent_graph(self):
        for sample in ("", self.top("?", 0)):
            with self.subTest(sample=sample), self.assertRaisesRegex(sgsc.Cannot, "pw-top"):
                self.live([sample])

    def test_sense_without_speaker_is_a_partial_graph(self):
        partial = "".join(line for line in self.top(0, 0).splitlines(True) if "sgv2.speaker.j414" not in line)
        result, pilots = self.live([partial])
        self.assertIsInstance(result, sgsc.wiring.Refused)
        self.assertIn("sgv2.speaker.j414", str(result))
        self.assertEqual(pilots, [])

    def test_live_pilot_needs_both_counters_in_the_last_sample(self):
        clean = self.top(0, 0)
        for node in ("sgv2.speaker.j414", "sgv2.sense.j414"):
            partial = "".join(line for line in clean.splitlines(True) if node not in line)
            for index in (1, 2):
                for prefix in ("", clean):
                    with self.subTest(node=node, snapshot=index, stale=bool(prefix)):
                        tops = [clean] * 3
                        tops[index] = prefix + partial
                        with self.assertRaisesRegex(sgsc.Cannot, node):
                            self.live(tops)

    def test_no_v2_graph_still_checks_config_only(self):
        result, pilots = self.live(["S ID QUANT RATE WAIT BUSY W/Q B/Q ERR FORMAT NAME\n"])
        self.assertIn("no live pilot", result)
        self.assertEqual(pilots, [])

    def test_xrun_at_stream_start_is_refused(self):
        r, _ = self.live([self.top(0, 0), self.top(0, 0), self.top(3, 0)])
        self.assertIsInstance(r, sgsc.wiring.Refused)
        self.assertIn("sgv2.speaker.j414 +3", str(r))

    def test_the_wake_pilot_is_not_counted(self):
        # the path was powered down: its wake starts the sink and may count one
        r, _ = self.live([self.top(0, 0), self.top(1, 0), self.top(1, 0)])
        self.assertIn("no xrun", r)

    def test_refused_starts_before_the_grant_are_not_xruns(self):
        # the kernel refused one start before the grant: pw-top counts it once
        self.refused = 1
        r, pilots = self.live([self.top(1, 0), self.top(1, 0), self.top(1, 0)])
        self.assertIn("no xrun", r)
        self.refused = 1
        r, _ = self.live([self.top(2, 0)])
        self.assertIsInstance(r, sgsc.wiring.Refused)

    def test_one_count_per_sink_start_is_allowed(self):
        # four grants this boot (four wakes from idle): up to one each
        self.grants = 4
        r, _ = self.live([self.top(3, 4), self.top(3, 4), self.top(3, 4)])
        self.assertIn("no xrun", r)
        r, _ = self.live([self.top(5, 0)])
        self.assertIsInstance(r, sgsc.wiring.Refused)
        self.assertIn("beyond one per start", str(r))

    def test_xruns_since_graph_start_are_refused(self):
        # DJKIT 11-09: ERR 44 on the M2's speaker node right after boot
        self.grants = 1
        r, pilots = self.live([self.top(44, 0)])
        self.assertIsInstance(r, sgsc.wiring.Refused)
        self.assertIn("since it started", str(r))
        self.assertEqual(pilots, [])

    def test_runuser_prefix_falls_back_to_sbin_when_path_omits_it(self):
        with mock.patch.object(sgsc.os, "getuid", return_value=0), \
                mock.patch.object(sgsc.shutil, "which", side_effect=[None, "/usr/sbin/runuser"]) as w:
            self.assertEqual(sgsc._runuser_prefix(1000, "alice"), ["/usr/sbin/runuser", "-u", "alice", "--"])
            self.assertEqual(w.call_args_list[0], mock.call("runuser"))
            self.assertEqual(w.call_args_list[1], mock.call("runuser", path="/usr/sbin:/sbin"))
        with mock.patch.object(sgsc.os, "getuid", return_value=1000):
            self.assertEqual(sgsc._runuser_prefix(1000, "alice"), [])


class Packaged(unittest.TestCase):
    """The packaged attestations: generated by tools/diffrig/aidgate/attest.py,
    never by hand."""

    def test_consistent(self):
        with open(os.path.join(HERE, "parity.json")) as f:
            a = json.load(f)
        self.assertEqual(a["format"], 2)
        self.assertEqual(len(a["law"]), 64)
        tol = a["tolerance"]
        builds = [r["build"] for r in a["releases"]]
        self.assertTrue(builds, "at least one attested macOS release")
        self.assertEqual(len(builds), len(set(builds)), "one block per macOS release")
        for r in a["releases"]:
            self.assertRegex(r["build"], r"^[0-9]{2}[A-Z][0-9]+[a-z]?$")
            self.assertIn(r["build"], r["reference"], "the reference names its own build")
            keys = [e["key"] for e in r["entries"]]
            self.assertEqual(len(keys), len(set(keys)), "one entry per tuning key")
            for e in r["entries"]:
                self.assertIn(e["verdict"], ("pass", "refused"))
                self.assertEqual(len(e["key"]), 64)
                if e["verdict"] == "pass":
                    self.assertLessEqual(e["worst_louder_db"], tol["louder_db"], e)
                    self.assertGreaterEqual(e["worst_quieter_db"], -tol["quieter_db"], e)
                else:
                    self.assertTrue(e["reason"])


if __name__ == "__main__":
    unittest.main()
