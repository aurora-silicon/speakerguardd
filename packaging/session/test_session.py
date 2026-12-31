#!/usr/bin/env python3
"""Tests of speakerguardd-session's link and carrier checks on synthetic graphs.

    python3 -I packaging/session/test_session.py
"""
import contextlib
import errno
import importlib.machinery
import importlib.util
import io
import json
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import unittest
from contextlib import ExitStack
from pathlib import Path

HERE = os.path.dirname(os.path.abspath(__file__))
_loader = importlib.machinery.SourceFileLoader("sgs", os.path.join(HERE, "speakerguardd-session"))
_spec = importlib.util.spec_from_loader("sgs", _loader)
sgs = importlib.util.module_from_spec(_spec)
_loader.exec_module(sgs)

sys.path.insert(0, HERE)
import gen  # noqa: E402

# Every machine with a fixture, as the derivation describes it.
MACHINES = {m: gen.machine(m)[0] for m in gen.machines()}
# A speaker identity no table names. The fixtures of Macs whose bundle
# identity is not recorded carry "-" (no identity), which refuses the
# voicing as on a running Mac; the graph-structure tests that generate the
# voicing for every fixture give those this one instead.
STRUCTURE_AID = "AID0"


def voiced(m):
    c, w = gen.machine(m)
    if not gen.SPEAKER_KEY.fullmatch(str(c.get("aid"))):
        c = dict(c, aid=STRUCTURE_AID)
    return c, w


class FakeGraph(sgs.Graph):
    """A Graph without pw-dump: objects are added by the test."""

    def __init__(self):
        self.objs = {}
        self.next = 100
        self._memo = {}

    @property
    def gen(self):
        # tests edit objs directly: every read is a new generation
        self._g = getattr(self, "_g", 0) + 1
        return self._g

    def node(self, name, props=None, state=None, group=None):
        nid = self.next
        self.next += 1
        info = {"props": {"node.name": name}}
        if group is not None:
            info["props"]["node.link-group"] = group
        if state is not None:
            info["state"] = state
        if props is not None:
            info["params"] = {"Props": [props]}
        self.objs[nid] = {"id": nid, "type": "PipeWire:Interface:Node", "info": info}
        return nid

    def port(self, nid, direction, channel):
        pid = self.next
        self.next += 1
        self.objs[pid] = {
            "id": pid,
            "type": "PipeWire:Interface:Port",
            "info": {"props": {"node.id": nid, "port.direction": direction, "audio.channel": channel}},
        }
        return pid

    def link(self, out_p, in_p):
        lid = self.next
        self.next += 1
        self.objs[lid] = {
            "id": lid,
            "type": "PipeWire:Interface:Link",
            "info": {"output-port-id": out_p, "input-port-id": in_p},
        }
        return lid


UNITY = {"volume": 1.0, "mute": False, "channelVolumes": [1.0] * 18}
# what a healthy node behind the limiter reports
PROVEN = dict(UNITY, params=["audioconvert.filter-graph.disable", True])


def build(m="j316", carrier=UNITY, linked=True):
    c = MACHINES[m]
    amps, sense = c["amps"], c["sense"]
    g = FakeGraph()
    voicing = g.node(f"effect_output.{m}-convolver")
    protect = g.node(sgs.PROTECT_INPUT, carrier)
    pout = g.node(f"sgv2.protect.{m}.out", PROVEN)
    spk = g.node(f"sgv2.speaker.{m}", PROVEN)
    sn = g.node(f"sgv2.sense.{m}", UNITY) if sense else None
    p = {
        "v": [g.port(voicing, "out", f"AUX{i}") for i in range(amps)],
        "pin": [g.port(protect, "in", f"AUX{i}") for i in range(amps + sense)],
        "pout": [g.port(pout, "out", f"AUX{i}") for i in range(amps)],
        "spk": [g.port(spk, "in", f"AUX{i}") for i in range(amps)],
        "sense": [g.port(sn, "out", f"AUX{i}") for i in range(sense)] if sense else [],
    }
    for i in range(amps):
        g.link(p["v"][i], p["pin"][i])
    if linked:
        for i in range(amps):
            g.link(p["pout"][i], p["spk"][i])
        for i in range(sense):
            g.link(p["sense"][i], p["pin"][amps + i])
    s = sgs.Session(m, c)
    # no persistent connection in the synthetic graphs: the unlinks are
    # pw-link -d (FastUnlink tests the connection)
    s.cli = None
    return g, p, s


class Checks(unittest.TestCase):
    def test_the_configured_graph_is_clean_on_every_machine(self):
        for m in MACHINES:
            g, _, s = build(m)
            self.assertEqual(s.check(g), (True, True), m)

    def test_missing_links_are_silence_not_a_fault(self):
        g, _, s = build(linked=False)
        self.assertEqual(s.check(g), (True, True))

    def test_a_foreign_link_into_the_amps_is_a_fault(self):
        g, p, s = build()
        g.link(p["v"][0], p["spk"][0])
        self.assertFalse(s.check(g)[0])

    def test_crossed_amp_channels_are_a_fault(self):
        g, p, s = build(linked=False)
        g.link(p["pout"][0], p["spk"][1])
        self.assertFalse(s.check(g)[0])

    def test_crossed_or_foreign_sense_is_a_fault(self):
        g, p, s = build(linked=False)
        g.link(p["sense"][0], p["pin"][7])
        self.assertFalse(s.check(g)[0])
        g, p, s = build(linked=False)
        g.link(p["v"][0], p["pin"][6])
        self.assertFalse(s.check(g)[0])

    def test_the_sense_feeding_anything_else_is_a_fault(self):
        g, p, s = build()
        other = g.node("some.recorder")
        g.link(p["sense"][0], g.port(other, "in", "AUX0"))
        self.assertFalse(s.check(g)[0])

    def test_a_second_voicing_into_the_program_is_protected_and_allowed(self):
        g, p, s = build()
        ab = g.node("effect_output.some-ab-sink")
        g.link(g.port(ab, "out", "AUX0"), p["pin"][0])
        self.assertTrue(s.check(g)[0])

    def test_a_crossed_program_link_or_the_sense_on_the_program_is_a_fault(self):
        g, p, s = build()
        ab = g.node("effect_output.some-ab-sink")
        g.link(g.port(ab, "out", "AUX1"), p["pin"][0])
        self.assertFalse(s.check(g)[0])
        g, p, s = build()
        g.link(p["sense"][0], p["pin"][0])
        self.assertFalse(s.check(g)[0])

    def test_the_carrier_must_be_unity_and_unmuted(self):
        for bad in (
            dict(UNITY, mute=True),
            dict(UNITY, volume=0.5),
            dict(UNITY, channelVolumes=[1.0] * 17 + [0.9]),
            {},
        ):
            g, _, s = build(carrier=bad)
            self.assertEqual(s.check(g), (True, False), bad)

    def test_a_gain_behind_the_protection_drops_the_carrier(self):
        behind = ("sgv2.protect.{}.out", "sgv2.speaker.{}")
        for m in MACHINES:
            for name in behind:
                g, _, s = build(m)
                amps = MACHINES[m]["amps"]
                unity = dict(PROVEN, channelVolumes=[1.0] * amps)
                for n in behind:
                    g.objs[g.node_id(n.format(m))]["info"]["params"] = {"Props": [unity]}
                self.assertEqual(s.check(g), (True, True), m)
                params = g.objs[g.node_id(name.format(m))]["info"]["params"]
                for bad in (
                    dict(unity, channelVolumes=[1.0] * (amps - 1) + [3.375]),
                    dict(unity, channelVolumes=[0.027] * amps),
                    dict(unity, volume=1.5),
                    dict(unity, mute=True),
                    dict(unity, softVolumes=[3.375] * amps),
                    dict(unity, softMute=True),
                    dict(unity, params=unity["params"] + ["channelmix.min-volume", 3.0]),
                    dict(unity, params=["audioconvert.filter-graph.disable", False]),
                    dict(unity, params=[]),
                ):
                    params["Props"] = [bad]
                    self.assertEqual(s.check(g), (True, False), (m, name, bad))
                params["Props"] = [unity]
                # what a healthy node reports (PipeWire 1.6.12)
                params["Props"] = [dict(unity, softMute=False, softVolumes=[1.0] * amps, params=[
                    "channelmix.disable", True, "channelmix.min-volume", 0.0, "channelmix.max-volume", 10.0,
                    "channelmix.lock-volumes", True, "audioconvert.filter-graph.disable", True,
                    "audioconvert.filter-graph", ""])]
                self.assertEqual(s.check(g), (True, True), m)

    def test_a_volume_not_reported_behind_the_protection_is_not_proven(self):
        for name in ("sgv2.protect.j316.out", "sgv2.speaker.j316"):
            g, _, s = build("j316")
            info = g.objs[g.node_id(name)]["info"]
            for params in ({}, {"Props": []}, {"Props": [{}]}, {"Props": [{"volume": 1.0, "mute": False}]}):
                info["params"] = params
                self.assertEqual(s.check(g), (True, False), (name, params))
            info["params"] = {"Props": [PROVEN]}
            self.assertEqual(s.check(g), (True, True), name)

    def test_a_missing_stage_fails_closed(self):
        g, _, s = build()
        del g.objs[g.node_id(f"sgv2.speaker.j316")]
        self.assertEqual(s.check(g), (False, False))

    def test_wanted_links_are_channel_for_channel(self):
        g, p, s = build(linked=False)
        want = s.wanted(g)
        amps = MACHINES["j316"]["amps"]
        self.assertEqual(want[:amps], list(zip(p["pout"], p["spk"])))
        self.assertEqual(want[amps:], list(zip(p["sense"], p["pin"][amps:])))

    def test_the_neo_has_no_sense_links(self):
        g, p, s = build("j700", linked=False)
        self.assertEqual(s.wanted(g), list(zip(p["pout"], p["spk"])))


class MachineFromReport(unittest.TestCase):
    """The helper's channel counts are the graph's: the self-check's machine
    description, not the record's sense map (an ATSP unit takes no sense)."""

    def _machine(self, m, report):
        import json
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "selfcheck.json")
            with open(path, "w") as f:
                json.dump(report, f)
            return sgs.machine(type("A", (), {"selfcheck": path, "machine": m})())

    def _report(self, m):
        c, w = gen.machine(m)
        # the record's sense count is the wiring's sense map (its sense ports)
        rec = {"key": m, "result": "pass", "card": c["card"], "amps": c["amps"], "sense": len(w[1])}
        return c, w, {"record": rec, "machine": c}

    def test_every_machine_links_its_amps_on_the_generated_graph(self):
        for m in MACHINES:
            c, _, report = self._report(m)
            got = self._machine(m, report)
            self.assertEqual((got["amps"], got["sense"]), (c["amps"], c["sense"]), m)
            g, p, _ = build(m, linked=False)
            s = sgs.Session(m, dict(c, **got))
            s.cli = None
            self.assertEqual(s.wanted(g)[:c["amps"]], list(zip(p["pout"], p["spk"])), m)

    def test_the_j473_sense_map_is_not_a_sense_node(self):
        c, w, report = self._report("j473")
        self.assertEqual((len(w[1]), c["sense"]), (2, 0))
        self.assertEqual(self._machine("j473", report)["sense"], 0)
        g, p, _ = build("j473", linked=False)
        s = sgs.Session("j473", dict(c, **self._machine("j473", report)))
        s.cli = None
        self.assertEqual(s.wanted(g), list(zip(p["pout"], p["spk"])))

    def test_a_report_without_a_machine_description_or_for_another_machine_exits(self):
        c, _, report = self._report("j473")
        with self.assertRaises(SystemExit):
            self._machine("j473", {"record": report["record"]})
        with self.assertRaises(SystemExit):
            self._machine("j473", dict(report, machine=dict(c, key="j413")))


class CarrierUnity(unittest.TestCase):
    def _patch_popen(self, poll_rc=0):
        ran = []

        class P:
            def __init__(self, argv):
                ran.append(argv)

            def poll(self):
                return poll_rc

        orig = sgs.subprocess.Popen
        sgs.subprocess.Popen = lambda argv, **kw: P(argv)
        return ran, orig

    def _run(self, props, m="j316", node="sgv2.speaker.j316"):
        g, _, s = build(m)
        nid = g.node_id(node)
        g.objs[nid]["info"].setdefault("params", {})["Props"] = [props] if props is not None else []
        ran, orig = self._patch_popen()
        try:
            started = s.pin_carrier_unity(g, now=10.0)
            again = s.pin_carrier_unity(g, now=10.5)
        finally:
            sgs.subprocess.Popen = orig
        return started, again, ran, nid

    def test_a_volume_on_the_amps_sink_is_put_back_to_unity(self):
        started, again, ran, spk = self._run({"volume": 1.0, "mute": False, "channelVolumes": [0.027] * 6})
        self.assertTrue(started)
        self.assertFalse(again)  # at most once a second
        self.assertEqual(len(ran), 1)
        self.assertEqual(ran[0][:4], ["pw-cli", "set-param", str(spk), "Props"])
        self.assertIn("channelVolumes: [ 1.0, 1.0, 1.0, 1.0, 1.0, 1.0 ]", ran[0][4])
        self.assertIn("mute: false", ran[0][4])

    def test_unity_or_unknown_amps_volume_is_left_alone(self):
        for props in ({"volume": 1.0, "mute": False, "channelVolumes": [1.0] * 6}, {}, None):
            started, _, ran, _ = self._run(props)
            self.assertFalse(started, props)
            self.assertEqual(ran, [], props)

    def test_protect_input_muted_resets_all_channels_and_restores_carrier(self):
        # Live J616C failure: RawSpeakers (6 program + 12 sense = 18 channels)
        # stuck muted at channelVolumes=[0.0]*18 while voicing is unmuted.
        g, _, s = build("j616")
        protect = g.node_id(sgs.PROTECT_INPUT)
        g.objs[protect]["info"]["params"] = {
            "Props": [{"volume": 1.0, "mute": True, "channelVolumes": [0.0] * 18}]
        }
        self.assertEqual(s.check(g), (True, False))
        ran, orig = self._patch_popen()
        try:
            self.assertTrue(s.pin_carrier_unity(g, now=10.0))
            # Grant stays withheld until PipeWire actually reports unity.
            self.assertEqual(s.check(g), (True, False))
            self.assertEqual(len(ran), 1)
            self.assertEqual(ran[0][:4], ["pw-cli", "set-param", str(protect), "Props"])
            expected_vols = ", ".join(["1.0"] * 18)
            self.assertEqual(ran[0][4], f"{{ mute: false, volume: 1.0, channelVolumes: [ {expected_vols} ] }}")
            # Rate-limited within 1 s, retried once 1 s has elapsed.
            self.assertFalse(s.pin_carrier_unity(g, now=10.5))
            self.assertEqual(len(ran), 1)
            self.assertTrue(s.pin_carrier_unity(g, now=11.0))
            self.assertEqual(len(ran), 2)
            # Once PipeWire applies unity, carrier returns to 1 and no reset runs.
            g.objs[protect]["info"]["params"] = {
                "Props": [{"volume": 1.0, "mute": False, "channelVolumes": [1.0] * 18}]
            }
            self.assertEqual(s.check(g), (True, True))
            self.assertFalse(s.pin_carrier_unity(g, now=12.5))
            self.assertEqual(len(ran), 2)
        finally:
            sgs.subprocess.Popen = orig

    def test_sense_and_protect_output_reset_with_own_channel_counts(self):
        g, _, s = build("j616")
        sense = g.node_id("sgv2.sense.j616")
        pout = g.node_id("sgv2.protect.j616.out")
        g.objs[sense]["info"]["params"] = {
            "Props": [{"volume": 1.0, "mute": True, "channelVolumes": [0.0] * 12}]
        }
        g.objs[pout]["info"]["params"] = {
            "Props": [dict(PROVEN, channelVolumes=[1.0] * 6, softMute=True)]
        }
        self.assertEqual(s.check(g), (True, False))
        ran, orig = self._patch_popen()
        try:
            # Independent per-node rate limits: both nodes reset on the same tick.
            self.assertTrue(s.pin_carrier_unity(g, now=10.0))
            self.assertEqual(len(ran), 2)
            by_id = {cmd[2]: cmd[4] for cmd in ran}
            self.assertEqual(by_id[str(sense)], f"{{ mute: false, volume: 1.0, channelVolumes: [ {', '.join(['1.0'] * 12)} ] }}")
            self.assertEqual(by_id[str(pout)], f"{{ mute: false, volume: 1.0, channelVolumes: [ {', '.join(['1.0'] * 6)} ] }}")
            self.assertFalse(s.pin_carrier_unity(g, now=10.5))
            # Filter-graph misconfiguration behind the limiter cannot be fixed by
            # a volume reset: carrier stays False without spamming pw-cli.
            g.objs[sense]["info"]["params"] = {"Props": [dict(UNITY, channelVolumes=[1.0] * 12)]}
            g.objs[pout]["info"]["params"] = {
                "Props": [dict(PROVEN, channelVolumes=[1.0] * 6, params=["audioconvert.filter-graph.disable", False])]
            }
            self.assertEqual(s.check(g), (True, False))
            self.assertFalse(s.pin_carrier_unity(g, now=12.0))
            self.assertEqual(len(ran), 2)
        finally:
            sgs.subprocess.Popen = orig

    def test_missing_recreated_or_inflight_carrier_nodes_are_safe(self):
        # Machine without sense (j700): protect input uses self.amps channels.
        g, _, s = build("j700")
        protect = g.node_id(sgs.PROTECT_INPUT)
        amps = MACHINES["j700"]["amps"]
        g.objs[protect]["info"]["params"] = {"Props": [{"volume": 0.5, "mute": False}]}
        ran, orig = self._patch_popen(poll_rc=None)
        try:
            self.assertTrue(s.pin_carrier_unity(g, now=0.0))
            self.assertEqual(len(ran), 1)
            self.assertEqual(ran[0][4], f"{{ mute: false, volume: 1.0, channelVolumes: [ {', '.join(['1.0'] * amps)} ] }}")
            # Still in flight after 1 s: do not spawn a duplicate.
            self.assertFalse(s.pin_carrier_unity(g, now=2.0))
            self.assertEqual(len(ran), 1)
            # Disappearing node does not crash and clears its rate-limit slot.
            del g.objs[protect]
            self.assertFalse(s.pin_carrier_unity(g, now=2.1))
            self.assertEqual(s.last_unity, {})
            # Recreated node with a new id resets immediately without waiting 1 s.
            new_protect = g.node(sgs.PROTECT_INPUT, props={"volume": 1.0, "mute": True, "channelVolumes": [0.0] * amps})
            self.assertTrue(s.pin_carrier_unity(g, now=2.2))
            self.assertEqual(len(ran), 2)
            self.assertEqual(ran[1][:4], ["pw-cli", "set-param", str(new_protect), "Props"])
        finally:
            sgs.subprocess.Popen = orig


class VoicingVolume(unittest.TestCase):
    """The voicing sink's volume: WirePlumber's restore, our store, first start."""

    def setUp(self):
        import tempfile

        self.tmp = tempfile.TemporaryDirectory()
        self.old_env = os.environ.get("XDG_STATE_HOME")
        os.environ["XDG_STATE_HOME"] = self.tmp.name
        self.ran = []
        ran = self.ran

        class P:
            def __init__(self, argv):
                ran.append(argv)

            def poll(self):
                return 0

        self.orig = sgs.subprocess.Popen
        sgs.subprocess.Popen = lambda argv, **kw: P(argv)

    def tearDown(self):
        sgs.subprocess.Popen = self.orig
        if self.old_env is None:
            os.environ.pop("XDG_STATE_HOME", None)
        else:
            os.environ["XDG_STATE_HOME"] = self.old_env
        self.tmp.cleanup()

    def sink(self, g, vols, mute=False, control=None):
        nid = g.node_id("sgv2.voicing.j413")
        if nid is None:
            nid = g.node("sgv2.voicing.j413")
        self.set(g, nid, vols, mute, control)
        return nid

    @staticmethod
    def set(g, nid, vols, mute=False, control=None):
        props = [{"volume": 1.0, "mute": mute, "channelVolumes": list(vols), "softVolumes": [1.0] * len(vols)}]
        if control is not None:
            props.append({"params": ["voicing:volume", control, "voicing:volume_db", 1.0]})
        g.objs[nid]["info"]["params"] = {"Props": props}

    def session(self):
        g, _, _ = build("j413")
        return g, sgs.Session("j413", MACHINES["j413"])

    def test_first_start_with_nothing_stored_is_30_percent_not_100(self):
        g, s = self.session()
        nid = self.sink(g, [1.0, 1.0], control=1.0)
        # WirePlumber's own restore gets the grace first
        self.assertIsNone(s.keep_voicing_volume(g, 0.0))
        self.assertEqual(self.ran, [])
        self.assertEqual(s.keep_voicing_volume(g, 1.0), "restore")
        self.assertEqual(self.ran[-1][:4], ["pw-cli", "set-param", str(nid), "Props"])
        self.assertIn("channelVolumes: [ 0.027, 0.027 ]", self.ran[-1][4])
        self.assertIn("mute: false", self.ran[-1][4])
        # not stored until the sink has taken it
        self.assertFalse(os.path.exists(s.volume_file))
        self.set(g, nid, [0.027, 0.027], control=0.3)
        self.assertIsNone(s.keep_voicing_volume(g, 1.1))
        with open(s.volume_file) as f:
            self.assertEqual(sgs.json.load(f), {"channelVolumes": [0.027, 0.027], "mute": False})

    def test_a_stored_volume_is_restored_on_every_new_sink(self):
        g, s = self.session()
        os.makedirs(os.path.dirname(s.volume_file))
        with open(s.volume_file, "w") as f:
            sgs.json.dump({"channelVolumes": [0.008, 0.008], "mute": True}, f)
        nid = self.sink(g, [1.0, 1.0], control=1.0)
        self.assertIsNone(s.keep_voicing_volume(g, 0.0))
        self.assertEqual(s.keep_voicing_volume(g, 1.0), "restore")
        self.assertIn("mute: true, channelVolumes: [ 0.008, 0.008 ]", self.ran[-1][4])
        # retried if the sink has not taken it, not before the retry time
        self.assertIsNone(s.keep_voicing_volume(g, 2.0))
        self.assertEqual(s.keep_voicing_volume(g, 3.5), "restore")
        # a new sink (graph restart) is restored again
        del g.objs[nid]
        g.next += 1
        nid2 = self.sink(g, [1.0, 1.0], control=1.0)
        self.assertNotEqual(nid, nid2)
        self.assertIsNone(s.keep_voicing_volume(g, 4.0))
        self.assertEqual(s.keep_voicing_volume(g, 5.0), "restore")
        self.assertEqual(self.ran[-1][2], str(nid2))

    def test_a_volume_wireplumber_restored_is_kept_and_stored(self):
        g, s = self.session()
        os.makedirs(os.path.dirname(s.volume_file))
        with open(s.volume_file, "w") as f:
            sgs.json.dump({"channelVolumes": [0.5, 0.5], "mute": False}, f)
        nid = self.sink(g, [1.0, 1.0], control=1.0)
        self.assertIsNone(s.keep_voicing_volume(g, 0.0))
        # WirePlumber's record (any key) lands within the grace: muted at 0
        self.set(g, nid, [0.0, 0.0], mute=True, control=0.0)
        self.assertIsNone(s.keep_voicing_volume(g, 0.5))
        self.assertIsNone(s.keep_voicing_volume(g, 3.0))
        self.assertEqual(self.ran, [])
        with open(s.volume_file) as f:
            self.assertEqual(sgs.json.load(f), {"channelVolumes": [0.0, 0.0], "mute": True})

    def test_a_bad_record_is_ignored(self):
        g, s = self.session()
        os.makedirs(os.path.dirname(s.volume_file))
        for rec in ({"channelVolumes": [2.0, 2.0]}, {"channelVolumes": []}, {"channelVolumes": [0.1, -0.1]},
                    {"channelVolumes": [0.1, True]}, {"channelVolumes": [0.1, 0.1], "mute": 1}, []):
            with open(s.volume_file, "w") as f:
                sgs.json.dump(rec, f)
            self.assertIsNone(s.load_volume(2), rec)

    def restore_across_widths(self, stored, mute, width):
        """The volume a new `width`-channel sink gets from a record stored
        by the other variant of the speaker sink (speakerguardd#355)."""
        g, s = self.session()
        os.makedirs(os.path.dirname(s.volume_file), exist_ok=True)
        with open(s.volume_file, "w") as f:
            sgs.json.dump({"channelVolumes": stored, "mute": mute}, f)
        self.sink(g, [1.0] * width, control=1.0)
        self.assertIsNone(s.keep_voicing_volume(g, 0.0))
        self.assertEqual(s.keep_voicing_volume(g, 1.0), "restore")
        return self.ran[-1][4]

    def test_a_stereo_record_carries_to_the_spatial_sink_and_back(self):
        eight = ", ".join(["0.001"] * 8)
        # muted and below the first-start volume: stays muted and low
        self.assertEqual(self.restore_across_widths([0.001, 0.001], True, 8),
                         f"{{ mute: true, channelVolumes: [ {eight} ] }}")
        # above the first-start volume: stays where it was
        self.assertEqual(self.restore_across_widths([0.6, 0.6], False, 8),
                         "{ mute: false, channelVolumes: [ " + ", ".join(["0.6"] * 8) + " ] }")
        # 12 -> 8 (upgrade from legacy 7.1.4 record): highest channel, mute kept
        self.assertEqual(self.restore_across_widths([0.2] * 11 + [0.4], True, 8),
                         "{ mute: true, channelVolumes: [ " + ", ".join(["0.4"] * 8) + " ] }")
        # 8 -> 2 (blob refused, downgrade): the highest channel, mute kept
        self.assertEqual(self.restore_across_widths([0.2] * 7 + [0.3], True, 2),
                         "{ mute: true, channelVolumes: [ 0.3, 0.3 ] }")
        self.assertEqual(self.restore_across_widths([0.001] * 8, False, 2),
                         "{ mute: false, channelVolumes: [ 0.001, 0.001 ] }")
        for rec in self.ran:
            self.assertNotIn(str(sgs.FIRST_START_VOLUME), rec[4])

    def test_user_changes_are_stored(self):
        g, s = self.session()
        nid = self.sink(g, [1.0, 1.0], control=1.0)
        s.keep_voicing_volume(g, 0.0)
        s.keep_voicing_volume(g, 1.0)
        self.set(g, nid, [0.027, 0.027], control=0.3)
        s.keep_voicing_volume(g, 1.1)
        self.set(g, nid, [0.125, 0.125], mute=True, control=0.0)
        self.assertIsNone(s.keep_voicing_volume(g, 1.2))
        with open(s.volume_file) as f:
            self.assertEqual(sgs.json.load(f), {"channelVolumes": [0.125, 0.125], "mute": True})

    def test_no_generated_sink_or_no_volume_is_left_alone(self):
        g, s = self.session()
        self.assertIsNone(s.keep_voicing_volume(g, 0.0))
        g.node("sgv2.voicing.j413")
        self.assertIsNone(s.keep_voicing_volume(g, 0.0))
        self.assertEqual(self.ran, [])


class DefaultSink(unittest.TestCase):
    """The voicing sink becomes the chosen default sink when nothing usable
    is chosen (7); internal nodes are never selectable sinks."""

    def setUp(self):
        import tempfile

        self.tmp = tempfile.TemporaryDirectory()
        self.old_env = os.environ.get("XDG_STATE_HOME")
        os.environ["XDG_STATE_HOME"] = self.tmp.name
        self.ran = []
        ran = self.ran

        class P:
            def __init__(self, argv):
                ran.append(argv)

            def poll(self):
                return 0

        self.orig = sgs.subprocess.Popen
        sgs.subprocess.Popen = lambda argv, **kw: P(argv)

    def tearDown(self):
        sgs.subprocess.Popen = self.orig
        if self.old_env is None:
            os.environ.pop("XDG_STATE_HOME", None)
        else:
            os.environ["XDG_STATE_HOME"] = self.old_env
        self.tmp.cleanup()

    M = "j616"

    def graph(self, configured=None, voicing=True, ports=True):
        g, _, _ = build(self.M)
        s = sgs.Session(self.M, MACHINES[self.M])
        s.cli = None
        if voicing:
            nid = g.node(f"sgv2.voicing.{self.M}")
            g.objs[nid]["info"]["props"]["media.class"] = "Audio/Sink"
            if ports:
                g.port(nid, "in", "FL")
                g.port(nid, "in", "FR")
        self.meta(g, configured)
        return g, s

    @staticmethod
    def meta(g, configured):
        entries = [{"subject": 0, "key": "default.audio.source", "type": "Spa:String:JSON",
                    "value": {"name": "sgv2.mic.j616"}}]
        if configured is not None:
            entries.append({"subject": 0, "key": "default.configured.audio.sink", "type": "Spa:String:JSON",
                            "value": {"name": configured}})
        g.objs[90] = {"id": 90, "type": "PipeWire:Interface:Metadata",
                      "props": {"metadata.name": "default"}, "metadata": entries}

    def asked(self):
        return [a for a in self.ran if a[:1] == ["pw-metadata"]]

    def expect_asked(self, g, s, now=5.0):
        self.assertIsNone(s.keep_default_sink(g, 0.0))  # first seen: grace
        self.assertEqual(s.keep_default_sink(g, now), "default")
        self.assertEqual(self.asked()[-1], ["pw-metadata", "-n", "default", "0", "default.configured.audio.sink",
                                            '{"name": "sgv2.voicing.j616"}', "Spa:String:JSON"])

    def expect_left(self, g, s):
        self.assertIsNone(s.keep_default_sink(g, 0.0))
        self.assertIsNone(s.keep_default_sink(g, 10.0))
        self.assertEqual(self.asked(), [])

    def test_the_debian_case_raw_speakers_chosen_before_v2(self):
        # chosen before v2 took over: the raw speaker PCM, whose name the
        # protect stage's input now has (an internal sink)
        g, s = self.graph("alsa_output.platform-sound.RawSpeakers")
        protect = g.node_id(sgs.PROTECT_INPUT)
        g.objs[protect]["info"]["props"]["media.class"] = "Audio/Sink/Internal"
        self.expect_asked(g, s)

    def test_a_replaced_speaker_path_that_is_gone(self):
        for name in ("alsa_output.platform-sound.RawSpeakers",
                     "alsa_output.platform-sound.HiFi__Speaker__sink",
                     "audio_effect.j616-convolver", "audio_effect.j616-macos-dsp",
                     "sgv2.hold.j616", "sgv2.speaker.j616"):
            with self.subTest(name=name):
                self.ran.clear()
                g, s = self.graph(name)
                self.expect_asked(g, s)

    def test_a_chosen_internal_node_is_not_a_sink(self):
        g, s = self.graph("some.filter.input")
        nid = g.node("some.filter.input")
        g.objs[nid]["info"]["props"]["media.class"] = "Audio/Sink/Internal"
        self.expect_asked(g, s)

    def test_nothing_chosen_on_first_provisioning(self):
        g, s = self.graph(None)
        self.expect_asked(g, s)
        # it shows up: remembered, never asked again
        self.meta(g, "sgv2.voicing.j616")
        self.assertIsNone(s.keep_default_sink(g, 20.0))
        self.assertTrue(os.path.exists(s.default_file))
        # the user clears the choice later: left so
        self.meta(g, None)
        self.assertIsNone(s.keep_default_sink(g, 40.0))
        self.assertEqual(len(self.asked()), 1)
        # also for the next session of the same user
        g2, s2 = self.graph(None)
        self.ran.clear()
        self.expect_left(g2, s2)

    def test_a_user_choice_is_left_alone_present_or_not(self):
        for name in ("alsa_output.platform-audio-controller-1.HiFi__HDMI1__sink",
                     "bluez_output.00_11_22_33_44_55.1",
                     "alsa_output.platform-sound-jack.HiFi__Headphones__sink",
                     "alsa_output.usb-DisplayLink_Plugable_UD-ULTC4K-02.iec958-stereo"):
            with self.subTest(name=name):
                self.ran.clear()
                g, s = self.graph(name)
                if "HDMI" in name:
                    nid = g.node(name)
                    g.objs[nid]["info"]["props"]["media.class"] = "Audio/Sink"
                self.expect_left(g, s)

    def test_already_the_voicing(self):
        g, s = self.graph("sgv2.voicing.j616")
        self.expect_left(g, s)
        self.assertTrue(os.path.exists(s.default_file))

    def test_waits_for_the_sink_and_its_ports_and_the_grace(self):
        g, s = self.graph("alsa_output.platform-sound.RawSpeakers", voicing=False)
        self.assertIsNone(s.keep_default_sink(g, 10.0))
        g, s = self.graph("alsa_output.platform-sound.RawSpeakers", ports=False)
        self.assertIsNone(s.keep_default_sink(g, 0.0))
        self.assertIsNone(s.keep_default_sink(g, 10.0))
        self.assertEqual(self.asked(), [])
        g, s = self.graph("alsa_output.platform-sound.RawSpeakers")
        self.assertIsNone(s.keep_default_sink(g, 0.0))
        self.assertIsNone(s.keep_default_sink(g, sgs.DEFAULT_GRACE_S - 0.1))
        self.assertEqual(s.keep_default_sink(g, sgs.DEFAULT_GRACE_S), "default")

    def test_retries_at_most_every_retry_period(self):
        g, s = self.graph(None)
        self.expect_asked(g, s, now=5.0)
        s.pending.clear()
        self.assertIsNone(s.keep_default_sink(g, 5.0 + sgs.DEFAULT_RETRY_S - 0.1))
        self.assertEqual(s.keep_default_sink(g, 5.0 + sgs.DEFAULT_RETRY_S), "default")
        self.assertEqual(len(self.asked()), 2)

    def test_no_default_metadata_yet_counts_as_nothing_chosen(self):
        g, s = self.graph(None)
        del g.objs[90]
        self.expect_asked(g, s)

    def test_metadata_from_the_monitor(self):
        # pw-dump --monitor: the first dump lists every entry, an update only
        # what changed, a null value removes the entry
        g = FakeGraph()
        g._metadata({"id": 35, "type": "PipeWire:Interface:Metadata", "props": {"metadata.name": "default"},
                     "metadata": [{"subject": 0, "key": "default.configured.audio.sink",
                                   "type": "Spa:String:JSON", "value": {"name": "a"}},
                                  {"subject": 0, "key": "default.audio.sink",
                                   "type": "Spa:String:JSON", "value": {"name": "a"}}]})
        self.assertEqual(g.metadata("default", "default.configured.audio.sink"), {"name": "a"})
        g._metadata({"id": 35, "type": "PipeWire:Interface:Metadata", "props": {"metadata.name": "default"},
                     "metadata": [{"subject": 0, "key": "default.configured.audio.sink",
                                   "type": "Spa:String:JSON", "value": {"name": "b"}}]})
        self.assertEqual(g.metadata("default", "default.configured.audio.sink"), {"name": "b"})
        self.assertEqual(g.metadata("default", "default.audio.sink"), {"name": "a"})
        g._metadata({"id": 35, "metadata": [{"subject": 0, "key": "default.audio.sink", "value": None}]})
        self.assertIsNone(g.metadata("default", "default.audio.sink"))
        self.assertIsNone(g.metadata("settings", "default.audio.sink"))

    def test_pump_keeps_metadata_objects(self):
        # a Metadata object has no "info": it must not be taken for a removal
        r, w = os.pipe()
        g = sgs.Graph.__new__(sgs.Graph)

        class Proc:
            stdout = os.fdopen(r, "rb")

        g.proc = Proc()
        os.set_blocking(r, False)
        g.buf, g.dec, g.objs, g.gen, g._memo = "", json.JSONDecoder(), {}, 0, {}
        first = [{"id": 35, "type": "PipeWire:Interface:Metadata", "version": 3,
                  "props": {"metadata.name": "default"},
                  "metadata": [{"subject": 0, "key": "default.configured.audio.sink",
                                "type": "Spa:String:JSON", "value": {"name": "x.y"}}]},
                 {"id": 50, "type": "PipeWire:Interface:Node", "info": {"props": {"node.name": "n"}}}]
        os.write(w, json.dumps(first).encode())
        g.pump(0.5)
        self.assertEqual(g.metadata("default", "default.configured.audio.sink"), {"name": "x.y"})
        os.write(w, json.dumps([{"id": 50, "info": None}]).encode())
        g.pump(0.5)
        self.assertNotIn(50, g.objs)
        self.assertEqual(g.metadata("default", "default.configured.audio.sink"), {"name": "x.y"})
        os.close(w)
        Proc.stdout.close()


class InternalNodesNotSelectable(unittest.TestCase):
    """Every node of the generated speaker graph but the voicing sink is
    Audio/Sink/Internal, Audio/Source/Internal or a stream: WirePlumber never
    offers it as a default (its candidates are Audio/Sink and Audio/Duplex)
    and PulseAudio clients never list it. The voicing is the one Audio/Sink,
    at priority.session 1000, above every internal speaker node (0)."""

    SELECTABLE = ("Audio/Sink", "Audio/Duplex", "Audio/Source", "Audio/Source/Virtual")

    @staticmethod
    def nodes(text):
        """{node.name: (media.class, priority.session)} of the conf's nodes:
        each node.name with the properties up to the next node.name."""
        out = {}
        parts = re.split(r'(?=\bnode\.name\s*=)', text)
        for blk in parts[1:]:
            name = re.match(r'node\.name\s*=\s*"([^"]+)"', blk)
            cls = re.search(r'media\.class\s*=\s*"?([A-Za-z/]+)"?', blk)
            prio = re.search(r"priority\.session\s*=\s*(\d+)", blk)
            if name:
                out[name.group(1)] = (cls.group(1) if cls else None, int(prio.group(1)) if prio else None)
        return out

    def test_only_the_voicing_is_a_selectable_speaker_sink(self):
        for m in MACHINES:
            for pre in (True, False):
                with self.subTest(m=m, voicing_pre=pre):
                    nodes = self.nodes(gen.pipewire_conf(m, *voiced(m), voicing_pre=pre))
                    for internal in (f"sgv2.speaker.{m}", f"sgv2.hold.{m}", sgs.PROTECT_INPUT):
                        self.assertIn(internal, nodes)
                        cls, prio = nodes[internal]
                        self.assertTrue(cls and cls.endswith("/Internal"), f"{internal}: {cls}")
                        self.assertNotIn(cls, self.SELECTABLE)
                        self.assertEqual(prio, 0, f"{internal} priority.session")
                    sense = nodes.get(f"sgv2.sense.{m}")
                    if sense is not None:
                        self.assertEqual(sense[0], "Audio/Source/Internal")
                    voicing = f"sgv2.voicing.{m}"
                    if pre:
                        self.assertEqual(nodes[voicing], ("Audio/Sink", 1000))
                    sinks = [n for n, (cls, _) in nodes.items() if cls in self.SELECTABLE]
                    self.assertEqual(sinks, [voicing] if pre else [])


class Stop(unittest.TestCase):
    def test_stopping_unlinks_the_amps_and_the_sense_within_its_bound(self):
        import time

        g, p, s = build("j616")
        c = MACHINES["j616"]
        ran = []

        class Slow:
            def __init__(self, argv):
                ran.append(argv)
                self.t = time.monotonic()
                self.killed = False

            def poll(self):
                return -9 if self.killed else None

            def wait(self, timeout):
                if timeout < 5:
                    raise sgs.subprocess.TimeoutExpired("pw-link", timeout)

            def kill(self):
                self.killed = True

        orig = sgs.subprocess.Popen
        sgs.subprocess.Popen = lambda argv, **kw: Slow(argv)
        try:
            t0 = time.monotonic()
            s.unlink_all(g, 0.2)
            took = time.monotonic() - t0
        finally:
            sgs.subprocess.Popen = orig
        # every amp link and every sense link, nothing else (the voicing stays)
        self.assertEqual(len(ran), c["amps"] + c["sense"], ran)
        self.assertTrue(all(a[:2] == ["pw-link", "-d"] for a in ran), ran)
        # bounded: a pw-link that does not finish is killed, not waited for
        self.assertLess(took, 1.0)
        self.assertEqual(s.pending, {})


class FastUnlink(unittest.TestCase):
    """A withdrawal's unlinks go through one persistent PipeWire connection,
    not a pw-link client per link (speakerguardd#86)."""

    class Cli:
        def __init__(self, ok=True):
            self.lines, self.ok = [], ok

        def send(self, line):
            self.lines.append(line)
            return self.ok

        def close(self):
            pass

    def withdrawn(self, ok=True):
        g, p, s = build("j316")
        c = MACHINES["j316"]
        s.cli = self.Cli(ok)
        ran = []

        class P:
            def __init__(self, argv):
                ran.append(argv)

            def poll(self):
                return None

        orig = sgs.subprocess.Popen
        sgs.subprocess.Popen = lambda argv, **kw: P(argv)
        self.addCleanup(setattr, sgs.subprocess, "Popen", orig)
        return g, s, c, ran

    def test_a_withdrawal_destroys_every_amp_and_sense_link_through_the_connection(self):
        g, s, c, ran = self.withdrawn()
        s.reconcile(g, False)
        self.assertEqual(len(s.cli.lines), c["amps"] + c["sense"], s.cli.lines)
        self.assertTrue(all(line.startswith("destroy ") for line in s.cli.lines))
        self.assertEqual(ran, [], "no pw-link client when the connection took it")
        # asked once: the next period does not ask again
        s.reconcile(g, False)
        self.assertEqual(len(s.cli.lines), c["amps"] + c["sense"])
        self.assertEqual(ran, [])

    def test_a_link_that_outlives_the_retry_bound_goes_with_pw_link(self):
        g, s, c, ran = self.withdrawn()
        s.reconcile(g, False)
        for k in s.unlink_sent:
            s.unlink_sent[k] -= sgs.UNLINK_RETRY_S
        s.reconcile(g, False)
        self.assertEqual(len(ran), c["amps"] + c["sense"])
        self.assertTrue(all(a[:2] == ["pw-link", "-d"] for a in ran), ran)

    def test_a_failed_write_falls_back_to_pw_link_at_once(self):
        g, s, c, ran = self.withdrawn(ok=False)
        s.reconcile(g, False)
        self.assertEqual(len(ran), c["amps"] + c["sense"])
        self.assertTrue(all(a[:2] == ["pw-link", "-d"] for a in ran), ran)

    def test_links_that_are_gone_are_forgotten(self):
        g, s, c, ran = self.withdrawn()
        s.reconcile(g, False)
        for lid in list(s.unlink_sent):
            del g.objs[lid]
        s.reconcile(g, False)
        self.assertEqual(s.unlink_sent, {})

    def test_the_connection_writes_whole_lines_and_restarts_a_dead_one(self):
        import tempfile

        with tempfile.TemporaryDirectory() as d:
            out = os.path.join(d, "out")
            cli = sgs.PwCli(["sh", "-c", f"cat >> {out}"])
            self.assertTrue(cli.send("destroy 41"))
            import time

            for _ in range(500):
                if os.path.exists(out) and open(out).read():
                    break
                time.sleep(0.01)
            # a dead connection is started again (a command it had not read
            # is lost; UNLINK_RETRY_S covers that)
            cli.proc.kill()
            cli.proc.wait()
            self.assertTrue(cli.send("destroy 42"))
            cli.proc.stdin.close()
            cli.proc.wait(5)
            self.assertEqual(open(out).read(), "destroy 41\ndestroy 42\n")
        self.assertFalse(sgs.PwCli(["/nonexistent/pw-cli"]).send("destroy 1"))

    def test_the_connection_is_opened_before_it_is_needed(self):
        cli = sgs.PwCli(["sleep", "30"])
        self.assertIsNone(cli.proc)
        cli.ensure()
        self.assertIsNotNone(cli.proc)
        first = cli.proc
        cli.ensure()
        self.assertIs(cli.proc, first, "a live connection is kept")
        first.kill()
        first.wait()
        cli.ensure()
        self.assertIsNot(cli.proc, first, "a dead one is started again")
        cli.close()


class Idle(unittest.TestCase):
    """The speakers are wanted only while a client stream runs into the
    protect stage; otherwise the amps and the sense are unlinked and
    suspended, and the report asks for no grant."""

    def voiced(self, m="j316", state="running"):
        """The configured graph with the generated voicing (a filter-chain
        pair: its sink and its output share a link group) and one client
        playing into the voicing's sink."""
        g, p, s = build(m, linked=True)
        amps = MACHINES[m]["amps"]
        # the build's plain voicing out is replaced by the pair
        for lid, o, i in g.links():
            if o in p["v"]:
                del g.objs[lid]
        vin = g.node(f"sgv2.voicing.{m}", state="running", group="filter-chain-1-32")
        vout = g.node(f"sgv2.voicing.{m}.out", state="running", group="filter-chain-1-32")
        vin_p = [g.port(vin, "in", ch) for ch in ("FL", "FR")]
        vout_p = [g.port(vout, "out", f"AUX{i}") for i in range(amps)]
        for i in range(amps):
            g.link(vout_p[i], p["pin"][i])
        app = g.node("Firefox", state=state)
        app_p = [g.port(app, "out", ch) for ch in ("FL", "FR")]
        for a, b in zip(app_p, vin_p):
            g.link(a, b)
        return g, p, s, app, vin

    def test_a_client_through_the_voicing_is_found_and_plays_while_running(self):
        g, _, s, app, vin = self.voiced()
        self.assertEqual(s.clients(g), {app})
        self.assertTrue(s.playing(g))
        for st in ("idle", "suspended", "paused", None):
            g.objs[app]["info"]["state"] = st
            self.assertFalse(s.playing(g), st)

    def test_the_stage_itself_the_sense_and_the_amps_are_never_clients(self):
        # no client at all: the voicing pair and the sense run, nothing plays
        g, _, s, app, _ = self.voiced()
        for lid, o, i in g.links():
            if (g.objs.get(o) or {}).get("info", {}).get("props", {}).get("node.id") == app:
                del g.objs[lid]
        self.assertEqual(s.clients(g), set())
        self.assertFalse(s.playing(g))

    def test_a_client_straight_into_the_protect_stage_counts(self):
        g, p, s = build(linked=True)
        ab = g.node("effect_output.some-ab-sink", state="running")
        g.link(g.port(ab, "out", "AUX0"), p["pin"][0])
        self.assertIn(ab, s.clients(g))
        self.assertTrue(s.playing(g))

    def test_a_recorder_of_the_voicing_is_not_a_client(self):
        g, _, s, app, vin = self.voiced(state="idle")
        rec = g.node("recorder", state="running")
        g.link(g.port(vin, "out", "FL"), g.port(rec, "in", "FL"))
        self.assertNotIn(rec, s.clients(g))
        self.assertFalse(s.playing(g))

    def test_the_speakers_stay_wanted_for_the_hold_after_the_last_stream(self):
        g, _, s, app, _ = self.voiced()
        self.assertTrue(s.want(g, 100.0))
        g.objs[app]["info"]["state"] = "idle"
        self.assertTrue(s.want(g, 100.0 + sgs.IDLE_HOLD_S - 0.01))
        self.assertFalse(s.want(g, 100.0 + sgs.IDLE_HOLD_S))
        # a fresh helper with nothing playing never wants them
        g2, _, s2, app2, _ = self.voiced(state="idle")
        self.assertFalse(s2.want(g2, 1.0))

    def test_the_first_link_after_idle_is_not_rate_limited(self):
        g, _, s, app, _ = self.voiced(state="idle")
        s.want(g, 1.0)
        s.last_try = 0.9
        g.objs[app]["info"]["state"] = "running"
        self.assertTrue(s.want(g, 1.1))
        self.assertLess(s.last_try, 0.0)

    def test_play_ends_only_once_the_pcms_are_suspended_or_after_the_bound(self):
        g, _, s, app, _ = self.voiced()
        spk, sense = g.node_id("sgv2.speaker.j316"), g.node_id("sgv2.sense.j316")
        for n in (spk, sense):
            g.objs[n]["info"]["state"] = "running"
        s.want(g, 10.0)
        g.objs[app]["info"]["state"] = "idle"
        t = 10.0 + sgs.IDLE_HOLD_S
        self.assertFalse(s.want(g, t))
        # still linked: the grant stays while the helper takes them down
        self.assertTrue(s.play_report(g, False, t))
        for lid, o, i in g.links():
            if (g.objs.get(i) or {}).get("info", {}).get("props", {}).get("node.id") == spk:
                del g.objs[lid]
        self.assertTrue(s.play_report(g, False, t + 0.1))
        for n in (spk, sense):
            g.objs[n]["info"]["state"] = "suspended"
        self.assertFalse(s.play_report(g, False, t + 0.2))
        # a node that never suspends does not hold the grant past the bound
        g.objs[spk]["info"]["state"] = "idle"
        self.assertTrue(s.play_report(g, False, t + 0.3))
        self.assertFalse(s.play_report(g, False, t + sgs.TEARDOWN_S))
        self.assertTrue(s.play_report(g, True, t + sgs.TEARDOWN_S))
        # a helper that starts with nothing playing asks for no grant at all
        g, _, s, _, _ = self.voiced(state="idle")
        for n in (g.node_id("sgv2.speaker.j316"), g.node_id("sgv2.sense.j316")):
            g.objs[n]["info"]["state"] = "idle"
        self.assertFalse(s.want(g, 1.0))
        self.assertFalse(s.play_report(g, False, 1.0))

    def _reconcile(self, g, s, granted, play):
        ran = []

        class P:
            def __init__(self, argv):
                ran.append(argv)

            def poll(self):
                return 0

        orig = sgs.subprocess.Popen
        sgs.subprocess.Popen = lambda argv, **kw: P(argv)
        try:
            s.reconcile(g, granted, play)
        finally:
            sgs.subprocess.Popen = orig
        return ran

    def test_granted_but_idle_unlinks_the_amps_and_the_sense_then_suspends_them(self):
        c = MACHINES["j616"]
        g, p, s = build("j616", linked=True)
        ran = self._reconcile(g, s, True, False)
        self.assertEqual(len(ran), c["amps"] + c["sense"], ran)
        self.assertTrue(all(a[:2] == ["pw-link", "-d"] for a in ran), ran)
        # once nothing is linked: both nodes get the Suspend command
        g, p, s = build("j616", linked=False)
        for n in ("sgv2.speaker.j616", "sgv2.sense.j616"):
            g.objs[g.node_id(n)]["info"]["state"] = "idle"
        ran = self._reconcile(g, s, True, False)
        self.assertEqual(sorted(a[2] for a in ran),
                         sorted(str(g.node_id(n)) for n in ("sgv2.speaker.j616", "sgv2.sense.j616")))
        self.assertTrue(all(a[:2] == ["pw-cli", "send-command"] and a[3] == "Suspend" for a in ran), ran)

    def test_a_capture_of_the_amps_is_unlinked_until_the_grant(self):
        g, p, s = build("j616", linked=False)
        spk = g.node_id("sgv2.speaker.j616")
        mon = [g.port(spk, "out", f"AUX{i}") for i in range(2)]
        g.objs[mon[0]]["info"]["props"]["port.monitor"] = True
        g.objs[mon[1]]["info"]["props"]["port.monitor"] = True
        rec = g.node("pw-record")
        rec_p = [g.port(rec, "in", ch) for ch in ("FL", "FR")]
        links = [g.link(a, b) for a, b in zip(mon, rec_p)]
        # not granted, or granted with nothing playing: both links go, and
        # the sink is not suspended while they are there
        for granted, play in ((False, True), (False, False), (True, False)):
            ran = self._reconcile(g, s, granted, play)
            self.assertEqual(sorted(ran), sorted(["pw-link", "-d", str(l)] for l in links), (granted, play))
            s.pending.clear()
        # granted and playing: a capture of the protected output is left alone
        ran = self._reconcile(g, s, True, True)
        self.assertFalse(any(a[:2] == ["pw-link", "-d"] for a in ran), ran)
        # it is not a fault either way
        self.assertEqual(s.check(g), (True, True))

    def test_idle_start_with_a_failed_speaker_keeps_demand_but_blocks_the_grant(self):
        g, _, s, _, _ = self.voiced("j473")
        sink = g.objs[g.node_id(s.speaker)]["info"]
        sink["state"] = "error"
        play = s.want(g, 1.0)
        self.assertTrue(s.play_report(g, play, 1.0))
        self.assertEqual(s.check(g), (False, True))
        # The error can arrive just after a grant, before the kernel
        # control reflects the supervisor's withdrawal.
        ran = self._reconcile(g, s, True, play)
        self.assertTrue(ran)
        self.assertTrue(all(a[:2] == ["pw-link", "-d"] for a in ran), ran)

    def test_unlinked_speaker_in_error_recovers_on_the_next_state_change(self):
        g, _, s = build("j473", linked=False)
        sink = g.objs[g.node_id(s.speaker)]["info"]
        sink["state"] = "error"
        self.assertEqual(self._reconcile(g, s, True, True), [])
        self.assertEqual(s.check(g), (False, True))
        # A healthy cold sink is suspended until the grant permits links.
        sink["state"] = "suspended"
        self.assertEqual(s.check(g), (True, True))
        self.assertEqual(self._reconcile(g, s, False, True), [])
        self.assertTrue(self._reconcile(g, s, True, True))

    def test_granted_and_playing_links_and_playing_alone_never_does(self):
        c = MACHINES["j616"]
        g, p, s = build("j616", linked=False)
        ran = self._reconcile(g, s, True, True)
        self.assertEqual(len(ran), c["amps"] + c["sense"], ran)
        self.assertTrue(all(a[0] == "pw-link" and a[1] != "-d" for a in ran), ran)
        g, p, s = build("j616", linked=False)
        ran = self._reconcile(g, s, False, True)
        self.assertEqual(ran, [])

    def test_the_report_carries_play(self):
        import tempfile

        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "session")
            self.assertTrue(sgs.write_report(path, True, True, "0123456789abcdef", False, False))
            with open(path) as f:
                line = f.read()
            self.assertTrue(line.endswith(" amps=0 play=0\n"), line)

    def _hold(self, g, s, keep):
        ran = []

        class P:
            def __init__(self, argv):
                ran.append(argv)

            def poll(self):
                return 0

        orig = sgs.subprocess.Popen
        sgs.subprocess.Popen = lambda argv, **kw: P(argv)
        try:
            s.keep_hold(g, keep)
        finally:
            sgs.subprocess.Popen = orig
        return ran

    def with_hold(self, m="j616"):
        g, p, s = build(m, linked=False)
        amps = MACHINES[m]["amps"]
        hold = g.node(f"sgv2.hold.{m}")
        p["hold"] = [g.port(hold, "in", f"AUX{i}") for i in range(amps)]
        return g, p, s

    def test_the_hold_is_linked_channel_for_channel_while_wanted(self):
        g, p, s = self.with_hold()
        ran = self._hold(g, s, True)
        self.assertEqual(sorted(ran), sorted(["pw-link", str(o), str(i)] for o, i in zip(p["pout"], p["hold"])))
        # linked: nothing more to do, and it is not a fault (nor an amps link)
        s.pending.clear()
        for o, i in zip(p["pout"], p["hold"]):
            g.link(o, i)
        self.assertEqual(self._hold(g, s, True), [])
        self.assertTrue(s.hold_linked(g))
        self.assertFalse(s.amps_linked(g))
        self.assertEqual(s.check(g), (True, True))

    def test_the_hold_is_unlinked_when_not_wanted(self):
        g, p, s = self.with_hold()
        links = [g.link(o, i) for o, i in zip(p["pout"], p["hold"])]
        ran = self._hold(g, s, False)
        self.assertEqual(sorted(ran), sorted(["pw-link", "-d", str(l)] for l in links))

    def test_a_failed_hold_link_is_retried_once_a_second(self):
        g, p, s = self.with_hold()
        self.assertTrue(self._hold(g, s, True))
        s.pending.clear()
        # the link did not appear: not again at once
        self.assertEqual(self._hold(g, s, True), [])
        s.last_hold_try -= 1.0
        self.assertTrue(self._hold(g, s, True))

    def test_the_hold_primes_the_stage_once_when_the_graph_appears(self):
        g, p, s = build("j616", linked=False)
        # no hold yet: nothing to prime
        self.assertFalse(s.priming(g, 10.0))
        amps = MACHINES["j616"]["amps"]
        hold = g.node("sgv2.hold.j616")
        for i in range(amps):
            g.port(hold, "in", f"AUX{i}")
        self.assertTrue(s.priming(g, 11.0))
        self.assertTrue(s.priming(g, 11.0 + sgs.PRIME_S - 0.01))
        self.assertFalse(s.priming(g, 11.0 + sgs.PRIME_S))
        # once only
        self.assertFalse(s.priming(g, 100.0))

    def test_a_graph_without_a_hold_leaves_it_alone(self):
        g, p, s = build("j616", linked=False)
        self.assertEqual(self._hold(g, s, True), [])
        self.assertEqual(self._hold(g, s, False), [])
        self.assertFalse(s.hold_linked(g))

    def test_a_stopping_helper_unlinks_the_hold_too(self):
        g, p, s = self.with_hold()
        links = [g.link(o, i) for o, i in zip(p["pout"], p["hold"])]
        ran = []

        class P:
            def __init__(self, argv):
                ran.append(argv)

            def poll(self):
                return 0

            def wait(self, timeout=None):
                return 0

        orig = sgs.subprocess.Popen
        sgs.subprocess.Popen = lambda argv, **kw: P(argv)
        try:
            s.unlink_all(g, 0.1)
        finally:
            sgs.subprocess.Popen = orig
        for l in links:
            self.assertIn(["pw-link", "-d", str(l)], ran)


class Memo(unittest.TestCase):
    def test_graph_derivations_are_computed_once_per_change(self):
        g = sgs.Graph.__new__(sgs.Graph)
        g.objs, g.gen, g._memo = {}, 0, {}
        calls = []
        f = lambda: calls.append(1) or len(calls)
        self.assertEqual(g.memo("k", f), 1)
        self.assertEqual(g.memo("k", f), 1)
        g.gen += 1
        self.assertEqual(g.memo("k", f), 2)

    def test_ports_links_and_session_queries_memoize_per_generation(self):
        g = sgs.Graph.__new__(sgs.Graph)
        g.objs, g.gen, g._memo = {}, 0, {}
        fg = FakeGraph()
        s = sgs.Session("j815", MACHINES["j815"])
        p = fg.node(sgs.PROTECT_INPUT)
        fg.objs[p]["info"]["props"]["sgv2.wiring"] = "725f518662e42388"
        po = fg.node(s.protect_out)
        spk = fg.node(s.speaker)
        sns = fg.node(s.sense_name)
        hld = fg.node(s.hold)
        for i in range(s.amps):
            p_out = fg.port(po, "out", f"AUX{i}")
            s_in = fg.port(spk, "in", f"AUX{i}")
            h_in = fg.port(hld, "in", f"AUX{i}")
            fg.link(p_out, s_in)
            fg.link(p_out, h_in)
        for i in range(s.sense):
            so = fg.port(sns, "out", f"AUX{i}")
            pi = fg.port(p, "in", f"AUX{s.amps + i}")
            fg.link(so, pi)
        g.objs = dict(fg.objs)
        # First call populates memo; subsequent calls on same generation hit cache
        w1 = s.wanted(g)
        h1 = s.hold_links(g)
        self.assertIsNotNone(w1)
        self.assertEqual(len(w1), s.amps + s.sense)
        self.assertEqual(len(h1[1]), s.amps)
        self.assertEqual(s.wiring(g), "725f518662e42388")
        # Returning cached objects without re-scanning when g.gen is unchanged
        self.assertIs(s.wanted(g), w1)
        self.assertIs(s.hold_links(g), h1)
        self.assertIs(g.links_by_pair(), g.links_by_pair())
        self.assertIs(g.port_owners(), g.port_owners())
        # Generation bump invalidates every derived entry immediately
        g.gen += 1
        self.assertIsNot(s.wanted(g), w1)
        self.assertEqual(s.wanted(g), w1)

    def test_steady_active_period_requires_event_watches_and_clean_state(self):
        # STEADY_PERIOD stays well below the supervisor's 500 ms stale limit (>3x margin)
        self.assertGreater(sgs.STEADY_PERIOD, sgs.PERIOD)
        self.assertLessEqual(sgs.STEADY_PERIOD * 3, 0.500)
        self.assertEqual(sgs.loop_period(True, True, True, False), sgs.IDLE_PERIOD)
        self.assertEqual(sgs.loop_period(False, True, False, False), sgs.IDLE_PERIOD_FALLBACK)
        self.assertEqual(sgs.loop_period(False, False, True, True), sgs.STEADY_PERIOD)
        # Without event watches or while transitioning, keep the 50 ms fast tick
        self.assertEqual(sgs.loop_period(False, False, False, True), sgs.PERIOD)
        self.assertEqual(sgs.loop_period(False, False, True, False), sgs.PERIOD)

        g = FakeGraph()
        s = sgs.Session("j815", MACHINES["j815"])
        p = g.node(sgs.PROTECT_INPUT)
        po = g.node(s.protect_out)
        spk = g.node(s.speaker)
        sns = g.node(s.sense_name)
        hld = g.node(s.hold)
        cli = g.node("client", state="running")
        c_out = g.port(cli, "out", "AUX0")
        p_in0 = g.port(p, "in", "AUX0")
        g.link(c_out, p_in0)
        for i in range(s.amps):
            o = g.port(po, "out", f"AUX{i}")
            g.link(o, g.port(spk, "in", f"AUX{i}"))
            g.link(o, g.port(hld, "in", f"AUX{i}"))
        for i in range(s.sense):
            g.link(g.port(sns, "out", f"AUX{i}"), g.port(p, "in", f"AUX{s.amps + i}"))
        s.reconcile(g, True, True)
        s.keep_hold(g, True)
        s.pin_carrier_unity(g, 0.0)
        links, carrier = s.check(g)
        amps = s.amps_linked(g)
        self.assertTrue(links and amps)
        # Empty Props on FakeGraph leaves carrier=False and _unity_dirty=False:
        # must stay on the fast 50 ms tick until carrier is proven.
        self.assertFalse(carrier)
        self.assertFalse(s._unity_dirty)
        self.assertFalse(s.is_steady_active(g, True, True, True, False, links, carrier, amps, False))
        # Once carrier is proven and speaker is healthy, steady period is allowed.
        self.assertTrue(s.is_steady_active(g, True, True, True, False, links, True, amps, False))
        # Unlinked / unproven links or amps must keep the fast 50 ms tick.
        self.assertFalse(s.is_steady_active(g, True, True, True, False, False, True, amps, False))
        self.assertFalse(s.is_steady_active(g, True, True, True, False, links, True, False, False))
        # Failed speaker node stays on fast 50 ms tick even if granted is still True.
        g.objs[spk]["info"]["state"] = "error"
        self.assertTrue(s.speaker_failed(g))
        self.assertFalse(s.is_steady_active(g, True, True, True, False, links, True, amps, False))
        g.objs[spk]["info"]["state"] = "running"
        # Missing wanted(g) (unlinked/missing sense) drops links and stays on fast tick.
        saved_sns = g.objs.pop(sns)
        self.assertIsNone(s.wanted(g))
        missing_links, missing_carrier = s.check(g)
        self.assertFalse(missing_links)
        self.assertFalse(s.is_steady_active(g, True, True, True, False, missing_links, missing_carrier, amps, False))
        g.objs[sns] = saved_sns
        # Any transition / dirty state / hold / loss of grant drops back to fast tick
        self.assertFalse(s.is_steady_active(g, False, True, True, False, links, True, amps, False))
        self.assertFalse(s.is_steady_active(g, True, True, True, True, links, True, amps, False))
        self.assertFalse(s.is_steady_active(g, True, True, True, False, links, True, amps, True))
        s._reconcile_dirty = True
        self.assertFalse(s.is_steady_active(g, True, True, True, False, links, True, amps, False))
        s._reconcile_dirty = False
        s.vs_id, s.vs_settled = 999, False
        self.assertFalse(s.is_steady_active(g, True, True, True, False, links, True, amps, False))

    def test_reconcile_key_separates_sleep_hold_from_selfcheck_active(self):
        # Creating SLEEP_HOLD while SELFCHECK_ACTIVE is already present must
        # change reconcile_key so reconcile() runs and calls suspend_for_sleep().
        k_selfcheck = sgs.reconcile_key(False, True, False, True)
        k_both = sgs.reconcile_key(False, True, True, True)
        self.assertNotEqual(k_selfcheck, k_both)

        g = FakeGraph()
        s = sgs.Session("j815", MACHINES["j815"])
        spk = g.node(s.speaker, state="running")
        sns = g.node(s.sense_name, state="running")
        suspended = []
        s.suspend_for_sleep = lambda gr, nodes: (suspended.append(nodes), False)[1]
        # SELFCHECK_ACTIVE only (sleep_hold=False), play=True, granted=False, unlinked:
        # suspend_for_sleep() is skipped and _reconcile_dirty clears.
        s.reconcile(g, granted=False, play=True, sleep_hold=False)
        self.assertEqual(suspended, [])
        self.assertFalse(s._reconcile_dirty)
        # SLEEP_HOLD is now created while SELFCHECK_ACTIVE remains present:
        # reconcile_key changes, so reconcile() runs and invokes suspend_for_sleep().
        s.reconcile(g, granted=False, play=True, sleep_hold=True)
        self.assertEqual(suspended, [(spk, sns)])


class Generated(unittest.TestCase):
    def test_only_internal_speaker_nodes_opt_out_of_saved_mixer_state(self):
        for m in gen.machines():
            c, w = voiced(m)
            n = gen.names(m)
            for pre in (False, True):
                text = gen.pipewire_conf(m, c, w, voicing_pre=pre)
                blocks = re.findall(r"(?:args|capture\.props|playback\.props) = \{(.*?)\n\s*\}", text, re.S)
                opted_out = [re.search(r'node\.name\s*=\s*"([^"]+)"', b)[1] for b in blocks
                             if re.search(r"(?m)^\s*state\.restore-props\s*=\s*false$", b)]
                expected = [n["speaker"]]
                if c["sense"]:
                    expected.append(n["sense"])
                expected.extend([n["protect"], n["protect_out"]])
                if pre:
                    expected.extend([f"sgv2.voicing.{m}.out"] * (1 + int(gen.spatial_variant(c))))
                self.assertEqual(opted_out, expected, (m, pre))
                self.assertEqual(text.count("state.restore-props"), len(expected), (m, pre))
                self.assertNotIn(f"sgv2.voicing.{m}", opted_out, (m, pre))

    @unittest.skipUnless(os.environ.get("SGV2_TEST_WIREPLUMBER") == "1",
                         "set SGV2_TEST_WIREPLUMBER=1 to replay with WirePlumber 0.5 and PipeWire")
    def test_stale_mutes_on_session_start(self):
        # Run policy alone on a private server. Stand in for each playback
        # stream with an unconnected loopback, without opening any devices.
        m = next(iter(MACHINES))
        text = gen.pipewire_conf(m, *voiced(m), voicing_pre=True)
        streams = {"control": ""}
        for props in re.findall(r"playback\.props = \{([^}]*)\}", text):
            name = re.search(r'node.name\s*= "([^"]+)"', props)[1]
            streams[name] = " ".join(re.findall(r"state\.restore-props\s*=\s*\w+", props))
        self.assertEqual(len(streams), 3)

        with tempfile.TemporaryDirectory() as root, ExitStack() as stack:
            env = dict(PATH=os.environ["PATH"], HOME=root, XDG_RUNTIME_DIR=root,
                       PIPEWIRE_RUNTIME_DIR=root, DBUS_SESSION_BUS_ADDRESS=f"unix:path={root}/no-bus")
            state = Path(root, ".local/state/wireplumber")
            state.mkdir(parents=True)
            (state / "stream-properties").write_text("[stream-properties]\n" + "".join(
                f'Output/Audio:media.name:{name}={{"mute":true}}\n' for name in streams))
            conf = Path(root, ".config/wireplumber/wireplumber.conf.d")
            conf.mkdir(parents=True)
            (conf / "00-policy.conf").write_text(
                "wireplumber.profiles = { policy = { support.dbus = disabled "
                "support.portal-permissionstore = disabled support.logind = disabled } }\n")

            def launch(*args):
                proc = stack.enter_context(subprocess.Popen(args, env=env))
                stack.callback(proc.kill)

            launch("pipewire")
            deadline = time.monotonic() + 5
            while not Path(root, "pipewire-0").exists():
                self.assertLess(time.monotonic(), deadline, "PipeWire failed to start")
                time.sleep(0.05)
            launch("wireplumber", "-p", "policy")
            # Start the control last. Its mute proves the policy read the file.
            for name, props in reversed(streams.items()):
                launch("pw-loopback", "-n", name, "-i", "node.autoconnect=false node.passive=true",
                       "-o", f"node.autoconnect=false node.name={name} media.name={name} {props}")
            while True:
                objects = json.loads(subprocess.check_output(["pw-dump"], env=env, timeout=5))
                self.assertFalse(any(o["type"].endswith((":Device", ":Link")) for o in objects))
                muted = {}
                for obj in objects:
                    if obj["type"].endswith(":Node"):
                        info = obj["info"]
                        name = info["props"].get("node.name")
                        for params in info["params"].get("Props", []):
                            if name in streams and "mute" in params:
                                muted[name] = params["mute"]
                if muted.get("control") and muted.keys() == streams.keys():
                    break
                self.assertLess(time.monotonic(), deadline, muted)
                time.sleep(0.05)
            self.assertEqual(muted, {name: name == "control" for name in streams})

    def test_only_internal_mic_nodes_opt_out_of_saved_mixer_state_and_lock_volumes(self):
        for m in gen.machines():
            d = gen.mic_machine(m)
            if d is None:
                continue
            n = gen.mic_names(m)
            raw = gen.mic_pipewire_conf(d)
            chain = gen.mic_chain_conf(d)
            blocks = re.findall(r"(?:args|capture\.props|playback\.props) = \{(.*?)\n\s*\}", raw + chain, re.S)
            opted_out = [re.search(r'node\.name\s*=\s*"([^"]+)"', b)[1] for b in blocks
                         if re.search(r"(?m)^\s*state\.restore-props\s*=\s*false$", b)]
            locked = [re.search(r'node\.name\s*=\s*"([^"]+)"', b)[1] for b in blocks
                      if re.search(r"(?m)^\s*channelmix\.lock-volumes\s*=\s*true$", b)]
            mon_off = [re.search(r'node\.name\s*=\s*"([^"]+)"', b)[1] for b in blocks
                       if re.search(r"(?m)^\s*monitor\.channel-volumes\s*=\s*false$", b)]
            expected = [n["raw"], n["capture"]]
            self.assertEqual(opted_out, expected, m)
            self.assertEqual(locked, expected, m)
            self.assertEqual(mon_off, expected, m)
            self.assertNotIn(n["source"], opted_out, m)
            self.assertNotIn(n["source"], locked, m)

    @unittest.skipUnless(shutil.which("lua"), "requires Lua for the WirePlumber hook")
    def test_mic_hook_only_clears_a_stale_capture_flag(self):
        desc = gen.mic_machine("j413")
        stub = """
local hooks = {}
function SimpleEventHook (t)
  hooks[t.name] = t
  return { register = function () end }
end
function Constraint (t) return t end
function EventInterest (t) return t end
package.loaded["common-utils"] = {
  parseParam = function (p) return p end
}
package.loaded["linking-utils"] = {
  unwrap_select_target_event = function (_, e) return nil, nil, nil, e.props, e.flags end
}
"""
        cases = """
local hook = assert (hooks["linking/sgv2-mic-target"])
local function check (target, class, defined, expected)
  local flags = { has_defined_target = defined, has_node_defined_target = true }
  hook.execute { props = { ["target.object"] = target, ["media.class"] = class }, flags = flags }
  assert (flags.has_defined_target == defined and flags.has_node_defined_target == expected)
end
local capture = "Stream/Input/Audio"
check ("sgv2.mic.j413", capture, false, false)
check ("sgv2.mic.j413", capture, true, true)
check ("sgv2.mic.j413", "Stream/Output/Audio", false, true)
check ("sgv2.mic.raw.j413", capture, false, true)
check ("sgv2.mic.other", capture, false, true)
check (nil, capture, false, true)
"""
        subprocess.run(["lua", "-"], input=stub + gen.mic_target_hook(desc) + cases, text=True, check=True)

    @unittest.skipUnless(shutil.which("lua"), "requires Lua for the WirePlumber hook")
    def test_mic_hook_normalizes_mismatched_channel_volumes(self):
        desc = gen.mic_machine("j413")
        stub = """
local hooks = {}
function SimpleEventHook (t)
  hooks[t.name] = t
  return { register = function () end }
end
function Constraint (t) return t end
function EventInterest (t) return t end
Pod = {
  Array = function (t) return t end,
  Object = function (t) return t end,
}
package.loaded["common-utils"] = {
  parseParam = function (p, kind)
    assert (kind == "Props")
    return p
  end
}
package.loaded["linking-utils"] = {}
"""
        cases = """
local fix = assert (hooks["node/sgv2-mic-channel-volumes"])
local forget = assert (hooks["node/sgv2-mic-channel-volumes-forget"])

local function make_node (id, channels, vols)
  local sent = {}
  local node = {
    id = id,
    properties = { ["audio.channels"] = channels },
    iterate_params = function (_, kind)
      assert (kind == "Props")
      local done = false
      return function ()
        if done then return nil end
        done = true
        return { channelVolumes = vols }
      end
    end,
    set_param = function (_, kind, pod)
      assert (kind == "Props")
      assert (pod.mute == nil and pod.volume == nil)
      table.insert (sent, pod.channelVolumes)
    end,
  }
  return node, sent
end

local function run (node)
  fix.execute ({ get_subject = function () return node end })
end

-- Stereo default [1.0, 1.0] collapses to mono [1.0].
local n1, s1 = make_node (10, "1", { 1.0, 1.0 })
run (n1)
assert (#s1 == 1 and #s1[1] == 2 and s1[1][1] == "Spa:Float" and s1[1][2] == 1.0)

-- Repeated identical mismatched Props on the same node does not loop.
run (n1)
assert (#s1 == 1)

-- Once PipeWire reports the fixed 1-channel array, guard clears.
local n1_ok, s1_ok = make_node (10, "1", { 1.0 })
run (n1_ok)
assert (#s1_ok == 0)

-- Zero and asymmetric stereo volumes preserve level (max finite non-negative).
local n2, s2 = make_node (11, "1", { 0.0, 0.0 })
run (n2)
assert (#s2 == 1 and s2[1][2] == 0.0)

local n3, s3 = make_node (12, "1", { 0.0, 0.5 })
run (n3)
assert (#s3 == 1 and s3[1][2] == 0.5)

-- NaN/Inf falls back to 1.0.
local n4, s4 = make_node (13, "1", { 0/0, math.huge })
run (n4)
assert (#s4 == 1 and s4[1][2] == 1.0)

-- Node removal clears guard so a recycled id normalizes again.
forget.execute ({ get_subject = function () return n2 end })
run (n2)
assert (#s2 == 2 and s2[2][2] == 0.0)
"""
        subprocess.run(["lua", "-"], input=stub + gen.mic_target_hook(desc) + cases, text=True, check=True)

    @unittest.skipUnless(os.environ.get("SGV2_TEST_WIREPLUMBER") == "1",
                         "set SGV2_TEST_WIREPLUMBER=1 to replay with WirePlumber 0.5 and PipeWire")
    def test_mic_channel_volumes_match_channels(self):
        desc = gen.mic_machine("j413")
        names = gen.mic_names(desc["key"])
        raw_conf = gen.mic_pipewire_conf(desc)
        chain_conf = gen.mic_chain_conf(desc)
        raw_props = re.search(r"args = \{(.*?)\n\s*\}", raw_conf, re.S)[1]
        in_props = re.search(r"capture\.props = \{(.*?)\n\s*\}", chain_conf, re.S)[1]
        src_props = re.search(r"playback\.props = \{(.*?)\n\s*\}", chain_conf, re.S)[1]

        def strip_alsa(props):
            lines = []
            for line in props.splitlines():
                if any(k in line for k in ("factory.name", "api.alsa.path", "target.object")):
                    continue
                lines.append(line)
            return "\n".join(lines)

        def replay(pre_state, want_source):
            with tempfile.TemporaryDirectory() as root, ExitStack() as stack:
                env = dict(PATH=os.environ["PATH"], HOME=root, XDG_RUNTIME_DIR=root,
                           PIPEWIRE_RUNTIME_DIR=root, DBUS_SESSION_BUS_ADDRESS=f"unix:path={root}/no-bus")
                st = Path(root, ".local/state/wireplumber")
                st.mkdir(parents=True)
                # Control stream proves WirePlumber's node/restore-stream ran
                # before we inspect the mic nodes.
                state_text = (pre_state or "[stream-properties]\n") + (
                    'Output/Audio:media.name:sgv2-wp-control={"mute":true}\n'
                )
                (st / "stream-properties").write_text(state_text)
                wp_dir = Path(root, ".config/wireplumber/wireplumber.conf.d")
                wp_dir.mkdir(parents=True)
                (wp_dir / "00-policy.conf").write_text(
                    "wireplumber.profiles = { policy = { support.dbus = disabled "
                    "support.portal-permissionstore = disabled support.logind = disabled } }\n")
                hook = Path(root, gen.MIC_TARGET)
                hook.write_text(gen.mic_target_hook(desc))
                (wp_dir / "61-mic.conf").write_text(gen.mic_wireplumber_conf(desc, hook=str(hook)))
                pw_dir = Path(root, ".config/pipewire/pipewire.conf.d")
                pw_dir.mkdir(parents=True)
                (pw_dir / "sgv2-mic-raw.conf").write_text(
                    "context.objects = [ {\n  factory = adapter\n  args = {\n"
                    "    factory.name = support.null-audio-sink\n"
                    f"{strip_alsa(raw_props)}\n  }}\n}} ]\n")
                chain = Path(root, "mic.chain.conf")
                chain.write_text(
                    "context.spa-libs = { audio.convert.* = audioconvert/libspa-audioconvert "
                    "support.* = support/libspa-support }\n"
                    "context.modules = [\n"
                    "  { name = libpipewire-module-protocol-native }\n"
                    "  { name = libpipewire-module-client-node }\n"
                    "  { name = libpipewire-module-adapter }\n"
                    "  { name = libpipewire-module-filter-chain\n"
                    "    args = {\n"
                    f'      node.description = "{gen.mic_name(desc)}"\n'
                    f'      media.name = "{gen.mic_name(desc)}"\n'
                    "      filter.graph = {\n"
                    "        nodes = [ { type = builtin name = mix label = mixer } ]\n"
                    '        inputs = [ "mix:In 1" "mix:In 2" "mix:In 3" ]\n'
                    '        outputs = [ "mix:Out" ]\n'
                    "      }\n"
                    f"      capture.props = {{\n{strip_alsa(in_props)}\n      }}\n"
                    f"      playback.props = {{\n{src_props}\n      }}\n"
                    "    }\n  }\n]\n")

                def launch(*args):
                    proc = stack.enter_context(subprocess.Popen(args, env=env, stdout=subprocess.DEVNULL))
                    stack.callback(proc.kill)
                    return proc

                launch("pipewire")
                deadline = time.monotonic() + 5
                while not Path(root, "pipewire-0").exists():
                    self.assertLess(time.monotonic(), deadline, "PipeWire failed to start")
                    time.sleep(0.05)
                launch("wireplumber", "-p", "policy")
                launch("pipewire", "-c", str(chain))
                launch("pw-loopback", "-n", "sgv2-wp-control",
                       "-i", "node.autoconnect=false node.passive=true",
                       "-o", "node.autoconnect=false node.name=sgv2-wp-control media.name=sgv2-wp-control")
                want_names = set(names.values())
                while True:
                    objects = json.loads(subprocess.check_output(["pw-dump"], env=env, timeout=5))
                    got = {}
                    control_muted = False
                    for o in objects:
                        if not o["type"].endswith(":Node"):
                            continue
                        name = o["info"]["props"].get("node.name")
                        for p in o["info"]["params"].get("Props", []):
                            if name == "sgv2-wp-control" and p.get("mute") is True:
                                control_muted = True
                            if name in want_names and "channelVolumes" in p:
                                got[name] = (p["channelVolumes"], p.get("channelMap"), p.get("mute"))
                    if control_muted and got.keys() == want_names and got.get(names["source"]) == want_source:
                        return got
                    self.assertLess(time.monotonic(), deadline, (control_muted, got))
                    time.sleep(0.05)

        fresh = replay(None, ([1.0], ["MONO"], False))
        self.assertEqual(fresh[names["raw"]], ([1.0, 1.0, 1.0], ["AUX0", "AUX1", "AUX2"], False))
        self.assertEqual(fresh[names["capture"]], ([1.0, 1.0, 1.0], ["AUX0", "AUX1", "AUX2"], False))
        self.assertEqual(fresh[names["source"]], ([1.0], ["MONO"], False))

        media = gen.mic_name(desc).replace(" ", r"\s")
        stale = replay(
            "[stream-properties]\n"
            f'Audio/Source/Internal:node.name:{names["raw"]}={{"channelVolumes":[0.1, 0.1], "channelMap":["AUX0", "AUX1", "AUX2"], "mute":true, "volume":1.0}}\n'
            f'Input/Audio:media.name:{media}={{"channelVolumes":[0.1, 0.1], "channelMap":["AUX0", "AUX1", "AUX2"], "mute":true, "volume":1.0}}\n'
            f'Audio/Source:media.name:{media}={{"channelVolumes":[0.25, 0.25], "channelMap":["MONO"], "mute":true, "volume":1.0}}\n',
            ([0.25], ["MONO"], True),
        )
        self.assertEqual(stale[names["raw"]], ([1.0, 1.0, 1.0], ["AUX0", "AUX1", "AUX2"], False))
        self.assertEqual(stale[names["capture"]], ([1.0, 1.0, 1.0], ["AUX0", "AUX1", "AUX2"], False))
        self.assertEqual(stale[names["source"]], ([0.25], ["MONO"], True))

    @unittest.skipUnless(os.environ.get("SGV2_TEST_WIREPLUMBER") == "1",
                         "set SGV2_TEST_WIREPLUMBER=1 to replay with WirePlumber 0.5 and PipeWire")
    def test_named_mic_returns_after_headset_fallback(self):
        # Policy only, on a private server with silent loopbacks. No ALSA monitor.
        desc = gen.mic_machine("j413")
        name = gen.mic_names(desc["key"])["source"]
        with tempfile.TemporaryDirectory() as root, ExitStack() as stack:
            env = dict(PATH=os.environ["PATH"], HOME=root, XDG_RUNTIME_DIR=root,
                       PIPEWIRE_RUNTIME_DIR=root, DBUS_SESSION_BUS_ADDRESS=f"unix:path={root}/no-bus")
            conf = Path(root, ".config/wireplumber/wireplumber.conf.d")
            conf.mkdir(parents=True)
            (conf / "00-policy.conf").write_text(
                "wireplumber.profiles = { policy = { support.dbus = disabled "
                "support.portal-permissionstore = disabled support.logind = disabled } }\n")
            hook = Path(root, gen.MIC_TARGET)
            hook.write_text(gen.mic_target_hook(desc))
            (conf / "61-mic.conf").write_text(gen.mic_wireplumber_conf(desc, hook=str(hook)))

            def launch(*args):
                proc = stack.enter_context(subprocess.Popen(args, env=env, stdout=subprocess.DEVNULL))
                stack.callback(proc.kill)
                return proc

            def source(node, priority):
                return launch("pw-loopback", "-n", node, "-i", "node.autoconnect=false node.passive=true",
                              "-o", f"node.name={node} media.class=Audio/Source priority.session={priority} "
                                    "node.virtual=false")

            def wait_for(expected):
                deadline = time.monotonic() + 5
                while True:
                    objects = json.loads(subprocess.check_output(["pw-dump"], env=env, timeout=5))
                    self.assertFalse(any(o["type"].endswith(":Device") for o in objects))
                    nodes = {o["id"]: o["info"]["props"].get("node.name") for o in objects
                             if o["type"].endswith(":Node")}
                    links = {(nodes.get(o["info"]["output-node-id"]), nodes.get(o["info"]["input-node-id"]))
                             for o in objects if o["type"].endswith(":Link")}
                    if links == expected:
                        return {v: k for k, v in nodes.items()}
                    self.assertLess(time.monotonic(), deadline, (links, expected))
                    time.sleep(0.05)

            launch("pipewire")
            deadline = time.monotonic() + 5
            while not Path(root, "pipewire-0").exists():
                self.assertLess(time.monotonic(), deadline, "PipeWire failed to start")
                time.sleep(0.05)
            launch("wireplumber", "-p", "policy")
            source("headset", 2000)
            launch("pw-record", "--raw", "-P", "node.name=default-call", "-")
            default = {("headset", "default-call")}
            wait_for(default)
            mic = source(name, 1000)
            launch("pw-record", "--raw", "--target", name, "-P", "node.name=call", "-")
            launch("pw-record", "--raw", "--target", name, "-P", "node.name=moved", "-")
            original = wait_for(default | {(name, "call"), (name, "moved")})
            # An intentional move to follow the default must survive too.
            subprocess.run(["pw-metadata", "-n", "default", "--", str(original["moved"]), "target.node", "-1", "Spa:Id"],
                           env=env, check=True, timeout=5)
            default.add(("headset", "moved"))
            wait_for(default | {(name, "call")})
            mic.terminate()
            mic.wait(timeout=5)
            wait_for(default | {("headset", "call")})
            # A second scan while linked to the default headset used to
            # mark the explicit stream as following the default forever.
            launch("pw-record", "--raw", "-P", "node.name=other", "-")
            default.add(("headset", "other"))
            wait_for(default | {("headset", "call")})
            source(name, 1000)
            restored = wait_for(default | {(name, "call")})
            self.assertEqual(original["call"], restored["call"])

    @unittest.skipUnless(shutil.which("lua"), "requires Lua for the WirePlumber hook")
    def test_speaker_target_hook_refuses_internal_nodes_only(self):
        stub = """
local hooks = {}
function SimpleEventHook (t)
  hooks[t.name] = t
  return { register = function () end }
end
function Constraint (t) return t end
function EventInterest (t) return t end
Log = { open_topic = function () return { info = function () end } end }
package.loaded["common-utils"] = {
  parseBool = function (v) return v == true or v == "true" or v == "1" end
}
local client_errors = {}
package.loaded["linking-utils"] = {
  unwrap_select_target_event = function (_, e)
    return nil, nil, e.si, e.props, e.flags, e.target
  end,
  sendClientError = function (_, node, code, msg)
    table.insert (client_errors, { node = node, code = code, msg = msg })
  end
}
"""
        cases = """
local function run_hook (hook_name, target_name, props)
  client_errors = {}
  local destroyed = false
  local stopped = false
  local node = { request_destroy = function () destroyed = true end }
  local si = { get_associated_proxy = function (_, kind) assert (kind == "node"); return node end }
  local flags = {
    has_defined_target = true,
    has_node_defined_target = true,
    can_passthrough = true,
  }
  local event = {
    si = si,
    props = props or {},
    flags = flags,
    target = target_name and { properties = { ["node.name"] = target_name, ["node.id"] = "42" } } or nil,
    set_data = function (self, k, v) if k == "target" then self.target = v end end,
    stop_processing = function () stopped = true end,
  }
  hooks[hook_name].execute (event)
  return event, flags, destroyed, stopped, client_errors
end

for _, hook_name in ipairs ({ "linking/sgv2-speaker-target-defined", "linking/sgv2-speaker-target" }) do
  for _, blocked in ipairs ({ "sgv2.speaker.j316", "sgv2.sense.j316", "sgv2.hold.j316" }) do
    local ev, flags, destroyed, stopped, errs = run_hook (hook_name, blocked, {})
    assert (ev.target == nil, hook_name .. ":" .. blocked)
    assert (flags.has_defined_target == false and flags.has_node_defined_target == false and flags.can_passthrough == false)
    assert (not destroyed and not stopped and #errs == 0)
  end
  for _, allowed in ipairs ({
    "sgv2.voicing.j316",
    "sgv2.mic.j316",
    "sgv2.mic.raw.j316",
    "alsa_output.platform-sound.RawSpeakers",
    "alsa_output.usb-headset",
    "sgv2.speakers.j316",
  }) do
    local ev, flags, destroyed, stopped, errs = run_hook (hook_name, allowed, {})
    assert (ev.target ~= nil and ev.target.properties["node.name"] == allowed, hook_name .. ":" .. allowed)
    assert (flags.has_defined_target == true and flags.has_node_defined_target == true and flags.can_passthrough == true)
    assert (not destroyed and not stopped and #errs == 0)
  end
end

local ev, _, destroyed, stopped, errs = run_hook (
  "linking/sgv2-speaker-target-defined", "sgv2.speaker.j316", { ["node.dont-fallback"] = "true" })
assert (ev.target == nil and destroyed and stopped and #errs == 1 and errs[1].code == -2)

local ev2, _, destroyed2, stopped2, errs2 = run_hook (
  "linking/sgv2-speaker-target-defined", "sgv2.hold.j316", { ["node.dont-fallback"] = "true", ["node.linger"] = "true" })
assert (ev2.target == nil and not destroyed2 and stopped2 and #errs2 == 0)
"""
        subprocess.run(["lua", "-"], input=stub + gen.speaker_target_hook() + cases, text=True, check=True)

    @unittest.skipUnless(os.environ.get("SGV2_TEST_WIREPLUMBER") == "1",
                         "set SGV2_TEST_WIREPLUMBER=1 to replay with WirePlumber 0.5 and PipeWire")
    def test_internal_speaker_nodes_never_picked_as_target(self):
        # Policy only, on a private server with silent loopbacks. No ALSA monitor.
        c, _ = gen.machine("j316")
        mic_desc = gen.mic_machine("j316")
        with tempfile.TemporaryDirectory() as root, ExitStack() as stack:
            env = dict(PATH=os.environ["PATH"], HOME=root, XDG_RUNTIME_DIR=root,
                       PIPEWIRE_RUNTIME_DIR=root, DBUS_SESSION_BUS_ADDRESS=f"unix:path={root}/no-bus")
            conf = Path(root, ".config/wireplumber/wireplumber.conf.d")
            conf.mkdir(parents=True)
            (conf / "00-policy.conf").write_text(
                "wireplumber.profiles = { policy = { support.dbus = disabled "
                "support.portal-permissionstore = disabled support.logind = disabled } }\n")
            spk_hook = Path(root, gen.SPEAKER_TARGET)
            spk_hook.write_text(gen.speaker_target_hook())
            (conf / "60-sgv2-j316.conf").write_text(gen.wireplumber_conf("j316", c, hook=str(spk_hook)))
            mic_hook = Path(root, gen.MIC_TARGET)
            mic_hook.write_text(gen.mic_target_hook(mic_desc))
            (conf / "61-sgv2-mic-j316.conf").write_text(gen.mic_wireplumber_conf(mic_desc, hook=str(mic_hook)))

            def launch(*args):
                proc = stack.enter_context(subprocess.Popen(
                    args, env=env, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL))
                stack.callback(proc.kill)
                return proc

            def sink(node, media_class, priority):
                return launch(
                    "pw-loopback", "-n", node,
                    "-i", f"node.name={node} media.class={media_class} priority.session={priority} node.virtual=false",
                    "-o", "node.autoconnect=false node.passive=true",
                )

            def source(node, media_class, priority):
                return launch(
                    "pw-loopback", "-n", node,
                    "-i", "node.autoconnect=false node.passive=true",
                    "-o", f"node.name={node} media.class={media_class} priority.session={priority} node.virtual=false",
                )

            def snapshot():
                objects = json.loads(subprocess.check_output(["pw-dump"], env=env, timeout=5))
                self.assertFalse(any(o["type"].endswith(":Device") for o in objects))
                nodes = {}
                serials = {}
                for o in objects:
                    if o["type"].endswith(":Node"):
                        props = o["info"]["props"]
                        name = props.get("node.name")
                        if name:
                            nodes[o["id"]] = name
                            serials[name] = (o["id"], props.get("object.serial"))
                links = {(nodes.get(o["info"]["output-node-id"]), nodes.get(o["info"]["input-node-id"]))
                         for o in objects if o["type"].endswith(":Link")}
                return serials, links

            def wait_for(predicate, desc_msg):
                deadline = time.monotonic() + 5
                last = None
                while True:
                    last = snapshot()
                    if predicate(*last):
                        return last
                    self.assertLess(time.monotonic(), deadline, (desc_msg, last))
                    time.sleep(0.05)

            launch("pipewire")
            deadline = time.monotonic() + 5
            while not Path(root, "pipewire-0").exists():
                self.assertLess(time.monotonic(), deadline, "PipeWire failed to start")
                time.sleep(0.05)
            launch("wireplumber", "-p", "policy")

            sink("sgv2.speaker.j316", "Audio/Sink/Internal", 0)
            sink("sgv2.hold.j316", "Audio/Sink/Internal", 0)
            sink(gen.PROTECT_INPUT, "Audio/Sink/Internal", 0)
            source("sgv2.sense.j316", "Audio/Source/Internal", 0)
            voicing = sink("sgv2.voicing.j316", "Audio/Sink", 1000)
            source("sgv2.mic.j316", "Audio/Source", 1000)
            ids, _ = wait_for(
                lambda s, _: {"sgv2.speaker.j316", "sgv2.hold.j316", gen.PROTECT_INPUT,
                              "sgv2.sense.j316", "sgv2.voicing.j316", "sgv2.mic.j316"} <= set(s),
                "nodes registered",
            )

            # Voicing's own link to RawSpeakers (the protection input) still works.
            launch("pw-play", "--raw", "--target", gen.PROTECT_INPUT, "-P", "node.name=voicing-out", "/dev/zero")
            # Explicit client targets on internal protection-boundary nodes fall back to safe defaults.
            launch("pw-play", "--raw", "--target", "sgv2.speaker.j316", "-P", "node.name=direct-spk", "/dev/zero")
            launch("pw-play", "--raw", "--target", "sgv2.hold.j316", "-P", "node.name=direct-hold", "/dev/zero")
            launch("pw-record", "--raw", "--target", "sgv2.sense.j316", "-P", "node.name=direct-sense", "-")
            ids, links = wait_for(
                lambda _, l: {
                    ("voicing-out", gen.PROTECT_INPUT),
                    ("direct-spk", "sgv2.voicing.j316"),
                    ("direct-hold", "sgv2.voicing.j316"),
                    ("sgv2.mic.j316", "direct-sense"),
                } <= l,
                "explicit internal targets redirected",
            )
            for out_n, in_n in links:
                self.assertNotIn(in_n, ("sgv2.speaker.j316", "sgv2.hold.j316"))
                self.assertNotEqual(out_n, "sgv2.sense.j316")

            # Explicit target by serial with node.dont-fallback=true is rejected without linking.
            spk_id, spk_serial = ids["sgv2.speaker.j316"]
            strict = subprocess.run(
                ["pw-play", "--raw", "--target", str(spk_serial),
                 "-P", "node.name=strict-spk node.dont-fallback=true", "/dev/zero"],
                env=env, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                timeout=5,
            )
            self.assertNotEqual(strict.returncode, 0)

            # Moving an already-playing stream to sgv2.speaker.j316 via metadata leaves it on voicing.
            direct_id = ids["direct-spk"][0]
            subprocess.run(["pw-metadata", "-n", "default", "--", str(direct_id), "target.object", str(spk_serial)],
                           env=env, check=True, timeout=5)
            subprocess.run(["pw-metadata", "-n", "default", "--", str(direct_id), "target.node", str(spk_id), "Spa:Id"],
                           env=env, check=True, timeout=5)
            time.sleep(0.3)
            _, links = snapshot()
            self.assertIn(("direct-spk", "sgv2.voicing.j316"), links)
            self.assertNotIn(("direct-spk", "sgv2.speaker.j316"), links)

            # With no normal Audio/Sink present, find-best-target still never picks internal speaker/hold sinks.
            voicing.terminate()
            voicing.wait(timeout=5)
            wait_for(lambda s, _: "sgv2.voicing.j316" not in s, "voicing removed")
            launch("pw-play", "--raw", "-P", "node.name=orphan-play node.linger=true", "/dev/zero")
            time.sleep(0.4)
            _, links = snapshot()
            for _, in_n in links:
                self.assertNotIn(in_n, ("sgv2.speaker.j316", "sgv2.hold.j316"))

    def test_voicing_gate_is_per_physical_board_and_default_off(self):
        self.assertFalse(gen.voicing_enabled("j616s", {}))
        self.assertTrue(gen.voicing_enabled("j616s", {"voicing_pre": {"j616s": True}}))
        self.assertFalse(gen.voicing_enabled("j616c", {"voicing_pre": {"j616s": True}}))
        for value in (False, "true", 1, None):
            self.assertFalse(gen.voicing_enabled("j616s", {"voicing_pre": {"j616s": value}}))
        # Shipped gate (Ryan 2026-11-07, Plan A tonight): the four qualified test
        # boards together, every other board keeps the interim graph.
        on = sorted(gen.fixture(m)["hw"]["board"] for m in gen.machines() if gen.voicing_enabled(gen.fixture(m)["hw"]["board"]))
        self.assertEqual(on, ["j316s", "j413", "j616s", "j700"])

    def test_voicing_bound_is_validated_and_never_positive(self):
        self.assertIsNone(gen.voicing_bound("AID35", {}))
        self.assertEqual(gen.voicing_bound("AID35", {"voicing_pre_bound_db": {"AID35": [0, -1.5]}}), [0.0, -1.5])
        for bad in ([0.1], ["-1"], [True], -1.0, [-13.0], [float("nan")]):
            with self.assertRaises(ValueError):
                gen.voicing_bound("AID35", {"voicing_pre_bound_db": {"AID35": bad}})
        for m in gen.machines():
            c, w = gen.machine(m)
            b = gen.voicing_bound(c["aid"])
            if gen.voicing_enabled(c.get("board", m)) and b is not None:
                self.assertEqual(len(b), c["amps"])

    def test_the_speaker_tables_are_keyed_by_the_bundles_speaker_identity(self):
        # Only speaker identities key the tables; an entry left under a board
        # name refuses the table instead of being skipped (that Mac would
        # lose its never-louder bound without a word).
        for table, value in (("voicing_pre_bound_db", [-0.5, -0.5]), ("voicing_pre_lowpass", {"hz": 17400, "order": 8})):
            for key in ("j413", "aid13", "AID", "AID13 ", "13", ""):
                with self.assertRaises(ValueError, msg=(table, key)):
                    gen.speaker_table(table, {table: {key: value}})
            with self.assertRaises(ValueError):
                gen.speaker_table(table, {table: [value]})
            self.assertEqual(gen.speaker_table(table, {table: {"AID44": value}}), {"AID44": value})
        lookup = {"voicing_pre_bound_db": gen.voicing_bound, "voicing_pre_lowpass": gen.voicing_lowpass}
        for table, value in (("voicing_pre_bound_db", [-0.5, -0.5]), ("voicing_pre_lowpass", {"hz": 17400, "order": 8})):
            with self.assertRaises(ValueError):
                lookup[table]("AID44", {table: {"AID44": value, "j700": value}})
        # The shipped tables: one entry, the J413's speakers (AID13), woofers
        # -0.043 dB; it reaches the J413's graph through the bundle's AID.
        gate = gen.load_gate()
        self.assertEqual(gen.speaker_table("voicing_pre_bound_db", gate), {"AID13": [-0.043, -0.043, 0.0, 0.0]})
        self.assertEqual(gen.speaker_table("voicing_pre_lowpass", gate), {})
        c, w = gen.machine("j413")
        self.assertEqual(c["aid"], "AID13")
        conf = gen.pipewire_conf("j413", c, w, voicing_pre=True)
        # two woofer trims in each of the sink's two variants (stereo, and
        # spatial in front of the same voicing)
        self.assertEqual(conf.count('"Mult" = 0.995061676'), 4)
        self.assertEqual(gen.voicing_conf("j413", c, w, spatial=True).count('"Mult" = 0.995061676'), 2)
        # The same description from another speaker gets no J413 trim.
        other = gen.pipewire_conf("j413", dict(c, aid="AID21"), w, voicing_pre=True)
        self.assertNotIn("label = linear", other)
        # No speaker identity, or one no table key can match: the voicing
        # refuses rather than run untrimmed (the J413 would lose its bound).
        for missing in (None, "", 13, "13", "aid13", "AID13 ", "synthetic", "-"):
            with self.assertRaises(ValueError):
                gen.voicing_conf("j413", dict(c, aid=missing), w)
        bare = {k: v for k, v in c.items() if k != "aid"}
        with self.assertRaises(ValueError):
            gen.voicing_conf("j413", bare, w)
        # The fixtures carry the real identity where the bundle's is known,
        # else "-": those refuse the voicing exactly as a running Mac would.
        known = {"j316": "AID9", "j413": "AID13", "j616": "AID35", "j700": "AID44"}
        for m in gen.machines():
            fc, fw = gen.machine(m)
            if m in known:
                self.assertEqual(fc["aid"], known[m])
                gen.voicing_conf(m, fc, fw)
            else:
                self.assertEqual(fc["aid"], "-", m)
                with self.assertRaises(ValueError):
                    gen.voicing_conf(m, fc, fw)
        # The interim graph reads no speaker table, so it needs no identity.
        self.assertEqual(gen.pipewire_conf("j413", bare, w, voicing_pre=False), gen.pipewire_conf("j413", c, w, voicing_pre=False))

    def test_voicing_lowpass_is_interim_validated_and_only_on_the_j700(self):
        self.assertIsNone(gen.voicing_lowpass("AID44", {}))
        self.assertEqual(gen.voicing_lowpass("AID44", {"voicing_pre_lowpass": {"AID44": {"hz": 17400, "order": 8}}}), (17400.0, 8))
        for bad in ({"hz": 17400}, {"hz": 17400, "order": 7}, {"hz": 17400, "order": 8.0}, {"hz": "17400", "order": 8},
                    {"hz": True, "order": 8}, {"hz": 500, "order": 8}, {"hz": 30000, "order": 8}, {"hz": float("nan"), "order": 8},
                    {"hz": 17400, "order": 8, "gain": 0}, [17400, 8], 17400):
            with self.assertRaises(ValueError):
                gen.voicing_lowpass("AID44", {"voicing_pre_lowpass": {"AID44": bad}})
        # Butterworth pole-pair Qs (order 2: 1/sqrt(2); order 8: the four classic values)
        self.assertAlmostEqual(gen.butterworth_q(2)[0], 2 ** -0.5, places=12)
        self.assertEqual([round(q, 4) for q in gen.butterworth_q(8)], [2.5629, 0.9, 0.6013, 0.5098])
        # Shipped gate: no board needs the interim band limit since the AID44 ControlFreak saturation
        # law is exact (2026-11-08); the mechanism stays for a future open law.
        on = sorted(m for m in gen.machines() if gen.voicing_lowpass(gen.machine(m)[0]["aid"]) is not None)
        self.assertEqual(sorted(set(on)), [])
        for m in gen.machines():
            c, w = voiced(m)
            conf = gen.pipewire_conf(m, c, w, voicing_pre=True)
            lp = gen.voicing_lowpass(c["aid"])
            if lp is None:
                self.assertNotIn("bq_lowpass", conf)
                self.assertIn('inputs = [ "voicing:in_0" "voicing:in_1" ]', conf)
                continue
            hz, order = lp
            self.assertEqual(conf.count("label = bq_lowpass"), order)
            self.assertEqual(conf.count(f'"Freq" = {hz:.1f}'), order)
            self.assertIn('inputs = [ "lp0s0:In" "lp1s0:In" ]', conf)
            for ch in (0, 1):
                self.assertIn(f'{{ output = "lp{ch}s{order // 2 - 1}:Out" input = "voicing:in_{ch}" }}', conf)
        # A corner at or above Nyquist refuses the board.
        m = next(m for m in gen.machines() if gen.fixture(m)["hw"]["board"] == "j700")
        c, w = gen.machine(m)
        orig = gen.voicing_lowpass
        try:
            gen.voicing_lowpass = lambda aid, gate=None: (24000.0, 8)
            with self.assertRaises(ValueError):
                gen.voicing_conf(m, c, w)
        finally:
            gen.voicing_lowpass = orig

    def test_both_modes_target_the_same_protect_input_and_only_generated_mode_owns_volume(self):
        for m in gen.machines():
            c, w = voiced(m)
            interim = gen.pipewire_conf(m, c, w, voicing_pre=False)
            generated = gen.pipewire_conf(m, c, w, voicing_pre=True)
            self.assertNotIn('sgv2.stage = "voicing-pre"', interim)
            self.assertEqual(generated.count("context.modules = ["), 1)
            self.assertIn(f'target.object = "{gen.PROTECT_INPUT}"', generated)
            self.assertIn('audio.position = [ FL FR ]', generated)
            self.assertIn('capture.volumes = [ { control = "voicing:volume"', generated)
            self.assertIn('scale = cubic', generated)
            self.assertIn('scale = cubic soft-mute = false }', generated)
            b = gen.voicing_bound(c["aid"]) or []
            ports = " ".join(f'"b{lane}:Out"' if lane < len(b) and b[lane] < 0 else f'"voicing:out_{lane}"' for lane in w[0])
            self.assertIn(f'outputs = [ {ports} ]', generated)
            wp_old = gen.wireplumber_conf(m, c, voicing_pre=False)
            wp_new = gen.wireplumber_conf(m, c, voicing_pre=True)
            self.assertIn(f'/usr/share/asahi-audio/{m}/graph.json', wp_old)
            self.assertNotIn("create-filter", wp_new)
            self.assertNotIn("graph.json", wp_new)
            self.assertIn("node.disabled = true", wp_new)

    def test_voicing_sink_pins_channelmix_gain_to_unity(self):
        # PipeWire's filter-graph omits softMute/softVolumes when a Props
        # update repeats the current mute or channelVolumes, causing
        # audioconvert to clear have_soft_volume and apply channelVolumes a
        # second time ahead of voicing:volume (#335). Every generated voicing
        # sink must pin channelmix.{min,max}-volume = 1.0 in capture.props.
        for m in gen.machines():
            c, w = voiced(m)
            conf = gen.pipewire_conf(m, c, w, voicing_pre=True)
            sinks = conf.split(f'node.name = "sgv2.voicing.{m}"')[1:]
            self.assertEqual(len(sinks), 2 if gen.spatial_variant(c) else 1, m)
            for sink in sinks:
                voicing = sink.split("}", 1)[0]
                self.assertIn("channelmix.min-volume = 1.0", voicing, m)
                self.assertIn("channelmix.max-volume = 1.0", voicing, m)


    def test_no_volume_applies_to_carrier_or_behind_the_protection(self):
        # channelmix.disable still applies volumes (up to +20 dB): every
        # carrier node locks volumes so nothing can mute or scale it and drop
        # the carrier, while the two nodes behind the limiter also refuse any
        # audioconvert filter graph.
        for m in gen.machines():
            c, w = voiced(m)
            n = gen.names(m)
            for pre in (False, True):
                conf = gen.pipewire_conf(m, c, w, voicing_pre=pre)
                blocks = re.findall(r"(?:args|capture\.props|playback\.props) = \{(.*?)\n\s*\}", conf, re.S)
                locked = [re.search(r'node\.name\s*=\s*"([^"]+)"', b)[1] for b in blocks
                          if re.search(r"(?m)^\s*channelmix\.lock-volumes\s*=\s*true$", b)]
                expected_locked = [n["speaker"]]
                if c["sense"]:
                    expected_locked.append(n["sense"])
                expected_locked.extend([n["protect"], n["protect_out"]])
                self.assertEqual(locked, expected_locked, (m, pre))
                self.assertNotIn(f"sgv2.voicing.{m}", locked, (m, pre))
                nograph = [re.search(r'node\.name\s*=\s*"([^"]+)"', b)[1] for b in blocks
                           if re.search(r"(?m)^\s*audioconvert\.filter-graph\.disable\s*=\s*true$", b)]
                self.assertEqual(nograph, [n["speaker"], n["protect_out"]], (m, pre))

    def test_voicing_sink_starts_quiet_where_no_volume_was_saved(self):
        # WirePlumber starts a sink with no device route and no saved volume
        # at 1.0 (100 %): full volume at the first login screen.
        for m in gen.machines():
            c, w = voiced(m)
            conf = gen.pipewire_conf(m, c, w, voicing_pre=True)
            sinks = conf.split(f'node.name = "sgv2.voicing.{m}"')[1:]
            self.assertTrue(sinks, m)
            for sink in sinks:
                self.assertIn("state.default-volume = 0.064", sink.split("}", 1)[0], m)

    # speakerguardd#355: one speaker sink. A Mac with spatial audio lists
    # "<Mac> Speakers" once, with the spatial renderer in front of the
    # voicing; the protect stage, the amps, the sense and the hold are
    # unchanged, and a mono Mac's graph is exactly as before.

    @staticmethod
    def voicing_modules(conf):
        """The voicing filter-chain modules of a generated speaker graph."""
        mods = conf.split("    { name = libpipewire-module-filter-chain\n")[1:]
        # the last one ends the context.modules list
        return [mod.removesuffix("]\n").rstrip() for mod in mods if 'sgv2.stage = "voicing-pre"' in mod]

    @staticmethod
    def visible_sinks(text):
        """(node.name, priority.session) of every node a desktop lists as an
        output: media.class exactly Audio/Sink."""
        out = []
        for block in re.split(r"capture\.props\s*=\s*\{|args\s*=\s*\{", text)[1:]:
            props = block.split("}", 1)[0]
            if re.search(r'media\.class\s*=\s*"Audio/Sink"', props):
                name = re.search(r'node\.name\s*=\s*"([^"]+)"', props).group(1)
                prio = re.search(r"priority\.session\s*=\s*(\d+)", props)
                out.append((name, int(prio.group(1)) if prio else None))
        return out

    def test_a_spatial_mac_has_one_speaker_sink_with_the_renderer_in_front(self):
        seen = []
        for m in gen.machines():
            c, w = voiced(m)
            if not gen.spatial_variant(c):
                continue
            seen.append(m)
            conf = gen.pipewire_conf(m, c, w, voicing_pre=True)
            stereo, spatial = self.voicing_modules(conf)
            prop = gen.spatial_property(m)
            # complementary load conditions on the fragment's property:
            # exactly one of the two loads, with or without the fragment
            self.assertIn(f"condition = [ {{ {prop} = !true }} ]", stereo)
            self.assertIn(f"condition = [ {{ {prop} = true }} ]", spatial)
            # each variant is the one visible speaker sink, under the same
            # name, description and default priority as before
            for mod in (stereo, spatial):
                self.assertEqual(self.visible_sinks(mod), [(f"sgv2.voicing.{m}", 1000)], m)
                self.assertIn(f'node.description = "{gen.speakers_name(c)}"', mod)
            self.assertIn("audio.channels = 2\n", stereo)
            self.assertIn("audio.position = [ FL FR ]", stereo)
            self.assertIn(f"audio.channels = {gen.SPATIAL_CHANNELS}\n", spatial)
            self.assertIn(f"audio.position = {gen.SPATIAL_POSITIONS}", spatial)
            self.assertIn(f'{{ type = lv2 name = spatial plugin = "{gen.SPATIAL_PLUGIN}" }}', spatial)
            self.assertNotIn("name = spatial", stereo)
            self.assertIn("sgv2.spatial = true", spatial)
            # the renderer feeds the voicing's two inputs (or the band limit
            # in front of them); the sink's inputs are the renderer's 8 (7.1)
            ins = re.search(r"inputs = \[ (.*?) \]", stereo).group(1).split()
            for ch in (0, 1):
                self.assertIn(f'{{ output = "spatial:out_{ch}" input = {ins[ch]} }}', spatial)
            self.assertIn("inputs = [ " + " ".join(f'"spatial:in_{i}"' for i in range(gen.SPATIAL_CHANNELS)) + " ]", spatial)
            # everything after the renderer is the stereo sink's: the voicing
            # plugin, its trims, its outputs, the volume control, and the
            # output stream into the protect stage
            for key in ("outputs = [", "capture.volumes = [", "plugin = \"https://aurora-silicon.org/lv2/sgv2#voicing-"):
                self.assertEqual(stereo.split(key, 1)[1].split("\n", 1)[0], spatial.split(key, 1)[1].split("\n", 1)[0], (m, key))
            self.assertEqual(stereo.split("playback.props", 1)[1], spatial.split("playback.props", 1)[1], m)
            # and the protect stage, the amps, the sense and the hold are
            # byte for byte the graph without the spatial variant
            orig = gen.spatial_variant
            try:
                gen.spatial_variant = lambda c: False
                plain = gen.pipewire_conf(m, c, w, voicing_pre=True)
            finally:
                gen.spatial_variant = orig
            self.assertEqual(conf.split("    { name = libpipewire-module-filter-chain\n       flags = [ nofail ]\n       condition")[0],
                             plain.split("    { name = libpipewire-module-filter-chain\n       flags = [ nofail ]\n       args")[0], m)
            self.assertEqual(stereo.replace(f"       condition = [ {{ {prop} = !true }} ]\n", ""),
                             self.voicing_modules(plain)[0], m)
            # the fragment selects the variant and adds no node of its own
            frag = gen.spatial_pipewire_conf(m, c["name"], gen.SPATIAL_RATE, family=c.get("family"))
            self.assertIn(f"{prop} = true", frag)
            self.assertNotIn("context.modules", frag)
            self.assertNotIn("context.objects", frag)
            self.assertNotIn("node.name", frag)
            self.assertNotIn("sgv2.spatial.", conf.replace(prop, ""))
        self.assertEqual(seen, [m for m in gen.machines() if gen.machine(m)[0]["amps"] >= 2])
        self.assertTrue({"j316", "j413", "j616", "j700"} <= set(seen))

    def test_a_mono_mac_keeps_its_one_stereo_sink_unchanged(self):
        mono = [m for m in gen.machines() if gen.machine(m)[0]["amps"] < 2]
        self.assertIn("j473", mono)
        for m in mono:
            c, w = voiced(m)
            self.assertFalse(gen.spatial_variant(c))
            conf = gen.pipewire_conf(m, c, w, voicing_pre=True)
            mods = self.voicing_modules(conf)
            self.assertEqual(len(mods), 1, m)
            self.assertNotIn("condition", conf)
            self.assertNotIn("spatial", conf)
            self.assertEqual(self.visible_sinks(conf), [(f"sgv2.voicing.{m}", 1000)])
        # a multi-amp Mac at a rate no spatial blob is compiled for keeps the
        # stereo sink only (the renderer would be silent)
        c, w = voiced("j616")
        odd = dict(c, rate=44100)
        self.assertFalse(gen.spatial_variant(odd))
        self.assertNotIn("condition", gen.pipewire_conf("j616", odd, w, voicing_pre=True))

    def test_remembered_speaker_defaults_land_on_the_one_sink(self):
        # WirePlumber remembers a default by node.name. The one sink keeps
        # the voicing sink's name, so a default on sgv2.voicing.<m> stays
        # valid with or without spatial audio. No generated file names a
        # node sgv2.spatial.<m> any more: a default remembered on it finds
        # no node, and WirePlumber falls back to its previous default or the
        # highest priority.session, the one speaker sink at 1000 (no other
        # speakerguardd node is above 0 but the microphone source).
        for m in gen.machines():
            c, w = voiced(m)
            texts = [gen.pipewire_conf(m, c, w, voicing_pre=True)]
            if gen.spatial_variant(c):
                texts.append(gen.spatial_pipewire_conf(m, c["name"], family=c.get("family")))
            joined = "\n".join(texts)
            self.assertNotIn(f'"sgv2.spatial.{m}"', joined)
            self.assertNotIn(f'"sgv2.spatial.{m}.out"', joined)
            names = {n for n, _ in self.visible_sinks(joined)}
            self.assertEqual(names, {f"sgv2.voicing.{m}"}, m)
        for path, text in gen.outputs():
            self.assertNotRegex(text, r'node\.name\s*=\s*"sgv2\.spatial\.', path)

    def test_the_protect_input_is_internal(self):
        # A desktop that lists it, or resolves its volume keys through the
        # voicing to it, would change its volume and drop the carrier.
        for m in gen.machines():
            c, w = voiced(m)
            for pre in (False, True):
                conf = gen.pipewire_conf(m, c, w, voicing_pre=pre)
                block = conf.split(f'node.name          = "{gen.PROTECT_INPUT}"', 1)[1].split("}", 1)[0]
                self.assertIn('media.class        = "Audio/Sink/Internal"', block)

    def test_the_amps_and_sense_are_one_internal_link_group(self):
        # wpctl and other session tools list a node with a link group as part
        # of a graph, not as a device sink or source; the group is the same
        # set as node.group, so the drivers do not change.
        for m in gen.machines():
            c, w = voiced(m)
            n = gen.names(m)
            for pre in (False, True):
                conf = gen.pipewire_conf(m, c, w, voicing_pre=pre)
                for node in ("speaker", "sense") if c["sense"] else ("speaker",):
                    block = conf.split(f'node.name              = "{n[node]}"', 1)[1].split("}", 1)[0]
                    self.assertIn(f'node.link-group        = "{n["group"]}"', block)
                    self.assertIn(f'node.group             = "{n["group"]}"', block)
                    self.assertIn('/Internal"', block)

    def test_every_sink_of_the_graph_holds_the_pcm_rate(self):
        # The amps PCM runs at audio.rate with resampling off. A start after
        # a grant, a wake or a boot takes the highest rate of a driver's
        # followers, and while the amps wait for their grant the voicing
        # sink runs on another driver at a playing client's rate: a 44.1 kHz
        # client then wedged the path (the amps can never start). The amps
        # sink, the protect stage and the voicing sink hold the PCM rate.
        for m in gen.machines():
            c, w = voiced(m)
            for voicing_pre in (False, True):
                text = gen.pipewire_conf(m, c, w, voicing_pre=voicing_pre)
                sink = text.split("factory.name           = api.alsa.pcm.sink", 1)[1].split("}", 1)[0]
                self.assertIn(f"audio.rate             = {c['rate']}", sink)
                self.assertIn(f"node.force-rate        = {c['rate']}", sink)
                protect = text.split(f'node.name          = "{gen.names(m)["protect"]}"', 1)[1].split("}", 1)[0]
                self.assertIn(f"node.force-rate    = {c['rate']}", protect)
                if voicing_pre:
                    voicing = text.split(f'node.name = "sgv2.voicing.{m}"', 1)[1].split("}", 1)[0]
                    self.assertIn(f"node.force-rate = {c['rate']}", voicing)

    def test_the_protect_stage_runs_only_while_fed_or_linked_and_the_hold_has_no_device(self):
        # No always-process: with nothing playing the stage and the voicing
        # stop. Its output is not passive, so a link to the amps or to the
        # hold keeps it running without a client. The hold is a null-audio-sink
        # with no device, outside the amps' group (a link to it never wakes
        # the amps), acting as the priority-0 timer driver for the pre-grant
        # group at the PCM rate and 512-frame locked quantum (#431).
        for m in gen.machines():
            c, w = voiced(m)
            n = gen.names(m)
            for pre in (False, True):
                text = gen.pipewire_conf(m, c, w, voicing_pre=pre)
                self.assertNotIn("always-process", text)
                out = text.split(f'node.name          = "{n["protect_out"]}"', 1)[1].split("}", 1)[0]
                self.assertIn("node.passive       = false", out)
                hold = text.split(f'node.name              = "{n["hold"]}"', 1)[1].split("}", 1)[0]
                self.assertIn("support.null-audio-sink", text.split(f'node.name              = "{n["hold"]}"', 1)[0].rsplit("{", 2)[-1])
                self.assertIn("node.driver            = true", hold)
                self.assertIn("priority.driver        = 0", hold)
                self.assertIn('media.class            = "Audio/Sink/Internal"', hold)
                self.assertIn("node.autoconnect       = false", hold)
                self.assertIn(f"node.force-rate        = {c['rate']}", hold)
                self.assertIn(f"audio.channels         = {c['amps']}", hold)
                self.assertIn(f'node.group             = "{n["pregrant_group"]}"', hold)
                self.assertNotIn(n["group"], hold)
                self.assertNotIn("node.link-group", hold)
                self.assertNotIn("api.alsa", hold)

    def test_pregrant_chain_uses_hold_as_timer_driver_outside_amps_group(self):
        # #431: before the grant and during the post-withdrawal hold, the
        # speaker chain forces a 512-frame quantum. Without a driver in its
        # own node.group, PipeWire attaches it to an active unrelated driver
        # (such as the built-in microphone array at 1024 frames), yanking the
        # mic quantum 1024->512->1024 on every grant and withdrawal. Using the
        # existing null-audio-sink hold as the priority-0 driver for
        # sgv2.pregrant.<m> avoids support.node.driver's upstream withdrawal
        # catch-up xrun burst (stale last_time) while keeping the amps unwoken
        # before grant and letting the amps (priority 2000) take over on grant.
        for m in gen.machines():
            c, w = voiced(m)
            n = gen.names(m)
            for pre in (False, True):
                text = gen.pipewire_conf(m, c, w, voicing_pre=pre)
                self.assertNotIn("factory.name           = support.node.driver", text)
                hold_head, hold_rest = text.split(f'node.name              = "{n["hold"]}"', 1)
                hold = hold_rest.split("}", 1)[0]
                self.assertIn("support.null-audio-sink", hold_head.rsplit("{", 2)[-1])
                self.assertIn(f'node.group             = "{n["pregrant_group"]}"', hold)
                self.assertNotIn(n["group"], hold)
                self.assertIn("node.driver            = true", hold)
                self.assertIn("priority.driver        = 0", hold)
                self.assertIn(f"node.force-rate        = {c['rate']}", hold)
                self.assertIn(f"node.force-quantum     = {gen.QUANTUM}", hold)
                self.assertIn("node.lock-quantum      = true", hold)
                self.assertNotIn("always-process", hold)
                self.assertNotIn("api.alsa", hold)
                members = [n["hold"], n["protect"], n["protect_out"]]
                if pre:
                    members.extend([f"sgv2.voicing.{m}", f"sgv2.voicing.{m}.out"])
                for node in members:
                    block = text.split(f'"{node}"', 1)[1].split("}", 1)[0]
                    self.assertIn(f'"{n["pregrant_group"]}"', block, (m, pre, node))
                    self.assertNotIn(f'"{n["group"]}"', block, (m, pre, node))

    def test_the_speaker_graph_runs_on_a_dedicated_rt_data_loop(self):
        # Full-duplex calls run the built-in microphone filter-chain on
        # data-loop.0 alongside the 512-frame speaker protection graph.
        # Isolating every node of the speaker graph onto a dedicated RT loop
        # (class sgv2.speakers) keeps non-speaker nodes on data-loop.0
        # (class data.rt) from blocking the speaker period deadline.
        for m in gen.machines():
            c, w = voiced(m)
            n = gen.names(m)
            for pre in (False, True):
                text = gen.pipewire_conf(m, c, w, voicing_pre=pre)
                self.assertIn("context.data-loops = [", text)
                self.assertIn("loop.class   = data.rt", text)
                self.assertIn("thread.name  = data-loop.0", text)
                self.assertIn(f"loop.class   = {gen.SPEAKER_LOOP_CLASS}", text)
                self.assertIn(f"thread.name  = {gen.SPEAKER_LOOP_NAME}", text)
                node_names = [n["speaker"], n["hold"], n["protect"], n["protect_out"]]
                if c["sense"]:
                    node_names.append(n["sense"])
                if pre:
                    node_names.extend([f"sgv2.voicing.{m}", f"sgv2.voicing.{m}.out"])
                for node in node_names:
                    block = text.split(f'"{node}"', 1)[1].split("}", 1)[0]
                    self.assertIn(f'"{gen.SPEAKER_LOOP_NAME}"', block, (m, pre, node))
                    self.assertIn(f'"{gen.SPEAKER_LOOP_CLASS}"', block, (m, pre, node))
            d = gen.mic_machine(m)
            if d is not None:
                mic = gen.mic_pipewire_conf(d)
                self.assertNotIn("context.data-loops", mic, m)
                self.assertNotIn(gen.SPEAKER_LOOP_NAME, mic, m)
                self.assertNotIn(gen.SPEAKER_LOOP_CLASS, mic, m)

    def test_every_speaker_node_holds_the_amps_quantum_from_the_first_frame(self):
        # #417: a node held at the PCM rate but not at its quantum lets the
        # pre-grant driver run at a client's quantum (2048 for pw-cat), and
        # the handoff to the amps' sink at QUANTUM drops the rest of the
        # first buffer: the opening of a sound after idle.
        for m in MACHINES:
            with open(os.path.join(HERE, "..", "pipewire", f"sgv2-{m}.conf")) as f:
                conf = f.read()
            props = re.findall(r"(?:args|capture\.props|playback\.props) = \{(.*?)\n\s*\}", conf, re.S)
            held = [b for b in props if "node.force-rate" in b]
            self.assertGreaterEqual(len(held), 3, m)
            for b in held:
                name = re.search(r'node\.name\s*=\s*"([^"]+)"', b)
                q = re.search(r"node\.force-quantum\s*=\s*(\d+)", b)
                self.assertIsNotNone(q, f"{m}: {name and name.group(1)} forces the rate but not the quantum")
                self.assertEqual(int(q.group(1)), gen.QUANTUM, m)

    def test_generated_files_are_current(self):
        import subprocess
        import sys

        r = subprocess.run([sys.executable, "-I", os.path.join(HERE, "gen.py"), "--check"], capture_output=True)
        self.assertEqual(r.returncode, 0, r.stdout.decode())


class Report(unittest.TestCase):
    def setUp(self):
        if not os.path.exists("/proc/self/stat"):
            # not Linux: name a writer without /proc
            sgs._WRITER = (os.getpid(), 4242)

    def test_each_report_names_its_live_writer(self):
        import tempfile

        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "session")
            self.assertTrue(sgs.write_report(path, True, True))
            fields = dict(w.split("=") for w in open(path).read().split())
            self.assertEqual(int(fields["pid"]), os.getpid())
            if os.path.exists("/proc/self/stat"):
                self.assertEqual(int(fields["start"]), sgs.own_start())
            self.assertEqual(sorted(fields), ["carrier", "links", "mono_ns", "pid", "start"])

    def test_the_report_is_renamed_into_place_whole_and_group_readable(self):
        import stat
        import tempfile

        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "session")
            # a reader holding the old report keeps it whole
            self.assertTrue(sgs.write_report(path, True, True))
            old = open(path, "rb")
            self.assertTrue(sgs.write_report(path, False, True))
            first = old.read().decode()
            self.assertTrue(first.startswith("links=1 carrier=1 mono_ns=") and first.endswith("\n"))
            now = open(path).read()
            self.assertTrue(now.startswith("links=0 carrier=1 mono_ns=") and now.endswith("\n"), now)
            self.assertEqual(stat.S_IMODE(os.stat(path).st_mode), 0o640)
            self.assertEqual(sorted(os.listdir(d)), ["session"])
            # the stamp is CLOCK_MONOTONIC, the supervisor's clock
            import time

            t = int(now.split("mono_ns=")[1].split()[0])
            self.assertLessEqual(abs(time.monotonic_ns() - t), 1_000_000_000)

    def test_an_unwritable_directory_reports_failure(self):
        self.assertFalse(sgs.write_report("/nonexistent-dir/session", True, True))


class IdleWatch(unittest.TestCase):
    def test_hold_watch_wakes_on_created_dir_hold_file_and_helper_restart(self):
        import select
        import tempfile

        with tempfile.TemporaryDirectory() as d:
            sleep_hold = os.path.join(d, "speakerguardd-sleep", "hold")
            selfcheck = os.path.join(d, "speakerguardd-selfcheck", "active")
            helper_dir = os.path.join(d, "helper")
            os.mkdir(helper_dir, 0o750)
            report = os.path.join(helper_dir, "session")
            w = sgs.HoldWatch((sleep_hold, selfcheck), report)
            self.addCleanup(w.close)
            if not w.active:
                self.skipTest("inotify unavailable")
            # Unrelated file in parent dir does not trigger a hit.
            with open(os.path.join(d, "unrelated"), "w") as f:
                f.write("x")
            r, _, _ = select.select([w.fd], [], [], 0.2)
            self.assertEqual(r, [w.fd])
            self.assertFalse(w.drain())
            # Creating the sleep directory and hold file wakes immediately.
            os.mkdir(os.path.dirname(sleep_hold))
            r, _, _ = select.select([w.fd], [], [], 0.2)
            self.assertEqual(r, [w.fd])
            self.assertTrue(w.drain())
            # A subsequent hold write inside the now-watched dir wakes too.
            with open(sleep_hold, "w") as f:
                f.write("since_ns=1\n")
            r, _, _ = select.select([w.fd], [], [], 0.2)
            self.assertEqual(r, [w.fd])
            self.assertTrue(w.drain())
            # Writing our own report inside helper_dir must NOT count as a
            # supervisor-restart hit (fchmod on .session.<pid> has a child name).
            self.assertTrue(sgs.write_report(report, True, True))
            r, _, _ = select.select([w.fd], [], [], 0.05)
            if r:
                self.assertFalse(w.drain())
            # Supervisor restart (chmod on helper_dir) or deleted report DOES wake.
            os.chmod(helper_dir, 0o750)
            r, _, _ = select.select([w.fd], [], [], 0.2)
            self.assertEqual(r, [w.fd])
            self.assertTrue(w.drain())
            os.unlink(report)
            r, _, _ = select.select([w.fd], [], [], 0.2)
            self.assertEqual(r, [w.fd])
            self.assertTrue(w.drain())
            # Renaming the idle report away must also wake the watch.
            self.assertTrue(sgs.write_report(report, True, True))
            r, _, _ = select.select([w.fd], [], [], 0.05)
            if r:
                w.drain()
            os.rename(report, report + ".old")
            r, _, _ = select.select([w.fd], [], [], 0.2)
            self.assertEqual(r, [w.fd])
            self.assertTrue(w.drain())

    def test_hold_watch_degrades_when_target_dir_watch_fails_or_replaces(self):
        import select
        import tempfile

        with tempfile.TemporaryDirectory() as d:
            sleep_dir = os.path.join(d, "speakerguardd-sleep")
            os.mkdir(sleep_dir)
            sleep_hold = os.path.join(sleep_dir, "hold")
            selfcheck = os.path.join(d, "speakerguardd-selfcheck", "active")
            helper_dir = os.path.join(d, "rt", "1000", "helper")
            os.makedirs(helper_dir)
            report = os.path.join(helper_dir, "session")
            w = sgs.HoldWatch((sleep_hold, selfcheck), report)
            self.addCleanup(w.close)
            if not w.active:
                self.skipTest("inotify unavailable")
            # Replacing an ancestor above helper_dir wakes and rebinds.
            rt_dir = os.path.join(d, "rt")
            rt_old = os.path.join(d, "rt.old")
            os.rename(rt_dir, rt_old)
            r, _, _ = select.select([w.fd], [], [], 0.2)
            self.assertEqual(r, [w.fd])
            self.assertTrue(w.drain())
            os.makedirs(helper_dir)
            w.sync()
            self.assertTrue(w.active)
            # If watching an existing target dir fails, active must be False so
            # the helper falls back to the 250 ms cadence.
            w._drop(sleep_dir)
            orig_add = w._libc.inotify_add_watch
            try:
                w._libc.inotify_add_watch = lambda fd, path, mask: -1 if path == os.fsencode(sleep_dir) else orig_add(fd, path, mask)
                w.sync()
                self.assertFalse(w.active)
            finally:
                w._libc.inotify_add_watch = orig_add
            w.sync()
            self.assertTrue(w.active)
            # Queue overflow must rebuild the inotify fd from scratch so
            # lost kernel watches are re-established.
            old_fd = w.fd
            os.close(old_fd)
            rfd, wfd = os.pipe()
            os.set_blocking(rfd, False)
            w.fd = rfd
            try:
                os.write(wfd, sgs._IN_EVENT_HDR.pack(-1, sgs._IN_Q_OVERFLOW, 0, 0))
                self.assertTrue(w.drain())
            finally:
                os.close(wfd)
            self.assertIsNotNone(w.fd)
            self.assertTrue(w.active)
            # Writing sleep_hold now wakes the rebuilt inotify fd (the old pipe
            # fd could never observe filesystem events).
            with open(sleep_hold, "w") as f:
                f.write("since_ns=2\n")
            r, _, _ = select.select([w.fd], [], [], 0.2)
            self.assertEqual(r, [w.fd])
            self.assertTrue(w.drain())
            # A symlinked hold directory cannot be treated as absent: active
            # must drop to False so the 250 ms fallback stays in effect.
            real_sleep = os.path.join(d, "real-sleep")
            os.rename(sleep_dir, real_sleep)
            os.symlink(real_sleep, sleep_dir)
            w.sync()
            self.assertFalse(w.active)

    def test_quiet_requires_no_hold_no_pending_and_settled_voicing_volume(self):
        g, _, s = build("j616", linked=False)
        self.assertTrue(s.is_quiet(g, False, False, False, False, hold_active=False))
        self.assertFalse(s.is_quiet(g, False, False, False, False, hold_active=True))
        s.vs_id, s.vs_settled = 42, False
        self.assertFalse(s.is_quiet(g, False, False, False, False, hold_active=False))
        s.vs_settled = True
        self.assertTrue(s.is_quiet(g, False, False, False, False, hold_active=False))
        s.pending[("x", 1)] = object()
        self.assertFalse(s.is_quiet(g, False, False, False, False, hold_active=False))
        s.pending.clear()
        s.unlink_sent[99] = 1.0
        self.assertFalse(s.is_quiet(g, False, False, False, False, hold_active=False))

    def test_report_needed_skips_unchanged_settled_idle_reports(self):
        key = (True, True, "0123456789abcdef", False, False)
        self.assertTrue(sgs.report_needed(False, key, key, True))
        self.assertFalse(sgs.report_needed(True, key, key, True))
        self.assertTrue(sgs.report_needed(True, key, key, False))
        self.assertTrue(sgs.report_needed(True, (False, True, "0123456789abcdef", False, False), key, True))
        self.assertTrue(sgs.report_needed(True, key, key, True, force=True))

    def test_spatial_filter_chain_upstream_of_voicing_walks_to_client(self):
        g, _, s = build("j616", linked=True)
        v_out = g.node_id("effect_output.j616-convolver")
        g.objs[v_out]["info"]["props"]["node.link-group"] = "fc.voicing"
        v_in = g.node("sgv2.voicing.j616", state="running", group="fc.voicing")
        v_in_p = g.port(v_in, "in", "FL")
        sp_in = g.node("sgv2.spatial.j616", state="running", group="fc.spatial")
        sp_out = g.node("sgv2.spatial.j616.out", state="running", group="fc.spatial")
        sp_in_p = g.port(sp_in, "in", "FL")
        sp_out_p = g.port(sp_out, "out", "FL")
        g.link(sp_out_p, v_in_p)
        self.assertEqual(s.clients(g), set())
        self.assertFalse(s.playing(g))
        self.assertEqual(s.check(g), (True, True))
        client = g.node("mpv", state="running")
        g.link(g.port(client, "out", "FL"), sp_in_p)
        self.assertEqual(s.clients(g), {client})
        self.assertTrue(s.playing(g))
        self.assertEqual(s.check(g), (True, True))



def ctl_id(name, iface=0, numid=1, index=0):
    """A control id as SNDRV_CTL_IOCTL_ELEM_LIST returns it, unpacked."""
    import struct

    return struct.unpack(sgs._ID_FMT, struct.pack(sgs._ID_FMT, numid, iface, 0, 0, name.encode(), index))


class FakeChild:
    def __init__(self, argv, **kw):
        self.argv = argv
        self.kw = kw
        self.returncode = None
        self.terminated = False

    def poll(self):
        return self.returncode

    def terminate(self):
        self.terminated = True
        self.returncode = -15

    def wait(self, timeout=None):
        return self.returncode

    def kill(self):
        self.returncode = -9


class FakePopen:
    def __init__(self):
        self.children = []
        self.fail = False

    def __call__(self, argv, **kw):
        if self.fail:
            raise FileNotFoundError(argv[0])
        c = FakeChild(argv, **kw)
        self.children.append(c)
        return c

    def running(self):
        return [c for c in self.children if c.returncode is None]


class FaultMessage(unittest.TestCase):
    class Proc:
        def __init__(self, rc):
            self.rc = rc

        def poll(self):
            return self.rc

    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        self.path = os.path.join(self.dir.name, "fault")
        self.rc = 0
        self.calls = []
        self.m = sgs.FaultMessage(self.path, popen=self.popen)

    def popen(self, argv, **kw):
        self.calls.append(argv)
        return self.Proc(self.rc)

    def write(self, why):
        with open(self.path, "w") as f:
            f.write(why + "\n")

    def test_nothing_is_shown_without_a_fault(self):
        for t in range(10):
            self.m.step(float(t))
        self.assertEqual(self.calls, [])

    def test_a_fault_is_shown_once_and_again_only_when_it_is_another(self):
        self.write("Left Tweeter (bits 0x01, group off false)")
        for t in range(20):
            self.m.step(float(t))
        self.assertEqual(len(self.calls), 1)
        # the supervisor starts again after a sleep and latches the same fault
        os.unlink(self.path)
        self.m.step(20.0)
        self.write("Left Tweeter (bits 0x01, group off false)")
        self.m.step(21.0)
        self.assertEqual(len(self.calls), 1)
        self.write("Left Woofer (bits 0x00, group off true)")
        self.m.step(22.0)
        self.assertEqual(len(self.calls), 2)

    def test_it_is_tried_again_until_the_desktop_can_show_it_but_not_forever(self):
        self.rc = 1
        self.write("x")
        self.m.step(0.0)
        self.m.step(1.0)
        self.assertEqual(len(self.calls), 1)
        self.rc = 0
        self.m.step(sgs.FAULT_RETRY_S)
        self.m.step(100.0)
        self.assertEqual(len(self.calls), 2)
        self.rc = 1
        self.write("y")
        with contextlib.redirect_stderr(io.StringIO()):
            for t in range(200, 200 + int(sgs.FAULT_RETRY_S) * (sgs.FAULT_TRIES + 20)):
                self.m.step(float(t))
        self.assertEqual(len(self.calls), 2 + sgs.FAULT_TRIES)

    def test_it_never_waits_for_a_message_in_progress(self):
        self.rc = None
        self.write("x")
        for t in range(100):
            self.m.step(float(t))
        self.assertEqual(len(self.calls), 1)

    def test_a_desktop_without_busctl_is_no_error(self):
        def missing(*a, **kw):
            raise FileNotFoundError("busctl")

        self.write("x")
        m = sgs.FaultMessage(self.path, popen=missing)
        with contextlib.redirect_stderr(io.StringIO()) as err:
            m.step(0.0)
            m.step(10.0)
        self.assertEqual(err.getvalue().count("\n"), 1)


class Notice(unittest.TestCase):
    """`notice`: aurora-speaker-upgrade's text on the desktop, once per login."""

    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.path, self.done = os.path.join(d.name, "text"), os.path.join(d.name, "done")
        self.now, self.calls, self.at = 0.0, [], {}

    def sleep(self, s):
        self.now += s
        for t in [t for t in self.at if t <= self.now]:
            self.at.pop(t)()

    def write(self):
        with open(self.path, "w") as f:
            f.write("run this command\n")

    def run_notice(self, desktop_from=0.0):
        def popen(argv, **kw):
            self.calls.append(argv)
            return FaultMessage.Proc(0 if self.now >= desktop_from else 1)

        self.assertEqual(sgs.notice_main(self.path, self.done, popen, self.sleep, lambda: self.now), 0)

    def test_the_text_is_shown_once_per_login(self):
        self.write()
        self.run_notice()
        self.run_notice()
        self.assertEqual(len(self.calls), 1)
        self.assertIn("run this command", self.calls[0])
        self.assertIn(sgs.NOTICE_TITLE, self.calls[0])

    def test_a_text_and_a_desktop_that_come_after_the_login_are_waited_for(self):
        self.at[20.0] = self.write
        self.run_notice(desktop_from=40.0)
        self.assertGreater(len(self.calls), 1)
        self.assertGreaterEqual(self.now, 40.0)
        self.assertTrue(os.path.exists(self.done))

    def test_without_a_text_it_ends_and_shows_nothing(self):
        self.run_notice()
        self.assertEqual(self.calls, [])
        self.assertFalse(os.path.exists(self.done))


class MicJackFollow(unittest.TestCase):
    """The built-in microphone's watcher (speakerguardd-session mic): the
    processed source's chain runs while the card's "Internal Mic Jack"
    reads connected (lid open), stops while it reads disconnected (lid
    closed), and runs always on a card without that control (speakerguardd#352)."""

    def test_the_jack_is_the_cards_internal_mic_jack(self):
        jack = ctl_id("Internal Mic Jack", numid=7)
        ids = [ctl_id("Speaker Protection", iface=2, numid=1), ctl_id("Headphone Jack", numid=2), jack,
               # the same name on another interface is no jack
               ctl_id("Internal Mic Jack", iface=2, numid=9)]
        self.assertEqual(sgs.mic_jack_id(ids), jack)
        # none, or two that cannot be told apart: no jack (the chain runs)
        self.assertIsNone(sgs.mic_jack_id(ids[:2]))
        self.assertIsNone(sgs.mic_jack_id([]))
        self.assertIsNone(sgs.mic_jack_id([jack, ctl_id("Internal Mic Jack", numid=8, index=1)]))
        self.assertIsNone(sgs.mic_jack_id([ctl_id("Internal Mic Jack Switch")]))

    def test_the_chain_runs_unless_the_jack_reads_disconnected(self):
        self.assertTrue(sgs.mic_want(True))
        self.assertTrue(sgs.mic_want(None))
        self.assertFalse(sgs.mic_want(False))

    def test_the_chain_follows_the_lid(self):
        pop = FakePopen()
        chain = sgs.MicChain(["pipewire", "-c", "/run/x.chain.conf"], popen=pop)
        t = 100.0
        # lid closed at start: no chain, so no "<Mac> Microphone"
        self.assertIsNone(chain.step(sgs.mic_want(False), t))
        self.assertEqual(pop.children, [])
        # opened: the chain starts at once, once
        for _ in range(3):
            self.assertIsNone(chain.step(sgs.mic_want(True), t))
        self.assertEqual(len(pop.children), 1)
        self.assertEqual(pop.children[0].argv, ["pipewire", "-c", "/run/x.chain.conf"])
        self.assertIs(pop.children[0].kw["preexec_fn"], sgs._die_with_parent)
        # closed: stopped
        t += 30
        chain.step(sgs.mic_want(False), t)
        self.assertTrue(pop.children[0].terminated)
        self.assertEqual(pop.running(), [])
        self.assertIsNone(chain.proc)
        # opened again, at once: a new chain
        self.assertIsNone(chain.step(sgs.mic_want(True), t + 0.01))
        self.assertEqual(len(pop.running()), 1)
        self.assertEqual(len(pop.children), 2)

    def test_a_chain_that_exits_is_started_again_with_a_growing_delay(self):
        pop = FakePopen()
        chain = sgs.MicChain(["pipewire"], popen=pop)
        t = 0.0
        chain.step(True, t)
        delays = []
        for _ in range(7):
            pop.children[-1].returncode = 1
            due = chain.step(True, t + 0.1)
            delays.append(due)
            self.assertEqual(pop.running(), [])
            t += 0.1 + due + 1e-6
            self.assertIsNone(chain.step(True, t))
            self.assertEqual(len(pop.running()), 1)
        self.assertEqual([round(d, 6) for d in delays], [1.0, 2.0, 4.0, 8.0, 16.0, 30.0, 30.0])
        # one that ran long enough starts again after the first delay
        pop.children[-1].returncode = 1
        self.assertAlmostEqual(chain.step(True, t + sgs.MIC_RESTART_RESET_S), sgs.MIC_RESTART_S)
        # and one that exits while the lid is closed is not started again
        # until it opens, then at once
        chain.step(True, t + 100)
        pop.children[-1].returncode = 0
        n = len(pop.children)
        self.assertIsNone(chain.step(False, t + 100.5))
        self.assertEqual(len(pop.children), n)
        self.assertIsNone(chain.step(True, t + 100.6))
        self.assertEqual(len(pop.children), n + 1)

    def test_a_chain_that_cannot_start_is_tried_again(self):
        pop = FakePopen()
        pop.fail = True
        chain = sgs.MicChain(["pipewire"], popen=pop)
        self.assertEqual(chain.step(True, 0.0), sgs.MIC_RESTART_S)
        pop.fail = False
        self.assertAlmostEqual(chain.step(True, 0.5), 0.5)
        self.assertEqual(pop.children, [])
        self.assertIsNone(chain.step(True, 1.0))
        self.assertEqual(len(pop.running()), 1)

    def test_a_card_that_is_not_there_has_no_jack(self):
        jack = sgs.MicJack("NoSuchCard-sgv2-test")
        self.assertIsNone(jack.fd)
        self.assertIsNone(jack.connected())
        self.assertFalse(jack.events)
        self.assertTrue(sgs.mic_want(jack.connected()))

    def test_the_jack_is_listed_and_read_by_its_id(self):
        import ctypes
        import struct

        ids = [ctl_id("Speaker Protection", iface=2, numid=3), ctl_id("Internal Mic Jack", numid=11)]
        state = {"value": 1}
        calls = []

        def ioctl(fd, req, buf, *a):
            calls.append(req)
            if req == sgs._ELEM_LIST:
                self.assertEqual(len(buf), sgs._LIST_SIZE)
                offset, space, used, count, pids = struct.unpack_from("IIIIQ", buf, 0)
                n = min(space, len(ids))
                for i in range(n):
                    raw = struct.pack(sgs._ID_FMT, *ids[i])
                    ctypes.memmove(pids + i * sgs._ID_SIZE, raw, len(raw))
                struct.pack_into("II", buf, 8, n, len(ids))
                return 0
            if req == sgs._ELEM_READ:
                self.assertEqual(struct.unpack_from(sgs._ID_FMT, buf, 0)[0], 11)
                struct.pack_into("q", buf, 72, state["value"])
                return 0
            if req == sgs._SUBSCRIBE_EVENTS:
                return 0
            raise AssertionError(req)

        jack = sgs.MicJack.__new__(sgs.MicJack)
        jack.fd = os.open(os.devnull, os.O_RDONLY)
        orig = sgs.fcntl.ioctl
        sgs.fcntl.ioctl = ioctl
        try:
            jack.id = sgs.mic_jack_id(jack._ids())
            self.assertEqual(jack.id[0], 11)
            self.assertIs(jack.connected(), True)
            state["value"] = 0
            self.assertIs(jack.connected(), False)
        finally:
            sgs.fcntl.ioctl = orig
            jack.close()
        self.assertIsNone(jack.connected())

    def test_a_card_that_goes_away_closes_the_control(self):
        import errno
        # end of file: the descriptor stays readable for ever, so drain closes it
        r, w = os.pipe()
        os.close(w)
        jack = sgs.MicJack.__new__(sgs.MicJack)
        jack.fd, jack.events, jack.id = r, True, ctl_id("Internal Mic Jack", numid=11)
        jack.drain()
        self.assertIsNone(jack.fd)
        self.assertFalse(jack.events)
        self.assertIsNone(jack.connected())
        self.assertTrue(sgs.mic_want(jack.connected()))
        # a read error (ENODEV after an unbind) closes it too
        jack = sgs.MicJack.__new__(sgs.MicJack)
        jack.fd, jack.events = os.open(os.devnull, os.O_RDONLY), True
        orig = sgs.os.read
        def gone(fd, n):
            raise OSError(errno.ENODEV, "No such device")
        sgs.os.read = gone
        try:
            jack.drain()
        finally:
            sgs.os.read = orig
        self.assertIsNone(jack.fd)
        self.assertFalse(jack.events)
        # nothing queued (EAGAIN) keeps the control
        r, w = os.pipe()
        os.set_blocking(r, False)
        jack = sgs.MicJack.__new__(sgs.MicJack)
        jack.fd, jack.events = r, True
        try:
            jack.drain()
            self.assertEqual(jack.fd, r)
            self.assertTrue(jack.events)
        finally:
            jack.close()
            os.close(w)

    def test_an_unreadable_jack_after_unbind_closes_the_control(self):
        import errno
        jack = sgs.MicJack.__new__(sgs.MicJack)
        jack.fd, jack.events = os.open(os.devnull, os.O_RDONLY), True
        jack.id = ctl_id("Internal Mic Jack", numid=11)
        orig = sgs.fcntl.ioctl
        def gone(*a):
            raise OSError(errno.ENODEV, "No such device")
        sgs.fcntl.ioctl = gone
        try:
            self.assertIsNone(jack.connected())
        finally:
            sgs.fcntl.ioctl = orig
        self.assertIsNone(jack.fd)
        self.assertFalse(jack.events)

    def _jack_card(self, td, ids, value):
        """A card "AppleJ516" registered as card 1 in a fake /proc/asound
        and /dev/snd, with the controls `ids` and the jack reading
        value["v"]; returns (proc_asound, dev_snd, opened control paths)."""
        import ctypes

        proc_asound = os.path.join(td, "asound")
        dev_snd = os.path.join(td, "snd")
        os.mkdir(proc_asound)
        os.mkdir(dev_snd)
        os.symlink("card1", os.path.join(proc_asound, "AppleJ516"))
        for n in (1, 4):
            with open(os.path.join(dev_snd, f"controlC{n}"), "w") as f:
                f.write("")

        def ioctl(fd, req, buf, *a):
            if req == sgs._ELEM_LIST:
                _, space, _, _, pids = struct.unpack_from("IIIIQ", buf, 0)
                n = min(space, len(ids))
                for i in range(n):
                    raw = struct.pack(sgs._ID_FMT, *ids[i])
                    ctypes.memmove(pids + i * sgs._ID_SIZE, raw, len(raw))
                struct.pack_into("II", buf, 8, n, len(ids))
                return 0
            if req == sgs._ELEM_READ:
                struct.pack_into("q", buf, 72, value["v"])
                return 0
            if req == sgs._SUBSCRIBE_EVENTS:
                return 0
            raise AssertionError(req)

        opened = []
        real_open = sgs.os.open

        def fake_open(path, flags, *a, **kw):
            if isinstance(path, str) and path.startswith(dev_snd):
                opened.append(path)
                if value.get("open_errno"):
                    raise OSError(value["open_errno"], os.strerror(value["open_errno"]), path)
            return real_open(path, flags, *a, **kw)

        saved = (sgs.fcntl.ioctl, sgs.os.open, sgs.log)
        sgs.fcntl.ioctl, sgs.os.open = ioctl, fake_open
        self.logs = []
        sgs.log = lambda *a: self.logs.append(" ".join(map(str, a)))

        def restore():
            sgs.fcntl.ioctl, sgs.os.open, sgs.log = saved
        self.addCleanup(restore)
        return proc_asound, dev_snd, opened

    def test_a_jack_whose_card_comes_back_is_followed_again(self):
        # An unbind (or the reprobe after a resume from disk) takes the card
        # away: the control is closed, so the removal can finish, and the
        # jack is followed again once the card registers again, here as
        # card 4. A card that is going away is not opened again.
        import errno
        value = {"v": 1}
        with tempfile.TemporaryDirectory() as td:
            proc_asound, dev_snd, opened = self._jack_card(
                td, [ctl_id("Speaker Protection", iface=2, numid=3), ctl_id("Internal Mic Jack", numid=11)], value)
            jack = sgs.MicJack("AppleJ516", proc_asound=proc_asound, dev_snd=dev_snd)
            self.addCleanup(jack.close)
            self.assertIsNotNone(jack.fd)
            self.assertTrue(jack.events)
            self.assertIs(jack.connected(), True)
            self.assertEqual(opened, [os.path.join(dev_snd, "controlC1")])
            # unbound: reads fail with ENODEV, the control is closed
            real_read = sgs.os.read

            def gone(fd, n):
                raise OSError(errno.ENODEV, "No such device")
            sgs.os.read = gone
            try:
                jack.drain()
            finally:
                sgs.os.read = real_read
            self.assertIsNone(jack.fd)
            self.assertIsNone(jack.connected())
            self.assertTrue(sgs.mic_want(jack.connected()))
            # still going away: its link is there, but the open fails
            value["open_errno"] = errno.ENODEV
            self.assertFalse(jack.ensure())
            self.assertIsNone(jack.fd)
            del value["open_errno"]
            # gone: no control is opened while it is not registered
            os.unlink(os.path.join(proc_asound, "AppleJ516"))
            n = len(opened)
            for _ in range(3):
                self.assertFalse(jack.ensure())
            self.assertEqual(len(opened), n)
            self.assertIsNone(jack.connected())
            # back as card 4, with the lid closed: followed again
            os.symlink("card4", os.path.join(proc_asound, "AppleJ516"))
            value["v"] = 0
            self.assertTrue(jack.ensure())
            self.assertEqual(opened[-1], os.path.join(dev_snd, "controlC4"))
            self.assertTrue(jack.events)
            self.assertIs(jack.connected(), False)
            self.assertFalse(sgs.mic_want(jack.connected()))
            # an open control is not opened again
            self.assertTrue(jack.ensure())
            self.assertEqual(opened[-1], os.path.join(dev_snd, "controlC4"))
            self.assertEqual(len(opened), n + 1)
            self.assertEqual(len([m for m in self.logs if "is back" in m]), 1)
            # the absence is logged once, not every period
            self.assertEqual(len([m for m in self.logs if "mic: card AppleJ516" in m and "is back" not in m]), 1)

    def test_a_card_without_the_jack_is_not_opened_every_period(self):
        value = {"v": 1}
        with tempfile.TemporaryDirectory() as td:
            proc_asound, dev_snd, opened = self._jack_card(
                td, [ctl_id("Speaker Protection", iface=2, numid=3)], value)
            jack = sgs.MicJack("AppleJ516", proc_asound=proc_asound, dev_snd=dev_snd)
            self.assertIsNone(jack.fd)
            self.assertIsNone(jack.connected())
            self.assertTrue(sgs.mic_want(jack.connected()))
            for _ in range(3):
                self.assertFalse(jack.ensure())
            self.assertEqual(len(opened), 1)

    def test_a_card_registered_late_is_followed(self):
        value = {"v": 1}
        with tempfile.TemporaryDirectory() as td:
            proc_asound, dev_snd, opened = self._jack_card(td, [ctl_id("Internal Mic Jack", numid=11)], value)
            link = os.path.join(proc_asound, "AppleJ516")
            os.unlink(link)
            jack = sgs.MicJack("AppleJ516", proc_asound=proc_asound, dev_snd=dev_snd)
            self.addCleanup(jack.close)
            self.assertIsNone(jack.fd)
            self.assertEqual(opened, [])
            os.symlink("card1", link)
            self.assertTrue(jack.ensure())
            self.assertIs(jack.connected(), True)
            # a first open is not a card that came back
            self.assertEqual([m for m in self.logs if "is back" in m], [])

    def test_an_invalid_descriptor_still_leaves_the_watcher_on_its_timer(self):
        # a descriptor the OS already invalidated: reads, ioctls and close all report EBADF
        for method in ("connected", "drain"):
            r, w = os.pipe()
            os.close(w)
            os.close(r)
            jack = sgs.MicJack.__new__(sgs.MicJack)
            jack.fd, jack.events, jack.id = r, True, ctl_id("Internal Mic Jack", numid=11)
            getattr(jack, method)()
            self.assertIsNone(jack.fd, method)
            self.assertFalse(jack.events, method)
            self.assertIsNone(jack.connected())

    def test_the_ioctl_sizes_are_the_kernels(self):
        # include/uapi/sound/asound.h on a 64-bit kernel
        self.assertEqual(sgs._ELEM_LIST, 0xC0505510)
        self.assertEqual(__import__("struct").calcsize(sgs._ID_FMT), sgs._ID_SIZE)


class MicArrayNode(unittest.TestCase):
    """PipeWire opens the microphone's card once, as it starts. When its user
    could not open the card yet, the watcher creates the node later
    (asahi-audio#79)."""

    PIPEWIRE = os.path.join(HERE, "..", "pipewire")

    def setUp(self):
        td = tempfile.TemporaryDirectory()
        self.addCleanup(td.cleanup)
        self.proc, self.dev = os.path.join(td.name, "asound"), os.path.join(td.name, "snd")
        os.mkdir(self.proc)
        os.mkdir(self.dev)
        os.symlink("card3", os.path.join(self.proc, "AppleJ316Mic"))
        self.nodes, self.created, self.works, self.answers = [], [], True, True
        real_log, self.logs = sgs.log, []
        sgs.log = lambda *a: self.logs.append(" ".join(map(str, a)))
        self.addCleanup(setattr, sgs, "log", real_log)
        self.array = sgs.MicArray(os.path.join(self.PIPEWIRE, "sgv2-mic-j316.conf"), run=self.run_tool,
                                  proc_asound=self.proc, dev_snd=self.dev)

    def run_tool(self, argv, **kw):
        if argv[0] == "pw-cli":
            self.assertEqual(argv[1:3], ["create-node", "adapter"])
            self.created.append(argv[3])
            if self.works:
                self.nodes.append("sgv2.mic.raw.j316")
            return None
        out = json.dumps([{"info": {"props": {"node.name": n}}} for n in self.nodes]) if self.answers else ""
        return sgs.subprocess.CompletedProcess(argv, 0, out, "")

    def grant(self, *names):
        for n in names:
            open(os.path.join(self.dev, n), "w").close()

    def test_a_missing_node_is_created_once_its_card_can_be_opened(self):
        self.assertFalse(self.array.step(0.0))
        # logind sets the access device by device
        self.grant("controlC3")
        self.assertFalse(self.array.step(1.0))
        self.assertEqual(self.created, [])
        self.grant("pcmC3D0c")
        self.assertTrue(self.array.step(2.0))
        self.assertTrue(self.array.step(3.0))
        self.assertEqual(len(self.created), 1)
        for want in ('node.name              = "sgv2.mic.raw.j316"', "factory.name           = api.alsa.pcm.source",
                     "object.linger = true"):
            self.assertIn(want, self.created[0])
        self.assertNotIn("#", self.created[0])

    def test_a_node_that_is_there_is_left_alone(self):
        self.grant("controlC3", "pcmC3D0c")
        self.nodes.append("sgv2.mic.raw.j316")
        self.assertTrue(self.array.step(0.0))
        self.assertEqual((self.created, self.logs), ([], []))

    def test_nothing_is_created_while_pipewire_does_not_answer(self):
        self.grant("controlC3", "pcmC3D0c")
        self.answers = False
        self.assertFalse(self.array.step(0.0))
        self.assertEqual(self.created, [])
        self.answers = True
        self.assertTrue(self.array.step(1.0))

    def test_the_tools_come_from_the_directory_of_the_given_pipewire(self):
        self.grant("controlC3", "pcmC3D0c")
        ran = []

        def run(argv, **kw):
            ran.append(argv[0])
            return self.run_tool([os.path.basename(argv[0]), *argv[1:]], **kw)

        array = sgs.MicArray(os.path.join(self.PIPEWIRE, "sgv2-mic-j316.conf"), pipewire="/opt/pw/bin/pipewire", run=run,
                             proc_asound=self.proc, dev_snd=self.dev)
        self.assertTrue(array.step(0.0))
        self.assertEqual(ran, ["/opt/pw/bin/pw-dump", "/opt/pw/bin/pw-cli", "/opt/pw/bin/pw-dump"])

    def test_a_node_that_cannot_be_created_is_tried_again_with_a_growing_delay(self):
        self.grant("controlC3", "pcmC3D0c")
        self.works = False
        tries = []
        for t in range(100):
            n = len(self.created)
            self.assertFalse(self.array.step(float(t)))
            if len(self.created) > n:
                tries.append(t)
        self.assertEqual(tries, [0, 1, 3, 7, 15, 31, 61, 91])

    def test_every_packaged_microphone_has_its_array(self):
        chains = [f for f in os.listdir(self.PIPEWIRE) if f.startswith("sgv2-mic-") and f.endswith(".chain.conf")]
        self.assertTrue(chains)
        for f in chains:
            array = sgs.MicArray(sgs.mic_array_conf(os.path.join(self.PIPEWIRE, "..", "chain", f)))
            self.assertFalse(array.ready, f)
            self.assertEqual(array.name, "sgv2.mic.raw." + f.split("-")[2].split(".")[0])

    def test_without_the_file_the_chain_runs_as_before(self):
        self.assertTrue(sgs.MicArray("/nonexistent/sgv2-mic-j316.conf").step(0.0))


class CardAccess(unittest.TestCase):
    """Card tolerates pre-seat EACCES/ENOENT on /dev/snd/controlC* instead of
    crashing into systemd's start limit, stays fail-closed (granted=False)
    while waiting, and opens the control once seat access arrives."""

    def test_card_waits_fail_closed_on_eacces_then_opens(self):
        with tempfile.TemporaryDirectory() as td:
            proc_asound = os.path.join(td, "asound")
            dev_snd = os.path.join(td, "snd")
            os.mkdir(proc_asound)
            os.mkdir(dev_snd)
            os.symlink("card3", os.path.join(proc_asound, "AppleJ616"))
            ctl = os.path.join(dev_snd, "controlC3")
            with open(ctl, "w") as f:
                f.write("")

            real_open = sgs.os.open
            real_ioctl = sgs.fcntl.ioctl
            real_log = sgs.log
            allow = [False]
            logs = []

            def fake_open(path, flags, *a):
                if path == ctl and not allow[0]:
                    raise PermissionError(errno.EACCES, "Permission denied", path)
                return real_open(path, flags, *a)

            def fake_ioctl(fd, req, arg):
                if req == sgs._SUBSCRIBE_EVENTS:
                    return 0
                if req == sgs._ELEM_READ:
                    struct.pack_into("q", arg, 72, 1)
                    return 0
                return real_ioctl(fd, req, arg)

            sgs.os.open = fake_open
            sgs.fcntl.ioctl = fake_ioctl
            sgs.log = lambda *a: logs.append(" ".join(str(x) for x in a))
            card = None
            try:
                card = sgs.Card("AppleJ616", proc_asound=proc_asound, dev_snd=dev_snd)
                self.assertIsNone(card.fd)
                self.assertFalse(card.events)
                self.assertFalse(card.granted())
                self.assertFalse(card.drain())
                # Repeated retries while inaccessible do not spam logs.
                self.assertFalse(card.ensure())
                self.assertEqual(len(logs), 1)
                self.assertIn("waiting for access", logs[0])

                # Once seat0 uaccess grants access, ensure() opens and subscribes.
                allow[0] = True
                self.assertTrue(card.ensure())
                self.assertIsNotNone(card.fd)
                self.assertTrue(card.events)
                self.assertTrue(card.granted())
                self.assertEqual(len(logs), 2)
                self.assertIn("opened", logs[1])
            finally:
                if card is not None:
                    card.close()
                sgs.os.open = real_open
                sgs.fcntl.ioctl = real_ioctl
                sgs.log = real_log

    def _gone_card(self, td, fake_ioctl):
        proc_asound = os.path.join(td, "asound")
        dev_snd = os.path.join(td, "snd")
        os.mkdir(proc_asound)
        os.mkdir(dev_snd)
        os.symlink("card1", os.path.join(proc_asound, "AppleJ616"))
        for n in (1, 4):
            with open(os.path.join(dev_snd, f"controlC{n}"), "w") as f:
                f.write("")
        return sgs.Card("AppleJ616", proc_asound=proc_asound, dev_snd=dev_snd), proc_asound

    def _patched(self, **kw):
        saved = {k: getattr(owner, name) for k, (owner, name, _) in kw.items()}
        for owner, name, value in kw.values():
            setattr(owner, name, value)
        def restore():
            for k, (owner, name, _) in kw.items():
                setattr(owner, name, saved[k])
        self.addCleanup(restore)

    def test_a_card_that_goes_away_closes_the_control(self):
        # An unbound card: reads fail with ENODEV and the descriptor stays
        # readable for ever. The kernel's removal waits until every file on
        # the card is closed, so drain must close it, and wake the loop.
        real_ioctl = sgs.fcntl.ioctl

        def fake_ioctl(fd, req, arg):
            if req in (sgs._SUBSCRIBE_EVENTS, sgs._ELEM_READ):
                return 0
            return real_ioctl(fd, req, arg)

        def gone(fd, n):
            raise OSError(errno.ENODEV, "No such device")

        logs = []
        self._patched(ioctl=(sgs.fcntl, "ioctl", fake_ioctl), log=(sgs, "log", lambda *a: logs.append(a)))
        with tempfile.TemporaryDirectory() as td:
            card, _ = self._gone_card(td, fake_ioctl)
            self.assertIsNotNone(card.fd)
            self._patched(read=(sgs.os, "read", gone))
            self.assertTrue(card.drain())
            self.assertIsNone(card.fd)
            self.assertFalse(card.events)
            self.assertFalse(card.granted())
            self.assertEqual(len(logs), 1)
        # end of file closes it as well
        with tempfile.TemporaryDirectory() as td:
            card, _ = self._gone_card(td, fake_ioctl)
            self._patched(read=(sgs.os, "read", lambda fd, n: b""))
            self.assertTrue(card.drain())
            self.assertIsNone(card.fd)

    def test_an_unreadable_card_closes_the_control(self):
        real_ioctl = sgs.fcntl.ioctl
        state = {"gone": False}

        def fake_ioctl(fd, req, arg):
            if req == sgs._SUBSCRIBE_EVENTS:
                return 0
            if req == sgs._ELEM_READ:
                if state["gone"]:
                    raise OSError(errno.ENODEV, "No such device")
                struct.pack_into("q", arg, 72, 1)
                return 0
            return real_ioctl(fd, req, arg)

        self._patched(ioctl=(sgs.fcntl, "ioctl", fake_ioctl), log=(sgs, "log", lambda *a: None))
        with tempfile.TemporaryDirectory() as td:
            card, _ = self._gone_card(td, fake_ioctl)
            self.assertTrue(card.granted())
            state["gone"] = True
            self.assertFalse(card.granted())
            self.assertIsNone(card.fd)

    def test_a_card_that_comes_back_under_another_number_is_opened_again(self):
        real_ioctl = sgs.fcntl.ioctl

        def fake_ioctl(fd, req, arg):
            if req == sgs._SUBSCRIBE_EVENTS:
                return 0
            if req == sgs._ELEM_READ:
                struct.pack_into("q", arg, 72, 1)
                return 0
            return real_ioctl(fd, req, arg)

        logs = []
        self._patched(ioctl=(sgs.fcntl, "ioctl", fake_ioctl), log=(sgs, "log", lambda *a: logs.append(a)))
        with tempfile.TemporaryDirectory() as td:
            card, proc_asound = self._gone_card(td, fake_ioctl)
            link = os.path.join(proc_asound, "AppleJ616")
            card.lost("test")
            os.unlink(link)
            # gone: waits, fail-closed, without exiting
            self.assertFalse(card.ensure())
            self.assertFalse(card.ensure())
            self.assertFalse(card.granted())
            # back as card 4
            os.symlink("card4", link)
            self.assertTrue(card.ensure())
            self.assertEqual(card.index, 4)
            self.assertTrue(card.path.endswith("controlC4"))
            self.assertTrue(card.granted())
            card.close()
            waits = [a for a in logs if "waiting for ALSA card" in str(a)]
            self.assertEqual(len(waits), 1)

    def test_card_reraises_unexpected_open_error(self):
        with tempfile.TemporaryDirectory() as td:
            proc_asound = os.path.join(td, "asound")
            dev_snd = os.path.join(td, "snd")
            os.mkdir(proc_asound)
            os.mkdir(dev_snd)
            os.symlink("card1", os.path.join(proc_asound, "AppleJ616"))
            ctl = os.path.join(dev_snd, "controlC1")
            real_open = sgs.os.open

            def fake_open(path, flags, *a):
                if path == ctl:
                    raise OSError(errno.EMFILE, "Too many open files", path)
                return real_open(path, flags, *a)

            sgs.os.open = fake_open
            try:
                with self.assertRaises(OSError) as cm:
                    sgs.Card("AppleJ616", proc_asound=proc_asound, dev_snd=dev_snd)
                self.assertEqual(cm.exception.errno, errno.EMFILE)
            finally:
                sgs.os.open = real_open


class PreparingSinkTest(unittest.TestCase):
    def test_preparing_sink_is_replaced_as_default_sink(self):
        self.assertIsNotNone(sgs.REPLACED_SPEAKER_SINK.fullmatch("sgv2.preparing"))

    def test_preparing_wanted_stops_on_pass_or_clear(self):
        with tempfile.TemporaryDirectory() as td:
            prep = os.path.join(td, "preparing.state")
            retry = os.path.join(td, "retry.state")
            gstate = os.path.join(td, "state")
            self.assertFalse(sgs.preparing_wanted((prep, retry), gstate))
            with open(prep, "w") as f:
                f.write("stage=fetch\n")
            self.assertTrue(sgs.preparing_wanted((prep, retry), gstate))
            with open(gstate, "w") as f:
                f.write("result=pass\n")
            self.assertFalse(sgs.preparing_wanted((prep, retry), gstate))
            with open(gstate, "w") as f:
                f.write("result=off\n")
            os.unlink(prep)
            with open(retry, "w") as f:
                f.write("next=30\n")
            self.assertTrue(sgs.preparing_wanted((prep, retry), gstate))
            os.unlink(retry)
            self.assertFalse(sgs.preparing_wanted((prep, retry), gstate))


if __name__ == "__main__":
    unittest.main()
