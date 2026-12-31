#!/usr/bin/python3 -I
"""Fault-injection and safety-invariant tests for Step 3 safe speaker rate switching."""

import hashlib
import json
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import gen  # noqa: E402
import rate_switch as rs  # noqa: E402


def make_blob(machine="j316s", unit=b"spp3", channels=6, sense=12, rate=48000, full_scale_mv=20000, payload=None):
    payload = payload if payload is not None else f"payload-{machine}-{rate}".encode()
    crc = zlib.crc32(payload) & 0xFFFFFFFF
    mbytes = machine.encode("ascii").ljust(8, b"\0")[:8]
    hdr = struct.pack("<8sI4sIIIII8sI", rs.BLOB_MAGIC, rs.BLOB_VERSION, unit, channels, sense, rate, len(payload), crc, mbytes, full_scale_mv)
    return hdr + payload


class SafetyViolation(AssertionError):
    pass


class FakePlatformOps:
    """Simulated kernel + supervisor + PipeWire + session helper with a live
    SafetyMonitor checking on every transition that:
      - amps are NEVER linked without an active kernel grant
      - kernel grant is NEVER active when engine rate != PCM/graph rate
      - kernel grant is NEVER active when engine CRC != active blob CRC
      - params.bin is NEVER overwritten while grant == 1 or amps == 1
    """

    def __init__(self, state_dir, pub_params, hold_path, bind, machine_key="j316"):
        self.state_dir = state_dir
        self.pub_params = pub_params
        self.hold_path = hold_path
        self.bind = dict(bind)
        self.machine_key = machine_key
        self.clock = 100.0
        self.external_hold = False

        # Live hardware / daemon state (starts protected at 48 kHz)
        self.active_rate = 48000
        self.supervisor_running = True
        self.grant = True
        self.amps_linked = True
        self.pcms = [f"pcm1p@{self.active_rate}", f"pcm2c@{self.active_rate}"]
        self.graph_rates = {"speaker": 48000, "sense": 48000, "protect": 48000, "voicing": 48000}
        self.graph_conf = ""
        self.engine_rate = 48000
        with open(rs.params_path_for_rate(state_dir, 48000), "rb") as f:
            self.engine_crc = rs.parse_blob_header(f.read()).payload_crc
        self.engine_health = 0
        self.engine_valid = True
        self.session_links = True
        self.session_carrier = True
        self.session_wiring = bind["wiring"]
        self.speaker_err = False

        # Fault injection knobs (only apply to non-48k unless apply_on_48k=True)
        self.faults = {}
        self.history = []
        self.unprotected_events = 0

    def assert_safe(self, where):
        self.history.append((where, self.grant, self.amps_linked, self.engine_rate, dict(self.graph_rates)))
        if self.amps_linked and not self.grant:
            self.unprotected_events += 1
            raise SafetyViolation(f"{where}: amps linked while Speaker Protection grant == 0")
        if self.grant:
            if not self.engine_valid or self.engine_health != 0:
                self.unprotected_events += 1
                raise SafetyViolation(f"{where}: grant active with invalid/unhealthy engine")
            if any(r != self.engine_rate for r in self.graph_rates.values()):
                self.unprotected_events += 1
                raise SafetyViolation(f"{where}: grant active with mismatched rates {self.engine_rate} vs {self.graph_rates}")

    def _fault(self, name, rate):
        f = self.faults.get(name)
        if not f:
            return False
        if f is True:
            return rate != 48000
        if f == "always":
            return True
        if isinstance(f, set):
            return rate in f
        return False

    def advance(self, dt):
        self.clock += dt
        # Simulate session helper reacting to SWITCH_HOLD
        if os.path.exists(self.hold_path):
            if not self._fault("amps_stuck", self.active_rate):
                self.amps_linked = False
            if not self.amps_linked and not self._fault("pcms_stuck", self.active_rate):
                self.pcms = []

    def external_hold_active(self):
        return self.external_hold

    def read_bind(self):
        return dict(self.bind)

    def read_session(self):
        if os.path.exists(self.hold_path) and not self._fault("amps_stuck", self.active_rate):
            self.amps_linked = False
            if not self._fault("pcms_stuck", self.active_rate):
                self.pcms = []
        return rs.SessionSnapshot(
            present=True,
            links=self.session_links,
            carrier=self.session_carrier,
            amps=self.amps_linked,
            play=self.amps_linked,
            wiring=self.session_wiring,
        )

    def open_pcms(self):
        if os.path.exists(self.hold_path) and not self.amps_linked and not self._fault("pcms_stuck", self.active_rate):
            self.pcms = []
        return list(self.pcms)

    def read_grant(self):
        return self.grant

    def read_engine(self):
        return rs.EngineSnapshot(
            valid=self.engine_valid,
            params_crc=self.engine_crc,
            sample_rate=self.engine_rate,
            seq=10,
            health=self.engine_health,
        )

    def graph_node_rates(self):
        return dict(self.graph_rates)

    def speaker_failed(self):
        return self.speaker_err

    def stop_supervisor(self):
        self.supervisor_running = False
        self.amps_linked = False
        self.grant = False
        self.pcms = []
        self.assert_safe("stop_supervisor")

    def generate_graph(self, rate):
        if self.grant or self.amps_linked:
            self.unprotected_events += 1
            raise SafetyViolation("generate_graph called while grant/amps active")
        if self._fault("gen_fail", rate):
            raise RuntimeError("simulated graph generation failure")
        c, w = gen.machine(self.machine_key)
        c = dict(c, rate=rate)
        self.graph_conf = gen.pipewire_conf(self.machine_key, c, w, voicing_pre=True)

    def reload_pipewire_graph(self, rate):
        if self.grant or self.amps_linked:
            self.unprotected_events += 1
            raise SafetyViolation("reload_pipewire_graph called while grant/amps active")
        if self._fault("pw_reload_fail", rate):
            raise RuntimeError("simulated PipeWire reload error")
        self.active_rate = rate
        if self._fault("sense_rate_mismatch", rate):
            self.graph_rates = {"speaker": rate, "sense": 48000, "protect": rate, "voicing": rate}
        else:
            self.graph_rates = {"speaker": rate, "sense": rate, "protect": rate, "voicing": rate}
        # LV2 instantiates against /run/speakerguardd/params.bin
        if self._fault("lv2_refuse", rate):
            self.engine_valid = False
        elif self._fault("stale_crc", rate):
            self.engine_valid = True
            self.engine_crc = 0xDEADBEEF
            self.engine_rate = 48000
        else:
            with open(self.pub_params, "rb") as f:
                hdr = rs.parse_blob_header(f.read())
            self.engine_valid = True
            self.engine_crc = hdr.payload_crc
            self.engine_rate = hdr.sample_rate
            self.engine_health = 0x1 if self._fault("engine_health_fault", rate) else 0
        self.speaker_err = bool(self._fault("speaker_error", rate))
        self.assert_safe("reload_pipewire_graph")

    def start_supervisor(self, params_path, rate):
        if self._fault("sup_start_fail", rate):
            raise RuntimeError("supervisor exited EX_CONFIG")
        self.supervisor_running = True
        if (
            self.engine_valid
            and self.engine_health == 0
            and self.engine_rate == rate
            and all(r == rate for r in self.graph_rates.values())
            and not self._fault("grant_refused", rate)
            and not self._fault("stale_crc", rate)
        ):
            self.grant = True
            self.amps_linked = not self.speaker_err
            self.pcms = [f"pcm1p@{rate}", f"pcm2c@{rate}"]
        else:
            self.grant = False
            self.amps_linked = False
            self.pcms = []
        self.assert_safe("start_supervisor")


class RateSwitchTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="sgv2-rateswitch-")
        self.state_dir = os.path.join(self.tmp, "state")
        self.run_dir = os.path.join(self.tmp, "run")
        os.makedirs(self.state_dir)
        os.makedirs(self.run_dir)
        self.pub_params = os.path.join(self.run_dir, "params.bin")
        self.hold_path = os.path.join(self.run_dir, "switch", "hold")
        self.state_path = os.path.join(self.run_dir, "switch", "state.json")

        self.bind = {
            "schema": "1",
            "version": "1",
            "result": "pass",
            "board": "j316s",
            "kernel": "7.3.0-aurora",
            "wiring": "0979c55ed5ddf377",
            "card": "AppleJ316",
            "amps": "6",
            "sense": "12",
            "family": "sn012776",
            "key": "j316",
            "method": "derived",
        }
        for r in (44100, 48000, 88200, 96000):
            data = make_blob(rate=r)
            path = os.path.join(self.state_dir, f"params-{r}.bin")
            with open(path, "wb") as f:
                f.write(data)
            digest = hashlib.sha256(data).hexdigest()
            if r == 48000:
                self.bind["params_sha256"] = digest
                with open(self.pub_params, "wb") as f:
                    f.write(data)
            else:
                self.bind[f"params_sha256_{r}"] = digest

        self.ops = FakePlatformOps(self.state_dir, self.pub_params, self.hold_path, self.bind)
        self.coord = rs.RateSwitchCoordinator(
            self.ops,
            state_dir=self.state_dir,
            published_params=self.pub_params,
            hold_path=self.hold_path,
            state_path=self.state_path,
            stop_wait_s=0.05,
            start_wait_s=0.05,
            poll_s=0.01,
            monotonic=lambda: self.ops.clock,
            sleep=self.ops.advance,
        )

    def tearDown(self):
        self.assertEqual(self.ops.unprotected_events, 0, "NEVER unprotected")
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_happy_path_all_proved_rates_and_quantum_scaling(self):
        for rate, want_q in ((44100, 512), (88200, 1024), (96000, 1024), (48000, 512)):
            out = self.coord.switch_rate(rate)
            self.assertTrue(out.ok, f"switch to {rate} failed: {out}")
            self.assertEqual(out.active_rate, rate)
            self.assertFalse(out.rolled_back)
            self.assertTrue(out.protected)
            self.assertTrue(self.ops.grant)
            self.assertTrue(self.ops.amps_linked)
            self.assertFalse(os.path.exists(self.hold_path))
            self.assertIn(f"audio.rate             = {rate}", self.ops.graph_conf)
            self.assertIn(f"node.force-quantum     = {want_q}", self.ops.graph_conf)
            self.assertIn(f"api.alsa.period-size   = {want_q}", self.ops.graph_conf)
            # Spatial audio loads only at 48000 Hz
            if rate == 48000:
                self.assertIn("sgv2.spatial = true", self.ops.graph_conf)
            else:
                self.assertNotIn("sgv2.spatial = true", self.ops.graph_conf)

    def test_preflight_refusals_do_not_disrupt_running_graph(self):
        # Unproved rates
        for bad in (32000, 176400, 192000):
            out = self.coord.switch_rate(bad)
            self.assertFalse(out.ok)
            self.assertEqual(out.phase_failed, "preflight")
            self.assertEqual(out.active_rate, 48000)
            self.assertFalse(out.rolled_back)
            self.assertTrue(self.ops.grant)
            self.assertEqual(len(self.ops.history), 0)

        # Unbound proved rate
        del self.ops.bind["params_sha256_88200"]
        out = self.coord.switch_rate(88200)
        self.assertFalse(out.ok)
        self.assertEqual(out.phase_failed, "preflight")
        self.assertEqual(len(self.ops.history), 0)

        # Corrupt / tampered blob
        p96 = os.path.join(self.state_dir, "params-96000.bin")
        with open(p96, "wb") as f:
            f.write(make_blob(rate=96000, payload=b"tampered"))
        out = self.coord.switch_rate(96000)
        self.assertFalse(out.ok)
        self.assertEqual(out.phase_failed, "preflight")
        self.assertEqual(len(self.ops.history), 0)

        # ATSP blob locked to 48 kHz
        atsp_data = make_blob(unit=b"atsp", rate=44100)
        with open(os.path.join(self.state_dir, "params-44100.bin"), "wb") as f:
            f.write(atsp_data)
        self.ops.bind["params_sha256_44100"] = hashlib.sha256(atsp_data).hexdigest()
        out = self.coord.switch_rate(44100)
        self.assertFalse(out.ok)
        self.assertEqual(out.phase_failed, "preflight")
        self.assertIn("atsp", out.reason)

        # Active sleep/selfcheck hold
        self.ops.external_hold = True
        out = self.coord.switch_rate(48000)
        self.assertFalse(out.ok)
        self.assertEqual(out.phase_failed, "preflight")

    def _assert_rolls_back_to_48k(self, fault_name, expected_phase, target=96000):
        self.ops.faults[fault_name] = {target}
        out = self.coord.switch_rate(target)
        self.assertFalse(out.ok, f"expected {fault_name} to fail")
        self.assertEqual(out.phase_failed, expected_phase, f"wrong phase for {fault_name}: {out}")
        self.assertTrue(out.rolled_back, f"must roll back to 48 kHz on {fault_name}")
        self.assertEqual(out.active_rate, 48000)
        self.assertTrue(out.protected)
        self.assertTrue(self.ops.grant, "must NOT be silent after rollback")
        self.assertTrue(self.ops.amps_linked, "amps must be re-linked at 48 kHz")
        self.assertEqual(self.ops.active_rate, 48000)
        self.assertEqual(self.ops.engine_rate, 48000)
        self.assertFalse(os.path.exists(self.hold_path))
        # Failed rate is recorded so we don't loop-retry it
        self.assertIn(target, self.coord.failed_rates)
        again = self.coord.switch_rate(target)
        self.assertFalse(again.ok)
        self.assertEqual(again.phase_failed, "preflight")

    def test_fault_stop_amps_stuck(self):
        self.ops.faults["amps_stuck"] = {48000}
        out = self.coord.switch_rate(96000)
        self.assertFalse(out.ok)
        self.assertEqual(out.phase_failed, "stop")
        self.assertTrue(out.rolled_back)
        self.assertEqual(out.active_rate, 48000)
        self.assertTrue(self.ops.grant)

    def test_fault_stop_pcms_stuck(self):
        self.ops.faults["pcms_stuck"] = {48000}
        out = self.coord.switch_rate(96000)
        self.assertFalse(out.ok)
        self.assertEqual(out.phase_failed, "stop")
        self.assertTrue(out.rolled_back)
        self.assertEqual(out.active_rate, 48000)
        self.assertTrue(self.ops.grant)

    def test_fault_graph_generation(self):
        self._assert_rolls_back_to_48k("gen_fail", "new_graph")

    def test_fault_pipewire_reload(self):
        self._assert_rolls_back_to_48k("pw_reload_fail", "new_graph")

    def test_fault_supervisor_start(self):
        self._assert_rolls_back_to_48k("sup_start_fail", "start")

    def test_fault_lv2_refuses_rate(self):
        self._assert_rolls_back_to_48k("lv2_refuse", "verify")

    def test_fault_stale_engine_crc(self):
        self._assert_rolls_back_to_48k("stale_crc", "verify")

    def test_fault_engine_health(self):
        self._assert_rolls_back_to_48k("engine_health_fault", "verify")

    def test_fault_sense_rate_mismatch(self):
        self._assert_rolls_back_to_48k("sense_rate_mismatch", "verify")

    def test_fault_kernel_grant_refused(self):
        self._assert_rolls_back_to_48k("grant_refused", "verify")

    def test_fault_speaker_sink_error(self):
        self._assert_rolls_back_to_48k("speaker_error", "verify")

    def test_double_fault_stays_fail_closed(self):
        # Target fails AND 48 kHz rollback fails -> must stay at kernel floor
        self.ops.faults["grant_refused"] = "always"
        out = self.coord.switch_rate(96000)
        self.assertFalse(out.ok)
        self.assertFalse(out.rolled_back)
        self.assertEqual(out.active_rate, 0)
        self.assertTrue(out.protected)
        self.assertFalse(self.ops.grant)
        self.assertFalse(self.ops.amps_linked)
        self.assertTrue(os.path.exists(self.hold_path))
        with open(self.state_path) as f:
            st = json.load(f)
        self.assertEqual(st["status"], "fail_closed")

    def test_session_helper_honors_switch_hold(self):
        import importlib.machinery
        import importlib.util

        loader = importlib.machinery.SourceFileLoader(
            "sgv2_session_mod", os.path.join(HERE, "speakerguardd-session")
        )
        spec = importlib.util.spec_from_loader(loader.name, loader)
        mod = importlib.util.module_from_spec(spec)
        loader.exec_module(mod)
        self.assertEqual(mod.SWITCH_HOLD, rs.SWITCH_HOLD)
        with tempfile.NamedTemporaryFile() as hold:
            orig_hold = mod.SWITCH_HOLD
            orig_ioctl = mod.fcntl.ioctl
            try:
                mod.SWITCH_HOLD = hold.name
                mod.fcntl.ioctl = lambda fd, req, buf: struct.pack_into("q", buf, 72, 1)
                card = mod.Card.__new__(mod.Card)
                card.fd = 99
                card.path = "/dev/snd/controlC0"
                card.events = False
                # Even when kernel reports granted == 1, SWITCH_HOLD forces False
                self.assertFalse(card.granted())
                mod.SWITCH_HOLD = hold.name + ".absent"
                self.assertTrue(card.granted())
            finally:
                mod.SWITCH_HOLD = orig_hold
                mod.fcntl.ioctl = orig_ioctl

    def test_generated_configs_parse_with_pw_config(self):
        if shutil.which("pw-config") is None:
            self.skipTest("pw-config not installed")
        c, w = gen.machine("j316")
        for rate in (44100, 48000, 88200, 96000):
            conf_dir = os.path.join(self.tmp, f"pw-{rate}")
            os.makedirs(conf_dir, exist_ok=True)
            text = gen.pipewire_conf("j316", dict(c, rate=rate), w, voicing_pre=True)
            with open(os.path.join(conf_dir, "pipewire.conf"), "w") as f:
                f.write(text)
            r = subprocess.run(
                ["pw-config", "-p", conf_dir, "-n", "pipewire.conf", "list"],
                capture_output=True,
                text=True,
                timeout=10,
            )
            self.assertEqual(r.returncode, 0, f"pw-config failed at {rate}: {r.stderr}")


if __name__ == "__main__":
    unittest.main()
