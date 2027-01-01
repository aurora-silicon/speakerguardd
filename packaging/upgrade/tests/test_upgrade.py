# SPDX-License-Identifier: MIT
import base64, contextlib, hashlib, json, os, plistlib, struct, sys, tempfile, unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from aurora_speaker_upgrade import collect  # noqa: E402
from aurora_speaker_upgrade.asahi_firmware import aea_ro  # noqa: E402


def fixture(name):
    with open(os.path.join(HERE, "fixtures", name)) as f:
        return json.load(f)


def b64(s):
    return base64.b64decode(s)


class Bytes:
    def __init__(self, data):
        self.data, self.size = data, len(data)

    def get(self, off, n):
        assert 0 <= off and off + n <= self.size
        return self.data[off:off + n]


class GoVectors(unittest.TestCase):
    """The primitives against the pinned Go reference's vectors (the same the
    installer's Swift port is checked against)."""

    def setUp(self):
        self.v = fixture("go-vectors.json")

    def test_unwrap(self):
        v = self.v
        md = {"com.apple.wkms.fcs-response": json.dumps({"enc-request": v["enc"], "wrapped-key": v["wrapped"]}).encode()}
        self.assertEqual(aea_ro.unwrap(md, v["pem"].encode()), b64(v["key"]))
        w = bytearray(b64(v["wrapped"]))
        w[0] ^= 1
        md = {"com.apple.wkms.fcs-response": json.dumps({"enc-request": v["enc"],
                                                          "wrapped-key": base64.b64encode(bytes(w)).decode()}).encode()}
        with self.assertRaises(aea_ro.AeaError):
            aea_ro.unwrap(md, v["pem"].encode())

    def test_ctr_hkdf_mac(self):
        v = self.v
        m, c, p = b64(v["material"]), b64(v["ciphertext"]), b64(v["plain"])
        self.assertEqual(aea_ro.ctr(m, c), p)
        self.assertEqual(aea_ro.derive(b64(v["key"]), b"salt", b"AEA_RHEK", 80), b64(v["hkdf"]))
        mac = bytes.fromhex(v["mac"])
        aea_ro.check_mac(m, c, b"metadata", mac)
        with self.assertRaises(aea_ro.AeaError):
            aea_ro.check_mac(m, p, b"metadata", mac)
        with self.assertRaises(aea_ro.AeaError):
            aea_ro.check_mac(m, c, b"", mac)

    def test_key_url(self):
        ok = "https://wkms-public.apple.com/fcs-keys/" + "A" * 43 + "="
        self.assertEqual(aea_ro.key_url(ok), ok)
        for bad in (ok.replace("https", "http"), ok.replace("wkms-public.apple.com", "example.com"),
                    ok + "?x=1", "https://wkms-public.apple.com/other/" + "A" * 43 + "="):
            with self.assertRaises(aea_ro.AeaError):
                aea_ro.key_url(bad)


class GoArchive(unittest.TestCase):
    def setUp(self):
        f = fixture("go-aea.json")
        recs = sorted(f["records"], key=lambda r: r["record"]["offset"])
        self.data = b"".join(b64(r["data"]) for r in recs)
        self.f = f

    @unittest.skipUnless(aea_ro.have_lzfse(), "no liblzfse (its segment is LZFSE)")
    def test_decode(self):
        a = aea_ro.Archive(Bytes(self.data), archive_key=b64(self.f["key"]))
        self.assertEqual(a.size, len(b64(self.f["plain"])))
        self.assertEqual(a.pread(a.size, 0), b64(self.f["plain"]))
        self.assertEqual(a.pread(10, 100), b64(self.f["plain"])[100:110])

    def test_every_byte_is_authenticated(self):
        # Authentication fails before any decompression, so this needs no
        # LZFSE decoder.
        for off in (len(self.data) - 1, 200, 5000, len(self.data) - 50):
            d = bytearray(self.data)
            d[off] ^= 1
            with self.assertRaises(aea_ro.AeaError):
                a = aea_ro.Archive(Bytes(bytes(d)), archive_key=b64(self.f["key"]))
                a.pread(a.size, 0)


class SpeakerId(unittest.TestCase):
    def test_selects(self):
        per_vendor = plistlib.dumps({"AID9": {"Built-in Speaker": [{"Selector": "spid", "Value": 3}]}})
        neutral = plistlib.dumps({"AID13": {"Built-in Speaker": [{"Selector": "hwid", "Value": 1}]}})
        self.assertTrue(collect.selects_by_speaker_id(per_vendor))
        self.assertFalse(collect.selects_by_speaker_id(neutral))

    def test_selects_deeply_nested_without_recursion_error(self):
        from unittest import mock
        depth = sys.getrecursionlimit() + 500
        deep_true = {"Selector": "spid", "Value": 1}
        deep_false = {"Selector": "hwid", "Value": 1}
        for _ in range(depth):
            deep_true = {"next": [deep_true]}
            deep_false = {"next": [deep_false]}
        with mock.patch.object(collect.plistlib, "loads", return_value=deep_true):
            self.assertTrue(collect.selects_by_speaker_id(b"ignored"))
        with mock.patch.object(collect.plistlib, "loads", return_value=deep_false):
            self.assertFalse(collect.selects_by_speaker_id(b"ignored"))

    def test_chosen(self):
        p = os.path.join(HERE, "spid.bin")
        try:
            with open(p, "wb") as f:
                f.write(struct.pack(">I", 3))
            self.assertEqual(collect.chosen_speaker_id(p), 3)
            with open(p, "wb") as f:
                f.write(b"\0\0")
            self.assertIsNone(collect.chosen_speaker_id(p))
        finally:
            os.unlink(p)
        self.assertIsNone(collect.chosen_speaker_id(p))

    def test_chosen_legacy_name(self):
        # LEGACY-ASAHI(2027-02-28): aura before the rename writes only asahi,speaker-id.
        with tempfile.TemporaryDirectory() as d:
            new, old = os.path.join(d, "aurora,speaker-id"), os.path.join(d, "asahi,speaker-id")
            self.assertIsNone(collect.chosen_speaker_id(new))
            with open(old, "wb") as f:
                f.write(struct.pack(">I", 5))
            self.assertEqual(collect.chosen_speaker_id(new), 5)
            with open(new, "wb") as f:
                f.write(struct.pack(">I", 3))
            self.assertEqual(collect.chosen_speaker_id(new), 3)
            # Only the aurora name falls back.
            self.assertIsNone(collect.chosen_speaker_id(os.path.join(d, "other")))

    def test_invalid_strap_is_no_speaker_id(self):
        # aura#121 publishes 65535 for an invalid strap read (macOS semantics):
        # exactly like a missing ID, never a vendor index.
        p = os.path.join(HERE, "spid-invalid.bin")
        try:
            with open(p, "wb") as f:
                f.write(struct.pack(">I", 0xFFFF))
            self.assertIsNone(collect.chosen_speaker_id(p))
        finally:
            os.unlink(p)
        self.assertFalse(collect.valid_speaker_id(65535))
        self.assertFalse(collect.valid_speaker_id(None))
        self.assertTrue(collect.valid_speaker_id(0))
        self.assertTrue(collect.valid_speaker_id(3))

    def test_invalid_strap_falls_back_then_refuses(self):
        import tempfile
        from aurora_speaker_upgrade import upgrade
        from aurora_speaker_upgrade.asahi_firmware import audio_tuning as at

        class I:
            unit = at.unit_id(b"S\0")
        with tempfile.TemporaryDirectory() as t:
            chosen = os.path.join(t, "spid")
            with open(chosen, "wb") as f:
                f.write(struct.pack(">I", 0xFFFF))
            b1, b2 = os.path.join(t, "b1"), os.path.join(t, "b2")
            for d, spid in ((b1, 0xFFFF), (b2, 3)):
                os.makedirs(d)
                with open(os.path.join(d, "manifest.json"), "w") as f:
                    json.dump({"unit_id": I.unit, "speaker_id": spid}, f)
            # chosen 65535 -> this unit's bundle (a bundle's 65535 is skipped too)
            self.assertEqual(upgrade.speaker_id_source(I(), chosen, [b1, b2])[:2], (3, True))
            # nothing valid anywhere -> unknown: the AID that selects by spid refuses
            self.assertEqual(upgrade.speaker_id_source(I(), chosen, [b1])[:2], (None, False))
        per_vendor = plistlib.dumps({"AID9": {"Built-in Speaker": [{"Selector": "spid", "Value": 3}]}})
        with tempfile.TemporaryDirectory() as t:
            tun = os.path.join(t, collect.TUNINGS)
            os.makedirs(tun)
            with open(os.path.join(tun, "DeviceDSPDatabase.plist"), "wb") as f:
                f.write(per_vendor)

            class J:
                acoustic = 9
            with self.assertRaises(collect.SpeakerIdUnknown):
                collect.collect(t, J(), None, False)

    def test_fake_ioreg(self):
        class I:
            acoustic_raw, spts, target_type, serial = (9).to_bytes(4, "little"), b"x", b"J316sAP\0", b"S\0"
        from aurora_speaker_upgrade.asahi_firmware import audio_tuning as at
        run = collect.FakeRun(I(), "25C56", 0)
        self.assertEqual(at.probe(run), (I.acoustic_raw, b"x"))
        self.assertEqual(at.probe_speaker_id(run), 0)
        self.assertEqual(at.probe_identity(run), ("j316s", at.unit_id(b"S\0")))
        self.assertEqual(at.os_build(run), "25C56")
        self.assertIsNone(at.probe_speaker_id(collect.FakeRun(I(), "25C56", None)))


class RecordsThisReaderDoesNotRead(unittest.TestCase):
    """A record a newer installer writes before this speakerguardd reads it
    (UNREAD_RECORDS) is dropped with its file; `buzzkill_quadrature`, which
    speakerguardd v2 reads since #244, is kept."""

    BIN = "buzzkill-quadrature.bin"
    FUTURE = {"future_record": "future-record.bin"}

    def manifest(self, buzzkill, future=False):
        from aurora_speaker_upgrade.asahi_firmware import audio_tuning as at
        doc = {"schema": 2, "kind": "aurora-audio-tuning", "aid": "AID36", "acoustic_id": 36,
               "unit_id": "u" * 64, "board": "j999", "macos_build": "00A000", "complete": True,
               "source_file_count": 1, "speaker_id": None,
               "files": [{"path": "AID36/a.plist", "bytes": 3,
                          "sha256": hashlib.sha256(b"abc").hexdigest()}]}
        if buzzkill:
            doc["buzzkill_quadrature"] = {"path": self.BIN, "bytes": 80, "sha256": "0" * 64,
                                          "version": 1, "format": "f32le-sos4-output-major",
                                          "sections": 4}
        if future:
            doc["future_record"] = {"path": "future-record.bin", "bytes": 4, "sha256": "0" * 64}
        return at.MANIFEST, json.dumps(doc, indent=2, sort_keys=True).encode("utf-8")

    def bundle(self, buzzkill, future=False, with_file=True):
        name, data = self.manifest(buzzkill, future)
        b = {name: data, "AID36/a.plist": b"abc", "lsm2-mask-lattice.bin": b"L" * 800}
        if buzzkill:
            b[self.BIN] = b"\x01" * 80
        if future and with_file:
            b["future-record.bin"] = b"FFFF"
        return b

    def test_the_buzzkill_matrix_is_kept(self):
        self.assertNotIn("buzzkill_quadrature", collect.UNREAD_RECORDS)
        plain = self.bundle(True)
        b, dropped = collect.for_this_reader(plain)
        self.assertIs(b, plain)
        self.assertEqual(dropped, [])

    def test_an_unread_record_and_its_file_are_dropped(self):
        from unittest import mock
        with mock.patch.dict(collect.UNREAD_RECORDS, self.FUTURE):
            b, dropped = collect.for_this_reader(self.bundle(True, future=True))
            self.assertEqual(dropped, ["future_record"])
            self.assertEqual(b, self.bundle(True))
            b, dropped = collect.for_this_reader(self.bundle(True, future=True, with_file=False))
            self.assertEqual(dropped, ["future_record"])
            self.assertEqual(b, self.bundle(True))

    def test_a_malformed_unread_record_refuses(self):
        from unittest import mock
        from aurora_speaker_upgrade.asahi_firmware import audio_tuning as at
        b = self.bundle(False, future=True)
        m = json.loads(b[at.MANIFEST])
        m["future_record"]["path"] = "AID36/a.plist"
        b[at.MANIFEST] = json.dumps(m).encode()
        with mock.patch.dict(collect.UNREAD_RECORDS, self.FUTURE), self.assertRaises(collect.CollectError):
            collect.for_this_reader(b)


class MissingDecoder(unittest.TestCase):
    def test_no_lzfse_is_not_a_refusal_and_downloads_nothing(self):
        """A refusal would outlast installing the package."""
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up
        ident = types.SimpleNamespace(board="j1", acoustic=34, unit="u1")
        with tempfile.TemporaryDirectory() as d, \
                mock.patch.dict(os.environ, {"AURORA_LZFSE_LIB": os.path.join(d, "none.so")}), \
                mock.patch.object(up.aea_ro.sys, "platform", "linux"), \
                mock.patch.object(up, "speaker_id_source", return_value=(None, False, "x")), \
                mock.patch.object(up.ipsw, "use_connect"), \
                mock.patch.object(up.ipsw, "open_system", side_effect=up.ipsw.IpswError("read")) as opened:
            a = types.SimpleNamespace(scratch=d, chosen=None, installer_dirs=[], ipsw=None)
            with self.assertRaisesRegex(up.Retry, "lzfse"):
                up.acquire(ident, a)
        opened.assert_not_called()


class LiveCheck(unittest.TestCase):
    """J316s, Ubuntu GNOME: the first pilots right after the login hit a
    stalled graph, and the refusal kept every later boot from trying."""

    def live(self, *results):
        """selfcheck_live with one (exit code, [(step, result)][, live_pilots])
        per verify."""
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up
        todo, slept = list(results), []

        def verify(argv, **_kw):
            code, steps, *played = todo.pop(0)
            if steps is not None:
                with open(argv[argv.index("--json") + 1], "w") as f:
                    json.dump({"steps": [{"name": n, "result": r, "detail": "x"} for n, r in steps],
                               "live_pilots": played[0] if played else code == 0}, f)
            return types.SimpleNamespace(returncode=code, stdout="", stderr="")

        with tempfile.TemporaryDirectory() as d, mock.patch.object(up, "run_v2", verify), \
                mock.patch.object(up, "tool", lambda n: n), mock.patch.object(up, "say"):
            try:
                out = up.selfcheck_live(types.SimpleNamespace(scratch=d), sleep=slept.append)
            except (up.Refused, up.Retry) as e:
                out = type(e)
        self.assertEqual(todo, [])
        return out, slept

    def test_a_stalled_graph_gets_a_second_look(self):
        from aurora_speaker_upgrade import upgrade as up
        good = [("kernel", "pass"), ("hardware", "pass"), ("voicing", "pass")]
        stalled, passed = (1, good + [("graph", "refused")]), (0, good + [("graph", "pass")])
        self.assertEqual(self.live(passed), (True, []))
        self.assertEqual(self.live(stalled, passed), (True, [up.LIVE_AGAIN_S]))
        self.assertEqual(self.live(stalled, stalled), (up.GraphUnsteady, [up.LIVE_AGAIN_S]))

    def test_a_second_look_that_played_nothing_does_not_clear_the_first(self):
        # the user logged out in between, or v2's nodes left PipeWire
        from aurora_speaker_upgrade import upgrade as up
        good = [("kernel", "pass"), ("hardware", "pass"), ("voicing", "pass")]
        stalled, nothing = (1, good + [("graph", "refused")]), (0, good + [("graph", "pass")], False)
        self.assertEqual(self.live(stalled, nothing), (up.GraphUnsteady, [up.LIVE_AGAIN_S]))
        # with no session from the start there was no refusal to clear
        self.assertEqual(self.live(nothing), (False, []))

    def test_any_other_failure_still_refuses_at_once(self):
        from aurora_speaker_upgrade import upgrade as up
        stalled = (1, [("kernel", "pass"), ("graph", "refused")])
        for bad in ((1, [("kernel", "pass"), ("hardware", "refused")]), (1, [("voicing", "refused")]), (1, None),
                    (3, [("internal", "error")]), (3, [("graph", "refused")])):
            with self.subTest(bad):
                self.assertEqual(self.live(bad), (up.Refused, []))
                self.assertEqual(self.live(stalled, bad), (up.Refused, [up.LIVE_AGAIN_S]))


class DualKernelRun(unittest.TestCase):
    """cmd_run on a dual kernel (linux 98cb6a86+): any older daemon stops, the tuning
    compiles, the interface goes to the lease right before the self-check
    (which makes this kernel's hardware record with --switch-interface, then
    verifies), and only then the setting is written and v2 restarted."""

    def test_order_and_setting(self):
        calls, rc, iface = self.dual_run()
        self.assertEqual(rc, "ok")
        self.assertIsNotNone(iface)
        self.assertTrue(iface.startswith(f"v2\nboard=j316s\nunit={'u' * 64}\nbundle="), iface)
        self.assertIn("bundle=", iface)
        self.assertIn("/store/bundles/dg", iface)
        self.assertIn("checked=yes", iface)
        names = self.names(calls)
        i = names.index
        # the session stops before the lease and starts on the new graph before verify
        self.assertLess(i("speakerguardd-provision run"), i("session_stop"))
        self.assertLess(i("session_stop"), i("iface"))
        self.assertLess(i("speakerguardd-provision activate"), i("session_start"))
        self.assertLess(i("session_start"), i("speakerguardd-selfcheck verify"))
        # v2 starts only afterwards, so verify is told not to expect it
        self.assertIn("--before-start", calls[i("speakerguardd-selfcheck verify")][1])
        self.assertEqual(names.count("session_stop"), 1)
        self.assertEqual(names.count("session_start"), 1)
        # and the whole verify runs once v2 has the speakers
        verifies = [n for n, c in enumerate(calls) if names[n] == "speakerguardd-selfcheck verify"]
        self.assertEqual(len(verifies), 2)
        self.assertNotIn("--before-start", calls[verifies[1]][1])
        self.assertLess(calls.index(("systemctl", "restart", "speakerguardd-v2.service")), verifies[1])
        # an idle v2 says nothing: only after the pilots must it have granted
        self.assertLess(calls.index(("wait_v2", False)), verifies[1])
        self.assertLess(verifies[1], calls.index(("wait_v2", True)))

    def test_without_a_user_session_a_running_v2_is_enough(self):
        calls, rc, iface = self.dual_run(granted=False, pilots=False)
        self.assertEqual(rc, "ok")
        self.assertIsNotNone(iface)
        self.assertTrue(iface.startswith(f"v2\nboard=j316s\nunit={'u' * 64}\nbundle="), iface)
        self.assertIn("bundle=", iface)
        self.assertIn("/store/bundles/dg", iface)
        self.assertIn("checked=yes", iface)
        self.assertNotIn(("wait_v2", True), calls)

    def test_a_running_v2_that_fails_goes_back_to_the_floor(self):
        for kw, want in (({"live_rc": 1}, "refused"), ({"live_rc": 3}, "refused"), ({"live_rc": 2}, "retry"),
                         ({"granted": False}, "refused")):
            with self.subTest(**kw):
                calls, rc, iface = self.dual_run(**kw)
                self.assertEqual(rc, want)
                self.assertIsNone(iface)
                restart = calls.index(("systemctl", "restart", "speakerguardd-v2.service"))
                self.assertLess(restart, calls.index(("systemctl", "stop", "speakerguardd-v2.service")))
                self.assertEqual(self.names(calls)[-1], "session_start")
                self.assert_no_older_start(calls)

    def test_only_this_start_of_v2_can_report_the_grant(self):
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up
        kernel = "Speaker protection granted (0 speaker starts refused before)\n"
        own = "protection granted\n"

        def granted(this_start, active=0, played=True):
            def run(argv, **kw):
                out = ""
                if argv[:2] == ["systemctl", "is-active"]:
                    return types.SimpleNamespace(returncode=active, stdout="", stderr="")
                if argv[:2] == ["systemctl", "show"]:
                    out = "abc\n"
                elif argv[0] == "journalctl":
                    # the self-check's own lease, and an earlier start of v2
                    out = this_start if "_SYSTEMD_INVOCATION_ID=abc" in argv else kernel + own
                return types.SimpleNamespace(returncode=0, stdout=out, stderr="")
            with mock.patch.object(up, "run", run), mock.patch.object(up.time, "sleep", lambda s: None), \
                    mock.patch.object(up, "v2_unit", return_value="speakerguardd-v2.service"):
                return up.wait_v2(played, wait=0.05)
        self.assertTrue(granted("sense binding offered\n" + own))
        self.assertTrue(granted("", played=False))
        self.assertFalse(granted("V/I sense initialized\n"))
        self.assertFalse(granted("granted, but the amp volume reports no ceiling (no dB scale at its maximum)\n"))
        self.assertFalse(granted("nothing plays: protection released, granted again when a stream starts\n"))
        self.assertFalse(granted(own, active=3))
        self.assertFalse(granted(own, active=3, played=False))

    def test_an_amp_fault_cancels_an_earlier_grant(self):
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up
        log = "protection granted\namp fault, protection withdrawn until restart: OverTemp\n"
        for out in (log, log + "protection granted\n"):
            def run(argv, **kw):
                return types.SimpleNamespace(returncode=0, stderr="", stdout={"systemctl": "abc\n"}.get(argv[0], out))
            with mock.patch.object(up, "run", run), mock.patch.object(up.time, "sleep", lambda s: None), \
                    mock.patch.object(up, "v2_unit", return_value="speakerguardd-v2.service"), \
                    self.assertRaisesRegex(up.AmpFault, "amplifier fault"):
                up.wait_v2(True, wait=0.05)

    def test_a_run_cut_short_in_the_live_check_is_not_on_record_as_switched(self):
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up
        saved = []
        iface_during_live = []
        save = up.Store.save

        def keep(store, state):
            saved.append(state.get("switched"))
            save(store, state)

        def cut(a, **_kw):
            saved.append("live check")
            iface_during_live.append(os.path.exists(up.Store(a.store).interface))
            raise KeyboardInterrupt
        with mock.patch.object(up.Store, "save", keep), mock.patch.object(up, "selfcheck_live", cut), \
                self.assertRaises(KeyboardInterrupt):
            self.dual_run()
        self.assertIn("live check", saved)
        self.assertNotIn(True, saved)
        self.assertEqual(iface_during_live, [False])
        saved.clear()
        with mock.patch.object(up.Store, "save", keep):
            self.assertEqual(self.dual_run()[1], "ok")
        self.assertIs(saved[-1], True)

    def test_an_unsteady_graph_leaves_a_notice_and_no_refusal(self):
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up
        notes = []
        with mock.patch.object(up, "selfcheck_live", side_effect=up.GraphUnsteady("x")), \
                mock.patch.object(up, "floor_notice", lambda a, mode, why, step: notes.append((mode, why, step))):
            _calls, rc, iface = self.dual_run()
        self.assertEqual((rc, iface), ("retry", None))
        self.assertEqual([n[0] for n in notes], ["dual"])
        self.assertIn("sudo aurora-speaker-upgrade", notes[0][2])

    def test_refusal_leaves_the_speakers_at_the_floor(self):
        """A refused switch stops v2 and brings the session back on the
        distribution's graph; it never writes the volume lock back and never
        starts an older daemon."""
        calls, rc, iface = self.dual_run(verify_rc=1)
        self.assertEqual(rc, "refused")
        self.assertIsNone(iface)
        names = self.names(calls)
        i = names.index
        last = len(names) - 1 - names[::-1].index("session_start")
        self.assertLess(i("session_stop"), i("iface"))
        self.assertLess(calls.index(("systemctl", "stop", "speakerguardd-v2.service")), last)
        self.assertLess(names.index("speakerguardd-provision deactivate"), last)
        self.assertNotIn(("iface", "Speaker Volume Unlock"), calls)
        self.assertNotIn(("systemctl", "restart", "speakerguardd-v2.service"), calls)
        self.assert_no_older_start(calls)

    def assert_no_older_start(self, calls):
        for c in calls:
            if c[0] == "systemctl" and c[1] in ("start", "restart", "enable", "unmask", "reset-failed"):
                self.assertNotIn("speakersafetyd", " ".join(c), c)
                self.assertNotEqual(c[-1], "speakerguardd.service", c)

    def test_session_that_will_not_stop_refuses_before_the_switch(self):
        calls, rc, iface = self.dual_run(session_stop_ok=False)
        self.assertEqual(rc, "refused")
        names = self.names(calls)
        self.assertNotIn(("iface", "Speaker Protection"), calls)
        self.assertNotIn("speakerguardd-selfcheck run", names)
        self.assertIn("session_start", names)
        self.assert_no_older_start(calls)

    def test_session_stop_timeout_is_a_refusal(self):
        import subprocess
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        def run(argv, **kw):
            if argv[-1] == "--help":
                import types
                return types.SimpleNamespace(returncode=0, stdout="session-stop session-start", stderr="")
            raise subprocess.TimeoutExpired(argv, kw.get("timeout"))
        with mock.patch.object(up, "tool", lambda n: "/x/" + n), mock.patch.object(up, "run", run), \
                mock.patch.object(up, "v2_unit", return_value="speakerguardd-v2.service"), \
                mock.patch.object(up, "say", lambda m: None):
            with self.assertRaises(up.Refused):
                up.session_stop()
            up.session_start()  # never raises
        self.assertGreater(up.SESSION_STOP_LIMIT_S, 15 + 10 + 15)

    def names(self, calls):
        return [c[0] if c[0] != "run" else os.path.basename(c[1][0]) + " " + c[1][1] for c in calls]

    def dual_run(self, verify_rc=0, session_stop_ok=True, live_rc=0, granted=True, pilots=True):
        import tempfile, types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up
        calls = []
        rc = iface = None
        with tempfile.TemporaryDirectory() as d:
            store = os.path.join(d, "store")
            conf = os.path.join(d, "speakerguardd.conf")
            with open(conf, "w") as f:
                f.write("SGV2_TUNING=--bundle /b\n")

            class Ident:
                unit, board, acoustic = "u" * 64, "j316s", 9

                def __init__(self, adt):
                    pass

                def matches_dt(self):
                    return True

            def run(argv, **kw):
                if argv[-1] == "--help":
                    return types.SimpleNamespace(returncode=0, stdout="run verify --switch-interface deactivate --before-start", stderr="")
                calls.append(("run", tuple(argv)))
                code = 0
                if argv[1:2] == ["verify"]:
                    code = verify_rc if "--before-start" in argv else live_rc
                    if "--before-start" not in argv:
                        with open(argv[argv.index("--json") + 1], "w") as f:
                            json.dump({"live_pilots": pilots}, f)
                return types.SimpleNamespace(returncode=code, stdout="", stderr="")

            def stop():
                calls.append(("session_stop",))
                if not session_stop_ok:
                    raise up.Refused("the seat user's audio session did not stop")
            a = types.SimpleNamespace(store=store, adt=None, no_switch=False, force=False, scratch=os.path.join(d, "s"),
                                      chosen="/nonexistent", installer_dirs=[], ipsw=None)
            with contextlib.ExitStack() as es:
                es.enter_context(mock.patch.object(up.collect, "Identity", Ident))
                es.enter_context(mock.patch.object(up, "interface_mode", return_value=("dual", "1")))
                es.enter_context(mock.patch.object(up, "card_identity", return_value="AppleJ316"))
                es.enter_context(mock.patch.object(up, "acquire", return_value=({}, {"source": "ipsw", "aid": "AID9"})))
                es.enter_context(mock.patch.object(up, "digest", return_value="dg"))
                es.enter_context(mock.patch.object(up.Store, "put_bundle", lambda self, b: None))
                es.enter_context(mock.patch.object(up.Store, "read_bundle", lambda self: None))
                es.enter_context(mock.patch.object(up, "PROVISION_CONF", os.path.join(d, "provision.conf")))
                es.enter_context(mock.patch.object(up, "V2_CONF", conf))
                es.enter_context(mock.patch.object(up, "tool", lambda name: "/x/" + name))
                es.enter_context(mock.patch.object(up, "run", run))
                es.enter_context(mock.patch.object(up, "older_stop", lambda: calls.append(("older_stop",))))
                es.enter_context(mock.patch.object(up, "session_stop", stop))
                es.enter_context(mock.patch.object(up, "session_start", lambda: calls.append(("session_start",))))
                es.enter_context(mock.patch.object(up, "interface_set", lambda card, v: calls.append(("iface", v))))
                es.enter_context(mock.patch.object(up, "systemctl", lambda *x: calls.append(("systemctl",) + x) or types.SimpleNamespace(returncode=0, stdout="", stderr="")))
                es.enter_context(mock.patch.object(up, "v2_unit", return_value="speakerguardd-v2.service"))
                es.enter_context(mock.patch.object(up, "say", lambda m: None))
                es.enter_context(mock.patch.object(up, "wait_v2", lambda played: calls.append(("wait_v2", played)) or granted or not played))
                try:
                    rc = "ok" if up.cmd_run(a) == up.EXIT_OK else "other"
                except up.Refused:
                    rc = "refused"
                except up.Retry:
                    rc = "retry"
                iface = up.read_text(os.path.join(store, "interface"))
        return calls, rc, iface

    def test_order_before_the_session_hooks(self):
        calls, rc, _ = self.dual_run()
        names = self.names(calls)
        i = names.index
        self.assertLess(i("older_stop"), i("speakerguardd-provision run"))
        self.assertLess(i("speakerguardd-provision run"), i("iface"))
        self.assertLess(i("iface"), i("speakerguardd-selfcheck run"))
        self.assertLess(i("speakerguardd-selfcheck run"), i("speakerguardd-selfcheck verify"))
        # the graph is generated from the new record before verify (whose graph step needs it)
        self.assertLess(i("speakerguardd-selfcheck run"), i("speakerguardd-provision activate"))
        self.assertLess(i("speakerguardd-provision activate"), i("speakerguardd-selfcheck verify"))
        sc = [c[1] for c in calls if c[0] == "run" and c[1][1:2] == ("run",) and "selfcheck" in c[1][0]][0]
        self.assertIn("--switch-interface", sc)
        self.assertEqual(sc[-2:], ("--bundle", "/b"))
        self.assertIn(("iface", "Speaker Protection"), calls)


class V2OnlyKernelRun(unittest.TestCase):
    """cmd_run on a v2-only kernel (e.g. K114s): when no passing hardware
    self-check record exists yet for this kernel and blob, run the silent
    self-check (stopping the seat session and any running v2 first) and
    activate the graph before verify; when a bound record already matches,
    skip the hardware run and leave the running session alone."""

    def names(self, calls):
        return [c[0] if c[0] != "run" else os.path.basename(c[1][0]) + " " + c[1][1] for c in calls]

    def v2_only_run(self, check_rc=1, sc_run_rc=0, verify_rc=0, verify_json=None,
                    session_stop_ok=True, starts_at_boot=True, live_rc=0, granted=True, pilots=True):
        import tempfile, types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up
        calls = []
        rc = exc = switched = pconf_text = None
        with tempfile.TemporaryDirectory() as d:
            store = os.path.join(d, "store")
            pconf = os.path.join(d, "provision.conf")
            conf = os.path.join(d, "speakerguardd.conf")
            with open(conf, "w") as f:
                f.write("SGV2_TUNING=--bundle /b\n")

            class Ident:
                unit, board, acoustic = "u" * 64, "k114s", 49

                def __init__(self, adt):
                    pass

                def matches_dt(self):
                    return True

            def run(argv, **kw):
                if argv[-1] == "--help":
                    return types.SimpleNamespace(
                        returncode=0, stdout="check run verify --switch-interface deactivate --before-start", stderr=""
                    )
                calls.append(("run", tuple(argv)))
                code = 0
                if "selfcheck" in argv[0]:
                    if argv[1:2] == ["check"]:
                        code = check_rc
                    elif argv[1:2] == ["run"]:
                        code = sc_run_rc
                    elif argv[1:2] == ["verify"]:
                        code = verify_rc if "--before-start" in argv else live_rc
                        js_path = argv[argv.index("--json") + 1]
                        if "--before-start" in argv:
                            if verify_json is not None:
                                with open(js_path, "w") as f:
                                    json.dump(verify_json, f)
                        else:
                            with open(js_path, "w") as f:
                                json.dump({"live_pilots": pilots}, f)
                return types.SimpleNamespace(returncode=code, stdout="", stderr="")

            def stop():
                calls.append(("session_stop",))
                if not session_stop_ok:
                    raise up.Refused("the seat user's audio session did not stop")

            a = types.SimpleNamespace(store=store, adt=None, no_switch=False, force=False, scratch=os.path.join(d, "s"),
                                      chosen="/nonexistent", installer_dirs=[], ipsw=None)
            with contextlib.ExitStack() as es:
                es.enter_context(mock.patch.object(up.collect, "Identity", Ident))
                es.enter_context(mock.patch.object(up, "interface_mode", return_value=("v2-only", "0")))
                es.enter_context(mock.patch.object(up, "card_identity", return_value="AppleK114"))
                es.enter_context(mock.patch.object(up, "acquire", return_value=({}, {"source": "ipsw", "aid": "AID49"})))
                es.enter_context(mock.patch.object(up, "digest", return_value="dg"))
                es.enter_context(mock.patch.object(up.Store, "put_bundle", lambda self, b: None))
                es.enter_context(mock.patch.object(up.Store, "read_bundle", lambda self: None))
                es.enter_context(mock.patch.object(up, "PROVISION_CONF", pconf))
                es.enter_context(mock.patch.object(up, "V2_CONF", conf))
                es.enter_context(mock.patch.object(up, "tool", lambda name: "/x/" + name))
                es.enter_context(mock.patch.object(up, "run", run))
                es.enter_context(mock.patch.object(up, "older_stop", lambda: calls.append(("older_stop",))))
                es.enter_context(mock.patch.object(up, "session_stop", stop))
                es.enter_context(mock.patch.object(up, "session_start", lambda: calls.append(("session_start",))))
                es.enter_context(mock.patch.object(up, "interface_set", lambda card, v: calls.append(("iface", v))))
                es.enter_context(mock.patch.object(up, "starts_at_boot", lambda u: starts_at_boot))
                es.enter_context(mock.patch.object(
                    up, "systemctl",
                    lambda *x: calls.append(("systemctl",) + x) or types.SimpleNamespace(returncode=0, stdout="", stderr=""),
                ))
                es.enter_context(mock.patch.object(up, "v2_unit", return_value="speakerguardd-v2.service"))
                es.enter_context(mock.patch.object(up, "say", lambda m: None))
                es.enter_context(mock.patch.object(
                    up, "wait_v2", lambda played: calls.append(("wait_v2", played)) or granted or not played
                ))
                try:
                    rc = "ok" if up.cmd_run(a) == up.EXIT_OK else "other"
                except up.Refused as e:
                    rc, exc = "refused", e
                except up.Retry as e:
                    rc, exc = "retry", e
                switched = bool(up.Store(store).state().get("switched"))
                pconf_text = up.read_text(pconf)
        return calls, rc, exc, switched, pconf_text

    def test_first_try_runs_selfcheck_activates_graph_and_verifies(self):
        calls, rc, exc, switched, pconf_text = self.v2_only_run(check_rc=1)
        self.assertEqual((rc, exc, switched), ("ok", None, True))
        # Tuning path is committed atomically inside store.interface, never
        # mutating /etc/speakerguardd/provision.conf.
        self.assertIsNone(pconf_text)
        names = self.names(calls)
        i = names.index
        self.assertNotIn("older_stop", names)
        self.assertNotIn("iface", names)
        self.assertLess(i("speakerguardd-provision run"), i("speakerguardd-selfcheck check"))
        self.assertLess(i("speakerguardd-selfcheck check"), i("session_stop"))
        self.assertLess(i("session_stop"), calls.index(("systemctl", "stop", "speakerguardd-v2.service")))
        self.assertLess(calls.index(("systemctl", "stop", "speakerguardd-v2.service")), i("speakerguardd-selfcheck run"))
        self.assertLess(i("speakerguardd-selfcheck run"), i("speakerguardd-provision activate"))
        self.assertLess(i("speakerguardd-provision activate"), i("session_start"))
        self.assertLess(i("session_start"), i("speakerguardd-selfcheck verify"))
        sc = [c[1] for c in calls if c[0] == "run" and c[1][1:2] == ("run",) and "selfcheck" in c[1][0]][0]
        self.assertNotIn("--switch-interface", sc)
        self.assertEqual(sc[-2:], ("--bundle", "/b"))
        verifies = [n for n, name in enumerate(names) if name == "speakerguardd-selfcheck verify"]
        self.assertEqual(len(verifies), 2)
        self.assertIn("--before-start", calls[verifies[0]][1])
        self.assertNotIn("--before-start", calls[verifies[1]][1])
        self.assertLess(calls.index(("systemctl", "restart", "speakerguardd-v2.service")), verifies[1])

    def test_existing_bound_record_skips_run_and_keeps_session(self):
        calls, rc, exc, switched, _ = self.v2_only_run(check_rc=0)
        self.assertEqual((rc, exc, switched), ("ok", None, True))
        names = self.names(calls)
        self.assertNotIn("session_stop", names)
        self.assertNotIn("session_start", names)
        # Step 4 stops v2 before committing checked=no and proving the final
        # start in Step 5, so v2 ends active on checked=yes without stopping the user session.
        self.assertNotIn(("session_stop",), calls)
        self.assertNotIn("speakerguardd-selfcheck run", names)
        self.assertLess(names.index("speakerguardd-provision activate"), names.index("speakerguardd-selfcheck verify"))

    def test_failed_selfcheck_run_restarts_session_and_returns_to_floor(self):
        calls, rc, exc, switched, pconf_text = self.v2_only_run(check_rc=1, sc_run_rc=1)
        self.assertEqual((rc, switched), ("refused", False))
        self.assertIsNone(pconf_text)
        names = self.names(calls)
        self.assertNotIn("speakerguardd-selfcheck verify", names)
        self.assertLess(names.index("speakerguardd-selfcheck run"), names.index("session_start"))
        self.assertLess(names.index("session_start"), calls.index(("systemctl", "restart", "speakerguardd-v2.service")))

    def test_session_stop_failure_refuses_without_stopping_v2_or_running_selfcheck(self):
        calls, rc, exc, switched, pconf_text = self.v2_only_run(check_rc=1, session_stop_ok=False)
        self.assertEqual((rc, switched), ("refused", False))
        self.assertIsNone(pconf_text)
        names = self.names(calls)
        self.assertNotIn(("systemctl", "stop", "speakerguardd-v2.service"), calls)
        self.assertNotIn("speakerguardd-selfcheck run", names)
        self.assertIn("session_start", names)

    def test_verify_cannot_run_reports_actual_step_reason(self):
        report = {
            "result": "cannot-run",
            "steps": [
                {"name": "kernel", "result": "pass", "detail": "AppleK114: v2 interface only"},
                {"name": "graph", "result": "cannot-run", "detail": "pw-top could not read the speaker graph (exit 1)"},
            ],
        }
        _, rc, exc, switched, _ = self.v2_only_run(check_rc=0, verify_rc=2, verify_json=report)
        self.assertEqual((rc, switched), ("retry", False))
        self.assertIn("graph: pw-top could not read the speaker graph (exit 1)", str(exc))
        self.assertNotIn("a session holds the speakers", str(exc))


    def test_an_unsteady_graph_before_v2_starts_is_no_refusal(self):
        """Right after a login the session's graph may still be loading. One
        more look, then a retry with a notice, never a lasting refusal."""
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        def report(step):
            return {"steps": [{"name": "kernel", "result": "pass", "detail": "x"},
                              {"name": step, "result": "refused", "detail": "x"}]}

        for step, want, looks in (("graph", "retry", 2), ("hardware", "refused", 1)):
            notes, slept = [], []
            with self.subTest(step), mock.patch.object(up.selfcheck, "__defaults__", (None, slept.append)), \
                    mock.patch.object(up, "floor_notice", lambda a, mode, why, how: notes.append(how)):
                calls, rc, _exc, switched, pconf_text = self.v2_only_run(check_rc=0, verify_rc=1,
                                                                         verify_json=report(step))
                self.assertEqual((rc, switched, pconf_text), (want, False, None))
                self.assertEqual(self.names(calls).count("speakerguardd-selfcheck verify"), looks)
                self.assertEqual(slept, [up.LIVE_AGAIN_S] * (looks - 1))
                self.assertEqual(len(notes), looks - 1)

    def test_a_graph_that_settles_before_v2_starts_is_switched(self):
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up
        looks = iter((True, False))
        run_v2 = up.run_v2

        def verify(argv, **kw):
            r = run_v2(argv, **kw)
            if "--before-start" in argv and not next(looks):
                r.returncode = 0
            return r

        report = {"steps": [{"name": "graph", "result": "refused", "detail": "x"}]}
        with mock.patch.object(up.selfcheck, "__defaults__", (None, lambda _s: None)), \
                mock.patch.object(up, "run_v2", verify):
            _calls, rc, exc, switched, _ = self.v2_only_run(check_rc=0, verify_rc=1, verify_json=report)
        self.assertEqual((rc, exc, switched), ("ok", None, True))


class BootRefusalRecord(unittest.TestCase):
    """The boot unit does not redo a refusal at every boot: same unit, kernel
    and speakerguardd -> skipped (exit 0); a by-hand run, or any change of
    the key, tries again; a success clears the record."""

    def setUp(self):
        import tempfile, types
        from aurora_speaker_upgrade import upgrade as up
        self.up, self.dir = up, tempfile.mkdtemp()
        self.calls, self.result = 0, "refuse"
        self.saved = (up._cmd_run, collect.Identity, up.refusal_key, up.Store.ensure, up.v2_owns_speakers)
        test = self

        def fake_run(a):
            test.calls += 1
            if test.result == "refuse":
                raise up.Refused("the speaker self-check refused this Mac (exit 1)")
            return up.EXIT_OK
        up._cmd_run = fake_run
        collect.Identity = lambda adt=None: types.SimpleNamespace(unit="u1")
        self.key = "k1"
        up.refusal_key = lambda identity, *_: test.key
        up.Store.ensure = lambda self: os.makedirs(self.root, mode=0o700, exist_ok=True)
        up.v2_owns_speakers = lambda _m, _c, **_kw: False
        self.a = lambda boot: types.SimpleNamespace(
            store=self.dir, adt=None, at_boot=boot, seat_pending=os.path.join(self.dir, "seat-pending"),
            notice=os.path.join(self.dir, "notice"),
            desktop_notice=os.path.join(self.dir, "desktop-notice"))

    def tearDown(self):
        import shutil
        up = self.up
        up._cmd_run, collect.Identity, up.refusal_key, up.Store.ensure, up.v2_owns_speakers = self.saved
        shutil.rmtree(self.dir)

    def test_refusal_is_recorded_and_skipped_at_boot(self):
        up = self.up
        with self.assertRaises(up.Refused):
            up.cmd_run(self.a(True))
        rec = json.load(open(os.path.join(self.dir, "refused.json")))
        self.assertEqual(rec["key"], "k1")
        self.assertIn("self-check refused", rec["reason"])
        self.assertEqual(oct(os.stat(os.path.join(self.dir, "refused.json")).st_mode & 0o777), "0o600")
        self.assertEqual(up.cmd_run(self.a(True)), up.EXIT_OK)
        self.assertEqual(self.calls, 1)

    def test_by_hand_and_new_key_try_again(self):
        up = self.up
        with self.assertRaises(up.Refused):
            up.cmd_run(self.a(True))
        with self.assertRaises(up.Refused):
            up.cmd_run(self.a(False))
        self.assertEqual(self.calls, 2)
        self.key = "k2"
        self.result = "pass"
        self.assertEqual(up.cmd_run(self.a(True)), up.EXIT_OK)
        self.assertEqual(self.calls, 3)
        self.assertFalse(os.path.exists(os.path.join(self.dir, "refused.json")))

    def test_key_covers_kernel_and_tools(self):
        import types
        up = self.up
        k = self.saved[2](types.SimpleNamespace(unit="u1"))
        self.assertRegex(k, r"^[0-9a-f]{64}$")
        self.assertNotEqual(k, self.saved[2](types.SimpleNamespace(unit="u2")))

    def test_stage2_repair_retries_a_refusal_without_a_kernel_update(self):
        from subprocess import CompletedProcess
        from unittest.mock import patch

        up = self.up
        up.refusal_key = self.saved[2]
        result = CompletedProcess([], 0, "1234567890abcdef\n")
        with patch.object(up, "tool", return_value="/fixture/selfcheck"), patch.object(up, "run", return_value=result):
            with self.assertRaises(up.Refused):
                up.cmd_run(self.a(True))
            self.assertEqual(up.cmd_run(self.a(True)), up.EXIT_OK)
            self.assertEqual(self.calls, 1)
            result.stdout = "fedcba0987654321\n"
            self.result = "pass"
            self.assertEqual(up.cmd_run(self.a(True)), up.EXIT_OK)
            self.assertEqual(self.calls, 2)
            self.assertFalse(os.path.exists(os.path.join(self.dir, "refused.json")))

    def test_tuning_arrival_retries_a_refusal_at_boot(self):
        import tempfile, types
        up = self.up
        real_key = self.saved[2]
        with tempfile.TemporaryDirectory() as vendor_dir, tempfile.TemporaryDirectory() as store_bundle:
            ident = types.SimpleNamespace(unit="u1")
            k_empty = real_key(ident, [vendor_dir], store_bundle)
            manifest = os.path.join(vendor_dir, up.audio_tuning.MANIFEST)
            with open(manifest, "wb") as f:
                f.write(b'{"aid":"AID20","macos_build":"26B123"}')
            k_vendor = real_key(ident, [vendor_dir], store_bundle)
            self.assertNotEqual(k_empty, k_vendor)
            with open(manifest, "wb") as f:
                f.write(b'{"aid":"AID20","macos_build":"26C1"}')
            k_updated = real_key(ident, [vendor_dir], store_bundle)
            self.assertNotEqual(k_vendor, k_updated)
            with open(os.path.join(store_bundle, up.audio_tuning.MANIFEST), "wb") as f:
                f.write(b'{"aid":"AID20","macos_build":"26B123"}')
            self.assertNotEqual(k_updated, real_key(ident, [vendor_dir], store_bundle))

        up.refusal_key = real_key
        with tempfile.TemporaryDirectory() as vendor_dir:
            args = lambda boot: types.SimpleNamespace(
                store=self.dir, adt=None, at_boot=boot, installer_dirs=[vendor_dir],
                notice=os.path.join(self.dir, "notice"),
                desktop_notice=os.path.join(self.dir, "desktop-notice"),
            )
            with self.assertRaises(up.Refused):
                up.cmd_run(args(True))
            self.assertEqual(up.cmd_run(args(True)), up.EXIT_OK)
            self.assertEqual(self.calls, 1)
            with open(os.path.join(vendor_dir, up.audio_tuning.MANIFEST), "wb") as f:
                f.write(b'{"aid":"AID20","macos_build":"26B123"}')
            self.result = "pass"
            self.assertEqual(up.cmd_run(args(True)), up.EXIT_OK)
            self.assertEqual(self.calls, 2)
            self.assertFalse(os.path.exists(os.path.join(self.dir, "refused.json")))


class FirstBootNoSeatRetry(unittest.TestCase):
    """speakerguardd#274: first boot before a regular user exists (plasma-setup
    / gnome-initial-setup, or a multi-user Mac before first login) leaves the
    speakers at the floor, writes no refused.json, marks seat-pending for the
    seat follower, and retries on the first login; a later refusal clears the
    marker and keeps the floor."""

    def run_upgrade(self, at_boot, prov_rc, prov_stderr="", selfcheck_err=None, existing_marker=False,
                    prov_sequence=None, seat_after_mark=None, acquire_exc=None, rows=True, boot_allow=(),
                    mode="dual", existing_notice=False, store_setup=None, sessions=(None,), v2_starts=True,
                    v2_err=None, v2_owns=False, wait_exc=None, acoustic=34, **args):
        import contextlib
        import stat
        import subprocess
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import collect, upgrade as up

        with tempfile.TemporaryDirectory() as d:
            store = os.path.join(d, "store")
            pconf = os.path.join(d, "etc", "provision.conf")
            marker = os.path.join(d, "run", "seat-pending")
            notice = os.path.join(d, "run", "motd.d", "50-aurora-speakers.motd")
            desktop_notice = os.path.join(d, "run", "aurora-speaker-notice")
            if existing_marker:
                up.mark_seat_pending(marker)
            if existing_notice:
                up.write_notice("old", notice)
                up.write_notice("old desktop", desktop_notice)
            bundle = {"manifest.json": json.dumps({"unit_id": "u1", "aid": f"AID{acoustic}", "macos_build": "27.2"}).encode()}
            ident = types.SimpleNamespace(unit="u1", acoustic=acoustic, board="j1", spts=b"ts", matches_dt=lambda: True)
            a = types.SimpleNamespace(
                store=store, adt=None, at_boot=at_boot, force=False, no_switch=False,
                seat_pending=marker, notice=notice, desktop_notice=desktop_notice,
                scratch=os.path.join(d, "scratch"),
                chosen=collect.CHOSEN_SPID, installer_dirs=[], ipsw=None,
            )
            vars(a).update(args)
            if store_setup:
                store_setup(up, up.Store(store), ident, a)

            seats = list(sessions)
            events = []
            prov_calls = []
            seq = list(prov_sequence) if prov_sequence is not None else [(prov_rc, prov_stderr)]

            def fake_run_v2(argv, **kw):
                idx = len(prov_calls)
                prov_calls.append(argv)
                events.append(f"provision:{idx + 1}")
                rc_i, err_i = seq[min(idx, len(seq) - 1)]
                return subprocess.CompletedProcess(argv, rc_i, "", err_i)

            def fake_selfcheck(_a, _mode=None):
                events.append("selfcheck")
                if selfcheck_err is not None:
                    raise selfcheck_err

            back_calls = []
            real_back = up.back_to_floor
            real_mark = up.mark_seat_pending

            def spy_back(*args, **kw):
                back_calls.append(args)
                events.append("back_to_floor")
                return real_back(*args, **kw)

            def spy_mark(path=None, switching=None):
                events.append(f"switching:{switching}" if switching else "mark_seat_pending")
                return real_mark(path, switching)

            acquire_waits = []

            def fake_wait_v2(played):
                if v2_err is not None:
                    raise v2_err
                return v2_starts

            def fake_acquire(i, a, w):
                acquire_waits.append(w)
                if acquire_exc is not None:
                    raise acquire_exc
                return bundle, {"aid": "AID34", "macos_build": "27.2", "source": "ipsw"}

            def fake_seat0_user():
                events.append(f"seat0_user:marker={os.path.exists(marker)}")
                return seat_after_mark

            def fake_wait_iface(wait):
                if wait_exc is not None:
                    raise wait_exc
                return mode, "0"

            patches = [
                (collect, "Identity", lambda adt=None: ident),
                (up, "refusal_key", lambda *_a, **_kw: "k1"),
                (up, "wait_interface_mode", fake_wait_iface),
                (up, "interface_mode", lambda: (mode, "0")),
                (up, "playback_proof", lambda aid: [{"evidence": "x", "covers": ["a"]}] if rows else []),
                (up, "boot_allow_aids", lambda paths=None: set(boot_allow)),
                (up, "card_identity", lambda c: "AppleJ614"),
                (up, "acquire_waiting", fake_acquire),
                (up, "same_speaker_card", lambda m, c, i: None),
                (up, "PROVISION_CONF", pconf),
                (up, "tool", lambda name: "/usr/libexec/speakerguardd/" + name),
                (up, "older_stop", lambda: None),
                (up, "session_stop", lambda: None),
                (up, "session_start", lambda: None),
                (up, "graph_deactivate", lambda: None),
                (up, "interface_set", lambda c, v: None),
                (up, "run_v2", fake_run_v2),
                (up, "selfcheck", fake_selfcheck),
                (up, "systemctl", lambda *args: subprocess.CompletedProcess(args, 0, "", "")),
                (up, "wait_v2", fake_wait_v2),
                (up, "v2_owns_speakers", lambda _m, _c, **_kw: v2_owns),
                (up, "back_to_floor", spy_back),
                (up, "mark_seat_pending", spy_mark),
                (up, "seat0_user", fake_seat0_user),
                (up, "seat0_session", lambda: seats.pop(0) if len(seats) > 1 else seats[0]),
            ]
            with contextlib.ExitStack() as stack:
                for target, attr, val in patches:
                    stack.enter_context(mock.patch.object(target, attr, val))
                exc = None
                rc = None
                try:
                    rc = up.cmd_run(a)
                except Exception as e:
                    exc = e
                return {
                    "rc": rc,
                    "exc": exc,
                    "back_calls": len(back_calls),
                    "prov_calls": len(prov_calls),
                    "events": events,
                    "refused_exists": os.path.exists(os.path.join(store, "refused.json")),
                    "interface_exists": os.path.exists(os.path.join(store, "interface")),
                    "interface_enabled": up.interface_enabled(os.path.join(store, "interface"), "j614s", "u1", store=up.Store(store)),
                    "marker_exists": os.path.exists(marker),
                    "marker_text": open(marker).read() if os.path.exists(marker) else None,
                    "marker_mode": stat.S_IMODE(os.stat(marker).st_mode) if os.path.exists(marker) else None,
                    "marker_dir_mode": stat.S_IMODE(os.stat(os.path.dirname(marker)).st_mode) if os.path.exists(marker) else None,
                    "switched": up.Store(store).state().get("switched"),
                    "notice": open(notice).read() if os.path.exists(notice) else None,
                    "desktop_notice": open(desktop_notice).read() if os.path.exists(desktop_notice) else None,
                    "acquire_waits": acquire_waits,
                    "state": up.Store(store).state(),
                    "notice_dir_mode": stat.S_IMODE(os.stat(os.path.dirname(notice)).st_mode)
                    if os.path.exists(notice) else None,
                    "notice_mode": stat.S_IMODE(os.stat(notice).st_mode) if os.path.exists(notice) else None,
                }

    def test_no_seat_user_with_another_failure_is_a_refusal(self):
        """speakerguardd#452: since #451 provisioning exits 1 when the missing
        seat user comes with another failure; that records a refusal, not a
        retry at the first login."""
        from aurora_speaker_upgrade import upgrade as up
        err = ("speakerguardd-provision: FAILED on j713 (7.3.0); speakerguardd will not start and the "
               "speakers stay at the kernel's floor:\n"
               "speakerguardd-provision:   - no seat user: 0 regular users (none)\n"
               "speakerguardd-provision:   - removing the old blob: [Errno 13] Permission denied\n")
        res = self.run_upgrade(at_boot=True, prov_rc=1, prov_stderr=err)
        self.assertNotIsInstance(res["exc"], up.Retry)
        self.assertIsInstance(res["exc"], up.Refused)
        self.assertTrue(res["refused_exists"])
        self.assertFalse(res["marker_exists"])
        self.assertFalse(res["switched"])
        # Any other exit code with the phrase in stderr is not a missing seat user either.
        res = self.run_upgrade(at_boot=True, prov_rc=3,
                               prov_stderr="speakerguardd-provision:   - no seat user: 0 regular users (none)")
        self.assertNotIsInstance(res["exc"], up.Retry)

    def test_no_seat_user_at_boot_leaves_floor_skips_refusal_and_marks_pending(self):
        from aurora_speaker_upgrade import upgrade as up
        for rc, err in ((up.EXIT_NO_SEAT, "no seat user: 0 regular users (none)"),
                        (1, "speakerguardd-provision:   - no seat user: 0 regular users (none)")):
            res = self.run_upgrade(at_boot=True, prov_rc=rc, prov_stderr=err)
            self.assertIsInstance(res["exc"], up.NoSeatUser)
            self.assertIsInstance(res["exc"], up.Retry)
            self.assertEqual(res["back_calls"], 1)
            self.assertEqual(res["prov_calls"], 1)
            self.assertFalse(res["refused_exists"])
            self.assertFalse(res["interface_exists"])
            self.assertFalse(res["switched"])
            self.assertTrue(res["marker_exists"])
            self.assertEqual(res["marker_mode"], 0o600)
            self.assertEqual(res["marker_dir_mode"], 0o700)

    def test_no_network_at_boot_marks_pending_and_says_why(self):
        """A fresh install's first boot without network (Wi-Fi is joined in
        the first-run wizard): the first seat0 login retries, nothing is
        recorded as refused, and a terminal login says why."""
        from aurora_speaker_upgrade import upgrade as up
        old_umask = os.umask(0o077)  # main()'s
        try:
            res = self.run_upgrade(at_boot=True, prov_rc=0, acquire_exc=up.Unreachable("no route to host"))
        finally:
            os.umask(old_umask)
        self.assertIsInstance(res["exc"], up.Unreachable)
        self.assertIsInstance(res["exc"], up.Retry)
        self.assertEqual(res["prov_calls"], 0)
        self.assertEqual(res["acquire_waits"], [up.NET_WAIT_S])
        self.assertTrue(res["marker_exists"])
        self.assertEqual(res["marker_mode"], 0o600)
        self.assertFalse(res["refused_exists"])
        self.assertFalse(res["interface_exists"])
        self.assertIn("muted", res["notice"])
        self.assertIn("network", res["notice"])
        self.assertIn("sudo aurora-speaker-upgrade", res["notice"])
        self.assertEqual(res["notice_mode"], 0o644)
        self.assertEqual(res["notice_dir_mode"], 0o755)

    def test_a_missing_decoder_leaves_a_notice(self):
        from aurora_speaker_upgrade import upgrade as up
        res = self.run_upgrade(at_boot=True, prov_rc=0, acquire_exc=up.NoDecoder("no lzfse"))
        self.assertIsInstance(res["exc"], up.NoDecoder)
        self.assertIn("Install lzfse", res["notice"])

    def test_no_network_later_in_the_boot_tries_once(self):
        """speakerguardd#467: a run the unit (or a login) starts again after
        an unreachable image makes one attempt, so the lock stays free."""
        from aurora_speaker_upgrade import upgrade as up
        res = self.run_upgrade(at_boot=True, prov_rc=0, existing_marker=True, acquire_exc=up.Unreachable("dns"))
        self.assertIsInstance(res["exc"], up.Unreachable)
        self.assertEqual(res["acquire_waits"], [0])
        self.assertTrue(res["marker_exists"])

    def test_only_an_unreachable_image_at_boot_asks_for_a_restart(self):
        import contextlib
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up
        again = up.GraphUnsteady("busy")
        again.again = True
        for argv, err, want in ((["run", "--at-boot"], up.Unreachable("dns"), up.EXIT_AGAIN),
                                (["run", "--at-boot"], up.SeatMoved("moved"), up.EXIT_AGAIN),
                                (["run"], up.SeatMoved("moved"), up.EXIT_RETRY),
                                (["run", "--at-boot"], up.GraphUnsteady("busy"), up.EXIT_RETRY),
                                (["run", "--at-boot"], again, up.EXIT_AGAIN),
                                (["run"], up.Unreachable("dns"), up.EXIT_RETRY),
                                (["run", "--at-boot"], up.NoSeatUser("nobody"), up.EXIT_RETRY),
                                (["run", "--at-boot"], up.Retry("busy"), up.EXIT_RETRY),
                                (["run", "--at-boot"], up.Refused("no"), up.EXIT_REFUSED)):
            old_umask = os.umask(0o077)
            try:
                with mock.patch.object(up, "cmd_run", side_effect=err), mock.patch.object(up.os, "geteuid", return_value=0), \
                        mock.patch.object(up, "locked", contextlib.nullcontext), mock.patch.object(up.collect, "rmtree"):
                    self.assertEqual(up.main(argv), want, (argv, err))
            finally:
                os.umask(old_umask)

    def test_a_login_during_the_switch_is_no_refusal(self):
        """speakerguardd#470: the first-run wizard's session ended under the
        self-check, which failed; nothing was tried again in that boot."""
        from aurora_speaker_upgrade import upgrade as up
        wizard, user = ("c1", "gnome-initial-setup", "greeter"), ("2", "alice", "user")
        gone = up.Refused("the speaker self-check refused this Mac (exit 3)")
        for name, args in (("self-check", {"selfcheck_err": gone}), ("provisioning", {"prov_rc": 3}),
                           ("cannot run", {"selfcheck_err": up.Retry("cannot run now")}), ("v2 start", {"v2_starts": False})):
            for after in (user, None):
                with self.subTest(name, after=after):
                    res = self.run_upgrade(**{"at_boot": True, "prov_rc": 0, "sessions": (wizard, after), **args})
                    self.assertIsInstance(res["exc"], up.SeatMoved)
                    if name != "v2 start":
                        self.assertEqual(res["back_calls"], 1)
                    self.assertFalse(res["refused_exists"])
                    self.assertFalse(res["switched"])
                    self.assertFalse(res["interface_exists"])
                    self.assertTrue(res["marker_exists"])
        res = self.run_upgrade(at_boot=False, prov_rc=0, sessions=(wizard, user), selfcheck_err=gone)
        self.assertIsInstance(res["exc"], up.SeatMoved)
        self.assertFalse(res["marker_exists"])
        # The same session before and after: a refusal, as before.
        res = self.run_upgrade(at_boot=True, prov_rc=0, sessions=(user, user), selfcheck_err=gone)
        self.assertNotIsInstance(res["exc"], up.SeatMoved)
        self.assertTrue(res["refused_exists"])
        self.assertFalse(res["marker_exists"])

    def test_a_login_s_run_names_the_user_it_switches_for(self):
        """speakerguardd#493: speakerguardd-seat leaves that run alone. The
        name is there before provisioning, and gone when the run waits again."""
        from aurora_speaker_upgrade import upgrade as up
        res = self.run_upgrade(at_boot=True, prov_rc=0, existing_marker=True, seat_after_mark="alice")
        self.assertIsNone(res["exc"])
        self.assertLess(res["events"].index("switching:alice"), res["events"].index("provision:1"))
        self.assertFalse(res["marker_exists"])
        res = self.run_upgrade(at_boot=True, prov_rc=0, existing_marker=True, seat_after_mark="alice",
                               acquire_exc=up.Unreachable("dns"))
        self.assertTrue(res["marker_exists"])
        self.assertNotIn("switching", res["marker_text"])
        # No marker (the boot's first run), or by hand: nothing is written.
        for args in ({"at_boot": True}, {"at_boot": False, "existing_marker": True}):
            res = self.run_upgrade(prov_rc=0, seat_after_mark="alice", **args)
            self.assertNotIn("switching:alice", res["events"])

    def test_an_unsteady_graph_is_tried_again_a_few_times_in_one_boot(self):
        """speakerguardd#493: rtkit refused PipeWire real-time priority after
        a login's quick restarts, and nothing tried again in that session."""
        import tempfile
        import types
        from aurora_speaker_upgrade import upgrade as up
        with tempfile.TemporaryDirectory() as d:
            a = types.SimpleNamespace(at_boot=True, seat_pending=os.path.join(d, "run", "seat-pending"))
            self.assertEqual([up.next_retry_delay(a) for _ in range(len(up.RETRY_DELAYS_S) + 1)],
                             [30, 60, 120, 300, 600, None])
            up.reset_retry_count(a)
            self.assertEqual([up.unsteady_again(a) for _ in range(up.UNSTEADY_TRIES + 1)],
                             [True] * up.UNSTEADY_TRIES + [False])
            a.at_boot = False
            self.assertFalse(up.unsteady_again(a))
            # A count that cannot be read or written: no endless retries.
            a.at_boot = True
            with open(os.path.join(d, "run", "unsteady-tries"), "w") as f:
                f.write("x")
            self.assertFalse(up.unsteady_again(a))
            a.seat_pending = os.path.join(d, "run", "unsteady-tries", "seat-pending")
            self.assertFalse(up.unsteady_again(a))
        user = ("2", "alice", "user")
        for args in ({"selfcheck_err": up.GraphUnsteady("x")}, {"v2_err": up.GraphUnsteady("x")}):
            res = self.run_upgrade(at_boot=True, prov_rc=0, sessions=(user, user), **args)
            self.assertTrue(res["exc"].again)
            self.assertEqual(res["exc"].retry_delay, 30)
            self.assertFalse(res["refused_exists"])
            self.assertFalse(res["switched"])
            self.assertIn("in about 30 s", res["notice"])

    def test_an_amp_fault_stays_a_refusal_when_someone_logs_in(self):
        """The fault is the Mac's own: from v2's grant, or behind a live check
        that failed for it as a stalled graph or as 'cannot run now'."""
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up
        wizard, user = ("c1", "gnome-initial-setup", "greeter"), ("2", "alice", "user")
        fault = "protection granted\namp fault, protection withdrawn until restart: OverTemp\n"
        for name, err, log in (("grant", up.AmpFault("amplifier fault"), ""), ("graph", up.GraphUnsteady("stalled"), fault),
                               ("cannot run", up.Retry("not now"), fault), ("self-check", up.Refused("exit 1"), fault)):
            for after in (user, wizard, None):
                with self.subTest(name, after=after), mock.patch.object(up, "v2_log", lambda _u, log=log: log):
                    res = self.run_upgrade(at_boot=True, prov_rc=0, sessions=(wizard, after), v2_err=err)
                    self.assertIsInstance(res["exc"], up.AmpFault)
                    self.assertTrue(res["refused_exists"])
                    self.assertFalse(res["marker_exists"])
                    self.assertFalse(res["switched"])
                    # On amp fault, disk durably writes interface=none, rejected=<bundle> (never v2).
                    self.assertFalse(res["interface_enabled"])
        # A log that cannot be read fails closed (possible fault latched, never switches).
        with mock.patch.object(up, "v2_log", side_effect=OSError("journalctl")):
            res = self.run_upgrade(at_boot=True, prov_rc=0, sessions=(user, user), v2_err=up.GraphUnsteady("stalled"))
        self.assertIsInstance(res["exc"], up.GraphUnsteady)
        self.assertFalse(res["refused_exists"])
        self.assertFalse(res["switched"])

    def stored(self, change=None, **args):
        """A login's run (no network) after a boot run stored the tuning."""
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up
        bundle = {"manifest.json": json.dumps({"unit_id": "u1", "aid": "AID34", "macos_build": "27.2"}).encode()}

        def setup(up, store, ident, a):
            store.ensure()
            state = {"digest": up.digest(bundle), "collect_key": up.collect_key(ident, a), "switched": False,
                     "aid": "AID34", "macos_build": "27.2", "source": "ipsw", "collected": "then"}
            if change:
                change(state, ident)
            store.save(state)

        with mock.patch.object(up.Store, "read_bundle", lambda _s: bundle), \
                mock.patch.object(up.Store, "put_bundle", lambda _s, _b: self.fail("stored again")):
            return self.run_upgrade(**{"at_boot": True, "prov_rc": 0, "existing_marker": True, "store_setup": setup,
                                       "acquire_exc": up.Unreachable("dns"), **args})

    def test_first_login_uses_the_stored_tuning_without_network(self):
        """speakerguardd#467: the boot run fetched the tuning, then found no
        seat user; the login's run fetches nothing."""
        res = self.stored()
        self.assertIsNone(res["exc"])
        self.assertEqual(res["acquire_waits"], [])
        self.assertTrue(res["switched"])
        self.assertFalse(res["marker_exists"])
        self.assertEqual((res["state"]["source"], res["state"]["collected"]), ("ipsw", "then"))

    def test_stored_tuning_is_not_used_when_anything_changed(self):
        from aurora_speaker_upgrade import upgrade as up
        for name, change in (("bundle", lambda s, i: s.update(digest="other")),
                             ("no key (an older version's store)", lambda s, i: s.pop("collect_key")),
                             ("calibration", lambda s, i: setattr(i, "spts", b"new")),
                             ("unit", lambda s, i: setattr(i, "unit", "u2"))):
            with self.subTest(name):
                res = self.stored(change)
                self.assertIsInstance(res["exc"], up.Unreachable)
                self.assertEqual(len(res["acquire_waits"]), 1)
        for name, args in (("--force", {"force": True}), ("--ipsw", {"ipsw": "https://mirror/x.ipsw"}),
                           ("by hand", {"at_boot": False})):
            with self.subTest(name):
                self.assertIsInstance(self.stored(**args)["exc"], up.Unreachable)

    def test_collect_key_follows_the_code_and_the_pin(self):
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up
        ident = types.SimpleNamespace(unit="u1")
        a = types.SimpleNamespace(chosen="/nonexistent", installer_dirs=[])
        with tempfile.TemporaryDirectory() as d:
            os.makedirs(os.path.join(d, "sub"))
            code, pin = os.path.join(d, "sub", "x.py"), os.path.join(d, "pin.json")
            with mock.patch.object(up, "__file__", os.path.join(d, "upgrade.py")), mock.patch.object(up.ipsw, "CATALOG", pin):
                keys = [up.collect_key(ident, a)]
                for path in (code, pin):
                    with open(path, "w") as f:
                        f.write("1")
                    keys.append(up.collect_key(ident, a))
                self.assertEqual(keys[-1], up.collect_key(ident, a))
        self.assertEqual(len(set(keys)), 3)

    def test_no_network_by_hand_marks_nothing(self):
        from aurora_speaker_upgrade import upgrade as up
        res = self.run_upgrade(at_boot=False, prov_rc=0, acquire_exc=up.Unreachable("no route to host"))
        self.assertIsInstance(res["exc"], up.Unreachable)
        self.assertEqual(res["acquire_waits"], [0])
        self.assertFalse(res["marker_exists"])
        self.assertIsNone(res["notice"])

    def test_no_network_on_v2_only_kernel_marks_pending_without_notice(self):
        """On a v2-only kernel v2's own gate may run the speakers from the
        installer's bundle: no notice that could be wrong."""
        from aurora_speaker_upgrade import upgrade as up
        res = self.run_upgrade(at_boot=True, prov_rc=0, acquire_exc=up.Unreachable("dns"), mode="v2-only")
        self.assertTrue(res["marker_exists"])
        self.assertIsNone(res["notice"])

    def test_boot_allow_aids_switches_at_boot_without_playback_rows(self):
        from aurora_speaker_upgrade import upgrade as up
        for mode in ("dual", "v2-only"):
            with self.subTest(mode=mode):
                res = self.run_upgrade(
                    at_boot=True, prov_rc=0, rows=False, boot_allow=("AID14", "AID28"),
                    mode=mode, existing_notice=True, acoustic=14,
                )
                self.assertEqual(res["rc"], up.EXIT_OK)
                self.assertEqual(res["prov_calls"], 1)
                self.assertTrue(res["switched"])
                self.assertFalse(res["marker_exists"])
                self.assertIsNone(res["notice"])
                self.assertIsNone(res["desktop_notice"])

    def test_unlisted_model_stays_muted_at_boot_with_one_command_notice_and_manual_run_switches(self):
        from aurora_speaker_upgrade import upgrade as up
        for mode, aid in (("dual", 29), ("v2-only", 36)):
            with self.subTest(mode=mode, aid=aid):
                res = self.run_upgrade(
                    at_boot=True, prov_rc=0, rows=False, boot_allow=("AID14", "AID28"),
                    mode=mode, v2_owns=False, acoustic=aid,
                )
                self.assertEqual(res["rc"], up.EXIT_OK)
                self.assertEqual(res["prov_calls"], 0)
                self.assertFalse(res["switched"])
                self.assertFalse(res["refused_exists"])
                self.assertFalse(res["marker_exists"])
                self.assertIn(f"AID{aid}", res["notice"])
                self.assertIn("nobody has run", res["notice"])
                self.assertIn("sudo aurora-speaker-upgrade", res["notice"])
                self.assertIsNotNone(res["desktop_notice"])
                self.assertIn(f"AID{aid}", res["desktop_notice"])
                self.assertIn("nobody has run", res["desktop_notice"])
                self.assertIn("silent safety check", res["desktop_notice"])
                self.assertIn("sudo aurora-speaker-upgrade", res["desktop_notice"])
                self.assertNotIn("\n", res["desktop_notice"].strip())
        res_active = self.run_upgrade(
            at_boot=True, prov_rc=0, rows=False, boot_allow=("AID14",),
            mode="v2-only", v2_owns=True, acoustic=36,
        )
        self.assertEqual(res_active["rc"], up.EXIT_OK)
        self.assertEqual(res_active["prov_calls"], 0)
        self.assertIsNone(res_active["notice"])
        self.assertIsNone(res_active["desktop_notice"])
        res_manual = self.run_upgrade(
            at_boot=False, prov_rc=0, rows=False, boot_allow=("AID14",),
            existing_notice=True, acoustic=29,
        )
        self.assertEqual(res_manual["rc"], up.EXIT_OK)
        self.assertEqual(res_manual["prov_calls"], 1)
        self.assertTrue(res_manual["switched"])
        self.assertIsNone(res_manual["notice"])
        self.assertIsNone(res_manual["desktop_notice"])

    def test_lsid_without_playback_rows_stays_muted_with_desktop_notice(self):
        from aurora_speaker_upgrade import upgrade as up
        lsid_err = (
            "speakerguardd-provision: FAILED on k116s (7.4.0); speakerguardd will not start and the "
            "speakers stay at the kernel's floor:\n"
            "speakerguardd-provision:   - lsid on AID50: no protected playback row (loud step, thermal ramp) "
            "is on record for this speaker yet, so it stays muted\n"
        )
        # Even if allowlisted at boot or invoked manually, LSID without playback_rows is refused.
        res = self.run_upgrade(at_boot=True, prov_rc=1, prov_stderr=lsid_err, rows=False, boot_allow=("AID50",), acoustic=50)
        self.assertIsInstance(res["exc"], up.Refused)
        self.assertIn("AID50", str(res["exc"]))
        self.assertFalse(res["switched"])
        self.assertTrue(res["refused_exists"])
        self.assertIsNotNone(res["desktop_notice"])
        self.assertIn("AID50", res["desktop_notice"])
        self.assertIn("recorded playback test", res["desktop_notice"])
        self.assertEqual(res["desktop_notice"].strip().count("."), 1)

        def seed_refused(_up, store, _ident, _a):
            store.ensure()
            with open(os.path.join(store.root, "refused.json"), "w") as f:
                json.dump({"key": "k1", "reason": str(res["exc"]).splitlines()[0], "when": "2026-12-30"}, f)

        res2 = self.run_upgrade(at_boot=True, prov_rc=0, rows=False, boot_allow=("AID50",), acoustic=50, store_setup=seed_refused)
        self.assertEqual(res2["rc"], up.EXIT_OK)
        self.assertEqual(res2["prov_calls"], 0)
        self.assertEqual(res2["desktop_notice"], res["desktop_notice"])

        res_manual = self.run_upgrade(at_boot=False, prov_rc=1, prov_stderr=lsid_err, rows=False, acoustic=50)
        self.assertIsInstance(res_manual["exc"], up.Refused)
        self.assertFalse(res_manual["switched"])

    def test_parity_refusal_writes_one_sentence_desktop_notice(self):
        from aurora_speaker_upgrade import upgrade as up
        parity_err = up.Refused(
            "the speaker self-check refused this Mac (tuning: macos-parity: macOS parity gate refused this tuning: "
            "1 cell(s) quieter than macOS by more than 1.0 dB): nothing switched"
        )
        res = self.run_upgrade(at_boot=True, prov_rc=0, selfcheck_err=parity_err, rows=False, boot_allow=("AID26",), acoustic=26)
        self.assertIsInstance(res["exc"], up.Refused)
        self.assertFalse(res["switched"])
        self.assertTrue(res["refused_exists"])
        self.assertEqual(
            res["desktop_notice"].strip(),
            "Built-in speakers stay muted because this Mac's speaker tuning did not pass the macOS safety parity check.",
        )

    def test_no_speaker_card_dt_writes_one_sentence_desktop_notice(self):
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up
        dt_err = up.Retry("the device tree describes no speaker card (no enabled apple,macaudio node with a Speaker link)")
        with mock.patch.object(up.unit, "dt_speaker_card", return_value=False):
            res = self.run_upgrade(at_boot=True, prov_rc=0, wait_exc=dt_err, rows=False, mode="none", acoustic=5)
        self.assertIsInstance(res["exc"], up.Retry)
        self.assertEqual(
            res["desktop_notice"].strip(),
            "Built-in speakers are not supported on this Mac in this kernel version yet.",
        )

        card_err = up.Retry("no speaker card yet (waited 120 s)")
        with mock.patch.object(up.unit, "dt_speaker_card", return_value=True):
            res2 = self.run_upgrade(at_boot=True, prov_rc=0, wait_exc=card_err, rows=False, mode="none", acoustic=5)
        self.assertIsInstance(res2["exc"], up.Retry)
        self.assertEqual(
            res2["desktop_notice"].strip(),
            "Built-in speakers could not be enabled because this kernel did not expose a speaker sound card.",
        )

    def test_v2_only_refusal_writes_desktop_notice_unless_v2_active(self):
        from aurora_speaker_upgrade import upgrade as up
        res = self.run_upgrade(at_boot=True, prov_rc=1, prov_stderr="speakerguardd-provision:   - compile failed\n",
                               mode="v2-only", v2_owns=False)
        self.assertIsInstance(res["exc"], up.Refused)
        self.assertIsNotNone(res["desktop_notice"])
        self.assertIsNotNone(res["notice"])
        res_active = self.run_upgrade(at_boot=True, prov_rc=1, prov_stderr="speakerguardd-provision:   - compile failed\n",
                                      mode="v2-only", v2_owns=True)
        self.assertIsInstance(res_active["exc"], up.Refused)
        self.assertIsNone(res_active["desktop_notice"])
        self.assertIsNone(res_active["notice"])

    def test_v2_only_floor_notice_waits_for_v2_and_closes_races(self):
        import contextlib
        import subprocess
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        # 1. v2_activating() job-type classification (incl. reload-or-start).
        cases = [
            ("activating", "ActiveState=activating\nJob=101\n", "", True),
            ("reloading", "ActiveState=reloading\nJob=\n", "", True),
            ("queued-start", "ActiveState=inactive\nJob=202\n", "202 speakerguardd-v2.service start waiting\n", True),
            ("queued-restart", "ActiveState=inactive\nJob=203\n", "203 speakerguardd-v2.service restart waiting\n", True),
            ("queued-reload-or-start", "ActiveState=inactive\nJob=205\n", "205 speakerguardd-v2.service reload-or-start waiting\n", True),
            ("queued-stop", "ActiveState=inactive\nJob=204\n", "204 speakerguardd-v2.service stop waiting\n", False),
            ("inactive-no-job", "ActiveState=inactive\nJob=\n", "", False),
            ("failed-no-job", "ActiveState=failed\nJob=\n", "", False),
        ]
        for label, show_out, jobs_out, activating in cases:
            with self.subTest(activating_case=label):
                def fake_sc(*args):
                    if args[:2] == ("is-active", "-q"):
                        return subprocess.CompletedProcess(args, 3, "", "")
                    if args[:1] == ("show",):
                        return subprocess.CompletedProcess(args, 0, show_out, "")
                    if args[:1] == ("list-jobs",):
                        return subprocess.CompletedProcess(args, 0, jobs_out, "")
                    return subprocess.CompletedProcess(args, 1, "", "")

                with mock.patch.object(up, "v2_unit", return_value="speakerguardd-v2.service"), \
                        mock.patch.object(up, "systemctl", side_effect=fake_sc):
                    self.assertFalse(up.v2_owns_speakers("v2-only", None))
                    self.assertEqual(up.v2_activating("speakerguardd-v2.service"), activating)

        # 2. floor_notice() waits while v2 is queued/activating:
        #    - queued -> refused/inactive => notice MUST be written
        #    - queued -> active => NO notice written
        #    - queued -> timeout limit reached => notice MUST be written
        for label, transitions, want_notice in (
            ("queued-then-refused", [("queued", 3), ("activating", 2), ("inactive", 1)], True),
            ("queued-then-active", [("queued", 3), ("activating", 2), ("active", 1)], False),
            ("queued-reload-or-start-then-active", [("reload-or-start", 2), ("active", 1)], False),
            ("queued-timeout-limit", [("queued", 20)], True),
        ):
            with self.subTest(wait_case=label), tempfile.TemporaryDirectory() as d:
                motd = os.path.join(d, "motd")
                desktop = os.path.join(d, "desktop")
                plock = os.path.join(d, "prepare.lock")
                now = [0.0]
                seq = [st for st, n in transitions for _ in range(n)]

                def cur_state():
                    idx = min(int(now[0]), len(seq) - 1)
                    return seq[idx]

                def fake_sc(*args):
                    st = cur_state()
                    if args[:2] == ("is-active", "-q"):
                        return subprocess.CompletedProcess(args, 0 if st == "active" else 3, "", "")
                    if args[:1] == ("show",):
                        if st == "active":
                            return subprocess.CompletedProcess(args, 0, "ActiveState=active\nJob=\n", "")
                        if st == "activating":
                            return subprocess.CompletedProcess(args, 0, "ActiveState=activating\nJob=101\n", "")
                        if st in ("queued", "reload-or-start"):
                            return subprocess.CompletedProcess(args, 0, "ActiveState=inactive\nJob=202\n", "")
                        return subprocess.CompletedProcess(args, 0, "ActiveState=inactive\nJob=\n", "")
                    if args[:1] == ("list-jobs",):
                        if st == "queued":
                            return subprocess.CompletedProcess(args, 0, "202 speakerguardd-v2.service start waiting\n", "")
                        if st == "reload-or-start":
                            return subprocess.CompletedProcess(args, 0, "202 speakerguardd-v2.service reload-or-start waiting\n", "")
                        return subprocess.CompletedProcess(args, 0, "", "")
                    return subprocess.CompletedProcess(args, 1, "", "")

                a = types.SimpleNamespace(at_boot=True, notice=motd, desktop_notice=desktop, prepare_lock=plock)
                with mock.patch.object(up, "v2_unit", return_value="speakerguardd-v2.service"), \
                        mock.patch.object(up, "systemctl", side_effect=fake_sc):
                    up.floor_notice(
                        a, "v2-only", "why", "next", desktop="One plain sentence.", always=True,
                        wait_s=10.0, poll_s=1.0, sleep=lambda s: now.__setitem__(0, now[0] + s), clock=lambda: now[0],
                    )
                self.assertEqual(os.path.exists(motd), want_notice)
                self.assertEqual(os.path.exists(desktop), want_notice)

        # 3. Race (check-false, activate, write): v2 becomes active while floor_notice
        #    acquires _notice_lock after its pre-lock check returned False => no stale notice.
        with tempfile.TemporaryDirectory() as d:
            motd = os.path.join(d, "motd")
            desktop = os.path.join(d, "desktop")
            plock = os.path.join(d, "prepare.lock")
            active = [False]
            a = types.SimpleNamespace(at_boot=True, notice=motd, desktop_notice=desktop, prepare_lock=plock)

            @contextlib.contextmanager
            def racing_lock(_a):
                # Simulates speakerguardd-provision activate + v2 start landing between check and lock.
                active[0] = True
                yield

            with mock.patch.object(up, "v2_owns_speakers", side_effect=lambda *_, **__: active[0]), \
                    mock.patch.object(up, "v2_activating", return_value=False), \
                    mock.patch.object(up, "_notice_lock", side_effect=racing_lock):
                up.floor_notice(a, "v2-only", "why", "next", desktop="One plain sentence.", always=True)
            self.assertFalse(os.path.exists(motd))
            self.assertFalse(os.path.exists(desktop))

    def test_provision_passes_allow_unlisted_only_on_manual_run(self):
        import subprocess
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        seen = []

        def fake_run(argv, **kw):
            if argv[1:] == ["--help"]:
                return subprocess.CompletedProcess(argv, 0, "usage: --allow-unlisted\n", "")
            seen.append(argv)
            return subprocess.CompletedProcess(argv, 0, "", "")

        with mock.patch.object(up, "tool", return_value="/usr/libexec/speakerguardd/speakerguardd-provision"), \
                mock.patch.object(up, "run", side_effect=fake_run), \
                mock.patch.object(up, "run_v2", side_effect=fake_run):
            up.provision(None, types.SimpleNamespace(at_boot=True, force=False))
            up.provision(None, types.SimpleNamespace(at_boot=False, force=False))
        self.assertNotIn("--allow-unlisted", seen[0])
        self.assertIn("--allow-unlisted", seen[1])

    def test_desktop_reason_all_cases_are_one_plain_sentence(self):
        from aurora_speaker_upgrade import upgrade as up
        samples = [
            "speakerguardd v2 refused this Mac: lsid on AID50: no protected playback row (loud step, thermal ramp)",
            "the speaker self-check refused this Mac (tuning: macos-parity: refused)",
            "speakerguardd v2 refused this Mac: protection types not at parity: foo",
            "speakerguardd v2 refused this Mac: j999 is denied by board policy",
            up.AMP_FAULT,
            "this kernel has no v2 speaker interface, so no switch is possible",
            "lzfse",
            "the Linux device tree and the ADT name different units",
            "speakerguardd v2 could not compile this Mac's tuning (exit 1)",
            "the speaker self-check refused this Mac (exit 1)",
            "speakerguardd v2 is not installed",
            "unexpected failure detail",
            "",
        ]
        for s in samples:
            with self.subTest(s=s):
                msg = up.desktop_reason(s)
                self.assertTrue(msg.startswith("Built-in speakers stay muted because "), msg)
                self.assertTrue(msg.endswith("."), msg)
                self.assertNotIn("\n", msg)
                self.assertEqual(msg.count("."), 1, msg)
        dec = up.desktop_reason("gain drift exceeded 0.25 dB. Extra detail")
        self.assertEqual(
            dec,
            "Built-in speakers stay muted because speaker protection refused this Mac: gain drift exceeded 0.25 dB.",
        )

    def test_switch_clears_notice(self):
        from aurora_speaker_upgrade import upgrade as up
        res = self.run_upgrade(at_boot=True, prov_rc=0, existing_marker=True, existing_notice=True)
        self.assertEqual(res["rc"], up.EXIT_OK)
        self.assertTrue(res["switched"])
        self.assertFalse(res["marker_exists"])
        self.assertIsNone(res["notice"])

    def test_boot_refusal_says_why(self):
        from aurora_speaker_upgrade import upgrade as up
        res = self.run_upgrade(at_boot=True, prov_rc=1, prov_stderr="the tuning does not compile")
        self.assertIsInstance(res["exc"], up.Refused)
        self.assertTrue(res["refused_exists"])
        self.assertIn("refused", res["notice"])

    def test_by_hand_no_seat_user_retries_without_marking_pending(self):
        from aurora_speaker_upgrade import upgrade as up
        res = self.run_upgrade(at_boot=False, prov_rc=up.EXIT_NO_SEAT, prov_stderr="no seat user: 0 regular users")
        self.assertIsInstance(res["exc"], up.NoSeatUser)
        self.assertFalse(res["refused_exists"])
        self.assertFalse(res["marker_exists"])

    def test_retry_after_login_switches_and_clears_marker(self):
        from aurora_speaker_upgrade import upgrade as up
        res = self.run_upgrade(at_boot=True, prov_rc=0, existing_marker=True)
        self.assertIsNone(res["exc"])
        self.assertEqual(res["rc"], up.EXIT_OK)
        self.assertTrue(res["interface_exists"])
        self.assertTrue(res["switched"])
        self.assertFalse(res["marker_exists"])
        self.assertFalse(res["refused_exists"])

    def test_retry_refusal_keeps_floor_records_refused_and_clears_marker(self):
        from aurora_speaker_upgrade import upgrade as up
        res = self.run_upgrade(
            at_boot=True, prov_rc=0,
            selfcheck_err=up.Refused("self-check refused"),
            existing_marker=True,
        )
        self.assertIsInstance(res["exc"], up.Refused)
        self.assertEqual(res["back_calls"], 1)
        self.assertFalse(res["interface_exists"])
        self.assertFalse(res["switched"])
        self.assertTrue(res["refused_exists"])
        self.assertFalse(res["marker_exists"])

    def test_login_race_between_provision_and_marker_reconciles_and_switches(self):
        """A first login arriving after provision() returned EXIT_NO_SEAT and
        before mark_seat_pending() published the marker is observed by the
        post-marker seat0 reconciliation and completes the switch immediately."""
        from aurora_speaker_upgrade import upgrade as up
        res = self.run_upgrade(
            at_boot=True, prov_rc=up.EXIT_NO_SEAT,
            prov_sequence=[(up.EXIT_NO_SEAT, "no seat user: 0 regular users (none)"), (0, "")],
            seat_after_mark="alice",
        )
        self.assertIsNone(res["exc"])
        self.assertEqual(res["rc"], up.EXIT_OK)
        self.assertEqual(res["prov_calls"], 2)
        self.assertEqual(res["back_calls"], 1)
        self.assertEqual(
            res["events"],
            ["provision:1", "back_to_floor", "mark_seat_pending", "seat0_user:marker=True",
             "seat0_user:marker=True", "switching:alice", "provision:2", "selfcheck"],
        )
        self.assertTrue(res["interface_exists"])
        self.assertTrue(res["switched"])
        self.assertFalse(res["marker_exists"])
        self.assertFalse(res["refused_exists"])

    def test_login_race_reconcile_refusal_clears_marker_and_records_refused(self):
        from aurora_speaker_upgrade import upgrade as up
        res = self.run_upgrade(
            at_boot=True, prov_rc=up.EXIT_NO_SEAT,
            prov_sequence=[(up.EXIT_NO_SEAT, "no seat user: 0 regular users (none)"), (0, "")],
            selfcheck_err=up.Refused("self-check refused"),
            seat_after_mark="alice",
        )
        self.assertIsInstance(res["exc"], up.Refused)
        self.assertEqual(res["prov_calls"], 2)
        self.assertEqual(res["back_calls"], 2)
        self.assertFalse(res["interface_exists"])
        self.assertFalse(res["switched"])
        self.assertTrue(res["refused_exists"])
        self.assertFalse(res["marker_exists"])

    def test_login_race_reconcile_still_no_seat_is_bounded_and_keeps_marker(self):
        from aurora_speaker_upgrade import upgrade as up
        res = self.run_upgrade(
            at_boot=True, prov_rc=up.EXIT_NO_SEAT,
            prov_sequence=[(up.EXIT_NO_SEAT, "no seat user: 0 regular users (none)")] * 2,
            seat_after_mark="alice",
        )
        self.assertIsInstance(res["exc"], up.NoSeatUser)
        self.assertEqual(res["prov_calls"], 2)
        self.assertEqual(res["back_calls"], 2)
        self.assertFalse(res["refused_exists"])
        self.assertFalse(res["interface_exists"])
        self.assertFalse(res["switched"])
        self.assertTrue(res["marker_exists"])


class V2Umask(unittest.TestCase):
    def test_v2_programs_run_with_the_units_umask(self):
        """B4: v2's provisioning and self-check run as their units would
        (umask 022), not with this tool's 077."""
        import subprocess, tempfile
        from aurora_speaker_upgrade import upgrade as up
        old = os.umask(0o077)
        try:
            with tempfile.TemporaryDirectory() as d:
                r = up.run_v2(["sh", "-c", "umask"])
                self.assertEqual(r.stdout.strip(), "0022")
                self.assertEqual(up.run(["sh", "-c", "umask"]).stdout.strip(), "0077")
        finally:
            os.umask(old)


class BundleReplacement(unittest.TestCase):
    def test_failed_publish_restores_previous_bundle(self):
        self.check_rollback(interrupted=False)

    def test_retry_keeps_the_only_bundle_after_an_interrupted_swap(self):
        self.check_rollback(interrupted=True)

    def check_rollback(self, interrupted):
        import errno
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        with tempfile.TemporaryDirectory() as root:
            store = up.Store(root)
            store.put_bundle({"manifest.json": b'{"version": 1}'})
            if interrupted:
                os.rename(store.bundle, store.bundle + ".old")
            rename = os.rename

            def fail_publish(src, dst):
                if src == store.bundle + ".new" and dst == store.bundle:
                    raise OSError(errno.ENOSPC, "no space left")
                rename(src, dst)

            with mock.patch.object(os, "rename", fail_publish):
                with self.assertRaises(OSError) as failed:
                    store.put_bundle({"manifest.json": b'{"version": 2}'})
            self.assertEqual(failed.exception.errno, errno.ENOSPC)
            manifest = os.path.join(store.bundle, "manifest.json")
            with open(manifest) as f:
                self.assertEqual(json.load(f), {"version": 1})
            store.put_bundle({"manifest.json": b'{"version": 2}'})
            with open(manifest) as f:
                self.assertEqual(json.load(f), {"version": 2})


class StorePermissions(unittest.TestCase):
    """The store holds this Mac's extracted Apple tuning: root only (0700
    directories, 0600 files) after a run, whatever umask v2's own programs
    get (B4 gave them 022)."""

    def test_store_is_root_only_after_a_run(self):
        import stat, tempfile
        from aurora_speaker_upgrade import upgrade as up
        old = os.umask(0o077)  # what main() sets
        try:
            with tempfile.TemporaryDirectory() as d:
                st = up.Store(os.path.join(d, "store"))
                st.ensure()
                st.put_bundle({"manifest.json": b"{}", "tuning/AID13/a.aupreset": b"x" * 16})
                up.write_file(st.interface, "v2\n", 0o600)
                st.save({"switched": True})
                up.run_v2(["true"])  # v2 subprocesses get 022, the store does not change
                for root, dirs, files in os.walk(st.root):
                    self.assertEqual(stat.S_IMODE(os.stat(root).st_mode), 0o700, root)
                    for f in files:
                        self.assertEqual(stat.S_IMODE(os.stat(os.path.join(root, f)).st_mode), 0o600, f)
        finally:
            os.umask(old)


class ConfigDirPermissions(unittest.TestCase):
    def test_a_config_dir_made_by_the_switch_is_world_readable(self):
        """J815: the switch wrote /etc/speakerguardd/provision.conf before v2
        had made /etc/speakerguardd; under this tool's umask 077 the directory
        came out 0700 and the seat user's session could not read v2's
        speakerguardd.conf (no speaker graph, no sound)."""
        import stat, tempfile
        from aurora_speaker_upgrade import upgrade as up
        old = os.umask(0o077)  # what main() sets
        try:
            with tempfile.TemporaryDirectory() as d:
                conf = os.path.join(d, "etc", "speakerguardd", "provision.conf")
                up.write_file(conf, "X=1\n")
                for sub in ("etc", os.path.join("etc", "speakerguardd")):
                    self.assertEqual(stat.S_IMODE(os.stat(os.path.join(d, sub)).st_mode), 0o755, sub)
                self.assertEqual(stat.S_IMODE(os.stat(conf).st_mode), 0o644)
                self.assertEqual(stat.S_IMODE(os.stat(d).st_mode), 0o700)  # an existing parent is left alone
        finally:
            os.umask(old)


class NoOlderDaemon(unittest.TestCase):
    """speakerguardd v2 is the only speaker protection: when a switch does
    not go through, nothing starts an older daemon (speakersafetyd,
    speakerguardd 0.1) and the volume lock is never written back."""

    def floor(self, mode, at_boot):
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up
        order = []
        store = types.SimpleNamespace(interface="/nonexistent/sgb6-interface", save=lambda st: None)
        with mock.patch.object(up, "systemctl", lambda *a: order.append(("systemctl",) + a) or types.SimpleNamespace(returncode=0)), \
                mock.patch.object(up, "interface_set", lambda c, v: order.append(("interface", v))), \
                mock.patch.object(up, "graph_deactivate", lambda: order.append(("graph_deactivate",))), \
                mock.patch.object(up, "session_stop", lambda: order.append(("session_stop",))), \
                mock.patch.object(up, "session_start", lambda: order.append(("session_start",))), \
                mock.patch.object(up, "starts_at_boot", lambda u: at_boot), \
                mock.patch.object(up, "v2_unit", return_value="speakerguardd-v2.service"), \
                mock.patch.object(up, "PROVISION_CONF", "/nonexistent/sgb6-provision.conf"):
            up.back_to_floor(store, {}, mode, "AppleJ316")
        return order

    def test_dual_kernel(self):
        order = self.floor("dual", True)
        self.assertEqual(order, [("session_stop",), ("systemctl", "stop", "speakerguardd-v2.service"),
                                 ("graph_deactivate",), ("session_start",)])

    def test_v2_only_kernel(self):
        # v2 as it ran before (the installer's bundle), never anything else
        self.assertEqual(self.floor("v2-only", True), [("systemctl", "restart", "speakerguardd-v2.service")])
        self.assertEqual(self.floor("v2-only", False), [])

    def test_no_code_path_starts_an_older_daemon(self):
        from aurora_speaker_upgrade import upgrade as up
        for gone in ("legacy_start", "legacy_wanted", "back_to_legacy", "cmd_revert", "pcm_settle"):
            self.assertFalse(hasattr(up, gone), gone)
        with open(up.__file__) as f:
            src = f.read()
        self.assertNotIn("interface_set(card, IF_UNLOCK)", src)
        self.assertNotRegex(src, r'systemctl\("(start|enable|unmask)"[^)]*(speakersafetyd|older)')

    def test_older_stop_only_stops(self):
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up
        calls = []
        with mock.patch.object(up, "systemctl", lambda *a: calls.append(a) or types.SimpleNamespace(returncode=0)), \
                mock.patch.object(up, "v2_unit", return_value="speakerguardd-v2.service"):
            up.older_stop()
        self.assertEqual(calls, [("stop", "speakersafetyd.service"), ("stop", "speakerguardd.service"),
                                 ("stop", "speakerguardd-k114.service")])

    def test_older_stop_keeps_the_v2_unit(self):
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up
        with mock.patch.object(up, "v2_unit", return_value="speakerguardd.service"):
            self.assertEqual(up.older_units(), ["speakersafetyd.service", "speakerguardd-k114.service"])


class CheckKeepsTheInterface(unittest.TestCase):
    """--check is a dry run: on a Mac whose speakers v2 already owns it never
    lends them to the switch test (that left the kernel on the volume lock,
    lease 0 and the speakers at the floor until a reboot). Otherwise the
    switch test gives v2's lease back where it found it, and never writes
    the volume lock: from there the kernel returns by itself."""

    def amixer(self, value):
        import types
        out = ("numid=9,iface=MIXER,name='Speaker Protection Interface'\n"
               "  ; type=ENUMERATED,access=rw------,values=1,items=2\n"
               "  ; Item #0 'Speaker Volume Unlock'\n  ; Item #1 'Speaker Protection'\n"
               f"  : values={value}\n")
        return types.SimpleNamespace(returncode=0, stdout=out, stderr="")

    def test_interface_get(self):
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up
        for v, want in (("1", up.IF_V2), ("0", up.IF_UNLOCK)):
            with mock.patch.object(up, "run", lambda argv, **kw: self.amixer(v)):
                self.assertEqual(up.interface_get("AppleJ616"), want)

    def test_switch_test_hands_back_only_the_lease(self):
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up
        sets, ctl = [], []
        for found, want in ((up.IF_V2, [up.IF_V2]), (up.IF_UNLOCK, []), (None, [])):
            sets.clear()
            ctl.clear()
            with mock.patch.object(up, "interface_get", return_value=found), \
                    mock.patch.object(up, "interface_set", lambda c, v: sets.append(v)), \
                    mock.patch.object(up, "older_units", return_value=["speakersafetyd.service"]), \
                    mock.patch.object(up, "systemctl", lambda *a: ctl.append(a) or types.SimpleNamespace(returncode=0)), \
                    mock.patch.object(up, "session_stop", lambda: None), \
                    mock.patch.object(up, "session_start", lambda: None), \
                    mock.patch.object(up, "v2_tuning_args", return_value=[]), \
                    mock.patch.object(up, "run", lambda argv, **kw: types.SimpleNamespace(returncode=2, stdout="", stderr="pcm1p stayed in use for 15 s")):
                res, _ = up.check_hardware("/x/selfcheck", "AppleJ616", "/p", "/s", "/c")
            self.assertEqual(res, "cannot-run")
            self.assertEqual(sets, want, found)
            # an older daemon that still ran is stopped, and stays stopped
            self.assertEqual(ctl, [("stop", "speakersafetyd.service")])

    def test_check_does_not_take_the_speakers_from_v2(self):
        import types, tempfile
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up
        ident = types.SimpleNamespace(board="j616s", acoustic=35, matches_dt=lambda: True)
        called = []
        with tempfile.TemporaryDirectory() as d:
            a = types.SimpleNamespace(adt=None, json=None, scratch=d)
            def run(argv, **kw):
                if argv[1:2] == ["--help"]:
                    return types.SimpleNamespace(returncode=0, stdout="run --switch-interface verify --conf", stderr="")
                if argv[1:2] == ["run"]:
                    os.makedirs(os.path.join(argv[-1], up.PARAMS.lstrip("/")).rsplit("/", 1)[0], exist_ok=True)
                    open(os.path.join(argv[-1], up.PARAMS.lstrip("/")), "wb").write(b"blob")
                return types.SimpleNamespace(returncode=0, stdout="", stderr="")
            with mock.patch.object(up.collect, "Identity", return_value=ident), \
                    mock.patch.object(up, "interface_mode", return_value=("dual", "AppleJ616")), \
                    mock.patch.object(up, "card_identity", return_value="AppleJ616"), \
                    mock.patch.object(up, "acquire", return_value=({}, {"route": 0, "source": "test"})), \
                    mock.patch.object(up, "digest", return_value="d"), \
                    mock.patch.object(up.collect, "write_bundle", lambda b, p: os.makedirs(p, exist_ok=True)), \
                    mock.patch.object(up, "tool", lambda n: "/x/" + n), \
                    mock.patch.object(up, "run", run), \
                    mock.patch.object(up, "interface_get", return_value=up.IF_V2), \
                    mock.patch.object(up, "systemctl", lambda *x: types.SimpleNamespace(returncode=0, stdout="", stderr="")), \
                    mock.patch.object(up, "check_hardware", lambda *x: called.append(x) or ("pass", "")), \
                    mock.patch.object(up, "say", lambda m: None):
                rc = up.cmd_check(a)
        self.assertEqual(rc, up.EXIT_RETRY)
        self.assertEqual(called, [])


class CheckCompilesAgainstTheLiveCards(unittest.TestCase):
    """--check compiles in a private root, and speakerguardd-provision reads
    /proc/asound and /dev/snd under --root too. Without the live cards there
    it found no PCM info and no microphones, and every check was refused at
    compile."""

    def test_provision_root_sees_the_live_cards(self):
        import types, tempfile
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up
        ident = types.SimpleNamespace(board="j704", acoustic=39, matches_dt=lambda: True)
        seen = {}
        with tempfile.TemporaryDirectory() as d:
            a = types.SimpleNamespace(adt=None, json=None, scratch=d)
            def run(argv, **kw):
                if argv[1:2] == ["run"]:
                    root = argv[argv.index("--root") + 1]
                    for path in ("/proc/asound", "/dev/snd"):
                        link = os.path.join(root, path.lstrip("/"))
                        seen[path] = os.readlink(link) if os.path.islink(link) else None
                return types.SimpleNamespace(returncode=1, stdout="", stderr="stop after compile")
            with mock.patch.object(up.collect, "Identity", return_value=ident), \
                    mock.patch.object(up, "interface_mode", return_value=("dual", "AppleJ704")), \
                    mock.patch.object(up, "acquire", return_value=({}, {"route": 0, "source": "test"})), \
                    mock.patch.object(up, "digest", return_value="d"), \
                    mock.patch.object(up.collect, "write_bundle", lambda b, p: os.makedirs(p, exist_ok=True)), \
                    mock.patch.object(up, "tool", lambda n: "/x/" + n), \
                    mock.patch.object(up, "run", run), \
                    mock.patch.object(up, "say", lambda m: None):
                up.cmd_check(a)
        self.assertEqual(seen, {"/proc/asound": "/proc/asound", "/dev/snd": "/dev/snd"})


class RunRechecksTheLiveState(unittest.TestCase):
    """'run' on a Mac switched on record says "nothing to do" only while v2
    really holds the speakers in this boot (or at boot, where v2's own unit
    starts it); otherwise it switches again instead of leaving the speakers
    at the floor."""

    def setUp(self):
        import types
        from aurora_speaker_upgrade import upgrade as up
        self.up, self.types = up, types

    def run_with(self, at_boot, owns):
        import json, contextlib, io
        from unittest import mock
        up, types = self.up, self.types
        manifest = {"unit_id": "U1", "aid": "AID9", "macos_build": "25C56"}
        store = types.SimpleNamespace(state=lambda: {"switched": True, "route": 0}, interface="/x/interface",
                                      read_bundle=lambda: {up.audio_tuning.MANIFEST: json.dumps(manifest)})
        acquired = []
        with mock.patch.object(up, "Store", return_value=store), \
                mock.patch.object(up.collect, "Identity", return_value=types.SimpleNamespace(unit="U1", matches_dt=lambda: True)), \
                mock.patch.object(up, "interface_mode", return_value=("dual", "AppleJ316")), \
                mock.patch.object(up, "card_identity", return_value="AppleJ316"), \
                mock.patch.object(up, "read_text", return_value="v2\n"), \
                mock.patch.object(up, "v2_owns_speakers", return_value=owns), \
                mock.patch.object(up, "acquire", side_effect=lambda *x: acquired.append(1) or (_ for _ in ()).throw(up.Retry("stop here"))):
            a = types.SimpleNamespace(store="/x", adt=None, at_boot=at_boot)
            with contextlib.redirect_stderr(io.StringIO()):
                try:
                    rc = up._cmd_run(a)
                except up.Retry:
                    rc = "switching"
        return rc, acquired

    def test_nothing_to_do_while_v2_holds_them(self):
        self.assertEqual(self.run_with(False, True), (self.up.EXIT_OK, []))

    def test_switches_again_when_v2_does_not_hold_them(self):
        self.assertEqual(self.run_with(False, False), ("switching", [1]))

    def test_at_boot_trusts_the_record(self):
        self.assertEqual(self.run_with(True, False), (self.up.EXIT_OK, []))



class BootMigrationNeedsPlaybackRows(unittest.TestCase):
    """The boot unit moves a speaker to v2 only when protected playback rows
    (loud step and thermal ramp) are on record for its AID; a silent
    self-check pass alone does not move it. By hand, `run` still switches."""

    def setUp(self):
        import tempfile, types
        from aurora_speaker_upgrade import upgrade as up
        self.up, self.types = up, types
        self.dir = tempfile.mkdtemp(prefix="sgup-rows-")

    def tearDown(self):
        import shutil
        shutil.rmtree(self.dir, ignore_errors=True)

    def gate_file(self, record, covers=("loud-step", "thermal-ramp")):
        p = os.path.join(self.dir, "gate.json")
        with open(p, "w") as f:
            f.write(record if isinstance(record, str) else
                    json.dumps({"playback_covers": list(covers), "playback_rows": record}))
        return p

    def row(self, covers, evidence="lab row"):
        return {"date": "2026-11-23", "board": "j000", "what": "w", "covers": covers, "evidence": evidence}

    def test_proof_needs_every_cover_and_evidence(self):
        up = self.up
        both = self.row(["loud-step", "thermal-ramp"])
        cases = [
            ({"AID7": [both]}, [both]),
            ({"AID7": [self.row(["loud-step"]), self.row(["thermal-ramp"])]}, 2),
            ({"AID7": [self.row(["loud-step"])]}, []),
            ({"AID7": [self.row(["loud-step", "thermal-ramp"], evidence="")]}, []),
            ({"AID8": [both]}, []),
            ({"AID7": [self.row(["loud-step", "thermal-ramp"], evidence=" ")]}, []),
            ({"AID7": [self.row(["loud-step", "thermal-ramp"], evidence={"x": 1})]}, []),
            ({"AID7": [self.row([{"a": 1}, "loud-step", "thermal-ramp"])]}, []),
            ({"AID7": "yes"}, []),
            (["AID7"], []),
            ("{not json", []),
        ]
        for record, want in cases:
            got = up.playback_proof(7, paths=(self.gate_file(record),))
            if isinstance(want, int):
                self.assertEqual(len(got), want, record)
            else:
                self.assertEqual(got, want, record)
        self.assertEqual(up.playback_proof(7, paths=(self.gate_file({"AID7": [both]}, covers=()),)), [])
        self.assertEqual(up.playback_proof(7, paths=(self.gate_file({"AID7": [both]}, covers=(["x"],)),)), [])
        self.assertEqual(up.playback_proof(7, paths=(os.path.join(self.dir, "missing.json"),)), [])

    def run_with(self, at_boot, proven, switched=False, bundle_unit=None, boot_allow=()):
        import contextlib, io
        from unittest import mock
        up, types = self.up, self.types
        bundle = {up.audio_tuning.MANIFEST: json.dumps({"unit_id": bundle_unit, "aid": "AID37"})} if bundle_unit else None
        store = types.SimpleNamespace(state=lambda: {"switched": switched}, interface="/x/interface",
                                      read_bundle=lambda: bundle)
        acquired = []
        ident = types.SimpleNamespace(unit="U1", acoustic=37, matches_dt=lambda: True)
        with mock.patch.object(up, "Store", return_value=store), \
                mock.patch.object(up.collect, "Identity", return_value=ident), \
                mock.patch.object(up, "interface_mode", return_value=("v2-only", "AppleJ713")), \
                mock.patch.object(up, "card_identity", return_value="AppleJ713"), \
                mock.patch.object(up, "playback_proof", return_value=[{"evidence": "x"}] if proven else []), \
                mock.patch.object(up, "boot_allow_aids", return_value=set(boot_allow)), \
                mock.patch.object(up, "v2_owns_speakers", return_value=False), \
                mock.patch.object(up, "acquire", side_effect=lambda *x: acquired.append(1) or (_ for _ in ()).throw(up.Retry("stop here"))):
            a = types.SimpleNamespace(
                store="/x", adt=None, at_boot=at_boot, force=False, ipsw=None,
                notice=os.path.join(self.dir, "motd"),
                desktop_notice=os.path.join(self.dir, "desktop"),
            )
            err = io.StringIO()
            with contextlib.redirect_stderr(err):
                try:
                    rc = up._cmd_run(a)
                except up.Retry:
                    rc = "switching"
        return rc, acquired, err.getvalue()

    def test_boot_skips_unlisted_speaker_without_playback_rows(self):
        rc, acquired, err = self.run_with(True, False)
        self.assertEqual((rc, acquired), (self.up.EXIT_OK, []))
        self.assertIn("AID37", err)
        self.assertIn("sudo aurora-speaker-upgrade", err)

    def test_boot_moves_a_boot_allow_aids_speaker(self):
        rc, acquired, _err = self.run_with(True, False, boot_allow=("AID37",))
        self.assertEqual((rc, acquired), ("switching", [1]))

    def test_a_switched_record_of_another_unit_still_skips_unlisted_speaker(self):
        # A root file system moved from a switched Mac onto another one.
        rc, acquired, _err = self.run_with(True, False, switched=True, bundle_unit="OTHER")
        self.assertEqual((rc, acquired), (self.up.EXIT_OK, []))
        rc2, acquired2, _err2 = self.run_with(True, False, switched=True, bundle_unit="OTHER", boot_allow=("AID37",))
        self.assertEqual((rc2, acquired2), ("switching", [1]))

    def test_boot_moves_a_proven_speaker(self):
        self.assertEqual(self.run_with(True, True)[:2], ("switching", [1]))

    def test_by_hand_is_not_limited(self):
        self.assertEqual(self.run_with(False, False)[:2], ("switching", [1]))

    def test_boot_allow_aids_validation(self):
        up = self.up
        p = os.path.join(self.dir, "allow.json")
        for data, want in (
            ({"boot_allow_aids": ["AID8", "AID14"]}, {"AID8", "AID14"}),
            ({"boot_allow_aids": []}, set()),
            ({}, set()),
            ({"boot_allow_aids": "AID8"}, set()),
            ({"boot_allow_aids": [8]}, set()),
        ):
            with open(p, "w") as f:
                json.dump(data, f)
            self.assertEqual(up.boot_allow_aids(paths=(p,)), want, data)
        with open(p, "w") as f:
            f.write("{bad json")
        self.assertEqual(up.boot_allow_aids(paths=(p,)), set())
        self.assertEqual(up.boot_allow_aids(paths=(os.path.join(self.dir, "missing.json"),)), set())

    def test_a_new_playback_row_retries_a_refusal(self):
        import types
        from unittest import mock
        up, g = self.up, os.path.join(self.dir, "gate.json")
        ident = types.SimpleNamespace(unit="u1")
        with mock.patch.object(up, "GATE", g):
            self.gate_file({})
            k1 = up.refusal_key(ident)
            self.gate_file({"AID37": [self.row(["loud-step", "thermal-ramp"])]})
            self.assertNotEqual(k1, up.refusal_key(ident))

    def test_an_update_of_any_judging_program_retries_a_refusal(self):
        import types
        from unittest import mock
        up, ident = self.up, types.SimpleNamespace(unit="u1")
        libexec, lv2, bin_, own = (os.path.join(self.dir, n) for n in ("libexec", "lv2", "bin", "own"))
        for d in (libexec, os.path.join(lv2, "sgv2.lv2"), bin_, os.path.join(own, "sub")):
            os.makedirs(d)
        files = [os.path.join(libexec, n) for n in ("speakerguardd-provision", "wiring.py", "gen.py", "speakerguardd")]
        files += [os.path.join(lv2, "sgv2.lv2", "libsgv2_lv2.so"), os.path.join(bin_, "aurora-speaker-tuning"),
                  os.path.join(own, "sub", "reader.py")]
        for f in files:
            with open(f, "w") as h:
                h.write("1")
            os.chmod(f, 0o755)
        with mock.patch.multiple(up, LIBEXEC=(libexec,), __file__=os.path.join(own, "upgrade.py")), \
                mock.patch.object(up, "LV2_DIRS", (lv2,), create=True), mock.patch.dict(os.environ, PATH=bin_):
            before = up.refusal_key(ident)
            for f in files:
                with open(f, "w") as h:
                    h.write("2")
                after = up.refusal_key(ident)
                with self.subTest(os.path.basename(f)):
                    self.assertNotEqual(before, after)
                    self.assertEqual(after, up.refusal_key(ident))
                before = after

    def test_reads_the_shipped_gate_data(self):
        # The source tree's gate.json (installed by speakerguardd-v2 as
        # /usr/share/speakerguardd/gate.json): AID44, AID12, AID21, AID37, AID42 and AID49 are proven, AID50 not.
        up = self.up
        paths = up.gate_paths()[1:]
        self.assertTrue(os.path.isfile(paths[0]), paths)
        self.assertTrue(up.playback_proof(44, paths=paths))
        self.assertTrue(up.playback_proof(12, paths=paths))
        self.assertTrue(up.playback_proof(21, paths=paths))
        self.assertTrue(up.playback_proof(37, paths=paths))
        self.assertTrue(up.playback_proof(42, paths=paths))
        self.assertTrue(up.playback_proof(49, paths=paths))
        self.assertEqual(up.playback_proof(50, paths=paths), [])
        # boot_allow_aids: AID14 (merged on main) + the 5 types already run on a real Mac;
        # the 12 unrun types (incl. AID15), AID50 (lsid) and AID26 (parity refused) stay off at boot.
        self.assertEqual(
            up.boot_allow_aids(paths=paths),
            {"AID8", "AID14", "AID20", "AID28", "AID38", "AID43"},
        )
        for aid in (8, 14, 20, 28, 38, 43):
            self.assertTrue(up.boot_allowed(aid, paths=paths), aid)
        for aid in (3, 10, 15, 18, 24, 25, 26, 27, 29, 30, 32, 33, 36, 50):
            self.assertFalse(up.boot_allowed(aid, paths=paths), aid)


class DeadAddress(unittest.TestCase):
    """J473, NixOS: IPv6 was up but dead; the first boot's fetch took longer
    than six minutes and said nothing."""

    def setUp(self):
        from aurora_speaker_upgrade import ipsw
        self.ipsw = ipsw
        ipsw._silent.clear()
        self.addCleanup(ipsw._silent.clear)

    def dial(self, dead, addresses=("2001:db8::1", "2001:db8::2", "192.0.2.1")):
        from unittest import mock
        import socket
        tries, made = [], []

        class Socket:
            def __init__(self, *_):
                self.closed, self.timeout = False, None
                made.append(self)

            def settimeout(self, t):
                self.timeout = t

            def connect(self, to):
                tries.append((to[0], self.timeout))
                if to[0] in dead:
                    raise TimeoutError("timed out")

            def close(self):
                self.closed = True
        found = [(socket.AF_INET6 if ":" in x else socket.AF_INET, socket.SOCK_STREAM, 6, "", (x, 443)) for x in addresses]
        said = []
        with mock.patch.object(self.ipsw.socket, "getaddrinfo", return_value=found), \
                mock.patch.object(self.ipsw.socket, "socket", Socket):
            try:
                s = self.ipsw.connect(("apple.example", 443), 60, tell=said.append)
            except OSError as e:
                s = e
        return s, tries, said, made

    def test_a_dead_family_costs_ten_seconds_once(self):
        dead = {"2001:db8::1", "2001:db8::2", "2001:db8::3"}
        s, tries, said, made = self.dial(dead)
        self.assertEqual(tries, [("2001:db8::1", 10), ("192.0.2.1", 10)])
        self.assertEqual(s.timeout, 60)
        self.assertEqual([x.closed for x in made], [True, False])
        self.assertEqual(len(said), 1)
        self.assertIn("2001:db8::1", said[0])
        # The next block goes straight to IPv4, also when the name now gives
        # another IPv6 address (K114s: Apple's does at every lookup).
        self.assertEqual(self.dial(dead, ("2001:db8::3", "192.0.2.2"))[1:3], ([("192.0.2.2", 10)], []))
        # When IPv4 goes away too, IPv6 gets its turn again.
        self.assertEqual([t[0] for t in self.dial({"192.0.2.1"})[1]], ["192.0.2.1", "2001:db8::1"])
        self.assertEqual([t[0] for t in self.dial(set())[1]], ["2001:db8::1"])

    def test_no_address_answers(self):
        s, tries, _, made = self.dial({"192.0.2.1"}, ("192.0.2.1",))
        self.assertIsInstance(s, TimeoutError)
        self.assertEqual(len(tries), 1)
        self.assertTrue(made[0].closed)

    def test_urllib_uses_it(self):
        from unittest import mock
        import urllib.error
        import urllib.request
        self.addCleanup(urllib.request.install_opener, None)
        self.addCleanup(setattr, urllib.request, "HTTPSHandler", urllib.request.HTTPSHandler)
        self.ipsw.use_connect()
        self.ipsw.use_connect()
        with mock.patch.object(self.ipsw, "connect", side_effect=OSError("asked")) as c:
            with self.assertRaisesRegex(urllib.error.URLError, "asked"):
                urllib.request.urlopen("https://apple.example/x", timeout=60)
            self.assertEqual(c.call_args.args[0], ("apple.example", 443))
            # The key request has an opener of its own.
            with mock.patch.object(self.ipsw.aea_ro, "key_url", lambda u: u), \
                    self.assertRaises(self.ipsw.aea_ro.AeaUnavailable):
                self.ipsw.aea_ro.fetch_key("https://wkms-public.apple.com/x")
            self.assertEqual(c.call_args.args[0], ("wkms-public.apple.com", 443))


if __name__ == "__main__":
    unittest.main()


class NoConfirmation(unittest.TestCase):
    """A run switches without a prompt or a flag, from a terminal or not (the
    boot unit); --i-understand-preview is still accepted and changes nothing."""

    def setUp(self):
        import io
        from aurora_speaker_upgrade import upgrade as up
        self.up, self.io = up, io
        self.saved = (up.cmd_run, up.cmd_check, up.cmd_status, up.locked, os.geteuid, sys.stdin)
        self.ran = []
        for name in ("run", "check", "status"):
            setattr(up, f"cmd_{name}", (lambda n: lambda a: self.ran.append(n) or up.EXIT_OK)(name))
        import contextlib
        up.locked = contextlib.nullcontext
        os.geteuid = lambda: 0
        sys.stdin = io.StringIO("")          # not a TTY

    def tearDown(self):
        up = self.up
        up.cmd_run, up.cmd_check, up.cmd_status, up.locked, os.geteuid, sys.stdin = self.saved

    def main(self, *argv):
        import contextlib
        err = self.io.StringIO()
        with contextlib.redirect_stderr(err):
            rc = self.up.main(list(argv) + ["--scratch", "/nonexistent/sgb6-test-scratch"])
        return rc, err.getvalue()

    def test_non_interactive_run_switches(self):
        for argv in (["run"], ["run", "--at-boot"], ["run", "--i-understand-preview"],
                     ["run", "--at-boot", "--i-understand-preview"]):
            self.ran.clear()
            rc, err = self.main(*argv)
            self.assertEqual((rc, self.ran), (self.up.EXIT_OK, ["run"]), argv)
            self.assertNotIn("PREVIEW", err.upper(), argv)

    def test_other_commands_unchanged(self):
        for argv, name in ((["--check"], "check"), (["status"], "status"), (["run", "--no-switch"], "run")):
            self.ran.clear()
            rc, _ = self.main(*argv)
            self.assertEqual((rc, self.ran), (self.up.EXIT_OK, [name]), argv)

    def test_revert_is_refused_and_changes_nothing(self):
        """--revert / --purge went with the older protection: old scripts get
        a clear refusal (exit 1) and nothing runs, root or not."""
        for argv in (["--revert"], ["--revert", "--purge"], ["--purge"], ["revert"]):
            for euid in (0, 1000):
                os.geteuid = lambda e=euid: e
                self.ran.clear()
                rc, err = self.main(*argv)
                self.assertEqual((rc, self.ran), (self.up.EXIT_REFUSED, []), argv)
                self.assertIn("--revert was removed", err)
                self.assertIn("no older one to go back to", err)
                self.assertIn("Nothing changed", err)


class LockLoserKeepsScratch(unittest.TestCase):
    """An invocation refused at the lock leaves the scratch directory to the
    one that holds the lock; the holder still removes it when it is done."""

    def setUp(self):
        import tempfile
        from aurora_speaker_upgrade import upgrade as up
        self.up = up
        self.saved = (up.LOCK, up.cmd_check, os.geteuid)
        self.d = tempfile.mkdtemp()
        up.LOCK = os.path.join(self.d, "lock")
        self.scratch = os.path.join(self.d, "scratch")
        os.geteuid = lambda: 0

    def tearDown(self):
        import shutil
        self.up.LOCK, self.up.cmd_check, os.geteuid = self.saved
        shutil.rmtree(self.d, ignore_errors=True)

    def main(self, *argv):
        with contextlib.redirect_stderr(__import__("io").StringIO()) as err:
            rc = self.up.main(list(argv) + ["--scratch", self.scratch])
        return rc, err.getvalue()

    def test_refused_at_the_lock_keeps_the_holders_scratch(self):
        import fcntl
        up = self.up
        up.cmd_check = lambda a: self.fail("a refused invocation ran its command")
        stage = os.path.join(self.scratch, "scratch-x", "stage-y")
        os.makedirs(stage)
        fd = os.open(up.LOCK, os.O_RDWR | os.O_CREAT, 0o600)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX)          # the running invocation
            for cmd in ("check", "run", "collect"):
                argv = [cmd] + (["--out", os.path.join(self.d, "out")] if cmd == "collect" else [])
                rc, err = self.main(*argv)
                self.assertEqual(rc, up.EXIT_RETRY, cmd)
                self.assertIn("another aurora-speaker-upgrade is running", err)
                self.assertTrue(os.path.isdir(stage), cmd)
        finally:
            os.close(fd)

    def test_lock_holder_removes_its_scratch(self):
        up = self.up

        def check(a):
            os.makedirs(os.path.join(a.scratch, "scratch-x"))
            return up.EXIT_OK
        up.cmd_check = check
        rc, _ = self.main("check")
        self.assertEqual(rc, up.EXIT_OK)
        self.assertFalse(os.path.lexists(self.scratch))


class OotbFirstbootAndRetry(unittest.TestCase):
    def test_progressive_retry_schedule_and_timer_arming(self):
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        self.assertEqual(up.RETRY_DELAYS_S, (30, 60, 120, 300, 600))
        with tempfile.TemporaryDirectory() as d:
            a = types.SimpleNamespace(at_boot=True, seat_pending=os.path.join(d, "run", "seat-pending"))
            self.assertEqual([up.next_retry_delay(a, endless=False) for _ in range(6)],
                             [30, 60, 120, 300, 600, None])
            up.reset_retry_count(a)
            self.assertEqual([up.next_retry_delay(a, endless=True) for _ in range(7)],
                             [30, 60, 120, 300, 600, 600, 600])
            # main() arms schedule_retry when retry_delay is set and returns EXIT_RETRY
            armed = []
            err = up.GraphUnsteady("busy")
            err.retry_delay = 120
            with mock.patch.object(up, "cmd_run", side_effect=err), \
                    mock.patch.object(up, "locked", contextlib.nullcontext), \
                    mock.patch.object(os, "geteuid", return_value=0), \
                    mock.patch.object(up, "schedule_retry", lambda s: armed.append(s) or True):
                with contextlib.redirect_stderr(__import__("io").StringIO()):
                    rc = up.main(["run", "--at-boot", "--scratch", os.path.join(d, "s")])
            self.assertEqual((rc, armed), (up.EXIT_RETRY, [120]))
            # Fallback to EXIT_AGAIN when systemd-run cannot arm the timer
            with mock.patch.object(up, "cmd_run", side_effect=err), \
                    mock.patch.object(up, "locked", contextlib.nullcontext), \
                    mock.patch.object(os, "geteuid", return_value=0), \
                    mock.patch.object(up, "schedule_retry", return_value=False):
                with contextlib.redirect_stderr(__import__("io").StringIO()):
                    rc = up.main(["run", "--at-boot", "--scratch", os.path.join(d, "s")])
            self.assertEqual(rc, up.EXIT_AGAIN)

    def test_sched_other_waits_past_rtkit_burst_and_restarts_audio_once(self):
        import json
        import subprocess
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        with tempfile.TemporaryDirectory() as d:
            a = types.SimpleNamespace(scratch=d, at_boot=True, seat_pending=os.path.join(d, "sp"))
            slept, actions, verify_calls = [], [], []
            sched_report = {"steps": [
                {"name": "kernel", "result": "pass", "detail": "ok"},
                {"name": "graph", "result": "refused",
                 "detail": "PipeWire sgv2-speakers runs with SCHED_OTHER, expected SCHED_FIFO or SCHED_RR"},
            ]}
            ok_report = {"steps": [
                {"name": "kernel", "result": "pass", "detail": "ok"},
                {"name": "graph", "result": "pass", "detail": "real-time speaker loop"},
            ]}

            def fake_run(argv, **kw):
                if "--help" in argv:
                    return subprocess.CompletedProcess(argv, 0, "verify --before-start --switch-interface", "")
                if "verify" in argv:
                    verify_calls.append(argv)
                    js = argv[argv.index("--json") + 1]
                    rep = sched_report if len(verify_calls) == 1 else ok_report
                    with open(js, "w") as f:
                        json.dump(rep, f)
                    return subprocess.CompletedProcess(argv, 1 if len(verify_calls) == 1 else 0, "", "")
                return subprocess.CompletedProcess(argv, 0, "", "")

            with mock.patch.object(up, "tool", return_value="/fake/selfcheck"), \
                    mock.patch.object(up, "run", fake_run), \
                    mock.patch.object(up, "run_v2", fake_run), \
                    mock.patch.object(up, "graph_activate", lambda: actions.append("activate")), \
                    mock.patch.object(up, "session_stop", lambda: actions.append("stop")), \
                    mock.patch.object(up, "session_start", lambda: actions.append("start")), \
                    mock.patch.object(up, "rtkit_ready", return_value=True):
                early = up.selfcheck(a, mode="dual", sleep=slept.append)
            self.assertTrue(early)
            self.assertEqual(len(verify_calls), 2)
            self.assertEqual(slept, [up.RTKIT_BURST_WAIT_S])
            self.assertEqual(actions, ["activate", "start", "stop", "start"])

    def test_zero_restart_path_when_user_pipewire_not_running(self):
        import json
        import subprocess
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        with tempfile.TemporaryDirectory() as d:
            a = types.SimpleNamespace(scratch=d, at_boot=True, seat_pending=os.path.join(d, "run", "seat-pending"))
            stages, waited, actions = [], [], []

            def fake_run(argv, **kw):
                if "--help" in argv:
                    return subprocess.CompletedProcess(argv, 0, "verify --before-start --switch-interface", "")
                if "verify" in argv:
                    js = argv[argv.index("--json") + 1]
                    with open(js, "w") as f:
                        json.dump({"steps": [{"name": "graph", "result": "pass"}]}, f)
                    return subprocess.CompletedProcess(argv, 0, "", "")
                return subprocess.CompletedProcess(argv, 0, "", "")

            with mock.patch.object(up, "tool", return_value="/fake/selfcheck"), \
                    mock.patch.object(up, "run", fake_run), \
                    mock.patch.object(up, "run_v2", fake_run), \
                    mock.patch.object(up, "graph_activate", lambda: actions.append("activate")), \
                    mock.patch.object(up, "session_start", lambda: actions.append("start")), \
                    mock.patch.object(up, "mark_preparing", lambda _a, st, uid=None: stages.append((st, uid))), \
                    mock.patch.object(up, "wait_session_pipewire", lambda uid, **kw: waited.append(uid) or True):
                early = up.selfcheck(a, mode="dual", need_session_uid=1000)
            self.assertTrue(early)
            self.assertEqual(actions, ["activate"])
            self.assertEqual(stages, [("need-session", 1000), ("verify-user", 1000)])
            self.assertEqual(waited, [1000])

    def test_seat_change_during_switch_triggers_immediate_handover(self):
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import collect, upgrade as up

        with tempfile.TemporaryDirectory() as d:
            store = os.path.join(d, "store")
            pconf = os.path.join(d, "etc", "provision.conf")
            v2conf = os.path.join(d, "etc", "speakerguardd.conf")
            os.makedirs(os.path.dirname(v2conf), exist_ok=True)
            with open(v2conf, "w") as f:
                f.write("SGV2_USER=gnome-initial-setup\nSGV2_UID=60578\n")
            handed = []
            a = types.SimpleNamespace(
                store=store, adt=None, at_boot=True, force=False, ipsw=None, no_switch=False,
                chosen=collect.CHOSEN_SPID, installer_dirs=[], scratch=os.path.join(d, "s"),
                seat_pending=os.path.join(d, "run", "seat-pending"), notice=os.path.join(d, "run", "notice"),
            )
            fake_bundle = {up.audio_tuning.MANIFEST: b'{"unit_id":"u1","aid":"AID44","macos_build":"26B123"}'}
            fake_prov = {"source": "ipsw", "macos_build": "26B123", "aid": "AID44"}
            patches = [
                mock.patch.object(up, "PROVISION_CONF", pconf),
                mock.patch.object(up, "V2_CONF", v2conf),
                mock.patch.object(collect, "Identity", lambda _=None: types.SimpleNamespace(
                    unit="u1", acoustic="44", board="j700", matches_dt=lambda: True)),
                mock.patch.object(up, "wait_interface_mode", return_value=("dual", "1")),
                mock.patch.object(up, "playback_proof", return_value=[{"covers": ["x"]}]),
                mock.patch.object(up, "card_identity", return_value="AppleJ700"),
                mock.patch.object(up, "collect_key", return_value="k1"),
                mock.patch.object(up, "acquire_waiting", return_value=(fake_bundle, fake_prov)),
                mock.patch.object(up, "same_speaker_card"),
                mock.patch.object(up, "older_stop"),
                mock.patch.object(up, "provision"),
                mock.patch.object(up, "session_pipewire_waiting", return_value=False),
                mock.patch.object(up, "session_stop"),
                mock.patch.object(up, "interface_set"),
                mock.patch.object(up, "selfcheck", return_value=False),
                mock.patch.object(up, "systemctl", return_value=types.SimpleNamespace(returncode=0, stdout="")),
                mock.patch.object(up, "wait_v2", return_value=True),
                mock.patch.object(up, "v2_unit", return_value="speakerguardd-v2.service"),
                mock.patch.object(up, "seat0_session", return_value=("c1", "gnome-initial-setup", "greeter")),
                mock.patch.object(up, "seat0_host", return_value="alice"),
                mock.patch.object(up, "hand_over_if_seat_moved", lambda u: handed.append(u)),
                mock.patch.object(up, "preparing_sink_off"),
            ]
            with contextlib.ExitStack() as stack:
                for p in patches:
                    stack.enter_context(p)
                rc = up._cmd_run(a)
            self.assertEqual(rc, up.EXIT_OK)
            self.assertEqual(handed, ["speakerguardd-v2.service"])
            self.assertFalse(os.path.exists(os.path.join(up.graph_dir_of(a), "preparing.state")))

    def test_socket_activated_pipewire_takes_zero_restart_path(self):
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import collect, upgrade as up

        # pipewire.socket creates /run/user/<uid>/pipewire-0 before
        # pipewire.service starts: session_pipewire_running() must be False
        # and session_pipewire_waiting() True ONLY while pipewire.service is
        # inactive AND pipewire.socket is active (listening).
        with mock.patch.object(up, "_user_pipewire_state", return_value="inactive"), \
                mock.patch.object(up, "_user_pipewire_socket_state", return_value="active"), \
                mock.patch.object(os.path, "exists", return_value=True):
            self.assertFalse(up.session_pipewire_running(1000))
            self.assertTrue(up.session_pipewire_waiting(1000))
        for sock_state in ("inactive", "failed", None):
            with mock.patch.object(up, "_user_pipewire_state", return_value="inactive"), \
                    mock.patch.object(up, "_user_pipewire_socket_state", return_value=sock_state), \
                    mock.patch.object(os.path, "exists", return_value=True):
                self.assertFalse(up.session_pipewire_running(1000))
                self.assertFalse(up.session_pipewire_waiting(1000), f"socket={sock_state}")
        with mock.patch.object(up, "_user_pipewire_state", return_value="activating"), \
                mock.patch.object(up, "_user_pipewire_socket_state", return_value="active"), \
                mock.patch.object(os.path, "exists", return_value=True):
            self.assertFalse(up.session_pipewire_running(1000))
            self.assertFalse(up.session_pipewire_waiting(1000))
        with mock.patch.object(up, "_user_pipewire_state", return_value="active"), \
                mock.patch.object(up, "_user_pipewire_socket_state", return_value="active"), \
                mock.patch.object(os.path, "exists", return_value=True):
            self.assertTrue(up.session_pipewire_running(1000))
            self.assertFalse(up.session_pipewire_waiting(1000))
        with mock.patch.object(up, "_user_pipewire_state", return_value=None), \
                mock.patch.object(up, "_user_pipewire_socket_state", return_value="active"):
            self.assertFalse(up.session_pipewire_running(1000))
            self.assertFalse(up.session_pipewire_waiting(1000))

        # wait_session_pipewire() must keep waiting while socket exists but
        # pipewire.service is still inactive/activating, and return True once active.
        states = iter(["inactive", "inactive", "activating", "active"])
        slept = []
        now = [0.0]
        def fake_sleep(dt):
            slept.append(dt)
            now[0] += dt
        with mock.patch.object(up, "_user_pipewire_state", side_effect=lambda _u: next(states)), \
                mock.patch.object(os.path, "exists", return_value=True):
            self.assertTrue(up.wait_session_pipewire(1000, limit=5.0, sleep=fake_sleep, clock=lambda: now[0]))
        self.assertEqual(len(slept), 2)

        # End-to-end _cmd_run: socket-activated inactive pipewire.service
        # skips session_stop() and passes need_session_uid=1000 to selfcheck().
        with tempfile.TemporaryDirectory() as d:
            store = os.path.join(d, "store")
            pconf = os.path.join(d, "etc", "provision.conf")
            v2conf = os.path.join(d, "etc", "speakerguardd.conf")
            os.makedirs(os.path.dirname(v2conf), exist_ok=True)
            with open(v2conf, "w") as f:
                f.write("SGV2_USER=alice\nSGV2_UID=1000\n")
            a = types.SimpleNamespace(
                store=store, adt=None, at_boot=True, force=False, ipsw=None, no_switch=False,
                chosen=collect.CHOSEN_SPID, installer_dirs=[], scratch=os.path.join(d, "s"),
                seat_pending=os.path.join(d, "run", "seat-pending"), notice=os.path.join(d, "run", "notice"),
            )
            fake_bundle = {up.audio_tuning.MANIFEST: b'{"unit_id":"u1","aid":"AID44","macos_build":"26B123"}'}
            fake_prov = {"source": "ipsw", "macos_build": "26B123", "aid": "AID44"}
            stopped, sc_calls = [], []
            patches = [
                mock.patch.object(up, "PROVISION_CONF", pconf),
                mock.patch.object(up, "V2_CONF", v2conf),
                mock.patch.object(collect, "Identity", lambda _=None: types.SimpleNamespace(
                    unit="u1", acoustic="44", board="j700", matches_dt=lambda: True)),
                mock.patch.object(up, "wait_interface_mode", return_value=("dual", "1")),
                mock.patch.object(up, "playback_proof", return_value=[{"covers": ["x"]}]),
                mock.patch.object(up, "card_identity", return_value="AppleJ700"),
                mock.patch.object(up, "collect_key", return_value="k1"),
                mock.patch.object(up, "acquire_waiting", return_value=(fake_bundle, fake_prov)),
                mock.patch.object(up, "same_speaker_card"),
                mock.patch.object(up, "older_stop"),
                mock.patch.object(up, "provision"),
                mock.patch.object(up, "_user_pipewire_state", return_value="inactive"),
                mock.patch.object(up, "_user_pipewire_socket_state", return_value="active"),
                mock.patch.object(up, "session_stop", lambda: stopped.append(1)),
                mock.patch.object(up, "interface_set"),
                mock.patch.object(up, "selfcheck", lambda _a, mode=None, **kw: sc_calls.append(kw) or False),
                mock.patch.object(up, "systemctl", return_value=types.SimpleNamespace(returncode=0, stdout="")),
                mock.patch.object(up, "wait_v2", return_value=True),
                mock.patch.object(up, "v2_unit", return_value="speakerguardd-v2.service"),
                mock.patch.object(up, "seat0_session", return_value=("c1", "alice", "user")),
                mock.patch.object(up, "seat0_host", return_value="alice"),
                mock.patch.object(up, "preparing_sink_off"),
            ]
            with contextlib.ExitStack() as stack:
                for p in patches:
                    stack.enter_context(p)
                rc = up._cmd_run(a)
            self.assertEqual(rc, up.EXIT_OK)
            self.assertEqual(stopped, [])
            self.assertEqual(sc_calls, [{"need_session_uid": 1000}])

    def test_retry_state_cleared_when_no_retry_planned(self):
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        with tempfile.TemporaryDirectory() as d:
            sp = os.path.join(d, "run", "seat-pending")
            a = types.SimpleNamespace(at_boot=True, seat_pending=sp)
            retry_path = os.path.join(up.graph_dir_of(a), "retry.state")
            with mock.patch.object(up, "preparing_sink_on"), \
                    mock.patch.object(up, "preparing_sink_off") as sink_off:
                # Seed stale retry.state from an earlier attempt
                up.mark_retry_pending(a, 30, "network")
                self.assertTrue(os.path.exists(retry_path))
                # Plain Retry with no scheduled timer clears retry.state
                with mock.patch.object(up, "cmd_run", side_effect=up.Retry("cannot run")), \
                        mock.patch.object(up, "locked", contextlib.nullcontext), \
                        mock.patch.object(os, "geteuid", return_value=0):
                    with contextlib.redirect_stderr(__import__("io").StringIO()):
                        rc = up.main(["run", "--at-boot", "--seat-pending", sp, "--scratch", os.path.join(d, "s")])
                self.assertEqual(rc, up.EXIT_RETRY)
                self.assertFalse(os.path.exists(retry_path))
                self.assertEqual(sink_off.call_count, 1)
                # Lock-busy Retry must NOT clear the active holder's retry.state
                up.mark_retry_pending(a, 30, "network")
                with mock.patch.object(up, "locked", side_effect=up.Retry("another aurora-speaker-upgrade is running")), \
                        mock.patch.object(os, "geteuid", return_value=0):
                    with contextlib.redirect_stderr(__import__("io").StringIO()):
                        rc = up.main(["run", "--at-boot", "--seat-pending", sp, "--scratch", os.path.join(d, "s")])
                self.assertEqual(rc, up.EXIT_RETRY)
                self.assertTrue(os.path.exists(retry_path))

    def test_offline_wait_does_not_publish_preparing_state_until_ipsw_answers(self):
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import collect, ipsw, upgrade as up

        with tempfile.TemporaryDirectory() as d:
            sp = os.path.join(d, "run", "seat-pending")
            a = types.SimpleNamespace(
                store=os.path.join(d, "store"), adt=None, at_boot=True, force=False, ipsw=None,
                no_switch=False, chosen=collect.CHOSEN_SPID, installer_dirs=[],
                scratch=os.path.join(d, "s"), seat_pending=sp, notice=os.path.join(d, "run", "notice"),
            )
            prep_path = os.path.join(up.graph_dir_of(a), "preparing.state")
            seen_preparing_during_sleep = []
            now = [0.0]
            def fake_sleep(dt):
                seen_preparing_during_sleep.append(os.path.exists(prep_path))
                now[0] += dt
            ident = types.SimpleNamespace(board="j700", acoustic="44", unit="u1")
            with mock.patch.object(up.aea_ro, "have_lzfse", return_value=True), \
                    mock.patch.object(up, "speaker_id_source", return_value=(None, False, "none")), \
                    mock.patch.object(ipsw, "use_connect"), \
                    mock.patch.object(ipsw, "open_system", side_effect=ipsw.IpswUnavailable("offline")):
                with contextlib.redirect_stderr(__import__("io").StringIO()):
                    with self.assertRaises(up.Unreachable):
                        up.acquire_waiting(ident, a, wait=12, sleep=fake_sleep, clock=lambda: now[0])
            self.assertTrue(seen_preparing_during_sleep)
            self.assertEqual(seen_preparing_during_sleep, [False] * len(seen_preparing_during_sleep))
            self.assertFalse(os.path.exists(prep_path))

            # Once open_system() answers, preparing.state is published as fetch;
            # if collect.stage() then drops with AeaUnavailable, acquire_waiting()
            # clears preparing.state before sleeping for the next attempt.
            seen_during_stage = []
            seen_after_drop = []
            now[0] = 0.0
            def fake_stage(*_a, **_kw):
                seen_during_stage.append(up.read_text(prep_path))
                raise up.aea_ro.AeaUnavailable("dropped")
            def fake_sleep2(dt):
                seen_after_drop.append(os.path.exists(prep_path))
                now[0] += dt
            with mock.patch.object(up.aea_ro, "have_lzfse", return_value=True), \
                    mock.patch.object(up, "speaker_id_source", return_value=(None, False, "none")), \
                    mock.patch.object(ipsw, "use_connect"), \
                    mock.patch.object(ipsw, "open_system", return_value=(object(), object(), "26B123", "https://example/x.ipsw")), \
                    mock.patch.object(collect, "stage", side_effect=fake_stage):
                with contextlib.redirect_stderr(__import__("io").StringIO()):
                    with self.assertRaises(up.Unreachable):
                        up.acquire_waiting(ident, a, wait=12, sleep=fake_sleep2, clock=lambda: now[0])
            self.assertTrue(all(s and "stage=fetch" in s for s in seen_during_stage))
            self.assertTrue(seen_after_drop)
            self.assertEqual(seen_after_drop, [False] * len(seen_after_drop))
            self.assertFalse(os.path.exists(prep_path))

    def test_manual_retry_rearms_boot_retry_timer_and_separates_counters(self):
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        with tempfile.TemporaryDirectory() as d:
            sp = os.path.join(d, "run", "seat-pending")
            a = types.SimpleNamespace(at_boot=True, seat_pending=sp)
            retry_path = os.path.join(up.graph_dir_of(a), "retry.state")
            armed = []
            with mock.patch.object(up, "preparing_sink_on"), \
                    mock.patch.object(up, "preparing_sink_off"), \
                    mock.patch.object(up, "schedule_retry", side_effect=lambda s: armed.append(s) or True), \
                    mock.patch.object(up, "locked", contextlib.nullcontext), \
                    mock.patch.object(os, "geteuid", return_value=0):
                # Manual run with existing retry.state re-arms timer on Retry.
                up.mark_retry_pending(a, 60, "network")
                self.assertTrue(os.path.exists(retry_path))
                with mock.patch.object(up, "cmd_run", side_effect=up.Unreachable("still offline")):
                    with contextlib.redirect_stderr(__import__("io").StringIO()):
                        rc = up.main(["run", "--seat-pending", sp, "--scratch", os.path.join(d, "s")])
                self.assertEqual(rc, up.EXIT_RETRY)
                self.assertEqual(armed, [60])
                self.assertTrue(os.path.exists(retry_path))

                # Manual run WITHOUT retry.state does not arm any timer.
                armed.clear()
                up.clear_retry_pending(a)
                with mock.patch.object(up, "cmd_run", side_effect=up.Unreachable("still offline")):
                    with contextlib.redirect_stderr(__import__("io").StringIO()):
                        rc = up.main(["run", "--seat-pending", sp, "--scratch", os.path.join(d, "s")])
                self.assertEqual(rc, up.EXIT_RETRY)
                self.assertEqual(armed, [])

            # Network retries do not consume graph-unsteady retry budget.
            for _ in range(len(up.RETRY_DELAYS_S) + 2):
                self.assertIsNotNone(up.next_retry_delay(a, endless=True, kind="network"))
            got_unsteady = [up.next_retry_delay(a, endless=False, kind="unsteady") for _ in range(len(up.RETRY_DELAYS_S) + 1)]
            self.assertEqual(got_unsteady, [*up.RETRY_DELAYS_S, None])
            up.reset_retry_count(a)
            self.assertEqual(up.next_retry_delay(a, endless=True, kind="network"), up.RETRY_DELAYS_S[0])
            self.assertEqual(up.next_retry_delay(a, endless=False, kind="unsteady"), up.RETRY_DELAYS_S[0])





class SameSessionRetryAndPrepareLock(unittest.TestCase):
    """Self-check exit 2 (cannot-run) retries in the same session, and
    prepare_locked() serializes speaker preparation without blocking v2 restart."""

    def test_selfcheck_cannot_run_is_retried_in_same_session(self):
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        with tempfile.TemporaryDirectory() as d:
            def fake_run(argv, **kw):
                if "--help" in argv:
                    return mock.Mock(returncode=0, stdout="verify --before-start", stderr="")
                js = argv[argv.index("--json") + 1]
                with open(js, "w") as f:
                    json.dump({"steps": [{"name": "graph", "result": "cannot-run",
                                          "detail": "pw-top could not read the speaker graph (exit 255)"}]}, f)
                return mock.Mock(returncode=2, stdout="", stderr="")

            a = types.SimpleNamespace(scratch=d, at_boot=True, seat_pending=os.path.join(d, "seat-pending"))
            with mock.patch.object(up, "tool", lambda n: n), \
                    mock.patch.object(up, "run", fake_run), \
                    mock.patch.object(up, "run_v2", fake_run), \
                    mock.patch.object(up, "say"):
                with self.assertRaises(up.GraphUnsteady) as ctx:
                    up.selfcheck(a, mode=None)
            self.assertIn("pw-top could not read the speaker graph", str(ctx.exception))
            self.assertIsInstance(ctx.exception, up.Retry)
            with mock.patch.object(up, "floor_notice"):
                up.unsteady_notice(a, "dual", ctx.exception)
            self.assertTrue(ctx.exception.again)

            with mock.patch.object(up, "tool", lambda n: n), \
                    mock.patch.object(up, "run_v2", fake_run), \
                    mock.patch.object(up, "say"):
                with self.assertRaises(up.GraphUnsteady) as live_ctx:
                    up.selfcheck_live(a, sleep=lambda _: None)
            self.assertIn("pw-top could not read the speaker graph", str(live_ctx.exception))

    def test_prepare_locked_sets_env_for_direct_children_and_releases_on_exit(self):
        import fcntl
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        with tempfile.TemporaryDirectory() as d:
            lp = os.path.join(d, "prepare.lock")
            a = types.SimpleNamespace(prepare_lock=lp)
            seen_env = []

            def fake_run(argv, **kw):
                seen_env.append(kw.get("env", {}).get(up.PREPARE_LOCK_ENV))
                return mock.Mock(returncode=0, stdout="", stderr="")

            with mock.patch.object(up, "run", fake_run):
                with up.prepare_locked(a):
                    # Lock must be held exclusively while inside the block
                    fd = os.open(lp, os.O_RDWR)
                    try:
                        with self.assertRaises(BlockingIOError):
                            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    finally:
                        os.close(fd)
                    up.run_v2(["speakerguardd-provision", "run"])
                # Lock must be released after exiting the block
                fd = os.open(lp, os.O_RDWR)
                try:
                    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                finally:
                    os.close(fd)
                up.run_v2(["speakerguardd-provision", "run"])
            self.assertEqual(seen_env, [str(os.getpid()), None])

    def test_locked_retries_brief_contention_and_raises_when_held(self):
        import fcntl
        import tempfile
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        with tempfile.TemporaryDirectory() as d:
            lp = os.path.join(d, "upgrade.lock")
            fd = os.open(lp, os.O_RDWR | os.O_CREAT, 0o600)
            try:
                fcntl.flock(fd, fcntl.LOCK_EX)
                sleeps = []

                def release_on_first_sleep(dt):
                    sleeps.append(dt)
                    fcntl.flock(fd, fcntl.LOCK_UN)

                with mock.patch.object(up, "LOCK", lp):
                    with up.locked(retries=3, delay=0.01, sleep=release_on_first_sleep):
                        self.assertEqual(up._upgrade_lock_depth, 1)
                    self.assertEqual(up._upgrade_lock_depth, 0)
                    self.assertEqual(sleeps, [0.01])

                    # Held across all retries still raises Retry
                    fcntl.flock(fd, fcntl.LOCK_EX)
                    sleeps2 = []
                    with self.assertRaises(up.Retry) as ctx:
                        with up.locked(retries=2, delay=0.01, sleep=lambda dt: sleeps2.append(dt)):
                            pass
                    self.assertIn("another aurora-speaker-upgrade is running", str(ctx.exception))
                    self.assertEqual(sleeps2, [0.01, 0.01])
            finally:
                os.close(fd)

    def test_run_v2_watching_seat_aborts_child_immediately_on_seat_change(self):
        import sys
        import time
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        seat_calls = [0]
        def fake_seat():
            seat_calls[0] += 1
            return ("1", "gnome-initial-setup", "greeter") if seat_calls[0] <= 2 else ("2", "alice", "user")

        t0 = time.monotonic()
        with mock.patch.object(up, "seat0_session", fake_seat), mock.patch.object(up, "say"):
            with self.assertRaises(up.SeatMoved):
                up.run_v2_watching_seat(
                    [sys.executable, "-c", "import time; time.sleep(15)"],
                    seat=("1", "gnome-initial-setup", "greeter"),
                    poll_s=0.05,
                    grace_s=0.5,
                )
        elapsed = time.monotonic() - t0
        self.assertLess(elapsed, 2.0)

    def test_selfcheck_live_aborts_without_pause_when_seat_changes(self):
        import json
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        with tempfile.TemporaryDirectory() as d:
            calls = [0]
            slept = []
            seat_state = [("1", "gnome-initial-setup", "greeter")]

            def fake_verify(argv, **kw):
                calls[0] += 1
                js = argv[argv.index("--json") + 1]
                with open(js, "w") as f:
                    json.dump({"steps": [
                        {"name": "kernel", "result": "pass"},
                        {"name": "hardware", "result": "pass"},
                        {"name": "voicing", "result": "pass"},
                        {"name": "graph", "result": "refused",
                         "detail": "speaker protection re-granted during 5 silent pilot starts (4 new grants)"},
                    ], "live_pilots": True}, f)
                # Owner signed in while the first live check ran.
                seat_state[0] = ("2", "alice", "user")
                return mock.Mock(returncode=1, stdout="", stderr="")

            with mock.patch.object(up, "run_v2", fake_verify), \
                    mock.patch.object(up, "tool", lambda n: n), \
                    mock.patch.object(up, "seat0_session", lambda: seat_state[0]), \
                    mock.patch.object(up, "say"):
                with self.assertRaises(up.SeatMoved):
                    up.selfcheck_live(types.SimpleNamespace(scratch=d), sleep=slept.append,
                                      seat=("1", "gnome-initial-setup", "greeter"))
            self.assertEqual(calls[0], 1)
            self.assertEqual(slept, [])

    def test_cmd_run_repeats_immediately_in_new_session_when_seat_moves_during_live_check(self):
        import contextlib
        import json
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        with tempfile.TemporaryDirectory() as d:
            store_dir = os.path.join(d, "store")
            scratch = os.path.join(d, "scratch")
            prov_conf = os.path.join(d, "provision.conf")
            seat_pending = os.path.join(d, "run", "seat-pending")
            bundle = {"manifest.json": json.dumps({"unit_id": "u1", "aid": "AID21", "macos_build": "26B123"}).encode()}
            prov = {"source": "UniversalMac.ipsw", "macos_build": "26B123", "aid": "AID21"}
            seat_state = [("1", "gnome-initial-setup", "greeter")]
            live_seats = []

            def fake_live(a, sleep=None, seat=None):
                live_seats.append(up._switch_seat if seat is None else seat)
                if len(live_seats) == 1:
                    seat_state[0] = ("2", "alice", "user")
                    raise up.SeatMoved("seat0's session changed during the live check")
                return True

            class FakeId:
                board, acoustic, unit = "j615", 21, "u1"
                def __init__(self, adt=None): pass
                def matches_dt(self): return True

            a = types.SimpleNamespace(
                store=store_dir, adt=None, at_boot=True, force=False, no_switch=False,
                ipsw=None, scratch=scratch, chosen="", installer_dirs=[],
                seat_pending=seat_pending, notice=os.path.join(d, "motd"),
            )
            patches = [
                mock.patch.object(up, "PROVISION_CONF", prov_conf),
                mock.patch.object(up.collect, "Identity", FakeId),
                mock.patch.object(up, "wait_interface_mode", lambda w: ("dual", "0")),
                mock.patch.object(up, "playback_proof", lambda aid: [{"evidence": "ok", "covers": ["a"]}]),
                mock.patch.object(up, "card_identity", lambda c: "AppleJ615"),
                mock.patch.object(up, "collect_key", lambda i, a: "k1"),
                mock.patch.object(up, "acquire_waiting", lambda i, a, w: (bundle, prov)),
                mock.patch.object(up, "same_speaker_card", lambda m, c, id_: None),
                mock.patch.object(up, "seat0_session", lambda: seat_state[0]),
                mock.patch.object(up, "seat0_host", lambda: seat_state[0][1]),
                mock.patch.object(up, "older_stop", lambda: None),
                mock.patch.object(up, "provision", lambda s, a: None),
                mock.patch.object(up, "session_stop", lambda: None),
                mock.patch.object(up, "session_start", lambda: None),
                mock.patch.object(up, "graph_deactivate", lambda: None),
                mock.patch.object(up, "interface_set", lambda c, v: None),
                mock.patch.object(up, "selfcheck", lambda a, m, **kw: True),
                mock.patch.object(up, "systemctl", lambda *args: mock.Mock(returncode=0, stdout="", stderr="")),
                mock.patch.object(up, "v2_unit", lambda: "speakerguardd-v2.service"),
                mock.patch.object(up, "v2_log", lambda u: ""),
                mock.patch.object(up, "wait_v2", lambda played: True),
                mock.patch.object(up, "selfcheck_live", fake_live),
                mock.patch.object(up, "read_v2_user", lambda: "alice"),
                mock.patch.object(up, "say"),
            ]
            with contextlib.ExitStack() as stack:
                for p in patches:
                    stack.enter_context(p)
                rc = up._cmd_run(a)
            self.assertEqual(rc, up.EXIT_OK)
            self.assertEqual(live_seats, [("1", "gnome-initial-setup", "greeter"), ("2", "alice", "user")])
            self.assertTrue(up.Store(store_dir).state().get("switched"))

    def test_amp_fault_still_refuses_when_seat_moves_during_live_check(self):
        import contextlib
        import json
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        with tempfile.TemporaryDirectory() as d:
            store_dir = os.path.join(d, "store")
            scratch = os.path.join(d, "scratch")
            prov_conf = os.path.join(d, "provision.conf")
            seat_pending = os.path.join(d, "run", "seat-pending")
            bundle = {"manifest.json": json.dumps({"unit_id": "u1", "aid": "AID21", "macos_build": "26B123"}).encode()}
            prov = {"source": "UniversalMac.ipsw", "macos_build": "26B123", "aid": "AID21"}
            seat_state = [("1", "gnome-initial-setup", "greeter")]
            attempts = [0]

            def fake_live(a, sleep=None, seat=None):
                attempts[0] += 1
                seat_state[0] = ("2", "alice", "user")
                raise up.SeatMoved("seat0 moved")

            class FakeId:
                board, acoustic, unit = "j615", 21, "u1"
                def __init__(self, adt=None): pass
                def matches_dt(self): return True

            a = types.SimpleNamespace(
                store=store_dir, adt=None, at_boot=True, force=False, no_switch=False,
                ipsw=None, scratch=scratch, chosen="", installer_dirs=[],
                seat_pending=seat_pending, notice=os.path.join(d, "motd"),
            )
            patches = [
                mock.patch.object(up, "PROVISION_CONF", prov_conf),
                mock.patch.object(up.collect, "Identity", FakeId),
                mock.patch.object(up, "wait_interface_mode", lambda w: ("dual", "0")),
                mock.patch.object(up, "playback_proof", lambda aid: [{"evidence": "ok", "covers": ["a"]}]),
                mock.patch.object(up, "card_identity", lambda c: "AppleJ615"),
                mock.patch.object(up, "collect_key", lambda i, a: "k1"),
                mock.patch.object(up, "acquire_waiting", lambda i, a, w: (bundle, prov)),
                mock.patch.object(up, "same_speaker_card", lambda m, c, id_: None),
                mock.patch.object(up, "seat0_session", lambda: seat_state[0]),
                mock.patch.object(up, "seat0_host", lambda: seat_state[0][1]),
                mock.patch.object(up, "older_stop", lambda: None),
                mock.patch.object(up, "provision", lambda s, a: None),
                mock.patch.object(up, "session_stop", lambda: None),
                mock.patch.object(up, "session_start", lambda: None),
                mock.patch.object(up, "graph_deactivate", lambda: None),
                mock.patch.object(up, "interface_set", lambda c, v: None),
                mock.patch.object(up, "selfcheck", lambda a, m, **kw: True),
                mock.patch.object(up, "systemctl", lambda *args: mock.Mock(returncode=0, stdout="", stderr="")),
                mock.patch.object(up, "v2_unit", lambda: "speakerguardd-v2.service"),
                mock.patch.object(up, "v2_log", lambda u: "amp fault, protection withdrawn until restart: OverTemp\n"),
                mock.patch.object(up, "wait_v2", lambda played: True),
                mock.patch.object(up, "selfcheck_live", fake_live),
                mock.patch.object(up, "say"),
            ]
            with contextlib.ExitStack() as stack:
                for p in patches:
                    stack.enter_context(p)
                with self.assertRaises(up.AmpFault):
                    up._cmd_run(a)
            self.assertEqual(attempts[0], 1)

    def test_v2_only_rollback_restarts_v2_after_releasing_prepare_lock(self):
        """On a v2-only kernel, rolling back from NoSeatUser, selfcheck
        failure, or live-check failure must release prepare.lock BEFORE calling
        `systemctl restart speakerguardd-v2.service` so systemd's own
        speakerguardd-v2-provision.service cannot deadlock on prepare.lock."""
        import contextlib
        import fcntl
        import json
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        for stage in ("no-seat", "selfcheck-fail", "live-fail"):
            with self.subTest(stage=stage), tempfile.TemporaryDirectory() as d:
                store_dir = os.path.join(d, "store")
                scratch = os.path.join(d, "scratch")
                prov_conf = os.path.join(d, "provision.conf")
                seat_pending = os.path.join(d, "run", "seat-pending")
                prep_lock = os.path.join(d, "run", "prepare.lock")
                bundle = {"manifest.json": json.dumps({"unit_id": "u1", "aid": "AID36", "macos_build": "26B123"}).encode()}
                prov = {"source": "UniversalMac.ipsw", "macos_build": "26B123", "aid": "AID36"}
                restart_lock_free = []

                def fake_systemctl(*args):
                    if args[:1] == ("restart",):
                        # Verify prepare.lock is NOT held when systemctl restart runs!
                        fd = os.open(prep_lock, os.O_RDWR | os.O_CREAT, 0o600)
                        try:
                            try:
                                fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                                free = True
                                fcntl.flock(fd, fcntl.LOCK_UN)
                            except BlockingIOError:
                                free = False
                        finally:
                            os.close(fd)
                        restart_lock_free.append((args, free, up._prepare_lock_depth))
                    return mock.Mock(returncode=0, stdout="", stderr="")

                def fake_provision(_s, _a):
                    if stage == "no-seat":
                        raise up.NoSeatUser("no seat user yet")

                def fake_selfcheck(_a, _m, **_kw):
                    if stage == "selfcheck-fail":
                        raise up.Refused("selfcheck refused")
                    return True

                def fake_live(_a, **_kw):
                    if stage == "live-fail":
                        raise up.Refused("live pilots failed")
                    return True

                class FakeId:
                    board, acoustic, unit = "j773g", 36, "u1"
                    def __init__(self, adt=None): pass
                    def matches_dt(self): return True

                a = types.SimpleNamespace(
                    store=store_dir, adt=None, at_boot=False, force=False, no_switch=False,
                    ipsw=None, scratch=scratch, chosen="", installer_dirs=[],
                    seat_pending=seat_pending, prepare_lock=prep_lock,
                    notice=os.path.join(d, "motd"),
                )
                patches = [
                    mock.patch.object(up, "PROVISION_CONF", prov_conf),
                    mock.patch.object(up.collect, "Identity", FakeId),
                    mock.patch.object(up, "wait_interface_mode", lambda w: ("v2-only", "0")),
                    mock.patch.object(up, "card_identity", lambda c: "AppleJ773G"),
                    mock.patch.object(up, "collect_key", lambda i, a: "k1"),
                    mock.patch.object(up, "acquire_waiting", lambda i, a, w: (bundle, prov)),
                    mock.patch.object(up, "same_speaker_card", lambda m, c, id_: None),
                    mock.patch.object(up, "seat0_session", lambda: ("1", "alice", "user")),
                    mock.patch.object(up, "seat0_host", lambda: "alice"),
                    mock.patch.object(up, "provision", fake_provision),
                    mock.patch.object(up, "selfcheck", fake_selfcheck),
                    mock.patch.object(up, "systemctl", fake_systemctl),
                    mock.patch.object(up, "starts_at_boot", lambda u: True),
                    mock.patch.object(up, "v2_unit", lambda: "speakerguardd-v2.service"),
                    mock.patch.object(up, "v2_log", lambda u: ""),
                    mock.patch.object(up, "wait_v2", lambda played: True),
                    mock.patch.object(up, "selfcheck_live", fake_live),
                    mock.patch.object(up, "say"),
                ]
                want_exc = up.NoSeatUser if stage == "no-seat" else up.Refused
                with contextlib.ExitStack() as stack:
                    for p in patches:
                        stack.enter_context(p)
                    with self.assertRaises(want_exc):
                        up._cmd_run(a)
                expected_restarts = 2 if stage == "live-fail" else 1
                self.assertEqual(len(restart_lock_free), expected_restarts, restart_lock_free)
                for args, free, depth in restart_lock_free:
                    self.assertEqual(args, ("restart", "speakerguardd-v2.service"))
                    self.assertTrue(free, f"prepare.lock still held during {args}")
                    self.assertEqual(depth, 0)
                self.assertFalse(os.path.exists(up.Store(store_dir).interface))

    def test_back_to_floor_direct_call_inside_prepare_locked_uses_no_block(self):
        """Defense in depth: even a direct back_to_floor() call while holding
        prepare_locked() on v2-only uses --no-block so it cannot deadlock."""
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        with tempfile.TemporaryDirectory() as d:
            a = types.SimpleNamespace(prepare_lock=os.path.join(d, "prepare.lock"))
            store = types.SimpleNamespace(interface=os.path.join(d, "interface"), save=lambda st: None)
            calls = []
            with mock.patch.object(up, "systemctl", lambda *args: calls.append(args) or types.SimpleNamespace(returncode=0)), \
                    mock.patch.object(up, "starts_at_boot", lambda u: True), \
                    mock.patch.object(up, "v2_unit", lambda: "speakerguardd-v2.service"), \
                    mock.patch.object(up, "PROVISION_CONF", os.path.join(d, "provision.conf")):
                with up.prepare_locked(a):
                    up.back_to_floor(store, {}, "v2-only", "AppleJ773G")
            self.assertEqual(calls, [("restart", "--no-block", "speakerguardd-v2.service")])


class TrialCrashAndBindingSafety(unittest.TestCase):
    """Real SIGKILL at every write point between first write and final commit,
    next-start unfinished-trial rollback, preservation of already-verified Macs,
    and rejection of interface=v2 copied from another Mac."""

    WRITE_POINTS = (
        "ensure_bundle",
        "write_trial",
        "provision_run",
        "selfcheck_before",
        "restart_v2",
        "selfcheck_live",
    )

    @staticmethod
    def _session_dir():
        return os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), "session")

    @staticmethod
    def _load_session_module(name, filename):
        import importlib.machinery
        import importlib.util
        sdir = TrialCrashAndBindingSafety._session_dir()
        if sdir not in sys.path:
            sys.path.insert(0, sdir)
        path = os.path.join(sdir, filename)
        loader = importlib.machinery.SourceFileLoader(name, path)
        spec = importlib.util.spec_from_loader(name, loader)
        mod = importlib.util.module_from_spec(spec)
        loader.exec_module(mod)
        return mod

    def _spawn_and_sigkill(self, root, *, board, aid, mode, serial, unit_id, stop_at,
                           unit_kind="atsp", force=False):
        """Spawn a real child process that holds up.locked() and runs up._cmd_run(),
        writes real files into `root`, signals readiness at `stop_at`, and is then
        killed with a real SIGKILL so the kernel releases LOCK atomically."""
        import json
        import signal
        import subprocess
        import time

        upgrade_pkg_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        session_dir = self._session_dir()
        ready_file = os.path.join(root, "ready.flag")
        if os.path.exists(ready_file):
            os.unlink(ready_file)
        child_script = os.path.join(root, "kill_child.py")
        cfg = {
            "root": root,
            "board": board,
            "aid": aid,
            "mode": mode,
            "serial": serial,
            "unit_id": unit_id,
            "unit_kind": unit_kind,
            "stop_at": stop_at,
            "force": force,
            "ready_file": ready_file,
            "upgrade_pkg_root": upgrade_pkg_root,
            "session_dir": session_dir,
        }
        cfg_path = os.path.join(root, "child_cfg.json")
        with open(cfg_path, "w") as f:
            json.dump(cfg, f)

        with open(child_script, "w") as f:
            f.write(
                "import contextlib, json, os, sys, time, types\n"
                "from unittest import mock\n"
                "cfg = json.load(open(sys.argv[1]))\n"
                "sys.path.insert(0, cfg['upgrade_pkg_root'])\n"
                "from aurora_speaker_upgrade import upgrade as up\n"
                "root = cfg['root']\n"
                "store_dir = os.path.join(root, 'store')\n"
                "state_v2 = os.path.join(root, 'var_lib_sgv2')\n"
                "prov_conf = os.path.join(root, 'etc', 'provision.conf')\n"
                "v2_conf = os.path.join(root, 'etc', 'speakerguardd.conf')\n"
                "lock_path = os.path.join(root, 'run', 'aurora-speaker-upgrade.lock')\n"
                "trial_path = os.path.join(root, 'run', 'trial')\n"
                "seat_pending = os.path.join(root, 'run', 'seat-pending')\n"
                "os.makedirs(os.path.dirname(lock_path), exist_ok=True)\n"
                "os.makedirs(os.path.dirname(prov_conf), exist_ok=True)\n"
                "os.makedirs(state_v2, exist_ok=True)\n"
                "def pause_if(point):\n"
                "    if cfg['stop_at'] == point:\n"
                "        with open(cfg['ready_file'], 'w') as rf:\n"
                "            rf.write(point + '\\n')\n"
                "            rf.flush()\n"
                "            os.fsync(rf.fileno())\n"
                "        while True:\n"
                "            time.sleep(10)\n"
                "class FakeId:\n"
                "    board = cfg['board']\n"
                "    acoustic = cfg['aid']\n"
                "    unit = cfg['unit_id']\n"
                "    def __init__(self, adt=None): pass\n"
                "    def matches_dt(self): return True\n"
                "bundle = {up.audio_tuning.MANIFEST: json.dumps({\n"
                "    'unit_id': cfg['unit_id'], 'board': cfg['board'],\n"
                "    'aid': f\"AID{cfg['aid']}\", 'macos_build': '26B123',\n"
                "}).encode()}\n"
                "prov_meta = {'source': 'ipsw', 'macos_build': '26B123', 'aid': f\"AID{cfg['aid']}\"}\n"
                "orig_ensure = up.Store.ensure_bundle\n"
                "def wrap_ensure(self, b):\n"
                "    r = orig_ensure(self, b)\n"
                "    pause_if('ensure_bundle')\n"
                "    return r\n"
                "orig_write_trial = up.write_trial\n"
                "def wrap_write_trial(a, b, u, bundle_path=None, **kw):\n"
                "    r = orig_write_trial(a, b, u, bundle_path=bundle_path, **kw)\n"
                "    pause_if('write_trial')\n"
                "    return r\n"
                "def fake_provision(store, a):\n"
                "    # Simulate speakerguardd-provision writing provision.bind with consent=upgrade\n"
                "    # unless existing-v2.bind is already present.\n"
                "    existing = os.path.exists(os.path.join(state_v2, 'existing-v2.bind'))\n"
                "    params = os.path.join(state_v2, 'params.bin')\n"
                "    with open(params, 'wb') as pf: pf.write(b'SGV2BLOB')\n"
                "    import hashlib\n"
                "    digest = hashlib.sha256(b'SGV2BLOB').hexdigest()\n"
                "    rec = {'version': 2, 'result': 'pass', 'board': cfg['board'], 'unit': cfg['unit_id'],\n"
                "           'kernel': os.uname().release, 'bundle_digest': 'bd', 'macos_build': '26B123',\n"
                "           'speaker_id': '-', 'compiler': 'c:1', 'source': store.bundle, 'params_sha256': digest,\n"
                "           'voicing_pre': 'false', 'protection_units': cfg['unit_kind'], 'compile_refusals': 0,\n"
                "           'provenance': 'own-macos'}\n"
                "    with open(os.path.join(state_v2, 'provision.json'), 'w') as jf: json.dump(rec, jf)\n"
                "    lines = [f'{k}={rec[k]}\\n' for k in ['result','version','board','unit','kernel','bundle_digest',\n"
                "             'macos_build','speaker_id','compiler','source','params_sha256','voicing_pre',\n"
                "             'protection_units','compile_refusals','provenance']]\n"
                "    if not existing:\n"
                "        lines.append('consent=upgrade\\n')\n"
                "    with open(os.path.join(state_v2, 'provision.bind'), 'w') as bf: bf.write(''.join(lines))\n"
                "    pause_if('provision_run')\n"
                "def fake_selfcheck(a, mode, **kw):\n"
                "    import hashlib\n"
                "    digest = hashlib.sha256(b'SGV2BLOB').hexdigest()\n"
                "    srec = {'result': 'pass', 'board': cfg['board'], 'kernel': os.uname().release,\n"
                "            'params_sha256': digest, 'wiring': 'w1234567890abcdef'}\n"
                "    with open(os.path.join(state_v2, 'selfcheck.bind'), 'w') as sf:\n"
                "        sf.write(''.join(f'{k}={v}\\n' for k, v in srec.items()))\n"
                "    with open(os.path.join(state_v2, 'selfcheck.json'), 'w') as sj:\n"
                "        json.dump({'record': srec}, sj)\n"
                "    pause_if('selfcheck_before')\n"
                "    return True\n"
                "def fake_systemctl(*args):\n"
                "    if args[:2] == ('restart', 'speakerguardd-v2.service'):\n"
                "        pause_if('restart_v2')\n"
                "    return types.SimpleNamespace(returncode=0, stdout='', stderr='')\n"
                "def fake_live(a, **kw):\n"
                "    # Assert persistent interface has NOT been written yet during live check\n"
                "    # (unless this Mac was already verified before the run).\n"
                "    pause_if('selfcheck_live')\n"
                "    return True\n"
                "a = types.SimpleNamespace(\n"
                "    store=store_dir, adt=None, at_boot=False, force=cfg['force'], no_switch=False,\n"
                "    ipsw=None, scratch=os.path.join(root, 'scratch'), chosen='', installer_dirs=[],\n"
                "    seat_pending=seat_pending, trial_setting=trial_path,\n"
                "    notice=os.path.join(root, 'run', 'motd'), desktop_notice=os.path.join(root, 'run', 'dnotice'),\n"
                ")\n"
                "patches = [\n"
                "    mock.patch.object(up, 'LOCK', lock_path),\n"
                "    mock.patch.object(up, 'STATE_V2', state_v2),\n"
                "    mock.patch.object(up, 'PROVISION_CONF', prov_conf),\n"
                "    mock.patch.object(up, 'V2_CONF', v2_conf),\n"
                "    mock.patch.object(up.collect, 'Identity', FakeId),\n"
                "    mock.patch.object(up.Store, 'ensure_bundle', wrap_ensure),\n"
                "    mock.patch.object(up, 'write_trial', wrap_write_trial),\n"
                "    mock.patch.object(up, 'wait_interface_mode', lambda w: (cfg['mode'], '0')),\n"
                "    mock.patch.object(up, 'interface_mode', lambda: (cfg['mode'], '0')),\n"
                "    mock.patch.object(up, 'card_identity', lambda c: 'AppleTest'),\n"
                "    mock.patch.object(up, 'collect_key', lambda i, a: 'ck1'),\n"
                "    mock.patch.object(up, 'acquire_waiting', lambda i, a, w: (bundle, prov_meta)),\n"
                "    mock.patch.object(up, 'same_speaker_card', lambda m, c, id_: None),\n"
                "    mock.patch.object(up, 'older_stop', lambda: None),\n"
                "    mock.patch.object(up, 'session_stop', lambda: None),\n"
                "    mock.patch.object(up, 'session_start', lambda: None),\n"
                "    mock.patch.object(up, 'graph_deactivate', lambda: None),\n"
                "    mock.patch.object(up, 'interface_set', lambda c, v: None),\n"
                "    mock.patch.object(up, 'seat0_session', lambda: ('1', 'alice', 'user')),\n"
                "    mock.patch.object(up, 'seat0_host', lambda: 'alice'),\n"
                "    mock.patch.object(up, 'provision', fake_provision),\n"
                "    mock.patch.object(up, 'selfcheck', fake_selfcheck),\n"
                "    mock.patch.object(up, 'selfcheck_live', fake_live),\n"
                "    mock.patch.object(up, 'systemctl', fake_systemctl),\n"
                "    mock.patch.object(up, 'starts_at_boot', lambda u: True),\n"
                "    mock.patch.object(up, 'v2_unit', lambda: 'speakerguardd-v2.service'),\n"
                "    mock.patch.object(up, 'v2_log', lambda u: ''),\n"
                "    mock.patch.object(up, 'wait_v2', lambda p: True),\n"
                "    mock.patch.object(up, 'say', lambda m: None),\n"
                "]\n"
                "with contextlib.ExitStack() as es:\n"
                "    for p in patches: es.enter_context(p)\n"
                "    with up.locked():\n"
                "        up._cmd_run(a)\n"
            )
        proc = subprocess.Popen(
            [sys.executable, child_script, cfg_path],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
        )
        try:
            deadline = time.monotonic() + 15.0
            while not os.path.exists(ready_file):
                if proc.poll() is not None:
                    out, err = proc.communicate()
                    self.fail(f"child exited early ({proc.returncode}) before {stop_at}: {err}")
                if time.monotonic() > deadline:
                    proc.kill()
                    out, err = proc.communicate()
                    self.fail(f"child timed out waiting for {stop_at}: {err}")
                time.sleep(0.02)
            # Real SIGKILL: kernel tears down the process and releases LOCK immediately.
            os.kill(proc.pid, signal.SIGKILL)
            rc = proc.wait(timeout=5)
            self.assertEqual(rc, -signal.SIGKILL)
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait(timeout=5)
            if proc.stdout:
                proc.stdout.close()
            if proc.stderr:
                proc.stderr.close()

    def _make_fake_dt(self, root, board, serial):
        dt = os.path.join(root, "dt")
        os.makedirs(dt, exist_ok=True)
        with open(os.path.join(dt, "compatible"), "wb") as f:
            f.write(f"apple,{board}\0".encode())
        with open(os.path.join(dt, "serial-number"), "wb") as f:
            f.write(serial.encode() + b"\0")
        return dt

    def _gate_decide(self, gate, dt, state_v2, setting, trial, lock, iface, aid, unit_kind="atsp"):
        import types
        from unittest import mock
        sdir = self._session_dir()
        gate_json = os.path.join(sdir, "gate.json")
        args = types.SimpleNamespace(
            cmd="v2", gate=gate_json, dt=dt, state=state_v2,
            tuning_cli="fake", wait=0.0, setting=setting,
            trial_setting=trial, upgrade_lock=lock,
            seat_pending=os.path.join(os.path.dirname(trial), "seat-pending"),
        )
        res = {}
        for cmd in ("prepare", "v2"):
            args.cmd = cmd
            with mock.patch.object(gate, "tuning_units", lambda cli: [unit_kind]), \
                    mock.patch.object(gate, "tuning_aid", lambda cli: f"AID{aid}"), \
                    mock.patch.object(gate, "kernel_interface", lambda wait, **kw: (iface, "AppleTest")):
                ok, why = gate.decide(args)
            res[cmd] = (ok, why)
        return res

    def test_sigkill_at_every_write_point_fails_closed_for_held_types(self):
        """Adapted from Dj's cloud-agent reproducer (seq 47450/47453/47454)
        and extended to EVERY write point between first write and final commit:
        real SIGKILL leaves no persistent interface=v2, releases LOCK so gate
        refuses at once, and next --at-boot takes back the unfinished trial
        fail-closed (restoring provision.conf and stopping v2)."""
        import contextlib
        import hashlib
        import json
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        has_session = os.path.isdir(self._session_dir())
        gate = self._load_session_module("sgv2_gate_kill_test", "speakerguardd-gate") if has_session else None
        wiring = self._load_session_module("sgv2_wiring_kill_test", "wiring.py") if has_session else None

        cases = (
            ("j773g", 36, "v2-only", "v2", "atsp", "C02KILLJ773G"),
            ("j416s", 15, "dual", "dual", "spp3", "C02KILLJ416S"),
        )
        for board, aid, mode, gate_iface, unit_kind, serial in cases:
            unit_id = hashlib.sha256(b"aurora-speaker-unit-v1\0" + serial.encode()).hexdigest()
            for stop_at in self.WRITE_POINTS:
                with self.subTest(board=board, mode=mode, stop_at=stop_at), tempfile.TemporaryDirectory() as root:
                    self._spawn_and_sigkill(
                        root, board=board, aid=aid, mode=mode,
                        serial=serial, unit_id=unit_id, unit_kind=unit_kind, stop_at=stop_at,
                    )
                    store_dir = os.path.join(root, "store")
                    state_v2 = os.path.join(root, "var_lib_sgv2")
                    prov_conf = os.path.join(root, "etc", "provision.conf")
                    lock_path = os.path.join(root, "run", "aurora-speaker-upgrade.lock")
                    trial_path = os.path.join(root, "run", "trial")
                    iface_path = os.path.join(store_dir, "interface")

                    # 1. Persistent interface=v2 MUST NOT exist after SIGKILL before commit!
                    self.assertFalse(os.path.exists(iface_path), f"persistent interface leaked at {stop_at}")
                    self.assertFalse(os.path.exists(os.path.join(state_v2, "existing-v2.bind")))

                    # 2. Immediately after SIGKILL (same boot), LOCK is free and real gate refuses!
                    if has_session:
                        dt = self._make_fake_dt(root, board, serial)
                        self.assertFalse(wiring.upgrade_lock_held(lock_path))
                        self.assertNotIn(wiring.upgrade_interface_state(
                            iface_path, board, unit_id, state_dir=state_v2,
                            trial_path=trial_path, lock_path=lock_path,
                        ), ("v2", "trial"))
                        g = self._gate_decide(gate, dt, state_v2, iface_path, trial_path, lock_path,
                                              gate_iface, aid, unit_kind=unit_kind)
                        self.assertFalse(g["prepare"][0], (stop_at, g["prepare"]))
                        self.assertFalse(g["v2"][0], (stop_at, g["v2"]))

                    # 3. Next start (--at-boot) takes back any unfinished trial fail-closed.
                    class FakeId:
                        pass
                    FakeId.board, FakeId.acoustic, FakeId.unit = board, aid, unit_id
                    FakeId.__init__ = lambda self, adt=None: None
                    FakeId.matches_dt = lambda self: True

                    stopped_v2 = []
                    deactivated = []
                    a = types.SimpleNamespace(
                        store=store_dir, adt=None, at_boot=True, force=False, no_switch=False,
                        ipsw=None, scratch=os.path.join(root, "scratch"), chosen="", installer_dirs=[],
                        seat_pending=os.path.join(root, "run", "seat-pending"),
                        trial_setting=trial_path,
                        notice=os.path.join(root, "run", "motd"),
                        desktop_notice=os.path.join(root, "run", "dnotice"),
                    )
                    def fake_sc(*args):
                        if args[:2] == ("stop", "speakerguardd-v2.service"):
                            stopped_v2.append(args)
                        return types.SimpleNamespace(returncode=1 if args[:1] == ("is-active",) else 0, stdout="", stderr="")
                    with mock.patch.object(up, "STATE_V2", state_v2), \
                            mock.patch.object(up, "PROVISION_CONF", prov_conf), \
                            mock.patch.object(up.collect, "Identity", FakeId), \
                            mock.patch.object(up, "wait_interface_mode", lambda w: (mode, "0")), \
                            mock.patch.object(up, "interface_mode", lambda: (mode, "0")), \
                            mock.patch.object(up, "session_stop", lambda: None), \
                            mock.patch.object(up, "session_start", lambda: None), \
                            mock.patch.object(up, "graph_deactivate", lambda: deactivated.append(1)), \
                            mock.patch.object(up, "systemctl", fake_sc), \
                            mock.patch.object(up, "v2_unit", lambda: "speakerguardd-v2.service"), \
                            mock.patch.object(up, "v2_activating", lambda *a, **kw: False), \
                            mock.patch.object(up, "v2_owns_speakers", lambda *a, **kw: False), \
                            mock.patch.object(up, "say", lambda m: None):
                        rc = up._cmd_run(a)
                    self.assertEqual(rc, up.EXIT_OK)
                    self.assertFalse(os.path.exists(iface_path))
                    self.assertFalse(os.path.exists(trial_path))
                    self.assertFalse(os.path.exists(prov_conf), f"provision.conf must never be touched ({stop_at})")
                    st = up.Store(store_dir).state()
                    self.assertFalse(st.get("switched"))
                    self.assertNotIn("trial_pending", st)
                    if stop_at in ("write_trial", "provision_run", "selfcheck_before",
                                   "restart_v2", "selfcheck_live"):
                        self.assertTrue(stopped_v2, f"v2 not stopped on cleanup after {stop_at}")
                        self.assertTrue(deactivated, f"graph not deactivated on cleanup after {stop_at}")
                    if has_session:
                        g = self._gate_decide(gate, dt, state_v2, iface_path, trial_path, lock_path,
                                              gate_iface, aid, unit_kind=unit_kind)
                        self.assertFalse(g["prepare"][0])
                        self.assertFalse(g["v2"][0])

    def test_sigkill_during_trial_preserves_already_verified_macs(self):
        """Requirement (3): a Mac that was already verified working before
        (either pre-existing v2-only AID36 without interface=v2, or a dual Mac
        with legacy bare 'v2\\n' or bound interface=v2) stays on with its old
        tuning untouched even when a re-run trial is killed with SIGKILL at
        any write point."""
        import hashlib
        import json
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        has_session = os.path.isdir(self._session_dir())
        gate = self._load_session_module("sgv2_gate_exist_test", "speakerguardd-gate") if has_session else None

        # (a) Pre-existing v2-only J773g (AID36, upgraded from aada1a35, no interface=v2)
        serial_a = "C02EXISTJ773G"
        unit_a = hashlib.sha256(b"aurora-speaker-unit-v1\0" + serial_a.encode()).hexdigest()
        for stop_at in ("ensure_bundle", "write_trial", "selfcheck_live"):
            with self.subTest(kind="pre-existing-v2only", stop_at=stop_at), tempfile.TemporaryDirectory() as root:
                state_v2 = os.path.join(root, "var_lib_sgv2")
                os.makedirs(state_v2, exist_ok=True)
                with open(os.path.join(state_v2, "params.bin"), "wb") as pf:
                    pf.write(b"SGV2BLOB")
                digest = hashlib.sha256(b"SGV2BLOB").hexdigest()
                prec = {
                    "version": 2, "result": "pass", "board": "j773g", "unit": unit_a,
                    "kernel": os.uname().release, "bundle_digest": "bd0", "macos_build": "26B123",
                    "speaker_id": "-", "compiler": "c:1", "source": "/lib/firmware/vendor/apple/audio-tuning",
                    "params_sha256": digest, "voicing_pre": "false", "protection_units": "atsp",
                    "compile_refusals": 0, "provenance": "own-macos",
                }
                with open(os.path.join(state_v2, "provision.json"), "w") as jf:
                    json.dump(prec, jf)
                with open(os.path.join(state_v2, "provision.bind"), "w") as bf:
                    bf.write("".join(f"{k}={prec[k]}\n" for k in (
                        "result", "version", "board", "unit", "kernel", "bundle_digest",
                        "macos_build", "speaker_id", "compiler", "source", "params_sha256",
                        "voicing_pre", "protection_units", "compile_refusals", "provenance")))
                srec = {"result": "pass", "board": "j773g", "kernel": os.uname().release,
                        "params_sha256": digest, "wiring": "w_preexisting_1234"}
                with open(os.path.join(state_v2, "selfcheck.bind"), "w") as sf:
                    sf.write("".join(f"{k}={v}\n" for k, v in srec.items()))
                with open(os.path.join(state_v2, "selfcheck.json"), "w") as sj:
                    json.dump({"record": srec}, sj)

                self._spawn_and_sigkill(
                    root, board="j773g", aid=36, mode="v2-only",
                    serial=serial_a, unit_id=unit_a, stop_at=stop_at, force=True,
                )
                # existing-v2.bind was persisted BEFORE any mutation, provision.conf untouched!
                self.assertTrue(os.path.exists(os.path.join(state_v2, "existing-v2.bind")))
                self.assertFalse(os.path.exists(os.path.join(root, "etc", "provision.conf")))
                if has_session:
                    dt = self._make_fake_dt(root, "j773g", serial_a)
                    g = self._gate_decide(
                        gate, dt, state_v2,
                        os.path.join(root, "store", "interface"),
                        os.path.join(root, "run", "trial"),
                        os.path.join(root, "run", "aurora-speaker-upgrade.lock"),
                        "v2", 36, unit_kind="atsp",
                    )
                    if stop_at == "ensure_bundle":
                        self.assertTrue(g["prepare"][0], g["prepare"])
                        self.assertTrue(g["v2"][0], g["v2"])
                    else:
                        # Dead /run/trial still present before teardown/reboot: BOTH gate prepare
                        # and gate v2 refuse fail-closed (R1 AL=FREE)!
                        self.assertFalse(g["prepare"][0], g["prepare"])
                        self.assertFalse(g["v2"][0], g["v2"])
                        self.assertIn("no live upgrade owner", g["v2"][1])

                # Next run in same boot cleans stale trial and restarts v2 onto installer tuning.
                class FakeId:
                    board, acoustic, unit = "j773g", 36, unit_a
                    def __init__(self, adt=None): pass
                    def matches_dt(self): return True
                prov_conf = os.path.join(root, "etc", "provision.conf")
                trial_path = os.path.join(root, "run", "trial")
                store_dir = os.path.join(root, "store")
                restarted = []
                a = types.SimpleNamespace(
                    store=store_dir, adt=None, at_boot=True, force=False, no_switch=False,
                    ipsw=None, scratch=os.path.join(root, "scratch"), chosen="", installer_dirs=[],
                    seat_pending=os.path.join(root, "run", "seat-pending"),
                    trial_setting=trial_path,
                    notice=os.path.join(root, "run", "motd"),
                    desktop_notice=os.path.join(root, "run", "dnotice"),
                )
                def fake_sc(*args):
                    if args[:2] == ("restart", "speakerguardd-v2.service"):
                        restarted.append(args)
                    return types.SimpleNamespace(returncode=0, stdout="", stderr="")
                with mock.patch.object(up, "STATE_V2", state_v2), \
                        mock.patch.object(up, "PROVISION_CONF", prov_conf), \
                        mock.patch.object(up.collect, "Identity", FakeId), \
                        mock.patch.object(up, "wait_interface_mode", lambda w: ("v2-only", "0")), \
                        mock.patch.object(up, "interface_mode", lambda: ("v2-only", "0")), \
                        mock.patch.object(up, "systemctl", fake_sc), \
                        mock.patch.object(up, "starts_at_boot", lambda u: True), \
                        mock.patch.object(up, "v2_unit", lambda: "speakerguardd-v2.service"), \
                        mock.patch.object(up, "v2_activating", lambda *a, **kw: False), \
                        mock.patch.object(up, "v2_owns_speakers", lambda *a, **kw: True), \
                        mock.patch.object(up, "say", lambda m: None):
                    up._cmd_run(a)
                self.assertFalse(os.path.exists(trial_path))
                self.assertFalse(os.path.exists(prov_conf))
                if stop_at in ("write_trial", "selfcheck_live"):
                    self.assertTrue(restarted)

        # (b) Previously-switched dual J416s (AID15, legacy bare 'v2\n' untouched before commit)
        serial_b = "C02EXISTJ416S"
        unit_b = hashlib.sha256(b"aurora-speaker-unit-v1\0" + serial_b.encode()).hexdigest()
        for stop_at in ("ensure_bundle", "write_trial", "selfcheck_live"):
            with self.subTest(kind="pre-switched-dual", stop_at=stop_at), tempfile.TemporaryDirectory() as root:
                store_dir = os.path.join(root, "store")
                state_v2 = os.path.join(root, "var_lib_sgv2")
                prov_conf = os.path.join(root, "etc", "provision.conf")
                os.makedirs(os.path.join(store_dir, "bundle"), exist_ok=True)
                os.makedirs(os.path.dirname(prov_conf), exist_ok=True)
                os.makedirs(state_v2, exist_ok=True)
                orig_conf = f"SGV2_BUNDLE={os.path.join(store_dir, 'bundle')}\n"
                with open(prov_conf, "w") as cf:
                    cf.write(orig_conf)
                old_manifest_bytes = json.dumps(
                    {"board": "j416s", "unit_id": unit_b, "aid": "AID15", "macos_build": "26B100-OLD"}
                ).encode()
                with open(os.path.join(store_dir, "bundle", "manifest.json"), "wb") as mf:
                    mf.write(old_manifest_bytes)
                old_sha = hashlib.sha256(old_manifest_bytes).hexdigest()
                with open(os.path.join(store_dir, "state.json"), "w") as sf:
                    json.dump({"switched": True, "source": "ipsw"}, sf)
                with open(os.path.join(store_dir, "interface"), "w") as inf:
                    inf.write("v2\n")
                # Seed passing params/provision/selfcheck for gate v2 check
                with open(os.path.join(state_v2, "params.bin"), "wb") as pf:
                    pf.write(b"SGV2BLOB")
                digest = hashlib.sha256(b"SGV2BLOB").hexdigest()
                prec = {
                    "version": 2, "result": "pass", "board": "j416s", "unit": unit_b,
                    "kernel": os.uname().release, "bundle_digest": "bd", "macos_build": "26B100-OLD",
                    "speaker_id": "-", "compiler": "c:1", "source": os.path.join(store_dir, "bundle"),
                    "params_sha256": digest, "voicing_pre": "false", "protection_units": "spp3",
                    "compile_refusals": 0, "provenance": "own-macos",
                }
                with open(os.path.join(state_v2, "provision.json"), "w") as jf:
                    json.dump(prec, jf)
                with open(os.path.join(state_v2, "provision.bind"), "w") as bf:
                    bf.write("".join(f"{k}={prec[k]}\n" for k in (
                        "result", "version", "board", "unit", "kernel", "bundle_digest",
                        "macos_build", "speaker_id", "compiler", "source", "params_sha256",
                        "voicing_pre", "protection_units", "compile_refusals", "provenance")) + "consent=upgrade\n")
                srec = {"result": "pass", "board": "j416s", "kernel": os.uname().release,
                        "params_sha256": digest, "wiring": "w_dual_1234"}
                with open(os.path.join(state_v2, "selfcheck.bind"), "w") as sf:
                    sf.write("".join(f"{k}={v}\n" for k, v in srec.items()))
                with open(os.path.join(state_v2, "selfcheck.json"), "w") as sj:
                    json.dump({"record": srec}, sj)

                self._spawn_and_sigkill(
                    root, board="j416s", aid=15, mode="dual",
                    serial=serial_b, unit_id=unit_b, unit_kind="spp3", stop_at=stop_at, force=True,
                )
                # Old interface, old bundle bytes, old provision.conf, and switched=True are ALL UNTOUCHED!
                self.assertEqual(up.read_text(os.path.join(store_dir, "interface")), "v2\n")
                self.assertEqual(up.read_text(prov_conf), orig_conf)
                with open(os.path.join(store_dir, "bundle", "manifest.json"), "rb") as mf:
                    self.assertEqual(hashlib.sha256(mf.read()).hexdigest(), old_sha)
                self.assertTrue(up.Store(store_dir).state().get("switched"))
                if has_session:
                    dt = self._make_fake_dt(root, "j416s", serial_b)
                    g = self._gate_decide(
                        gate, dt, state_v2,
                        os.path.join(store_dir, "interface"),
                        os.path.join(root, "run", "trial"),
                        os.path.join(root, "run", "aurora-speaker-upgrade.lock"),
                        "dual", 15, unit_kind="spp3",
                    )
                    if stop_at == "ensure_bundle":
                        self.assertTrue(g["prepare"][0], g["prepare"])
                        self.assertTrue(g["v2"][0], g["v2"])
                    else:
                        # Dead /run/trial still present before teardown/reboot: BOTH gate prepare
                        # and gate v2 refuse, and once /run/trial is cleared (teardown or reboot),
                        # both admit OLD.
                        self.assertFalse(g["prepare"][0], g["prepare"])
                        self.assertFalse(g["v2"][0], g["v2"])
                        os.unlink(os.path.join(root, "run", "trial"))
                        g2 = self._gate_decide(
                            gate, dt, state_v2,
                            os.path.join(store_dir, "interface"),
                            os.path.join(root, "run", "trial"),
                            os.path.join(root, "run", "aurora-speaker-upgrade.lock"),
                            "dual", 15, unit_kind="spp3",
                        )
                        self.assertTrue(g2["prepare"][0], g2["prepare"])
                        self.assertTrue(g2["v2"][0], g2["v2"])

    def test_failed_live_check_on_working_mac_leaves_old_tuning_bytes_unchanged(self):
        """ORCH5-DEPUTY 22:10 / REVIEW10 blocker 1: on an already-switched Mac,
        a failed live check leaves the old verified tuning directory byte-for-byte
        unchanged (same SHA-256), provision.conf and store.interface untouched,
        switched=True, and restarts v2 onto the old verified tuning."""
        import hashlib
        import json
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        has_session = os.path.isdir(self._session_dir())
        wiring = self._load_session_module("sgv2_wiring_livefail", "wiring.py") if has_session else None
        unit_id = "c" * 64
        board = "j416s"
        old_bundle = {
            up.audio_tuning.MANIFEST: json.dumps({
                "unit_id": unit_id, "board": board, "aid": "AID15", "macos_build": "OLD-26B100",
            }).encode(),
        }
        new_bundle = {
            up.audio_tuning.MANIFEST: json.dumps({
                "unit_id": unit_id, "board": board, "aid": "AID15", "macos_build": "NEW-26B999",
            }).encode(),
        }
        for kind in ("switched-legacy", "switched-bare", "switched-atomic"):
            with self.subTest(kind=kind), tempfile.TemporaryDirectory() as root:
                store_dir = os.path.join(root, "store")
                state_v2 = os.path.join(root, "sgv2")
                prov_conf = os.path.join(root, "etc", "provision.conf")
                os.makedirs(state_v2, exist_ok=True)
                os.makedirs(os.path.dirname(prov_conf), exist_ok=True)
                st = up.Store(store_dir)
                st.ensure()
                if kind == "switched-atomic":
                    old_dir = st.ensure_bundle(old_bundle)
                    up.write_interface(st.interface, board, unit_id, bundle_path=old_dir)
                    st.save({"switched": True, "bundle": old_dir, "digest": up.digest(old_bundle)})
                    orig_conf = None
                else:
                    st.put_bundle(old_bundle)
                    old_dir = st.bundle
                    st.save({"switched": True, "digest": up.digest(old_bundle)})
                    orig_conf = up.provision_conf_with(None, st.bundle)
                    up.write_file(prov_conf, orig_conf)
                    up.write_atomic_root(
                        st.interface,
                        "v2\n" if kind == "switched-bare" else up.format_interface(board, unit_id),
                    )
                old_manifest_path = os.path.join(old_dir, up.audio_tuning.MANIFEST)
                with open(old_manifest_path, "rb") as _f:
                    old_sha_before = hashlib.sha256(_f.read()).hexdigest()
                iface_before = up.read_text(st.interface)

                class FakeId:
                    def __init__(self, adt=None): pass
                    def matches_dt(self): return True
                FakeId.board, FakeId.unit, FakeId.acoustic = board, unit_id, 15

                restarted = []
                a = types.SimpleNamespace(
                    store=store_dir, adt=None, at_boot=False, force=True, no_switch=False,
                    ipsw=None, scratch=os.path.join(root, "scratch"), chosen="", installer_dirs=[],
                    seat_pending=os.path.join(root, "run", "seat-pending"),
                    trial_setting=os.path.join(root, "run", "trial"),
                    prepare_lock=os.path.join(root, "run", "prepare.lock"),
                    notice=os.path.join(root, "run", "motd"),
                    desktop_notice=os.path.join(root, "run", "dn"),
                )
                def fake_sc(*args):
                    if args[:2] == ("restart", "speakerguardd-v2.service"):
                        restarted.append(args)
                    return types.SimpleNamespace(returncode=0, stdout="", stderr="")
                with contextlib.ExitStack() as es:
                    for k, v in dict(
                        LOCK=os.path.join(root, "run", "lock"), STATE_V2=state_v2, PROVISION_CONF=prov_conf,
                        wait_interface_mode=lambda w: ("dual", "0"), interface_mode=lambda: ("dual", "0"),
                        card_identity=lambda c: "AppleTest", collect_key=lambda i, a: "ck",
                        acquire_waiting=lambda i, a, w: (new_bundle, {"source": "ipsw", "macos_build": "NEW-26B999", "aid": "AID15"}),
                        same_speaker_card=lambda *x: None, older_stop=lambda: None,
                        session_stop=lambda: None, session_start=lambda: None, graph_deactivate=lambda: None,
                        interface_set=lambda *x: None, seat0_session=lambda: ("1", "alice", "user"),
                        seat0_host=lambda: "alice", provision=lambda store, a: None,
                        selfcheck=lambda a, m, **k: True,
                        selfcheck_live=mock.Mock(side_effect=up.Refused("live check failed")),
                        systemctl=fake_sc, starts_at_boot=lambda u: True,
                        v2_unit=lambda: "speakerguardd-v2.service", v2_log=lambda u: "",
                        wait_v2=lambda p: True, say=lambda m: None,
                    ).items():
                        es.enter_context(mock.patch.object(up, k, v))
                    es.enter_context(mock.patch.object(up.collect, "Identity", FakeId))
                    with up.locked(), self.assertRaises(up.Refused):
                        up._cmd_run(a)

                # Old tuning bytes checksum is 100% UNCHANGED, interface/conf/state untouched, trial cleared!
                with open(old_manifest_path, "rb") as _f:
                    old_sha_after = hashlib.sha256(_f.read()).hexdigest()
                self.assertEqual(old_sha_after, old_sha_before)
                if kind == "switched-atomic":
                    self.assertTrue(up.interface_enabled(st.interface, board, unit_id, state_dir=state_v2, store=st))
                    self.assertEqual(up.committed_bundle_path(st.interface), old_dir)
                else:
                    self.assertEqual(up.read_text(st.interface), iface_before)
                self.assertEqual(up.read_text(prov_conf), orig_conf)
                self.assertTrue(st.state().get("switched"))
                self.assertFalse(os.path.exists(a.trial_setting))
                self.assertGreaterEqual(len(restarted), 2)  # 1 for trial, 1 to reload OLD
                if has_session:
                    self.assertEqual(wiring.persistent_interface_setting(st.interface, board, unit_id, state_dir=state_v2), "v2")
                    b_ovr = wiring.upgrade_bundle_override(st.interface, board, unit_id, state_dir=state_v2, allow_trial=False)
                    if kind == "switched-atomic":
                        self.assertEqual(b_ovr, old_dir)
                    else:
                        self.assertIsNone(b_ovr)

    def test_kill_in_second_try_and_atomic_commit_across_every_rename(self):
        """ORCH5-DEPUTY 22:10 / REVIEW10 blockers 1-3: real SIGKILL before and
        after EVERY rename/replace/unlink (including the second attempt after
        SeatMoved), checked with the real wiring resolver: NEVER NEW before
        commit, NEVER MISSING, NEVER off on a working Mac, and atomic flip to
        ON NEW at the single interface replace."""
        import contextlib
        import json
        import shutil
        import signal
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        if not os.path.isdir(self._session_dir()):
            self.skipTest("session directory not present")
        wiring = self._load_session_module("sgv2_wiring_atomic_kill", "wiring.py")
        unit_id, board = "a" * 64, "j773g"
        man = up.audio_tuning.MANIFEST

        def mk_bundle(tag):
            return {man: json.dumps({"unit_id": unit_id, "board": board, "aid": "AID36", "macos_build": tag}).encode()}

        def next_boot_state(root):
            shutil.rmtree(os.path.join(root, "run"), ignore_errors=True)
            st = up.Store(os.path.join(root, "store"))
            on = (
                wiring.persistent_interface_setting(st.interface, board, unit_id, state_dir=os.path.join(root, "sgv2")) == "v2"
                or wiring.prior_v2_running(os.path.join(root, "sgv2"), board, unit_id, store_dir=st.root)
            )
            bdir = wiring.upgrade_bundle_override(
                st.interface, board, unit_id, state_dir=os.path.join(root, "sgv2"), allow_trial=False,
            )
            if bdir is None:
                conf = up.read_text(os.path.join(root, "etc", "provision.conf")) or ""
                for line in conf.splitlines():
                    if line.startswith("SGV2_BUNDLE="):
                        bdir = line.split("=", 1)[1].strip()
            if not bdir:
                tun = "installer's"
            else:
                mf = os.path.join(bdir, man)
                if os.path.isfile(mf):
                    with open(mf, "rb") as _f:
                        tun = json.loads(_f.read())["macos_build"]
                else:
                    tun = "MISSING"
            return on, tun

        def seed(root, kind):
            st = up.Store(os.path.join(root, "store"))
            st.ensure()
            os.makedirs(os.path.join(root, "run"), exist_ok=True)
            os.makedirs(os.path.join(root, "etc"), exist_ok=True)
            os.makedirs(os.path.join(root, "sgv2"), exist_ok=True)
            if kind in ("switched", "switched-bare"):
                st.put_bundle(mk_bundle("OLD"))
                st.save({"switched": True, "digest": up.digest(mk_bundle("OLD"))})
                up.write_file(os.path.join(root, "etc", "provision.conf"), up.provision_conf_with(None, st.bundle))
                up.write_atomic_root(st.interface, "v2\n" if kind == "switched-bare" else up.format_interface(board, unit_id))
                with open(os.path.join(root, "sgv2", "provision.bind"), "w") as f:
                    f.write(f"result=pass\nboard={board}\nunit={unit_id}\nconsent=upgrade\n")
                with open(os.path.join(root, "sgv2", "selfcheck.bind"), "w") as f:
                    f.write(f"result=pass\nboard={board}\nwiring=w1\n")
            elif kind == "existing":
                with open(os.path.join(root, "sgv2", "provision.bind"), "w") as f:
                    f.write(f"result=pass\nboard={board}\nunit={unit_id}\n")
                with open(os.path.join(root, "sgv2", "selfcheck.bind"), "w") as f:
                    f.write(f"result=pass\nboard={board}\nwiring=w1\n")

        def run_child(root, mode, at_boot, fail_first, kill_at, count_file=None):
            pid = os.fork()
            if pid == 0:
                rc = 0
                try:
                    n = [0]
                    def wrap(fn):
                        def g(*a, **k):
                            if not str(a[0]).startswith(root):
                                return fn(*a, **k)
                            n[0] += 1
                            if n[0] == kill_at:
                                os.kill(os.getpid(), signal.SIGKILL)
                            r = fn(*a, **k)
                            n[0] += 1
                            if n[0] == kill_at:
                                os.kill(os.getpid(), signal.SIGKILL)
                            return r
                        return g

                    class Id:
                        def __init__(self, adt=None): pass
                        def matches_dt(self): return True
                    Id.board, Id.unit, Id.acoustic = board, unit_id, 36

                    tries = [0]
                    def live(a, **k):
                        tries[0] += 1
                        if fail_first and tries[0] == 1:
                            raise up.SeatMoved("seat moved")
                        return True

                    a = types.SimpleNamespace(
                        store=os.path.join(root, "store"), adt=None, at_boot=at_boot, force=True, no_switch=False,
                        ipsw=None, scratch=os.path.join(root, "scratch"), chosen="", installer_dirs=[],
                        seat_pending=os.path.join(root, "run", "seat-pending"),
                        trial_setting=os.path.join(root, "run", "trial"),
                        prepare_lock=os.path.join(root, "run", "prepare.lock"),
                        notice=os.path.join(root, "run", "motd"), desktop_notice=os.path.join(root, "run", "dn"),
                    )
                    ok = types.SimpleNamespace(returncode=0, stdout="", stderr="")
                    with contextlib.ExitStack() as es:
                        for k, v in dict(
                            LOCK=os.path.join(root, "run", "lock"), STATE_V2=os.path.join(root, "sgv2"),
                            PROVISION_CONF=os.path.join(root, "etc", "provision.conf"),
                            V2_CONF=os.path.join(root, "etc", "v2.conf"),
                            wait_interface_mode=lambda x: (mode, "0"), interface_mode=lambda: (mode, "0"),
                            card_identity=lambda c: "AppleTest", collect_key=lambda i, a: "ck",
                            stored_tuning=lambda *x: None,
                            acquire_waiting=lambda i, a, x: (mk_bundle("NEW"), {"source": "ipsw", "macos_build": "NEW", "aid": "AID36"}),
                            same_speaker_card=lambda *x: None, older_stop=lambda: None,
                            session_stop=lambda: None, session_start=lambda: None, graph_deactivate=lambda: None,
                            interface_set=lambda *x: None, seat0_session=lambda: ("1", "alice", "user"),
                            seat0_host=lambda: "alice", provision=lambda store, a: None,
                            selfcheck=lambda a, m, **k: True, selfcheck_live=live,
                            systemctl=lambda *x: ok, starts_at_boot=lambda u: True, v2_unit=lambda: "v2.service",
                            v2_log=lambda u: "", wait_v2=lambda p: True, say=lambda m: None,
                            boot_allowed=lambda x: True, graph_dir_of=lambda a: os.path.join(root, "run", "graph"),
                            run_dir_of=lambda a: os.path.join(root, "run", "r"),
                            read_v2_user=lambda: None, read_v2_uid=lambda: None, boot_id=lambda p=None: "boot1",
                        ).items():
                            es.enter_context(mock.patch.object(up, k, v))
                        es.enter_context(mock.patch.object(up.collect, "Identity", Id))
                        def _read_at(_self, path):
                            mf_p = os.path.join(path, man) if path else ""
                            if not mf_p or not os.path.isfile(mf_p):
                                return None
                            with open(mf_p, "rb") as _f:
                                return {man: _f.read()}
                        es.enter_context(mock.patch.object(up.Store, "read_bundle_at", _read_at))
                        for fn_name in ("rename", "replace", "unlink"):
                            es.enter_context(mock.patch.object(os, fn_name, wrap(getattr(os, fn_name))))
                        with up.locked():
                            up._cmd_run(a)
                    if count_file:
                        with open(count_file, "w") as cf:
                            cf.write(str(n[0]))
                except BaseException:
                    rc = 3
                os._exit(rc)
            return os.waitpid(pid, 0)[1]

        cases = (
            ("held-new", "v2-only", False, False, (False, "installer's")),
            ("held-new", "dual", False, False, (False, "installer's")),
            ("existing", "v2-only", False, False, (True, "installer's")),
            ("existing", "v2-only", True, True, (True, "installer's")),
            ("switched", "dual", False, False, (True, "OLD")),
            ("switched-bare", "dual", False, False, (True, "OLD")),
            ("switched", "v2-only", False, False, (True, "OLD")),
        )
        with tempfile.TemporaryDirectory() as base:
            idx = 0
            for kind, mode, at_boot, ff, pre_state in cases:
                idx += 1
                r0 = os.path.join(base, f"c{idx}")
                os.makedirs(r0)
                seed(r0, kind)
                cfile = os.path.join(r0, "count")
                st = run_child(r0, mode, at_boot, ff, -1, cfile)
                self.assertEqual(st, 0, (kind, mode, st))
                with open(cfile) as _f:
                    total = int(_f.read())
                self.assertEqual(next_boot_state(r0), (True, "NEW"), (kind, mode))
                flipped = False
                for pt in range(1, total + 1):
                    idx += 1
                    r = os.path.join(base, f"k{idx}")
                    os.makedirs(r)
                    seed(r, kind)
                    st = run_child(r, mode, at_boot, ff, pt)
                    self.assertTrue(os.WIFSIGNALED(st), (kind, pt, st))
                    got = next_boot_state(r)
                    self.assertNotEqual(got[1], "MISSING", (kind, pt, got))
                    if not flipped:
                        if got == (True, "NEW"):
                            flipped = True
                        elif got[0] is False and got[1] in ("OLD", "NEW", "installer's"):
                            # Power-cut during PENDING(checked=no) or ROLLING_BACK(checked=no)
                            # refuses all starts until next boot's Step 3 completes verification!
                            pass
                        else:
                            self.assertEqual(got, pre_state, (kind, mode, ff, pt, got))
                    else:
                        self.assertEqual(got, (True, "NEW"), (kind, mode, ff, pt, got))
                self.assertTrue(flipped, (kind, mode))

    def test_new_upgrade_in_same_boot_with_leftover_trial_and_old_bundle_pruning(self):
        """ORCH5-DEPUTY 22:10 (1)-(2):
        - Process B holding LOCK in the same boot with a leftover /run/trial
          written by dead Process A is rejected by wiring.active_trial even
          before deletion, and the new upgrade deletes /run/trial first.
        - Old bundle folder stays intact after commit and is pruned only at the
          next clean start."""
        import fcntl
        import json
        import signal
        import subprocess
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        if not os.path.isdir(self._session_dir()):
            self.skipTest("session directory not present")
        wiring = self._load_session_module("sgv2_wiring_sameboot", "wiring.py")
        unit_id, board = "d" * 64, "j773g"
        bid = wiring.boot_id()

        with tempfile.TemporaryDirectory() as root:
            lock_path = os.path.join(root, "run", "lock")
            trial_path = os.path.join(root, "run", "trial")
            store_dir = os.path.join(root, "store")
            state_v2 = os.path.join(root, "sgv2")
            os.makedirs(os.path.dirname(lock_path), exist_ok=True)
            os.makedirs(state_v2, exist_ok=True)

            # Spawn dead process A to get a real past pid + start_time, then kill it.
            p = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)"])
            a_pid = p.pid
            a_st = wiring.proc_start_time(a_pid)
            self.assertIsNotNone(a_st)
            os.kill(a_pid, signal.SIGKILL)
            p.wait(timeout=5)
            up.write_atomic_root(
                trial_path,
                f"interface=v2\nboard={board}\nunit={unit_id}\nboot_id={bid}\npid={a_pid}\nstart_time={a_st}\n",
            )

            # New upgrade (this process) acquires LOCK_EX: even BEFORE deleting
            # trial_path, active_trial MUST be False (owner PID mismatch / dead).
            with mock.patch.object(up, "LOCK", lock_path), up.locked():
                self.assertTrue(os.path.exists(trial_path))
                self.assertFalse(wiring.active_trial(board, unit_id, trial_path=trial_path, lock_path=lock_path))

                # Also test a live process (parent) NOT holding lock while child holds LOCK_EX:
                my_pid = os.getpid()
                my_st = wiring.proc_start_time(my_pid)
                # Write trial claiming PID 1 (alive, doesn't hold lock) while WE hold LOCK_EX:
                p1_st = wiring.proc_start_time(1)
                if p1_st:
                    up.write_atomic_root(
                        trial_path,
                        f"interface=v2\nboard={board}\nunit={unit_id}\nboot_id={bid}\npid=1\nstart_time={p1_st}\n",
                    )
                    self.assertFalse(wiring.active_trial(board, unit_id, trial_path=trial_path, lock_path=lock_path))

                # Restore dead-process trial; entering _cmd_run deletes it BEFORE wait_interface_mode!
                up.write_atomic_root(
                    trial_path,
                    f"interface=v2\nboard={board}\nunit={unit_id}\nboot_id={bid}\npid={a_pid}\nstart_time={a_st}\n",
                )
                seen_trial_during_wait = []
                def wait_spy(_w):
                    seen_trial_during_wait.append(os.path.exists(trial_path))
                    raise up.Retry("stop early")

                class FakeId:
                    def __init__(self, adt=None): pass
                    def matches_dt(self): return True
                FakeId.board, FakeId.unit, FakeId.acoustic = board, unit_id, 36

                a = types.SimpleNamespace(
                    store=store_dir, adt=None, at_boot=False, force=False, no_switch=False,
                    trial_setting=trial_path, seat_pending=os.path.join(root, "run", "sp"),
                    prepare_lock=os.path.join(root, "run", "prep.lock"),
                )
                with mock.patch.object(up, "STATE_V2", state_v2), \
                        mock.patch.object(up.collect, "Identity", FakeId), \
                        mock.patch.object(up, "wait_interface_mode", wait_spy), \
                        mock.patch.object(up, "say", lambda m: None), \
                        self.assertRaises(up.Retry):
                    up._cmd_run(a)
                self.assertEqual(seen_trial_during_wait, [False])
                self.assertFalse(os.path.exists(trial_path))

            # Old bundle folder stays intact after commit, pruned only at next clean start.
            st = up.Store(store_dir)
            st.ensure()
            old_b = {up.audio_tuning.MANIFEST: json.dumps({"unit_id": unit_id, "board": board, "aid": "AID36", "macos_build": "OLD"}).encode()}
            new_b = {up.audio_tuning.MANIFEST: json.dumps({"unit_id": unit_id, "board": board, "aid": "AID36", "macos_build": "NEW"}).encode()}
            old_dir = st.ensure_bundle(old_b)
            new_dir = st.ensure_bundle(new_b)
            up.write_interface(st.interface, board, unit_id, bundle_path=new_dir)
            st.save({"switched": True, "bundle": new_dir, "digest": up.digest(new_b)})
            self.assertTrue(os.path.isdir(old_dir))
            self.assertTrue(os.path.isdir(new_dir))
            # Next clean start prunes old_dir, keeps new_dir.
            a_clean = types.SimpleNamespace(
                store=store_dir, trial_setting=trial_path,
                prepare_lock=os.path.join(root, "run", "prep.lock"),
            )
            with mock.patch.object(up, "STATE_V2", state_v2), \
                    mock.patch.object(up, "PROVISION_CONF", os.path.join(root, "etc", "provision.conf")), \
                    mock.patch.object(up, "say", lambda m: None):
                up.cleanup_unfinished_trial(st, a_clean, types.SimpleNamespace(board=board, unit=unit_id), mode="v2-only")
            self.assertFalse(os.path.exists(old_dir))
            self.assertTrue(os.path.isdir(new_dir))

    def test_copied_interface_from_another_mac_is_rejected_everywhere(self):
        """Requirement (4): interface=v2 copied from another Mac (wrong unit,
        wrong board, or uncorroborated bare 'v2\\n') is rejected by
        interface_enabled(), cmd_interface_apply(), and cmd_status()."""
        import contextlib
        import io
        import json
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        unit_this = "1" * 64
        unit_other = "2" * 64
        with tempfile.TemporaryDirectory() as d:
            store_dir = os.path.join(d, "store")
            os.makedirs(store_dir)
            iface = os.path.join(store_dir, "interface")

            class FakeId:
                board, acoustic, unit = "j416s", 15, unit_this
                def __init__(self, adt=None): pass
                def matches_dt(self): return True

            for bad_text in (
                f"v2\nboard=j416s\nunit={unit_other}\n",
                f"v2\nboard=j414s\nunit={unit_this}\n",
                "v2\n",
            ):
                with open(iface, "w") as f:
                    f.write(bad_text)
                self.assertFalse(up.interface_enabled(iface, "j416s", unit_this, state_dir=os.path.join(d, "empty"),
                                                      store=up.Store(store_dir)), bad_text)
                switched = []
                a = types.SimpleNamespace(store=store_dir, adt=None)
                with mock.patch.object(up, "STATE_V2", os.path.join(d, "empty")), \
                        mock.patch.object(up.collect, "Identity", FakeId), \
                        mock.patch.object(up, "interface_mode", lambda: ("dual", "0")), \
                        mock.patch.object(up, "interface_set", lambda c, v: switched.append((c, v))), \
                        mock.patch.object(up, "say", lambda m: None):
                    self.assertEqual(up.cmd_interface_apply(a), up.EXIT_OK)
                    self.assertEqual(switched, [], bad_text)
                    buf = io.StringIO()
                    with contextlib.redirect_stdout(buf):
                        up.cmd_status(a)
                    self.assertIsNone(json.loads(buf.getvalue())["setting"], bad_text)

            # Matching bound setting IS accepted by all three.
            up.write_interface(iface, "j416s", unit_this)
            self.assertTrue(up.interface_enabled(iface, "j416s", unit_this, state_dir=os.path.join(d, "empty"),
                                                 store=up.Store(store_dir)))
            switched = []
            a = types.SimpleNamespace(store=store_dir, adt=None)
            with mock.patch.object(up, "STATE_V2", os.path.join(d, "empty")), \
                    mock.patch.object(up.collect, "Identity", FakeId), \
                    mock.patch.object(up, "interface_mode", lambda: ("dual", "0")), \
                    mock.patch.object(up, "interface_set", lambda c, v: switched.append((c, v))), \
                    mock.patch.object(up, "say", lambda m: None):
                self.assertEqual(up.cmd_interface_apply(a), up.EXIT_OK)
                self.assertEqual(switched, [("0", up.IF_V2)])
                buf = io.StringIO()
                with contextlib.redirect_stdout(buf):
                    up.cmd_status(a)
                self.assertEqual(json.loads(buf.getvalue())["setting"], "v2")

    def test_ensure_bundle_verifies_every_file_and_recovers_broken_uncommitted_never_committed(self):
        """ensure_bundle checks every file byte-for-byte before reusing an
        existing folder: an uncommitted broken/incomplete/extra-file folder is
        set aside and rewritten cleanly, while a verified committed folder is
        NEVER overwritten."""
        import json
        import tempfile
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        board, unit_id = "j416s", "a" * 64
        bundle = {
            up.audio_tuning.MANIFEST: json.dumps({"board": board, "unit_id": unit_id, "aid": "AID15"}).encode(),
            "tuning.bin": b"good-tuning-payload-1234",
            "sub/strip.bin": b"good-sub-strip",
        }
        with tempfile.TemporaryDirectory() as root:
            st = up.Store(os.path.join(root, "store"))
            with mock.patch.object(up, "say", lambda m: None):
                bdir = st.ensure_bundle(bundle)
                # 1. Intact folder is reused untouched (inode preserved).
                ino_before = os.lstat(os.path.join(bdir, "tuning.bin")).st_ino
                self.assertEqual(st.ensure_bundle(bundle), bdir)
                self.assertEqual(os.lstat(os.path.join(bdir, "tuning.bin")).st_ino, ino_before)

                # 2. Broken uncommitted folder (corrupted non-manifest file) -> set aside & rewritten!
                with open(os.path.join(bdir, "tuning.bin"), "wb") as f:
                    f.write(b"CORRUPT")
                self.assertEqual(st.ensure_bundle(bundle), bdir)
                with open(os.path.join(bdir, "tuning.bin"), "rb") as f:
                    self.assertEqual(f.read(), b"good-tuning-payload-1234")
                self.assertEqual(os.listdir(st.bundles_dir), [os.path.basename(bdir)])

                # 3. Missing non-manifest file in uncommitted folder -> set aside & rewritten!
                os.unlink(os.path.join(bdir, "sub/strip.bin"))
                self.assertEqual(st.ensure_bundle(bundle), bdir)
                with open(os.path.join(bdir, "sub/strip.bin"), "rb") as f:
                    self.assertEqual(f.read(), b"good-sub-strip")

                # 4. Extra unexpected file in uncommitted folder -> set aside & rewritten!
                with open(os.path.join(bdir, "stray.bin"), "wb") as f:
                    f.write(b"stray")
                self.assertEqual(st.ensure_bundle(bundle), bdir)
                self.assertFalse(os.path.exists(os.path.join(bdir, "stray.bin")))

                # 5. Verified committed folder -> NEVER touched/overwritten; raises Refused!
                up.write_interface(st.interface, board, unit_id, bundle_path=bdir)
                with open(os.path.join(bdir, "tuning.bin"), "wb") as f:
                    f.write(b"KEEP-UNTOUCHED")
                with self.assertRaises(up.Refused):
                    st.ensure_bundle(bundle)
                with open(os.path.join(bdir, "tuning.bin"), "rb") as f:
                    self.assertEqual(f.read(), b"KEEP-UNTOUCHED")

    def test_fsync_tree_and_dir_abort_on_eio_enospc_and_log_on_einval_enotsup(self):
        """_fsync_tree, _fsync_dir, and write_interface must stop BEFORE commit
        on real I/O errors (EIO, ENOSPC); only EINVAL/ENOTSUP are passed over
        with a log line."""
        import contextlib
        import errno
        import json
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        board, unit_id = "j773g", "b" * 64
        bundle = {
            up.audio_tuning.MANIFEST: json.dumps({"board": board, "unit_id": unit_id, "aid": "AID36"}).encode(),
            "tuning.bin": b"fsync-test-payload",
        }
        with tempfile.TemporaryDirectory() as root:
            # 1. EINVAL and ENOTSUP are passed over with a log line.
            for err_no in (errno.EINVAL, getattr(errno, "ENOTSUP", errno.EINVAL)):
                st = up.Store(os.path.join(root, f"store-unsup-{err_no}"))
                logged = []
                with mock.patch.object(os, "fsync", side_effect=OSError(err_no, "not supported")), \
                        mock.patch.object(up, "say", side_effect=logged.append):
                    bdir = st.ensure_bundle(bundle)
                self.assertTrue(os.path.isdir(bdir))
                self.assertTrue(any("fsync not supported" in m for m in logged), logged)

            # 2. EIO and ENOSPC in ensure_bundle (_fsync_tree) abort and clean up temp dir.
            for err_no in (errno.EIO, errno.ENOSPC):
                st2 = up.Store(os.path.join(root, f"store-{err_no}"))
                with mock.patch.object(os, "fsync", side_effect=OSError(err_no, "disk error")):
                    with self.assertRaises(OSError) as cm:
                        st2.ensure_bundle(bundle)
                self.assertEqual(cm.exception.errno, err_no)
                # Bundle dir not published on disk.
                self.assertEqual(os.listdir(st2.bundles_dir), [])

            # 3. EIO during write_interface aborts BEFORE os.replace, leaving store.interface untouched!
            st3 = up.Store(os.path.join(root, "store-commit-eio"))
            bdir3 = st3.ensure_bundle(bundle)
            with mock.patch.object(os, "fsync", side_effect=OSError(errno.EIO, "io error")):
                with self.assertRaises(OSError) as cm:
                    up.write_interface(st3.interface, board, unit_id, bundle_path=bdir3)
            self.assertEqual(cm.exception.errno, errno.EIO)
            self.assertFalse(os.path.exists(st3.interface))
            # Temp file cleaned up too.
            self.assertFalse(any(n.startswith("interface.") for n in os.listdir(st3.root)))

            # 4. EIO inside _cmd_run at write_interface rolls back running trial via back_to_floor!
            st4 = up.Store(os.path.join(root, "store-run-eio"))
            rollback_calls = []

            class FakeId:
                def __init__(self, adt=None): pass
                def matches_dt(self): return True
            FakeId.board, FakeId.unit, FakeId.acoustic = board, unit_id, 36
            a = types.SimpleNamespace(
                store=st4.root, adt=None, at_boot=False, force=True, no_switch=False,
                ipsw=None, scratch=os.path.join(root, "scratch"), chosen="", installer_dirs=[],
                seat_pending=os.path.join(root, "seat-pending"),
                trial_setting=os.path.join(root, "trial"),
                prepare_lock=os.path.join(root, "prepare.lock"),
                notice=os.path.join(root, "motd"), desktop_notice=os.path.join(root, "dn"),
            )
            ok = types.SimpleNamespace(returncode=0, stdout="", stderr="")
            orig_back = up.back_to_floor

            def spy_back(*ba, **bk):
                rollback_calls.append(bk)
                return orig_back(*ba, **bk)

            patches = {
                "LOCK": os.path.join(root, "run.lock"),
                "STATE_V2": os.path.join(root, "sgv2"),
                "PROVISION_CONF": os.path.join(root, "provision.conf"),
                "V2_CONF": os.path.join(root, "v2.conf"),
                "wait_interface_mode": lambda x: ("v2-only", "0"),
                "interface_mode": lambda: ("v2-only", "0"),
                "card_identity": lambda c: "AppleTest",
                "collect_key": lambda i, a: "ck",
                "stored_tuning": lambda *x: None,
                "acquire_waiting": lambda i, a, x: (bundle, {"source": "ipsw", "macos_build": "26B200", "aid": "AID36"}),
                "same_speaker_card": lambda *x: None,
                "provision": lambda s, a: None,
                "selfcheck": lambda a, m, **k: True,
                "selfcheck_live": lambda a: True,
                "systemctl": lambda *x: ok,
                "starts_at_boot": lambda u: True,
                "v2_unit": lambda: "speakerguardd-v2.service",
                "v2_log": lambda u: "",
                "wait_v2": lambda p: True,
                "graph_deactivate": lambda: None,
                "say": lambda m: None,
                "boot_allowed": lambda x: True,
                "seat0_session": lambda: ("1", "alice", "user"),
                "seat0_host": lambda: "alice",
                "graph_dir_of": lambda a: os.path.join(root, "graph"),
                "run_dir_of": lambda a: os.path.join(root, "r"),
                "back_to_floor": spy_back,
                "write_interface": mock.Mock(side_effect=OSError(errno.EIO, "io error")),
            }
            with contextlib.ExitStack() as es:
                for k, v in patches.items():
                    es.enter_context(mock.patch.object(up, k, v))
                es.enter_context(mock.patch.object(up.collect, "Identity", FakeId))
                with up.locked():
                    with self.assertRaises(OSError) as cm:
                        up._cmd_run(a)
                self.assertEqual(cm.exception.errno, errno.EIO)
                self.assertFalse(os.path.exists(st4.interface))
                self.assertFalse(os.path.exists(a.trial_setting))
                self.assertEqual(len(rollback_calls), 1)

    def test_amp_fault_on_v2_only_stays_silent_until_next_start(self):
        """After an amplifier fault during the check, speakers stay stopped
        and muted until the next start on v2-only too, even on an already-
        verified Mac (no immediate restart onto old tuning)."""
        import contextlib
        import json
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        board, unit_id = "j773g", "c" * 64
        old_b = {
            up.audio_tuning.MANIFEST: json.dumps({"board": board, "unit_id": unit_id, "aid": "AID36", "tag": "OLD"}).encode(),
            "tuning.bin": b"old-verified",
        }
        new_b = {
            up.audio_tuning.MANIFEST: json.dumps({"board": board, "unit_id": unit_id, "aid": "AID36", "tag": "NEW"}).encode(),
            "tuning.bin": b"new-candidate",
        }
        with tempfile.TemporaryDirectory() as root:
            st = up.Store(os.path.join(root, "store"))
            old_dir = st.ensure_bundle(old_b)
            up.write_interface(st.interface, board, unit_id, bundle_path=old_dir)
            st.save({"switched": True, "bundle": old_dir, "digest": up.digest(old_b)})

            class FakeId:
                def __init__(self, adt=None): pass
                def matches_dt(self): return True
            FakeId.board, FakeId.unit, FakeId.acoustic = board, unit_id, 36

            a = types.SimpleNamespace(
                store=st.root, adt=None, at_boot=False, force=True, no_switch=False,
                ipsw=None, scratch=os.path.join(root, "scratch"), chosen="", installer_dirs=[],
                seat_pending=os.path.join(root, "seat-pending"),
                trial_setting=os.path.join(root, "trial"),
                prepare_lock=os.path.join(root, "prepare.lock"),
                notice=os.path.join(root, "motd"), desktop_notice=os.path.join(root, "dn"),
            )
            sc_calls = []
            deact = []

            def fake_sc(*cmd):
                sc_calls.append(cmd)
                return types.SimpleNamespace(returncode=0, stdout="", stderr="")

            patches = {
                "LOCK": os.path.join(root, "run.lock"),
                "STATE_V2": os.path.join(root, "sgv2"),
                "PROVISION_CONF": os.path.join(root, "provision.conf"),
                "V2_CONF": os.path.join(root, "v2.conf"),
                "wait_interface_mode": lambda x: ("v2-only", "0"),
                "interface_mode": lambda: ("v2-only", "0"),
                "card_identity": lambda c: "AppleJ773g",
                "collect_key": lambda i, a: "ck",
                "stored_tuning": lambda *x: None,
                "acquire_waiting": lambda i, a, x: (new_b, {"source": "ipsw", "macos_build": "26B200", "aid": "AID36"}),
                "same_speaker_card": lambda *x: None,
                "provision": lambda s, a: None,
                "selfcheck": lambda a, m, **k: True,
                "selfcheck_live": lambda a: (_ for _ in ()).throw(up.Refused("live pilots refused")),
                "systemctl": fake_sc,
                "starts_at_boot": lambda u: True,
                "v2_unit": lambda: "speakerguardd-v2.service",
                "v2_log": lambda u: "amp fault, protection withdrawn until restart",
                "wait_v2": lambda p: True,
                "graph_deactivate": lambda: deact.append(True),
                "say": lambda m: None,
                "boot_allowed": lambda x: True,
                "seat0_session": lambda: ("1", "alice", "user"),
                "seat0_host": lambda: "alice",
                "graph_dir_of": lambda a: os.path.join(root, "graph"),
                "run_dir_of": lambda a: os.path.join(root, "r"),
                "switch_failed": lambda *x: None,
            }
            with contextlib.ExitStack() as es:
                for k, v in patches.items():
                    es.enter_context(mock.patch.object(up, k, v))
                es.enter_context(mock.patch.object(up.collect, "Identity", FakeId))
                with up.locked():
                    with self.assertRaises(up.AmpFault):
                        up._cmd_run(a)
            # Only the trial-start restart ran; after AmpFault, v2 was STOPPED and
            # graph deactivated, with NO post-fault restart!
            restarts = [c for c in sc_calls if c and c[0] == "restart"]
            stops = [c for c in sc_calls if c and c[0] == "stop"]
            self.assertEqual(len(restarts), 1, sc_calls)
            self.assertEqual(stops, [("stop", "speakerguardd-v2.service")], sc_calls)
            self.assertEqual(deact, [True])
            self.assertFalse(os.path.exists(a.trial_setting))
            # Old verified interface & bundle remain intact for the next boot.
            self.assertIn(old_dir, open(st.interface).read())
            # AmpFault atomically renamed trial -> amp-fault with current boot_id.
            af_path = up.amp_fault_path(a=a)
            self.assertTrue(os.path.exists(af_path))
            self.assertTrue(up.amp_fault_blocked(a)[0])

    def test_amp_fault_atomic_rename_error_propagation_and_entry_blocking(self):
        """ORCH5-DEPUTY Blocker 1 & REVIEW10 Point 4:
        - back_to_floor(amp_fault=True) atomically renames trial -> amp-fault
          BEFORE stopping v2 and never swallows a rename error (leaves trial in
          place, stops v2 + deactivates, propagates OSError).
        - cleanup_unfinished_trial, cmd_run, _cmd_run, and cmd_interface_apply
          all stay OFF while amp-fault is active or unreadable, and recover on a
          new boot_id."""
        import contextlib
        import errno
        import json
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        with tempfile.TemporaryDirectory() as root:
            st = up.Store(os.path.join(root, "store"))
            st.ensure()
            old_dir = st.ensure_bundle({"manifest.json": json.dumps({"unit_id": "u" * 64, "aid": "AID36"}).encode()})
            up.write_interface(st.interface, "j773g", "u" * 64, bundle_path=old_dir)
            st.save({"switched": True, "bundle": old_dir, "digest": "d"})
            trial = os.path.join(root, "run", "trial")
            af = up.amp_fault_path(trial_path=trial)
            a = types.SimpleNamespace(
                store=st.root, trial_setting=trial, seat_pending=os.path.join(root, "run", "sp"),
                prepare_lock=os.path.join(root, "run", "prep.lock"), adt=None, at_boot=False,
                force=False, no_switch=False, installer_dirs=[],
            )
            os.makedirs(os.path.dirname(trial), exist_ok=True)
            with open(trial, "w") as f:
                f.write("interface=v2\nboot_id=bootA\nboard=j773g\nunit=" + "u" * 64 + "\n")

            # 1. Order proof: rename(trial -> amp-fault) happens BEFORE systemctl stop + deactivate!
            events = []
            orig_replace = os.replace
            def track_replace(src, dst):
                events.append(("replace", src, dst))
                return orig_replace(src, dst)
            with mock.patch.object(os, "replace", track_replace), \
                 mock.patch.object(up, "v2_unit", lambda: "speakerguardd-v2.service"), \
                 mock.patch.object(up, "systemctl", lambda *c: (events.append(("sc", c)), types.SimpleNamespace(returncode=0, stdout="", stderr=""))[1]), \
                 mock.patch.object(up, "graph_deactivate", lambda: events.append(("deact",))), \
                 mock.patch.object(up, "boot_id", lambda p=None: "bootA"):
                res = up.back_to_floor(st, st.state(), "v2-only", "0", trial_path=trial, keep_verified=False, amp_fault=True)
            self.assertFalse(res)
            self.assertFalse(os.path.exists(trial))
            self.assertTrue(os.path.exists(af))
            self.assertEqual(events[0], ("replace", trial, af))
            self.assertEqual(events[1], ("sc", ("stop", "speakerguardd-v2.service")))
            self.assertEqual(events[2], ("deact",))

            # 2. Rename error (ENOSPC/EIO): NOT swallowed, trial stays in place, v2 stopped + deactivated!
            os.unlink(af)
            with open(trial, "w") as f:
                f.write("interface=v2\nboot_id=bootA\n")
            events.clear()
            with mock.patch.object(os, "replace", side_effect=OSError(errno.ENOSPC, "no space")), \
                 mock.patch.object(up, "v2_unit", lambda: "speakerguardd-v2.service"), \
                 mock.patch.object(up, "systemctl", lambda *c: (events.append(("sc", c)), types.SimpleNamespace(returncode=0, stdout="", stderr=""))[1]), \
                 mock.patch.object(up, "graph_deactivate", lambda: events.append(("deact",))), \
                 mock.patch.object(up, "say", lambda m: None):
                with self.assertRaises(OSError) as cm:
                    up.back_to_floor(st, st.state(), "v2-only", "0", trial_path=trial, keep_verified=False, amp_fault=True)
            self.assertEqual(cm.exception.errno, errno.ENOSPC)
            self.assertTrue(os.path.exists(trial))
            self.assertEqual(events, [("sc", ("stop", "speakerguardd-v2.service")), ("deact",)])

            # 3. cleanup_unfinished_trial, cmd_interface_apply, cmd_run stay OFF on active OR unreadable marker!
            for content in ("boot_id=bootA\n", "corrupt-marker\n", ""):
                with open(af, "w") as f:
                    f.write(content)
                sc_calls = []
                with mock.patch.object(up, "boot_id", lambda p=None: "bootA"), \
                     mock.patch.object(up, "v2_unit", lambda: "speakerguardd-v2.service"), \
                     mock.patch.object(up, "systemctl", lambda *c: (sc_calls.append(c), types.SimpleNamespace(returncode=0, stdout="", stderr=""))[1]), \
                     mock.patch.object(up, "starts_at_boot", lambda u: True), \
                     mock.patch.object(up, "graph_deactivate", lambda: sc_calls.append(("deactivate",))), \
                     mock.patch.object(up, "say", lambda m: None):
                    up.cleanup_unfinished_trial(st, a, types.SimpleNamespace(board="j773g", unit="u" * 64), mode="v2-only", had_stale_trial=True)
                    self.assertIn(("stop", "speakerguardd-v2.service"), sc_calls)
                    self.assertFalse(any(c and c[0] == "restart" for c in sc_calls), sc_calls)
                    self.assertEqual(up.cmd_interface_apply(a), up.EXIT_REFUSED)
                    class FakeId:
                        board, unit, acoustic = "j773g", "u" * 64, 36
                        def __init__(self, adt=None): pass
                        def matches_dt(self): return True
                    with mock.patch.object(up.collect, "Identity", FakeId), \
                         mock.patch.object(up, "refusal_key", lambda *x: "rk"), \
                         mock.patch.object(up, "boot_mode", lambda: "v2-only"):
                        with self.assertRaises(up.Refused):
                            up.cmd_run(a)

            # 4. New boot_id clears a valid old marker!
            with open(af, "w") as f:
                f.write("boot_id=bootA\n")
            with mock.patch.object(up, "boot_id", lambda p=None: "bootB"):
                self.assertFalse(up.amp_fault_blocked(a)[0])

    def test_commit_post_replace_dir_fsync_error_keeps_b_new(self):
        """REVIEW10 Point 3 (S6a vs S6b):
        - Pre-replace _fsync_fd EIO aborts and keeps old interface untouched.
        - Post-replace _fsync_dir EIO logs warning and KEEPS committed B_new."""
        import errno
        import tempfile
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        with tempfile.TemporaryDirectory() as root:
            iface = os.path.join(root, "interface")
            b_old = os.path.join(root, "bundles", "1" * 64)
            b_new = os.path.join(root, "bundles", "2" * 64)
            os.makedirs(b_old)
            os.makedirs(b_new)
            up.write_interface(iface, "j773g", "u" * 64, bundle_path=b_old)

            # S6a: pre-replace _fsync_fd fails -> raises, keeps b_old!
            with mock.patch.object(up, "_fsync_fd", side_effect=OSError(errno.EIO, "fd io")):
                with self.assertRaises(OSError):
                    up.write_interface(iface, "j773g", "u" * 64, bundle_path=b_new)
            self.assertIn(b_old, open(iface).read())

            # S6b: post-replace _fsync_dir fails -> logs warning, DOES NOT raise, keeps b_new!
            msgs = []
            with mock.patch.object(up, "_fsync_dir", side_effect=OSError(errno.EIO, "dir io")), \
                 mock.patch.object(up, "say", msgs.append):
                up.write_interface(iface, "j773g", "u" * 64, bundle_path=b_new)
            self.assertIn(b_new, open(iface).read())
            self.assertTrue(any("post-commit directory fsync failed" in m for m in msgs), msgs)

    def test_upgrade_journal_sync_and_empty_journal_fail_closed(self):
        """Strict anchor-verified cursor-only journal check (zero `--since`
        fallback): missing/foreign cursor, sync error, query error, malformed
        JSON, Suppressed drop, or 0 entries all fail closed."""
        import json
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        # Missing cursor (even with since_epoch!) -> fail closed (zero --since fallback).
        st, _ = up._check_trial_journal_amp_fault("speakerguardd-v2.service", 1700000000)
        self.assertEqual(st, "journal_unreadable")

        cur = "s=1234;i=9;b=abcd;m=55;t=66;x=77"
        seen_cur = []

        def fake_cur_run(cmd, **kw):
            seen_cur.append(list(cmd))
            if cmd[:2] == ["journalctl", "--sync"]:
                return types.SimpleNamespace(returncode=0, stdout="", stderr="")
            if "-n" in cmd and "1" in cmd and f"--cursor={cur}" in cmd:
                return types.SimpleNamespace(returncode=0, stdout=json.dumps({"__CURSOR": cur}) + "\n", stderr="")
            if "-n" in cmd and "1" in cmd and "-o" in cmd:
                return types.SimpleNamespace(returncode=0, stdout=json.dumps({"__CURSOR": cur}) + "\n", stderr="")
            return types.SimpleNamespace(
                returncode=0,
                stdout=json.dumps({"MESSAGE": "amp fault, protection withdrawn until restart: OverTemp"}) + "\n",
                stderr="",
            )

        with mock.patch.object(up, "run", fake_cur_run):
            self.assertEqual(up._capture_journal_cursor(), cur)
            seen_cur.clear()
            st, _ = up._check_trial_journal_amp_fault("speakerguardd-v2.service", 1700000000, cursor=cur)
        self.assertEqual(st, "amp_fault")
        self.assertEqual(seen_cur[0], ["journalctl", "--sync"])
        self.assertIn(f"--cursor={cur}", seen_cur[1])
        self.assertIn(f"--after-cursor={cur}", seen_cur[2])
        self.assertFalse(any(arg.startswith("--since=") for cmd in seen_cur for arg in cmd), seen_cur)

        # Foreign/rotated anchor cursor (__CURSOR mismatch) -> journal_unreadable!
        def fake_foreign_run(cmd, **kw):
            if cmd[:2] == ["journalctl", "--sync"]:
                return types.SimpleNamespace(returncode=0, stdout="", stderr="")
            if f"--cursor={cur}" in cmd:
                return types.SimpleNamespace(returncode=0, stdout=json.dumps({"__CURSOR": "s=other;i=1"}) + "\n", stderr="")
            return types.SimpleNamespace(returncode=0, stdout=json.dumps({"MESSAGE": "ok"}) + "\n", stderr="")

        with mock.patch.object(up, "run", fake_foreign_run):
            st, _ = up._check_trial_journal_amp_fault("speakerguardd-v2.service", cursor=cur)
        self.assertEqual(st, "journal_unreadable")

        # Sync error or 0 entries -> journal_unreadable!
        with mock.patch.object(up, "run", lambda cmd, **kw: types.SimpleNamespace(returncode=1, stdout="", stderr="err")):
            st, _ = up._check_trial_journal_amp_fault("speakerguardd-v2.service", cursor=cur)
        self.assertEqual(st, "journal_unreadable")
        with mock.patch.object(up, "run", lambda cmd, **kw: types.SimpleNamespace(
            returncode=0,
            stdout=(json.dumps({"__CURSOR": cur}) + "\n") if f"--cursor={cur}" in cmd else "",
            stderr="",
        )):
            st, _ = up._check_trial_journal_amp_fault("speakerguardd-v2.service", cursor=cur)
        self.assertEqual(st, "journal_unreadable")

    def test_base_exception_after_amp_fault_latches_and_never_restarts_verified(self):
        """REVIEW10 01:06 Fault 2 + Small (b) (S5 E4 & S6a E4):
        - KeyboardInterrupt (Ctrl-C), TimeoutExpired, or OSError during the live
          check (S5) or pre-commit write_interface (S6a) after an amp fault MUST
          latch /run/amp-fault and stop+deactivate v2, NEVER restarting verified
          tuning.
        - Same BaseException with unreadable journal latches 'possible' wording.
        - Same BaseException with clean journal still restores verified tuning."""
        import contextlib
        import json
        import subprocess
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        board, unit_id = "j773g", "c" * 64
        old_b = {
            up.audio_tuning.MANIFEST: json.dumps({"board": board, "unit_id": unit_id, "aid": "AID36", "tag": "OLD"}).encode(),
            "tuning.bin": b"old-verified",
        }
        new_b = {
            up.audio_tuning.MANIFEST: json.dumps({"board": board, "unit_id": unit_id, "aid": "AID36", "tag": "NEW"}).encode(),
            "tuning.bin": b"new-candidate",
        }

        def run_case(exc, *, stage="live", log_mode="amp_fault"):
            with tempfile.TemporaryDirectory() as root:
                st = up.Store(os.path.join(root, "store"))
                old_dir = st.ensure_bundle(old_b)
                up.write_interface(st.interface, board, unit_id, bundle_path=old_dir)
                st.save({"switched": True, "bundle": old_dir, "digest": up.digest(old_b)})

                class FakeId:
                    def __init__(self, adt=None): pass
                    def matches_dt(self): return True
                FakeId.board, FakeId.unit, FakeId.acoustic = board, unit_id, 36

                a = types.SimpleNamespace(
                    store=st.root, adt=None, at_boot=False, force=True, no_switch=False,
                    ipsw=None, scratch=os.path.join(root, "scratch"), chosen="", installer_dirs=[],
                    seat_pending=os.path.join(root, "seat-pending"),
                    trial_setting=os.path.join(root, "trial"),
                    prepare_lock=os.path.join(root, "prepare.lock"),
                    notice=os.path.join(root, "motd"), desktop_notice=os.path.join(root, "dn"),
                )
                sc_calls = []
                deact = []

                def fake_sc(*cmd):
                    sc_calls.append(cmd)
                    return types.SimpleNamespace(returncode=0, stdout="", stderr="")

                def fake_v2_log(u):
                    if log_mode == "amp_fault":
                        return "amp fault, protection withdrawn until restart"
                    if log_mode == "unreadable":
                        raise OSError("journal offline")
                    return "Started\n"

                def raise_exc(*_a, **_kw):
                    raise exc

                patches = {
                    "LOCK": os.path.join(root, "run.lock"),
                    "STATE_V2": os.path.join(root, "sgv2"),
                    "PROVISION_CONF": os.path.join(root, "provision.conf"),
                    "V2_CONF": os.path.join(root, "v2.conf"),
                    "wait_interface_mode": lambda x: ("v2-only", "0"),
                    "interface_mode": lambda: ("v2-only", "0"),
                    "card_identity": lambda c: "AppleJ773g",
                    "collect_key": lambda i, a: "ck",
                    "stored_tuning": lambda *x: None,
                    "acquire_waiting": lambda i, a, x: (new_b, {"source": "ipsw", "macos_build": "26B200", "aid": "AID36"}),
                    "same_speaker_card": lambda *x: None,
                    "provision": lambda s, a: None,
                    "selfcheck": lambda a, m, **k: True,
                    "selfcheck_live": raise_exc if stage == "live" else (lambda a: True),
                    "systemctl": fake_sc,
                    "starts_at_boot": lambda u: True,
                    "v2_unit": lambda: "speakerguardd-v2.service",
                    "v2_log": fake_v2_log,
                    "wait_v2": lambda p: True,
                    "graph_deactivate": lambda: deact.append(True),
                    "say": lambda m: None,
                    "boot_allowed": lambda x: True,
                    "seat0_session": lambda: ("1", "alice", "user"),
                    "seat0_host": lambda: "alice",
                    "graph_dir_of": lambda a: os.path.join(root, "graph"),
                    "run_dir_of": lambda a: os.path.join(root, "r"),
                    "switch_failed": lambda *x: None,
                }
                if stage == "commit":
                    patches["write_interface"] = raise_exc
                with contextlib.ExitStack() as es:
                    for k, v in patches.items():
                        es.enter_context(mock.patch.object(up, k, v))
                    es.enter_context(mock.patch.object(up.collect, "Identity", FakeId))
                    expect_exc = up.AmpFault if (stage == "commit" and log_mode == "amp_fault") else type(exc)
                    with up.locked():
                        with self.assertRaises(expect_exc):
                            up._cmd_run(a)
                restarts = [c for c in sc_calls if c and c[0] == "restart"]
                stops = [c for c in sc_calls if c and c[0] == "stop"]
                af_path = up.amp_fault_path(a=a)
                blocked, why = up.amp_fault_blocked(a)
                return {
                    "restarts": restarts, "stops": stops, "deact": deact,
                    "trial_exists": os.path.exists(a.trial_setting),
                    "af_exists": os.path.exists(af_path),
                    "old_intact": old_dir in open(st.interface).read(),
                    "blocked": blocked, "why": why,
                }

        # 1. S5: Ctrl-C, TimeoutExpired, OSError after amp fault -> 1 restart, 1 stop, marker confirmed!
        for exc in (KeyboardInterrupt(), subprocess.TimeoutExpired("x", 1), OSError(5, "io")):
            res = run_case(exc, stage="live", log_mode="amp_fault")
            self.assertEqual(len(res["restarts"]), 1, (exc, res))
            self.assertEqual(res["stops"], [("stop", "speakerguardd-v2.service")], (exc, res))
            self.assertEqual(res["deact"], [True], (exc, res))
            self.assertFalse(res["trial_exists"], exc)
            self.assertTrue(res["af_exists"], exc)
            self.assertTrue(res["old_intact"], exc)
            self.assertTrue(res["blocked"], exc)
            self.assertIn("hardware amplifier fault latched", res["why"])
            self.assertNotIn("possible", res["why"])

        # 2. S5: Ctrl-C with unreadable journal -> latches 'possible' amp-fault and stays OFF!
        res_u = run_case(KeyboardInterrupt(), stage="live", log_mode="unreadable")
        self.assertEqual(len(res_u["restarts"]), 1, res_u)
        self.assertEqual(res_u["stops"], [("stop", "speakerguardd-v2.service")], res_u)
        self.assertTrue(res_u["af_exists"])
        self.assertTrue(res_u["blocked"])
        self.assertIn("possible hardware amplifier fault latched", res_u["why"])

        # 3. S5: Ctrl-C with clean journal -> quiesced stop + durable ROLLING_BACK(B_old)
        #    keeping /run/trial alive for watcher Step 5 (never unlinks trial before B_old is proven!).
        res_c = run_case(KeyboardInterrupt(), stage="live", log_mode="clean")
        self.assertEqual(len(res_c["restarts"]), 1, res_c)
        self.assertEqual(res_c["stops"], [("stop", "speakerguardd-v2.service")], res_c)
        self.assertTrue(res_c["trial_exists"])
        self.assertTrue(res_c["old_intact"])
        self.assertFalse(res_c["af_exists"])
        self.assertFalse(res_c["blocked"])

        # 4. S6a: pre-commit write_interface OSError after amp fault -> latches and stays OFF!
        res_s6a = run_case(OSError(5, "io"), stage="commit", log_mode="amp_fault")
        self.assertEqual(len(res_s6a["restarts"]), 1, res_s6a)
        self.assertEqual(res_s6a["stops"], [("stop", "speakerguardd-v2.service")], res_s6a)
        self.assertTrue(res_s6a["af_exists"])
        self.assertTrue(res_s6a["old_intact"])
        self.assertTrue(res_s6a["blocked"])

    def test_locked_raises_retry_if_cleanup_trial_cannot_stop_v2(self):
        """S7 E6/S8 E6: if cleanup-trial exits non-zero (failed stop),
        _teardown_dead_trial_already_locked refuses to proceed (raises Retry)."""
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        with tempfile.TemporaryDirectory() as root:
            trial = os.path.join(root, "trial")
            with open(trial, "w") as f:
                f.write("interface=v2\n")
            with mock.patch.object(up, "tool", lambda name: "/usr/libexec/speakerguardd/speakerguardd-gate"), \
                 mock.patch.object(os.path, "isdir", lambda p: True), \
                 mock.patch.object(up, "interface_mode", lambda: ("v2-only", "0")), \
                 mock.patch.object(up, "v2_unit", lambda: "speakerguardd-v2.service"), \
                 mock.patch.object(up, "run", lambda *a, **kw: types.SimpleNamespace(returncode=1, stdout="", stderr="still running")):
                with self.assertRaises(up.Retry):
                    up._teardown_dead_trial_already_locked(trial, store_dir=root)

    def test_prep_watcher_arm_failure_unlinks_trial_before_provision(self):
        """S3a E8: if arming the -prep watcher fails on a live systemd host,
        /run/trial is unlinked and Refused is raised before provision runs."""
        import tempfile
        import types
        from unittest import mock
        from aurora_speaker_upgrade import upgrade as up

        with tempfile.TemporaryDirectory() as root:
            trial = os.path.join(root, "trial")
            a = types.SimpleNamespace(store=root, trial_setting=trial)
            up.write_trial(a, "j773g", "u" * 64, bundle_path=root)
            self.assertTrue(os.path.exists(trial))
            with mock.patch.object(os.path, "isdir", lambda p: True if p == "/run/systemd/system" else os.path.exists(p)), \
                 mock.patch.object(up, "tool", lambda name: "/usr/libexec/speakerguardd/speakerguardd-gate"), \
                 mock.patch.object(up.shutil, "which", lambda name: "/usr/bin/systemd-run"), \
                 mock.patch.object(up, "v2_unit", lambda: "speakerguardd-v2.service"), \
                 mock.patch.object(up, "run", lambda cmd, **kw: types.SimpleNamespace(returncode=1, stdout="", stderr="SELinux denied")):
                with self.assertRaises(up.Refused):
                    up._arm_prep_watcher(a, "j773g", "u" * 64, trial, root, "dual")
            self.assertFalse(os.path.exists(trial))
