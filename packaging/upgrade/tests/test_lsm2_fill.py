# SPDX-License-Identifier: MIT
"""Short-preset routing, entirely synthetic and without hardware access."""
import contextlib
import hashlib
import io
import json
import os
import pathlib
import plistlib
import struct
import sys
import tempfile
import types
import unittest
from unittest import mock
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from aurora_speaker_upgrade import collect, fill_provider, upgrade as up


def setUpModule():
    # The images here are fakes: no test needs a real liblzfse.
    from aurora_speaker_upgrade import upgrade
    p = mock.patch.object(upgrade.aea_ro, "have_lzfse", return_value=True)
    p.start()
    unittest.addModuleCleanup(p.stop)


def old_bundle(short=True, build="26B123", unit_id="u" * 64):
    # A generated 963-record subset, not any real Mac's omitted-ID list.
    ids = sorted(collect.lsm2_fill.base_ids())
    if short: ids = ids[58:]
    state = struct.pack(">III", 0, 0, len(ids)) + b"".join(struct.pack(">If", i, n/17) for n, i in enumerate(ids))
    strip = {"strips": [{"effects": [{"unit": {"subtype": collect.lsm2_fill.SUBTYPE},
                                      "aupreset": {"data": state}}]}]}
    return {collect.audio_tuning.MANIFEST: json.dumps({"unit_id": unit_id, "aid": "AID901",
                                                       "macos_build": build}).encode(),
            "AID901/DSP/Strips/generated.austrip": plistlib.dumps(strip)}


class FillRouting(unittest.TestCase):
    def test_status_names_a_missing_readback_only_when_short(self):
        for short in (True, False):
            bundle = old_bundle(short)
            store = types.SimpleNamespace(state=lambda: {}, read_bundle=lambda: bundle, interface="unused")
            output = io.StringIO()
            with mock.patch.object(up, "Store", return_value=store), \
                 mock.patch.object(up, "interface_mode", return_value=("none", None)), \
                 mock.patch.object(up, "read_text", return_value=None), contextlib.redirect_stdout(output):
                self.assertEqual(up.cmd_status(types.SimpleNamespace(store="unused")), 0)
            result = json.loads(output.getvalue())
            if short:
                self.assertEqual(result["lsm2_fill"], "needed, not present")
                self.assertIn("pinned restore image", result["lsm2_fill_next"])
            else:
                self.assertEqual(result["lsm2_fill"], "not required")

    def test_acquire_and_check_refuse_a_short_bundle_without_ipsw_fill(self):
        with tempfile.TemporaryDirectory() as scratch:
            a = types.SimpleNamespace(chosen="unused", installer_dirs=[], scratch=scratch, ipsw=None,
                                      adt=None, json=None)
            identity = types.SimpleNamespace(unit="synthetic", board="synthetic", acoustic=901,
                                             matches_dt=lambda: True)
            with mock.patch.object(up, "speaker_id_source", return_value=(None, False, "none")), \
                 mock.patch.object(up, "from_ipsw", return_value=(old_bundle(), {"source": "synthetic"}, "0" * 64)), \
                 mock.patch.object(up.collect, "Identity", return_value=identity), \
                 mock.patch.object(up, "interface_mode", return_value=("none", None)), \
                 mock.patch.object(up, "say") as say:
                with self.assertRaises(up.Refused) as error:
                    up.acquire(identity, a)
                self.assertIn("no IPSW lsm2 parameter fill", str(error.exception))
                self.assertEqual(up.cmd_check(a), up.EXIT_REFUSED)
                self.assertTrue(any("IPSW lsm2" in str(c) for c in say.call_args_list))


class LinuxFillProvider(unittest.TestCase):
    COMP = "a" * 64

    def _provider(self, component=None):
        comp = self.COMP if component is None else component

        def read_params(strip_path, effect, files, audiodsp_path, component_sha256):
            self.assertTrue(audiodsp_path.endswith("AudioDSP"))
            self.assertEqual(component_sha256, self.COMP)
            return {
                "unit_version": 0,
                "component_sha256": comp,
                "published": [{"id": i, "name": "", "bits": 0x3F800000}
                              for i in sorted(collect.lsm2_fill.base_ids())],
            }

        return fill_provider.CallableFillProvider(read_params, name="ipsw")

    def test_default_provider_is_ipsw_linux_provider(self):
        self.assertTrue(fill_provider.has_linux_provider())
        self.assertIsInstance(fill_provider.default_provider(), fill_provider.IpswFillProvider)
        self.assertFalse(fill_provider.has_linux_provider(fill_provider.UnavailableFillProvider()))
        with self.assertRaises(fill_provider.FillUnavailable):
            fill_provider.derive(old_bundle(True), "/tmp/AudioDSP", self.COMP,
                                 provider=fill_provider.UnavailableFillProvider())

    def test_full_preset_skips_provider(self):
        called = []
        p = fill_provider.CallableFillProvider(lambda *a: called.append(a))
        self.assertIsNone(fill_provider.derive(old_bundle(False), "/tmp/AudioDSP", self.COMP, provider=p))
        self.assertEqual(called, [])

    def test_derive_validates_and_matches_digest(self):
        b = old_bundle(True)
        fill = fill_provider.derive(b, "/staged/AudioDSP", self.COMP, provider=self._provider())
        self.assertIsNotNone(fill)
        attached = collect.attach_fill(b, fill, self.COMP)
        self.assertIn(collect.lsm2_fill.NAME, attached)
        digest = hashlib.sha256(fill).hexdigest()
        self.assertTrue(fill_provider.digest_matches(fill, digest[:16]))
        self.assertTrue(fill_provider.digest_matches(fill, digest))
        self.assertFalse(fill_provider.digest_matches(fill, "0" * 16))
        self.assertFalse(fill_provider.digest_matches(fill, "not-hex"))

    def test_mismatched_component_refuses(self):
        b = old_bundle(True)
        with self.assertRaises(fill_provider.FillError):
            fill_provider.derive(b, "/staged/AudioDSP", self.COMP, provider=self._provider(component="b" * 64))

    def test_acquire_uses_linux_provider_without_installer_readback(self):
        b = old_bundle(True)
        with tempfile.TemporaryDirectory() as d:
            a = types.SimpleNamespace(chosen=None, installer_dirs=[], scratch=d, ipsw=None,
                                      fill_provider=self._provider())
            ident = types.SimpleNamespace(unit="u" * 64, board="j713", acoustic=901)
            rng = types.SimpleNamespace(fetched=24 << 20)
            with mock.patch.object(up, "speaker_id_source", return_value=(3, True, "chosen")), \
                 mock.patch.object(up.ipsw, "open_system", return_value=(object(), rng, "26B123", "https://x/y.ipsw")) as osys, \
                 mock.patch.object(up.collect, "stage", return_value=1), \
                 mock.patch.object(up.collect, "collect", return_value=(b, "26B123")), \
                 mock.patch.object(up.collect, "component_sha256", return_value=self.COMP), \
                 mock.patch.object(up, "say"):
                out, prov = up.acquire(ident, a)
            self.assertNotIn("preferred_build", osys.call_args.kwargs)
            self.assertIn(collect.lsm2_fill.NAME, out)
            self.assertEqual(prov["lsm2_fill_from"], "ipsw")

    def test_provider_error_refuses(self):
        b = old_bundle(True)
        bad = fill_provider.CallableFillProvider(lambda *a: (_ for _ in ()).throw(fill_provider.FillError("bad table")))
        with tempfile.TemporaryDirectory() as d:
            a = types.SimpleNamespace(chosen=None, installer_dirs=[], scratch=d, ipsw=None,
                                      fill_provider=bad)
            ident = types.SimpleNamespace(unit="u" * 64, board="j713", acoustic=901)
            rng = types.SimpleNamespace(fetched=0)
            with mock.patch.object(up, "speaker_id_source", return_value=(3, True, "chosen")), \
                 mock.patch.object(up.ipsw, "open_system", return_value=(object(), rng, "26B123", "https://x/y.ipsw")), \
                 mock.patch.object(up.collect, "stage", return_value=1), \
                 mock.patch.object(up.collect, "collect", return_value=(b, "26B123")), \
                 mock.patch.object(up.collect, "component_sha256", return_value=self.COMP), \
                 mock.patch.object(up, "say"):
                with self.assertRaises(up.Refused) as err:
                    up.acquire(ident, a)
            self.assertIn("bad table", str(err.exception))

    def test_force_reacquires_even_when_switched_on_record(self):
        manifest = {"unit_id": "U1", "aid": "AID37", "macos_build": "26B123"}
        store = types.SimpleNamespace(state=lambda: {"switched": True}, interface="/x/interface",
                                      read_bundle=lambda: {up.audio_tuning.MANIFEST: json.dumps(manifest)})
        acquired = []
        with mock.patch.object(up, "Store", return_value=store), \
             mock.patch.object(up.collect, "Identity", return_value=types.SimpleNamespace(unit="U1", matches_dt=lambda: True)), \
             mock.patch.object(up, "interface_mode", return_value=("v2-only", "0")), \
             mock.patch.object(up, "card_identity", return_value="AppleJ713"), \
             mock.patch.object(up, "v2_owns_speakers", return_value=True), \
             mock.patch.object(up, "acquire", side_effect=lambda *x: acquired.append(1) or (_ for _ in ()).throw(up.Retry("stop"))):
            a = types.SimpleNamespace(store="/x", adt=None, at_boot=False, force=True)
            with self.assertRaises(up.Retry):
                up._cmd_run(a)
        self.assertEqual(acquired, [1])


if __name__ == "__main__":
    unittest.main()
