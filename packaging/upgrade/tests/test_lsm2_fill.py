# SPDX-License-Identifier: MIT
"""Short-preset routing, entirely synthetic and without hardware access."""
import contextlib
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
from aurora_speaker_upgrade import collect, upgrade as up


def old_bundle(short=True):
    # A generated 963-record subset, not any real Mac's omitted-ID list.
    ids = sorted(collect.lsm2_fill.base_ids())
    if short: ids = ids[58:]
    state = struct.pack(">III", 0, 0, len(ids)) + b"".join(struct.pack(">If", i, n/17) for n, i in enumerate(ids))
    strip = {"strips": [{"effects": [{"unit": {"subtype": collect.lsm2_fill.SUBTYPE},
                                      "aupreset": {"data": state}}]}]}
    return {collect.audio_tuning.MANIFEST: json.dumps({"unit_id": "synthetic", "aid": "AID901"}).encode(),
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
                self.assertIn("pinned build", result["lsm2_fill_next"])
            else:
                self.assertEqual(result["lsm2_fill"], "not required")

    def test_acquire_and_check_refuse_a_short_bundle_without_a_readback(self):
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
                self.assertIn("parameter readback", str(error.exception))
                self.assertIn("has none", str(error.exception))
                self.assertEqual(up.cmd_check(a), up.EXIT_REFUSED)
                self.assertTrue(any("readback" in str(c) for c in say.call_args_list))


def readback(path, effect, files):
    """A synthetic unit that publishes every base ID."""
    ids = sorted(collect.lsm2_fill.base_ids())
    return {"unit_version": 0, "component_sha256": "0" * 64,
            "published": [{"id": i, "name": "", "bits": struct.unpack("<I", struct.pack("<f", 0.25))[0]} for i in ids]}


class LaterReadback(unittest.TestCase):
    """macos/collect-lsm2-fill on the owner's macOS, then --installer-dir on Linux."""

    def macos(self, tunings, out, build="SYN1", pins=("SYN1",)):
        from aurora_speaker_upgrade import macos_fill
        with mock.patch.object(collect.audio_tuning, "probe", return_value=((901).to_bytes(4, "little"), None)), \
             mock.patch.object(collect.audio_tuning, "probe_identity", return_value=("synthetic", "synthetic")), \
             mock.patch.object(collect.audio_tuning, "os_build", return_value=build):
            return macos_fill.collect(out, tunings_root=tunings, readback=readback, pins=list(pins))

    def tree(self, root, short=True):
        strip = old_bundle(short)["AID901/DSP/Strips/generated.austrip"]
        d = os.path.join(root, "AID901", "DSP", "Strips")
        os.makedirs(d)
        with open(os.path.join(d, "generated.austrip"), "wb") as f:
            f.write(strip)
        return root

    def test_readback_taken_later_is_attached_and_kept(self):
        from aurora_speaker_upgrade import macos_fill
        with tempfile.TemporaryDirectory() as tmp:
            tunings, out = self.tree(os.path.join(tmp, "Tunings")), os.path.join(tmp, "fill")
            m = self.macos(tunings, out)
            self.assertEqual(m["aid"], "AID901")
            self.assertEqual(sorted(os.listdir(out)), ["lsm2-param-fill.bin", "manifest.json"])
            self.assertEqual(os.stat(os.path.join(out, "lsm2-param-fill.bin")).st_mode & 0o777, 0o600)
            bundle = old_bundle()
            mf = json.loads(bundle[collect.audio_tuning.MANIFEST])
            mf["macos_build"] = "SYN1"
            bundle[collect.audio_tuning.MANIFEST] = json.dumps(mf).encode()
            identity = types.SimpleNamespace(unit="synthetic", board="synthetic", acoustic=901)
            b, d = up.with_fill(identity, bundle, "0" * 64, [out])
            self.assertEqual(d, out)
            self.assertIn(collect.lsm2_fill.NAME, b)
            # A readback from another AudioDSP component is refused on Linux.
            with self.assertRaises(up.Refused):
                up.with_fill(identity, bundle, "1" * 64, [out])
            store = up.Store(os.path.join(tmp, "store"))
            os.makedirs(store.root)
            store.put_fill(out)
            store.put_fill(out)
            self.assertEqual(up.with_fill(identity, bundle, "0" * 64, [store.fill_dir])[1], store.fill_dir)

    def test_refuses_an_unpinned_macos_and_skips_complete_presets(self):
        from aurora_speaker_upgrade import macos_fill
        with tempfile.TemporaryDirectory() as tmp:
            tunings = self.tree(os.path.join(tmp, "Tunings"))
            with self.assertRaises(macos_fill.FillError):
                self.macos(tunings, os.path.join(tmp, "a"), build="OTHER1")
            self.assertFalse(os.path.exists(os.path.join(tmp, "a")))
            full = self.tree(os.path.join(tmp, "Full"), short=False)
            self.assertIsNone(self.macos(full, os.path.join(tmp, "b")))
            self.assertFalse(os.path.exists(os.path.join(tmp, "b")))

    def test_vm_reads_for_the_host_unit(self):
        """macos/fill-vm: the host writes its identity, a pinned macOS VM
        (no acoustic-id, a serial of its own) reads for that unit."""
        from aurora_speaker_upgrade import macos_fill
        host = "a" * 64
        with tempfile.TemporaryDirectory() as tmp:
            idf = os.path.join(tmp, "identity.json")
            with mock.patch.object(collect.audio_tuning, "probe", return_value=((901).to_bytes(4, "little"), None)), \
                 mock.patch.object(collect.audio_tuning, "probe_identity", return_value=("j999", host)), \
                 mock.patch.object(sys, "platform", "darwin"), contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(macos_fill.main(["--identity-out", idf]), 0)
            self.assertEqual(os.stat(idf).st_mode & 0o777, 0o600)
            ident = macos_fill.read_identity(idf)
            self.assertEqual((ident["acoustic_id"], ident["board"], ident["unit_id"]), (901, "j999", host))
            tunings, out = self.tree(os.path.join(tmp, "Tunings")), os.path.join(tmp, "fill")
            with mock.patch.object(collect.audio_tuning, "probe", return_value=None), \
                 mock.patch.object(collect.audio_tuning, "probe_identity", return_value=("vma2macos", "b" * 64)), \
                 mock.patch.object(collect.audio_tuning, "os_build", return_value="SYN1"):
                m = macos_fill.collect(out, tunings_root=tunings, readback=readback, pins=["SYN1"], identity=ident)
            self.assertEqual((m["unit_id"], m["board"], m["acoustic_id"]), (host, "j999", 901))
            bundle = old_bundle()
            mf = json.loads(bundle[collect.audio_tuning.MANIFEST])
            mf.update(macos_build="SYN1", unit_id=host)
            bundle[collect.audio_tuning.MANIFEST] = json.dumps(mf).encode()
            identity = types.SimpleNamespace(unit=host, board="j999", acoustic=901)
            self.assertEqual(up.with_fill(identity, bundle, "0" * 64, [out])[1], out)
            # Another unit's Linux does not take it.
            other = types.SimpleNamespace(unit="c" * 64, board="j999", acoustic=901)
            mf["unit_id"] = other.unit
            bundle[collect.audio_tuning.MANIFEST] = json.dumps(mf).encode()
            with self.assertRaises(up.Refused):
                up.with_fill(other, bundle, "0" * 64, [out])

    def test_identity_file_is_checked(self):
        from aurora_speaker_upgrade import macos_fill
        with tempfile.TemporaryDirectory() as tmp:
            for bad in ({"kind": "x"}, {"kind": macos_fill.IDENTITY_KIND, "acoustic_id": 37, "board": "j713",
                                        "unit_id": "SERIAL"},
                        {"kind": macos_fill.IDENTITY_KIND, "acoustic_id": "37", "board": "j713", "unit_id": "a" * 64}):
                p = os.path.join(tmp, "i.json")
                with open(p, "w") as f:
                    json.dump(bad, f)
                with self.assertRaises(macos_fill.FillError):
                    macos_fill.read_identity(p)
                os.unlink(p)

    def test_default_dirs_include_the_kept_readback(self):
        with tempfile.TemporaryDirectory() as tmp:
            seen = {}
            def fake(a):
                seen["dirs"] = a.installer_dirs
                return 0
            with mock.patch.object(up, "cmd_status", fake), mock.patch.object(up.os, "geteuid", return_value=0):
                up.main(["status", "--store", tmp])
            self.assertIn(os.path.join(tmp, "lsm2-fill"), seen["dirs"])


if __name__ == "__main__":
    unittest.main()
