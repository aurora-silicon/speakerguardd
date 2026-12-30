# SPDX-License-Identifier: MIT
"""The pinned restore image is the only source of per-model tuning; only
unit.py reads the Mac. Synthetic data only, no network, no hardware."""
import contextlib
import http.client
import http.server
import io
import json
import os
import pathlib
import plistlib
import struct
import sys
import tempfile
import threading
import types
import unittest
import urllib.error
import zipfile
from unittest import mock

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from aurora_speaker_upgrade import collect, ipsw, unit, upgrade as up  # noqa: E402
from aurora_speaker_upgrade.asahi_firmware import audio_tuning as at, lsm2_fill  # noqa: E402

PIN = ("27.2", [("26B123", "https://example.invalid/a.ipsw"), ("26B8125", "https://example.invalid/b.ipsw")])


def setUpModule():
    # The images here are fakes: no test needs a real liblzfse.
    from aurora_speaker_upgrade import upgrade
    p = mock.patch.object(upgrade.aea_ro, "have_lzfse", return_value=True)
    p.start()
    unittest.addModuleCleanup(p.stop)


def manifest(build, boards, version="27.2", ext=".dmg.aea"):
    return plistlib.dumps({"ProductBuildVersion": build, "ProductVersion": version, "BuildIdentities": [
        {"Info": {"DeviceClass": f"{b}ap"}, "Manifest": {"OS": {"Info": {"Path": f"{build}-{b}{ext}"}}}}
        for b in boards]})


def zips(table):
    """open_zip stand-in: url -> a zip with that BuildManifest."""
    def open_zip(url):
        data = table[url]
        member = types.SimpleNamespace(usize=len(data), read=lambda n: data)
        return types.SimpleNamespace(members={"BuildManifest.plist": member})
    return open_zip


class Pin(unittest.TestCase):
    def test_the_shipped_pin(self):
        release, images = ipsw.pin(paths=[str(pathlib.Path(__file__).resolve().parents[1]
                                              / "share" / "restore-images.json")])
        self.assertEqual(release, "27.2")
        self.assertEqual([b for b, _ in images], ["26B123", "26B131", "26B7124", "26B8125"])
        self.assertTrue(all(u.startswith("https://updates.cdn-apple.com/") for _, u in images))

    def test_malformed_or_missing_pin_refuses(self):
        with tempfile.TemporaryDirectory() as t:
            p = os.path.join(t, "p.json")
            with self.assertRaises(ipsw.IpswError):
                ipsw.pin(paths=[p])
            for doc in ({"macos": "27.2", "restore_images": []},
                        {"macos": "27.2", "restore_images": [{"build": "26B123", "url": "http://x"}]},
                        {"restore_images": [{"build": "26B123", "url": "https://x"}]}):
                with open(p, "w") as f:
                    json.dump(doc, f)
                with self.assertRaises(ipsw.IpswError):
                    ipsw.pin(paths=[p])

    def test_first_pinned_image_carrying_the_board(self):
        oz = zips({"https://example.invalid/a.ipsw": manifest("26B123", ["j473", "j413"]),
                   "https://example.invalid/b.ipsw": manifest("26B8125", ["k114c"])})
        self.assertEqual(ipsw.find("j473", PIN, open_zip=oz)[:2], ("26B123", "https://example.invalid/a.ipsw"))
        self.assertEqual(ipsw.find("k114c", PIN, open_zip=oz)[0], "26B8125")
        with self.assertRaises(ipsw.IpswError) as e:
            ipsw.find("j999", PIN, open_zip=oz)
        self.assertIn("carries board j999", str(e.exception))

    def test_preferred_build_orders_matching_pinned_image_first(self):
        pin3 = ("27.2", [
            ("26B123", "https://example.invalid/123.ipsw"),
            ("26B131", "https://example.invalid/131.ipsw", "27.2.1"),
            ("26B8125", "https://example.invalid/8125.ipsw"),
        ])
        oz = zips({
            "https://example.invalid/123.ipsw": manifest("26B123", ["j713"], version="27.2"),
            "https://example.invalid/131.ipsw": manifest("26B131", ["j713"], version="27.2.1"),
            "https://example.invalid/8125.ipsw": manifest("26B8125", ["k114c"], version="27.2"),
        })
        self.assertEqual(ipsw.find("j713", pin3, open_zip=oz)[0], "26B123")
        self.assertEqual(ipsw.find("j713", pin3, open_zip=oz, preferred_build="26B131")[0], "26B131")
        # Unpinned preferred_build is ignored and never overrides the pin.
        self.assertEqual(ipsw.find("j713", pin3, open_zip=oz, preferred_build="26B999")[0], "26B123")
        # Per-entry version mismatch still refuses.
        bad = zips({"https://example.invalid/131.ipsw": manifest("26B131", ["j713"], version="27.2")})
        with self.assertRaises(ipsw.IpswError):
            ipsw.find("j713", pin3, open_zip=bad, preferred_build="26B131")

    def test_an_image_that_is_not_its_pinned_build_refuses(self):
        oz = zips({"https://example.invalid/a.ipsw": manifest("26B131", ["j473"]),
                   "https://example.invalid/b.ipsw": manifest("26B8125", ["j473"])})
        with self.assertRaises(ipsw.IpswError):
            ipsw.find("j473", PIN, open_zip=oz)

    def test_a_mirror_must_serve_a_pinned_build(self):
        oz = zips({"https://mirror.invalid/x.ipsw": manifest("25G83", ["j473"]),
                   "https://mirror.invalid/y.ipsw": manifest("26B123", ["j473"])})
        with self.assertRaises(ipsw.IpswError):
            ipsw.find("j473", PIN, url="https://mirror.invalid/x.ipsw", open_zip=oz)
        self.assertEqual(ipsw.find("j473", PIN, url="https://mirror.invalid/y.ipsw", open_zip=oz)[0], "26B123")

    def test_an_unreachable_image_is_unavailable_and_no_other_source_is_tried(self):
        tried = []

        def oz(url):
            tried.append(url)
            raise OSError("offline")
        with self.assertRaises(ipsw.IpswUnavailable):
            ipsw.find("j473", PIN, open_zip=oz)
        self.assertEqual(tried, ["https://example.invalid/a.ipsw"])

    def test_only_an_apple_encrypted_archive_is_read(self):
        oz = zips({"https://m.invalid/x.ipsw": manifest("26B123", ["j473"], ext=".dmg")})
        with mock.patch.object(ipsw.aea_ro, "open_member") as om, \
                mock.patch.object(ipsw.reader, "_open") as opened:
            with self.assertRaisesRegex(ipsw.IpswError, "not an Apple Encrypted Archive"):
                ipsw.open_system("j473", PIN, url="https://m.invalid/x.ipsw", open_zip=oz)
        om.assert_not_called()
        opened.assert_not_called()

    def test_a_manifest_that_changes_after_the_check_opens_nothing_else(self):
        """A mirror serving an AEA manifest first and a plain one later: only
        the checked .aea member is ever opened."""
        served = [manifest("26B123", ["j473"]), manifest("26B123", ["j473"]),
                  manifest("26B123", ["j473"], ext=".dmg")]
        fetches = []

        def oz(url):
            data = served[min(len(fetches), len(served) - 1)]
            fetches.append(url)
            return types.SimpleNamespace(members={"BuildManifest.plist": types.SimpleNamespace(
                usize=len(data), read=lambda n: data)})
        opened = []
        with mock.patch.object(ipsw.reader, "_open",
                               side_effect=lambda *a: opened.append(a[3]) or ("vol", None, a[1], a[2])):
            ipsw.open_system("j473", PIN, url="https://m.invalid/x.ipsw", open_zip=oz)
            fetches.clear()
            ipsw.open_system("j473", PIN, open_zip=oz)
        self.assertTrue(opened)
        self.assertTrue(all(m.endswith(".aea") for m in opened), opened)

    def test_the_reader_is_the_installers(self):
        from aurora_speaker_upgrade import asahi_firmware
        self.assertIs(ipsw.reader, asahi_firmware.ipsw)
        self.assertIs(ipsw.IpswUnavailable, asahi_firmware.ipsw.IpswUnavailable)
        here = pathlib.Path(__file__).resolve().parents[1] / "aurora_speaker_upgrade"
        for name in ("aea_ro.py", "apfs_ro.py", "remotezip.py"):
            self.assertFalse((here / name).exists(), f"a second copy of {name}")


class CheckAcquisition(unittest.TestCase):
    def test_dry_run_distinguishes_an_unreachable_image_from_a_refusal(self):
        ident = types.SimpleNamespace(board="j473", acoustic=12, matches_dt=lambda: True)
        for error, code, result in (
                (ipsw.IpswUnavailable("offline"), up.EXIT_RETRY, "cannot-run"),
                (ipsw.IpswError("wrong build"), up.EXIT_REFUSED, "refused")):
            with self.subTest(error=error), tempfile.TemporaryDirectory() as d:
                a = types.SimpleNamespace(adt=None, chosen=None, installer_dirs=[], ipsw=None,
                                          scratch=d, json=os.path.join(d, "check.json"))
                with mock.patch.object(collect, "Identity", return_value=ident), \
                        mock.patch.object(up, "interface_mode", return_value=("v2-only", "card")), \
                        mock.patch.object(up, "speaker_id_source", return_value=(None, False, "none")), \
                        mock.patch.object(ipsw, "open_system", side_effect=error) as fetch:
                    self.assertEqual(up.cmd_check(a), code)
                fetch.assert_called_once()
                with open(a.json) as f:
                    report = json.load(f)
                self.assertEqual(report["result"], result)
                self.assertIn(str(error), report["reason"])
                self.assertEqual(report["steps"][-1], {"name": "acquire", "result": result,
                                                       "detail": report["reason"]})


class OfflineAtBoot(unittest.TestCase):
    """No network at boot is not an answer: no refusal record, so a later
    boot (with Wi-Fi up) tries again. The image's own answers still refuse
    and are recorded."""

    def run_boot(self):
        with tempfile.TemporaryDirectory() as d:
            ident = types.SimpleNamespace(unit="u" * 64, board="j473", acoustic=12, matches_dt=lambda: True)
            a = types.SimpleNamespace(store=d, adt=None, at_boot=True, chosen=None, installer_dirs=[],
                                      scratch=os.path.join(d, "scratch"), ipsw=None, no_switch=False,
                                      seat_pending=os.path.join(d, "run", "seat-pending"),
                                      notice=os.path.join(d, "run", "motd.d", "notice"),
                                      desktop_notice=os.path.join(d, "run", "aurora-speaker-notice"))
            with mock.patch.object(up.collect, "Identity", return_value=ident), \
                    mock.patch.object(up, "interface_mode", return_value=("v2-only", "card")), \
                    mock.patch.object(up, "card_identity", return_value="card"), \
                    mock.patch.object(up, "playback_proof", return_value=True), \
                    mock.patch.object(up, "speaker_id_source", return_value=(None, False, "none")), \
                    mock.patch.object(up, "v2_owns_speakers", return_value=False), \
                    mock.patch.object(up, "NET_WAIT_S", 0), \
                    mock.patch.object(up.Store, "ensure", lambda self: os.makedirs(self.root, exist_ok=True)), \
                    mock.patch.object(up, "say"):
                try:
                    up.cmd_run(a)
                    outcome = "ok"
                except up.Retry:
                    outcome = "retry"
                except up.Refused:
                    outcome = "refused"
            return outcome, os.path.exists(os.path.join(d, "refused.json"))

    def test_unreachable_is_retry_without_a_record(self):
        with mock.patch.object(ipsw, "open_system", side_effect=ipsw.IpswUnavailable("no route to host")):
            self.assertEqual(self.run_boot(), ("retry", False))

    def test_an_answer_of_the_image_is_recorded(self):
        with mock.patch.object(ipsw, "open_system", side_effect=ipsw.IpswError("no pinned image carries board j473")):
            self.assertEqual(self.run_boot(), ("refused", True))

    def test_incomplete_zip_range_retries_without_a_record(self):
        def open_url(request, **kwargs):
            if request.get_method() == "HEAD":
                response = io.BytesIO()
                response.headers = {"Content-Length": "400", "Accept-Ranges": "bytes"}
                return response
            if reported_by_http:
                raise http.client.IncompleteRead(bytes(399), 1)
            return io.BytesIO(bytes(399))

        for reported_by_http in (False, True):
            with self.subTest(reported_by_http=reported_by_http), \
                    mock.patch.object(ipsw, "pin", return_value=PIN), \
                    mock.patch.object(ipsw.remotezip.urllib.request, "urlopen", side_effect=open_url) as fetch:
                self.assertEqual(self.run_boot(), ("retry", False))
                self.assertEqual(fetch.call_count, 5)  # One HEAD and four range attempts.

    def test_a_drop_while_staging_is_retry(self):
        vol = object()
        with tempfile.TemporaryDirectory() as d:
            a = types.SimpleNamespace(ipsw=None)
            ident = types.SimpleNamespace(board="j473", acoustic=12)
            rng = types.SimpleNamespace(fetched=0)
            with mock.patch.object(up.ipsw, "open_system", return_value=(vol, rng, "26B123", "https://x/y.ipsw")), \
                    mock.patch.object(up.collect, "stage", side_effect=up.aea_ro.AeaUnavailable("range fetch failed")), \
                    mock.patch.object(up, "say"):
                with self.assertRaises(up.Retry):
                    up.from_ipsw(ident, a, None, False, d)


class NoMachineRoutes(unittest.TestCase):
    def test_the_installed_macos_readers_are_gone(self):
        for name in ("system_volumes", "apfs_partitions", "preboot_build", "installer_bundle", "build_key"):
            self.assertFalse(hasattr(collect, name), name)
        for name in ("route0", "route1", "route2", "route3", "build_hint", "GUIDE", "with_fill"):
            self.assertFalse(hasattr(up, name), name)
        for name in ("installer_fill", "installer_fill_build"):
            self.assertFalse(hasattr(unit, name), name)

    def test_the_old_route_options_are_refused(self):
        for argv in (["--route", "1"], ["--collection", "x.tar.gz"], ["--macos-build", "26B131"],
                     ["--device", "/dev/nvme0n1p2"], ["guide"]):
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                up.main(argv)

    def test_an_ipsw_failure_refuses(self):
        with tempfile.TemporaryDirectory() as d:
            a = types.SimpleNamespace(chosen=None, installer_dirs=[], scratch=d, ipsw=None)
            ident = types.SimpleNamespace(unit="u" * 64, board="j473", acoustic=12)
            with mock.patch.object(up, "speaker_id_source", return_value=(None, False, "none")), \
                    mock.patch.object(up.ipsw, "open_system", side_effect=ipsw.IpswError("offline")), \
                    mock.patch.object(up, "say"):
                with self.assertRaises(up.Refused) as e:
                    up.acquire(ident, a)
        self.assertIn("offline", str(e.exception))


def short_bundle(unit_id="u" * 64, build="26B123"):
    ids = sorted(lsm2_fill.base_ids())[58:]
    state = struct.pack(">III", 0, 0, len(ids)) + b"".join(struct.pack(">If", i, n / 17) for n, i in enumerate(ids))
    strip = {"strips": [{"effects": [{"unit": {"subtype": lsm2_fill.SUBTYPE}, "aupreset": {"data": state}}]}]}
    b = {"AID901/DSP/Strips/generated.austrip": plistlib.dumps(strip)}
    b[at.MANIFEST] = at.encode_manifest({"aid": "AID901", "macos_build": build, "unit_id": unit_id})
    return b


def fill_for(bundle, component, build="26B123", unit_id="u" * 64):
    files = {k: v for k, v in bundle.items() if k != at.MANIFEST}
    missing = sorted(lsm2_fill.base_ids())[:58]

    def readback(path, effect, files):
        return {"unit_version": 1, "component_sha256": component,
                "published": [{"id": i, "name": "", "bits": 0x3f800000} for i in sorted(lsm2_fill.base_ids())]}
    return lsm2_fill.collect(files, "AID901", build, unit_id, readback=readback)


class ReadbackBinding(unittest.TestCase):
    C = "c" * 64

    def test_a_readback_of_the_same_files_and_component_is_attached(self):
        b = short_bundle()
        out = collect.attach_fill(b, fill_for(b, self.C), self.C)
        m = json.loads(out[at.MANIFEST])
        self.assertEqual(m["lsm2_param_fill"]["path"], lsm2_fill.NAME)
        self.assertIn(lsm2_fill.NAME, out)
        self.assertEqual(out["AID901/DSP/Strips/generated.austrip"], b["AID901/DSP/Strips/generated.austrip"])

    def test_another_component_refuses(self):
        b = short_bundle()
        with self.assertRaises(collect.CollectError):
            collect.attach_fill(b, fill_for(b, "d" * 64), self.C)

    def test_other_files_refuse(self):
        b = short_bundle()
        fill = fill_for(b, self.C)
        changed = dict(b)
        changed["AID901/DSP/Strips/other.austrip"] = b"x"
        with self.assertRaises(collect.CollectError):
            collect.attach_fill(changed, fill, self.C)

    def test_another_build_or_unit_refuses(self):
        b = short_bundle()
        with self.assertRaises(collect.CollectError):
            collect.attach_fill(b, fill_for(short_bundle(build="26B131"), self.C, build="26B131"), self.C)
        with self.assertRaises(collect.CollectError):
            collect.attach_fill(b, fill_for(b, self.C, unit_id="v" * 64), self.C)

    def test_acquire_refuses_short_bundle_without_ipsw_fill_even_with_installer_dir(self):
        b = short_bundle()
        fill = fill_for(b, self.C)
        with tempfile.TemporaryDirectory() as d:
            inst = os.path.join(d, "inst")
            os.makedirs(inst)
            with open(os.path.join(inst, at.MANIFEST), "w") as f:
                json.dump({"unit_id": "u" * 64, "aid": "AID901", "lsm2_param_fill": {"path": lsm2_fill.NAME}}, f)
            with open(os.path.join(inst, lsm2_fill.NAME), "wb") as f:
                f.write(fill)
            a = types.SimpleNamespace(chosen=None, installer_dirs=[inst], scratch=os.path.join(d, "s"), ipsw=None)
            ident = types.SimpleNamespace(unit="u" * 64, board="j713", acoustic=901)
            with mock.patch.object(up, "speaker_id_source", return_value=(None, False, "none")), \
                    mock.patch.object(up, "from_ipsw", return_value=(b, {"source": "ipsw"}, self.C)), \
                    mock.patch.object(up, "say"):
                with self.assertRaises(up.Refused):
                    up.acquire(ident, a)


class UnitAllowList(unittest.TestCase):
    def test_speaker_id_sources(self):
        ident = types.SimpleNamespace(unit="u" * 64)
        with tempfile.TemporaryDirectory() as t:
            chosen = os.path.join(t, "spid")
            with open(chosen, "wb") as f:
                f.write(struct.pack(">I", 2))
            self.assertEqual(unit.speaker_id(ident, chosen, [])[:2], (2, True))
            b = os.path.join(t, "b")
            os.makedirs(b)
            with open(os.path.join(b, at.MANIFEST), "w") as f:
                json.dump({"unit_id": "u" * 64, "speaker_id": 5}, f)
            self.assertEqual(unit.speaker_id(ident, os.path.join(t, "none"), [b])[:2], (5, True))
            ident.unit = "x" * 64
            self.assertEqual(unit.speaker_id(ident, os.path.join(t, "none"), [b])[:2], (None, False))

    def test_only_unit_py_opens_machine_paths(self):
        here = pathlib.Path(__file__).resolve().parents[1] / "aurora_speaker_upgrade"
        for p in here.glob("*.py"):
            # unit.py is the allow-list; adt_ro reads the ADT for it.
            if p.name in ("unit.py", "adt_ro.py"):
                continue
            text = p.read_text()
            for needle in ("/proc/device-tree", "/lib/firmware/vendor", "lsblk", "preboot_build",
                           "/dev/nvme", "system_volumes("):
                self.assertFalse(needle in text, f"{p.name} reads {needle}")


class _MockResponse:
    def __init__(self, status=200, headers=None, body=b"", forbid_read=False):
        self.status = status
        self.headers = headers or {}
        self._buf = io.BytesIO(body)
        self._forbid_read = forbid_read
        self.closed = False

    def read(self, n=-1):
        if self._forbid_read:
            raise AssertionError("body read must not happen on non-206 response")
        return self._buf.read(n)

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.closed = True


class RemoteZipRangeProbe(unittest.TestCase):
    URL = "https://updates.cdn-apple.com/2026FallFCS/example/UniversalMac_27.2_26B123_Restore.ipsw"

    def test_missing_accept_ranges_probes_and_reads_manifest_over_http(self):
        buf = io.BytesIO()
        with zipfile.ZipFile(buf, "w") as zf:
            zf.writestr("BuildManifest.plist", manifest("26B123", ["j704"]), compress_type=zipfile.ZIP_STORED)
        data = buf.getvalue()
        requests_seen = []

        class Handler(http.server.BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, fmt, *args):
                pass

            def do_HEAD(self):
                requests_seen.append(("HEAD", self.headers.get("Range")))
                self.send_response(200)
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()

            def do_GET(self):
                rng = self.headers.get("Range")
                requests_seen.append(("GET", rng))
                lo, hi = (int(x) for x in rng.removeprefix("bytes=").split("-"))
                chunk = data[lo:hi + 1]
                self.send_response(206)
                self.send_header("Content-Range", f"bytes {lo}-{hi}/{len(data)}")
                self.send_header("Content-Length", str(len(chunk)))
                self.end_headers()
                self.wfile.write(chunk)

        server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            url = f"http://127.0.0.1:{server.server_address[1]}/UniversalMac_27.2_26B123_Restore.ipsw"
            pin = ("27.2", [("26B123", url)])
            build, got_url, member = ipsw.find("j704", pin)
            self.assertEqual((build, got_url, member), ("26B123", url, "26B123-j704.dmg.aea"))
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=5)
        self.assertEqual(requests_seen[:2], [("HEAD", None), ("GET", "bytes=0-0")])

    def test_missing_accept_ranges_rejects_200_without_reading_body(self):
        probe_resp = _MockResponse(200, {"Content-Length": "400"}, b"x" * 400, forbid_read=True)

        def open_url(request, **kwargs):
            if request.get_method() == "HEAD":
                return _MockResponse(200, {"Content-Length": "400"})
            return probe_resp

        with mock.patch.object(ipsw.remotezip.urllib.request, "urlopen", side_effect=open_url):
            with self.assertRaisesRegex(ipsw.remotezip.RemoteZipError, "does not serve byte ranges"):
                ipsw.remotezip.RemoteFile(self.URL)
        self.assertTrue(probe_resp.closed)

    def test_accept_ranges_none_rejects_without_probing(self):
        calls = []

        def open_url(request, **kwargs):
            calls.append(request.get_method())
            if request.get_method() == "HEAD":
                return _MockResponse(200, {"Content-Length": "400", "Accept-Ranges": "none"})
            return _MockResponse(200, {"Content-Length": "400"}, b"x" * 400, forbid_read=True)

        with mock.patch.object(ipsw.remotezip.urllib.request, "urlopen", side_effect=open_url):
            with self.assertRaisesRegex(ipsw.remotezip.RemoteZipError, "does not serve byte ranges"):
                ipsw.remotezip.RemoteFile(self.URL)
        self.assertEqual(calls, ["HEAD"])

    def test_missing_accept_ranges_rejects_invalid_content_range_or_encoding(self):
        cases = [
            ("missing_cr", _MockResponse(206, {"Content-Length": "1"}, b"a")),
            ("wrong_span", _MockResponse(206, {"Content-Range": "bytes 0-99/400"}, b"a")),
            ("wrong_total", _MockResponse(206, {"Content-Range": "bytes 0-0/999"}, b"a")),
            ("star_total", _MockResponse(206, {"Content-Range": "bytes 0-0/*"}, b"a")),
            ("gzip", _MockResponse(206, {"Content-Range": "bytes 0-0/400", "Content-Encoding": "gzip"}, b"a")),
            ("oversized", _MockResponse(206, {"Content-Range": "bytes 0-0/400"}, b"ab")),
        ]
        for label, probe_resp in cases:
            with self.subTest(label=label):
                def open_url(request, **kwargs):
                    if request.get_method() == "HEAD":
                        return _MockResponse(200, {"Content-Length": "400"})
                    return probe_resp

                with mock.patch.object(ipsw.remotezip.urllib.request, "urlopen", side_effect=open_url):
                    with self.assertRaisesRegex(ipsw.remotezip.RemoteZipError, "does not serve byte ranges"):
                        ipsw.remotezip.RemoteFile(self.URL)
                self.assertTrue(probe_resp.closed)

    def test_probe_transient_failure_retries_at_boot_without_refusal_record(self):
        boot = OfflineAtBoot()
        for label, exc in (
            ("incomplete", http.client.IncompleteRead(b"", 1)),
            ("http_503", urllib.error.HTTPError(self.URL, 503, "Service Unavailable", {}, io.BytesIO())),
            ("short_body", None),
        ):
            with self.subTest(label=label):
                def open_url(request, **kwargs):
                    if request.get_method() == "HEAD":
                        return _MockResponse(200, {"Content-Length": "400"})
                    if exc is not None:
                        raise exc
                    return _MockResponse(206, {"Content-Range": "bytes 0-0/400"}, b"")

                try:
                    with mock.patch.object(ipsw, "pin", return_value=PIN), \
                            mock.patch.object(ipsw.remotezip.urllib.request, "urlopen", side_effect=open_url):
                        self.assertEqual(boot.run_boot(), ("retry", False))
                finally:
                    if isinstance(exc, urllib.error.HTTPError):
                        exc.close()

    def test_content_range_leading_zeros_accepted_over_loopback_and_bounds_enforced(self):
        payload = b"ABCD"
        for send_accept_ranges in (False, True):
            with self.subTest(send_accept_ranges=send_accept_ranges):
                class Handler(http.server.BaseHTTPRequestHandler):
                    protocol_version = "HTTP/1.1"

                    def log_message(self, fmt, *args):
                        pass

                    def do_HEAD(self):
                        self.send_response(200)
                        self.send_header("Content-Length", "0004")
                        if send_accept_ranges:
                            self.send_header("Accept-Ranges", "bytes")
                        self.end_headers()

                    def do_GET(self):
                        rng = self.headers.get("Range")
                        lo, hi = (int(x) for x in rng.removeprefix("bytes=").split("-"))
                        chunk = payload[lo:hi + 1]
                        self.send_response(206)
                        self.send_header("Content-Range", f"bytes {lo:04d}-{hi:04d}/{len(payload):04d}")
                        self.send_header("Content-Length", str(len(chunk)))
                        self.end_headers()
                        self.wfile.write(chunk)

                server = http.server.ThreadingHTTPServer(("127.0.0.1", 0), Handler)
                thread = threading.Thread(target=server.serve_forever, daemon=True)
                thread.start()
                try:
                    url = f"http://127.0.0.1:{server.server_address[1]}/four.bin"
                    rf = ipsw.remotezip.RemoteFile(url)
                    self.assertEqual(rf.size, 4)
                    self.assertEqual(rf.pread(4, 0), payload)
                finally:
                    server.shutdown()
                    server.server_close()
                    thread.join(timeout=5)

        for label, probe_resp in (
            ("leading_zero_wrong_span", _MockResponse(206, {"Content-Range": "bytes 0000-0001/0016"}, b"a")),
            ("leading_zero_end_ge_total", _MockResponse(206, {"Content-Range": "bytes 0000-0016/0016"}, b"a")),
            ("non_digit", _MockResponse(206, {"Content-Range": "bytes a-0/0016"}, b"a")),
            ("leading_zero_oversized_body", _MockResponse(206, {"Content-Range": "bytes 0000-0000/0016"}, b"ab")),
        ):
            with self.subTest(label=label):
                def open_url(request, **kwargs):
                    if request.get_method() == "HEAD":
                        return _MockResponse(200, {"Content-Length": "16"})
                    return probe_resp

                with mock.patch.object(ipsw.remotezip.urllib.request, "urlopen", side_effect=open_url):
                    with self.assertRaisesRegex(ipsw.remotezip.RemoteZipError, "does not serve byte ranges"):
                        ipsw.remotezip.RemoteFile(self.URL)
                self.assertTrue(probe_resp.closed)


if __name__ == "__main__":
    unittest.main()
