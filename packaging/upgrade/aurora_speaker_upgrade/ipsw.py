# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Aurora Silicon Contributors
"""The one source of this Mac's per-model speaker tuning: Apple's macOS
restore image (IPSW) of the pinned release, read by HTTP ranges without
downloading it.

The pin (share/restore-images.json) names the release (macOS 27.2, the
speaker safety stack's) and its restore images in order. The first one
whose BuildManifest carries this Mac's board gives the System volume. The
reading itself is the installer's restore image reader
(asahi_firmware.ipsw with aea_ro, apfs_ro and remotezip, vendored
unchanged), the same code the installer's Linux tools use. On top of it
this module adds only what the speaker tuning needs: the pin, and that the
root file system is an Apple Encrypted Archive, whose every byte is
authenticated against Apple's key, so a mirror (--ipsw) cannot serve an
altered volume under a pinned build. There is no other source: not the
installed macOS, not an older bundle, not another build.
"""
import http.client
import json
import os
import plistlib
import socket
import urllib.request

from .asahi_firmware import aea_ro, apfs_ro, remotezip
from .asahi_firmware import ipsw as reader

CATALOG = "/usr/share/aurora-speaker-upgrade/restore-images.json"
IpswError = reader.IpswError
IpswUnavailable = reader.IpswUnavailable

# Every block is a connection of its own, and urllib tries a server's
# addresses in order, each for the whole read timeout: with IPv6 up but dead,
# each block first waited a minute or two. So an address gets this long to
# connect, and once one did not answer, its whole family (IPv6 or IPv4) goes
# last: Apple's names give other addresses at every lookup.
CONNECT_S = 10
_HTTPSHandler = urllib.request.HTTPSHandler
_silent = set()


def connect(address, timeout=None, source_address=None, *, tell=None):
    """socket.create_connection() for urllib, with the order above."""
    host, port = address
    found = socket.getaddrinfo(host, port, 0, socket.SOCK_STREAM)
    error = OSError(f"{host} has no address")
    while found:
        family, kind, proto, _, to = found.pop(min(range(len(found)), key=lambda i: found[i][0] in _silent))
        s = None
        try:
            s = socket.socket(family, kind, proto)
            s.settimeout(CONNECT_S if not isinstance(timeout, (int, float)) else min(CONNECT_S, timeout))
            if source_address:
                s.bind(source_address)
            s.connect(to)
            s.settimeout(timeout if isinstance(timeout, (int, float)) else None)
            _silent.discard(family)
            return s
        except OSError as e:
            error = e
            if s is not None:
                s.close()
            if family not in _silent and tell:
                tell(f"{host} does not answer at {to[0]} ({e}); "
                     f"{'IPv6' if family == socket.AF_INET6 else 'IPv4'} goes last from now on")
            _silent.add(family)
    raise error


def use_connect(tell=None):
    """Every urllib request of this process connects through connect()."""
    class Connection(http.client.HTTPSConnection):
        def __init__(self, *args, **kw):
            super().__init__(*args, **kw)
            self._create_connection = lambda *a, **k: connect(*a, tell=tell, **k)

    class Handler(_HTTPSHandler):
        def https_open(self, req):
            return self.do_open(Connection, req, context=self._context)

    # build_opener() takes the class from there: the reader's plain urlopen()
    # and its key request, which has an opener of its own, both get it.
    urllib.request.HTTPSHandler = Handler
    urllib.request.install_opener(None)


def _pin_entries(paths=None):
    """(release, [(build, url, version)]) from the packaged pin (or,
    uninstalled, the one beside this package). An entry may set its own
    'macos' version (e.g. a point release like 27.2.1); omitted uses release."""
    if paths is None:
        here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        paths = (CATALOG, os.path.join(here, "share", "restore-images.json"))
    for path in paths:
        try:
            with open(path) as f:
                doc = json.load(f)
        except (OSError, ValueError):
            continue
        images = doc.get("restore_images")
        release = doc.get("macos")
        if not isinstance(release, str) or not isinstance(images, list) or not images:
            raise IpswError(f"{path}: malformed restore image pin")
        out = []
        for i in images:
            ver = i.get("macos", release) if isinstance(i, dict) else None
            if not (isinstance(i, dict) and isinstance(i.get("build"), str)
                    and isinstance(ver, str)
                    and isinstance(i.get("url"), str) and i["url"].startswith("https://")):
                raise IpswError(f"{path}: malformed restore image pin entry")
            out.append((i["build"], i["url"], ver))
        return release, out
    raise IpswError("no restore image pin is installed (restore-images.json)")


def pin(paths=None):
    """(release, [(build, url)]) from the packaged pin (or, uninstalled, the
    one beside this package)."""
    release, entries = _pin_entries(paths)
    return release, [(b, u) for b, u, _ in entries]


def mirror_build(url, open_zip=remotezip.RemoteZip):
    """The build a mirror (--ipsw) serves, from its BuildManifest."""
    try:
        m = open_zip(url).members.get("BuildManifest.plist")
        if m is None or m.usize > reader.MAX_MANIFEST:
            raise IpswError("the restore image has no usable BuildManifest")
        return plistlib.loads(m.read(reader.MAX_MANIFEST)).get("ProductBuildVersion")
    except (remotezip.RemoteZipUnavailable, OSError) as e:
        raise IpswUnavailable(f"restore image {url}: {e}") from None
    except (remotezip.RemoteZipError, ValueError) as e:
        raise IpswError(f"restore image {url}: {e}") from None


def _resolve(images, url, open_zip):
    if images is None:
        release, entries = _pin_entries()
    else:
        release, raw = images
        entries = [(e[0], e[1], e[2] if len(e) > 2 else release) for e in raw]
    by_build = {b: v for b, _, v in entries}
    builds = [b for b, _, _ in entries]
    if url:
        got = mirror_build(url, open_zip)
        if got not in by_build:
            raise IpswError(f"the restore image is macOS {got}, not a pinned macOS {release} build "
                            f"({', '.join(builds)})")
        return release, [(got, url, by_build[got])]
    return release, entries


def find(board, images=None, url=None, open_zip=remotezip.RemoteZip, preferred_build=None):
    """(build, url, member) of the pinned image for a board. url (--ipsw,
    e.g. a mirror) replaces the addresses, never the pin: its build must
    still be a pinned one. Only an Apple Encrypted Archive is accepted."""
    release, entries = _resolve(images, url, open_zip)
    build, u, member = reader.find(board, entries, release, open_zip,
                                   preferred_build=None if url else preferred_build)
    if not member.endswith(".aea"):
        raise IpswError(f"the macOS {build} root file system {member} is not an Apple Encrypted Archive")
    return build, u, member


def open_system(board, images=None, url=None, open_zip=remotezip.RemoteZip, preferred_build=None):
    """(System volume, range fetcher, build, url) of the pinned restore image
    for a board (j413). The shared reader finds the board's image and opens
    exactly the member it checked (require_aea): one BuildManifest fetch
    decides both, so nothing but an Apple Encrypted Archive is ever opened."""
    release, entries = _resolve(images, url, open_zip)
    return reader.open_system(board, entries, release, open_zip,
                              require_aea=True,
                              preferred_build=None if url else preferred_build)
