#!/usr/bin/python3 -I
# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Aurora Silicon Contributors
"""remotezip: random access to the members of a zip on an HTTPS server
(Apple's IPSW CDN) through HTTP range requests, so a reader can take a few
megabytes out of a 19 GB IPSW without downloading it.

    remotezip.py URL list
"""
import http.client
import re
import struct
import sys
import urllib.error
import urllib.request
import zlib

UA = "aurora-firmware/1"


class RemoteZipError(Exception):
    pass


class RemoteZipUnavailable(RemoteZipError):
    """A range could not be transferred completely."""


def _header(headers, name):
    if headers is None:
        return None
    val = headers.get(name)
    if val is not None:
        return val
    low = name.lower()
    for k, v in headers.items():
        if k.lower() == low:
            return v
    return None


def _accepts_bytes(header):
    """Return True if Accept-Ranges advertises bytes, False if it excludes
    bytes (e.g. 'none'), or None if the header is absent/empty."""
    if not header:
        return None
    units = {u.strip().lower() for u in header.split(",") if u.strip()}
    if not units:
        return None
    return "none" not in units and "bytes" in units


_CONTENT_RANGE_RE = re.compile(r"bytes ([0-9]+)-([0-9]+)/([0-9]+)\Z", re.ASCII | re.IGNORECASE)


def _content_range_matches(header, lo, hi, total):
    """Return True if Content-Range (RFC 9110 §14.4) numerically matches
    bytes lo-hi/total with valid non-negative ASCII decimal fields."""
    if not isinstance(header, str):
        return False
    m = _CONTENT_RANGE_RE.match(header.strip(" \t"))
    if m is None:
        return False
    try:
        start, end, length = (int(g) for g in m.groups())
    except ValueError:
        return False
    return 0 <= start <= end < length and (start, end, length) == (lo, hi, total)


class RemoteFile:
    """A read-only, range-fetched file with a small block cache."""

    BLOCK = 1 << 20

    def __init__(self, url, timeout=60):
        self.url, self.timeout = url, timeout
        self.cache = {}
        self.fetched = 0
        req = urllib.request.Request(url, method="HEAD", headers={"User-Agent": UA})
        with urllib.request.urlopen(req, timeout=timeout) as r:
            cl = _header(r.headers, "Content-Length")
            if cl is None:
                raise RemoteZipError("missing Content-Length")
            try:
                self.size = int(cl)
            except ValueError as e:
                raise RemoteZipError("invalid Content-Length") from e
            if self.size < 0:
                raise RemoteZipError("invalid Content-Length")
            accepts = _accepts_bytes(_header(r.headers, "Accept-Ranges"))
        if accepts is False:
            raise RemoteZipError("the server does not serve byte ranges")
        if accepts is None:
            self._probe_ranges()

    def _probe_ranges(self):
        if self.size <= 0:
            raise RemoteZipError("the server does not serve byte ranges")
        req = urllib.request.Request(
            self.url,
            headers={"User-Agent": UA, "Range": "bytes=0-0", "Accept-Encoding": "identity"},
        )
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as r:
                status = getattr(r, "status", None)
                headers = getattr(r, "headers", None)
                cr = _header(headers, "Content-Range")
                ce = (_header(headers, "Content-Encoding") or "identity").strip().lower()
                if status != 206 or not _content_range_matches(cr, 0, 0, self.size) or ce != "identity":
                    raise RemoteZipError("the server does not serve byte ranges")
                data = r.read(2)
        except urllib.error.HTTPError as e:
            if e.code == 416:
                e.close()
                raise RemoteZipError("the server does not serve byte ranges") from e
            raise
        except http.client.IncompleteRead as e:
            raise RemoteZipUnavailable(f"range probe failed: {e}") from e
        if len(data) == 0:
            raise RemoteZipUnavailable("short range response")
        if len(data) != 1:
            raise RemoteZipError("the server does not serve byte ranges")
        self.fetched += 1

    def _block(self, i):
        if i not in self.cache:
            lo = i * self.BLOCK
            hi = min(self.size, lo + self.BLOCK) - 1
            want = hi - lo + 1
            req = urllib.request.Request(
                self.url,
                headers={"User-Agent": UA, "Range": f"bytes={lo}-{hi}", "Accept-Encoding": "identity"},
            )
            for attempt in range(4):
                try:
                    with urllib.request.urlopen(req, timeout=self.timeout) as r:
                        status = getattr(r, "status", None)
                        if status is not None:
                            headers = getattr(r, "headers", None)
                            cr = _header(headers, "Content-Range")
                            ce = (_header(headers, "Content-Encoding") or "identity").strip().lower()
                            if status != 206 or not _content_range_matches(cr, lo, hi, self.size) or ce != "identity":
                                raise RemoteZipError("the server does not serve byte ranges")
                        data = r.read(want + 1)
                    if len(data) < want:
                        raise RemoteZipUnavailable("short range response")
                    if len(data) != want:
                        raise RemoteZipError("the server does not serve byte ranges")
                    break
                except (OSError, http.client.IncompleteRead, RemoteZipUnavailable) as e:
                    if attempt == 3:
                        raise RemoteZipUnavailable(f"range fetch failed: {e}") from e
            self.fetched += len(data)
            if len(self.cache) > 512:
                self.cache.clear()
            self.cache[i] = data
        return self.cache[i]

    def pread(self, n, off):
        if off < 0 or off + n > self.size:
            raise RemoteZipError("read past the end")
        out = bytearray()
        while n:
            i, o = divmod(off, self.BLOCK)
            b = self._block(i)[o:o + n]
            out += b
            off += len(b)
            n -= len(b)
        return bytes(out)


class Member:
    def __init__(self, z, name, method, csize, usize, local_off):
        self.z, self.name, self.method = z, name, method
        self.csize, self.usize, self.local_off = csize, usize, local_off
        self._data_off = None

    @property
    def data_off(self):
        if self._data_off is None:
            h = self.z.f.pread(30, self.local_off)
            if h[:4] != b"PK\x03\x04":
                raise RemoteZipError(f"{self.name}: no local header")
            nl, xl = struct.unpack_from("<HH", h, 26)
            self._data_off = self.local_off + 30 + nl + xl
        return self._data_off

    def pread(self, n, off):
        """Random access; stored members only."""
        if self.method != 0:
            raise RemoteZipError(f"{self.name}: compressed member, no random access")
        if off + n > self.usize:
            raise RemoteZipError("read past the member's end")
        return self.z.f.pread(n, self.data_off + off)

    def read(self, limit=64 << 20):
        if self.usize > limit:
            raise RemoteZipError(f"{self.name}: {self.usize} bytes is over the limit")
        raw = self.z.f.pread(self.csize, self.data_off)
        if self.method == 0:
            return raw
        if self.method == 8:
            return zlib.decompress(raw, -15)
        raise RemoteZipError(f"{self.name}: compression method {self.method}")


class RemoteZip:
    def __init__(self, url):
        self.f = RemoteFile(url)
        tail_n = min(self.f.size, 1 << 16)
        tail = self.f.pread(tail_n, self.f.size - tail_n)
        e = tail.rfind(b"PK\x05\x06")
        if e < 0:
            raise RemoteZipError("no end of central directory")
        cd_n, cd_size, cd_off = struct.unpack_from("<HII", tail, e + 10)
        if cd_off == 0xFFFFFFFF or cd_n == 0xFFFF:
            loc = tail.rfind(b"PK\x06\x07")
            z64_off = struct.unpack_from("<Q", tail, loc + 8)[0]
            z = self.f.pread(56, z64_off)
            cd_n, cd_size, cd_off = struct.unpack_from("<QQQ", z, 32)
        cd = self.f.pread(cd_size, cd_off)
        self.members = {}
        p = 0
        for _ in range(cd_n):
            if cd[p:p + 4] != b"PK\x01\x02":
                raise RemoteZipError("bad central directory")
            method = struct.unpack_from("<H", cd, p + 10)[0]
            csize, usize = struct.unpack_from("<II", cd, p + 20)
            nl, xl, cl = struct.unpack_from("<HHH", cd, p + 28)
            off = struct.unpack_from("<I", cd, p + 42)[0]
            name = cd[p + 46:p + 46 + nl].decode("utf-8", "replace")
            x = cd[p + 46 + nl:p + 46 + nl + xl]
            q = 0
            while q + 4 <= len(x):
                hid, hl = struct.unpack_from("<HH", x, q)
                if hid == 1:
                    vals = list(struct.unpack_from(f"<{hl // 8}Q", x, q + 4))
                    if usize == 0xFFFFFFFF:
                        usize = vals.pop(0)
                    if csize == 0xFFFFFFFF:
                        csize = vals.pop(0)
                    if off == 0xFFFFFFFF:
                        off = vals.pop(0)
                q += 4 + hl
            self.members[name] = Member(self, name, method, csize, usize, off)
            p += 46 + nl + xl + cl


if __name__ == "__main__":
    z = RemoteZip(sys.argv[1])
    for m in sorted(z.members.values(), key=lambda m: -m.usize)[:40]:
        print(f"{m.usize:>14} m{m.method} {m.name}")
    print("fetched", z.f.fetched, "bytes")
