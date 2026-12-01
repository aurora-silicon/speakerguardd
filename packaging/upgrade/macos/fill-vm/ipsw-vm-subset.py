#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""ipsw-vm-subset: download only the members of a macOS restore image (IPSW)
that a virtual machine's erase install reads, by HTTP range requests, into a
smaller zip that Virtualization.framework restores from.

    ipsw-vm-subset.py URL OUT.ipsw            download (resumes per member)
    ipsw-vm-subset.py URL --list              sizes only, nothing written
    ipsw-vm-subset.py URL OUT.ipsw --probe    the manifests only (~30 MB), enough for
                                              'fill-vm check' to say whether this Mac can host it

The full UniversalMac image is ~24 GiB; the VM erase install needs ~18 GiB of
it. Every member is checked against the image's own CRC-32. Members are
copied raw (still compressed as in the image), names and contents unchanged.
"""
import os
import plistlib
import struct
import sys
import urllib.request
import zipfile
import zlib

UA = "aurora-fill-vm/1"
VM_BOARD = "vma2macosap"
SMALL = 1 << 20     # also keep every member under 1 MiB (plists, small firmware)
ALWAYS = ("BuildManifest.plist", "Restore.plist", "SystemVersion.plist")


def get(url, lo, hi, timeout=60):
    req = urllib.request.Request(url, headers={"User-Agent": UA, "Range": f"bytes={lo}-{hi}"})
    return urllib.request.urlopen(req, timeout=timeout)


def pread(url, n, off):
    with get(url, off, off + n - 1) as r:
        data = r.read()
    if len(data) != n:
        raise OSError("short range response")
    return data


def directory(url):
    req = urllib.request.Request(url, method="HEAD", headers={"User-Agent": UA})
    with urllib.request.urlopen(req, timeout=60) as r:
        size = int(r.headers["Content-Length"])
    tail_n = min(size, 1 << 16)
    tail = pread(url, tail_n, size - tail_n)
    e = tail.rfind(b"PK\x05\x06")
    cd_n, cd_size, cd_off = struct.unpack_from("<HII", tail, e + 10)
    if cd_off == 0xFFFFFFFF or cd_n == 0xFFFF:
        loc = tail.rfind(b"PK\x06\x07")
        z = pread(url, 56, struct.unpack_from("<Q", tail, loc + 8)[0])
        cd_n, cd_size, cd_off = struct.unpack_from("<QQQ", z, 32)
    cd = pread(url, cd_size, cd_off)
    out, p = {}, 0
    for _ in range(cd_n):
        if cd[p:p + 4] != b"PK\x01\x02":
            raise SystemExit("bad central directory")
        made, = struct.unpack_from("<H", cd, p + 4)
        method, = struct.unpack_from("<H", cd, p + 10)
        crc, csize, usize = struct.unpack_from("<III", cd, p + 16)
        nl, xl, cl = struct.unpack_from("<HHH", cd, p + 28)
        attr, off = struct.unpack_from("<II", cd, p + 38)
        name = cd[p + 46:p + 46 + nl].decode()
        x, q = cd[p + 46 + nl:p + 46 + nl + xl], 0
        while q + 4 <= len(x):
            hid, hl = struct.unpack_from("<HH", x, q)
            if hid == 1:
                vals = list(struct.unpack_from(f"<{hl // 8}Q", x, q + 4))
                if usize == 0xFFFFFFFF: usize = vals.pop(0)
                if csize == 0xFFFFFFFF: csize = vals.pop(0)
                if off == 0xFFFFFFFF: off = vals.pop(0)
            q += 4 + hl
        out[name] = dict(method=method, crc=crc, csize=csize, usize=usize, off=off, made=made, attr=attr)
        p += 46 + nl + xl + cl
    return out


def data_off(url, m):
    h = pread(url, 30, m["off"])
    if h[:4] != b"PK\x03\x04":
        raise SystemExit("no local header")
    nl, xl = struct.unpack_from("<HH", h, 26)
    return m["off"] + 30 + nl + xl


def member_bytes(url, m):
    raw = pread(url, m["csize"], data_off(url, m))
    return raw if m["method"] == 0 else zlib.decompress(raw, -15)


def wanted(url, members):
    bm = plistlib.loads(member_bytes(url, members["BuildManifest.plist"]))
    need = set()
    for ident in bm["BuildIdentities"]:
        info = ident.get("Info", {})
        if info.get("DeviceClass", "").lower() != VM_BOARD or "erase" not in info.get("Variant", "").lower():
            continue
        for v in ident.get("Manifest", {}).values():
            path = v.get("Info", {}).get("Path")
            if path:
                need.add(path)
    if not need:
        raise SystemExit(f"this image has no {VM_BOARD} erase install")
    missing = sorted(p for p in need if p not in members)
    if missing:
        raise SystemExit(f"the manifest names {len(missing)} member(s) the image does not have")
    need |= {n for n in ALWAYS if n in members}
    need |= {n for n in members if n.startswith("BootabilityBundle/") and not n.endswith("/")}
    need |= {n for n, m in members.items() if m["usize"] < SMALL and not n.endswith("/")}
    return sorted(need)


def stream(url, m, sink):
    """Copy a member's raw (still compressed) bytes, resuming after a drop;
    returns the CRC-32 of its contents."""
    start = data_off(url, m)
    end = start + m["csize"] - 1
    crc, got, tries = 0, 0, 0
    inflate = zlib.decompressobj(-15) if m["method"] == 8 else None
    if m["method"] not in (0, 8):
        raise SystemExit(f"compression method {m['method']}")
    while got < m["csize"]:
        try:
            with get(url, start + got, end, timeout=120) as r:
                while True:
                    b = r.read(1 << 20)
                    if not b:
                        break
                    sink.write(b)
                    got += len(b)
                    crc = zlib.crc32(inflate.decompress(b) if inflate else b, crc)
        except OSError as e:
            tries += 1
            if tries > 20:
                raise SystemExit(f"download keeps failing: {e}")
            print(f"ipsw-vm-subset: retrying after: {e}", flush=True)
    if inflate:
        crc = zlib.crc32(inflate.flush(), crc)
    return crc


DOS_TIME, DOS_DATE = 0, (46 << 9) | (1 << 5) | 1     # 2026-01-01 00:00


def z64(usize, csize, off=None):
    vals = [usize, csize] + ([] if off is None else [off])
    return struct.pack(f"<HH{len(vals)}Q", 1, 8 * len(vals), *vals)


def main(argv):
    probe = argv[3:] == ["--probe"]
    if len(argv) != 3 and not probe:
        raise SystemExit(__doc__)
    url, out = argv[1], argv[2]
    members = directory(url)
    names = wanted(url, members)
    if probe:
        names = [n for n in ALWAYS if n in members]
    total = sum(members[n]["csize"] for n in names)
    print(f"ipsw-vm-subset: {len(names)} of {len(members)} members, {total / 2**30:.2f} GiB to download "
          f"(full image {sum(m['csize'] for m in members.values()) / 2**30:.2f} GiB)", flush=True)
    if out == "--list":
        return 0
    if os.path.exists(out):
        raise SystemExit(f"{out} exists")
    part = out + ".part"
    central, done = [], 0
    with open(part, "wb") as f:
        for n in names:
            m, name = members[n], n.encode()
            off = f.tell()
            extra = z64(m["usize"], m["csize"])
            f.write(struct.pack("<4sHHHHHIIIHH", b"PK\x03\x04", 45, 0, m["method"], DOS_TIME, DOS_DATE,
                                m["crc"], 0xFFFFFFFF, 0xFFFFFFFF, len(name), len(extra)) + name + extra)
            if stream(url, m, f) != m["crc"]:
                raise SystemExit(f"{n}: CRC-32 differs from the image's")
            cx = z64(m["usize"], m["csize"], off)
            # made-by + external attributes as in the image (symlinks in bundles)
            central.append(struct.pack("<4sHHHHHHIIIHHHHHII", b"PK\x01\x02", (m["made"] & 0xFF00) | 45, 45, 0,
                                       m["method"], DOS_TIME, DOS_DATE, m["crc"], 0xFFFFFFFF, 0xFFFFFFFF,
                                       len(name), len(cx), 0, 0, 0, m["attr"], 0xFFFFFFFF) + name + cx)
            done += m["csize"]
            print(f"ipsw-vm-subset: {done * 100 // total}% {n}", flush=True)
        cd_off = f.tell()
        for c in central:
            f.write(c)
        cd_size = f.tell() - cd_off
        e64 = f.tell()
        f.write(struct.pack("<4sQHHIIQQQQ", b"PK\x06\x06", 44, 45, 45, 0, 0, len(central), len(central),
                            cd_size, cd_off))
        f.write(struct.pack("<4sIQI", b"PK\x06\x07", 0, e64, 1))
        f.write(struct.pack("<4sHHHHIIH", b"PK\x05\x06", 0, 0, 0xFFFF, 0xFFFF, 0xFFFFFFFF, 0xFFFFFFFF, 0))
    with zipfile.ZipFile(part) as z:      # the container parses, names and sizes as the image's
        got = {i.filename: (i.file_size, i.CRC) for i in z.infolist()}
    if got != {n: (members[n]["usize"], members[n]["crc"]) for n in names}:
        raise SystemExit("written zip does not list the image's members")
    os.rename(part, out)
    print(f"ipsw-vm-subset: wrote {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
