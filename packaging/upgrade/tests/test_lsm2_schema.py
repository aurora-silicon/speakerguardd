# SPDX-License-Identifier: MIT
"""Synthetic tests for lsm2_schema structural Mach-O extraction and IpswFillProvider.

Constructs entirely synthetic 64-bit Mach-O slices (both DYLD_CHAINED_PTR_64_OFFSET
and DYLD_CHAINED_PTR_ARM64E_USERLAND24) with no Apple strings, offsets or values.
"""
import hashlib
import json
import os
import pathlib
import plistlib
import struct
import sys
import tempfile
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from aurora_speaker_upgrade import collect, fill_provider, lsm2_schema
from aurora_speaker_upgrade.asahi_firmware import audio_tuning, lsm2_fill


def _grouped_ids(ids):
    """Map an ID set into {scope: {group: [leaf_count]}}."""
    by_scope = {}
    for pid in sorted(ids):
        scope = pid >> 20
        group = (pid >> 10) & 0x3FF
        leaf = pid & 0x3FF
        by_scope.setdefault(scope, {}).setdefault(group, set()).add(leaf)
    out = {}
    for scope, groups in sorted(by_scope.items()):
        max_g = max(groups)
        g_list = []
        for gi in range(max_g + 1):
            leaves = groups.get(gi, set())
            assert leaves == set(range(len(leaves))), f"non-contiguous leaves in ({scope}, {gi})"
            g_list.append(len(leaves))
        out[scope] = g_list
    return out


def _build_slice(
    ids,
    ptr_fmt=lsm2_schema.DYLD_CHAINED_PTR_64_OFFSET,
    label_fn=None,
    val_fn=None,
    pad_before=0,
    duplicate_forest=False,
    use_auth=False,
    multi_start=False,
    include_extras=True,
):
    """Build one synthetic little-endian 64-bit Mach-O slice containing a
    parameter forest covering `ids`."""
    label_fn = label_fn or (lambda pid: f"p_{pid}".encode("ascii"))
    val_fn = val_fn or (lambda pid: struct.unpack("<I", struct.pack("<f", (pid % 97) / 13.0))[0])

    page_size = 4096 if ptr_fmt == lsm2_schema.DYLD_CHAINED_PTR_64_OFFSET else 16384
    stride = 4 if ptr_fmt == lsm2_schema.DYLD_CHAINED_PTR_64_OFFSET else 8

    # Layout:
    # - __TEXT segment at fileoff 0, vmaddr 0x10000: header + load cmds + __cstring
    # - __DATA_CONST segment at fileoff data_off, vmaddr 0x10000 + data_off: __const (+ optional __bss zerofill)
    # - __LINKEDIT segment at fileoff link_off, vmaddr 0x10000 + link_off: LC_DYLD_CHAINED_FIXUPS
    image_base = 0x10000

    # Build __cstring table first.
    cstr_buf = bytearray()
    cstr_offsets = {}

    def intern(b):
        if b not in cstr_offsets:
            cstr_offsets[b] = len(cstr_buf)
            cstr_buf.extend(b + b"\0")
        return cstr_offsets[b]

    grouped = _grouped_ids(ids)
    scopes = sorted(grouped)
    assert scopes == list(range(len(scopes)))

    # Reserve __TEXT header space (4096 bytes) + __cstring.
    cstr_file_off = 4096
    for s in scopes:
        intern(f"s_{s}".encode("ascii"))
        for g, cnt in enumerate(grouped[s]):
            intern(f"g_{s}_{g}".encode("ascii"))
            for l in range(cnt):
                intern(label_fn((s << 20) | (g << 10) | l))
    text_filesize = ((cstr_file_off + len(cstr_buf) + page_size - 1) // page_size) * page_size

    # Build __DATA_CONST,__const payload and track local rebase slots.
    data_file_off = text_filesize
    const_buf = bytearray(pad_before)
    # List of (const_rel_off, target_file_off, kind) where kind in ("rebase", "auth", "high8", "bss", "bind")
    fixups = []

    def alloc(n):
        assert len(const_buf) % 8 == 0
        pos = len(const_buf)
        const_buf.extend(b"\0" * n)
        return pos

    def emit_forest():
        root_offs = []
        for s in scopes:
            g_counts = grouped[s]
            g_arr = alloc(len(g_counts) * 16)
            for gi, lcnt in enumerate(g_counts):
                l_span = alloc(16)
                if lcnt > 0:
                    l_arr = alloc(lcnt * 24)
                    for li in range(lcnt):
                        pid = (s << 20) | (gi << 10) | li
                        lo = l_arr + li * 24
                        fixups.append((lo, cstr_file_off + intern(label_fn(pid)), "auth" if use_auth else "rebase"))
                        bits = val_fn(pid)
                        struct.pack_into("<IIII", const_buf, lo + 8, 1, bits, 0, 0x3F800000)
                    fixups.append((l_span, data_file_off + l_arr, "rebase"))
                    struct.pack_into("<Q", const_buf, l_span + 8, lcnt)
                go = g_arr + gi * 16
                fixups.append((go, cstr_file_off + intern(f"g_{s}_{gi}".encode("ascii")), "rebase"))
                fixups.append((go + 8, data_file_off + l_span, "rebase"))
            g_span = alloc(16)
            fixups.append((g_span, data_file_off + g_arr, "rebase"))
            struct.pack_into("<Q", const_buf, g_span + 8, len(g_counts))
            ro = alloc(16)
            fixups.append((ro, cstr_file_off + intern(f"s_{s}".encode("ascii")), "rebase"))
            fixups.append((ro + 8, data_file_off + g_span, "rebase"))
            root_offs.append(ro)

        add_roots = root_offs[1:]
        add_arr = alloc(len(add_roots) * 8) if add_roots else None
        for i, ro in enumerate(add_roots):
            fixups.append((add_arr + i * 8, data_file_off + ro, "rebase"))
        fo = alloc(24)
        fixups.append((fo, data_file_off + root_offs[0], "rebase"))
        if add_roots:
            fixups.append((fo + 8, data_file_off + add_arr, "rebase"))
            struct.pack_into("<Q", const_buf, fo + 16, len(add_roots))
        return fo

    emit_forest()
    if duplicate_forest:
        emit_forest()

    # Optional non-descriptor fixups in the same segment: tagged high8, zerofill bss, imported bind.
    const_size = len(const_buf)
    data_filesize = ((const_size + page_size - 1) // page_size) * page_size
    data_vmsize = data_filesize + page_size  # extra zerofill page at the end
    bss_target_off = data_file_off + data_filesize + 16  # in zerofill VM range

    if include_extras:
        const_buf.extend(b"\0" * (data_filesize - len(const_buf)))
        # Put extra fixups past const_size (still inside data_filesize) so they don't touch __const.
        extra_off = const_size
        if extra_off + 24 <= data_filesize:
            fixups.append((extra_off, cstr_file_off, "high8"))
            fixups.append((extra_off + 8, bss_target_off, "bss"))
            fixups.append((extra_off + 16, 0, "bind"))
    else:
        const_buf.extend(b"\0" * (data_filesize - len(const_buf)))

    # Encode chained fixups per page.
    by_page = {}
    for rel_off, target_file_off, kind in sorted(fixups):
        by_page.setdefault(rel_off // page_size, []).append((rel_off % page_size, target_file_off, kind))

    page_count = data_filesize // page_size
    page_starts = [lsm2_schema.DYLD_CHAINED_PTR_START_NONE] * page_count
    overflow = []

    def encode_slot(target_off, kind, nxt):
        if ptr_fmt == lsm2_schema.DYLD_CHAINED_PTR_64_OFFSET:
            if kind == "bind":
                return (1 << 63) | ((nxt & 0xFFF) << 51)
            h8 = 0x80 if kind == "high8" else 0
            return ((nxt & 0xFFF) << 51) | (h8 << 36) | (target_off & 0xFFFFFFFFF)
        else:
            if kind == "bind":
                return (1 << 62) | ((nxt & 0x7FF) << 51)
            if kind == "auth":
                return (1 << 63) | ((nxt & 0x7FF) << 51) | (target_off & 0xFFFFFFFF)
            h8 = 0x80 if kind == "high8" else 0
            return ((nxt & 0x7FF) << 51) | (h8 << 43) | (target_off & ((1 << 43) - 1))

    for pi, items in sorted(by_page.items()):
        # Split into 2 chains on page 0 when multi_start=True.
        chains = [items[:1], items[1:]] if (multi_start and pi == 0 and len(items) >= 2) else [items]
        if len(chains) == 1:
            page_starts[pi] = chains[0][0][0]
        else:
            page_starts[pi] = lsm2_schema.DYLD_CHAINED_PTR_START_MULTI | (page_count + len(overflow))
            for ci, ch in enumerate(chains):
                flag = lsm2_schema.DYLD_CHAINED_PTR_START_LAST if ci == len(chains) - 1 else 0
                overflow.append(flag | ch[0][0])
        for ch in chains:
            for idx, (poff, target_off, kind) in enumerate(ch):
                if idx + 1 < len(ch):
                    delta = ch[idx + 1][0] - poff
                    assert delta > 0 and delta % stride == 0
                    nxt = delta // stride
                else:
                    nxt = 0
                struct.pack_into("<Q", const_buf, pi * page_size + poff, encode_slot(target_off, kind, nxt))

    # Build LC_DYLD_CHAINED_FIXUPS payload.
    all_ps = page_starts + overflow
    seg_info = struct.pack("<IHHQIH", 22 + len(all_ps) * 2, page_size, ptr_fmt, data_file_off, 0, page_count)
    seg_info += struct.pack(f"<{len(all_ps)}H", *all_ps)
    # 3 segments: __TEXT (0), __DATA_CONST (1), __LINKEDIT (2).
    starts_in_image = struct.pack("<IIII", 3, 0, 16, 0) + seg_info
    fixups_hdr = struct.pack("<7I", 0, 28, 0, 0, 0, 1, 0)
    linkedit = fixups_hdr + starts_in_image
    link_file_off = data_file_off + data_filesize
    link_filesize = ((len(linkedit) + page_size - 1) // page_size) * page_size
    linkedit = linkedit.ljust(link_filesize, b"\0")

    # Assemble load commands.
    def seg_cmd(name, vmaddr, vmsize, fileoff, filesize, sects):
        cmdsize = 72 + len(sects) * 80
        hdr = struct.pack("<II16sQQQQIIII", lsm2_schema.LC_SEGMENT_64, cmdsize, name,
                          vmaddr, vmsize, fileoff, filesize, 7, 5, len(sects), 0)
        return hdr + b"".join(sects)

    def sect_hdr(sect, seg, addr, size, offset, flags):
        return struct.pack("<16s16sQQIIIIIIII", sect, seg, addr, size, offset, 3, 0, 0, flags, 0, 0, 0)

    cstr_sect = sect_hdr(b"__cstring", b"__TEXT", image_base + cstr_file_off, len(cstr_buf),
                         cstr_file_off, lsm2_schema.S_CSTRING_LITERALS)
    const_sect = sect_hdr(b"__const", b"__DATA_CONST", image_base + data_file_off, const_size,
                          data_file_off, 0)

    lc_text = seg_cmd(b"__TEXT", image_base, text_filesize, 0, text_filesize, [cstr_sect])
    lc_data = seg_cmd(b"__DATA_CONST", image_base + data_file_off, data_vmsize,
                      data_file_off, data_filesize, [const_sect])
    lc_link = seg_cmd(b"__LINKEDIT", image_base + data_file_off + data_vmsize, link_filesize,
                      link_file_off, link_filesize, [])
    lc_fixups = struct.pack("<IIII", lsm2_schema.LC_DYLD_CHAINED_FIXUPS, 16, link_file_off, len(fixups_hdr) + len(starts_in_image))
    cmds = lc_text + lc_data + lc_link + lc_fixups

    mh = struct.pack("<4sIIIIIII", lsm2_schema.MACHO64_LE, 0x01000007, 3, 6, 4, len(cmds), 0, 0)
    text_seg = bytearray(text_filesize)
    text_seg[:len(mh)] = mh
    text_seg[len(mh):len(mh) + len(cmds)] = cmds
    text_seg[cstr_file_off:cstr_file_off + len(cstr_buf)] = cstr_buf
    return bytes(text_seg) + bytes(const_buf) + linkedit


def _universal(slice_list):
    """Wrap [(cputype, subtype, bytes)] in a big-endian FAT Mach-O container."""
    hdr_size = 8 + len(slice_list) * 20
    align = 16384
    off = ((hdr_size + align - 1) // align) * align
    entries = []
    out = bytearray(off)
    for cputype, subtype, blob in slice_list:
        entries.append((cputype, subtype, off, len(blob), 14))
        out.extend(blob)
        pad = ((-len(out)) % align)
        out.extend(b"\0" * pad)
        off = len(out)
    struct.pack_into(">4sI", out, 0, b"\xca\xfe\xba\xbe", len(entries))
    for i, e in enumerate(entries):
        struct.pack_into(">iiIII", out, 8 + i * 20, *e)
    return bytes(out)


class StructuralSchemaExtractor(unittest.TestCase):
    def _two_slice_binary(self, **kw):
        s_x64 = _build_slice(lsm2_schema.ADMITTED_IDS, ptr_fmt=lsm2_schema.DYLD_CHAINED_PTR_64_OFFSET, **kw)
        s_arm = _build_slice(lsm2_schema.ADMITTED_IDS, ptr_fmt=lsm2_schema.DYLD_CHAINED_PTR_ARM64E_USERLAND24,
                             use_auth=True, multi_start=True, **kw)
        return _universal([(0x01000007, 3, s_x64), (0x0100000C, 2, s_arm)])

    def test_universal_two_slice_extraction_and_ipsw_provider_e2e(self):
        img = self._two_slice_binary()
        schema = lsm2_schema.extract(img)
        self.assertEqual(set(schema.keys()), lsm2_schema.ADMITTED_IDS)
        self.assertEqual(len(schema), 1326)
        self.assertEqual(schema[0][0], "p_0")

        # End-to-end IpswFillProvider on a synthetic short preset (missing 58 base IDs + 1 append ID).
        ids = sorted(lsm2_fill.base_ids())[58:] + [21512]
        saved_bits = {pid: struct.unpack("<I", struct.pack("<f", 0.25))[0] for pid in ids}
        state = struct.pack(">III", 0, 0, len(ids)) + b"".join(struct.pack(">II", i, saved_bits[i]) for i in ids)
        strip = {"strips": [{"effects": [{"unit": {"subtype": lsm2_fill.SUBTYPE}, "aupreset": {"data": state}}]}]}
        bundle = {
            "AID901/DSP/Strips/generated.austrip": plistlib.dumps(strip),
            audio_tuning.MANIFEST: audio_tuning.encode_manifest({"aid": "AID901", "macos_build": "26B123",
                                                                 "unit_id": "u" * 64}),
        }
        comp_sha = hashlib.sha256(img).hexdigest()
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "AudioDSP")
            with open(p, "wb") as f:
                f.write(img)
            fill_bytes = fill_provider.derive(bundle, p, comp_sha)
        attached = collect.attach_fill(bundle, fill_bytes, comp_sha)
        obj = json.loads(attached[lsm2_fill.NAME])
        cap = obj["presets"][0]
        self.assertEqual(cap["unit_version"], 0)
        self.assertEqual(cap["component_sha256"], comp_sha)
        self.assertEqual(cap["fill_ids"], sorted(lsm2_fill.base_ids())[:58])
        by_id = {r["id"]: r["bits"] for r in cap["published"]}
        # Missing base IDs take AudioDSP defaults; carried saved IDs keep saved words.
        for pid in cap["fill_ids"]:
            self.assertEqual(by_id[pid], schema[pid][1])
        for pid in ids:
            self.assertEqual(by_id[pid], saved_bits[pid])

    def test_discovery_invariant_to_labels_scalars_and_relocation(self):
        img = self._two_slice_binary(
            label_fn=lambda pid: b"X",
            val_fn=lambda pid: 0x41200000,
            pad_before=512,
        )
        schema = lsm2_schema.extract(img)
        self.assertEqual(set(schema.keys()), lsm2_schema.ADMITTED_IDS)
        self.assertTrue(all(lbl == "X" and bits == 0x41200000 for lbl, bits in schema.values()))

    def test_duplicate_forest_rejected(self):
        img = self._two_slice_binary(duplicate_forest=True)
        with self.assertRaisesRegex(lsm2_schema.SchemaError, "found 2"):
            lsm2_schema.extract(img)

    def test_missing_id_rejected(self):
        incomplete = set(lsm2_schema.ADMITTED_IDS)
        incomplete.remove(max(lsm2_fill.extension_ids()))
        s = _build_slice(incomplete)
        with self.assertRaisesRegex(lsm2_schema.SchemaError, "found 0"):
            lsm2_schema.extract(s)

    def test_cross_slice_disagreement_rejected(self):
        s0 = _build_slice(lsm2_schema.ADMITTED_IDS, ptr_fmt=lsm2_schema.DYLD_CHAINED_PTR_64_OFFSET,
                          val_fn=lambda pid: 0x3F800000)
        s1 = _build_slice(lsm2_schema.ADMITTED_IDS, ptr_fmt=lsm2_schema.DYLD_CHAINED_PTR_ARM64E_USERLAND24,
                          val_fn=lambda pid: 0x40000000 if pid == 0 else 0x3F800000)
        with self.assertRaisesRegex(lsm2_schema.SchemaError, "different lsm2 parameter schemas"):
            lsm2_schema.extract(_universal([(0x01000007, 3, s0), (0x0100000C, 2, s1)]))


if __name__ == "__main__":
    unittest.main()
