# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Aurora Silicon Contributors
"""Structural extractor for the lsm2 writable parameter schema inside AudioDSP.

Locates the lsm2 declarative parameter forest in every Mach-O slice of the
pinned AudioDSP component by container structure and the public numeric ID
schema (`lsm2_fill.base_ids() | lsm2_fill.extension_ids()`) alone, with no
hardcoded offsets, symbols, label spellings, floating-point constants, or
component digest allowlists.

Pointer decoding follows Apple's public `mach-o/fixup-chains.h` chained-fixup
format (`LC_DYLD_CHAINED_FIXUPS`) for 64-bit little-endian Mach-O images.
Discovery finishes before reading any label string bytes or leaf scalar
payloads. Every slice must yield exactly one qualifying forest, and every
slice must produce the identical normalized schema.
"""
import os
import stat
import struct

from .asahi_firmware import lsm2_fill
from .asahi_firmware.lsm2_lattice import (
    LC_SEGMENT_64, MAX_COMMANDS, MAX_COMPONENT_BYTES, SECTION_TYPE, ZEROFILL_TYPES, slices,
)

MACHO64_LE = b"\xcf\xfa\xed\xfe"
LC_DYLD_CHAINED_FIXUPS = 0x80000034
S_CSTRING_LITERALS = 0x2
DYLD_CHAINED_PTR_64_OFFSET = 6
DYLD_CHAINED_PTR_ARM64E_USERLAND24 = 12
DYLD_CHAINED_PTR_START_NONE = 0xFFFF
DYLD_CHAINED_PTR_START_MULTI = 0x8000
DYLD_CHAINED_PTR_START_LAST = 0x8000

CONST_SEGMENTS = frozenset({b"__TEXT", b"__DATA_CONST", b"__DATA"})
MAX_LABEL_BYTES = 1024
BASE_IDS = frozenset(lsm2_fill.base_ids())
ADMITTED_IDS = frozenset(BASE_IDS | lsm2_fill.extension_ids())


class SchemaError(ValueError):
    """The component does not yield exactly one valid lsm2 parameter schema."""


def _within(total, offset, size, what):
    if offset < 0 or size < 0 or offset > total or size > total - offset:
        raise SchemaError(f"{what} lies outside the slice")


def _no_overlap(ranges, what):
    ordered = sorted(ranges)
    for (s0, n0), (s1, _) in zip(ordered, ordered[1:]):
        if s0 + n0 > s1:
            raise SchemaError(f"overlapping {what}")


def _parse_macho(view):
    """Validate a little-endian 64-bit Mach-O slice and return segments,
    file-backed __const sections, S_CSTRING_LITERALS sections, image base,
    and LC_DYLD_CHAINED_FIXUPS (offset, size)."""
    if len(view) < 32 or bytes(view[:4]) != MACHO64_LE:
        raise SchemaError("slice is not a little-endian 64-bit Mach-O image")
    ncmds, sizeofcmds = struct.unpack_from("<II", view, 16)
    if ncmds > MAX_COMMANDS:
        raise SchemaError(f"implausible load command count {ncmds}")
    _within(len(view), 32, sizeofcmds, "load commands")

    pos, end = 32, 32 + sizeofcmds
    segments, const_secs, cstring_secs, fixups_cmd = [], [], [], None
    for _ in range(ncmds):
        _within(end, pos, 8, "load command")
        cmd, cmdsize = struct.unpack_from("<II", view, pos)
        if cmdsize < 8 or cmdsize > end - pos:
            raise SchemaError("load command has an invalid size")
        if cmd == LC_SEGMENT_64:
            if cmdsize < 72:
                raise SchemaError("short LC_SEGMENT_64 command")
            segname, vmaddr, vmsize, fileoff, filesize = struct.unpack_from("<16sQQQQ", view, pos + 8)
            nsects = struct.unpack_from("<I", view, pos + 64)[0]
            if 72 + nsects * 80 > cmdsize:
                raise SchemaError("sections overrun LC_SEGMENT_64")
            seg_clean = segname.split(b"\0", 1)[0]
            if filesize > 0:
                _within(len(view), fileoff, filesize, f"segment {seg_clean!r}")
                if filesize > vmsize:
                    raise SchemaError(f"segment {seg_clean!r} filesize exceeds vmsize")
                segments.append((seg_clean, vmaddr, vmsize, fileoff, filesize))
            for k in range(nsects):
                base = pos + 72 + k * 80
                sect, seg = struct.unpack_from("<16s16s", view, base)
                addr, size, offset = struct.unpack_from("<QQI", view, base + 32)
                stype = struct.unpack_from("<I", view, base + 64)[0] & SECTION_TYPE
                if stype in ZEROFILL_TYPES or size == 0:
                    continue
                _within(len(view), offset, size, "section")
                if filesize > 0 and (offset < fileoff or offset + size > fileoff + filesize):
                    raise SchemaError("section extends outside its segment")
                s_clean, g_clean = sect.split(b"\0", 1)[0], seg.split(b"\0", 1)[0]
                if s_clean == b"__const" and g_clean in CONST_SEGMENTS:
                    const_secs.append((offset, size, addr))
                elif stype == S_CSTRING_LITERALS:
                    cstring_secs.append((offset, size, addr))
        elif cmd == LC_DYLD_CHAINED_FIXUPS:
            if cmdsize < 16 or fixups_cmd is not None:
                raise SchemaError("invalid or duplicate LC_DYLD_CHAINED_FIXUPS")
            doff, dsize = struct.unpack_from("<II", view, pos + 8)
            _within(len(view), doff, dsize, "LC_DYLD_CHAINED_FIXUPS")
            fixups_cmd = (doff, dsize)
        pos += cmdsize

    if pos != end:
        raise SchemaError("load commands do not fill sizeofcmds")
    if fixups_cmd is None:
        raise SchemaError("slice has no LC_DYLD_CHAINED_FIXUPS")
    _no_overlap([(s[1], s[2]) for s in segments], "segment VM ranges")
    _no_overlap([(s[3], s[4]) for s in segments], "segment file ranges")
    _no_overlap([(o, sz) for o, sz, _ in const_secs], "__const sections")
    _no_overlap([(o, sz) for o, sz, _ in cstring_secs], "cstring sections")
    header_segs = [s for s in segments if s[3] == 0 and s[4] > 0]
    if len(header_segs) != 1:
        raise SchemaError(f"expected one header segment at fileoff 0, found {len(header_segs)}")
    return segments, sorted(const_secs), sorted(cstring_secs), header_segs[0][1], fixups_cmd


def _vm_to_file(segments, vm):
    """Return (file_off, in_vm_range); file_off is None for valid zerofill targets."""
    for _, vmaddr, vmsize, fileoff, filesize in segments:
        if vmaddr <= vm < vmaddr + vmsize:
            return (fileoff + (vm - vmaddr), True) if vm < vmaddr + filesize else (None, True)
    return None, False


def _decode_slot(raw, ptr_fmt):
    """Return (nxt, is_bind, high8, target) for a chained fixup slot."""
    if ptr_fmt == DYLD_CHAINED_PTR_64_OFFSET:
        bind, nxt = (raw >> 63) & 1, (raw >> 51) & 0xFFF
        if not bind and ((raw >> 44) & 0x7F) != 0:
            raise SchemaError("non-zero reserved bits in DYLD_CHAINED_PTR_64_OFFSET rebase")
        return nxt, bool(bind), (raw >> 36) & 0xFF, raw & 0xFFFFFFFFF
    auth, bind, nxt = (raw >> 63) & 1, (raw >> 62) & 1, (raw >> 51) & 0x7FF
    if auth:
        return nxt, bool(bind), 0, raw & 0xFFFFFFFF
    return nxt, bool(bind), (raw >> 43) & 0xFF, raw & ((1 << 43) - 1)


def _decode_chained_rebases(view, segments, image_base, fixups_cmd):
    """Walk LC_DYLD_CHAINED_FIXUPS and return {file_off: target_file_off} for
    plain local file-backed rebases (imported binds excluded)."""
    doff, dsize = fixups_cmd
    if dsize < 28:
        raise SchemaError("chained fixups header too short")
    version, starts_off = struct.unpack_from("<II", view, doff)
    if version != 0 or starts_off >= dsize:
        raise SchemaError(f"unsupported chained fixups version {version}")
    starts_base = doff + starts_off
    _within(doff + dsize, starts_base, 4, "chained starts_in_image")
    seg_count = struct.unpack_from("<I", view, starts_base)[0]
    _within(doff + dsize, starts_base + 4, seg_count * 4, "chained seg_info_offset")

    rebases, visited = {}, set()
    for si in range(seg_count):
        seg_rel = struct.unpack_from("<I", view, starts_base + 4 + si * 4)[0]
        if seg_rel == 0:
            continue
        seg_pos = starts_base + seg_rel
        _within(doff + dsize, seg_pos, 24, "chained starts_in_segment")
        seg_sz, page_sz, ptr_fmt, seg_fo, _max_p, page_cnt = struct.unpack_from("<IHHQIH", view, seg_pos)
        if page_sz == 0 or seg_sz < 22 + page_cnt * 2:
            raise SchemaError("malformed chained starts_in_segment")
        _within(doff + dsize, seg_pos, seg_sz, "chained starts_in_segment body")
        if ptr_fmt not in (DYLD_CHAINED_PTR_64_OFFSET, DYLD_CHAINED_PTR_ARM64E_USERLAND24):
            raise SchemaError(f"unsupported chained pointer format {ptr_fmt}")
        stride = 4 if ptr_fmt == DYLD_CHAINED_PTR_64_OFFSET else 8
        ps_base, max_entries = seg_pos + 22, (seg_sz - 22) // 2

        for pi in range(page_cnt):
            ps = struct.unpack_from("<H", view, ps_base + pi * 2)[0]
            if ps == DYLD_CHAINED_PTR_START_NONE:
                continue
            if ps & DYLD_CHAINED_PTR_START_MULTI:
                idx, chain_starts = ps & 0x7FFF, []
                while True:
                    if idx >= max_entries:
                        raise SchemaError("chained multi-start overflow index out of bounds")
                    entry = struct.unpack_from("<H", view, ps_base + idx * 2)[0]
                    chain_starts.append(entry & 0x7FFF)
                    if entry & DYLD_CHAINED_PTR_START_LAST:
                        break
                    idx += 1
            else:
                chain_starts = [ps]

            page_base = seg_fo + pi * page_sz
            for start in chain_starts:
                cur = page_base + start
                while True:
                    _within(len(view), cur, 8, "chained fixup slot")
                    if cur in visited:
                        raise SchemaError("duplicate chained fixup location")
                    visited.add(cur)
                    nxt, is_bind, high8, target = _decode_slot(struct.unpack_from("<Q", view, cur)[0], ptr_fmt)
                    if not is_bind:
                        tfile, in_vm = _vm_to_file(segments, image_base + target)
                        if not in_vm:
                            raise SchemaError("chained rebase target outside segment VM ranges")
                        if high8 == 0 and tfile is not None:
                            rebases[cur] = tfile
                    if nxt == 0:
                        break
                    cur += nxt * stride
    return rebases


def _in_sections(secs, offset, size, align=1):
    for soff, ssize, saddr in secs:
        if soff <= offset and offset + size <= soff + ssize:
            return (saddr + (offset - soff)) % align == 0
    return False


def _read_cstring(view, cstring_secs, offset):
    for soff, ssize, _ in cstring_secs:
        if soff <= offset < soff + ssize:
            end = view.find(b"\0", offset, min(soff + ssize, offset + MAX_LABEL_BYTES + 1))
            if end < 0 or end - offset > MAX_LABEL_BYTES:
                raise SchemaError("unterminated or oversized parameter label string")
            return bytes(view[offset:end])
    raise SchemaError("label pointer outside S_CSTRING_LITERALS")


def _expand_ids(roots):
    ids = set()
    for scope, (_, groups) in enumerate(roots):
        for gi, (_, lcount) in enumerate(groups):
            base_id = (scope << 20) | (gi << 10)
            for li in range(lcount):
                pid = base_id | li
                if pid in ids:
                    return None
                ids.add(pid)
    return ids


def _extract_slice(view):
    """Find the unique lsm2 parameter forest in one Mach-O slice and return its
    normalized (shape, sorted_records) representation."""
    segments, const_secs, cstring_secs, image_base, fixups_cmd = _parse_macho(view)
    rebases = _decode_chained_rebases(view, segments, image_base, fixups_cmd)

    def in_const(off, size):
        return _in_sections(const_secs, off, size, align=8)

    def in_cstr(off):
        return _in_sections(cstring_secs, off, 1, align=1)

    leaf_cache, group_cache, root_cache = {}, {}, {}

    def validate_leaf_span(off):
        if off in leaf_cache:
            return leaf_cache[off]
        res = None
        if in_const(off, 16):
            raw_ptr, cnt = struct.unpack_from("<QQ", view, off)
            if cnt == 0 and raw_ptr == 0 and off not in rebases:
                res = (None, 0)
            elif 0 < cnt < 1024 and off in rebases:
                arr = rebases[off]
                if in_const(arr, cnt * 24) and all(
                    (arr + li * 24) in rebases and in_cstr(rebases[arr + li * 24]) for li in range(cnt)
                ):
                    res = (arr, cnt)
        leaf_cache[off] = res
        return res

    def validate_group_span(off):
        if off in group_cache:
            return group_cache[off]
        res = None
        if in_const(off, 16):
            raw_ptr, cnt = struct.unpack_from("<QQ", view, off)
            if cnt == 0 and raw_ptr == 0 and off not in rebases:
                res = ()
            elif 0 < cnt < 1024 and off in rebases:
                arr = rebases[off]
                if in_const(arr, cnt * 16):
                    groups = []
                    for gi in range(cnt):
                        go = arr + gi * 16
                        if go not in rebases or (go + 8) not in rebases or not in_cstr(rebases[go]):
                            groups = None
                            break
                        lspan = validate_leaf_span(rebases[go + 8])
                        if lspan is None:
                            groups = None
                            break
                        groups.append(lspan)
                    if groups is not None:
                        res = tuple(groups)
        group_cache[off] = res
        return res

    def validate_root(off):
        if off not in root_cache:
            res = None
            if in_const(off, 16) and off in rebases and (off + 8) in rebases and in_cstr(rebases[off]):
                res = validate_group_span(rebases[off + 8])
            root_cache[off] = res
        return root_cache[off]

    def match_forest(off):
        if off not in rebases:
            return None
        p_off = rebases[off]
        p_groups = validate_root(p_off)
        if p_groups is None:
            return None
        raw_add, add_cnt = struct.unpack_from("<QQ", view, off + 8)
        if add_cnt == 0:
            return [(p_off, p_groups)] if raw_add == 0 and (off + 8) not in rebases else None
        if add_cnt >= 4096 or (off + 8) not in rebases:
            return None
        add_arr = rebases[off + 8]
        if not in_const(add_arr, add_cnt * 8):
            return None
        seen, roots = {p_off}, [(p_off, p_groups)]
        for ai in range(add_cnt):
            slot = add_arr + ai * 8
            if slot not in rebases:
                return None
            ro = rebases[slot]
            if ro in seen:
                return None
            rg = validate_root(ro)
            if rg is None:
                return None
            seen.add(ro)
            roots.append((ro, rg))
        return roots

    qualifying = []
    for soff, ssize, saddr in const_secs:
        off, stop = soff + ((-saddr) & 7), soff + ssize - 24
        while off <= stop:
            roots = match_forest(off)
            if roots is not None and _expand_ids(roots) == ADMITTED_IDS:
                qualifying.append(roots)
            off += 8

    if len(qualifying) != 1:
        raise SchemaError(f"expected one qualifying lsm2 parameter forest, found {len(qualifying)}")

    roots = qualifying[0]
    shape = tuple(tuple(lcount for _, lcount in groups) for _, groups in roots)
    records = []
    for scope, (_, groups) in enumerate(roots):
        for gi, (larr, lcount) in enumerate(groups):
            base_id = (scope << 20) | (gi << 10)
            for li in range(lcount):
                lo = larr + li * 24
                label = _read_cstring(view, cstring_secs, rebases[lo])
                meta, default_bits, min_bits, max_bits = struct.unpack_from("<IIII", view, lo + 8)
                records.append((base_id | li, label, meta, default_bits, min_bits, max_bits))
    records.sort(key=lambda r: r[0])
    return shape, tuple(records)


def extract(data):
    """Extract {id: (label_str, default_f32_bits)} from a universal or thin
    AudioDSP component image, requiring one identical forest per slice."""
    data = bytes(data)
    normalized = []
    for name, offset, size in slices(data):
        try:
            normalized.append(_extract_slice(data[offset:offset + size]))
        except SchemaError as e:
            raise SchemaError(f"slice {name}: {e}") from None
    if any(n != normalized[0] for n in normalized[1:]):
        raise SchemaError("the component's slices hold different lsm2 parameter schemas")
    out = {}
    for pid, label_bytes, _meta, default_bits, _min_bits, _max_bits in normalized[0][1]:
        try:
            out[pid] = (label_bytes.decode("utf-8"), default_bits)
        except UnicodeDecodeError as e:
            raise SchemaError(f"parameter {pid} has non-UTF-8 label") from e
    return out


def read(path):
    """Extract the lsm2 parameter schema from the regular file at `path`."""
    try:
        fd = os.open(path, os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0))
    except OSError as e:
        raise SchemaError(f"cannot open {path}: {e.strerror}") from e
    with os.fdopen(fd, "rb") as f:
        if not stat.S_ISREG(os.fstat(f.fileno()).st_mode):
            raise SchemaError(f"{path} is not a regular file")
        data = f.read(MAX_COMPONENT_BYTES + 1)
    if len(data) > MAX_COMPONENT_BYTES:
        raise SchemaError(f"{path} is over budget")
    return extract(data)
