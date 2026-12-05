# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Aurora Silicon Contributors
"""Tests for adt_ro ADT source discovery (/sys/firmware/apple/adt and /proc/mtd)."""
import os
import struct
import sys
import tempfile
import unittest
from unittest import mock

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from aurora_speaker_upgrade import adt_ro


def _make_adt_node(props, children=()):
    out = bytearray(struct.pack("<II", len(props), len(children)))
    for k, v in props.items():
        name = k.encode("ascii")[:31]
        out.extend(name.ljust(32, b"\0"))
        out.extend(struct.pack("<I", len(v)))
        out.extend(v)
        pad = (-len(v)) & 3
        out.extend(b"\0" * pad)
    for c in children:
        out.extend(c)
    return bytes(out)


class AdtDiscovery(unittest.TestCase):
    def test_prefers_sysfs_export_when_mtd_has_no_adt(self):
        blob = _make_adt_node({
            "name": b"device-tree\0",
            "target-type": b"J316c\0",
            "serial-number": b"SYNTHETIC-TEST\0",
        })
        with tempfile.TemporaryDirectory() as d:
            sysfs = os.path.join(d, "adt")
            proc = os.path.join(d, "mtd")
            with open(sysfs, "wb") as f:
                f.write(blob)
            with open(proc, "w") as f:
                f.write('dev:    size   erasesize  name\n'
                        'mtd0: 00100000 00001000 "nvram"\n'
                        'mtd1: 00700000 00001000 "firmware"\n')
            self.assertEqual(adt_ro.default_path(sysfs=sysfs, proc=proc), sysfs)
            with mock.patch.object(adt_ro, "SYSFS_ADT", sysfs), \
                    mock.patch.object(adt_ro, "mtd_path", return_value=None):
                root = adt_ro.load()
            self.assertEqual(root["props"]["target-type"], b"J316c\0")

    def test_falls_back_to_mtd_when_sysfs_absent(self):
        with tempfile.TemporaryDirectory() as d:
            missing = os.path.join(d, "absent-adt")
            proc = os.path.join(d, "mtd")
            with open(proc, "w") as f:
                f.write('dev:    size   erasesize  name\n'
                        'mtd2: 00070000 00004000 "adt"\n'
                        'mtd3: 00100000 00001000 "nvram"\n')
            self.assertEqual(adt_ro.default_path(sysfs=missing, proc=proc), "/dev/mtd2ro")

    def test_refuses_when_neither_sysfs_nor_mtd_present(self):
        with tempfile.TemporaryDirectory() as d:
            missing = os.path.join(d, "absent-adt")
            proc = os.path.join(d, "mtd")
            with open(proc, "w") as f:
                f.write('dev:    size   erasesize  name\n'
                        'mtd0: 00100000 00001000 "nvram"\n'
                        'mtd1: 00700000 00001000 "firmware"\n')
            self.assertIsNone(adt_ro.default_path(sysfs=missing, proc=proc))
            with mock.patch.object(adt_ro, "default_path", return_value=None):
                with self.assertRaises(adt_ro.AdtError) as ctx:
                    adt_ro.load()
            self.assertIn("/sys/firmware/apple/adt", str(ctx.exception))
            self.assertIn("MTD", str(ctx.exception))


if __name__ == "__main__":
    unittest.main()
