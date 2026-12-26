# Copyright (c) 2026 The Aurora Silicon Contributors
# SPDX-License-Identifier: MIT
"""Source checks for the supervisor policy. Enforcing-mode rows still matter (#211)."""

import configparser
import re
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
TE = re.sub(r"#.*", "", (HERE / "speakerguardd.te").read_text())
UNIT = configparser.ConfigParser(strict=False, interpolation=None)
UNIT.read(HERE.parent / "systemd/speakerguardd.service")
SERVICE = UNIT["Service"]


def permissions(target):
    grants = re.findall(r"\ballow\s+speakerguardd_t\s+" + re.escape(target) + r"\s+([^;]+);", TE)
    return set(re.findall(r"\w+", " ".join(grants)))


def labels(path):
    matches = []
    for line in (HERE / "speakerguardd.fc").read_text().splitlines():
        fields = line.partition("#")[0].split()
        if fields and re.fullmatch(fields[0], path):
            matches.append(fields[-1].split(":")[2].split(",")[0])
    return matches


class Policy(unittest.TestCase):
    def test_service_transition(self):
        self.assertEqual(labels(SERVICE["ExecStart"].split()[0]), ["speakerguardd_exec_t"])
        self.assertIn("init_daemon_domain(speakerguardd_t, speakerguardd_exec_t)", TE)
        self.assertTrue(SERVICE.getboolean("NoNewPrivileges"))
        self.assertIn("init_nnp_daemon_domain(speakerguardd_t)", TE)
        for step in ("ExecCondition", "ExecStartPre"):
            self.assertFalse(labels(SERVICE[step].split()[0]))

    def test_capability_bounding_set(self):
        caps = {c.removeprefix("CAP_").lower() for c in SERVICE["CapabilityBoundingSet"].split()}
        self.assertEqual(permissions("self:capability"), caps)
        self.assertEqual(permissions("self:process"), {"setsched", "getsched"})

    def test_runtime_directory(self):
        root = "/run/" + SERVICE["RuntimeDirectory"]
        for suffix in ("", "/params.bin", "/1000/engine", "/1000/helper/session", "/thermal"):
            self.assertEqual(labels(root + suffix), ["speakerguardd_runtime_t"])
        self.assertFalse(labels(root + "-graph"))
        self.assertIn("files_search_pids(speakerguardd_t)", TE)
        self.assertNotIn("files_pid_filetrans(", TE)
        for kind in ("files", "dirs"):
            self.assertIn(
                f"manage_{kind}_pattern(speakerguardd_t, speakerguardd_runtime_t, speakerguardd_runtime_t)",
                TE,
            )
        self.assertIn("map", permissions("speakerguardd_runtime_t:file"))
        self.assertIn("watch", permissions("speakerguardd_runtime_t:dir"))

    def test_provisioned_state(self):
        for name in ("params.bin", "selfcheck.bind"):
            self.assertEqual(labels("/var/lib/speakerguardd/" + name), ["speakerguardd_var_lib_t"])
        self.assertIn("files_search_var_lib(speakerguardd_t)", TE)
        self.assertIn(
            "read_files_pattern(speakerguardd_t, speakerguardd_var_lib_t, speakerguardd_var_lib_t)", TE
        )
        self.assertNotRegex(TE, r"(manage|write)_\w+\([^)]*speakerguardd_var_lib_t")
        self.assertNotIn("fs_read_dos_files(", TE)
        self.assertNotIn("files_read_kernel_modules(", TE)

    def test_kernel_and_process_observation(self):
        for interface in (
            "dev_read_sysfs",
            "kernel_read_system_state",
            "domain_read_all_domains_state",
            "kernel_read_kernel_sysctls",
        ):
            self.assertIn(f"{interface}(speakerguardd_t)", TE)

    def test_notify(self):
        self.assertEqual(SERVICE["Type"], "notify")
        self.assertIn("create_socket_perms", permissions("self:unix_dgram_socket"))
        for interface in ("init_write_pid_socket", "init_dgram_send", "kernel_dgram_send"):
            self.assertIn(f"{interface}(speakerguardd_t)", TE)

    def test_control_ioctls(self):
        self.assertEqual(SERVICE["DeviceAllow"], "char-alsa rw")
        self.assertIn("search", permissions("device_t:dir"))
        self.assertEqual(permissions("sound_device_t:chr_file"), {"open", "read", "write", "ioctl"})
        self.assertNotRegex(TE, r"dev_(read|write)_sound\(")
        # The Rust UAPI test pins the full request numbers. Only select
        # requests actually issued, excluding test-only SUBSCRIBE_EVENTS.
        src = HERE.parents[1] / "crates/sgv2-supervisor/src"
        expected = set()
        for file, call in (
            ("kernel.rs", r"\bioctl\(\w+\.fd\(\),\s*(\w+),"),
            ("pcm_events.rs", r"\bioctl\(fd,\s*(\w+) as _\b"),
        ):
            text = (src / file).read_text()
            numbers = dict(re.findall(r"assert_eq!\((\w+), (0x[\da-f_]+)\);", text))
            calls = re.findall(call, text)
            self.assertTrue(calls, file)
            expected |= {int(numbers[name], 16) & 0xFFFF for name in calls}
        allowed = set()
        for rule in re.findall(
            r"allowxperm\s+speakerguardd_t\s+sound_device_t:chr_file\s+ioctl\s+{([^}]+)};", TE
        ):
            for item in rule.split():
                bounds = item.split("-")
                allowed.update(range(int(bounds[0], 16), int(bounds[-1], 16) + 1))
        self.assertEqual(allowed, expected)


if __name__ == "__main__":
    unittest.main()
