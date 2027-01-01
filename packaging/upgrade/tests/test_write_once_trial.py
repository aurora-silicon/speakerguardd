"""Comprehensive unit and chaos tests for the Write-Once Record trial &
watcher state machine (`R0`-`R5`, `ADMIT_LOCK`, `PREPARE_LOCK` `pass_fds`,
`ROLLING_BACK`, durable `rejected=` / `blocked_boot_id=`, `attempt_result=clean`,
`commit_cursor`, `st_ino`-only `card_instance_id`, `AmpFault::hard()`, journal
anchor + PID-1 `SD_MESSAGE_UNIT_STARTED` single-use verification, `CLOCK_MONOTONIC`
`pidfd` watcher deadlines, `SIGTERM` clean shutdown, `ENOSPC`/`EIO`, and global
healthy-Mac single-interruption recovery)."""

import contextlib
import errno
import fcntl
import hashlib
import importlib.machinery
import importlib.util
import json
import os
import re
import signal
import subprocess
import sys
import tempfile
import threading
import time
import types
import unittest
from unittest import mock

_TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
_UPGRADE_ROOT = os.path.dirname(_TESTS_DIR)
_SESSION_DIR = os.path.abspath(os.path.join(_UPGRADE_ROOT, "..", "session"))
for _p in (_UPGRADE_ROOT, _SESSION_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from aurora_speaker_upgrade import upgrade as up
import wiring


def _load_script(name, filename):
    path = os.path.join(_SESSION_DIR, filename)
    loader = importlib.machinery.SourceFileLoader(name, path)
    spec = importlib.util.spec_from_loader(name, loader)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    loader.exec_module(mod)
    return mod


gate = _load_script("sgv2_gate_write_once", "speakerguardd-gate")

BOARD = "j773g"
UNIT = "a" * 64
V2_UNIT = "speakerguardd.service"
MSG_STARTED = wiring.SD_MESSAGE_UNIT_STARTED
MSG_FAILED = wiring.SD_MESSAGE_UNIT_FAILED
FAULT_LINE = "amp fault, protection withdrawn until restart"
GRANTED_LINE = "protection granted"


def _write_text(path, text, mode=0o600):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)
    os.chmod(path, mode)


def _mk_bundle(store_dir, name, tag="NEW"):
    bdir = os.path.join(store_dir, "bundles", name)
    os.makedirs(bdir, exist_ok=True)
    _write_text(
        os.path.join(bdir, "manifest.json"),
        json.dumps({"board": BOARD, "unit_id": UNIT, "aid": "AID36", "macos_build": tag}),
        mode=0o644,
    )
    return os.path.realpath(bdir)


def _jentry(cursor, unit=V2_UNIT, msg="", *, msg_id=None, inv="", job_result="", job_type="", pid1=False):
    obj = {"__CURSOR": cursor, "MESSAGE": msg}
    if pid1:
        obj["_PID"] = "1"
        obj["UNIT"] = unit
        if msg_id:
            obj["MESSAGE_ID"] = msg_id
        if inv:
            obj["INVOCATION_ID"] = inv
        if job_result:
            obj["JOB_RESULT"] = job_result
        if job_type:
            obj["JOB_TYPE"] = job_type
    else:
        obj["_SYSTEMD_UNIT"] = unit
        if inv:
            obj["_SYSTEMD_INVOCATION_ID"] = inv
    return obj


class FakeSystemdJournal:
    """In-memory systemd + journald JSON + amixer hardware simulator for
    deterministic chaos testing of Steps 1-5 and 5.6."""

    def __init__(self, *, active=False, cur_inv="inv0"):
        self.active = active
        self.cur_inv = cur_inv
        self.control_pid = 0
        self.job = ""
        self.seq = 0
        self.entries = []
        self.valid_cursors = set()
        self.restarts = 0
        self.stops = 0
        self.starts = 0
        self.fail_next_restarts = 0
        self.fail_next_stops = 0
        self.extra_start_on_restart = False
        self.fault_on_restart = False
        self.fault_on_stop = False
        self.corrupt_journal = False
        self.suppressed_journal = False
        self.drop_anchor = False
        self.amixer_bits = 0
        self.amixer_group_off = 0
        self.amixer_incomplete = False
        self.extra_invs = []
        self._append(_jentry(self._next_cur(), msg="boot-anchor"))

    def _next_cur(self):
        self.seq += 1
        c = f"s=boot;i={self.seq}"
        self.valid_cursors.add(c)
        return c

    def _append(self, entry):
        self.entries.append(entry)
        return entry["__CURSOR"]

    def cursor(self):
        return self.entries[-1]["__CURSOR"]

    def add_start(self, inv, *, ready=True, fault=False, failed=False):
        if failed:
            self._append(_jentry(self._next_cur(), msg="Failed to start", msg_id=MSG_FAILED,
                                 inv=inv, job_type="start", pid1=True))
            return
        self._append(_jentry(self._next_cur(), msg="Started", msg_id=MSG_STARTED,
                             inv=inv, job_result="done", pid1=True))
        if ready:
            self._append(_jentry(self._next_cur(), msg=GRANTED_LINE, inv=inv))
        if fault:
            self._append(_jentry(self._next_cur(), msg=FAULT_LINE, inv=inv))

    def add_late_stop_noise(self, inv):
        self._append(_jentry(self._next_cur(), msg="Stopped speakerguardd.service.",
                             msg_id="9d1aaa27d60140bd96365438aad20286", inv=inv, pid1=True))

    def run(self, cmd, **kw):
        R = lambda rc=0, out="", err="": types.SimpleNamespace(returncode=rc, stdout=out, stderr=err)
        if not cmd:
            return R(1)
        prog = os.path.basename(str(cmd[0]))
        if prog == "journalctl":
            if "--sync" in cmd:
                return R(0)
            if self.corrupt_journal:
                return R(0, "{broken-json\n")
            if "-n" in cmd and "1" in cmd and "-o" in cmd and "json" in cmd:
                cur_arg = next((c.split("=", 1)[1] for c in cmd if str(c).startswith("--cursor=")), None)
                if cur_arg is not None:
                    if self.drop_anchor or cur_arg not in self.valid_cursors:
                        # Real systemd 263 returns rc=0 with a DIFFERENT cursor when anchor is gone!
                        return R(0, json.dumps(self.entries[0]) + "\n")
                    for e in self.entries:
                        if e["__CURSOR"] == cur_arg:
                            return R(0, json.dumps(e) + "\n")
                    return R(0, "")
                return R(0, json.dumps(self.entries[-1]) + "\n")
            after = next((c.split("=", 1)[1] for c in cmd if str(c).startswith("--after-cursor=")), None)
            idx = 0
            if after is not None:
                for i, e in enumerate(self.entries):
                    if e["__CURSOR"] == after:
                        idx = i + 1
                        break
            out_entries = list(self.entries[idx:])
            if self.suppressed_journal:
                out_entries.append({"__CURSOR": "s=boot;i=99999", "MESSAGE": "Suppressed 17 messages from speakerguardd.service"})
            if "-o" in cmd and "json" in cmd:
                return R(0, "".join(json.dumps(e) + "\n" for e in out_entries))
            return R(0, "".join(e.get("MESSAGE", "") + "\n" for e in out_entries))
        if prog == "systemctl":
            if "is-active" in cmd:
                return R(0 if self.active else 3, "active\n" if self.active else "inactive\n")
            if "show" in cmd:
                if "InvocationID" in cmd:
                    return R(0, f"{self.cur_inv}\n")
                a = "active" if self.active else "inactive"
                sub = "running" if self.active else "dead"
                mpid = "1234" if self.active else "0"
                return R(0, f"ActiveState={a}\nSubState={sub}\nJob={self.job}\nMainPID={mpid}\nControlPID={self.control_pid}\n")
            if "stop" in cmd:
                self.stops += 1
                if self.fault_on_stop:
                    self._append(_jentry(self._next_cur(), msg=FAULT_LINE, inv=self.cur_inv))
                    self.fault_on_stop = False
                if self.fail_next_stops > 0:
                    self.fail_next_stops -= 1
                    return R(1, "", "stop failed")
                self.active = False
                return R(0)
            if "restart" in cmd or "start" in cmd:
                if "restart" in cmd:
                    self.restarts += 1
                else:
                    self.starts += 1
                if self.fail_next_restarts > 0:
                    self.fail_next_restarts -= 1
                    self.active = False
                    inv = f"inv-fail-{self.restarts}"
                    self.cur_inv = inv
                    self.add_start(inv, failed=True)
                    return R(1, "", "restart failed")
                self.active = True
                inv = f"inv-{self.restarts}-{self.starts}"
                self.cur_inv = inv
                self.add_start(inv, ready=True, fault=self.fault_on_restart)
                if self.extra_start_on_restart:
                    self.add_start(f"{inv}-extra", ready=True)
                return R(0)
            if "reset-failed" in cmd or "daemon-reload" in cmd:
                return R(0)
        if prog == "amixer":
            if self.amixer_incomplete:
                return R(1, "", "Cannot find the given element")
            return R(0, f"; type=INTEGER,access=r-------,values=3\n  : values={self.amixer_bits},0,{self.amixer_group_off}\n")
        return R(0)


class TestWiringAndAdmission(unittest.TestCase):
    """Unified admission, strict disk fail-closed parsing, st_ino card_instance,
    AmpFault::hard(), journal anchor + single-use counting, and LOCK_SH contention."""

    def test_persistent_interface_fail_closed_and_checked_defaults(self):
        with tempfile.TemporaryDirectory() as d:
            store = os.path.join(d, "store")
            state = os.path.join(d, "state")
            os.makedirs(state)
            b_old = _mk_bundle(store, "old", "OLD")
            iface = os.path.join(store, "interface")
            bid = os.path.join(d, "boot_id")
            _write_text(bid, "boot-A\n")

            # Existing interface WITHOUT checked= is treated as checked=yes (upgrade compatibility).
            _write_text(iface, f"v2\nboard={BOARD}\nunit={UNIT}\nbundle={b_old}\n")
            st, kv = wiring.persistent_interface_info(iface, BOARD, UNIT, state_dir=state, boot_id_path=bid)
            self.assertEqual(st, "v2")
            self.assertEqual(kv["bundle"], b_old)

            # Foreign board or unit with checked=no -> None (must not block this Mac!).
            _write_text(iface, f"v2\nboard=other\nunit={UNIT}\nbundle={b_old}\nchecked=no\n")
            self.assertEqual(wiring.persistent_interface_info(iface, BOARD, UNIT, state_dir=state, boot_id_path=bid)[0], None)
            _write_text(iface, f"v2\nboard={BOARD}\nunit={'b'*64}\nbundle={b_old}\nchecked=no\n")
            self.assertEqual(wiring.persistent_interface_info(iface, BOARD, UNIT, state_dir=state, boot_id_path=bid)[0], None)

            # Unknown checked= / mode= / corrupt / empty / symlink -> unreadable (refused everywhere!).
            for bad in (
                "",
                "garbage-line-without-eq\n",
                f"v2\nboard={BOARD}\nunit={UNIT}\nbundle={b_old}\nchecked=maybe\n",
                f"v2\nboard={BOARD}\nunit={UNIT}\nbundle={b_old}\nchecked=no\nmode=bogus\n",
                f"v2\nboard={BOARD}\nunit={UNIT}\nbundle={b_old}\nchecked=no\nattempt=notanint\n",
                f"v2\nboard={BOARD}\nunit={UNIT}\nbundle={b_old}\nchecked=no\nattempt_result=huh\n",
            ):
                _write_text(iface, bad)
                self.assertEqual(
                    wiring.persistent_interface_info(iface, BOARD, UNIT, state_dir=state, boot_id_path=bid)[0],
                    "unreadable",
                    bad,
                )
                verdict, _ = wiring.admission_decision(
                    BOARD, UNIT, setting_path=iface, state_dir=state,
                    trial_path=os.path.join(d, "trial"), lock_path=os.path.join(d, "lock"), boot_id_path=bid,
                )
                self.assertEqual(verdict, "refuse_blocked", bad)

            # Symlink interface -> unreadable.
            os.unlink(iface)
            target = os.path.join(d, "real-iface")
            _write_text(target, f"v2\nboard={BOARD}\nunit={UNIT}\nbundle={b_old}\n")
            os.symlink(target, iface)
            self.assertEqual(wiring.persistent_interface_info(iface, BOARD, UNIT, state_dir=state, boot_id_path=bid)[0], "unreadable")

    def test_blocked_boot_id_blocks_this_boot_and_preserves_old_next_boot(self):
        with tempfile.TemporaryDirectory() as d:
            store = os.path.join(d, "store")
            state = os.path.join(d, "state")
            os.makedirs(state)
            b_old = _mk_bundle(store, "old", "OLD")
            iface = os.path.join(store, "interface")
            trial = os.path.join(d, "trial")
            lock = os.path.join(d, "lock")
            bid = os.path.join(d, "boot_id")

            _write_text(bid, "boot-1\n")
            _write_text(
                iface,
                f"v2\nboard={BOARD}\nunit={UNIT}\nbundle={b_old}\nchecked=yes\n"
                f"blocked_boot_id=boot-1\nblocked_reason=confirmed_pretrial\n",
            )
            # Same boot (even with NO /run/amp-fault!): blocked!
            v1, det1 = wiring.admission_decision(
                BOARD, UNIT, setting_path=iface, state_dir=state,
                trial_path=trial, lock_path=lock, boot_id_path=bid,
            )
            self.assertEqual(v1, "refuse_blocked")
            self.assertEqual(det1["kind"], "boot_blocked")

            # Next boot (new boot_id): blocked_boot_id ignored -> OLD(B_old) works again!
            _write_text(bid, "boot-2\n")
            v2, det2 = wiring.admission_decision(
                BOARD, UNIT, setting_path=iface, state_dir=state,
                trial_path=trial, lock_path=lock, boot_id_path=bid,
            )
            self.assertEqual(v2, "normal")
            self.assertEqual(det2["pstatus"], "v2")
            self.assertEqual(det2["bundle"], b_old)

    def test_unchecked_amp_fault_wording_never_says_amplifier_fault(self):
        with tempfile.TemporaryDirectory() as d:
            trial = os.path.join(d, "trial")
            af = wiring.amp_fault_path(trial)
            bid = os.path.join(d, "boot_id")
            _write_text(bid, "boot-1\n")
            _write_text(af, "interface=v2\nboot_id=boot-1\namp_fault=unchecked\n")
            blocked, why = wiring.amp_fault_blocked(trial, boot_id_path=bid)
            self.assertTrue(blocked)
            self.assertIn("could not be completed", why)
            self.assertNotIn("amplifier fault", why.lower())

    def test_admission_rollback_same_boot_failed_rename_vs_next_boot_step3(self):
        with tempfile.TemporaryDirectory() as d:
            store = os.path.join(d, "store")
            state = os.path.join(d, "state")
            os.makedirs(state)
            b_old = _mk_bundle(store, "old", "OLD")
            b_new = _mk_bundle(store, "new", "NEW")
            iface = os.path.join(store, "interface")
            trial = os.path.join(d, "trial")
            admit = wiring.admit_lock_path(trial)
            lock = os.path.join(d, "lock")
            bid = os.path.join(d, "boot_id")
            _write_text(bid, "boot-1\n")
            me = os.getpid()
            mst = wiring.proc_start_time(me)

            # Disk has ROLLING_BACK(B_old, rejected=B_new).
            _write_text(
                iface,
                f"v2\nboard={BOARD}\nunit={UNIT}\nbundle={b_old}\ntrial_id=t1\n"
                f"mode=rollback\nchecked=no\nattempt=0\nattempt_result=clean\nrejected={b_new}\n",
            )
            afd = os.open(admit, os.O_CREAT | os.O_RDWR, 0o600)
            fcntl.flock(afd, fcntl.LOCK_EX)
            try:
                # Case 1 (same boot, failed rename after fault): /run/trial STILL has bundle=B_new -> REFUSED!
                _write_text(
                    trial,
                    f"interface=v2\nboard={BOARD}\nunit={UNIT}\nboot_id=boot-1\n"
                    f"pid={me}\nstart_time={mst}\ntrial_id=t1\nbundle={b_new}\nold_bundle={b_old}\n",
                )
                v_same, _ = wiring.admission_decision(
                    BOARD, UNIT, setting_path=iface, state_dir=state,
                    trial_path=trial, admit_path=admit, lock_path=lock, boot_id_path=bid,
                )
                self.assertEqual(v_same, "refuse_blocked")

                # Case 2 (next boot Step 3): fresh /run/trial has bundle=B_old, old_bundle="" -> ADMITTED!
                _write_text(
                    trial,
                    f"interface=v2\nboard={BOARD}\nunit={UNIT}\nboot_id=boot-1\n"
                    f"pid={me}\nstart_time={mst}\ntrial_id=t1\nbundle={b_old}\nold_bundle=\n",
                )
                v_next, det = wiring.admission_decision(
                    BOARD, UNIT, setting_path=iface, state_dir=state,
                    trial_path=trial, admit_path=admit, lock_path=lock, boot_id_path=bid,
                )
                self.assertEqual(v_next, "admit_trial")
                self.assertEqual(det["bundle"], b_old)
            finally:
                os.close(afd)

    def test_verify_interface_checked_rejects_stale_file(self):
        with tempfile.TemporaryDirectory() as d:
            store = os.path.join(d, "store")
            b1 = _mk_bundle(store, "b1", "B1")
            b2 = _mk_bundle(store, "b2", "B2")
            iface = os.path.join(store, "interface")
            cpath = wiring.interface_checked_path(iface)

            cur_kv = {"interface": "v2", "board": BOARD, "unit": UNIT, "bundle": b2, "trial_id": "g2", "checked": "no"}
            # Stale interface.checked from an earlier aborted trial (b1 / g1) MUST be rejected!
            _write_text(cpath, wiring.format_interface_kv(
                {"interface": "v2", "board": BOARD, "unit": UNIT, "bundle": b1, "trial_id": "g1", "checked": "yes"}
            ))
            self.assertFalse(wiring.verify_interface_checked(iface, cur_kv))

            # Matching interface.checked passes!
            _write_text(cpath, wiring.format_interface_kv(wiring.expected_checked_kv(cur_kv)))
            self.assertTrue(wiring.verify_interface_checked(iface, cur_kv))

    def test_card_instance_uses_st_ino_only_and_detects_rebind(self):
        with tempfile.TemporaryDirectory() as d:
            snd = os.path.join(d, "sound")
            i2c = os.path.join(d, "i2c")
            card_dir = os.path.join(snd, "card0")
            dev_dir = os.path.join(d, "dev0")
            os.makedirs(card_dir)
            os.makedirs(dev_dir)
            os.makedirs(i2c)
            _write_text(os.path.join(card_dir, "id"), "AppleTestCard\n")
            ctl0 = os.path.join(card_dir, "controlC0")
            os.makedirs(ctl0)
            amp_dir = os.path.join(i2c, "0-0038")
            os.makedirs(amp_dir)
            drv_target = os.path.join(d, "drv_target")
            os.makedirs(drv_target)
            os.symlink(drv_target, os.path.join(amp_dir, "driver"))

            with mock.patch.object(wiring, "expected_fault_amps", return_value=[("Left Woofer Amp Fault Status", "0-0038")]):
                ci1 = wiring.card_instance_id("0", sysfs_sound=snd, sysfs_i2c=i2c)
                self.assertTrue(ci1.startswith("AppleTestCard:"))
                # Changing mtime/ctime (like drop_caches inode re-init) MUST keep CI identical!
                os.utime(ctl0, (1234567, 1234567))
                os.utime(amp_dir, (1234567, 1234567))
                ci2 = wiring.card_instance_id("0", sysfs_sound=snd, sysfs_i2c=i2c)
                self.assertEqual(ci1, ci2)

                # Real unbind/bind replaces the driver symlink (new st_ino) -> CI changes!
                os.unlink(os.path.join(amp_dir, "driver"))
                os.symlink(drv_target, os.path.join(amp_dir, "driver"))
                # Ensure a fresh inode on tmpfs/btrfs if needed by recreating controlC0 too
                os.rename(ctl0, ctl0 + ".old")
                os.makedirs(ctl0)
                ci3 = wiring.card_instance_id("0", sysfs_sound=snd, sysfs_i2c=i2c)
                self.assertNotEqual(ci1, ci3)

    def test_amp_fault_hard_bits_and_post_stop_check_order(self):
        # Limiter bits 0x04..0x80 with group_off=0 -> clean!
        fj = FakeSystemdJournal()
        amps = [("Left Woofer Amp Fault Status", "0-0038")]
        fj.amixer_bits = 0xFC  # all non-hard bits set, bits 0x03 clear
        fj.amixer_group_off = 0
        st, _ = wiring.read_amp_fault_status("0", runner=fj.run, expected_amps=amps)
        self.assertEqual(st, "clean")

        # Hard bit (0x01 OVER_TEMPERATURE or 0x02 OVER_CURRENT) -> confirmed!
        for bits, goff in ((0x01, 0), (0x02, 0), (0x00, 1)):
            fj.amixer_bits, fj.amixer_group_off = bits, goff
            st, why = wiring.read_amp_fault_status("0", runner=fj.run, expected_amps=amps)
            self.assertEqual(st, "confirmed", (bits, goff, why))

        # Incomplete amp control -> incomplete (post-stop converts to possible)!
        fj.amixer_incomplete = True
        st, _ = wiring.read_amp_fault_status("0", runner=fj.run, expected_amps=amps)
        self.assertEqual(st, "incomplete")

        # Post-stop check reads AmpFault::hard() FIRST before CI_after == CI!
        fj.amixer_incomplete = False
        fj.amixer_bits = 0x02
        with mock.patch.object(wiring, "card_instance_id", return_value="DIFFERENT_CI"):
            pst, _ = wiring.check_hardware_post_stop(
                "0", "ORIG_CI", runner=fj.run, expected_amps=amps,
            )
            self.assertEqual(pst, "confirmed")  # confirmed, NOT possible!

    def test_journal_anchor_check_and_single_use_pid1_counting(self):
        fj = FakeSystemdJournal()
        c0 = fj.cursor()
        fj.add_start("inv1", ready=True)
        fj.add_late_stop_noise("inv0")  # late stop of earlier invocation must be IGNORED!
        st, d = wiring.query_v2_journal_since_cursor(
            V2_UNIT, c0, runner=fj.run, require_ready_or_granted_inv="inv1",
        )
        self.assertEqual(st, "clean", d)
        self.assertEqual(d["started_invs"], {"inv1"})

        # Foreign / rotated anchor (journalctl returns rc=0 with a different cursor) -> journal_unreadable!
        st_bad, _ = wiring.query_v2_journal_since_cursor(V2_UNIT, "s=foreign;i=999", runner=fj.run)
        self.assertEqual(st_bad, "journal_unreadable")

        # Missing cursor -> zero --since fallback -> journal_unreadable!
        self.assertEqual(wiring.query_v2_journal_since_cursor(V2_UNIT, "", runner=fj.run)[0], "journal_unreadable")

        # Malformed JSON -> journal_unreadable!
        fj.corrupt_journal = True
        self.assertEqual(wiring.query_v2_journal_since_cursor(V2_UNIT, c0, runner=fj.run)[0], "journal_unreadable")
        fj.corrupt_journal = False

        # Suppressed messages -> journal_unreadable!
        fj.suppressed_journal = True
        self.assertEqual(wiring.query_v2_journal_since_cursor(V2_UNIT, c0, runner=fj.run)[0], "journal_unreadable")
        fj.suppressed_journal = False

    def test_admit_lock_tight_lock_sh_probes_contention(self):
        """Tight-loop LOCK_SH|LOCK_NB probes must never starve ADMIT_LOCK acquire (~2 s)."""
        with tempfile.TemporaryDirectory() as d:
            trial = os.path.join(d, "trial")
            admit = wiring.admit_lock_path(trial)
            _write_text(admit, "")
            stop = threading.Event()
            probes = [0]

            def prober():
                while not stop.is_set():
                    wiring.admit_lock_held(admit)
                    probes[0] += 1

            threads = [threading.Thread(target=prober) for _ in range(4)]
            for t in threads:
                t.start()
            try:
                t0 = time.monotonic()
                fd = gate._acquire_admit_lock(admit, timeout_s=2.0)
                dt = time.monotonic() - t0
                self.assertIsNotNone(fd, f"ADMIT_LOCK starved under LOCK_SH probes ({probes[0]} probes)")
                self.assertLess(dt, 1.5)
                self.assertTrue(wiring.admit_lock_held(admit))
                gate._release_admit_lock(fd)
            finally:
                stop.set()
                for t in threads:
                    t.join(timeout=2)
            self.assertFalse(wiring.admit_lock_held(admit))


class TestStep5AndWatcherStateMachine(unittest.TestCase):
    """Steps 1-5 & 5.6: idempotency, commit_cursor, single-use, Case C clean
    reboot recovery, SIGTERM clean shutdown, V fault -> power cut -> kill ->
    B_old plays, failed rename + watcher kill, ROLLING_BACK, R0 pre-trial
    blocked_boot_id with /run fail, unlink-only retry, post-unlink start,
    and ENOSPC/EIO."""

    def _env(self, d, *, boot_id_val="boot-1", with_old=True):
        store = os.path.join(d, "store")
        state = os.path.join(d, "state")
        run_d = os.path.join(d, "run")
        os.makedirs(state, exist_ok=True)
        os.makedirs(run_d, exist_ok=True)
        b_old = _mk_bundle(store, "old", "OLD") if with_old else ""
        b_new = _mk_bundle(store, "new", "NEW")
        iface = os.path.join(store, "interface")
        trial = os.path.join(run_d, "trial")
        admit = wiring.admit_lock_path(trial)
        lock = os.path.join(run_d, "upgrade.lock")
        prep = os.path.join(run_d, "prepare.lock")
        conf = os.path.join(d, "speakerguardd.conf")
        _write_text(conf, f"SGV2_TUNING={b_new}\n")
        return types.SimpleNamespace(
            store=store, state=state, run_d=run_d, b_old=b_old, b_new=b_new,
            iface=iface, trial=trial, admit=admit, lock=lock, prep=prep, conf=conf,
            boot_id=boot_id_val,
        )

    def _patch_gate(self, es, fj, env, *, expected_ci="AppleTestCard:100"):
        es.enter_context(mock.patch.object(gate.subprocess, "run", fj.run))
        es.enter_context(mock.patch.object(wiring.subprocess, "run", fj.run))
        es.enter_context(mock.patch.object(gate.time, "sleep", lambda *_: None))
        es.enter_context(mock.patch.object(gate, "CLEANUP_BACKOFF_S", 0))
        es.enter_context(mock.patch.object(gate, "RESTART_BACKOFFS", (0, 0, 0)))
        def _fake_rb_prov(*a, **k):
            if env.b_old:
                _write_text(env.conf, f"SGV2_TUNING={env.b_old}\n")
            return True

        es.enter_context(mock.patch.object(gate, "GRANT_WAIT_S", 1.0))
        es.enter_context(mock.patch.object(gate, "_run_child_provision_for_rollback", _fake_rb_prov))
        es.enter_context(mock.patch.object(wiring, "boot_id", lambda *a, **k: env.boot_id))
        es.enter_context(mock.patch.object(wiring, "card_instance_id", lambda *a, **k: expected_ci))
        es.enter_context(mock.patch.object(wiring, "expected_fault_amps", lambda *a, **k: [("Left Woofer Amp Fault Status", "0-0038")]))

    def test_step5_commit_cursor_excludes_pre_commit_starts_and_passes_on_3rd(self):
        """Step 5 commit_cursor counting: trial had SeatMoved + wake restart BEFORE commit;
        then final start fails twice cleanly and passes on the 3rd attempt."""
        with tempfile.TemporaryDirectory() as d:
            env = self._env(d)
            fj = FakeSystemdJournal()
            c0 = fj.cursor()
            # Pre-commit starts (SeatMoved + wake restart) BEFORE commit_cursor!
            fj.add_start("inv-seat0", ready=True)
            fj.add_start("inv-wake", ready=True)
            c_commit = fj.cursor()

            kv = {
                "interface": "v2", "board": BOARD, "unit": UNIT, "bundle": env.b_new,
                "old_bundle": env.b_old, "trial_id": "t-cc", "mode": "upgrade",
                "checked": "no", "commit_boot_id": env.boot_id, "commit_cursor": c_commit,
                "attempt": "0", "attempt_result": "clean",
            }
            _write_text(env.iface, wiring.format_interface_kv(kv))
            _write_text(wiring.interface_checked_path(env.iface), wiring.format_interface_kv(wiring.expected_checked_kv(kv)))
            _write_text(
                env.trial,
                f"interface=v2\nboard={BOARD}\nunit={UNIT}\nboot_id={env.boot_id}\n"
                f"pid=999999999\nstart_time=5\ntrial_id=t-cc\nbundle={env.b_new}\n"
                f"old_bundle={env.b_old}\njournal_cursor={c0}\ncard_instance=AppleTestCard:100\n",
            )
            fj.fail_next_restarts = 2  # Fail twice cleanly, pass 3rd time!
            with contextlib.ExitStack() as es:
                self._patch_gate(es, fj, env)
                rc = gate._enforce_trial_teardown(
                    BOARD, UNIT, env.b_new, "999999999", "5", env.boot_id,
                    setting=env.iface, trial_path=env.trial, lock_path=env.lock,
                    state=env.state, v2_unit=V2_UNIT, conf_path=env.conf,
                    prep_lock_path=env.prep, card="0",
                )
            self.assertEqual(rc, 0)
            self.assertEqual(fj.restarts, 3)
            self.assertTrue(fj.active)
            self.assertFalse(os.path.exists(env.trial))
            pstatus, pkv = wiring.persistent_interface_info(env.iface, BOARD, UNIT, state_dir=env.state)
            self.assertEqual(pstatus, "v2")
            self.assertEqual(pkv["bundle"], env.b_new)
            self.assertEqual(pkv["checked"], "yes")

    def test_case_c_three_clean_failures_retry_cleanly_on_next_boot(self):
        """Case C clean reboot recovery: 3 clean non-fault failures leave attempt_result=clean
        + amp-fault (unchecked); on next boot Step 3 sees clean (NOT doubt!) and
        retries to checked=yes."""
        with tempfile.TemporaryDirectory() as d:
            env = self._env(d, with_old=False)
            fj = FakeSystemdJournal()
            c0 = fj.cursor()
            kv = {
                "interface": "v2", "board": BOARD, "unit": UNIT, "bundle": env.b_new,
                "trial_id": "t-casec", "mode": "upgrade", "checked": "no",
                "commit_boot_id": env.boot_id, "commit_cursor": c0,
                "attempt": "0", "attempt_result": "clean",
            }
            _write_text(env.iface, wiring.format_interface_kv(kv))
            _write_text(wiring.interface_checked_path(env.iface), wiring.format_interface_kv(wiring.expected_checked_kv(kv)))
            _write_text(
                env.trial,
                f"interface=v2\nboard={BOARD}\nunit={UNIT}\nboot_id={env.boot_id}\n"
                f"pid=999999999\nstart_time=5\ntrial_id=t-casec\nbundle={env.b_new}\n"
                f"journal_cursor={c0}\ncard_instance=AppleTestCard:100\n",
            )
            fj.fail_next_restarts = 3
            with contextlib.ExitStack() as es:
                self._patch_gate(es, fj, env)
                rc1 = gate._enforce_trial_teardown(
                    BOARD, UNIT, env.b_new, "999999999", "5", env.boot_id,
                    setting=env.iface, trial_path=env.trial, lock_path=env.lock,
                    state=env.state, v2_unit=V2_UNIT, conf_path=env.conf,
                    prep_lock_path=env.prep, card="0",
                )
            self.assertEqual(rc1, 0)
            self.assertFalse(fj.active)
            # Marker is unchecked (NEVER says amplifier fault!), disk keeps checked=no + attempt_result=clean!
            af = wiring.amp_fault_path(env.trial)
            self.assertTrue(os.path.exists(af))
            self.assertIn("amp_fault=unchecked", open(af).read())
            pstatus, pkv = wiring.persistent_interface_info(env.iface, BOARD, UNIT, state_dir=env.state)
            self.assertEqual(pstatus, "pending")
            self.assertEqual(pkv["attempt_result"], "clean")
            self.assertNotIn("rejected", pkv)

            # Next boot: /run wiped, new boot_id -> Step 3 retries cleanly and SUCCEEDS!
            os.unlink(af)
            env.boot_id = "boot-2"
            fj2 = FakeSystemdJournal()
            with contextlib.ExitStack() as es:
                self._patch_gate(es, fj2, env)
                rc2 = gate._enforce_trial_teardown(
                    BOARD, UNIT, env.b_new, "", "", "",
                    setting=env.iface, trial_path=env.trial, lock_path=env.lock,
                    state=env.state, v2_unit=V2_UNIT, conf_path=env.conf,
                    prep_lock_path=env.prep, card="0",
                )
            self.assertEqual(rc2, 0)
            self.assertTrue(fj2.active)
            pstatus2, pkv2 = wiring.persistent_interface_info(env.iface, BOARD, UNIT, state_dir=env.state)
            self.assertEqual(pstatus2, "v2")
            self.assertEqual(pkv2["bundle"], env.b_new)
            self.assertEqual(pkv2["checked"], "yes")

    def test_v_fault_power_cut_next_boot_kill_once_old_plays(self):
        """Power-cut rollback path: fault on V (B_old != B_new) -> power cut -> next boot
        -> Step 3 writes trial.bundle=B_old, old_bundle="" -> kill once before start
        -> watcher finishes Step 5 and B_old plays in the end!"""
        with tempfile.TemporaryDirectory() as d:
            env = self._env(d, with_old=True)
            fj1 = FakeSystemdJournal()
            c0 = fj1.cursor()
            kv = {
                "interface": "v2", "board": BOARD, "unit": UNIT, "bundle": env.b_new,
                "old_bundle": env.b_old, "trial_id": "t-vrb", "mode": "upgrade",
                "checked": "no", "commit_boot_id": env.boot_id, "commit_cursor": c0,
                "attempt": "0", "attempt_result": "clean",
            }
            _write_text(env.iface, wiring.format_interface_kv(kv))
            _write_text(wiring.interface_checked_path(env.iface), wiring.format_interface_kv(wiring.expected_checked_kv(kv)))
            _write_text(
                env.trial,
                f"interface=v2\nboard={BOARD}\nunit={UNIT}\nboot_id={env.boot_id}\n"
                f"pid=999999999\nstart_time=5\ntrial_id=t-vrb\nbundle={env.b_new}\n"
                f"old_bundle={env.b_old}\njournal_cursor={c0}\ncard_instance=AppleTestCard:100\n",
            )
            fj1.fault_on_restart = True
            with contextlib.ExitStack() as es:
                self._patch_gate(es, fj1, env)
                rc1 = gate._enforce_trial_teardown(
                    BOARD, UNIT, env.b_new, "999999999", "5", env.boot_id,
                    setting=env.iface, trial_path=env.trial, lock_path=env.lock,
                    state=env.state, v2_unit=V2_UNIT, conf_path=env.conf,
                    prep_lock_path=env.prep, card="0",
                )
            self.assertEqual(rc1, 0)
            self.assertFalse(fj1.active)
            # Disk has ROLLING_BACK(B_old, rejected=B_new)!
            pstatus, pkv = wiring.persistent_interface_info(env.iface, BOARD, UNIT, state_dir=env.state)
            self.assertEqual(pstatus, "pending")
            self.assertEqual(pkv["mode"], "rollback")
            self.assertEqual(pkv["bundle"], env.b_old)
            self.assertEqual(pkv["rejected"], env.b_new)

            # Power cut -> Boot 2 (/run wiped, new boot_id).
            for f in os.listdir(env.run_d):
                os.unlink(os.path.join(env.run_d, f))
            env.boot_id = "boot-2"
            fj2 = FakeSystemdJournal()
            # Simulate owner dying right after Step 3 wrote /run/trial(bundle=B_old, old_bundle="")
            # before starting v2:
            c2 = fj2.cursor()
            _write_text(
                env.trial,
                f"interface=v2\nboard={BOARD}\nunit={UNIT}\nboot_id={env.boot_id}\n"
                f"pid=999999998\nstart_time=7\ntrial_id=t-vrb\nbundle={env.b_old}\n"
                f"old_bundle=\njournal_cursor={c2}\ncard_instance=AppleTestCard:100\n",
            )
            with contextlib.ExitStack() as es:
                self._patch_gate(es, fj2, env)
                rc2 = gate._enforce_trial_teardown(
                    BOARD, UNIT, env.b_old, "999999998", "7", env.boot_id,
                    setting=env.iface, trial_path=env.trial, lock_path=env.lock,
                    state=env.state, v2_unit=V2_UNIT, conf_path=env.conf,
                    prep_lock_path=env.prep, card="0",
                )
            self.assertEqual(rc2, 0)
            self.assertTrue(fj2.active)
            self.assertFalse(os.path.exists(env.trial))
            pstatus2, pkv2 = wiring.persistent_interface_info(env.iface, BOARD, UNIT, state_dir=env.state)
            self.assertEqual(pstatus2, "v2")
            self.assertEqual(pkv2["bundle"], env.b_old)
            self.assertEqual(pkv2["checked"], "yes")

    def test_fault_failed_rename_then_revived_watcher_retries_rename_only_zero_starts(self):
        """Durable fault rejection: fault -> disk writes rejected= FIRST -> os.replace(trial, amp-fault)
        fails with EIO -> watcher killed -> revived watcher sees active target/trial
        rejected -> ZERO new starts, retries rename only!"""
        with tempfile.TemporaryDirectory() as d:
            for with_old in (False, True):
                sub = os.path.join(d, "V" if with_old else "U")
                env = self._env(sub, with_old=with_old)
                fj = FakeSystemdJournal()
                c0 = fj.cursor()
                kv = {
                    "interface": "v2", "board": BOARD, "unit": UNIT, "bundle": env.b_new,
                    "old_bundle": env.b_old, "trial_id": "t-ren", "mode": "upgrade",
                    "checked": "no", "commit_boot_id": env.boot_id, "commit_cursor": c0,
                    "attempt": "0", "attempt_result": "clean",
                }
                _write_text(env.iface, wiring.format_interface_kv(kv))
                _write_text(wiring.interface_checked_path(env.iface), wiring.format_interface_kv(wiring.expected_checked_kv(kv)))
                _write_text(
                    env.trial,
                    f"interface=v2\nboard={BOARD}\nunit={UNIT}\nboot_id={env.boot_id}\n"
                    f"pid=999999999\nstart_time=5\ntrial_id=t-ren\nbundle={env.b_new}\n"
                    f"old_bundle={env.b_old}\njournal_cursor={c0}\ncard_instance=AppleTestCard:100\n",
                )
                fj.fault_on_restart = True
                real_replace = os.replace

                def fail_amp_rename(src, dst):
                    if "amp-fault" in str(dst):
                        raise OSError(errno.EIO, "injected EIO on amp-fault rename")
                    return real_replace(src, dst)

                with contextlib.ExitStack() as es:
                    self._patch_gate(es, fj, env)
                    es.enter_context(mock.patch.object(os, "replace", fail_amp_rename))
                    rc1 = gate._enforce_trial_teardown(
                        BOARD, UNIT, env.b_new, "999999999", "5", env.boot_id,
                        setting=env.iface, trial_path=env.trial, lock_path=env.lock,
                        state=env.state, v2_unit=V2_UNIT, conf_path=env.conf,
                        prep_lock_path=env.prep, card="0",
                    )
                self.assertEqual(rc1, 1)  # failed rename exits 1 for retry
                self.assertTrue(os.path.exists(env.trial))
                self.assertFalse(os.path.exists(wiring.amp_fault_path(env.trial)))
                restarts_before = fj.restarts
                self.assertEqual(restarts_before, 1)

                # Revived watcher after I/O recovers: ZERO new starts, retries rename ONLY!
                with contextlib.ExitStack() as es:
                    self._patch_gate(es, fj, env)
                    rc2 = gate._enforce_trial_teardown(
                        BOARD, UNIT, env.b_new, "999999999", "5", env.boot_id,
                        setting=env.iface, trial_path=env.trial, lock_path=env.lock,
                        state=env.state, v2_unit=V2_UNIT, conf_path=env.conf,
                        prep_lock_path=env.prep, card="0",
                    )
                self.assertEqual(rc2, 0)
                self.assertEqual(fj.restarts, restarts_before, f"extra start after failed rename ({with_old})!")
                self.assertFalse(fj.active)
                self.assertFalse(os.path.exists(env.trial))
                self.assertTrue(os.path.exists(wiring.amp_fault_path(env.trial)))

    def test_power_cut_during_unfinished_attempt_is_doubt_and_rejects(self):
        """Power cut with attempt=1, attempt_result=pending (old boot_id) -> DOUBT:
        U writes interface=none, rejected=B_new; V rejects B_new and proves B_old."""
        with tempfile.TemporaryDirectory() as d:
            # (a) Unverified U -> stays OFF with interface=none, rejected=B_new.
            env_u = self._env(os.path.join(d, "U"), boot_id_val="boot-2", with_old=False)
            _write_text(env_u.iface, wiring.format_interface_kv({
                "interface": "v2", "board": BOARD, "unit": UNIT, "bundle": env_u.b_new,
                "trial_id": "t-pcu", "mode": "upgrade", "checked": "no",
                "commit_boot_id": "boot-1", "attempt": "1",
                "attempt_boot_id": "boot-1", "attempt_result": "pending",
            }))
            fj_u = FakeSystemdJournal()
            with contextlib.ExitStack() as es:
                self._patch_gate(es, fj_u, env_u)
                rc = gate._enforce_trial_teardown(
                    BOARD, UNIT, "", "", "", "",
                    setting=env_u.iface, trial_path=env_u.trial, lock_path=env_u.lock,
                    state=env_u.state, v2_unit=V2_UNIT, conf_path=env_u.conf,
                    prep_lock_path=env_u.prep, card="0",
                )
            self.assertEqual(rc, 0)
            self.assertEqual(fj_u.restarts, 0)
            pst_u, pkv_u = wiring.persistent_interface_info(env_u.iface, BOARD, UNIT, state_dir=env_u.state)
            self.assertEqual(pst_u, "rejected")
            self.assertEqual(pkv_u["rejected"], env_u.b_new)

            # (b) Verified V (B_old != B_new) -> rejects B_new, proves B_old!
            env_v = self._env(os.path.join(d, "V"), boot_id_val="boot-2", with_old=True)
            _write_text(env_v.iface, wiring.format_interface_kv({
                "interface": "v2", "board": BOARD, "unit": UNIT, "bundle": env_v.b_new,
                "old_bundle": env_v.b_old, "trial_id": "t-pcv", "mode": "upgrade",
                "checked": "no", "commit_boot_id": "boot-1", "attempt": "1",
                "attempt_boot_id": "boot-1", "attempt_result": "pending",
            }))
            fj_v = FakeSystemdJournal()
            with contextlib.ExitStack() as es:
                self._patch_gate(es, fj_v, env_v)
                rc = gate._enforce_trial_teardown(
                    BOARD, UNIT, "", "", "", "",
                    setting=env_v.iface, trial_path=env_v.trial, lock_path=env_v.lock,
                    state=env_v.state, v2_unit=V2_UNIT, conf_path=env_v.conf,
                    prep_lock_path=env_v.prep, card="0",
                )
            self.assertEqual(rc, 0)
            self.assertTrue(fj_v.active)
            pst_v, pkv_v = wiring.persistent_interface_info(env_v.iface, BOARD, UNIT, state_dir=env_v.state)
            self.assertEqual(pst_v, "v2")
            self.assertEqual(pkv_v["bundle"], env_v.b_old)
            self.assertEqual(pkv_v["checked"], "yes")

    def test_single_use_extra_start_retries_and_does_not_promote(self):
        """Extra start (SD_MESSAGE_UNIT_STARTED count == 2) between commit and
        check MUST NOT promote checked=yes!"""
        with tempfile.TemporaryDirectory() as d:
            env = self._env(d, with_old=False)
            fj = FakeSystemdJournal()
            c0 = fj.cursor()
            kv = {
                "interface": "v2", "board": BOARD, "unit": UNIT, "bundle": env.b_new,
                "trial_id": "t-su", "mode": "upgrade", "checked": "no",
                "commit_boot_id": env.boot_id, "commit_cursor": c0,
                "attempt": "0", "attempt_result": "clean",
            }
            _write_text(env.iface, wiring.format_interface_kv(kv))
            _write_text(wiring.interface_checked_path(env.iface), wiring.format_interface_kv(wiring.expected_checked_kv(kv)))
            _write_text(
                env.trial,
                f"interface=v2\nboard={BOARD}\nunit={UNIT}\nboot_id={env.boot_id}\n"
                f"pid=999999999\nstart_time=5\ntrial_id=t-su\nbundle={env.b_new}\n"
                f"journal_cursor={c0}\ncard_instance=AppleTestCard:100\n",
            )
            fj.extra_start_on_restart = True
            with contextlib.ExitStack() as es:
                self._patch_gate(es, fj, env)
                rc = gate._enforce_trial_teardown(
                    BOARD, UNIT, env.b_new, "999999999", "5", env.boot_id,
                    setting=env.iface, trial_path=env.trial, lock_path=env.lock,
                    state=env.state, v2_unit=V2_UNIT, conf_path=env.conf,
                    prep_lock_path=env.prep, card="0",
                )
            self.assertEqual(rc, 0)
            self.assertFalse(fj.active)
            # Never promoted! Stays checked=no, attempt_result=clean, amp-fault=unchecked.
            pst, pkv = wiring.persistent_interface_info(env.iface, BOARD, UNIT, state_dir=env.state)
            self.assertEqual(pst, "pending")
            self.assertEqual(pkv["attempt_result"], "clean")
            self.assertIn("amp_fault=unchecked", open(wiring.amp_fault_path(env.trial)).read())

    def test_unlink_only_failure_after_checked_yes_retries_only_unlink_no_restart_loop(self):
        """Step 2: if ONLY os.unlink(/run/trial) fails after checked=yes is on
        disk, revived watcher retries ONLY unlink (zero stop/restart loop!), and
        if v2 became inactive during final check, starts v2 ONCE after unlink."""
        with tempfile.TemporaryDirectory() as d:
            env = self._env(d)
            fj = FakeSystemdJournal(active=True, cur_inv="inv-ok")
            _write_text(env.iface, wiring.format_interface_kv({
                "interface": "v2", "board": BOARD, "unit": UNIT, "bundle": env.b_new,
                "trial_id": "t-u2", "checked": "yes",
            }))
            _write_text(
                env.trial,
                f"interface=v2\nboard={BOARD}\nunit={UNIT}\nboot_id={env.boot_id}\n"
                f"pid=999999999\nstart_time=5\ntrial_id=t-u2\nbundle={env.b_new}\n",
            )
            real_unlink = os.unlink

            def fail_trial_unlink(p):
                if str(p) == env.trial:
                    raise OSError(errno.EIO, "unlink failed")
                return real_unlink(p)

            with contextlib.ExitStack() as es:
                self._patch_gate(es, fj, env)
                es.enter_context(mock.patch.object(os, "unlink", fail_trial_unlink))
                rc1 = gate._enforce_trial_teardown(
                    BOARD, UNIT, env.b_new, "999999999", "5", env.boot_id,
                    setting=env.iface, trial_path=env.trial, lock_path=env.lock,
                    state=env.state, v2_unit=V2_UNIT, conf_path=env.conf,
                    prep_lock_path=env.prep, card="0",
                )
            self.assertEqual(rc1, 1)
            self.assertEqual(fj.stops, 0)
            self.assertEqual(fj.restarts, 0)
            self.assertTrue(os.path.exists(env.trial))

            # Now unlink succeeds AND simulate v2 was inactive (refused during check):
            # Step 2 unlinks trial and starts v2 ONCE normally!
            fj.active = False
            with contextlib.ExitStack() as es:
                self._patch_gate(es, fj, env)
                rc2 = gate._enforce_trial_teardown(
                    BOARD, UNIT, env.b_new, "999999999", "5", env.boot_id,
                    setting=env.iface, trial_path=env.trial, lock_path=env.lock,
                    state=env.state, v2_unit=V2_UNIT, conf_path=env.conf,
                    prep_lock_path=env.prep, card="0",
                )
            self.assertEqual(rc2, 0)
            self.assertFalse(os.path.exists(env.trial))
            self.assertEqual(fj.stops, 0)
            self.assertEqual(fj.starts, 1)
            self.assertTrue(fj.active)

    def test_step3_pretrial_hard_fault_adds_blocked_boot_id_even_if_run_fails(self):
        """Pre-trial boot-local block: Step 3 pre-trial hard AmpFault::hard()
        writes blocked_boot_id=<cur> FIRST preserving existing PENDING/OLD,
        even when /run marker creation fails (ENOSPC/EIO)."""
        with tempfile.TemporaryDirectory() as d:
            env = self._env(d)
            _write_text(env.iface, wiring.format_interface_kv({
                "interface": "v2", "board": BOARD, "unit": UNIT, "bundle": env.b_old,
                "trial_id": "t-pt", "mode": "rollback", "checked": "no",
                "attempt": "0", "attempt_result": "clean",
            }))
            fj = FakeSystemdJournal(active=True)
            fj.amixer_bits = 0x01  # hard OVER_TEMPERATURE!
            with contextlib.ExitStack() as es:
                self._patch_gate(es, fj, env)
                es.enter_context(mock.patch.object(gate, "_latch_amp_fault_marker", return_value=False))
                rc = gate._enforce_trial_teardown(
                    BOARD, UNIT, "", "", "", "",
                    setting=env.iface, trial_path=env.trial, lock_path=env.lock,
                    state=env.state, v2_unit=V2_UNIT, conf_path=env.conf,
                    prep_lock_path=env.prep, card="0",
                )
            self.assertEqual(rc, 0)
            self.assertFalse(fj.active)
            # Same boot -> blocked even though /run/amp-fault was not created!
            bid_path = os.path.join(d, "bid")
            _write_text(bid_path, f"{env.boot_id}\n")
            p1, kv1 = wiring.persistent_interface_info(env.iface, BOARD, UNIT, state_dir=env.state, boot_id_path=bid_path)
            self.assertEqual(p1, "blocked")
            self.assertEqual(kv1["bundle"], env.b_old)
            self.assertEqual(kv1["mode"], "rollback")
            # Next boot -> ROLLING_BACK(B_old) preserved and ready to prove!
            _write_text(bid_path, "boot-next\n")
            p2, kv2 = wiring.persistent_interface_info(env.iface, BOARD, UNIT, state_dir=env.state, boot_id_path=bid_path)
            self.assertEqual(p2, "pending")
            self.assertEqual(kv2["bundle"], env.b_old)

    def test_idempotency_double_cleanup_across_states(self):
        """Running teardown twice in a row from R0, R1, R3, ROLLING_BACK, R5
        produces identical end state and zero extra restarts on the 2nd run."""
        with tempfile.TemporaryDirectory() as d:
            for case in ("R0_old", "R1_unverified", "R3_upgrade", "R3_rollback", "R5_amp_fault"):
                env = self._env(os.path.join(d, case), with_old=(case != "R1_unverified"))
                fj = FakeSystemdJournal()
                c0 = fj.cursor()
                if case == "R0_old":
                    _write_text(env.iface, f"v2\nboard={BOARD}\nunit={UNIT}\nbundle={env.b_old}\nchecked=yes\n")
                elif case == "R1_unverified":
                    _write_text(
                        env.trial,
                        f"interface=v2\nboard={BOARD}\nunit={UNIT}\nboot_id={env.boot_id}\n"
                        f"pid=999999999\nstart_time=5\ntrial_id=t1\nbundle={env.b_new}\n"
                        f"journal_cursor={c0}\ncard_instance=AppleTestCard:100\n",
                    )
                elif case == "R3_upgrade":
                    kv = {"interface": "v2", "board": BOARD, "unit": UNIT, "bundle": env.b_new,
                          "old_bundle": env.b_old, "trial_id": "t3", "mode": "upgrade", "checked": "no",
                          "commit_boot_id": env.boot_id, "commit_cursor": c0, "attempt": "0", "attempt_result": "clean"}
                    _write_text(env.iface, wiring.format_interface_kv(kv))
                    _write_text(wiring.interface_checked_path(env.iface), wiring.format_interface_kv(wiring.expected_checked_kv(kv)))
                    _write_text(
                        env.trial,
                        f"interface=v2\nboard={BOARD}\nunit={UNIT}\nboot_id={env.boot_id}\n"
                        f"pid=999999999\nstart_time=5\ntrial_id=t3\nbundle={env.b_new}\n"
                        f"old_bundle={env.b_old}\njournal_cursor={c0}\ncard_instance=AppleTestCard:100\n",
                    )
                elif case == "R3_rollback":
                    kv = {"interface": "v2", "board": BOARD, "unit": UNIT, "bundle": env.b_old,
                          "trial_id": "trb", "mode": "rollback", "checked": "no",
                          "commit_boot_id": env.boot_id, "commit_cursor": c0, "attempt": "0", "attempt_result": "clean"}
                    _write_text(env.iface, wiring.format_interface_kv(kv))
                    _write_text(wiring.interface_checked_path(env.iface), wiring.format_interface_kv(wiring.expected_checked_kv(kv)))
                    _write_text(
                        env.trial,
                        f"interface=v2\nboard={BOARD}\nunit={UNIT}\nboot_id={env.boot_id}\n"
                        f"pid=999999999\nstart_time=5\ntrial_id=trb\nbundle={env.b_new}\n"
                        f"old_bundle={env.b_old}\njournal_cursor={c0}\ncard_instance=AppleTestCard:100\n",
                    )
                elif case == "R5_amp_fault":
                    _write_text(wiring.amp_fault_path(env.trial), f"interface=v2\nboot_id={env.boot_id}\namp_fault=confirmed\n")

                with contextlib.ExitStack() as es:
                    self._patch_gate(es, fj, env)
                    rc1 = gate._enforce_trial_teardown(
                        BOARD, UNIT, env.b_new, "999999999", "5", env.boot_id,
                        setting=env.iface, trial_path=env.trial, lock_path=env.lock,
                        state=env.state, v2_unit=V2_UNIT, conf_path=env.conf,
                        prep_lock_path=env.prep, card="0",
                    )
                    self.assertEqual(rc1, 0, case)
                    snap1 = (
                        fj.active,
                        os.path.exists(env.trial),
                        os.path.exists(wiring.amp_fault_path(env.trial)),
                        open(env.iface).read() if os.path.exists(env.iface) else None,
                    )
                    r_before = fj.restarts
                    rc2 = gate._enforce_trial_teardown(
                        BOARD, UNIT, env.b_new, "999999999", "5", env.boot_id,
                        setting=env.iface, trial_path=env.trial, lock_path=env.lock,
                        state=env.state, v2_unit=V2_UNIT, conf_path=env.conf,
                        prep_lock_path=env.prep, card="0",
                    )
                    self.assertEqual(rc2, 0, case)
                    self.assertEqual(fj.restarts, r_before, f"2nd cleanup restarted v2 in {case}")
                    snap2 = (
                        fj.active,
                        os.path.exists(env.trial),
                        os.path.exists(wiring.amp_fault_path(env.trial)),
                        open(env.iface).read() if os.path.exists(env.iface) else None,
                    )
                    self.assertEqual(snap1, snap2, case)

    def test_sigterm_during_owner_step5_writes_attempt_result_clean(self):
        """Graceful reboot during Step 5: SIGTERM stops v2, checks
        cleanly, and writes attempt_result=clean so next boot retries!"""
        with tempfile.TemporaryDirectory() as d:
            env = self._env(d, with_old=False)
            store = up.Store(env.store)
            store.ensure()
            fj = FakeSystemdJournal()
            c0 = fj.cursor()
            pkv = {
                "interface": "v2", "board": BOARD, "unit": UNIT, "bundle": env.b_new,
                "trial_id": "t-sig", "mode": "upgrade", "checked": "no",
                "commit_boot_id": env.boot_id, "commit_cursor": c0,
                "attempt": "0", "attempt_result": "clean",
            }
            _write_text(env.iface, wiring.format_interface_kv(pkv))
            _write_text(wiring.interface_checked_path(env.iface), wiring.format_interface_kv(wiring.expected_checked_kv(pkv)))
            _write_text(
                env.trial,
                f"interface=v2\nboard={BOARD}\nunit={UNIT}\nboot_id={env.boot_id}\n"
                f"pid={os.getpid()}\nstart_time={wiring.proc_start_time(os.getpid())}\n"
                f"trial_id=t-sig\nbundle={env.b_new}\njournal_cursor={c0}\ncard_instance=AppleTestCard:100\n",
            )
            a = types.SimpleNamespace(
                store=env.store, trial_setting=env.trial, prepare_lock=env.prep,
                force=False, at_boot=False,
            )

            def sc_and_sigterm(*args):
                r = fj.run(["systemctl", *args])
                if args[:1] == ("restart",):
                    os.kill(os.getpid(), signal.SIGTERM)
                return r

            with mock.patch.object(up, "systemctl", sc_and_sigterm), \
                 mock.patch.object(up, "v2_unit", lambda: V2_UNIT), \
                 mock.patch.object(up, "graph_deactivate", lambda: None), \
                 mock.patch.object(up, "boot_id", lambda *x, **k: env.boot_id), \
                 mock.patch.object(up, "_capture_journal_cursor", lambda: fj.cursor()), \
                 mock.patch.object(up, "_check_trial_journal_in_run", lambda *x, **k: ("clean", "")), \
                 mock.patch.object(up, "check_hardware_post_stop", lambda *x, **k: ("clean", "")), \
                 mock.patch.object(up, "say", lambda m: None):
                with self.assertRaisesRegex(up.Retry, "SIGTERM"):
                    up._owner_step5_verified_start(
                        store, a, BOARD, UNIT, "v2-only", "0",
                        trial_path=env.trial, pkv=pkv, c0=c0, ci="AppleTestCard:100",
                    )
            self.assertFalse(fj.active)
            pst, kv_after = wiring.persistent_interface_info(env.iface, BOARD, UNIT, state_dir=env.state)
            self.assertEqual(pst, "pending")
            self.assertEqual(kv_after["attempt"], "1")
            self.assertEqual(kv_after["attempt_result"], "clean")
            self.assertNotIn("rejected", kv_after)

    def test_quiesced_down_waits_for_control_pid_and_active_job(self):
        """Paused gate inside unit (ControlPID != 0 or Job != '') prevents
        quiesced-down (_v2_may_run stays True) until reaped."""
        fj = FakeSystemdJournal(active=False)
        fj.control_pid = 4242
        with mock.patch.object(gate.subprocess, "run", fj.run):
            self.assertTrue(gate._v2_may_run(V2_UNIT))
            fj.control_pid = 0
            fj.job = "123"
            self.assertTrue(gate._v2_may_run(V2_UNIT))
            fj.job = ""
            self.assertFalse(gate._v2_may_run(V2_UNIT))

    def test_enospc_on_attempt_write_and_checked_promote_latches_unchecked_clean(self):
        """ENOSPC/EIO on attempt=n write or checked=yes promote keeps checked=no,
        records attempt_result=clean if possible, latches unchecked, never leaves
        speakers unprotected."""
        for fail_on in ("attempt", "promote"):
            with self.subTest(fail_on=fail_on), tempfile.TemporaryDirectory() as d:
                env = self._env(d, with_old=False)
                fj = FakeSystemdJournal()
                c0 = fj.cursor()
                kv = {
                    "interface": "v2", "board": BOARD, "unit": UNIT, "bundle": env.b_new,
                    "trial_id": "t-eio", "mode": "upgrade", "checked": "no",
                    "commit_boot_id": env.boot_id, "commit_cursor": c0,
                    "attempt": "0", "attempt_result": "clean",
                }
                _write_text(env.iface, wiring.format_interface_kv(kv))
                _write_text(wiring.interface_checked_path(env.iface), wiring.format_interface_kv(wiring.expected_checked_kv(kv)))
                _write_text(
                    env.trial,
                    f"interface=v2\nboard={BOARD}\nunit={UNIT}\nboot_id={env.boot_id}\n"
                    f"pid=999999999\nstart_time=5\ntrial_id=t-eio\nbundle={env.b_new}\n"
                    f"journal_cursor={c0}\ncard_instance=AppleTestCard:100\n",
                )
                real_replace = os.replace

                def inject_eio(src, dst):
                    if str(dst) == env.iface:
                        if fail_on == "promote" and str(src).endswith(".checked"):
                            raise OSError(errno.ENOSPC, "disk full on promote")
                        if fail_on == "attempt" and not str(src).endswith(".checked"):
                            raise OSError(errno.ENOSPC, "disk full on attempt write")
                    return real_replace(src, dst)

                with contextlib.ExitStack() as es:
                    self._patch_gate(es, fj, env)
                    es.enter_context(mock.patch.object(os, "replace", inject_eio))
                    rc = gate._enforce_trial_teardown(
                        BOARD, UNIT, env.b_new, "999999999", "5", env.boot_id,
                        setting=env.iface, trial_path=env.trial, lock_path=env.lock,
                        state=env.state, v2_unit=V2_UNIT, conf_path=env.conf,
                        prep_lock_path=env.prep, card="0",
                    )
                self.assertEqual(rc, 0)
                self.assertFalse(fj.active)
                self.assertFalse(os.path.exists(env.trial))
                af = wiring.amp_fault_path(env.trial)
                self.assertTrue(os.path.exists(af))
                with open(af) as f:
                    self.assertIn("amp_fault=unchecked", f.read())
                pst, _ = wiring.persistent_interface_info(env.iface, BOARD, UNIT, state_dir=env.state)
                self.assertEqual(pst, "pending")

    def test_rollback_fault_writes_interface_none_rejected_old_then_amp_fault(self):
        """Fault during ROLLING_BACK(B_old) writes interface=none, rejected=B_old
        FIRST, then renames /run/trial -> /run/amp-fault."""
        with tempfile.TemporaryDirectory() as d:
            env = self._env(d, with_old=True)
            fj = FakeSystemdJournal()
            c0 = fj.cursor()
            kv = {
                "interface": "v2", "board": BOARD, "unit": UNIT, "bundle": env.b_old,
                "trial_id": "t-rbf", "mode": "rollback", "checked": "no",
                "commit_boot_id": env.boot_id, "commit_cursor": c0,
                "attempt": "0", "attempt_result": "clean",
            }
            _write_text(env.iface, wiring.format_interface_kv(kv))
            _write_text(wiring.interface_checked_path(env.iface), wiring.format_interface_kv(wiring.expected_checked_kv(kv)))
            _write_text(
                env.trial,
                f"interface=v2\nboard={BOARD}\nunit={UNIT}\nboot_id={env.boot_id}\n"
                f"pid=999999999\nstart_time=5\ntrial_id=t-rbf\nbundle={env.b_new}\n"
                f"old_bundle={env.b_old}\njournal_cursor={c0}\ncard_instance=AppleTestCard:100\n",
            )
            fj.fault_on_restart = True
            with contextlib.ExitStack() as es:
                self._patch_gate(es, fj, env)
                rc = gate._enforce_trial_teardown(
                    BOARD, UNIT, env.b_new, "999999999", "5", env.boot_id,
                    setting=env.iface, trial_path=env.trial, lock_path=env.lock,
                    state=env.state, v2_unit=V2_UNIT, conf_path=env.conf,
                    prep_lock_path=env.prep, card="0",
                )
            self.assertEqual(rc, 0)
            self.assertFalse(fj.active)
            self.assertFalse(os.path.exists(env.trial))
            self.assertTrue(os.path.exists(wiring.amp_fault_path(env.trial)))
            pst, pkv = wiring.persistent_interface_info(env.iface, BOARD, UNIT, state_dir=env.state)
            self.assertEqual(pst, "rejected")
            self.assertEqual(pkv["rejected"], env.b_old)

    def test_soft_reboot_keeps_amp_fault_off_and_recovers_dead_trial(self):
        """Soft reboot keeps /run and boot_id while processes die: R5 amp-fault
        stays OFF; dead trial in R3 with attempt=1, pending runs Step 5.0 before start."""
        with tempfile.TemporaryDirectory() as d:
            env = self._env(d, with_old=False)
            fj = FakeSystemdJournal()
            c0 = fj.cursor()
            # (a) R5 amp-fault stays OFF across soft reboot (same boot_id)
            af = wiring.amp_fault_path(env.trial)
            _write_text(af, f"interface=v2\nboot_id={env.boot_id}\namp_fault=confirmed\n")
            bid_path = os.path.join(d, "bid")
            _write_text(bid_path, f"{env.boot_id}\n")
            verdict, _ = wiring.admission_decision(
                BOARD, UNIT, setting_path=env.iface, state_dir=env.state,
                trial_path=env.trial, lock_path=env.lock, boot_id_path=bid_path,
            )
            self.assertEqual(verdict, "refuse_blocked")

            # (b) Soft reboot during R4 (attempt=1, pending, same boot_id, journal clean -> Step 5.0 recovers!)
            os.unlink(af)
            fj.add_start("inv-pre-soft", ready=True)
            kv = {
                "interface": "v2", "board": BOARD, "unit": UNIT, "bundle": env.b_new,
                "trial_id": "t-sr", "mode": "upgrade", "checked": "no",
                "commit_boot_id": env.boot_id, "commit_cursor": c0,
                "attempt": "1", "attempt_boot_id": env.boot_id, "attempt_result": "pending",
            }
            _write_text(env.iface, wiring.format_interface_kv(kv))
            _write_text(wiring.interface_checked_path(env.iface), wiring.format_interface_kv(wiring.expected_checked_kv(kv)))
            _write_text(
                env.trial,
                f"interface=v2\nboard={BOARD}\nunit={UNIT}\nboot_id={env.boot_id}\n"
                f"pid=999999999\nstart_time=5\ntrial_id=t-sr\nbundle={env.b_new}\n"
                f"journal_cursor={c0}\ncard_instance=AppleTestCard:100\n",
            )
            with contextlib.ExitStack() as es:
                self._patch_gate(es, fj, env)
                rc = gate._enforce_trial_teardown(
                    BOARD, UNIT, env.b_new, "999999999", "5", env.boot_id,
                    setting=env.iface, trial_path=env.trial, lock_path=env.lock,
                    state=env.state, v2_unit=V2_UNIT, conf_path=env.conf,
                    prep_lock_path=env.prep, card="0",
                )
            self.assertEqual(rc, 0)
            self.assertTrue(fj.active)
            pst, pkv = wiring.persistent_interface_info(env.iface, BOARD, UNIT, state_dir=env.state)
            self.assertEqual(pst, "v2")
            self.assertEqual(pkv["checked"], "yes")


class TestRealProcessKillsFreezesAndDeadlines(unittest.TestCase):
    """Real child processes: SIGKILL owner + SIGSTOP child provision holding
    inherited PREPARE_LOCK (pass_fds), O_CLOEXEC on UPGRADE_LOCK/ADMIT_LOCK,
    per-phase CLOCK_MONOTONIC pidfd watcher deadlines, and frozen external
    provision blocking cleanup."""

    def test_kill_owner_while_frozen_child_provision_holds_inherited_prepare_lock(self):
        """Kill owner (SIGKILL) + freeze (SIGSTOP) child provision:
        1. UPGRADE_LOCK and ADMIT_LOCK are freed immediately when owner dies (NOT inherited!).
        2. PREPARE_LOCK IS inherited via pass_fds and blocks cleanup until child exits.
        3. Once child resumes and exits, cleanup acquires PREPARE_LOCK cleanly."""
        with tempfile.TemporaryDirectory() as d:
            ulock = os.path.join(d, "upgrade.lock")
            alock = os.path.join(d, "admit.lock")
            plock = os.path.join(d, "prepare.lock")
            ready_r, ready_w = os.pipe()
            child_pid_file = os.path.join(d, "child.pid")

            owner_pid = os.fork()
            if owner_pid == 0:
                os.close(ready_r)
                try:
                    ufd = os.open(ulock, os.O_CREAT | os.O_RDWR | os.O_CLOEXEC, 0o600)
                    fcntl.flock(ufd, fcntl.LOCK_EX)
                    afd = os.open(alock, os.O_CREAT | os.O_RDWR | os.O_CLOEXEC, 0o600)
                    fcntl.flock(afd, fcntl.LOCK_EX)
                    pfd = os.open(plock, os.O_CREAT | os.O_RDWR | os.O_CLOEXEC, 0o600)
                    fcntl.flock(pfd, fcntl.LOCK_EX)
                    proc = subprocess.Popen(
                        [sys.executable, "-c", "import time; time.sleep(60)"],
                        pass_fds=(pfd,),
                    )
                    with open(child_pid_file, "w") as f:
                        f.write(str(proc.pid))
                    os.write(ready_w, b"1")
                    os.close(ready_w)
                    time.sleep(60)
                finally:
                    os._exit(0)

            os.close(ready_w)
            self.assertEqual(os.read(ready_r, 1), b"1")
            os.close(ready_r)
            child_pid = int(open(child_pid_file).read().strip())
            try:
                # Freeze child provision (SIGSTOP) and kill owner (SIGKILL)!
                os.kill(child_pid, signal.SIGSTOP)
                os.kill(owner_pid, signal.SIGKILL)
                os.waitpid(owner_pid, 0)

                # UPGRADE_LOCK and ADMIT_LOCK MUST be free immediately (O_CLOEXEC)!
                self.assertFalse(wiring.upgrade_lock_held(ulock))
                self.assertFalse(wiring.admit_lock_held(alock))

                # PREPARE_LOCK MUST still be held by frozen orphan child provision!
                self.assertIsNone(gate._acquire_prepare_lock(plock, timeout_s=0.3))

                # Kill/resume child -> PREPARE_LOCK freed immediately!
                os.kill(child_pid, signal.SIGKILL)
                for _ in range(40):
                    fd = gate._acquire_prepare_lock(plock, timeout_s=0.05)
                    if fd is not None:
                        gate._release_prepare_lock(fd)
                        break
                else:
                    self.fail("PREPARE_LOCK never freed after child provision died")
            finally:
                with contextlib.suppress(ProcessLookupError):
                    os.kill(child_pid, signal.SIGKILL)

    def test_watcher_monotonic_deadline_kills_frozen_owner_via_pidfd(self):
        """Frozen (SIGSTOP) owner in pre-commit and final-check phases is killed
        strictly via pidfd_send_signal(SIGKILL) when CLOCK_MONOTONIC deadline expires."""
        for phase in ("pre_commit", "final_check"):
            with self.subTest(phase=phase), tempfile.TemporaryDirectory() as d:
                store = os.path.join(d, "store")
                state = os.path.join(d, "state")
                os.makedirs(state)
                b_new = _mk_bundle(store, "new", "NEW")
                iface = os.path.join(store, "interface")
                if phase == "final_check":
                    _write_text(iface, wiring.format_interface_kv({
                        "interface": "v2", "board": BOARD, "unit": UNIT, "bundle": b_new,
                        "trial_id": "t-dl", "mode": "upgrade", "checked": "no", "attempt": "1",
                    }))
                proc = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"])
                try:
                    st = wiring.proc_start_time(proc.pid)
                    os.kill(proc.pid, signal.SIGSTOP)
                    with mock.patch.object(gate, "PRE_COMMIT_DEADLINE_S", 0.25), \
                         mock.patch.object(gate, "FINAL_CHECK_DEADLINE_S", 0.25):
                        t0 = time.monotonic()
                        gate._wait_pid_exit(
                            proc.pid, st, setting=iface, board=BOARD, unit=UNIT, state=state,
                        )
                        dt = time.monotonic() - t0
                    rc = proc.wait(timeout=2)
                    self.assertEqual(rc, -signal.SIGKILL)
                    self.assertLess(dt, 3.0)
                finally:
                    with contextlib.suppress(ProcessLookupError):
                        proc.kill()
                    with contextlib.suppress(Exception):
                        proc.wait(timeout=2)

    def test_frozen_external_provision_blocks_cleanup_without_commit_or_restart(self):
        """Frozen external provision holding PREPARE_LOCK blocks cleanup (returns 1,
        keeps /run/trial, zero restarts)."""
        with tempfile.TemporaryDirectory() as d:
            store = os.path.join(d, "store")
            state = os.path.join(d, "state")
            run_d = os.path.join(d, "run")
            os.makedirs(state)
            os.makedirs(run_d)
            b_new = _mk_bundle(store, "new", "NEW")
            iface = os.path.join(store, "interface")
            trial = os.path.join(run_d, "trial")
            lock = os.path.join(run_d, "upgrade.lock")
            prep = os.path.join(run_d, "prepare.lock")
            conf = os.path.join(d, "conf")
            fj = FakeSystemdJournal(active=True)
            c0 = fj.cursor()
            _write_text(
                trial,
                f"interface=v2\nboard={BOARD}\nunit={UNIT}\nboot_id=boot-1\n"
                f"pid=999999999\nstart_time=5\ntrial_id=t-fp\nbundle={b_new}\n"
                f"journal_cursor={c0}\ncard_instance=AppleTestCard:100\n",
            )
            pfd = os.open(prep, os.O_CREAT | os.O_RDWR, 0o600)
            fcntl.flock(pfd, fcntl.LOCK_EX)
            try:
                with mock.patch.object(gate.subprocess, "run", fj.run), \
                     mock.patch.object(wiring.subprocess, "run", fj.run), \
                     mock.patch.object(gate, "PREPARE_LOCK_WAIT_S", 0.2), \
                     mock.patch.object(gate, "CLEANUP_BACKOFF_S", 0), \
                     mock.patch.object(wiring, "boot_id", lambda *a, **k: "boot-1"):
                    rc = gate._enforce_trial_teardown(
                        BOARD, UNIT, b_new, "999999999", "5", "boot-1",
                        setting=iface, trial_path=trial, lock_path=lock,
                        state=state, v2_unit=V2_UNIT, conf_path=conf,
                        prep_lock_path=prep, card="0",
                    )
                self.assertEqual(rc, 1)
                self.assertTrue(os.path.exists(trial))
                self.assertEqual(fj.restarts, 0)
            finally:
                os.close(pfd)

    def test_global_healthy_mac_single_interruption_matrix(self):
        """Global healthy-Mac invariant: on a healthy Mac (good hardware + good
        tuning), any single interruption (kill, freeze, graceful reboot/SIGTERM,
        or power cut outside an unfinished last start) across R0-R4 results in
        speakers playing (checked=yes, v2 active, zero leftover /run/trial or
        amp-fault) after at most one more boot."""
        cases = (
            ("R1_kill_on_V", True, "R1", "kill"),
            ("R2_kill_on_V", True, "R2", "kill"),
            ("R1_powercut_on_V", True, "R1", "powercut"),
            ("R3_att0_kill_on_U", False, "R3_att0", "kill"),
            ("R3_att0_powercut_on_U", False, "R3_att0", "powercut"),
            ("R3_att1_clean_powercut_on_U", False, "R3_clean", "powercut"),
            ("R4_kill_mid_start_on_U", False, "R4_pending", "kill"),
            ("R3_rollback_powercut_on_V", True, "R3_rollback", "powercut"),
        )
        for name, has_old, state_kind, event in cases:
            with self.subTest(name=name), tempfile.TemporaryDirectory() as d:
                store = os.path.join(d, "store")
                state = os.path.join(d, "state")
                run_d = os.path.join(d, "run")
                os.makedirs(state)
                os.makedirs(run_d)
                b_old = _mk_bundle(store, "old", "OLD") if has_old else ""
                b_new = _mk_bundle(store, "new", "NEW")
                iface = os.path.join(store, "interface")
                trial = os.path.join(run_d, "trial")
                lock = os.path.join(run_d, "upgrade.lock")
                prep = os.path.join(run_d, "prepare.lock")
                conf = os.path.join(d, "conf")
                fj = FakeSystemdJournal()
                c0 = fj.cursor()
                boot_cur = "boot-1"

                if state_kind in ("R1", "R2"):
                    _write_text(iface, f"v2\nboard={BOARD}\nunit={UNIT}\nbundle={b_old}\nchecked=yes\n")
                    _write_text(conf, f"SGV2_TUNING={b_new}\n")
                    if state_kind == "R2":
                        fj.active = True
                        fj.cur_inv = "inv-trial"
                        fj.add_start("inv-trial", ready=True)
                    if event != "powercut":
                        _write_text(
                            trial,
                            f"interface=v2\nboard={BOARD}\nunit={UNIT}\nboot_id={boot_cur}\n"
                            f"pid=999999999\nstart_time=5\ntrial_id=tm\nbundle={b_new}\n"
                            f"old_bundle={b_old}\nold_inv_id=inv0\n"
                            f"journal_cursor={c0}\ncard_instance=AppleTestCard:100\n",
                        )
                elif state_kind == "R3_att0":
                    kv = {"interface": "v2", "board": BOARD, "unit": UNIT, "bundle": b_new,
                          "trial_id": "tm", "mode": "upgrade", "checked": "no",
                          "commit_boot_id": "boot-1", "commit_cursor": c0,
                          "attempt": "0", "attempt_result": "clean"}
                    _write_text(iface, wiring.format_interface_kv(kv))
                    _write_text(wiring.interface_checked_path(iface), wiring.format_interface_kv(wiring.expected_checked_kv(kv)))
                    if event != "powercut":
                        _write_text(
                            trial,
                            f"interface=v2\nboard={BOARD}\nunit={UNIT}\nboot_id={boot_cur}\n"
                            f"pid=999999999\nstart_time=5\ntrial_id=tm\nbundle={b_new}\n"
                            f"journal_cursor={c0}\ncard_instance=AppleTestCard:100\n",
                        )
                elif state_kind == "R3_clean":
                    kv = {"interface": "v2", "board": BOARD, "unit": UNIT, "bundle": b_new,
                          "trial_id": "tm", "mode": "upgrade", "checked": "no",
                          "commit_boot_id": "boot-1", "commit_cursor": c0,
                          "attempt": "1", "attempt_boot_id": "boot-1", "attempt_result": "clean"}
                    _write_text(iface, wiring.format_interface_kv(kv))
                elif state_kind == "R4_pending":
                    fj.add_start("inv-prev", ready=True)
                    kv = {"interface": "v2", "board": BOARD, "unit": UNIT, "bundle": b_new,
                          "trial_id": "tm", "mode": "upgrade", "checked": "no",
                          "commit_boot_id": "boot-1", "commit_cursor": c0,
                          "attempt": "1", "attempt_boot_id": "boot-1", "attempt_result": "pending"}
                    _write_text(iface, wiring.format_interface_kv(kv))
                    _write_text(wiring.interface_checked_path(iface), wiring.format_interface_kv(wiring.expected_checked_kv(kv)))
                    _write_text(
                        trial,
                        f"interface=v2\nboard={BOARD}\nunit={UNIT}\nboot_id={boot_cur}\n"
                        f"pid=999999999\nstart_time=5\ntrial_id=tm\nbundle={b_new}\n"
                        f"journal_cursor={c0}\ncard_instance=AppleTestCard:100\n",
                    )
                elif state_kind == "R3_rollback":
                    kv = {"interface": "v2", "board": BOARD, "unit": UNIT, "bundle": b_old,
                          "trial_id": "tm", "mode": "rollback", "checked": "no",
                          "commit_boot_id": "boot-1", "commit_cursor": c0,
                          "attempt": "0", "attempt_result": "clean"}
                    _write_text(iface, wiring.format_interface_kv(kv))

                if event == "powercut":
                    boot_cur = "boot-2"

                with mock.patch.object(gate.subprocess, "run", fj.run), \
                     mock.patch.object(wiring.subprocess, "run", fj.run), \
                     mock.patch.object(gate.time, "sleep", lambda *_: None), \
                     mock.patch.object(gate, "CLEANUP_BACKOFF_S", 0), \
                     mock.patch.object(gate, "RESTART_BACKOFFS", (0, 0, 0)), \
                     mock.patch.object(gate, "GRANT_WAIT_S", 1.0), \
                     mock.patch.object(gate, "_run_child_provision_for_rollback", lambda *a, **k: True), \
                     mock.patch.object(wiring, "boot_id", lambda *a, **k: boot_cur), \
                     mock.patch.object(wiring, "card_instance_id", lambda *a, **k: "AppleTestCard:100"), \
                     mock.patch.object(wiring, "expected_fault_amps", lambda *a, **k: [("Left Woofer Amp Fault Status", "0-0038")]):
                    rc = gate._enforce_trial_teardown(
                        BOARD, UNIT, b_new,
                        "" if event == "powercut" else "999999999",
                        "" if event == "powercut" else "5",
                        "" if event == "powercut" else "boot-1",
                        setting=iface, trial_path=trial, lock_path=lock,
                        state=state, v2_unit=V2_UNIT, conf_path=conf,
                        prep_lock_path=prep, card="0",
                    )
                self.assertEqual(rc, 0, name)
                self.assertFalse(os.path.exists(trial), name)
                self.assertFalse(os.path.exists(wiring.amp_fault_path(trial)), name)
                pst, pkv = wiring.persistent_interface_info(iface, BOARD, UNIT, state_dir=state)
                self.assertEqual(pst, "v2", (name, pst, pkv))
                self.assertEqual(pkv.get("checked", "yes"), "yes", name)
                if state_kind not in ("R1", "R2") or event != "powercut":
                    self.assertTrue(fj.active, name)


class TestReviewRegressionSuite(unittest.TestCase):
    """Targeted regression tests for review findings on cand/jan3-speakers."""

    def test_stop_and_deactivate_with_real_provision_under_prepare_lock(self):
        """_stop_and_deactivate passes SGV2_PREPARE_LOCK_PID + pass_fds when the
        gate holds PREPARE_LOCK so the real speakerguardd-provision deactivate
        removes v2 graph files immediately instead of deadlocking until 15 s."""
        prov_src = os.path.join(_SESSION_DIR, "speakerguardd-provision")
        with tempfile.TemporaryDirectory() as d:
            root_dir = os.path.join(d, "root")
            gd = os.path.join(root_dir, "run/speakerguardd-graph")
            os.makedirs(os.path.join(gd, "raw"), exist_ok=True)
            os.makedirs(os.path.join(root_dir, "etc/speakerguardd"), exist_ok=True)
            marker = os.path.join(gd, "raw", "50-v2.conf")
            bin_dir = os.path.join(d, "bin")
            os.makedirs(bin_dir, exist_ok=True)
            prov_wrap = os.path.join(bin_dir, "prov")
            _write_text(prov_wrap, f'#!/bin/sh\nexec "{sys.executable}" -I "{prov_src}" --root "{root_dir}" "$@"\n')
            os.chmod(prov_wrap, 0o755)
            sc_wrap = os.path.join(bin_dir, "systemctl")
            _write_text(
                sc_wrap,
                '#!/bin/sh\ncase "$*" in *show*) echo ActiveState=inactive; echo SubState=dead; '
                'echo Job=; echo MainPID=0; echo ControlPID=0;; esac\nexit 0\n',
            )
            os.chmod(sc_wrap, 0o755)
            old_path = os.environ.get("PATH", "")
            os.environ["PATH"] = bin_dir + ":" + old_path
            try:
                with mock.patch.object(gate, "_provision_bin", lambda: prov_wrap):
                    for held in (False, True):
                        _write_text(marker, "x\n")
                        fd = gate._acquire_prepare_lock(os.path.join(gd, "prepare.lock")) if held else None
                        try:
                            t0 = time.monotonic()
                            ok = gate._stop_and_deactivate(V2_UNIT)
                            elapsed = time.monotonic() - t0
                        finally:
                            if fd is not None:
                                gate._release_prepare_lock(fd)
                        self.assertTrue(ok, f"held={held}")
                        self.assertLess(elapsed, 5.0, f"held={held} deadlocked for {elapsed:.1f}s")
                        self.assertFalse(os.path.exists(marker), f"held={held}: v2 graph file stayed behind")
            finally:
                os.environ["PATH"] = old_path

    def test_seat_moved_retry_arms_distinct_prep_watcher_and_switches(self):
        """A SeatMoved retry in _cmd_run gets a fresh watcher unit name even
        while attempt 1's watcher still waits on the living owner, so the second
        attempt succeeds without writing refused.json."""
        import test_upgrade as TU

        # Part A: direct _arm_prep_watcher called twice with same trial_id.
        names = []
        loaded = set()
        with tempfile.TemporaryDirectory() as d:
            a = types.SimpleNamespace(store=os.path.join(d, "store"), trial_setting=os.path.join(d, "run", "trial"))

            def fake_run(cmd, **kw):
                u = [c for c in cmd if str(c).startswith("--unit=")][0]
                names.append(u)
                if u in loaded:
                    return subprocess.CompletedProcess(cmd, 1, "", "Unit was already loaded or has a fragment file.")
                loaded.add(u)
                return subprocess.CompletedProcess(cmd, 0, "", "")

            real_isdir = os.path.isdir
            with mock.patch.object(up, "_REAL_SYSTEMCTL", up.systemctl), \
                 mock.patch.object(up, "run", fake_run), \
                 mock.patch.object(up, "tool", lambda n: "/x/" + n), \
                 mock.patch.object(up, "v2_unit", lambda: V2_UNIT), \
                 mock.patch.object(up.shutil, "which", lambda n: "/usr/bin/" + n), \
                 mock.patch.object(up.os.path, "isdir", lambda p: True if p == "/run/systemd/system" else real_isdir(p)), \
                 mock.patch.object(up, "boot_id", lambda *x: "boot-1"):
                for _ in range(2):
                    up.write_trial(a, BOARD, UNIT, bundle_path="/b", journal_cursor="s=1", trial_id="1-1-abcdef01")
                    up._arm_prep_watcher(a, BOARD, UNIT, a.trial_setting, "/b", "v2-only")
                    up.clear_trial(path=a.trial_setting)
        self.assertEqual(len(names), 2)
        self.assertEqual(len(set(names)), 2, f"duplicate prep watcher names: {names}")

        # Part B: end-to-end cmd_run with SeatMoved on attempt 1 and live watcher 1.
        H = TU.FirstBootNoSeatRetry()
        real_arm = up._arm_prep_watcher
        loaded2, units2 = set(), []

        def arm_live(a, board, unit_id, trial_path, bundle_path, mode):
            def run_sr(cmd, **kw):
                u = [c for c in cmd if str(c).startswith("--unit=")]
                if not u:
                    return subprocess.CompletedProcess(cmd, 0, "", "")
                units2.append(u[0])
                if u[0] in loaded2:
                    return subprocess.CompletedProcess(cmd, 1, "", "Unit was already loaded or has a fragment file.")
                loaded2.add(u[0])
                return subprocess.CompletedProcess(cmd, 0, "", "")

            with mock.patch.object(up, "_REAL_SYSTEMCTL", up.systemctl), \
                 mock.patch.object(up, "run", run_sr), \
                 mock.patch.object(up.shutil, "which", lambda n: "/usr/bin/" + n):
                return real_arm(a, board, unit_id, trial_path, bundle_path, mode)

        calls = [0]

        def prov_seat_move(store, a):
            calls[0] += 1
            if calls[0] == 1:
                raise up.SeatMoved("seat0's session changed during the check")

        with mock.patch.object(up, "_arm_prep_watcher", arm_live), \
             mock.patch.object(up, "seat0_host", lambda *a: "alice"), \
             mock.patch.object(up, "provision", prov_seat_move):
            r = H.run_upgrade(at_boot=True, prov_rc=0, mode="v2-only", sessions=("a", "b"))
        self.assertEqual(r["rc"], 0, r)
        self.assertIsNone(r["exc"])
        self.assertEqual(calls[0], 2)
        self.assertFalse(r["refused_exists"])
        self.assertEqual(len(units2), 2)
        self.assertEqual(len(set(units2)), 2, f"duplicate unit names: {units2}")

    def test_retry_rejected_on_verified_mac_with_old_tuning(self):
        """--retry-rejected on a verified Mac with working B_old (checked=yes +
        rejected=B_new) strips rejected=/reason= while preserving B_old so both
        child provision and trial v2 start pass admission_decision."""
        b_old_files = {"manifest.json": json.dumps({"unit_id": UNIT, "aid": "AID34", "macos_build": "27.1"}).encode()}
        b_new_files = {"manifest.json": json.dumps({"unit_id": UNIT, "aid": "AID34", "macos_build": "27.2"}).encode()}
        prov_meta = {"source": "ipsw", "aid": "AID34", "macos_build": "27.2"}

        def run_case(*, retry_rejected, force):
            admit_checks = []
            with tempfile.TemporaryDirectory() as d:
                store_dir = os.path.join(d, "store")
                store = up.Store(store_dir)
                store.ensure()
                p_old = store.ensure_bundle(b_old_files)
                p_new = store.ensure_bundle(b_new_files)
                store.save({"switched": True, "bundle": p_old, "digest": up.digest(b_old_files)})
                up.write_interface_kv(store.interface, {
                    "interface": "v2", "board": BOARD, "unit": UNIT,
                    "bundle": p_old, "checked": "yes", "rejected": p_new, "reason": "possible",
                })
                ident = types.SimpleNamespace(board=BOARD, unit=UNIT, acoustic=34, spts=b"ts", matches_dt=lambda: True)
                tpath = os.path.join(d, "run", "trial")
                lpath = os.path.join(d, "run", "upgrade.lock")
                a = types.SimpleNamespace(
                    store=store_dir, adt=None, at_boot=False, force=force,
                    retry_rejected=retry_rejected, no_switch=False,
                    seat_pending=os.path.join(d, "run", "seat-pending"),
                    notice=os.path.join(d, "run", "motd"),
                    desktop_notice=os.path.join(d, "run", "desktop"),
                    trial_setting=tpath, prepare_lock=os.path.join(d, "run", "prepare.lock"),
                    scratch=os.path.join(d, "scratch"),
                    chosen=up.collect.CHOSEN_SPID, installer_dirs=[], ipsw=None,
                )

                def prov_check_admit(st_obj, args_obj):
                    apath = wiring.admit_lock_path(tpath)
                    lfd = os.open(lpath, os.O_RDWR | os.O_CREAT, 0o600)
                    afd = os.open(apath, os.O_RDWR | os.O_CREAT, 0o600)
                    fcntl.flock(lfd, fcntl.LOCK_EX)
                    fcntl.flock(afd, fcntl.LOCK_EX)
                    os.write(lfd, f"pid={os.getpid()}\nstart_time={wiring.proc_start_time(os.getpid())}\n".encode())
                    try:
                        cur_bid = up.boot_id()
                        with mock.patch.object(wiring, "boot_id", lambda *x, **k: cur_bid):
                            v_child, d_child = wiring.admission_decision(
                                BOARD, UNIT,
                                setting_path=st_obj.interface, state_dir=up.STATE_V2,
                                trial_path=tpath, lock_path=lpath, is_child_prepare=True,
                            )
                            v_start, d_start = wiring.admission_decision(
                                BOARD, UNIT,
                                setting_path=st_obj.interface, state_dir=up.STATE_V2,
                                trial_path=tpath, lock_path=lpath, is_child_prepare=False,
                            )
                        admit_checks.append((v_child, d_child, v_start, d_start))
                    finally:
                        os.close(afd)
                        os.close(lfd)
                    pst, pkv = up.read_interface_state(st_obj.interface, BOARD, UNIT)
                    self.assertEqual(pst, "v2")
                    self.assertEqual(pkv.get("bundle"), p_old)
                    self.assertNotIn("rejected", pkv)
                    self.assertNotIn("reason", pkv)

                patches = [
                    (up.collect, "Identity", lambda *x, **k: ident),
                    (up, "refusal_key", lambda *x, **k: "k-rr"),
                    (up, "wait_interface_mode", lambda *x, **k: ("v2-only", "0")),
                    (up, "interface_mode", lambda: ("v2-only", "0")),
                    (up, "boot_mode", lambda: "v2-only"),
                    (up, "card_identity", lambda c: "AppleTestCard"),
                    (up, "same_speaker_card", lambda *x, **k: None),
                    (up, "capture_card_instance", lambda *x, **k: "AppleTestCard:100"),
                    (up, "read_amp_fault_status", lambda *x, **k: ("clean", "")),
                    (up, "check_hardware_post_stop", lambda *x, **k: ("clean", "")),
                    (up, "acquire_waiting", lambda *x, **k: (b_new_files, prov_meta)),
                    (up, "v2_owns_speakers", lambda *x, **k: True),
                    (up, "tool", lambda n: "/usr/libexec/speakerguardd/" + n),
                    (up, "provision", prov_check_admit),
                    (up, "selfcheck", lambda *x, **k: False),
                    (up, "systemctl", lambda *args: subprocess.CompletedProcess(args, 0, "", "")),
                    (up, "wait_v2", lambda *x, **k: True),
                    (up, "graph_deactivate", lambda: None),
                    (up, "seat0_session", lambda: "1"),
                    (up, "seat0_host", lambda *x: "alice"),
                    (up, "read_v2_user", lambda: "alice"),
                    (up, "say", lambda m: None),
                ]
                with contextlib.ExitStack() as es:
                    for obj, attr, val in patches:
                        es.enter_context(mock.patch.object(obj, attr, val))
                    try:
                        rc = up.cmd_run(a)
                        return rc, None, admit_checks, up.read_interface_state(store.interface, BOARD, UNIT)
                    except Exception as exc:
                        return None, exc, admit_checks, up.read_interface_state(store.interface, BOARD, UNIT)

        # Control: without --retry-rejected (even with --force), B_new is refused and rejected= stays on disk.
        rc_no, exc_no, checks_no, (pst_no, pkv_no) = run_case(retry_rejected=False, force=True)
        self.assertIsInstance(exc_no, up.Refused)
        self.assertIn("--retry-rejected", str(exc_no))
        self.assertEqual(checks_no, [])
        self.assertEqual(pst_no, "v2")
        self.assertIn("rejected", pkv_no)

        # Explicit --retry-rejected (without --force): bypasses "nothing to do", strips rejected=/reason=,
        # admits BOTH child prepare and trial start, and promotes B_new!
        rc_ok, exc_ok, checks_ok, (pst_ok, pkv_ok) = run_case(retry_rejected=True, force=False)
        self.assertIsNone(exc_ok, exc_ok)
        self.assertEqual(rc_ok, up.EXIT_OK)
        self.assertEqual(len(checks_ok), 1)
        v_child, d_child, v_start, d_start = checks_ok[0]
        self.assertEqual(v_child, "admit_child_prepare", d_child)
        self.assertEqual(v_start, "admit_trial", d_start)
        self.assertEqual(pst_ok, "v2")
        self.assertEqual(pkv_ok.get("checked"), "yes")
        self.assertNotIn("rejected", pkv_ok)

    def test_rejected_boot_and_cached_refusal_notices_name_retry_rejected(self):
        """Both first boot refusal and next-boot cached refused.json keep the
        exact --retry-rejected command in BOTH desktop notice and MOTD notice."""
        import test_upgrade as TU

        H = TU.FirstBootNoSeatRetry()
        want_cmd = "sudo aurora-speaker-upgrade run --retry-rejected"

        for legacy in (False, True):
            for mode in ("v2-only", "dual"):
                with self.subTest(legacy=legacy, mode=mode):
                    saved = {}

                    def setup(up_, store, ident, a):
                        store.ensure()
                        b = {"manifest.json": json.dumps({
                            "unit_id": ident.unit, "board": ident.board, "aid": "AID34", "macos_build": "27.2",
                        }).encode()}
                        p = store.ensure_bundle(b)
                        if legacy:
                            store.put_bundle(b)
                        store.save({"switched": True, "bundle": p, "digest": up_.digest(b)})
                        up_.write_interface_kv(store.interface, {
                            "interface": "none", "board": ident.board, "unit": ident.unit,
                            "rejected": p, "reason": "possible",
                        })
                        saved["store_root"] = store.root
                        saved["refused_path"] = os.path.join(store.root, "refused.json")

                    r1 = H.run_upgrade(at_boot=True, prov_rc=0, mode=mode, store_setup=setup, acoustic=34)
                    self.assertIsNotNone(r1["exc"])
                    self.assertIn(want_cmd, r1["desktop_notice"], f"desktop notice lost command: {r1['desktop_notice']!r}")
                    self.assertIn(want_cmd, r1["notice"], f"MOTD notice lost command: {r1['notice']!r}")
                    self.assertNotIn("/bundles/", r1["desktop_notice"])
                    self.assertTrue(r1["refused_exists"])

        # Boot 2: cached refused.json hit also writes both notices with --retry-rejected!
        with tempfile.TemporaryDirectory() as d:
            store_dir = os.path.join(d, "store")
            os.makedirs(store_dir, exist_ok=True)
            notice_p = os.path.join(d, "motd")
            dnotice_p = os.path.join(d, "desktop")
            ident = types.SimpleNamespace(board=BOARD, unit=UNIT, acoustic=34, matches_dt=lambda: True)
            a = types.SimpleNamespace(
                store=store_dir, adt=None, at_boot=True, force=False, retry_rejected=False,
                notice=notice_p, desktop_notice=dnotice_p,
                seat_pending=os.path.join(d, "seat-pending"),
                trial_setting=os.path.join(d, "trial"),
                prepare_lock=os.path.join(d, "prepare.lock"),
                installer_dirs=[],
            )
            fake_key = "k-cached-rej"
            with open(os.path.join(store_dir, "refused.json"), "w") as f:
                json.dump({
                    "key": fake_key,
                    "reason": "speaker tuning da84cdbce2fb was previously rejected after a fault or interrupted check; "
                              "run 'sudo aurora-speaker-upgrade run --retry-rejected' to verify and enable speakers",
                    "when": "2027-01-02T09:00:00+1100",
                }, f)
            with mock.patch.object(up.collect, "Identity", lambda *x, **k: ident), \
                 mock.patch.object(up, "refusal_key", lambda *x, **k: fake_key), \
                 mock.patch.object(up, "boot_mode", lambda: "dual"), \
                 mock.patch.object(up, "say", lambda m: None):
                rc2 = up.cmd_run(a)
            self.assertEqual(rc2, up.EXIT_OK)
            with open(dnotice_p) as f:
                dn2 = f.read()
            with open(notice_p) as f:
                mn2 = f.read()
            self.assertIn(want_cmd, dn2, dn2)
            self.assertIn(want_cmd, mn2, mn2)

    def test_step3_unreadable_fault_or_missing_cursor_pauses_exponentially(self):
        """Step 3 pauses 1..30 s (growing exponentially) AFTER releasing
        UPGRADE_LOCK whenever fault controls are unreadable or no boot journal
        cursor is available, so neither a 100 ms spin loop nor a lock block
        against manual `aurora-speaker-upgrade run` occurs; also verifies
        _acquire_admit_lock never pollutes _held_prepare_fds."""
        with tempfile.TemporaryDirectory() as d:
            before_fds = list(gate._held_prepare_fds)
            afd = gate._acquire_admit_lock(os.path.join(d, "admit.lock"))
            self.assertIsNotNone(afd)
            try:
                self.assertEqual(list(gate._held_prepare_fds), before_fds)
            finally:
                gate._release_admit_lock(afd)

        for reason in ("amixer_incomplete", "no_cursor"):
            with self.subTest(reason=reason), tempfile.TemporaryDirectory() as d:
                env = TestStep5AndWatcherStateMachine()._env(d, boot_id_val="boot-2", with_old=True)
                _write_text(env.iface, wiring.format_interface_kv({
                    "interface": "v2", "board": BOARD, "unit": UNIT, "bundle": env.b_new,
                    "old_bundle": env.b_old, "trial_id": "t-p", "mode": "upgrade", "checked": "no",
                    "commit_boot_id": "boot-1", "attempt": "0", "attempt_result": "clean",
                }))
                fj = FakeSystemdJournal()
                if reason == "amixer_incomplete":
                    fj.amixer_incomplete = True
                slept = []
                lock_states = []

                def on_sleep(s):
                    slept.append(s)
                    with mock.patch.object(up, "LOCK", env.lock):
                        try:
                            with up.locked(sleep=lambda _: None):
                                lock_states.append("free")
                        except up.Retry as exc:
                            lock_states.append(str(exc))

                with contextlib.ExitStack() as es:
                    TestStep5AndWatcherStateMachine()._patch_gate(es, fj, env)
                    es.enter_context(mock.patch.object(gate, "CLEANUP_BACKOFF_S", 1.0))
                    if hasattr(gate, "CLEANUP_BACKOFF_MAX_S"):
                        es.enter_context(mock.patch.object(gate, "CLEANUP_BACKOFF_MAX_S", 30.0))
                    es.enter_context(mock.patch.object(gate.time, "sleep", on_sleep))
                    if reason == "no_cursor":
                        es.enter_context(mock.patch.object(wiring, "capture_journal_cursor", lambda *a, **k: ""))
                    rcs = [
                        gate._enforce_trial_teardown(
                            BOARD, UNIT, "", "", "", "",
                            setting=env.iface, trial_path=env.trial, lock_path=env.lock,
                            state=env.state, v2_unit=V2_UNIT, conf_path=env.conf,
                            prep_lock_path=env.prep, card=None,
                        )
                        for _ in range(6)
                    ]
                self.assertEqual(rcs, [1, 1, 1, 1, 1, 1])
                self.assertEqual(slept, [1.0, 2.0, 4.0, 8.0, 16.0, 30.0])
                self.assertEqual(lock_states, ["free"] * 6, f"UPGRADE_LOCK held during sleep: {lock_states}")

    def test_cleanup_trial_timeout_fits_step5_budget(self):
        """cleanup-trial callers and aurora-speaker-upgrade.service allow at
        least the 480 s Step 5 / final-check deadline (no 120 s premature kill)."""
        seen_timeouts = []

        def fake_run(cmd, **kw):
            seen_timeouts.append(kw.get("timeout"))
            return subprocess.CompletedProcess(cmd, 0, "", "")

        with tempfile.TemporaryDirectory() as d:
            store_dir = os.path.join(d, "store")
            os.makedirs(store_dir, exist_ok=True)
            tpath = os.path.join(d, "trial")
            _write_text(tpath, "interface=v2\n")
            a = types.SimpleNamespace(store=store_dir, trial_setting=tpath)
            real_isdir = os.path.isdir
            with mock.patch.object(up, "tool", lambda n: "/x/gate"), \
                 mock.patch.object(up, "interface_mode", lambda: ("v2-only", "0")), \
                 mock.patch.object(up, "v2_unit", lambda: V2_UNIT), \
                 mock.patch.object(up, "run", fake_run), \
                 mock.patch.object(up, "_REAL_SYSTEMCTL", up.systemctl), \
                 mock.patch.object(up.os.path, "isdir", lambda p: True if p == "/run/systemd/system" else real_isdir(p)):
                up.cmd_cleanup_trial(a)
                up._teardown_dead_trial_already_locked(tpath, store_dir=store_dir)
        self.assertEqual(len(seen_timeouts), 2)
        for t in seen_timeouts:
            self.assertIsNotNone(t)
            self.assertGreaterEqual(t, 480)
        self.assertGreaterEqual(getattr(up, "CLEANUP_TRIAL_TIMEOUT_S", 0), 480)

        unit_path = os.path.join(_UPGRADE_ROOT, "systemd/aurora-speaker-upgrade.service")
        with open(unit_path) as f:
            unit_text = f.read()
        m = re.search(r"^TimeoutStopSec=(\d+)$", unit_text, re.M)
        self.assertIsNotNone(m, "aurora-speaker-upgrade.service missing TimeoutStopSec=")
        self.assertGreaterEqual(int(m.group(1)), 480)


if __name__ == "__main__":
    unittest.main()
