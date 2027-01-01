# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Aurora Silicon Contributors
"""aurora-speaker-upgrade: put this Mac's speakers on speakerguardd v2,
with this Mac's own tuning.

    aurora-speaker-upgrade [run] [--ipsw URL] [--no-switch]
    aurora-speaker-upgrade --check [--json FILE]                (dry run: /run only, nothing stored or switched)
    aurora-speaker-upgrade status
    aurora-speaker-upgrade collect --out DIR                   (no switch; for checks)
    aurora-speaker-upgrade interface-apply                     (what speakerguardd-gate interface does; kept for scripts)

1. The tuning bundle, the installer's own, built from one source only:
   Apple's restore image of the pinned macOS release (27.2, the speaker
   safety stack's), read by HTTP ranges (ipsw.py). Never from an installed
   macOS, an older bundle or another build; no restore image, no bundle.
   Only this unit's own values come from the Mac (unit.py: the ADT, the
   boot chain's speaker ID, and this unit's installer speaker ID fallback
   when the boot chain lacks one). Short lsm2 presets are filled on Linux
   directly from the pinned restore image's AudioDSP component. Nothing is
   guessed.
2. It is stored root-only in /var/lib/aurora-speaker-upgrade (0700), never
   packaged or sent anywhere.
3. speakerguardd v2 compiles it and its self-check proves it, silently.
4. Only on a pass, the kernel's speaker protection interface switches to v2.
   Any failure switches nothing and starts no older speaker daemon.

speakerguardd v2 is the only speaker protection. This tool never starts,
enables or hands the speakers to an older daemon (speakersafetyd,
speakerguardd 0.1), and never writes the kernel's interface back to the
volume lock ("Speaker Volume Unlock"). `--revert` (and `--purge`) are gone:
there is nothing to go back to. They are refused with that reason, and
nothing changes.
"""
import argparse
import contextlib
import errno
import fcntl
import hashlib
import json
import logging
import os
import pwd
import re
import secrets
import shlex
import shutil
import signal
import stat
import subprocess
import sys
import tempfile
import threading
import time
import urllib.error

from . import collect, fill_provider, ipsw, lsm2_schema, unit
from .asahi_firmware import aea_ro, apfs_ro
from .asahi_firmware import audio_tuning

log = logging.getLogger("aurora-speaker-upgrade")

STORE = "/var/lib/aurora-speaker-upgrade"
LOCK = "/run/aurora-speaker-upgrade.lock"
SEAT_PENDING = "/run/aurora-speaker-upgrade/seat-pending"
TRIAL_SETTING = "/run/aurora-speaker-upgrade/trial"
AMP_FAULT_MARKER = "/run/aurora-speaker-upgrade/amp-fault"
BOOT_ID_PATH = "/proc/sys/kernel/random/boot_id"
EXISTING_V2_BIND = "existing-v2.bind"
GRAPH_RUN_DIR = "/run/speakerguardd-graph"
PREPARE_LOCK = "/run/speakerguardd-graph/prepare.lock"
PREPARE_LOCK_ENV = "SGV2_PREPARE_LOCK_PID"
UPGRADE_LOCK_ENV = "SGV2_UPGRADE_LOCK_PID"
_prepare_lock_depth = 0
_upgrade_lock_depth = 0
RETRY_TIMER_UNIT = "aurora-speaker-upgrade-retry"
# Progressive same-session retry delays (seconds): 30 s, 1, 2, 5, 10 minutes.
RETRY_DELAYS_S = (30, 60, 120, 300, 600)
# How often the boot unit tries again in one boot after an unsteady graph.
UNSTEADY_TRIES = len(RETRY_DELAYS_S)
# rtkit's default burst window is 20 s; wait slightly past it before restarting
# PipeWire once on a SCHED_OTHER refusal (fallback when RLIMIT_RTPRIO is absent).
RTKIT_BURST_WAIT_S = 22
# How long to wait for a freshly logged-in user's PipeWire to appear after
# speakerguardd-graph.service links the generated graph (zero-restart path).
SESSION_APPEAR_WAIT_S = 15
# What the boot unit tells a person who logs in on a terminal (pam_motd reads
# /run/motd.d) while it leaves the speakers at the kernel's floor: why, and
# what to do. Gone after a switch, and with every reboot (/run).
NOTICE = "/run/motd.d/50-aurora-speakers.motd"
# The same for a person who only sees the desktop: speakerguardd-session's
# `notice` shows this text at the login. Only where nothing goes on by itself.
DESKTOP_NOTICE = "/run/aurora-speaker-notice"
EXIT_NO_SEAT = 2
PROVISION_CONF = "/etc/speakerguardd/provision.conf"
PARAMS = "/var/lib/speakerguardd/params.bin"
V2_CONF = "/etc/speakerguardd/speakerguardd.conf"
STATE_V2 = "/var/lib/speakerguardd"
LIBEXEC = ("/usr/libexec/speakerguardd-v2", "/usr/libexec/speakerguardd")
# Where distributions install speakerguardd v2's LV2 plugin.
LV2_DIRS = ("/usr/lib64/lv2", "/usr/lib/lv2", "/run/current-system/sw/lib/lv2")
PLUGIN = "sgv2.lv2/libsgv2_lv2.so"
INTERFACE_CTL = "Speaker Protection Interface"
IF_V2, IF_UNLOCK = "Speaker Protection", "Speaker Volume Unlock"
V2_UNITS = ("speakerguardd-v2.service", "speakerguardd.service")
GRANT_WAIT_S = 30
# The seat user's audio session stops before the kernel's speaker interface
# switches and starts after it (speakerguardd-provision session-stop,
# session-start). A session left running across the switch keeps starting
# the speaker PCM the new interface refuses (EPERM): PipeWire raises a node
# error for each refused start, and on a loaded host WirePlumber then
# outlived its 90 s stop timeout, longer than the old 60 s restart bound.
# Provisioning's stop is bounded (15 s grace, SIGKILL, 10 s, 15 s slack);
# these limits are above its worst case.
SESSION_STOP_LIMIT_S = 15 + 10 + 15 + 30
# the graph unit (TimeoutStartSec=180) and the units' start wait (30 s)
SESSION_START_LIMIT_S = 180 + 30 + 30
PARITY = ("/usr/share/speakerguardd/parity.json",)
# speakerguardd v2's gate data: its playback_rows record the protected
# playback rows, by speaker (the tuning's AID): sound played through v2's
# protection on that speaker, measured with V/I sense and the Mac's own
# microphone. The boot unit moves a speaker to v2 only when its rows cover
# every item of the record's playback_covers; a silent self-check alone is not
# playback evidence. `run` by hand is not limited by it.
GATE = "/usr/share/speakerguardd/gate.json"
MARK = "# aurora-speaker-upgrade: the bundle collected for this Mac"

EXIT_OK, EXIT_REFUSED, EXIT_RETRY, EXIT_ERROR = 0, 1, 2, 3
# --at-boot only: the restore image was not reachable, seat0 changed hands
# during the switch, or the audio graph was not steady. The boot unit starts
# again after a while on this one (RestartForceExitStatus).
EXIT_AGAIN = 4
# What a refusal leaves: never an older speaker daemon.
NO_SWITCH = ("nothing switched; no older speaker daemon is started (where speakerguardd v2 does not run, the kernel's "
             "own limit holds the speakers)")
AMP_FAULT = f"speakerguardd v2 reported an amplifier fault: {NO_SWITCH}"
REVERT_GONE = ("--revert was removed: speakerguardd v2 is the only speaker protection, so there is no older one to go "
               "back to. Nothing changed. To stop v2 now: systemctl stop speakerguardd-v2 (speakerguardd upstream); "
               "the kernel's own limit then holds the speakers")


class Refused(Exception):
    """No switch; no older speaker daemon is started."""


class AmpFault(Refused):
    """speakerguardd v2 reported an amplifier fault in this start: a refusal
    whatever else went wrong, also when seat0's session changed meanwhile."""


class Retry(Exception):
    """Cannot run now; nothing changed."""


class Unreachable(Retry):
    """The pinned restore image could not be read now (no network yet, DNS,
    a timeout, a server error): a boot run waits a while for it."""


class NoDecoder(Retry):
    """liblzfse is not installed, so the restore image cannot be read. That
    is about the installed packages and not about this Mac: no refusal is
    recorded, and the first boot with it goes on."""


class NoSeatUser(Retry):
    """No regular user exists or has logged in on seat0 yet (first-run setup
    wizard or a multi-user Mac before the first login). The boot unit leaves
    the speakers at the floor without writing refused.json and retries on the
    first seat0 login."""


class SeatMoved(Retry):
    """The switch failed while seat0 changed hands (the first-run wizard's
    session ended and the new user logged in): the failure says nothing about
    this Mac. No refusal is recorded and the boot unit runs again."""


class GraphUnsteady(Retry):
    """The audio graph was not steady, before v2 started or under the live
    check, and the second look did not clear it. That says nothing lasting
    about this Mac: no refusal is recorded. `again`: the boot unit runs the
    switch again in this boot (unsteady_again)."""
    again = False


def say(msg):
    print(f"aurora-speaker-upgrade: {msg}", file=sys.stderr, flush=True)


# --- the store -------------------------------------------------------------

_FSYNC_UNSUPPORTED = frozenset({
    errno.EINVAL,
    getattr(errno, "ENOTSUP", errno.EINVAL),
    getattr(errno, "EOPNOTSUPP", errno.EINVAL),
})


def _fsync_fd(fd, path):
    """Fsync `fd`. Only EINVAL/ENOTSUP/EOPNOTSUPP (filesystem does not support
    fsync on this object) are passed over with a log line; real errors such as
    EIO or ENOSPC propagate and abort before commit."""
    try:
        os.fsync(fd)
    except OSError as e:
        if e.errno in _FSYNC_UNSUPPORTED:
            say(f"note: fsync not supported on {path} ({e.strerror}); continuing")
            return
        raise


def _fsync_dir(path):
    """Fsync a directory for rename/unlink crash durability. Only
    EINVAL/ENOTSUP/EOPNOTSUPP are passed over with a log line; real I/O errors
    (EIO, ENOSPC, etc.) raise."""
    if not path:
        return
    try:
        fd = os.open(path, os.O_RDONLY | getattr(os, "O_DIRECTORY", 0) | os.O_CLOEXEC)
    except OSError as e:
        if e.errno in _FSYNC_UNSUPPORTED:
            say(f"note: directory fsync not supported on {path} ({e.strerror}); continuing")
            return
        raise
    try:
        _fsync_fd(fd, path)
    finally:
        os.close(fd)


def _fsync_tree(root):
    """Fsync every file and directory under `root` before publishing it. Real
    I/O errors (EIO, ENOSPC, etc.) propagate and stop the run before commit."""
    def _on_walk_error(err):
        raise err

    for dirpath, _dirnames, filenames in os.walk(root, topdown=False, onerror=_on_walk_error):
        for fname in filenames:
            fpath = os.path.join(dirpath, fname)
            fd = os.open(fpath, os.O_RDONLY | os.O_CLOEXEC | os.O_NOFOLLOW)
            try:
                _fsync_fd(fd, fpath)
            finally:
                os.close(fd)
        _fsync_dir(dirpath)


def _bundle_dir_matches(target, bundle):
    """Return True iff `target` is a root/self-owned real directory whose
    entire file tree matches every relative path and byte of `bundle`, with no
    symlinks, missing files, corrupted files, or extra files."""
    if not target or not os.path.lexists(target):
        return False
    allowed_uids = (0, os.geteuid())
    try:
        st = os.lstat(target)
    except OSError:
        return False
    if not stat.S_ISDIR(st.st_mode) or st.st_uid not in allowed_uids:
        return False
    expected = {os.path.normpath(k): v for k, v in bundle.items()}
    seen = set()
    walk_err = []

    def _on_err(err):
        walk_err.append(err)

    for dirpath, dirnames, filenames in os.walk(target, topdown=True, followlinks=False, onerror=_on_err):
        if walk_err:
            return False
        for dname in dirnames:
            dpath = os.path.join(dirpath, dname)
            try:
                dst = os.lstat(dpath)
            except OSError:
                return False
            if not stat.S_ISDIR(dst.st_mode) or dst.st_uid not in allowed_uids:
                return False
        for fname in filenames:
            fpath = os.path.join(dirpath, fname)
            rel = os.path.normpath(os.path.relpath(fpath, target))
            if rel not in expected:
                return False
            try:
                fst = os.lstat(fpath)
            except OSError:
                return False
            if not stat.S_ISREG(fst.st_mode) or fst.st_uid not in allowed_uids:
                return False
            want = expected[rel]
            if fst.st_size != len(want):
                return False
            try:
                fd = os.open(fpath, os.O_RDONLY | os.O_CLOEXEC | os.O_NOFOLLOW)
                try:
                    with os.fdopen(fd, "rb") as f:
                        actual = f.read()
                except BaseException:
                    raise
            except OSError:
                return False
            if actual != want:
                return False
            seen.add(rel)
    if walk_err:
        return False
    return seen == set(expected)


def _file_sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 16), b""):
            h.update(chunk)
    return h.hexdigest()


class Store:
    def __init__(self, root=STORE):
        self.root = root
        self.bundle = os.path.join(root, "bundle")
        self.bundles_dir = os.path.join(root, "bundles")
        self.state_path = os.path.join(root, "state.json")
        self.staged_path = os.path.join(root, "staged.json")
        self.interface = os.path.join(root, "interface")

    def ensure(self):
        os.makedirs(self.root, mode=0o700, exist_ok=True)
        os.chmod(self.root, 0o700)
        st = os.lstat(self.root)
        if st.st_uid != 0 and os.geteuid() == 0:
            raise Refused(f"{self.root} is not owned by root")

    def state(self):
        try:
            with open(self.state_path) as f:
                return json.load(f)
        except (OSError, ValueError):
            return {}

    def save(self, state):
        tmp = self.state_path + ".new"
        fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC | os.O_NOFOLLOW, 0o600)
        with os.fdopen(fd, "w") as f:
            json.dump(state, f, indent=2, sort_keys=True)
            f.write("\n")
            f.flush()
            _fsync_fd(f.fileno(), tmp)
        os.rename(tmp, self.state_path)
        _fsync_dir(self.root)

    def staged(self):
        try:
            with open(self.staged_path) as f:
                v = json.load(f)
            return v if isinstance(v, dict) else {}
        except (OSError, ValueError):
            return {}

    def save_staged(self, data):
        write_atomic_root(self.staged_path, json.dumps(data, indent=2, sort_keys=True) + "\n",
                          mode=0o600, dir_mode=0o700)

    def clear_staged(self):
        with contextlib.suppress(FileNotFoundError):
            os.unlink(self.staged_path)

    def ensure_bundle(self, bundle, *, protected_paths=None):
        """Write `bundle` into its own content-addressed directory
        `<store>/bundles/<digest>` without touching any existing committed
        bundle or legacy `<store>/bundle`. Verifies every file in an existing
        folder before reusing it; if an uncommitted folder is corrupt or
        incomplete, sets it aside and writes a fresh verified copy (never
        touching a committed/verified folder). Returns the target path."""
        self.ensure()
        d = digest(bundle)
        if not d or "/" in d or d in (".", ".."):
            raise Refused(f"invalid bundle digest {d!r}")
        os.makedirs(self.bundles_dir, mode=0o700, exist_ok=True)
        os.chmod(self.bundles_dir, 0o700)
        target = os.path.join(self.bundles_dir, d)
        if os.path.lexists(target):
            if _bundle_dir_matches(target, bundle):
                return target
            # Existing folder is broken/incomplete: NEVER touch a committed or
            # protected verified tuning folder!
            protected = set()
            cb = committed_bundle_path(self.interface)
            for p in (cb, *(protected_paths or ())):
                if p and os.path.lexists(p):
                    with contextlib.suppress(OSError):
                        protected.add(os.path.realpath(p))
            try:
                target_real = os.path.realpath(target)
            except OSError:
                target_real = None
            if target_real and target_real in protected:
                raise Refused(
                    f"verified committed tuning folder {target} failed full-file check; "
                    "refusing to overwrite verified tuning"
                )
        tmp = os.path.join(self.bundles_dir, f".{d}.{os.getpid()}.new")
        broken = os.path.join(self.bundles_dir, f".{d}.{os.getpid()}.broken")
        collect.rmtree(tmp)
        collect.rmtree(broken)
        try:
            collect.write_bundle(bundle, tmp)
            _fsync_tree(tmp)
            if os.path.lexists(target):
                say(f"setting aside broken uncommitted bundle folder {target} and rewriting it")
                os.rename(target, broken)
                _fsync_dir(self.bundles_dir)
            try:
                os.rename(tmp, target)
            except OSError:
                if _bundle_dir_matches(target, bundle):
                    collect.rmtree(tmp)
                    return target
                raise
            _fsync_dir(self.bundles_dir)
        except BaseException:
            collect.rmtree(tmp)
            raise
        finally:
            collect.rmtree(broken)
        return target

    def put_bundle(self, bundle):
        new = self.bundle + ".new"
        collect.rmtree(new)
        collect.write_bundle(bundle, new)
        old = self.bundle + ".old"
        # After an interrupted swap, .old can be the only previous bundle.
        if os.path.lexists(self.bundle):
            collect.rmtree(old)
            os.rename(self.bundle, old)
        try:
            os.rename(new, self.bundle)
        except OSError:
            if os.path.lexists(old):
                os.rename(old, self.bundle)
            raise
        collect.rmtree(old)

    def active_bundle_path(self):
        """Committed bundle directory named by `self.interface`, else legacy
        `self.bundle`."""
        bpath = committed_bundle_path(self.interface)
        if bpath:
            return bpath
        return self.bundle

    def read_bundle_at(self, path):
        if not path or not os.path.isfile(os.path.join(path, audio_tuning.MANIFEST)):
            return None
        c = audio_tuning.AudioTuningFWCollection.__new__(audio_tuning.AudioTuningFWCollection)
        c.fwfiles, c.bundle = [], {}
        try:
            c.update(path)
        except Exception:
            return None
        return c.bundle or None

    def read_bundle(self):
        return self.read_bundle_at(self.active_bundle_path())

    def prune_old_bundles(self, keep_paths, *, prune_legacy=False):
        """Remove obsolete bundle directories not in `keep_paths`. Called only
        at a clean start (never during a trial or in the committing run)."""
        keep = set()
        for p in keep_paths:
            if p and os.path.lexists(p):
                with contextlib.suppress(OSError):
                    keep.add(os.path.realpath(p))
        if os.path.isdir(self.bundles_dir):
            try:
                entries = os.listdir(self.bundles_dir)
            except OSError:
                entries = []
            for name in entries:
                full = os.path.join(self.bundles_dir, name)
                with contextlib.suppress(OSError):
                    if os.path.realpath(full) in keep:
                        continue
                collect.rmtree(full)
        if prune_legacy and os.path.lexists(self.bundle):
            with contextlib.suppress(OSError):
                if os.path.realpath(self.bundle) not in keep:
                    collect.rmtree(self.bundle)


def digest(bundle):
    import hashlib
    return hashlib.sha256(bundle[audio_tuning.MANIFEST]).hexdigest()


# --- acquisition -------------------------------------------------------------

def speaker_id_source(identity, chosen=collect.CHOSEN_SPID, dirs=collect.INSTALLER_BUNDLES):
    """(speaker ID or None, known?, where from): unit.speaker_id."""
    return unit.speaker_id(identity, chosen, dirs)


def from_ipsw(identity, a, spid, known, scratch):
    """(bundle, provenance, AudioDSP SHA-256) from the pinned restore image."""
    # Reaching Apple is not an answer: no network (a laptop whose Wi-Fi
    # connects only after login), a timeout or a server error is Retry, which
    # leaves no refusal record, so the next boot tries again.
    if not aea_ro.have_lzfse():
        raise NoDecoder("the pinned restore image is LZFSE-compressed and liblzfse is not installed "
                        "(install the lzfse package)")
    provider = getattr(a, "fill_provider", None)
    ipsw.use_connect(say)
    say("reading this Mac's speaker tuning from Apple's restore image")
    try:
        vol, rng, build, url = ipsw.open_system(identity.board, url=a.ipsw)
    except ipsw.IpswUnavailable as e:
        raise Unreachable(f"the pinned restore image cannot be read now: {e}") from None
    except ipsw.IpswError as e:
        raise collect.CollectError(str(e)) from None
    say(f"macOS {build} restore image ({url.rsplit('/', 1)[-1]}), by ranges")
    mark_preparing(a, "fetch")
    st = tempfile.mkdtemp(prefix="stage-", dir=scratch)
    try:
        collect.stage(vol, identity.acoustic, st)
    except aea_ro.AeaUnavailable as e:
        raise Unreachable(f"the pinned restore image cannot be read now: {e}") from None
    except OSError as e:
        if local_failure(e):
            raise Retry(f"staging the restore image's files failed on this Mac: {e}") from None
        raise Unreachable(f"the pinned restore image cannot be read now: {e}") from None
    except (aea_ro.AeaError, apfs_ro.ApfsError) as e:
        raise collect.CollectError(f"macOS {build} restore image: {e}") from None
    b, sysbuild = collect.collect(st, identity, spid, known)
    if sysbuild != build:
        raise collect.CollectError(f"the restore image's System volume is macOS {sysbuild}, not {build}")
    component = collect.component_sha256(st)
    prov = {"source": url.rsplit("/", 1)[-1], "macos_build": sysbuild}
    if collect.lsm2_fill.needs_fill(b):
        try:
            derived = fill_provider.derive(b, collect.audiodsp_path(st), component, provider=provider)
        except fill_provider.FillError as e:
            raise collect.CollectError(f"Linux lsm2 fill derivation failed: {e}") from None
        if derived is not None:
            b = collect.attach_fill(b, derived, component)
            active = fill_provider.default_provider() if provider is None else provider
            prov["lsm2_fill_from"] = getattr(active, "name", "ipsw")
    say(f"{rng.fetched >> 20} MiB fetched from Apple")
    return b, prov, component


def require_fill(b, fill_from=None):
    """Verify short lsm2 presets carry their IPSW-derived fill; refuse without
    reading any macOS or installer readback."""
    m = json.loads(b[audio_tuning.MANIFEST])
    if not collect.lsm2_fill.needs_fill(b) or m.get("lsm2_param_fill") is not None:
        return b, fill_from
    raise Refused(f"{m.get('aid')} has short lsm2 presets and no IPSW lsm2 parameter fill was derived "
                  f"from the pinned macOS {m.get('macos_build')} restore image. The speakers stay as they are")


# A write or open failing on this Mac (the staging directory on /run is full,
# read-only or not ours) is no network outage: retrying it for minutes only
# repeats it.
LOCAL_ERRNOS = frozenset({errno.ENOSPC, errno.EDQUOT, errno.EROFS, errno.EACCES, errno.EPERM,
                          errno.EMFILE, errno.ENFILE, errno.ENOMEM})


def local_failure(e):
    """Whether an OSError from staging is this Mac's own (not the network)."""
    return not isinstance(e, urllib.error.URLError) and e.errno in LOCAL_ERRNOS


def acquire_waiting(identity, a, wait, sleep=time.sleep, clock=time.monotonic):
    """acquire(), starting a new attempt every 5 s while the pinned restore
    image cannot be reached, as long as the attempt starts within `wait`
    seconds (the last attempt itself is bounded by the reader's HTTP
    timeouts, not by `wait`). Anything else (a refusal, a
    retry for another reason) is passed on at once."""
    deadline = clock() + wait
    told = False
    while True:
        try:
            return acquire(identity, a)
        except Unreachable as e:
            clear_preparing(a)
            if clock() + 5 > deadline:
                raise
            if not told:
                say(f"waiting up to {wait} s for the network ({e})")
                told = True
            sleep(5)
            if clock() > deadline:
                # A late wake (a suspend, a loaded boot) starts no attempt
                # after the budget.
                raise


def acquire(identity, a):
    """(bundle, provenance) from the pinned restore image, or Refused."""
    spid, known, spid_from = speaker_id_source(identity, a.chosen, a.installer_dirs)
    os.makedirs(a.scratch, mode=0o700, exist_ok=True)
    scratch = tempfile.mkdtemp(prefix="scratch-", dir=a.scratch)
    try:
        try:
            b, prov, component = from_ipsw(identity, a, spid, known, scratch)
        except collect.CollectError as e:
            raise Refused(f"no speaker tuning for this Mac: {e}") from None
    finally:
        collect.rmtree(scratch)
    try:
        b, dropped = collect.for_this_reader(b)
    except collect.CollectError as e:
        raise Refused(str(e)) from None
    if dropped:
        say(f"the bundle carries {', '.join(dropped)}, which this speakerguardd does not read yet; "
            "it is stored without it")
    b, fill_from = require_fill(b, fill_from=prov.get("lsm2_fill_from"))
    m = json.loads(b[audio_tuning.MANIFEST])
    if m.get("unit_id") != identity.unit:
        raise Refused("the bundle does not name this unit")
    prov.update(speaker_id=m.get("speaker_id"), speaker_id_from=spid_from, aid=m.get("aid"),
                macos_build=m.get("macos_build"), lsm2_fill_from=fill_from)
    say(f"tuning {m.get('aid')} from macOS {m.get('macos_build')} ({prov['source']})")
    return b, prov


def collect_key(identity, a):
    """What a collected bundle depends on: this unit's own values, this tool's
    code and the restore image pin. The same key means a new collection would
    give the bundle already stored."""
    h = hashlib.sha256()
    h.update(repr((sorted(vars(identity).items()),
                   speaker_id_source(identity, getattr(a, "chosen", collect.CHOSEN_SPID),
                                     getattr(a, "installer_dirs", collect.INSTALLER_BUNDLES)))).encode())
    here = os.path.dirname(os.path.abspath(__file__))
    for p in own_code() + [ipsw.CATALOG]:
        h.update(f"\0{os.path.relpath(p, here)}\0".encode())
        try:
            with open(p, "rb") as f:
                h.update(hashlib.sha256(f.read()).digest())
        except OSError:
            h.update(b"-")
    return h.hexdigest()


# What acquire() says about a bundle, as the store's state keeps it.
PROVENANCE = ("source", "macos_build", "speaker_id", "speaker_id_from", "aid", "lsm2_fill_from")


def stored_tuning(identity, a, state, have, key):
    """(bundle, provenance) an earlier run stored for this unit, when a new
    collection would give the same one; None otherwise. read_bundle() checked
    every file against the manifest, and the digest binds the manifest."""
    if not have or a.force or a.ipsw or state.get("collect_key") != key or state.get("digest") != digest(have):
        return None
    if json.loads(have[audio_tuning.MANIFEST]).get("unit_id") != identity.unit:
        return None
    return have, {k: state[k] for k in PROVENANCE if k in state}


def staged_tuning(identity, a, store, key):
    """(bundle, provenance) from a boot run's staged bundle (`staged.json` in
    `store`) when an earlier boot run fetched the bundle before deferring on
    NoSeatUser without touching `state.json`."""
    if getattr(a, "force", False) or getattr(a, "ipsw", None):
        return None
    staged_fn = getattr(store, "staged", None)
    if not callable(staged_fn):
        return None
    staged = staged_fn()
    bpath = staged.get("bundle")
    if staged.get("collect_key") != key or not isinstance(bpath, str):
        return None
    read_at = getattr(store, "read_bundle_at", None)
    sb = read_at(bpath) if callable(read_at) else None
    if not sb or staged.get("digest") != digest(sb):
        return None
    if json.loads(sb[audio_tuning.MANIFEST]).get("unit_id") != identity.unit:
        return None
    return sb, {k: staged[k] for k in PROVENANCE if k in staged}


# --- speakerguardd v2 --------------------------------------------------------

def tool(name):
    for d in LIBEXEC:
        p = os.path.join(d, name)
        if os.access(p, os.X_OK):
            return p
    return None


def run(argv, **kw):
    log.info("+ " + " ".join(argv))
    return subprocess.run(argv, capture_output=True, text=True, **kw)


_DEFAULT_RUN = run


# This tool runs with umask 077 (its store is root only). speakerguardd v2's
# own programs are written for their units' umask 022: run under 077 in the
# same boot as a switch, provisioning made /run/speakerguardd-graph and its
# subdirectories 0700, so the seat user's session could not read the graph
# state or the generated configuration, the session helper was skipped, and
# the supervisor never granted until a reboot (RC8 E2E B4, M1 Pro + M2).
V2_UMASK = 0o022


def _v2_env(base_env=None):
    if _prepare_lock_depth > 0 or _upgrade_lock_depth > 0:
        env = dict(base_env or os.environ)
        if _prepare_lock_depth > 0:
            env[PREPARE_LOCK_ENV] = str(os.getpid())
        if _upgrade_lock_depth > 0:
            env[UPGRADE_LOCK_ENV] = str(os.getpid())
        return env
    return base_env


def run_v2(argv, **kw):
    env = _v2_env(kw.get("env"))
    if env is not None:
        kw = {**kw, "env": env}
    return run(argv, umask=V2_UMASK, **kw)


_DEFAULT_RUN_V2 = run_v2
_switch_seat = None
SEAT_WATCH_POLL_S = 0.2
SEAT_STOP_GRACE_S = 1.0


@contextlib.contextmanager
def _watching_seat(seat):
    global _switch_seat
    prev = _switch_seat
    _switch_seat = seat
    try:
        yield
    finally:
        _switch_seat = prev


def _seat_changed(seat):
    return seat is not None and seat0_session() != seat


def _sleep_watching_seat(seconds, seat, sleep=time.sleep, poll_s=SEAT_WATCH_POLL_S):
    """Sleep up to `seconds`, raising SeatMoved promptly if seat0's session
    changes during the wait. Custom `sleep` functions in tests keep their exact
    call pattern."""
    if _seat_changed(seat):
        raise SeatMoved("seat0's session changed before retrying the speaker check")
    if seat is None or sleep is not time.sleep:
        sleep(seconds)
        if _seat_changed(seat):
            raise SeatMoved("seat0's session changed while waiting to retry the speaker check")
        return
    end = time.monotonic() + max(0.0, float(seconds))
    while True:
        left = end - time.monotonic()
        if left <= 0:
            return
        sleep(min(poll_s, left))
        if _seat_changed(seat):
            raise SeatMoved("seat0's session changed while waiting to retry the speaker check")


def run_v2_watching_seat(argv, seat=None, poll_s=SEAT_WATCH_POLL_S, grace_s=SEAT_STOP_GRACE_S, **kw):
    """run_v2(), stopping the child process group immediately when seat0's
    active session changes (e.g. the owner signs in during selfcheck_live on
    the setup wizard and logind transfers /dev/snd uaccess ACLs away from the
    old session)."""
    if _seat_changed(seat):
        raise SeatMoved("seat0's session changed before the speaker check started")
    if seat is None or run_v2 is not _DEFAULT_RUN_V2 or run is not _DEFAULT_RUN:
        r = run_v2(argv, **kw)
        if r.returncode != 0 and _seat_changed(seat):
            raise SeatMoved("seat0's session changed during the speaker check")
        return r
    log.info("+ " + " ".join(argv))
    env = _v2_env(kw.get("env"))
    timeout = kw.get("timeout")
    popen_kw = {k: v for k, v in kw.items() if k not in ("env", "timeout")}
    deadline = (time.monotonic() + timeout) if timeout is not None else None
    proc = subprocess.Popen(
        argv,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        umask=V2_UMASK,
        start_new_session=True,
        env=env,
        **popen_kw,
    )
    out_chunks, err_chunks = [], []

    def _drain(stream, chunks):
        try:
            chunks.append(stream.read())
        finally:
            stream.close()

    t_out = threading.Thread(target=_drain, args=(proc.stdout, out_chunks), daemon=True)
    t_err = threading.Thread(target=_drain, args=(proc.stderr, err_chunks), daemon=True)
    t_out.start()
    t_err.start()

    def _stop_group():
        with contextlib.suppress(ProcessLookupError, OSError):
            os.killpg(proc.pid, signal.SIGTERM)
        try:
            proc.wait(timeout=grace_s)
        except subprocess.TimeoutExpired:
            with contextlib.suppress(ProcessLookupError, OSError):
                os.killpg(proc.pid, signal.SIGKILL)
            with contextlib.suppress(subprocess.TimeoutExpired):
                proc.wait(timeout=5)
        t_out.join(timeout=2)
        t_err.join(timeout=2)

    try:
        while True:
            wait_s = poll_s
            if deadline is not None:
                left = deadline - time.monotonic()
                if left <= 0:
                    _stop_group()
                    raise subprocess.TimeoutExpired(argv, timeout, "".join(out_chunks), "".join(err_chunks))
                wait_s = min(wait_s, left)
            try:
                proc.wait(timeout=wait_s)
                break
            except subprocess.TimeoutExpired:
                if _seat_changed(seat):
                    say("seat0's session changed during the speaker check: stopping it now to repeat in the new session")
                    _stop_group()
                    raise SeatMoved("seat0's session changed during the speaker check") from None
    except BaseException:
        if proc.poll() is None:
            _stop_group()
        raise
    t_out.join(timeout=5)
    t_err.join(timeout=5)
    return subprocess.CompletedProcess(argv, proc.returncode, "".join(out_chunks), "".join(err_chunks))


def prepare_lock_path(a):
    explicit = getattr(a, "prepare_lock", None)
    if isinstance(explicit, (str, os.PathLike)) and explicit:
        return str(explicit)
    sp = getattr(a, "seat_pending", None)
    if isinstance(sp, (str, os.PathLike)) and sp and str(sp) != SEAT_PENDING:
        return os.path.join(os.path.dirname(str(sp)), "prepare.lock")
    store = getattr(a, "store", None)
    if isinstance(store, (str, os.PathLike)) and store and str(store) != STORE:
        return os.path.join(str(store), "prepare.lock")
    return PREPARE_LOCK


@contextlib.contextmanager
def prepare_locked(a):
    """Hold the shared preparation lock beside speakerguardd-provision so
    speakerguardd-v2-provision.service and aurora-speaker-upgrade never
    prepare, activate, or roll back speaker state concurrently. Released
    around `systemctl restart v2_unit()` so systemd's own provisioning unit
    can run without deadlocking while LOCK still holds off seat handovers."""
    global _prepare_lock_depth
    if _prepare_lock_depth > 0:
        _prepare_lock_depth += 1
        try:
            yield
        finally:
            _prepare_lock_depth -= 1
        return
    path = prepare_lock_path(a)
    make_parents(path, mode=0o755)
    fd = os.open(path, os.O_RDWR | os.O_CREAT | os.O_CLOEXEC | os.O_NOFOLLOW, 0o600)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        _prepare_lock_depth += 1
        try:
            yield
        finally:
            _prepare_lock_depth -= 1
    finally:
        os.close(fd)


def provision_conf_with(text, path):
    lines = [l for l in (text or "").splitlines() if not l.startswith("SGV2_BUNDLE=") and l != MARK]
    return "\n".join(lines + [MARK, f"SGV2_BUNDLE={path}"]) + "\n"


def make_parents(path, mode=0o755):
    """The directories above a file this tool writes outside its store, at
    `mode` whatever this tool's umask 077. /etc/speakerguardd made here (the
    switch writes provision.conf before v2 ever provisioned) came out 0700,
    and v2's speakerguardd.conf in it was then unreadable for the seat user's
    session: no speaker graph, no sound (J815)."""
    d = os.path.dirname(path)
    missing = []
    while d and not os.path.isdir(d):
        missing.append(d)
        d = os.path.dirname(d)
    for d in reversed(missing):
        os.makedirs(d, exist_ok=True)
        os.chmod(d, mode)


def write_file(path, text, mode=0o644):
    make_parents(path)
    tmp = path + ".aurora-speaker-upgrade.new"
    with open(tmp, "w") as f:
        f.write(text)
    os.chmod(tmp, mode)
    os.rename(tmp, path)


def read_text(path):
    try:
        with open(path) as f:
            return f.read()
    except FileNotFoundError:
        return None


def boot_id(path=None):
    """This boot's kernel boot ID, or '' if unavailable."""
    try:
        with open(path or BOOT_ID_PATH) as f:
            return f.read().strip()
    except OSError:
        return ""


def trial_setting_path(a=None):
    """Path to the ephemeral /run trial setting for this run (kept inside the
    test directory when tests customize --seat-pending or --store)."""
    explicit = getattr(a, "trial_setting", None)
    if isinstance(explicit, (str, os.PathLike)) and explicit:
        return str(explicit)
    sp = getattr(a, "seat_pending", None)
    if isinstance(sp, (str, os.PathLike)) and sp and str(sp) != SEAT_PENDING:
        return os.path.join(os.path.dirname(str(sp)), "trial")
    store = getattr(a, "store", None)
    if isinstance(store, (str, os.PathLike)) and store and str(store) != STORE:
        return os.path.join(str(store), "trial.run")
    return TRIAL_SETTING


def proc_start_time(pid=None, proc_root="/proc"):
    """Kernel start time (field 22 of /proc/<pid>/stat) of live non-zombie
    process `pid` (default: current process) as a decimal string, or None."""
    p = os.getpid() if pid is None else pid
    try:
        p = int(p)
    except (TypeError, ValueError):
        return None
    if p <= 0:
        return None
    try:
        with open(os.path.join(proc_root, str(p), "stat")) as f:
            text = f.read()
    except OSError:
        return None
    pos = text.rfind(")")
    if pos < 0:
        return None
    rest = text[pos + 1:].split()
    if len(rest) <= 19 or rest[0] in ("Z", "X"):
        return None
    st = rest[19]
    return st if st.isdigit() else None


def write_atomic_root(path, text, mode=0o600, dir_mode=0o700, *, ignore_dir_fsync_error=False):
    """Write a root-only file atomically with O_NOFOLLOW, fsync, and dir fsync.
    When `ignore_dir_fsync_error=True` (used at the atomic interface commit),
    pre-replace write/fsync errors still abort and unlink the temp file, but an
    error in the post-replace directory fsync is logged rather than rolled back
    because the replace has already committed."""
    d = os.path.dirname(path)
    if d and not os.path.isdir(d):
        os.makedirs(d, mode=dir_mode, exist_ok=True)
        os.chmod(d, dir_mode)
    tmp = f"{path}.{os.getpid()}.new"
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC | os.O_CLOEXEC | os.O_NOFOLLOW, mode)
    try:
        os.fchmod(fd, mode)
        data = text.encode("utf-8")
        view = memoryview(data)
        while view:
            n = os.write(fd, view)
            if n <= 0:
                raise OSError("short write")
            view = view[n:]
        _fsync_fd(fd, tmp)
    except BaseException:
        os.close(fd)
        with contextlib.suppress(OSError):
            os.unlink(tmp)
        raise
    os.close(fd)
    os.replace(tmp, path)
    if ignore_dir_fsync_error:
        try:
            _fsync_dir(d)
        except OSError as e:
            say(f"warning: post-commit directory fsync failed for {d}: {e} (keeping committed {path})")
    else:
        _fsync_dir(d)


def format_interface(board, unit_id, bundle_path=None):
    lines = ["v2", f"board={board}", f"unit={unit_id}"]
    if bundle_path:
        lines.append(f"bundle={bundle_path}")
    return "\n".join(lines) + "\n"


def write_interface(path, board, unit_id, bundle_path=None):
    if not board or not unit_id:
        raise Refused("cannot persist speaker interface setting without board and unit identity")
    write_atomic_root(
        path,
        format_interface(board, unit_id, bundle_path=bundle_path),
        mode=0o600,
        dir_mode=0o700,
        ignore_dir_fsync_error=True,
    )


def amp_fault_path(a=None, trial_path=None):
    """Path to the ephemeral /run amp-fault marker beside the trial file."""
    tp = trial_path or (trial_setting_path(a) if a is not None else None)
    if tp:
        d = os.path.dirname(str(tp))
        if d:
            return os.path.join(d, "amp-fault")
    return AMP_FAULT_MARKER


def amp_fault_blocked(a=None, trial_path=None, *, boot_id_path=None):
    """(blocked, reason): True when an ephemeral /run amp-fault marker exists
    for the current boot OR exists and cannot be read/validated (fail-closed)."""
    af_path = amp_fault_path(a=a, trial_path=trial_path)
    try:
        st = os.lstat(af_path)
    except FileNotFoundError:
        return False, ""
    except OSError as e:
        return True, f"amp-fault marker {af_path} is unreadable ({e}); speakers stay muted until the next start"
    if not stat.S_ISREG(st.st_mode) or st.st_uid not in (0, os.geteuid()):
        return True, f"amp-fault marker {af_path} is invalid; speakers stay muted until the next start"
    try:
        fd = os.open(af_path, os.O_RDONLY | os.O_CLOEXEC | os.O_NOFOLLOW)
        try:
            data = os.read(fd, 4096)
        finally:
            os.close(fd)
        text = data.decode("utf-8")
    except (OSError, UnicodeDecodeError) as e:
        return True, f"amp-fault marker {af_path} cannot be read ({e}); speakers stay muted until the next start"
    kv = {}
    for line in text.splitlines():
        s = line.strip()
        if not s:
            continue
        if "=" not in s:
            return True, f"amp-fault marker {af_path} is malformed; speakers stay muted until the next start"
        k, v = s.split("=", 1)
        kv[k.strip()] = v.strip()
    marker_bid = kv.get("boot_id", "")
    if not marker_bid:
        return True, f"amp-fault marker {af_path} has no boot_id; speakers stay muted until the next start"
    cur_bid = boot_id(boot_id_path)
    if not cur_bid:
        return True, f"cannot read kernel boot_id while {af_path} exists; speakers stay muted until the next start"
    if marker_bid == cur_bid:
        if kv.get("amp_fault") == "confirmed":
            return True, f"hardware amplifier fault latched in this boot ({af_path}); speakers stay muted until the next start"
        return True, f"possible hardware amplifier fault latched in this boot ({af_path}); speakers stay muted until the next start"
    return False, ""


def _append_amp_fault_kind(af_path, kind):
    """Best-effort append of `amp_fault=<confirmed|possible>` after atomic
    rename(trial -> amp-fault). Ignored on ENOSPC/EIO so the already-latched
    marker is never disturbed."""
    try:
        fd = os.open(af_path, os.O_RDWR | os.O_APPEND | os.O_CLOEXEC | os.O_NOFOLLOW)
        try:
            prefix = b""
            st = os.fstat(fd)
            if st.st_size > 0 and os.pread(fd, 1, st.st_size - 1) != b"\n":
                prefix = b"\n"
            os.write(fd, prefix + f"amp_fault={kind}\n".encode("utf-8"))
            with contextlib.suppress(OSError):
                os.fsync(fd)
        finally:
            os.close(fd)
    except OSError:
        pass


def latch_amp_fault(trial_path=None, a=None, *, possible=False):
    """Latch the ephemeral /run amp-fault marker BEFORE stopping v2 or clearing
    the trial. Atomically renames `/run/.../trial` -> `/run/.../amp-fault` in
    the same directory (single step, needs no extra space, already carries
    boot_id, wiped on reboot), then best-effort tags `amp_fault=confirmed|possible`.
    Falls back to writing `amp-fault` directly only when `trial_path` does not
    exist. Never swallows rename errors; if rename fails, leaves `trial_path` in
    place (refused as a dead trial) and raises."""
    tp = trial_path or (trial_setting_path(a) if a is not None else None)
    af_path = amp_fault_path(a=a, trial_path=tp)
    kind = "possible" if possible else "confirmed"
    if tp and os.path.lexists(tp):
        os.replace(tp, af_path)
        _append_amp_fault_kind(af_path, kind)
        try:
            _fsync_dir(os.path.dirname(af_path))
        except OSError as e:
            say(f"warning: dir fsync after latching {af_path} failed: {e}")
        return af_path
    bid = boot_id()
    if not bid:
        raise OSError("cannot read kernel boot_id to write amp-fault marker")
    write_atomic_root(
        af_path, f"boot_id={bid}\namp_fault={kind}\n",
        mode=0o600, dir_mode=0o700, ignore_dir_fsync_error=True,
    )
    return af_path


def write_trial(a, board, unit_id, bundle_path=None, *, trial_id=None, started_at=None, journal_cursor=None):
    if not board or not unit_id:
        raise Refused("cannot start speaker trial without board and unit identity")
    bid = boot_id()
    if not bid:
        raise Retry("cannot read kernel boot_id for speaker trial")
    pid = os.getpid()
    st = proc_start_time(pid)
    if not st:
        raise Retry("cannot read process start_time for speaker trial")
    tid = trial_id or f"{pid}-{st}-{secrets.token_hex(4)}"
    path = trial_setting_path(a)
    lines = [
        "interface=v2",
        f"board={board}",
        f"unit={unit_id}",
        f"boot_id={bid}",
        f"pid={pid}",
        f"start_time={st}",
        f"trial_id={tid}",
    ]
    if bundle_path:
        lines.append(f"bundle={bundle_path}")
    if started_at is not None:
        lines.append(f"started_at={int(started_at)}")
    if journal_cursor:
        lines.append(f"journal_cursor={journal_cursor}")
    write_atomic_root(path, "\n".join(lines) + "\n", mode=0o600, dir_mode=0o700)
    return path


def _read_trial_kv(path):
    try:
        st = os.lstat(path)
        if not stat.S_ISREG(st.st_mode) or st.st_uid not in (0, os.geteuid()):
            return None
        with open(path) as f:
            kv = {}
            for line in f:
                s = line.strip()
                if not s or "=" not in s:
                    continue
                k, v = s.split("=", 1)
                kv[k.strip()] = v.strip()
            return kv or None
    except OSError:
        return None


def _arm_prep_watcher(a, board, unit_id, trial_path, bundle_path, mode):
    """Arm an independent transient systemd watcher (`-prep`) right after
    write_trial() and before provision() runs (S3a -> S3b), so a kill during
    provision/selfcheck (manual or systemd) also tears down cleanly. Active on
    live systemd hosts; skipped when systemctl is mocked in non-systemd tests."""
    if systemctl is not _REAL_SYSTEMCTL or not os.path.isdir("/run/systemd/system"):
        return True
    gate = tool("speakerguardd-gate")
    if not gate or not shutil.which("systemd-run"):
        clear_trial(path=trial_path)
        raise Refused("cannot arm speaker trial watcher (speakerguardd-gate or systemd-run missing); refusing unwatched trial")
    kv = _read_trial_kv(trial_path) or {}
    pid = kv.get("pid") or str(os.getpid())
    st = kv.get("start_time") or proc_start_time(os.getpid()) or ""
    bid = kv.get("boot_id") or boot_id()
    tid = kv.get("trial_id") or ""
    kiface = "dual" if mode == "dual" else ("v2" if mode == "v2-only" else "")
    unit_name = f"speakerguardd-trial-watch-{pid}-{st}-{tid[-8:] or 'prep'}-prep"
    cmd = [
        "systemd-run",
        f"--unit={unit_name}",
        "--description=Watch speakerguardd trial owner during preparation",
        "--collect",
        "--property=Restart=on-failure",
        "--property=RestartForceExitStatus=SIGTERM",
        "--property=RestartSec=100ms",
        "--property=StartLimitIntervalSec=0",
        "--",
        sys.executable, "-I", gate,
        "trial-watch",
        "--pid", str(pid),
        "--start-time", str(st),
        "--boot-id", str(bid),
        "--board", str(board),
        "--unit", str(unit_id),
        "--bundle", str(bundle_path or ""),
        "--trial-id", str(tid),
        "--setting", os.path.join(getattr(a, "store", STORE), "interface"),
        "--trial-setting", str(trial_path),
        "--upgrade-lock", LOCK,
        "--state", STATE_V2,
        "--v2-unit", v2_unit(),
        "--conf", V2_CONF,
        "--kernel-iface", kiface,
    ]
    try:
        r = run(cmd, stdin=subprocess.DEVNULL, timeout=15)
    except (OSError, subprocess.SubprocessError) as e:
        clear_trial(path=trial_path)
        raise Refused(f"could not arm speaker trial watcher ({e}); refusing unwatched trial") from None
    if r.returncode != 0:
        clear_trial(path=trial_path)
        raise Refused(
            f"systemd-run failed to arm speaker trial watcher (exit {r.returncode}): "
            f"{(r.stderr or r.stdout).strip()}; refusing unwatched trial"
        )
    return True


def _mark_trial_started(trial_path, started_at, cursor=""):
    """Atomically record `started_at=<epoch_s>` (and `journal_cursor=<cur>`) in
    `/run/trial` right before restarting speakerguardd-v2 so trial-watch and
    journal checks know the exact trial window across any mid-trial v2 restart,
    sleep/wake, or wall-clock step-back."""
    kv = _read_trial_kv(trial_path)
    if not kv:
        return
    kv["started_at"] = str(int(started_at))
    if cursor:
        kv["journal_cursor"] = str(cursor)
    order = ("interface", "board", "unit", "boot_id", "pid", "start_time", "trial_id", "bundle", "started_at", "journal_cursor")
    lines = [f"{k}={kv[k]}" for k in order if k in kv]
    for k, v in kv.items():
        if k not in order:
            lines.append(f"{k}={v}")
    write_atomic_root(trial_path, "\n".join(lines) + "\n", mode=0o600, dir_mode=0o700)


def clear_trial(a=None, path=None):
    """Unlink the ephemeral /run trial file if present. Returns True if a file
    was removed, False if it did not exist."""
    target = path or trial_setting_path(a)
    try:
        os.unlink(target)
        return True
    except FileNotFoundError:
        return False
    except OSError:
        return False


def _valid_store_bundle_dir(bpath, store_dir):
    if not isinstance(bpath, str) or not bpath or not os.path.isabs(bpath):
        return False
    if ".." in bpath.split(os.sep):
        return False
    try:
        st = os.lstat(bpath)
    except OSError:
        return False
    if not stat.S_ISDIR(st.st_mode) or st.st_uid not in (0, os.geteuid()):
        return False
    if store_dir:
        try:
            base = os.path.realpath(store_dir)
            real = os.path.realpath(bpath)
        except OSError:
            return False
        if not real.startswith(base + os.sep):
            return False
    return True


def committed_bundle_path(interface_path):
    """Return the validated `bundle=` directory from persistent
    `interface_path` if present, else None."""
    if not interface_path or not os.path.lexists(interface_path):
        return None
    try:
        st = os.lstat(interface_path)
    except OSError:
        return None
    if not stat.S_ISREG(st.st_mode) or st.st_uid not in (0, os.geteuid()):
        return None
    kind, kv = parse_interface_text(read_text(interface_path))
    if kind != "bound" or not kv.get("bundle"):
        return None
    bpath = kv["bundle"]
    return bpath if _valid_store_bundle_dir(bpath, os.path.dirname(interface_path)) else None


def parse_interface_text(text):
    """Parse persistent interface setting text.
    Returns ('bare', {}) for legacy 'v2\\n', ('bound', {'board': ..., 'unit': ..., ...})
    for bound settings, or (None, {}) otherwise."""
    if not isinstance(text, str):
        return None, {}
    lines = [line.strip() for line in text.splitlines() if line.strip()]
    if not lines:
        return None, {}
    if len(lines) == 1 and "=" not in lines[0]:
        return ("bare", {}) if lines[0] == "v2" else (None, {})
    kv = {}
    if "=" not in lines[0]:
        if lines[0] != "v2":
            return None, {}
        body = lines[1:]
        iface = "v2"
    else:
        body = lines
        iface = None
    for line in body:
        if "=" not in line:
            return None, {}
        k, v = line.split("=", 1)
        kv[k.strip()] = v.strip()
    if iface is None:
        iface = kv.get("interface")
    if iface != "v2" or not kv.get("board") or not kv.get("unit"):
        return None, {}
    return "bound", kv


def _read_root_binding(path):
    try:
        st = os.lstat(path)
    except OSError:
        return None
    if not stat.S_ISREG(st.st_mode) or st.st_uid not in (0, os.geteuid()):
        return None
    try:
        with open(path) as f:
            return dict(line.strip().split("=", 1) for line in f if "=" in line)
    except OSError:
        return None


def prior_v2_running(state_dir, board, unit_id, *, record=False, store_dir=None):
    """Mirror of wiring.prior_v2_running: True when this Mac (board + 64-hex
    unit) already ran v2 before boot_allow_aids enforcement. Refuses when
    store state.json explicitly records switched=False without existing-v2.bind.
    With record=True, atomically persists root-only existing-v2.bind before
    any trial writes."""
    if not state_dir or not board or not re.fullmatch(r"[0-9a-f]{64}", unit_id or ""):
        return False
    marker = os.path.join(state_dir, EXISTING_V2_BIND)
    mb = _read_root_binding(marker)
    if mb is not None and mb.get("board") == board and mb.get("unit") == unit_id:
        return True
    pb = _read_root_binding(os.path.join(state_dir, "provision.bind"))
    sb = _read_root_binding(os.path.join(state_dir, "selfcheck.bind"))
    if pb is None or sb is None:
        return False
    if pb.get("consent") == "upgrade":
        return False
    if pb.get("board") != board or pb.get("unit") != unit_id:
        return False
    if pb.get("result") not in ("pass", "deferred"):
        return False
    if sb.get("result") != "pass" or sb.get("board") != board:
        return False
    wiring_id = (sb.get("wiring") or "").strip()
    if not wiring_id or wiring_id == "-":
        return False
    sdir = store_dir
    if sdir is None and state_dir == STATE_V2:
        sdir = STORE
    if sdir:
        st_path = os.path.join(sdir, "state.json")
        try:
            fst = os.lstat(st_path)
            if stat.S_ISREG(fst.st_mode) and fst.st_uid in (0, os.geteuid()):
                with open(st_path) as f:
                    st_data = json.load(f)
                if isinstance(st_data, dict) and st_data.get("switched") is False:
                    return False
        except (OSError, ValueError):
            pass
    if record:
        with contextlib.suppress(OSError):
            write_atomic_root(marker, f"board={board}\nunit={unit_id}\n", mode=0o600, dir_mode=0o755)
    return True


def _store_corroborates(store, board, unit_id):
    if store is None or not unit_id:
        return False
    st = store.state()
    if st.get("switched") is not True:
        return False
    m = None
    have = store.read_bundle()
    if have:
        with contextlib.suppress(KeyError, ValueError, TypeError):
            m = json.loads(have[audio_tuning.MANIFEST])
    if m is None:
        candidates = []
        if isinstance(st.get("bundle"), str) and _valid_store_bundle_dir(st["bundle"], getattr(store, "root", None)):
            candidates.append(os.path.join(st["bundle"], audio_tuning.MANIFEST))
        if getattr(store, "bundle", None):
            candidates.append(os.path.join(store.bundle, audio_tuning.MANIFEST))
        for mf_path in candidates:
            try:
                fst = os.lstat(mf_path)
                if stat.S_ISREG(fst.st_mode) and fst.st_uid in (0, os.geteuid()):
                    with open(mf_path) as f:
                        m = json.load(f)
                    break
            except (OSError, ValueError):
                continue
    if not isinstance(m, dict) or m.get("unit_id") != unit_id:
        return False
    if board and m.get("board") is not None and m.get("board") != board:
        return False
    return True


def interface_enabled(path, board, unit_id, *, state_dir=None, store=None, switched_hint=False):
    """True when `path` is a valid persistent v2 setting for THIS (board, unit).
    Bound files must match both board and unit (and any named `bundle=` dir
    must exist inside the store). Legacy bare 'v2\\n' files from older releases
    are accepted only when corroborated by store state.json switched=True and
    this Mac's bundle manifest (never when switched=False or copied onto
    another Mac)."""
    if path and os.path.lexists(path):
        try:
            st = os.lstat(path)
        except OSError:
            return False
        if not stat.S_ISREG(st.st_mode) or st.st_uid not in (0, os.geteuid()):
            return False
    text = read_text(path)
    kind, kv = parse_interface_text(text)
    if kind == "bound":
        if not (board and unit_id and kv.get("board") == board and kv.get("unit") == unit_id):
            return False
        if "bundle" in kv and not _valid_store_bundle_dir(kv["bundle"], os.path.dirname(path)):
            return False
        return True
    if kind == "bare":
        if switched_hint:
            return True
        return _store_corroborates(store, board, unit_id)
    return False


def gate_paths():
    """The installed gate data, then the source tree's (tests, a checkout)."""
    here = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    return (GATE, os.path.join(here, "session", "gate.json"))


def playback_proof(acoustic, paths=None):
    """The recorded protected playback rows for speaker AID<acoustic>, or []
    unless those with evidence together cover the record's playback_covers
    (speakerguardd's gen.playback_rows). A record that cannot be read
    proves nothing."""
    for p in paths or gate_paths():
        try:
            with open(p) as f:
                gate = json.load(f)
        except FileNotFoundError:
            continue
        except (OSError, ValueError):
            return []
        if not isinstance(gate, dict):
            return []
        covers, record = gate.get("playback_covers"), gate.get("playback_rows")
        if not isinstance(covers, list) or not covers or not isinstance(record, dict):
            return []
        rows = record.get(f"AID{acoustic}")
        if not all(isinstance(c, str) for c in covers):
            return []
        rows = [r for r in rows if isinstance(r, dict) and isinstance(r.get("evidence"), str) and r["evidence"].strip()
                and isinstance(r.get("covers"), list) and all(isinstance(c, str) for c in r["covers"])] \
            if isinstance(rows, list) else []
        return rows if {c for r in rows for c in r["covers"]} >= set(covers) else []
    return []


def boot_allow_aids(paths=None):
    """Speaker AIDs (e.g. 'AID14') explicitly allowed to switch automatically
    at first boot in addition to playback_rows, read from gate.json's
    boot_allow_aids list. A missing or unreadable record allows nothing extra."""
    for p in paths or gate_paths():
        try:
            with open(p) as f:
                gate = json.load(f)
        except FileNotFoundError:
            continue
        except (OSError, ValueError):
            return set()
        if not isinstance(gate, dict):
            return set()
        allow = gate.get("boot_allow_aids")
        if not isinstance(allow, list) or not all(isinstance(x, str) for x in allow):
            return set()
        return set(allow)
    return set()


def boot_allowed(acoustic, paths=None):
    """Whether the boot unit may switch speaker AID<acoustic> automatically:
    either protected playback rows are on record in gate.json, or AID<acoustic>
    is listed in gate.json's boot_allow_aids."""
    if paths is None:
        return bool(playback_proof(acoustic)) or f"AID{acoustic}" in boot_allow_aids()
    return bool(playback_proof(acoustic, paths=paths)) or f"AID{acoustic}" in boot_allow_aids(paths=paths)


def run_dir_of(a):
    sp = getattr(a, "seat_pending", None)
    if not isinstance(sp, (str, os.PathLike)) or not sp:
        sp = SEAT_PENDING
    return os.path.dirname(sp)


def graph_dir_of(a):
    explicit = getattr(a, "graph_dir", None)
    if isinstance(explicit, (str, os.PathLike)) and explicit:
        return explicit
    # Keep unit tests isolated from live /run/speakerguardd-graph when a custom
    # --seat-pending path is supplied.
    sp = getattr(a, "seat_pending", None)
    if isinstance(sp, (str, os.PathLike)) and sp and sp != SEAT_PENDING:
        return os.path.join(os.path.dirname(sp), "graph")
    return GRAPH_RUN_DIR


def mark_seat_pending(path=None, switching=None):
    """Record that this boot's upgrade deferred until the first seat0 login.
    Lives in /run (root-only 0700/0600) so it clears automatically on reboot.
    `switching`: the seat user this run switches for now. seat0 changes again
    while it runs (the first-run wizard's session ends a few seconds after
    the login), and speakerguardd-seat leaves a run for the same user alone."""
    path = path or SEAT_PENDING
    d = os.path.dirname(path)
    if d:
        os.makedirs(d, mode=0o700, exist_ok=True)
        os.chmod(d, 0o700)
    tmp = path + ".new"
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC | os.O_NOFOLLOW, 0o600)
    with os.fdopen(fd, "w") as f:
        f.write(time.strftime("%Y-%m-%dT%H:%M:%S%z") + "\n")
        if switching:
            f.write(f"switching={switching}\n")
    os.rename(tmp, path)


def mark_preparing(a, stage, uid=None):
    """Publish world-readable first-boot preparation state in
    /run/speakerguardd-graph/preparing.state so user sessions
    (speakerguardd-graph.service, speakerguardd-ready.service) can coordinate
    without deadlocking or restarting PipeWire."""
    if not getattr(a, "at_boot", False):
        return
    d = graph_dir_of(a)
    path = os.path.join(d, "preparing.state")
    with contextlib.suppress(OSError):
        os.makedirs(d, mode=0o755, exist_ok=True)
        os.chmod(d, 0o755)
        lines = [f"stage={stage}", f"pid={os.getpid()}"]
        if uid is not None:
            lines.append(f"uid={uid}")
        write_file(path, "\n".join(lines) + "\n", 0o644)


def clear_preparing(a):
    path = os.path.join(graph_dir_of(a), "preparing.state")
    with contextlib.suppress(OSError):
        os.unlink(path)


def mark_retry_pending(a, delay_s, reason):
    """Publish that a same-session retry is pending so the desktop shows
    'Speakers are being prepared' instead of unplugged External Headphones."""
    if not getattr(a, "at_boot", False):
        return
    d = graph_dir_of(a)
    path = os.path.join(d, "retry.state")
    with contextlib.suppress(OSError):
        os.makedirs(d, mode=0o755, exist_ok=True)
        os.chmod(d, 0o755)
        write_file(path, f"next={int(delay_s)}\nreason={reason}\n", 0o644)
    preparing_sink_on()


def clear_retry_pending(a):
    path = os.path.join(graph_dir_of(a), "retry.state")
    with contextlib.suppress(OSError):
        os.unlink(path)
    preparing_sink_off()


def retry_pending_delay(a):
    """If retry.state exists from an earlier boot run, return its scheduled
    delay in seconds (defaulting to RETRY_DELAYS_S[0]); else None."""
    path = os.path.join(graph_dir_of(a), "retry.state")
    if not os.path.exists(path):
        return None
    try:
        for line in (read_text(path) or "").splitlines():
            if line.startswith("next="):
                val = int(line.split("=", 1)[1].strip())
                if val > 0:
                    return val
    except ValueError:
        pass
    return RETRY_DELAYS_S[0]


def preparing_sink_on():
    with contextlib.suppress(OSError, subprocess.SubprocessError):
        p = tool("speakerguardd-provision")
        if not p or "preparing-on" not in run([p, "--help"]).stdout:
            return
        run_v2([p, "preparing-on"], timeout=10)


def preparing_sink_off():
    with contextlib.suppress(OSError, subprocess.SubprocessError):
        p = tool("speakerguardd-provision")
        if not p or "preparing-off" not in run([p, "--help"]).stdout:
            return
        run_v2([p, "preparing-off"], timeout=10)


def cancel_retry_timer(a=None):
    if a is not None and not os.path.exists(os.path.join(graph_dir_of(a), "retry.state")):
        return
    with contextlib.suppress(OSError, subprocess.SubprocessError):
        if systemctl("is-active", "-q", f"{RETRY_TIMER_UNIT}.timer").returncode == 0:
            systemctl("--no-ask-password", "stop", f"{RETRY_TIMER_UNIT}.timer")


def schedule_retry(delay_s, unit="aurora-speaker-upgrade.service"):
    """Arm a transient one-shot systemd timer to retry `unit` after `delay_s`
    seconds in the current session. Returns True if armed, False to fall back
    to EXIT_AGAIN."""
    if not shutil.which("systemd-run"):
        return False
    cancel_retry_timer()
    r = run([
        "systemd-run", "--quiet", "--no-ask-password", f"--unit={RETRY_TIMER_UNIT}",
        f"--on-active={int(delay_s)}s", "--timer-property=AccuracySec=1s",
        "--description=Retry speaker protection setup (aurora-speaker-upgrade)",
        "systemctl", "start", "--no-block", unit,
    ], stdin=subprocess.DEVNULL, timeout=15)
    return r.returncode == 0


def reset_retry_count(a):
    d = run_dir_of(a)
    for name in ("unsteady-tries", "network-tries"):
        with contextlib.suppress(OSError):
            os.unlink(os.path.join(d, name))


def write_notice(text, path=None):
    """The login notice (world-readable, never fatal: a notice that cannot be
    written changes nothing about the speakers)."""
    path = path or NOTICE
    with contextlib.suppress(OSError):
        d = os.path.dirname(path)
        if not os.path.isdir(d):
            # The tool's umask is 077; pam_motd's readers need 0755.
            os.makedirs(d, exist_ok=True)
            os.chmod(d, 0o755)
        tmp = path + ".new"
        fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC | os.O_NOFOLLOW, 0o644)
        with os.fdopen(fd, "w") as f:
            f.write(text.rstrip("\n") + "\n")
        os.chmod(tmp, 0o644)
        os.rename(tmp, path)


def _path_or_default(val, default):
    return val if isinstance(val, (str, os.PathLike)) and val else default


def desktop_notice_path(a=None):
    return _path_or_default(getattr(a, "desktop_notice", None), DESKTOP_NOTICE)


def clear_notice(path=None, desktop_path=None):
    for p in (_path_or_default(path, NOTICE), _path_or_default(desktop_path, DESKTOP_NOTICE)):
        with contextlib.suppress(OSError):
            os.unlink(p)


def desktop_reason(reason):
    """One plain sentence for the desktop notice explaining why the built-in
    speakers could not be enabled automatically."""
    lines = (reason or "").splitlines()
    text = lines[0].strip() if lines else ""
    low = text.lower()
    if "no protected playback row" in low:
        m = re.search(r"\b(AID\d+)\b", text)
        who = f" ({m.group(1)})" if m else ""
        return (f"Built-in speakers stay muted because this Mac's speaker protection{who} still needs a "
                "recorded playback test before it can be turned on.")
    if "macos-parity" in low or "parity gate" in low:
        return "Built-in speakers stay muted because this Mac's speaker tuning did not pass the macOS safety parity check."
    if "protection types not at parity" in low:
        return "Built-in speakers stay muted because this Mac's speaker protection type is not supported by this speakerguardd version yet."
    if "denied by board policy" in low:
        return "Built-in speakers stay muted because this Mac is held off by speakerguardd safety policy."
    if "amplifier fault" in low or "hardware fault" in low or "amp fault" in low:
        return "Built-in speakers stay muted because a speaker amplifier reported a hardware fault."
    if "no v2 speaker interface" in low:
        return "Built-in speakers stay muted because this kernel does not support speakerguardd v2 yet."
    if "lzfse" in low:
        return "Built-in speakers stay muted because the lzfse package needed to read this Mac's speaker tuning is not installed."
    if "different units" in low or "provenance" in low:
        return "Built-in speakers stay muted because the speaker tuning could not be verified for this Mac's hardware."
    if "no speaker tuning" in low or "could not compile" in low or "restore image" in low:
        return "Built-in speakers stay muted because this Mac's speaker tuning could not be read or compiled safely."
    if "self-check" in low or "wiring" in low:
        return "Built-in speakers stay muted because the silent speaker safety self-check did not pass on this kernel."
    if "not installed" in low:
        return "Built-in speakers stay muted because speakerguardd v2 is not installed."
    if text:
        short = re.split(r"\.(?:\s|$)", text, maxsplit=1)[0].strip()
        if len(short) > 140:
            short = short[:140].rstrip(" ,;:-")
        if short:
            return f"Built-in speakers stay muted because speaker protection refused this Mac: {short}."
    return "Built-in speakers stay muted because speaker protection could not verify this Mac."


NOTICE_V2_WAIT_S = 120.0
NOTICE_V2_POLL_S = 1.0


@contextlib.contextmanager
def _notice_lock(a):
    """Serialize notice writes with speakerguardd-provision activate via the
    shared prepare lock when writable (root); never fail a notice if the lock
    path cannot be opened (e.g. unprivileged unit tests)."""
    cm = prepare_locked(a)
    try:
        cm.__enter__()
    except OSError:
        yield
        return
    try:
        yield
    finally:
        cm.__exit__(None, None, None)


def floor_notice(a, mode, why, next_step, desktop=None, *, always=False,
                 wait_s=NOTICE_V2_WAIT_S, poll_s=NOTICE_V2_POLL_S,
                 sleep=time.sleep, clock=time.monotonic):
    """The login notice for a boot run that leaves the speakers at the floor.
    Transient boot skips (offline, busy graph) write a notice only on a dual
    kernel: on a v2-only kernel v2's own gate may still run the speakers from
    the installer's bundle. Permanent refusals and missing speaker cards pass
    `always=True`, which writes on every kernel unless speakerguardd v2 is
    active on the speakers. On a v2-only kernel, while v2 is queued or
    activating, wait up to `wait_s` for it to settle so neither a spurious
    notice is written during normal startup nor a needed notice is dropped if
    v2's gate or service refuses moments later. Serialized with
    `speakerguardd-provision activate` via `_notice_lock` so a concurrent
    activation cannot be overwritten by a stale notice. `desktop`: one plain
    sentence for the desktop notification."""
    if not getattr(a, "at_boot", False):
        return
    if not always and mode != "dual":
        return
    check_v2 = always and mode == "v2-only"
    deadline = clock() + wait_s if check_v2 else 0.0
    while True:
        if check_v2:
            while not v2_owns_speakers(mode, None) and v2_activating() and clock() < deadline:
                sleep(poll_s)
            if v2_owns_speakers(mode, None):
                return
        with _notice_lock(a):
            if check_v2:
                if v2_owns_speakers(mode, None):
                    return
                if v2_activating() and clock() < deadline:
                    continue
            write_notice(f"Built-in speakers are muted: {why}\n  {next_step}\n"
                         "  Details: sudo aurora-speaker-upgrade status; journalctl -b -u aurora-speaker-upgrade",
                         _path_or_default(getattr(a, "notice", None), None))
            if desktop:
                write_notice(desktop, desktop_notice_path(a))
            return


def boot_mode():
    """interface_mode()'s answer for a notice; None when it cannot tell."""
    try:
        return interface_mode()[0]
    except Exception:  # noqa: BLE001 - a notice never fails the run
        return None


def clear_seat_pending(path=None):
    with contextlib.suppress(FileNotFoundError):
        os.unlink(path or SEAT_PENDING)


def note_switching(a):
    """In a boot run that a login may restart (the marker is there): name the
    seat host it runs for."""
    path = getattr(a, "seat_pending", None) or SEAT_PENDING
    if getattr(a, "at_boot", False) and os.path.lexists(path):
        mark_seat_pending(path, seat0_host())


def next_retry_delay(a, endless=False, kind="unsteady"):
    """Return the next delay in seconds from RETRY_DELAYS_S (30 s, 1, 2, 5,
    10 min), incrementing the per-boot retry counter for `kind` in /run.
    Returns None once the schedule is exhausted (unless `endless`, which
    repeats the final 10 min interval, e.g. while waiting for Wi-Fi on an
    offline first boot)."""
    if not getattr(a, "at_boot", False):
        return None
    path = os.path.join(run_dir_of(a), f"{kind}-tries")
    try:
        tries = int(read_text(path) or 0)
    except (OSError, ValueError):
        tries = len(RETRY_DELAYS_S)
    if tries >= len(RETRY_DELAYS_S):
        return RETRY_DELAYS_S[-1] if endless else None
    try:
        os.makedirs(os.path.dirname(path), mode=0o700, exist_ok=True)
        os.chmod(os.path.dirname(path), 0o700)
        write_file(path, f"{tries + 1}\n", 0o600)
    except OSError:
        return None  # without a count there is no end to it
    return RETRY_DELAYS_S[tries]


def unsteady_again(a):
    """Backward-compatible boolean wrapper over next_retry_delay()."""
    return next_retry_delay(a, endless=False) is not None


def _uid_range(path="/etc/login.defs"):
    lo, hi = 1000, 60000
    try:
        with open(path) as f:
            for line in f:
                p = line.split()
                if len(p) >= 2 and p[0] in ("UID_MIN", "UID_MAX") and p[1].isdigit():
                    if p[0] == "UID_MIN":
                        lo = int(p[1])
                    else:
                        hi = int(p[1])
    except OSError:
        pass
    return lo, hi


def seat0_session():
    """(id, user name, class) of seat0's active session, or None."""
    try:
        sid = subprocess.run(
            ["loginctl", "show-seat", "seat0", "--property=ActiveSession", "--value"],
            capture_output=True, text=True, timeout=10,
        ).stdout.strip()
        if not sid:
            return None
        out = subprocess.run(
            ["loginctl", "show-session", sid, "--property=Name", "--property=Class"],
            capture_output=True, text=True, timeout=10,
        ).stdout
    except (OSError, subprocess.TimeoutExpired):
        return None
    props = dict(l.split("=", 1) for l in out.splitlines() if "=" in l)
    return sid, props.get("Name", ""), props.get("Class", "")


def seat0_user(etc="/etc"):
    """The regular user of seat0's active session, or None (no session, a
    greeter, no logind). Matches speakerguardd-provision's seat0_user()."""
    session = seat0_session()
    if session is None or session[2] != "user":
        return None
    try:
        pw = pwd.getpwnam(session[1])
    except (KeyError, TypeError):
        return None
    lo, hi = _uid_range(os.path.join(etc, "login.defs"))
    if not (lo <= pw.pw_uid <= hi) or os.path.basename(pw.pw_shell or "") in ("nologin", "false"):
        return None
    return pw.pw_name


def seat0_host(etc="/etc"):
    """Active seat0 regular user, greeter, or first-boot setup user
    (gnome-initial-setup, gdm-greeter, plasma-setup), or None."""
    u = seat0_user() if etc == "/etc" else seat0_user(etc)
    if u:
        return u
    session = seat0_session()
    if session is None:
        return None
    _, name, cls = session
    if cls == "greeter" or (cls == "user" and name == "plasma-setup"):
        try:
            pw = pwd.getpwnam(name)
        except (KeyError, TypeError):
            return None
        if pw.pw_uid != 0:
            return pw.pw_name
    return None


def hand_over_if_seat_moved(v2_unit_name):
    """If seat0 moved to another user while aurora-speaker-upgrade was
    completing the switch (e.g. gnome-initial-setup -> new user), trigger
    handover synchronously before clearing `preparing.state` so the new
    user's PipeWire starts directly on the finished speaker graph."""
    p = tool("speakerguardd-provision")
    if not p:
        return
    with contextlib.suppress(OSError, subprocess.SubprocessError):
        run_v2([p, "seat", "--unit", v2_unit_name, "--graph-unit", graph_unit()], timeout=30)


def read_v2_user(conf=None):
    """The provisioned seat user's name from speakerguardd.conf, or None."""
    text = read_text(conf or V2_CONF) or ""
    for line in text.splitlines():
        if line.startswith("SGV2_USER="):
            return line.split("=", 1)[1].strip() or None
    return None


def read_v2_uid(conf=None):
    """The provisioned seat user's UID from speakerguardd.conf, or None."""
    text = read_text(conf or V2_CONF) or ""
    for line in text.splitlines():
        if line.startswith("SGV2_UID="):
            val = line.split("=", 1)[1].strip()
            if val.isdigit():
                return int(val)
    return None


def _user_unit_state(uid, unit):
    """Query `uid`'s user systemd manager for `unit`'s ActiveState,
    or None when the user has no running user bus or the query fails.

    Uses setpriv directly on the user's own bus rather than
    `systemctl --user --machine=USER@` (which fails under piped stdout from a
    system unit), matching speakerguardd-provision's user_systemctl()."""
    if uid is None:
        return None
    rt = f"/run/user/{uid}"
    if not os.path.exists(os.path.join(rt, "bus")):
        return None
    try:
        pw = pwd.getpwuid(uid)
    except KeyError:
        return None
    env = {
        "PATH": os.environ.get("PATH") or "/usr/bin:/bin",
        "HOME": pw.pw_dir,
        "USER": pw.pw_name,
        "LOGNAME": pw.pw_name,
        "XDG_RUNTIME_DIR": rt,
        "DBUS_SESSION_BUS_ADDRESS": f"unix:path={rt}/bus",
    }
    cmd = [
        "setpriv", f"--reuid={pw.pw_uid}", f"--regid={pw.pw_gid}", "--init-groups", "--",
        "systemctl", "--user", "show", "--property=ActiveState", "--value", unit,
    ]
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=5, env=env, stdin=subprocess.DEVNULL)
    except (OSError, subprocess.TimeoutExpired):
        return None
    if r.returncode != 0:
        return None
    return (r.stdout or "").strip() or None


def _user_pipewire_state(uid):
    """Query `uid`'s user systemd manager for `pipewire.service`'s ActiveState."""
    return _user_unit_state(uid, "pipewire.service")


def _user_pipewire_socket_state(uid):
    """Query `uid`'s user systemd manager for `pipewire.socket`'s ActiveState."""
    return _user_unit_state(uid, "pipewire.socket")


def session_pipewire_running(uid):
    """Whether `uid`'s `pipewire.service` is active and its socket exists.

    Checking only `/run/user/<uid>/pipewire-0` is not enough under socket
    activation: `pipewire.socket` creates that file before `pipewire.service`
    starts, while `speakerguardd-graph.service` is still holding PipeWire."""
    if uid is None:
        return False
    return _user_pipewire_state(uid) == "active" and os.path.exists(f"/run/user/{uid}/pipewire-0")


def session_pipewire_waiting(uid):
    """Whether `uid` has a running user systemd manager whose `pipewire.socket`
    is active (listening) while `pipewire.service` has not started yet (e.g.
    held behind `speakerguardd-graph.service`). A stopped `pipewire.socket`
    returns False so the caller runs `session_start()` instead of waiting on
    a dead socket."""
    state = _user_pipewire_state(uid)
    if state is None or state in ("active", "activating"):
        return False
    return _user_pipewire_socket_state(uid) == "active"


def wait_session_pipewire(uid, limit=SESSION_APPEAR_WAIT_S, sleep=time.sleep, clock=time.monotonic):
    """Wait up to `limit` s for `uid`'s `pipewire.service` to become active
    (and its socket to exist) after `speakerguardd-graph.service` links the
    generated graph (zero-restart path)."""
    if uid is None or session_pipewire_running(uid):
        return True
    deadline = clock() + limit
    while clock() < deadline:
        if session_pipewire_running(uid):
            return True
        sleep(0.1)
    return session_pipewire_running(uid)


def _only_no_seat_reason(stderr):
    """Provisioning older than EXIT_NO_SEAT exits 1 for a missing seat user
    and lists it as its only reason ("  - no seat user: ..."). Current
    provisioning exits 1 only when the missing seat user comes with another
    reason, which is a refusal, not a retry: it lists two or more."""
    reasons = [l.split("  - ", 1)[1] for l in stderr.splitlines() if "  - " in l]
    return len(reasons) == 1 and reasons[0].startswith("no seat user:")


def _provision_reason(stderr):
    """The first non-seat refusal reason logged by speakerguardd-provision."""
    reasons = [l.split("  - ", 1)[1].strip() for l in stderr.splitlines() if "  - " in l]
    real = [r for r in reasons if not r.startswith("no seat user:")]
    return real[0] if real else (reasons[0] if reasons else None)


def _provision_supports_allow_unlisted(p):
    try:
        r = run([p, "--help"], timeout=10)
    except (OSError, subprocess.SubprocessError):
        return False
    return "--allow-unlisted" in ((r.stdout or "") + (r.stderr or ""))


def provision(store, a):
    p = tool("speakerguardd-provision")
    if not p:
        raise Refused("speakerguardd v2 is not installed (no speakerguardd-provision)")
    argv = [p, "run"] + (["--force"] if a.force else [])
    if not getattr(a, "at_boot", False) and _provision_supports_allow_unlisted(p):
        argv.append("--allow-unlisted")
    r = run_v2(argv)
    sys.stderr.write(r.stderr[-2000:])
    if r.returncode == EXIT_NO_SEAT or (r.returncode == 1 and _only_no_seat_reason(r.stderr)):
        raise NoSeatUser(
            "no seat user yet (the first login on seat0 retries this switch): "
            "the speakers stay at the kernel's floor until then")
    if r.returncode != 0:
        why = _provision_reason(r.stderr)
        if why:
            raise Refused(f"speakerguardd v2 refused this Mac: {why}")
        raise Refused(f"speakerguardd v2 could not compile this Mac's tuning (exit {r.returncode})")


def v2_tuning_args(conf=None):
    """The tuning source the units pass the self-check (SGV2_TUNING)."""
    with contextlib.suppress(OSError):
        with open(conf or V2_CONF) as f:
            for line in f:
                if line.startswith("SGV2_TUNING="):
                    return shlex.split(line.split("=", 1)[1])
    return []


def _cannot_reason(path):
    """The cannot-run step's own detail from `speakerguardd-selfcheck verify --json`."""
    try:
        steps = json.loads(read_text(path) or "{}").get("steps", [])
    except ValueError:
        return None
    for st in steps:
        if isinstance(st, dict) and st.get("result") == "cannot-run" and st.get("detail"):
            name = st.get("name")
            return f"{name}: {st['detail']}" if name else st["detail"]
    return None


def _refused_reason(path):
    """The refused step's own detail from `speakerguardd-selfcheck verify --json`."""
    try:
        steps = json.loads(read_text(path) or "{}").get("steps", [])
    except ValueError:
        return None
    for st in steps:
        if isinstance(st, dict) and st.get("result") == "refused" and st.get("detail"):
            name = st.get("name")
            return f"{name}: {st['detail']}" if name else st["detail"]
    return None


def _only_graph_refused(path):
    """Whether verify's audio graph step alone refused: its other steps
    (kernel, hardware, tuning) come first and passed."""
    try:
        steps = json.loads(read_text(path) or "{}").get("steps", [])
    except ValueError:
        return False
    return [st.get("name") for st in steps if isinstance(st, dict) and st.get("result") != "pass"] == ["graph"]


def _is_sched_other(path):
    """Whether verify's graph step refused specifically because PipeWire's
    speaker loop ran with SCHED_OTHER (failed RT promotion)."""
    try:
        steps = json.loads(read_text(path) or "{}").get("steps", [])
    except ValueError:
        return False
    for st in steps:
        if isinstance(st, dict) and st.get("name") == "graph" and st.get("result") == "refused":
            return "SCHED_OTHER" in str(st.get("detail", ""))
    return False


def rtkit_ready(timeout=5.0):
    """Probe whether rtkit-daemon answers on D-Bus (fallback check when a host
    lacks RLIMIT_RTPRIO). True = responsive, False = unresponsive, None = no busctl."""
    if not shutil.which("busctl"):
        return None
    try:
        r = run([
            "busctl", "get-property",
            "org.freedesktop.RealtimeKit1", "/org/freedesktop/RealtimeKit1",
            "org.freedesktop.RealtimeKit1", "MaxRealtimePriority",
        ], timeout=timeout)
        return r.returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        return False


def selfcheck(a, mode=None, sleep=time.sleep, *, need_session_uid=None, seat=None):
    """SGFIX's verify: 0 pass, 1 refused, 2 cannot run, 3 error. Until
    `verify` exists: a passing record for this kernel and blob, else a full
    `run`. On a dual kernel the hardware record of this kernel is made
    first (`run --switch-interface`: reused at once when it is bound
    already), with the speakers on the v2 lease, so verify has it. On a
    v2-only kernel the record is made when `check` finds no passing record
    for this kernel and blob yet (a fresh install's first login, or a new
    blob). When `need_session_uid` is set, the user's PipeWire has not started
    yet (speakerguardd-graph.service is waiting on Step 1): release it with
    `stage=need-session` so PipeWire starts ONCE with the finished graph
    instead of being stopped and restarted. True when verify left its live
    pilots to selfcheck_live."""
    p = tool("speakerguardd-selfcheck")
    if not p:
        raise Refused("speakerguardd v2 is not installed (no speakerguardd-selfcheck)")
    js = os.path.join(a.scratch, "selfcheck.json")
    os.makedirs(a.scratch, mode=0o700, exist_ok=True)
    h = run([p, "--help"])
    help_text = h.stdout + h.stderr
    has_verify = bool(re.search(r"\bverify\b", help_text))
    if mode == "dual" and "--switch-interface" in help_text:
        r = run_v2([p, "run", "--switch-interface", "--params", PARAMS, "--", *v2_tuning_args()])
        sys.stderr.write(r.stderr[-3000:])
        if r.returncode != 0:
            raise Refused(f"the silent hardware self-check failed on this kernel (exit {r.returncode}): "
                          f"{NO_SWITCH}")
        # The boot did not prepare v2 on a Mac that was not switched yet (the
        # gate started nothing), and a refusal may have removed the graph:
        # generate it from the record just made and bring the session onto
        # it (as speakerguardd-selfcheck.service's ExecStartPost does at
        # boot), so verify's graph step sees it.
        graph_activate()
        if need_session_uid is not None:
            # Release speakerguardd-graph.service so PipeWire starts once on
            # the finished graph without any stop/restart cycle.
            mark_preparing(a, "need-session", uid=need_session_uid)
            wait_session_pipewire(need_session_uid, sleep=sleep)
            mark_preparing(a, "verify-user", uid=need_session_uid)
        else:
            session_start()
    elif mode == "v2-only" and has_verify:
        # On a v2-only kernel a fresh install's first login (or a new blob)
        # has no bound hardware record yet: run the silent hardware check
        # first (stopping the seat session and any running v2 so nothing
        # holds the PCMs or "Speaker Protection"), then activate the graph
        # before verify. If a passing record already matches this kernel and
        # blob, leave the running session and v2 alone and only ensure this
        # boot's graph is generated.
        if run_v2([p, "check", "--params", PARAMS]).returncode != 0:
            if need_session_uid is not None:
                systemctl("stop", v2_unit())
                r = run_v2([p, "run", "--params", PARAMS, "--", *v2_tuning_args()])
                sys.stderr.write(r.stderr[-3000:])
                if r.returncode != 0:
                    raise Refused(f"the silent hardware self-check failed on this kernel (exit {r.returncode}): "
                                  f"{NO_SWITCH}")
                graph_activate()
                mark_preparing(a, "need-session", uid=need_session_uid)
                wait_session_pipewire(need_session_uid, sleep=sleep)
                mark_preparing(a, "verify-user", uid=need_session_uid)
            else:
                try:
                    session_stop()
                    systemctl("stop", v2_unit())
                    r = run_v2([p, "run", "--params", PARAMS, "--", *v2_tuning_args()])
                    sys.stderr.write(r.stderr[-3000:])
                    if r.returncode != 0:
                        raise Refused(f"the silent hardware self-check failed on this kernel (exit {r.returncode}): "
                                      f"{NO_SWITCH}")
                    graph_activate()
                finally:
                    session_start()
        else:
            graph_activate()
            if need_session_uid is not None:
                mark_preparing(a, "need-session", uid=need_session_uid)
                wait_session_pipewire(need_session_uid, sleep=sleep)
                mark_preparing(a, "verify-user", uid=need_session_uid)
    early = False
    if has_verify:
        # speakerguardd v2 starts only after this check.
        early = "--before-start" in help_text
        argv = [p, "verify", "--params", PARAMS, "--json", js] + (["--before-start"] if early else [])
        watch = _switch_seat if seat is None else seat
        with contextlib.suppress(FileNotFoundError):
            os.unlink(js)
        r = run_v2_watching_seat(argv, seat=watch)
        if r.returncode != 0 and _seat_changed(watch):
            sys.stderr.write(r.stderr[-3000:])
            raise SeatMoved("seat0's session changed during the pre-start speaker check")
        if early and r.returncode == 1 and _only_graph_refused(js):
            sys.stderr.write(r.stderr[-3000:])
            if _is_sched_other(js):
                # PipeWire only requests RT priority at startup: re-checking
                # the same PID cannot pass. Wait past rtkit's 20 s burst
                # window, confirm rtkit responds if used, and restart PipeWire
                # once before checking again.
                say(f"PipeWire speaker loop lacked real-time priority; waiting {RTKIT_BURST_WAIT_S} s for rtkit and restarting audio once")
                _sleep_watching_seat(RTKIT_BURST_WAIT_S, watch, sleep=sleep)
                if rtkit_ready() is False:
                    say("rtkit is not answering on D-Bus yet; deferring to scheduled retry")
                    raise GraphUnsteady("the speaker graph lacked real-time priority (rtkit unavailable): "
                                        f"{NO_SWITCH}; retrying in this session")
                session_stop()
                session_start()
            else:
                # The session has just started, often in the middle of a login:
                # its graph may still be loading.
                say(f"the speaker graph was not steady yet; checking once more in {LIVE_AGAIN_S} s")
                _sleep_watching_seat(LIVE_AGAIN_S, watch, sleep=sleep)
            os.unlink(js)
            r = run_v2_watching_seat(argv, seat=watch)
            if r.returncode != 0 and _seat_changed(watch):
                sys.stderr.write(r.stderr[-3000:])
                raise SeatMoved("seat0's session changed during the pre-start speaker check")
            if r.returncode == 1 and _only_graph_refused(js):
                sys.stderr.write(r.stderr[-3000:])
                raise GraphUnsteady("the speaker graph was not steady before speakerguardd v2 started, twice: "
                                    f"{NO_SWITCH}; try again later")
        code = r.returncode
    else:
        r = run_v2([p, "check", "--params", PARAMS])
        code = r.returncode
        if code != 0:
            r = run_v2([p, "run", "--params", PARAMS])
            code = 0 if r.returncode == 0 else 1
    sys.stderr.write(r.stderr[-3000:])
    if code == 0:
        return early
    if code == 2:
        why = _cannot_reason(js)
        if why:
            raise GraphUnsteady(f"the self-check cannot run now ({why}): try again later")
        raise GraphUnsteady("the self-check cannot run now (a session holds the speakers, or no card): try again later")
    why = _refused_reason(js)
    if why:
        raise Refused(f"the speaker self-check refused this Mac ({why}): {NO_SWITCH}")
    raise Refused(f"the speaker self-check refused this Mac (exit {code}): {NO_SWITCH}")


# A login's own load can stall the audio graph while the pilots play.
LIVE_AGAIN_S = 10


def selfcheck_live(a, sleep=time.sleep, seat=None):
    """The whole verify, once v2 runs. True when it played its silent pilots
    (it plays none without a user session). A graph that stalled under the
    pilots gets a second look, which must play them too: a look that played
    nothing cannot clear one that refused. When `seat` is given and seat0's
    session changes (e.g. the owner signs in and takes /dev/snd uaccess ACLs
    from the setup wizard), the check stops immediately with SeatMoved instead
    of waiting LIVE_AGAIN_S and repeating in the old session."""
    js = os.path.join(a.scratch, "selfcheck.json")
    watch = _switch_seat if seat is None else seat
    for again in (True, False):
        if _seat_changed(watch):
            raise SeatMoved("seat0's session changed during the live check")
        with contextlib.suppress(FileNotFoundError):
            os.unlink(js)
        r = run_v2_watching_seat([tool("speakerguardd-selfcheck"), "verify", "--params", PARAMS, "--json", js],
                                 seat=watch)
        sys.stderr.write(r.stderr[-3000:])
        if r.returncode != 0 and _seat_changed(watch):
            raise SeatMoved("seat0's session changed during the live check")
        if r.returncode != 1 or not _only_graph_refused(js):
            break
        if not again:
            raise GraphUnsteady("the speaker graph was not steady under the running speakerguardd v2, twice: "
                                f"{NO_SWITCH}; try again later")
        say(f"the speaker graph was not steady yet; checking once more in {LIVE_AGAIN_S} s")
        _sleep_watching_seat(LIVE_AGAIN_S, watch, sleep=sleep)
    if r.returncode == 2:
        why = _cannot_reason(js)
        if why:
            raise GraphUnsteady(f"the self-check cannot run on the running speakerguardd v2 now ({why}): try again later")
        raise GraphUnsteady("the self-check cannot run on the running speakerguardd v2 now: try again later")
    if r.returncode != 0:
        why = _refused_reason(js)
        if why:
            raise Refused(f"the speaker self-check refused the running speakerguardd v2 ({why}): {NO_SWITCH}")
        raise Refused(f"the speaker self-check refused the running speakerguardd v2 (exit {r.returncode}): {NO_SWITCH}")
    played = json.loads(read_text(js))["live_pilots"]
    if not again and not played:
        raise GraphUnsteady("the speaker graph was not steady under the running speakerguardd v2, and the second "
                            f"check could not play its silent streams: {NO_SWITCH}; try again later")
    return played


# --- the kernel interlock (SGUP-KI) -------------------------------------------

def _has(card, name):
    # cget, not `amixer controls`: inactive controls are not listed there.
    return run(["amixer", "-c", card, "cget", f"name={name}"]).returncode == 0


def interface_mode():
    """('dual' (the kernel has the interlock switch) | 'v2-only' (a fleet
    kernel: only the v2 interface) | 'legacy-only' | 'none', card)."""
    cards = sorted(c[4:] for c in (os.listdir("/proc/asound") if os.path.isdir("/proc/asound") else [])
                   if re.fullmatch(r"card\d+", c))
    for card in cards:
        if _has(card, INTERFACE_CTL):
            return "dual", card
    for card in cards:
        if _has(card, IF_V2):
            return "v2-only", card
    for card in cards:
        if _has(card, IF_UNLOCK):
            return "legacy-only", card
    return "none", None


# How long a boot run waits for the speaker card. The unit is ordered after
# sound.target, but the card's driver can bind a second after that (J413: the
# card registered 1 s after the run on a fresh boot), and a run that finds no
# card waits for the next boot.
CARD_WAIT_S = 120
# How long a boot run keeps starting new attempts at the pinned restore
# image (a retry-start budget: an attempt started inside it runs to the end
# under the reader's own HTTP timeouts). On a fresh J413 boot
# network-online.target was reached before DNS answered, and the run gave up
# until the next boot.
NET_WAIT_S = 180



def card_identity(card):
    """The card's ALSA id (/proc/asound/cardN/id, e.g. AppleJ413), or None
    when card N is gone. With the number it tells a reprobed or renumbered
    card from the one a run started on."""
    try:
        with open(f"/proc/asound/card{card}/id") as f:
            return f.read().strip()
    except OSError:
        return None


def same_speaker_card(mode, card, ident):
    """Retry unless the kernel still serves `mode` on the same card number
    with the same ALSA id. Called after the restore image fetch, which can
    take minutes at boot, before anything changes provisioning or the
    protection switch."""
    now_mode, now_card = interface_mode()
    now_ident = card_identity(now_card) if now_card is not None else None
    if not ident or not now_ident or (now_mode, now_card) != (mode, card) or now_ident != ident:
        raise Retry(f"the speaker card changed during the fetch (was {mode} on card {card} {ident}, now "
                    f"{now_mode} on card {now_card} {now_ident}): "
                    "nothing changed, try again")


def wait_interface_mode(wait, dt=None, sleep=time.sleep, clock=time.monotonic):
    """interface_mode(), waiting up to `wait` seconds for the speaker card
    while the device tree describes one. A tree with no speaker card is a
    retry at once with the reason: this kernel's device tree lacks the
    speaker nodes, so nothing can register until a kernel/DTB update that
    has them."""
    deadline = clock() + wait
    while True:
        mode, card = interface_mode()
        if mode != "none":
            return mode, card
        if unit.dt_speaker_card(dt) is False:
            raise Retry("the device tree describes no speaker card (no enabled apple,macaudio node with a "
                        "Speaker link): this kernel's device tree lacks the speaker amp nodes; the speakers "
                        "stay at the kernel's own limit until a kernel and boot update that carries them")
        if clock() >= deadline:
            raise Retry(f"no speaker card yet (waited {wait:.0f} s)")
        sleep(0.5)


def interface_get(card):
    """The kernel's current speaker protection interface (IF_V2, IF_UNLOCK)
    on a dual kernel, or None when it cannot be read."""
    r = run(["amixer", "-c", card, "cget", f"name={INTERFACE_CTL}"])
    items = dict(re.findall(r"Item #(\d+) '([^']*)'", r.stdout))
    m = re.search(r"(?m)^\s*: values=(\d+)", r.stdout)
    return items.get(m.group(1)) if r.returncode == 0 and m else None


def interface_set(card, value):
    r = run(["amixer", "-c", card, "-q", "cset", f"name={INTERFACE_CTL}", value])
    if r.returncode != 0:
        raise Refused(f"the kernel refused the interface switch to {value!r}: {r.stderr.strip()}")


def systemctl(*args):
    return run(["systemctl", *args])


_REAL_SYSTEMCTL = systemctl


def starts_at_boot(unit):
    """Whether the boot starts `unit`: it is enabled (a link in /etc, from
    `systemctl enable` or a preset), or a target pulls it in through a link the
    package ships in /usr/lib (Arch: pacman applies no presets, and
    `systemctl is-enabled` says "disabled" there). Never a masked unit. The
    same test as speakerguardd-provision's."""
    if systemctl("is-enabled", "-q", unit).returncode == 0:
        return True
    r = systemctl("show", "--property=LoadState", "--property=UnitFileState",
                  "--property=WantedBy", "--property=RequiredBy", unit)
    if r.returncode != 0:
        return False
    props = dict(line.split("=", 1) for line in r.stdout.splitlines() if "=" in line)
    if props.get("LoadState") != "loaded" or props.get("UnitFileState", "").startswith("masked"):
        return False
    return bool(props.get("WantedBy", "").split() or props.get("RequiredBy", "").split())


def v2_unit():
    """The v2 supervisor's unit: the distributions name it
    speakerguardd-v2.service beside speakerguardd 0.1; upstream names it
    speakerguardd.service."""
    for u in V2_UNITS:
        r = systemctl("show", "-p", "ExecStart", "--value", u)
        if r.returncode == 0 and "speakerguardd-v2" in r.stdout:
            return u
    return V2_UNITS[0]


def older_units():
    """The older speaker daemons' units, where a distribution still has them
    (speakersafetyd, speakerguardd 0.1 and its K114 build). Only ever
    stopped, never started: on a dual kernel one of them may hold the volume
    lock and the sense PCM the switch needs. Listed by name: v2's own units
    share the speakerguardd prefix."""
    v2 = v2_unit()
    return [u for u in ("speakersafetyd.service", "speakerguardd.service", "speakerguardd-k114.service") if u != v2]


def graph_unit():
    return "speakerguardd-v2-graph.service" if v2_unit() == "speakerguardd-v2.service" else "speakerguardd-graph.service"


def graph_activate():
    p = tool("speakerguardd-provision")
    if not p:
        return
    r = run_v2([p, "activate", "--graph-unit", graph_unit()])
    sys.stderr.write(r.stderr[-1000:])
    if r.returncode != 0:
        raise Refused(f"speakerguardd v2 could not generate this Mac's speaker graph (exit {r.returncode})")


def graph_deactivate():
    """v2's session graph goes too, so the seat user's running session plays
    through the distribution's speaker graph again in this boot."""
    p = tool("speakerguardd-provision")
    if not p or "deactivate" not in run([p, "--help"]).stdout:
        return
    r = run_v2([p, "deactivate", "--graph-unit", graph_unit()])
    sys.stderr.write(r.stderr[-1000:])


def _session(verb, limit):
    p = tool("speakerguardd-provision")
    if not p or verb not in run([p, "--help"]).stdout:
        return None
    argv = [p, verb] + (["--graph-unit", graph_unit()] if verb == "session-start" else [])
    try:
        r = run_v2(argv, timeout=limit)
    except subprocess.TimeoutExpired:
        say(f"speakerguardd-provision {verb} did not finish within {limit} s")
        return False
    sys.stderr.write(r.stderr[-2000:])
    return r.returncode == 0


def session_stop():
    """The seat user's PipeWire, WirePlumber and pipewire-pulse stop before
    the speaker interface switches. A unit that will not stop even after
    SIGKILL refuses the switch."""
    if _session("session-stop", SESSION_STOP_LIMIT_S) is False:
        raise Refused(f"the seat user's audio session did not stop: {NO_SWITCH}")


def session_start():
    """The session session_stop stopped starts again (on whatever graph is
    in place now). Never fails: a session that does not come back only
    means no sound until the user logs in again."""
    _session("session-start", SESSION_START_LIMIT_S)


def older_stop():
    """Stops any older speaker daemon that still runs; nothing starts one
    again."""
    for u in older_units():
        systemctl("stop", u)


_CURSOR_RE = re.compile(r"^[A-Za-z0-9_=;:,./+-]+$")


def _capture_journal_cursor():
    """Capture the current boot journal cursor right before restarting
    speakerguardd-v2 so post-trial amp-fault queries use `--after-cursor`
    (immune to wall-clock adjustments backwards during the trial). Returns ''
    if unavailable or when `v2_log` is mocked in tests."""
    if v2_log is not _REAL_V2_LOG:
        return ""
    try:
        rs = run(["journalctl", "--sync"], timeout=5)
        if rs.returncode != 0:
            return ""
        rq = run(["journalctl", "-b", "-n", "0", "--show-cursor", "--no-pager"], timeout=5)
        if rq.returncode != 0:
            return ""
    except (OSError, subprocess.SubprocessError):
        return ""
    for line in reversed((rq.stdout or "").splitlines()):
        s = line.strip()
        if s.startswith("-- cursor: "):
            cur = s[len("-- cursor: "):].strip()
            if cur and _CURSOR_RE.match(cur):
                return cur
    return ""


def v2_log(unit, since_epoch=None, *, cursor=""):
    """The log of `unit`: when `cursor` is given, syncs the journal and reads
    ALL starts of `unit` via `--after-cursor=<cursor>` (immune to wall-clock
    step-back). When only `since_epoch` is given, syncs and uses
    `--since=@<since>`. Without either, reads the current InvocationID."""
    cur = (cursor or "").strip()
    if cur or since_epoch is not None:
        if cur and not _CURSOR_RE.match(cur):
            raise OSError("invalid journal cursor")
        rs = run(["journalctl", "--sync"], timeout=5)
        if rs.returncode != 0:
            raise OSError(f"journalctl --sync exited {rs.returncode}")
        if cur:
            qcmd = ["journalctl", "-b", "-u", unit, f"--after-cursor={cur}", "--no-pager", "-o", "cat"]
        else:
            since = max(0, int(since_epoch) - 1)
            qcmd = ["journalctl", "-b", "-u", unit, f"--since=@{since}", "--no-pager", "-o", "cat"]
        rq = run(qcmd, timeout=10)
        if rq.returncode != 0:
            raise OSError(f"journalctl query for {unit} exited {rq.returncode}")
        return rq.stdout or ""
    start = systemctl("show", "-p", "InvocationID", "--value", unit).stdout.strip()
    if not start:
        return ""
    return run(["journalctl", f"_SYSTEMD_INVOCATION_ID={start}", "--no-pager", "-o", "cat"]).stdout


_REAL_V2_LOG = v2_log


def _check_trial_journal_amp_fault(unit, since_epoch=None, *, cursor=""):
    """Fail-closed journal check after a failed or interrupted live trial.
    Prefers `--after-cursor=<cursor>` over wall-clock `--since`.
    Returns ('amp_fault', reason), ('journal_unreadable', reason), or ('clean', '')."""
    if v2_log is not _REAL_V2_LOG:
        try:
            text = v2_log(unit)
        except (OSError, subprocess.SubprocessError) as e:
            return "journal_unreadable", f"journal unreadable ({e}); failing closed for this boot"
        if amp_fault(text or ""):
            return "amp_fault", AMP_FAULT
        return "clean", ""
    cur = (cursor or "").strip()
    if not cur and since_epoch is None:
        return "journal_unreadable", "missing trial journal cursor/timestamp for journal check; failing closed for this boot"
    try:
        text = v2_log(unit, since_epoch=since_epoch, cursor=cur)
    except (OSError, subprocess.SubprocessError) as e:
        return "journal_unreadable", f"journal sync/query failed ({e}); failing closed for this boot"
    if amp_fault(text):
        return "amp_fault", AMP_FAULT
    if not text.strip():
        return "journal_unreadable", f"journal returned zero entries for {unit}; failing closed for this boot"
    return "clean", ""


def amp_fault(log):
    return re.search(r"^amp fault, protection withdrawn until restart", log, re.M) is not None


def wait_v2(played, wait=GRANT_WAIT_S, since_epoch=None, *, cursor=""):
    """v2 runs and, once something played, its log says it had the speakers.
    An idle v2 may say nothing, and the kernel also logs the self-check's own
    grant. After a hard amp fault v2 keeps running but gives the speakers up
    until it restarts, whatever it had before."""
    unit = v2_unit()
    end = time.monotonic() + wait
    while time.monotonic() < end:
        if systemctl("is-active", "-q", unit).returncode == 0:
            if not played:
                return True
            try:
                log_text = (v2_log(unit, since_epoch=since_epoch, cursor=cursor)
                            if (v2_log is _REAL_V2_LOG and (cursor or since_epoch is not None))
                            else v2_log(unit))
            except (OSError, subprocess.SubprocessError):
                log_text = ""
            if amp_fault(log_text):
                raise AmpFault(AMP_FAULT)
            if re.search(r"^protection granted$", log_text, re.M):
                return True
        time.sleep(0.5)
    return False


_REAL_WAIT_V2 = wait_v2


# --- commands ----------------------------------------------------------------

LOCK_RETRIES = 3
LOCK_RETRY_DELAY_S = 0.01


def _teardown_dead_trial_already_locked(trial_path, store_dir=None):
    """Called immediately inside `locked()` while holding UPGRADE_LOCK
    exclusively: if a leftover dead or unreadable `/run/trial` exists (or an
    amp-fault marker is latched), tear it down BEFORE `run`/`check`/`collect`
    does anything else so no command ever sits on top of an unwatched trial."""
    if not trial_path:
        return False
    af_blocked, _ = amp_fault_blocked(trial_path=trial_path)
    has_trial = os.path.lexists(trial_path)
    if not has_trial and not af_blocked:
        return False
    gate = tool("speakerguardd-gate")
    if gate and systemctl is _REAL_SYSTEMCTL and os.path.isdir("/run/systemd/system"):
        mode, _ = interface_mode()
        kiface = "dual" if mode == "dual" else ("v2" if mode == "v2-only" else "")
        r = run([
            gate, "cleanup-trial",
            "--already-locked",
            "--setting", os.path.join(store_dir or STORE, "interface"),
            "--trial-setting", str(trial_path),
            "--upgrade-lock", LOCK,
            "--state", STATE_V2,
            "--v2-unit", v2_unit(),
            "--conf", V2_CONF,
            "--kernel-iface", kiface,
        ], timeout=60)
        if r.returncode != 0:
            raise Retry(
                f"could not finish cleaning up previous speaker trial (cleanup-trial exited {r.returncode}): "
                "try again"
            )
        return has_trial
    return clear_trial(path=trial_path)


@contextlib.contextmanager
def locked(retries=LOCK_RETRIES, delay=LOCK_RETRY_DELAY_S, sleep=time.sleep, trial_path=None, store_dir=None):
    global _upgrade_lock_depth
    make_parents(LOCK, mode=0o755)
    fd = os.open(LOCK, os.O_RDWR | os.O_CREAT | os.O_CLOEXEC | os.O_NOFOLLOW, 0o600)
    for attempt in range(retries + 1):
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            break
        except BlockingIOError:
            if attempt >= retries:
                os.close(fd)
                raise Retry("another aurora-speaker-upgrade is running") from None
            sleep(delay)
    with contextlib.suppress(OSError):
        pid = os.getpid()
        st = proc_start_time(pid) or ""
        bid = boot_id() or ""
        os.ftruncate(fd, 0)
        os.lseek(fd, 0, os.SEEK_SET)
        os.write(fd, f"pid={pid}\nstart_time={st}\nboot_id={bid}\nrole=upgrade\n".encode("utf-8"))
    _upgrade_lock_depth += 1
    try:
        if trial_path:
            _teardown_dead_trial_already_locked(trial_path, store_dir=store_dir)
        yield
    finally:
        _upgrade_lock_depth -= 1
        os.close(fd)


def live_sound_into(root):
    """speakerguardd-provision's --root moves its reads of /proc/asound and
    /dev/snd along with its writes (its tests fake the cards there). A dry
    run compiles against this Mac's live cards, so the test root links them
    in."""
    for path in ("/proc/asound", "/dev/snd"):
        link = os.path.join(root, path.lstrip("/"))
        os.makedirs(os.path.dirname(link), exist_ok=True)
        os.symlink(path, link)


def cmd_check(a):
    """A dry run: collect, compile and self-check this Mac's tuning in the
    /run scratch only. Nothing is stored and no configuration is written.
    On a dual kernel, where no hardware record of this kernel exists before
    a switch, the silent switch test runs into the private root, with the
    interface lent to it for a few seconds (check_hardware). When speakerguardd v2 already owns the speakers
    in this boot, the test does not run and the check cannot run (2): a dry
    run never takes the speakers from v2. Exit codes are the self-check's: 0 pass,
    1 refused, 2 cannot run, 3 error."""
    out = {"result": "error", "kernel": os.uname().release, "steps": []}

    def step(name, result, detail=""):
        out["steps"].append({"name": name, "result": result, "detail": detail})
        say(f"check: {name}: {result}{': ' + detail if detail else ''}")

    def finish(result, code, reason=""):
        out["result"], out["reason"] = result, reason
        if a.json:
            with open(a.json, "w") as f:
                json.dump(out, f, indent=2, sort_keys=True)
                f.write("\n")
        say(f"check: {result.upper()}" + (f": {reason}" if reason else ""))
        return code

    try:
        identity = collect.Identity(a.adt)
        out.update(board=identity.board, acoustic_id=identity.acoustic, unit_bound=identity.matches_dt())
        if not out["unit_bound"]:
            step("identity", "refused", "the Linux device tree and the ADT name different units")
            return finish("refused", EXIT_REFUSED, "the device tree and the ADT name different units")
        step("identity", "pass", f"{identity.board}, AID{identity.acoustic}")
        mode, card = interface_mode()
        out["kernel_interface"] = mode
        try:
            b, prov = acquire(identity, a)
        except Retry as e:
            step("acquire", "cannot-run", str(e))
            return finish("cannot-run", EXIT_RETRY, str(e))
        except Refused as e:
            step("acquire", "refused", str(e))
            return finish("refused", EXIT_REFUSED, str(e).splitlines()[0])
        out.update({k: prov.get(k) for k in ("source", "aid", "macos_build", "speaker_id", "speaker_id_from",
                                              "lsm2_fill_from")},
                   bundle_digest=digest(b))
        step("acquire", "pass", prov["source"])
        os.makedirs(a.scratch, mode=0o700, exist_ok=True)
        work = tempfile.mkdtemp(prefix="check-", dir=a.scratch)
        bdir = os.path.join(work, "bundle")
        collect.write_bundle(b, bdir)
        prov_tool, sc_tool = tool("speakerguardd-provision"), tool("speakerguardd-selfcheck")
        if not prov_tool or not sc_tool:
            step("compile", "cannot-run", "speakerguardd v2 is not installed")
            return finish("cannot-run", EXIT_RETRY, "speakerguardd v2 is not installed: only the bundle was checked")
        root = os.path.join(work, "root")
        live_sound_into(root)
        prov_argv = [prov_tool, "run", "--force", "--bundle", bdir, "--root", root]
        if _provision_supports_allow_unlisted(prov_tool):
            prov_argv.append("--allow-unlisted")
        r = run(prov_argv)
        params = os.path.join(root, PARAMS.lstrip("/"))
        if r.returncode != 0 or not os.path.isfile(params):
            step("compile", "refused", r.stderr.strip()[-800:])
            return finish("refused", EXIT_REFUSED, "speakerguardd v2 could not compile this Mac's tuning")
        import hashlib
        with open(params, "rb") as f:
            out["params_sha256"] = hashlib.sha256(f.read()).hexdigest()
        step("compile", "pass", f"blob {out['params_sha256'][:12]}")
        state = os.path.join(root, STATE_V2.lstrip("/"))
        conf = os.path.join(root, V2_CONF.lstrip("/"))
        js = os.path.join(work, "selfcheck.json")
        h = run([sc_tool, "--help"])
        if mode == "dual" and interface_get(card) == IF_V2 \
                and systemctl("is-active", "-q", v2_unit()).returncode == 0:
            # speakerguardd v2 already owns the speakers in this boot: the
            # switch test would need them, and a dry run does not take them.
            step("hardware switch test", "cannot-run", "speakerguardd v2 owns the speakers in this boot")
            return finish("cannot-run", EXIT_RETRY, "speakerguardd v2 owns the speakers in this boot; "
                          "a dry run does not take them (aurora-speaker-upgrade status shows the live setup)")
        if mode == "dual" and "--switch-interface" in h.stdout + h.stderr:
            # No hardware record of this kernel exists before a switch: make
            # one in the private root, the way 'run' does. The silent switch
            # test needs the speakers for a few seconds (the interface is lent
            # to it); nothing is stored outside /run.
            res, detail = check_hardware(sc_tool, card, params, state, conf)
            step("hardware switch test", res, detail)
            if res != "pass":
                code = EXIT_RETRY if res == "cannot-run" else EXIT_REFUSED
                return finish(res, code, detail.splitlines()[0] if detail else "the silent switch test did not pass")
        graph = os.path.join(work, "graph")
        if "--conf" in h.stdout + h.stderr:
            run([sc_tool, "generate", "--state", state, "--pipewire-dir", os.path.join(graph, "pipewire"),
                 "--wireplumber-dir", os.path.join(graph, "wireplumber")])
        if re.search(r"\bverify\b", h.stdout + h.stderr):
            extra = ["--conf", conf, "--graph-dir", graph] if "--conf" in h.stdout + h.stderr else []
            r = run([sc_tool, "verify", "--params", params, "--state", state, "--json", js, *extra])
            code = r.returncode if r.returncode in (0, 1, 2, 3) else EXIT_ERROR
            with contextlib.suppress(OSError, ValueError):
                with open(js) as f:
                    out["selfcheck"] = json.load(f)
            res = {0: "pass", 1: "refused", 2: "cannot-run", 3: "error"}[code]
            step("selfcheck verify", res, r.stderr.strip()[-800:])
            return finish(res, code, "" if code == 0 else "the speaker self-check did not pass")
        # Until SGFIX's verify lands: a passing hardware record of this
        # kernel for exactly this blob (the live one) counts; anything else
        # needs the hardware switch test, which a dry run may not take.
        r = run([sc_tool, "check", "--params", params])
        if r.returncode == 0:
            step("selfcheck", "pass", "a passing self-check record binds this kernel to this exact blob")
            return finish("pass", EXIT_OK)
        step("selfcheck", "cannot-run", "no record for this blob; the silent switch test needs "
             "speakerguardd-selfcheck verify (SGFIX) or the speakers")
        return finish("cannot-run", EXIT_RETRY, "compiled; the hardware self-check could not run in a dry run")
    except collect.CollectError as e:
        step("acquire", "refused", str(e))
        return finish("refused", EXIT_REFUSED, str(e))
    except Exception as e:
        return finish("error", EXIT_ERROR, f"{type(e).__name__}: {e}")


def check_hardware(sc_tool, card, params, state, conf):
    """--check on a dual kernel: the silent switch test into the private
    state, with the speakers lent to it. An older speaker daemon that still
    runs is stopped and stays stopped. The interface goes back to v2's lease
    only when that is where the test found it; from the volume lock the
    kernel returns by itself 30 s after the test's lease closes (this tool
    never writes "Speaker Volume Unlock"). ('pass'|'refused'|'cannot-run',
    detail)."""
    before = interface_get(card)
    older_stop()
    stopped = False
    try:
        session_stop()
        stopped = True
        r = run([sc_tool, "run", "--switch-interface", "--force", "--params", params, "--state", state,
                 "--", *v2_tuning_args(conf)])
    finally:
        if before == IF_V2:
            with contextlib.suppress(Refused):
                interface_set(card, IF_V2)
        if stopped:
            session_start()
    if r.returncode == 0:
        return "pass", "silent switch test passed on this kernel (private record)"
    tail = r.stderr.strip()[-800:]
    if re.search(r"stayed in use|owned by another process|no ALSA card", tail):
        return "cannot-run", tail
    return "refused", tail


def cmd_collect(a):
    identity = collect.Identity(a.adt)
    b, prov = acquire(identity, a)
    collect.write_bundle(b, a.out)
    with open(os.path.join(a.out, "..", os.path.basename(a.out) + ".provenance.json"), "w") as f:
        json.dump(prov, f, indent=2, sort_keys=True)
    say(f"bundle written to {a.out}")
    return EXIT_OK


def switch_failed(a, seat, e):
    """After a failed switch: raises SeatMoved when seat0's session is no
    longer `seat`, the one it started with. What the self-check looked at (the
    session's PipeWire, its user) may have gone away under it. An amplifier
    fault is this Mac's own and stays a refusal."""
    if isinstance(e, AmpFault) or (not isinstance(e, SeatMoved) and seat0_session() == seat):
        clear_seat_pending(getattr(a, "seat_pending", None))
        return
    if getattr(a, "at_boot", False):
        # The next login retries at once, the retry timer shortly after.
        mark_seat_pending(getattr(a, "seat_pending", None))
        mark_retry_pending(a, 5, "seat-moved")
    moved = SeatMoved(f"seat0's session changed during the switch ({str(e).splitlines()[0]})")
    moved.retry_delay = 5
    raise moved from None


def _fmt_delay(delay_s):
    if delay_s < 60:
        return f"in about {delay_s} s"
    mins = delay_s // 60
    return f"in about {mins} minute" if mins == 1 else f"in about {mins} minutes"


def unsteady_notice(a, mode, e):
    delay = next_retry_delay(a, endless=False)
    e.again = delay is not None
    e.retry_delay = delay
    if delay is not None:
        mark_retry_pending(a, delay, "graph-unsteady")
        when = _fmt_delay(delay)
    else:
        clear_retry_pending(a)
        when = "at the next start"
    floor_notice(a, mode, "the audio system was busy during the check, so speaker protection is not switched "
                 "on yet.", f"It is tried again {when}, or now: sudo aurora-speaker-upgrade.")


def _restore_provision_conf(state, key="trial_provision_conf_before"):
    if key in state:
        before = state[key]
    elif "provision_conf_before" in state:
        before = state["provision_conf_before"]
    else:
        return
    if before is None:
        with contextlib.suppress(FileNotFoundError):
            os.unlink(PROVISION_CONF)
    else:
        write_file(PROVISION_CONF, before)


def _clear_trial_state_keys(state):
    for k in ("trial_pending", "trial_was_verified", "trial_provision_conf_before"):
        state.pop(k, None)


def _strip_legacy_upgrade_provision_conf(legacy_bundle_path):
    """If PROVISION_CONF still carries our legacy `# aurora-speaker-upgrade:`
    SGV2_BUNDLE=<legacy_bundle_path> pointer after a newer commit moved the
    active bundle into store.interface, remove only those lines (preserving
    any user settings such as SGV2_SEAT_USER)."""
    text = read_text(PROVISION_CONF)
    if not text or MARK not in text:
        return
    lines = text.splitlines()
    out = []
    removed = False
    for line in lines:
        if line == MARK:
            removed = True
            continue
        if line.strip() == f"SGV2_BUNDLE={legacy_bundle_path}":
            removed = True
            continue
        out.append(line)
    if not removed:
        return
    if any(l.strip() for l in out):
        write_file(PROVISION_CONF, "\n".join(out) + "\n")
    else:
        with contextlib.suppress(FileNotFoundError):
            os.unlink(PROVISION_CONF)


def cleanup_unfinished_trial(store, a, identity, mode=None, card=None, *, had_stale_trial=False):
    """At the start of a run:
    1. Immediately remove any stale `/run/aurora-speaker-upgrade/trial` left by
       a killed upgrade in this boot (before anything else).
    2. If a stale trial was present in this boot (or a legacy `trial_pending`
       marker from an older interrupted release exists), restore the live
       service to its verified state: restart `v2` on the untouched verified
       tuning for an already-verified Mac, or stop `v2` fail-closed on an
       unverified Mac.
    3. On a clean start after a committed switch, reconcile `state.json` (if
       the committing run was killed between atomic `interface` replace and
       `state.json` save) and prune obsolete old bundle directories."""
    trial_path = trial_setting_path(a)
    found_trial = clear_trial(path=trial_path) or bool(had_stale_trial)
    state = store.state()
    legacy_pending = bool(state.get("trial_pending"))
    board = getattr(identity, "board", None)
    unit_id = getattr(identity, "unit", None)
    have = store.read_bundle()
    m = json.loads(have[audio_tuning.MANIFEST]) if have else {}
    switched_hint = bool(state.get("switched") and have and m.get("unit_id") == unit_id)
    had_valid_interface = interface_enabled(
        store.interface, board, unit_id, state_dir=STATE_V2, store=store, switched_hint=switched_hint
    )
    existing_v2 = bool(mode == "v2-only" and board and unit_id and prior_v2_running(
        STATE_V2, board, unit_id, record=False, store_dir=getattr(store, "root", None),
    ))
    committed_bundle = committed_bundle_path(store.interface) if had_valid_interface else None

    staged_fn = getattr(store, "staged", None)
    prune_fn = getattr(store, "prune_old_bundles", None)
    bundles_dir = getattr(store, "bundles_dir", None)
    legacy_bundle = getattr(store, "bundle", None)

    if committed_bundle:
        # Reconcile state.json if a previous run was killed right after the
        # single atomic interface commit and before saving state.json.
        read_at = getattr(store, "read_bundle_at", None)
        cb_have = read_at(committed_bundle) if callable(read_at) else None
        cb_digest = digest(cb_have) if cb_have else os.path.basename(committed_bundle)
        if not state.get("switched") or state.get("bundle") != committed_bundle or legacy_pending:
            staged = staged_fn() if callable(staged_fn) else {}
            if staged.get("bundle") == committed_bundle:
                for k in (*PROVENANCE, "collect_key", "collected"):
                    if k in staged:
                        state[k] = staged[k]
            state["switched"] = True
            state["bundle"] = committed_bundle
            state["digest"] = cb_digest
            _clear_trial_state_keys(state)
            store.save(state)
            if callable(getattr(store, "clear_staged", None)):
                store.clear_staged()
        # Next clean start after a committed switch: remove obsolete old
        # bundle folders and any legacy provision.conf pointer.
        if bundles_dir and os.path.dirname(os.path.realpath(committed_bundle)) == os.path.realpath(bundles_dir):
            if legacy_bundle:
                _strip_legacy_upgrade_provision_conf(legacy_bundle)
            if callable(prune_fn):
                prune_fn([committed_bundle], prune_legacy=True)
        elif callable(prune_fn):
            prune_fn([committed_bundle], prune_legacy=False)
    elif callable(prune_fn):
        keep = [legacy_bundle] if legacy_bundle else []
        staged = staged_fn() if callable(staged_fn) else {}
        if isinstance(staged.get("bundle"), str):
            keep.append(staged["bundle"])
        prune_fn(keep, prune_legacy=False)

    if not found_trial and not legacy_pending:
        af_blocked, af_why = amp_fault_blocked(a, trial_path=trial_path)
        if af_blocked:
            say(f"amp-fault active during cleanup ({af_why}): ensuring v2 stays stopped")
            with prepare_locked(a):
                if mode == "dual":
                    with contextlib.suppress(Refused):
                        session_stop()
                    systemctl("stop", v2_unit())
                    graph_deactivate()
                    session_start()
                elif mode == "v2-only":
                    systemctl("stop", v2_unit())
                    graph_deactivate()
        return state

    af_blocked, af_why = amp_fault_blocked(a, trial_path=trial_path)
    if af_blocked:
        say(f"cleaning up interrupted speaker trial with amp-fault latched ({af_why}): staying silent until next start")
        with prepare_locked(a):
            if legacy_pending:
                _clear_trial_state_keys(state)
                store.save(state)
            if mode == "dual":
                with contextlib.suppress(Refused):
                    session_stop()
                systemctl("stop", v2_unit())
                graph_deactivate()
                session_start()
            elif mode == "v2-only":
                systemctl("stop", v2_unit())
                graph_deactivate()
        return state

    if had_valid_interface or existing_v2 or bool(state.get("trial_was_verified")):
        say("cleaning up interrupted speaker trial on already-verified Mac")
        need_restart = False
        with prepare_locked(a):
            if legacy_pending:
                if "trial_provision_conf_before" in state:
                    _restore_provision_conf(state, "trial_provision_conf_before")
                _clear_trial_state_keys(state)
                store.save(state)
            if mode in ("dual", "v2-only") and starts_at_boot(v2_unit()):
                # Unconditionally restart v2 when a stale trial existed in this
                # boot (or when v2 is inactive) so v2 reloads the untouched
                # verified tuning rather than staying on a crashed trial's blob.
                if found_trial or systemctl("is-active", "-q", v2_unit()).returncode != 0:
                    need_restart = True
        if need_restart:
            systemctl("restart", v2_unit())
        return state

    say("taking back unfinished speaker trial (fail-closed)")
    with prepare_locked(a):
        if legacy_pending:
            _restore_provision_conf(state, "trial_provision_conf_before")
            state["switched"] = False
            _clear_trial_state_keys(state)
            store.save(state)
        if mode == "dual":
            with contextlib.suppress(Refused):
                session_stop()
            systemctl("stop", v2_unit())
            graph_deactivate()
            session_start()
        elif mode == "v2-only":
            systemctl("stop", v2_unit())
            graph_deactivate()
    return state


def _cmd_run(a):
    # Clean up any leftover trial file (or latched amp-fault) BEFORE anything else.
    af_pre, _ = amp_fault_blocked(a)
    had_stale_trial = (not af_pre) and clear_trial(a)
    store = Store(a.store)
    identity = collect.Identity(a.adt)
    if not identity.matches_dt():
        raise Refused("the Linux device tree and the ADT name different units")
    try:
        mode, card = wait_interface_mode(CARD_WAIT_S if getattr(a, "at_boot", False) else 0)
    except Retry as e:
        cleanup_unfinished_trial(store, a, identity, mode="none", had_stale_trial=had_stale_trial)
        if getattr(a, "at_boot", False):
            msg = str(e)
            if "device tree describes no speaker card" in msg or unit.dt_speaker_card() is False:
                floor_notice(
                    a, "none",
                    "this kernel's device tree has no speaker support for this Mac yet.",
                    "Update the kernel and reboot once speaker support is added.",
                    desktop="Built-in speakers are not supported on this Mac in this kernel version yet.",
                    always=True,
                )
            elif "no speaker card yet" in msg:
                floor_notice(
                    a, "none",
                    "no speaker sound card appeared in this boot.",
                    "Details: sudo journalctl -b -u aurora-speaker-upgrade.",
                    desktop="Built-in speakers could not be enabled because this kernel did not expose a speaker sound card.",
                    always=True,
                )
        raise
    state = cleanup_unfinished_trial(store, a, identity, mode=mode, card=card, had_stale_trial=had_stale_trial)
    af_blocked, af_why = amp_fault_blocked(a)
    if af_blocked:
        raise Refused(af_why)
    have = store.read_bundle()
    m = json.loads(have[audio_tuning.MANIFEST]) if have else {}
    board = getattr(identity, "board", None)
    unit_id = getattr(identity, "unit", None)
    switched_here = bool(state.get("switched") and have and m.get("unit_id") == unit_id)
    had_valid_interface = interface_enabled(
        store.interface, board, unit_id, state_dir=STATE_V2, store=store, switched_hint=switched_here
    )
    if switched_here and not getattr(a, "force", False):
        if (mode != "dual" or had_valid_interface) \
                and (getattr(a, "at_boot", False) or v2_owns_speakers(mode, card)):
            say(f"nothing to do: speakerguardd v2 owns the speakers with {m.get('aid')} from macOS "
                f"{m.get('macos_build')} ({state.get('source')})")
            clear_notice(getattr(a, "notice", None), desktop_notice_path(a))
            return EXIT_OK
        if not getattr(a, "at_boot", False):
            # Switched on record, but v2 does not hold the speakers in this
            # boot (for example speakerguardd-v2 was reinstalled or updated
            # since the boot, so its provisioning is gone until it runs
            # again): switch again instead of leaving them at the floor.
            say("switched on record, but speakerguardd v2 does not hold the speakers in this boot: switching again")
    if getattr(a, "at_boot", False) and not switched_here and not boot_allowed(identity.acoustic):
        aid = f"AID{identity.acoustic}"
        say(f"{aid}: nobody has run the speakers on this model with Aurora yet (not in playback_rows or "
            "boot_allow_aids), so the boot unit leaves the speakers muted "
            "('sudo aurora-speaker-upgrade' runs the silent safety check and switches them on)")
        floor_notice(
            a, mode,
            f"nobody has run the speakers on this model ({aid}) with Aurora yet.",
            "To run the silent safety check and turn them on: sudo aurora-speaker-upgrade.",
            desktop=(
                f"Built-in speakers stay muted because nobody has run them on this Mac ({aid}) with Aurora yet; "
                "run a silent safety check and turn them on with: sudo aurora-speaker-upgrade"
            ),
            always=True,
        )
        return EXIT_OK
    ident = card_identity(card)
    if not ident:
        raise Retry(f"cannot read the speaker card's ALSA id (card {card}): nothing changed, try again")
    cancel_retry_timer(a)
    key = collect_key(identity, a)
    # A boot run that already stored the tuning but could not switch (no seat
    # user yet) goes on from the store: the first login needs no network.
    stored = (stored_tuning(identity, a, state, have, key) or staged_tuning(identity, a, store, key)) \
        if getattr(a, "at_boot", False) else None
    # Only the first run of a boot waits for the network. A later one (the
    # retry timer, a login) tries once, so that it does not hold the lock
    # against a run by hand.
    wait = NET_WAIT_S if getattr(a, "at_boot", False) \
        and not os.path.lexists(getattr(a, "seat_pending", None) or SEAT_PENDING) else 0
    note_switching(a)
    if stored:
        mark_preparing(a, "fetch")
    try:
        try:
            b, prov = stored or acquire_waiting(identity, a, wait)
        except NoDecoder:
            clear_retry_pending(a)
            floor_notice(a, mode, "speaker protection needs the lzfse package to read this Mac's speaker tuning, and it "
                         "is not installed.",
                         "Install lzfse; it is tried again at the next start, or now: sudo aurora-speaker-upgrade.",
                         desktop=desktop_reason("lzfse"), always=True)
            raise
        except Unreachable as e:
            # Offline at first boot: stop holding login immediately, show
            # "Speakers are being prepared", and schedule progressive retries.
            clear_preparing(a)
            if getattr(a, "at_boot", False):
                mark_seat_pending(getattr(a, "seat_pending", None))
                delay = next_retry_delay(a, endless=True, kind="network")
                e.retry_delay = delay
                mark_retry_pending(a, delay or RETRY_DELAYS_S[0], "network")
                floor_notice(a, mode,
                             "speaker protection needs the network once to read this Mac's speaker tuning, and it "
                             "was not reachable at boot.",
                             f"It is tried again {_fmt_delay(delay or RETRY_DELAYS_S[0])}, or now: "
                             "sudo aurora-speaker-upgrade.")
            raise
        if stored:
            say(f"tuning {prov.get('aid')} from macOS {prov.get('macos_build')} ({prov.get('source')}), stored earlier")
        same_speaker_card(mode, card, ident)
        store.ensure()
        # Preserve an already-verified Mac's status BEFORE writing anything:
        # persist existing-v2.bind for pre-existing v2-only installs without
        # touching store.interface, store.bundle, provision.conf, or state.json.
        existing_v2 = bool(mode == "v2-only" and board and unit_id and prior_v2_running(
            STATE_V2, board, unit_id, record=True, store_dir=store.root,
        ))
        was_verified = bool(switched_here or had_valid_interface or existing_v2)
        # Stage the new tuning into its own content-addressed directory
        # (<store>/bundles/<digest>). Any existing verified tuning folder,
        # provision.conf, store.interface, and state.json remain completely
        # untouched until the live check passes.
        trial_bundle = store.ensure_bundle(b)
        say(f"staged in {trial_bundle} (root only)")
        collected_ts = state.get("collected") if stored else time.strftime("%Y-%m-%dT%H:%M:%S%z")
        new_digest = digest(b)
        if a.no_switch:
            if not was_verified:
                state.update(prov, digest=new_digest, bundle=trial_bundle, collect_key=key,
                             collected=collected_ts, switched=False)
                store.save(state)
            else:
                store.save_staged({**prov, "digest": new_digest, "bundle": trial_bundle,
                                   "collect_key": key, "collected": collected_ts})
            say("collected; --no-switch: nothing switched")
            return EXIT_OK
        if mode == "legacy-only":
            if not was_verified:
                state.update(prov, digest=new_digest, bundle=trial_bundle, collect_key=key,
                             collected=collected_ts, switched=False)
                store.save(state)
            raise Refused("this kernel has no v2 speaker interface, so no switch is possible: no speaker daemon runs "
                          "and the kernel's own limit holds the speakers (the bundle is stored; run again on a newer kernel)")
        if getattr(a, "at_boot", False):
            # Cache staged bundle metadata outside state.json so a NoSeatUser
            # retry on first login needs no network without touching verified state.
            store.save_staged({**prov, "digest": new_digest, "bundle": trial_bundle,
                               "collect_key": key, "collected": collected_ts})
        trial_path = trial_setting_path(a)
        for attempt in range(2):
            seat = seat0_session()
            note_switching(a)  # the login may have come during the download
            mark_preparing(a, "compile")
            retrying_loop = False
            pending_exc = None
            pending_fail = None
            need_v2_restart = False
            with prepare_locked(a):
                try:
                    # Publish the ephemeral /run trial (bound to this process's
                    # PID, start_time, boot_id, trial_id, board, unit, and
                    # trial_bundle) and arm the -prep watcher BEFORE calling
                    # provision: gate and provision follow trial_bundle ONLY
                    # while this process holds LOCK. Neither provision.conf nor
                    # the old tuning folder is touched.
                    write_trial(a, board, unit_id, bundle_path=trial_bundle)
                    _arm_prep_watcher(a, board, unit_id, trial_path, trial_bundle, mode)
                    if mode == "dual":
                        older_stop()
                    provision(store, a)
                    target_uid = read_v2_uid() if getattr(a, "at_boot", False) else None
                    need_session_uid = (target_uid if target_uid is not None
                                        and session_pipewire_waiting(target_uid) else None)
                    if mode == "dual":
                        # Only skip session_stop when a freshly logged-in user's
                        # speakerguardd-graph.service is waiting on us (their
                        # PipeWire has not started yet), so it starts ONCE with the
                        # finished graph.
                        if need_session_uid is None:
                            session_stop()
                        interface_set(card, IF_V2)
                    with _watching_seat(seat):
                        live_owed = (selfcheck(a, mode) if need_session_uid is None
                                     else selfcheck(a, mode, need_session_uid=need_session_uid))
                except NoSeatUser as e:
                    need_v2_restart = back_to_floor(
                        store, state, mode, card, restart_v2=False,
                        trial_path=trial_path, keep_verified=was_verified,
                    )
                    if getattr(a, "at_boot", False):
                        mark_seat_pending(getattr(a, "seat_pending", None))
                        # Reconcile after publishing seat-pending: a first login or
                        # setup session that landed between provision() and
                        # mark_seat_pending() may have already fired seat.service,
                        # so check active seat0 once and retry immediately.
                        if attempt == 0 and seat0_host():
                            say("seat0 session started while deferring; retrying now")
                            retrying_loop = True
                        else:
                            clear_retry_pending(a)
                    if not retrying_loop:
                        pending_exc = e
                except (Refused, Retry) as e:
                    retrying_seat = (
                        attempt == 0 and getattr(a, "at_boot", False)
                        and not isinstance(e, AmpFault)
                        and (isinstance(e, SeatMoved) or _seat_changed(seat))
                        and bool(seat0_host())
                    )
                    if not retrying_seat:
                        clear_preparing(a)
                    need_v2_restart = back_to_floor(
                        store, state, mode, card, restart_v2=False,
                        trial_path=trial_path,
                        keep_verified=was_verified and not isinstance(e, AmpFault),
                        amp_fault=isinstance(e, AmpFault),
                    )
                    if retrying_seat:
                        say("seat0 changed during the switch; repeating immediately in the new session")
                        retrying_loop = True
                    else:
                        pending_fail = e
                except BaseException:
                    need_v2_restart = back_to_floor(
                        store, state, mode, card, restart_v2=False,
                        trial_path=trial_path, keep_verified=was_verified,
                    )
                    if need_v2_restart:
                        with contextlib.suppress(Exception):
                            systemctl("restart", "--no-block", v2_unit())
                    raise
            if pending_exc is not None:
                if need_v2_restart:
                    systemctl("restart", v2_unit())
                raise pending_exc
            if pending_fail is not None:
                if need_v2_restart:
                    systemctl("restart", v2_unit())
                switch_failed(a, seat, pending_fail)
                if isinstance(pending_fail, GraphUnsteady):
                    unsteady_notice(a, mode, pending_fail)
                raise pending_fail
            if retrying_loop:
                continue
            trial_started_at = int(time.time())
            trial_cursor = _capture_journal_cursor()
            try:
                _mark_trial_started(trial_path, trial_started_at, cursor=trial_cursor)
                systemctl("daemon-reload")
                systemctl("reset-failed", v2_unit())
                r = systemctl("restart", v2_unit())
                # The pilots first: with nothing playing v2 has nothing to grant.
                ok_idle = (wait_v2(False, since_epoch=trial_started_at, cursor=trial_cursor)
                           if wait_v2 is _REAL_WAIT_V2 else wait_v2(False))
                if r.returncode != 0 or not ok_idle:
                    raise Refused(f"speakerguardd v2 did not take the speakers within {GRANT_WAIT_S} s: {NO_SWITCH}")
                live_played = False
                if live_owed:
                    with _watching_seat(seat):
                        live_played = selfcheck_live(a)
                ok_live = (wait_v2(live_played, since_epoch=trial_started_at, cursor=trial_cursor)
                           if wait_v2 is _REAL_WAIT_V2 else wait_v2(live_played))
                if not ok_live:
                    raise Refused(f"speakerguardd v2 did not take the speakers within {GRANT_WAIT_S} s: {NO_SWITCH}")
                break
            except (Refused, Retry) as failed:
                # A fault under the pilots also fails the live check, as a stalled
                # graph for example: sync and read ALL v2 starts after the trial
                # cursor (immune to clock step-back). Journal error, timeout, or
                # empty output fails closed = OFF for this boot.
                e = failed
                j_state, j_why = _check_trial_journal_amp_fault(
                    v2_unit(), trial_started_at, cursor=trial_cursor,
                )
                if j_state == "amp_fault":
                    e = AmpFault(AMP_FAULT)
                elif j_state == "journal_unreadable":
                    say(j_why)
                latch_fault = isinstance(e, AmpFault) or (j_state == "journal_unreadable")
                latch_possible = latch_fault and not isinstance(e, AmpFault)
                retrying_seat = (
                    attempt == 0 and getattr(a, "at_boot", False)
                    and not latch_fault
                    and (isinstance(e, SeatMoved) or _seat_changed(seat))
                    and bool(seat0_host())
                )
                if not retrying_seat:
                    clear_preparing(a)
                with prepare_locked(a):
                    need_v2_restart = back_to_floor(
                        store, state, mode, card, restart_v2=False,
                        trial_path=trial_path,
                        keep_verified=was_verified and not latch_fault,
                        amp_fault=latch_fault,
                        amp_fault_possible=latch_possible,
                    )
                if retrying_seat:
                    say("seat0 changed during the live check; repeating immediately in the new session")
                    retrying_loop = True
                else:
                    if need_v2_restart:
                        systemctl("restart", v2_unit())
                    switch_failed(a, seat, e)
                    if isinstance(e, GraphUnsteady):
                        unsteady_notice(a, mode, e)
                    raise e
            except BaseException:
                # Ctrl-C, a timeout or an I/O error can follow an amp fault too:
                # inspect the trial journal fail-closed before ever restarting
                # verified tuning.
                latch_fault = True
                latch_possible = True
                try:
                    j_state, j_why = _check_trial_journal_amp_fault(
                        v2_unit(), trial_started_at, cursor=trial_cursor,
                    )
                    latch_fault = (j_state != "clean")
                    latch_possible = (j_state != "amp_fault")
                    if j_state == "journal_unreadable":
                        say(j_why)
                except Exception as je:
                    say(f"journal check failed during interrupt rollback ({je}); failing closed for this boot")
                    latch_fault = True
                    latch_possible = True
                with prepare_locked(a):
                    need_v2_restart = back_to_floor(
                        store, state, mode, card, restart_v2=False,
                        trial_path=trial_path,
                        keep_verified=was_verified and not latch_fault,
                        amp_fault=latch_fault,
                        amp_fault_possible=latch_possible,
                    )
                if need_v2_restart:
                    with contextlib.suppress(Exception):
                        systemctl("restart", v2_unit())
                raise
            if retrying_loop:
                continue
        # SINGLE ATOMIC COMMIT: one fsynced os.replace switches BOTH the
        # board+unit-bound v2 interface setting AND the verified tuning bundle
        # path together. Old bundle folders are kept intact until the next
        # clean start.
        try:
            write_interface(store.interface, board, unit_id, bundle_path=trial_bundle)
        except BaseException:
            latch_fault = True
            latch_possible = True
            try:
                j_state, j_why = _check_trial_journal_amp_fault(
                    v2_unit(), trial_started_at, cursor=trial_cursor,
                )
                latch_fault = (j_state != "clean")
                latch_possible = (j_state != "amp_fault")
                if j_state == "journal_unreadable":
                    say(j_why)
            except Exception as je:
                say(f"journal check failed during pre-commit rollback ({je}); failing closed for this boot")
                latch_fault = True
                latch_possible = True
            with prepare_locked(a):
                need_v2_restart = back_to_floor(
                    store, state, mode, card, restart_v2=False,
                    trial_path=trial_path,
                    keep_verified=was_verified and not latch_fault,
                    amp_fault=latch_fault,
                    amp_fault_possible=latch_possible,
                )
            if need_v2_restart:
                with contextlib.suppress(Exception):
                    systemctl("restart", "--no-block", v2_unit())
            raise
        clear_trial(path=trial_path)
        store.clear_staged()
        if "provision_conf_before" not in state:
            state["provision_conf_before"] = read_text(PROVISION_CONF)
        if not stored or "collected" not in state:
            state["collected"] = collected_ts
        state.update(prov, digest=new_digest, bundle=trial_bundle, collect_key=key, switched=True)
        _clear_trial_state_keys(state)
        try:
            store.save(state)
        except OSError as e:
            say(f"warning: post-commit state.json save failed: {e} (keeping committed {store.interface})")
        clear_seat_pending(getattr(a, "seat_pending", None))
        cancel_retry_timer(a)
        clear_retry_pending(a)
        reset_retry_count(a)
        clear_notice(getattr(a, "notice", None), desktop_notice_path(a))
        # If the user logged in while we were finishing the switch on the setup
        # wizard (before interface=v2 existed, so seat.service skipped the
        # event), hand over synchronously before clearing preparing.state.
        if getattr(a, "at_boot", False):
            prov_user = read_v2_user()
            if prov_user:
                now_host = seat0_host()
                if now_host and now_host != prov_user:
                    say(f"seat0 moved from {prov_user} to {now_host} during switch; handing over now")
                    hand_over_if_seat_moved(v2_unit())
        say(f"done: speakerguardd v2 owns the speakers ({prov.get('aid')}, macOS {prov.get('macos_build')}, "
            f"{prov.get('source')})")
        return EXIT_OK
    finally:
        clear_preparing(a)


def own_code():
    """Every Python file of this tool."""
    here = os.path.dirname(os.path.abspath(__file__))
    return sorted(os.path.join(d, f) for d, _, files in os.walk(here) for f in files if f.endswith(".py"))


def judges():
    """speakerguardd v2's programs that a switch depends on: everything in the
    directory of its provisioning (the self-check, the supervisor, and the
    wiring and graph code they import), the tuning compiler and the plugin."""
    provision = tool("speakerguardd-provision")
    paths = []
    if provision:
        here = os.path.dirname(os.path.realpath(provision))
        with contextlib.suppress(OSError):
            paths = sorted(e.path for e in os.scandir(here) if e.is_file())
    return paths + [shutil.which("aurora-speaker-tuning"), *(os.path.join(d, PLUGIN) for d in LV2_DIRS)]


def refusal_key(identity, installer_dirs=collect.INSTALLER_BUNDLES, store_bundle=None):
    """Bind a refusal to the running audio stack, installed tuning manifests, and what judged it."""
    h = hashlib.sha256()
    h.update(f"{identity.unit}\0{os.uname().release}\0".encode())
    # Stage 2 can replace the live speaker DTB without changing uname.
    # Bind only the audio stack, so unrelated per-boot DT data does not
    # invalidate a standing refusal.
    selfcheck_tool = tool("speakerguardd-selfcheck")
    if selfcheck_tool:
        try:
            result = run([selfcheck_tool, "audio-fingerprint"], timeout=10)
        except (OSError, subprocess.TimeoutExpired):
            pass
        else:
            fingerprint = result.stdout.strip()
            if result.returncode == 0 and re.fullmatch(r"[0-9a-f]{16}", fingerprint):
                h.update(f"audio\0{fingerprint}\0".encode())
    paths = [*own_code(), *judges(), *PARITY, GATE, ipsw.CATALOG]
    paths.extend(os.path.join(d, audio_tuning.MANIFEST) for d in (installer_dirs or ()))
    if store_bundle:
        paths.append(os.path.join(store_bundle, audio_tuning.MANIFEST))
    for p in paths:
        try:
            with open(p or "", "rb") as f:
                h.update(hashlib.sha256(f.read()).digest())
        except OSError:
            h.update(b"-")
    return h.hexdigest()


def cmd_run(a):
    """run, plus the boot unit's refusal record: a Mac the self-check (or the
    collection) refused is not tried again at every boot, which would fetch,
    compile and self-check again each time for the same answer (a new
    pin of restore images counts as new data). The record lives in the
    store and is keyed by refusal_key(); `run` by hand
    always tries again."""
    # Clean up any leftover trial file (or latched amp-fault) BEFORE anything else.
    af_pre, af_why = amp_fault_blocked(a)
    had_stale_trial = (not af_pre) and clear_trial(a)
    store = Store(a.store)
    identity = collect.Identity(a.adt)
    record = os.path.join(store.root, "refused.json")
    key = refusal_key(identity, getattr(a, "installer_dirs", collect.INSTALLER_BUNDLES), store.active_bundle_path())
    if (had_stale_trial or af_pre or store.state().get("trial_pending")) and getattr(identity, "matches_dt", lambda: False)():
        cleanup_unfinished_trial(store, a, identity, mode=boot_mode(), had_stale_trial=had_stale_trial)
    if af_pre:
        raise Refused(af_why)
    if getattr(a, "at_boot", False):
        try:
            with open(record) as f:
                old = json.load(f)
        except (OSError, ValueError):
            old = {}
        if old.get("key") == key:
            say(f"refused before for this kernel and this speakerguardd ({old.get('when')}): {old.get('reason')}; "
                "nothing switched (run 'aurora-speaker-upgrade run' to try again)")
            floor_notice(a, boot_mode(), f"speaker protection refused this Mac: {old.get('reason')}",
                         "Nothing is retried until an update; to try again: sudo aurora-speaker-upgrade.",
                         desktop=desktop_reason(old.get("reason")), always=True)
            return EXIT_OK
    try:
        code = _cmd_run(a)
    except (Refused, collect.CollectError) as e:
        clear_seat_pending(getattr(a, "seat_pending", None))
        clear_preparing(a)
        cancel_retry_timer(a)
        clear_retry_pending(a)
        reason = str(e).splitlines()[0]
        with contextlib.suppress(Exception):
            store.ensure()
            fd = os.open(record, os.O_WRONLY | os.O_CREAT | os.O_TRUNC | os.O_NOFOLLOW, 0o600)
            with os.fdopen(fd, "w") as f:
                json.dump({"key": key, "reason": reason,
                           "when": time.strftime("%Y-%m-%dT%H:%M:%S%z")}, f, indent=2, sort_keys=True)
                f.write("\n")
        if getattr(a, "at_boot", False):
            floor_notice(a, boot_mode(), f"speaker protection refused this Mac: {reason}",
                         "Nothing is retried until an update; to try again: sudo aurora-speaker-upgrade.",
                         desktop=desktop_reason(reason), always=True)
        raise
    if code == EXIT_OK:
        clear_seat_pending(getattr(a, "seat_pending", None))
        with contextlib.suppress(FileNotFoundError):
            os.unlink(record)
    return code


ACTIVATING_JOB_TYPES = frozenset({
    "start", "restart", "reload-or-start", "reload-or-restart", "try-restart", "try-reload-or-restart",
})


def v2_activating(unit=None):
    """Whether the v2 supervisor unit is active, activating/reloading, or has
    a pending start/restart job in this boot (e.g. waiting behind
    speakerguardd-selfcheck, speakerguardd-switchtest or
    systemd-user-sessions on a v2-only kernel)."""
    try:
        u = unit or v2_unit()
        r = systemctl("show", "-p", "ActiveState", "-p", "Job", u)
        if r.returncode != 0:
            return False
        props = dict(line.split("=", 1) for line in r.stdout.splitlines() if "=" in line)
        if props.get("ActiveState") in ("active", "activating", "reloading"):
            return True
        if not props.get("Job"):
            return False
        j = systemctl("list-jobs", "--no-legend", u)
        if j.returncode != 0:
            return False
        for line in j.stdout.splitlines():
            parts = line.split()
            if len(parts) >= 3 and parts[1] == u and parts[2] in ACTIVATING_JOB_TYPES:
                return True
    except OSError:
        return False
    return False


def v2_owns_speakers(mode, card, *, include_activating=False):
    """In this boot: the v2 supervisor runs (or, with
    `include_activating=True`, is activating or queued to start) and, on a
    dual kernel, the kernel's interface is v2's (the speakers are not left at
    the floor)."""
    unit = v2_unit()
    if systemctl("is-active", "-q", unit).returncode != 0:
        if not (include_activating and v2_activating(unit)):
            return False
    return mode != "dual" or interface_get(card) == IF_V2


def back_to_floor(store, state, mode, card, *, restart_v2=True, trial_path=None, keep_verified=False,
                  amp_fault=False, amp_fault_possible=False):
    """A trial that did not pass: remove only the ephemeral `/run` trial file
    (persistent `store.interface`, `provision.conf`, `store.bundle`, and
    `state.json` were never touched during the trial). No older speaker daemon
    ever starts and the volume lock is never written.

    When `amp_fault=True` (a hardware amplifier fault during the check), the
    speakers stay stopped and muted until the next start on BOTH dual and
    v2-only kernels, even on a Mac that was already verified before.

    When `keep_verified=True` (an interrupted or failed non-amp-fault re-run
    on a Mac that was already verified working before), restarts `v2` so it
    reloads the untouched verified tuning.

    On a v2-only kernel, restarting v2 synchronously while holding prepare.lock
    deadlocks against speakerguardd-v2-provision.service. Callers inside
    prepare_locked() pass restart_v2=False and restart v2 after releasing the
    lock (returning True when a restart is needed)."""
    if amp_fault:
        # Latch ephemeral /run amp-fault marker FIRST via atomic same-dir
        # rename(trial -> amp-fault) BEFORE stopping v2 or clearing trial.
        # Never swallow a latch error: if even rename fails, leave trial in
        # place (refused as dead trial), stop v2 + deactivate, and re-raise.
        latch_err = None
        try:
            latch_amp_fault(trial_path=trial_path, possible=amp_fault_possible)
        except OSError as e:
            latch_err = e
            say(f"error: failed to latch amp-fault marker ({e}); stopping v2 fail-closed and keeping speakers off")
        if mode == "dual":
            with contextlib.suppress(Refused):
                session_stop()
            systemctl("stop", v2_unit())
            graph_deactivate()
            session_start()
        elif mode == "v2-only":
            systemctl("stop", v2_unit())
            graph_deactivate()
        if latch_err is not None:
            raise latch_err
        return False
    if trial_path is not None:
        clear_trial(path=trial_path)
    if keep_verified:
        if mode in ("dual", "v2-only") and starts_at_boot(v2_unit()):
            if not restart_v2:
                return True
            if _prepare_lock_depth > 0:
                systemctl("restart", "--no-block", v2_unit())
            else:
                systemctl("restart", v2_unit())
        return False
    if mode == "dual":
        # The session first (it would keep starting the speaker PCM once v2
        # releases it), then v2; the session starts again on the
        # distribution's graph. After a session_stop on the way up this
        # stops nothing and starts what ran before.
        with contextlib.suppress(Refused):
            session_stop()
        systemctl("stop", v2_unit())
        graph_deactivate()
        session_start()
        return False
    # A fleet kernel (v2 interface only): speakerguardd v2 as it ran
    # before (with the installer's bundle, where that qualifies), or
    # nothing.
    if not starts_at_boot(v2_unit()):
        return False
    if not restart_v2:
        return True
    if _prepare_lock_depth > 0:
        systemctl("restart", "--no-block", v2_unit())
    else:
        systemctl("restart", v2_unit())
    return False


def cmd_status(a):
    store = Store(a.store)
    st = store.state()
    mode, card = interface_mode()
    b = store.read_bundle()
    m = json.loads(b[audio_tuning.MANIFEST]) if b else {}
    fill_needed = bool(b) and collect.lsm2_fill.needs_fill(b) and m.get("lsm2_param_fill") is None
    board = unit_id = None
    with contextlib.suppress(collect.CollectError):
        ident = collect.Identity(getattr(a, "adt", None))
        board, unit_id = ident.board, ident.unit
    setting = "v2" if interface_enabled(store.interface, board, unit_id, state_dir=STATE_V2, store=store) else None
    print(json.dumps({"lsm2_fill": "needed, not present" if fill_needed
                      else "present" if m.get("lsm2_param_fill") is not None else "not required",
                      "lsm2_fill_next": "run 'sudo aurora-speaker-upgrade run --force' to derive the fill from the pinned restore image"
                      if fill_needed else None,
                      "lsm2_fill_source": st.get("lsm2_fill_from"),
                      "kernel_interface": mode, "switched": bool(st.get("switched")),
                      "setting": setting,
                      "source": st.get("source"), "aid": m.get("aid"), "macos_build": m.get("macos_build"),
                      "speaker_id": m.get("speaker_id"), "bundle_digest": st.get("digest"),
                      "boot_migration": boot_migration(a)}, indent=2))
    return EXIT_OK


def boot_migration(a):
    """status: whether the boot unit switches this speaker automatically
    (playback rows on record, or listed in gate.json's boot_allow_aids) or
    leaves it to a manual run."""
    try:
        acoustic = collect.Identity(getattr(a, "adt", None)).acoustic
    except collect.CollectError:
        return None
    if playback_proof(acoustic):
        return "automatic (playback rows on record)"
    if boot_allowed(acoustic):
        return "automatic (in boot_allow_aids; switches if checks pass)"
    return "by hand only (run 'sudo aurora-speaker-upgrade' for silent check and switch)"


def cmd_interface_apply(a):
    """Puts the kernel on the v2 interface when this Mac was upgraded; a
    no-op on kernels without the switch. The supervisor unit does the same
    itself (ExecStartPre=speakerguardd-gate interface); this command stays
    for scripts that call it."""
    af_blocked, af_why = amp_fault_blocked(a)
    if af_blocked:
        say(f"REFUSED: {af_why}")
        return EXIT_REFUSED
    store = Store(a.store)
    mode, card = interface_mode()
    if mode != "dual":
        return EXIT_OK
    identity = collect.Identity(a.adt)
    if not identity.matches_dt():
        return EXIT_OK
    if interface_enabled(store.interface, identity.board, identity.unit, state_dir=STATE_V2, store=store):
        interface_set(card, IF_V2)
        say("kernel speaker interface: speakerguardd v2")
    return EXIT_OK


# Accepted and ignored: the boot unit drop-ins and scripts that passed it
# for the earlier confirmation step keep working.
ACK_FLAG = "--i-understand-preview"


def cmd_cleanup_trial(a):
    """Fast ExecStopPost hook for aurora-speaker-upgrade.service: if neither
    /run/trial nor /run/amp-fault exists, exits 0 immediately. Otherwise
    delegates to speakerguardd-gate cleanup-trial to stop or restore an
    uncommitted dead trial (or finish amp-fault stop+deactivate) fail-closed."""
    tpath = trial_setting_path(a)
    af_blocked, _ = amp_fault_blocked(a, trial_path=tpath)
    if not os.path.lexists(tpath) and not af_blocked:
        return EXIT_OK
    gate = tool("speakerguardd-gate")
    if not gate:
        return EXIT_OK
    store = Store(a.store)
    mode, _ = interface_mode()
    kiface = "dual" if mode == "dual" else ("v2" if mode == "v2-only" else "")
    r = run([
        gate, "cleanup-trial",
        "--setting", store.interface,
        "--trial-setting", tpath,
        "--upgrade-lock", LOCK,
        "--state", STATE_V2,
        "--v2-unit", v2_unit(),
        "--conf", V2_CONF,
        "--kernel-iface", kiface,
    ], timeout=60)
    return EXIT_OK if r.returncode == 0 else EXIT_ERROR


def main(argv=None):
    ap = argparse.ArgumentParser(prog="aurora-speaker-upgrade", description=__doc__.split("\n\n")[0])
    ap.add_argument("cmd", nargs="?", default="run",
                    choices=["run", "check", "collect", "status", "interface-apply", "cleanup-trial", "revert"])
    # Gone (no older protection to go back to); refused with the reason.
    ap.add_argument("--revert", action="store_true", help=argparse.SUPPRESS)
    ap.add_argument("--check", action="store_true",
                    help="dry run: collect, compile and self-check in /run only; nothing stored or switched")
    ap.add_argument("--json", help="--check: write the result here")
    ap.add_argument("--purge", action="store_true", help=argparse.SUPPRESS)
    ap.add_argument("--ipsw", help="read the pinned restore image from this address (a mirror); "
                    "its build must still be a pinned one")
    ap.add_argument("--no-switch", action="store_true", help="collect and store only")
    ap.add_argument("--at-boot", action="store_true",
                    help="run: skip a Mac refused before for the same kernel and speakerguardd (the boot unit)")
    ap.add_argument("--force", action="store_true", help="recompile even if bound")
    ap.add_argument("--out", help="collect: the directory to write the bundle to (must not exist)")
    ap.add_argument("--store", default=STORE)
    ap.add_argument("--adt", help="the ADT (default: /sys/firmware/apple/adt or the 'adt' MTD partition)")
    ap.add_argument("--installer-dir", action="append", dest="installer_dirs")
    ap.add_argument("--chosen", default=collect.CHOSEN_SPID)
    ap.add_argument("--scratch", default=None)
    ap.add_argument("--seat-pending", default=SEAT_PENDING, help=argparse.SUPPRESS)
    ap.add_argument("-v", "--verbose", action="store_true")
    ap.add_argument(ACK_FLAG, dest="i_understand_preview", action="store_true",
                    help=argparse.SUPPRESS)
    a = ap.parse_args(argv)
    logging.basicConfig(level=logging.INFO if a.verbose else logging.WARNING,
                        format="aurora-speaker-upgrade: %(message)s")
    if a.revert or a.purge or a.cmd == "revert":
        say(f"REFUSED: {REVERT_GONE}")
        return EXIT_REFUSED
    if a.check:
        a.cmd = "check"
    a.installer_dirs = a.installer_dirs or list(collect.INSTALLER_BUNDLES)
    # Staging (about 25 MB) in a root-only directory on /run, never in the store.
    a.scratch = a.scratch or "/run/aurora-speaker-upgrade.scratch"
    if os.geteuid() != 0:
        say("run me as root")
        return EXIT_RETRY
    if a.cmd == "collect" and not a.out:
        ap.error("collect needs --out")
    os.umask(0o077)
    cmds = {"run": cmd_run, "check": cmd_check, "collect": cmd_collect, "status": cmd_status,
            "interface-apply": cmd_interface_apply, "cleanup-trial": cmd_cleanup_trial}
    held_lock = False
    try:
        if a.cmd in ("status", "interface-apply", "cleanup-trial"):
            # Never behind the lock: status only reads, and interface-apply
            # only repeats the gate's switch; neither waits for a run.
            return cmds[a.cmd](a)
        with locked():
            held_lock = True
            _teardown_dead_trial_already_locked(trial_setting_path(a), store_dir=a.store)
            try:
                return cmds[a.cmd](a)
            finally:
                # Only the lock holder owns the scratch directory: a run
                # refused at the lock leaves the running one's files alone.
                if a.cmd in ("run", "collect", "check"):
                    collect.rmtree(a.scratch)
    except Refused as e:
        say(f"REFUSED: {e}")
        return EXIT_REFUSED
    except Retry as e:
        say(f"not now: {e}")
        if a.at_boot:
            delay = getattr(e, "retry_delay", None)
            if delay is not None:
                if schedule_retry(delay):
                    say(f"scheduled retry {_fmt_delay(delay)}")
                    return EXIT_RETRY
                return EXIT_AGAIN
            again = isinstance(e, (Unreachable, SeatMoved)) or getattr(e, "again", False)
            if again:
                return EXIT_AGAIN
            if held_lock:
                clear_retry_pending(a)
            return EXIT_RETRY
        if held_lock:
            # A manual run stopped the boot retry timer while holding the lock;
            # if a boot retry is still pending, re-arm the timer so background
            # retries resume once the network or audio graph is ready.
            pending_delay = retry_pending_delay(a)
            if pending_delay is not None and schedule_retry(pending_delay):
                say(f"re-armed pending retry {_fmt_delay(pending_delay)}")
        return EXIT_RETRY
    except collect.CollectError as e:
        say(f"REFUSED: {e}")
        return EXIT_REFUSED
    except Exception as e:
        say(f"internal error ({type(e).__name__}): {e}; nothing switched")
        return EXIT_ERROR
