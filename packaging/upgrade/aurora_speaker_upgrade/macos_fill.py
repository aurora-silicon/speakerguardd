# SPDX-License-Identifier: MIT
"""The lsm2 parameter readback, taken after the install on this Mac's macOS.

The installer takes this readback only when the macOS it runs on has the
pinned restore image's AudioDSP component. A Mac installed from another
macOS, or whose readback failed, has none, and its short lsm2 presets stay
muted on Linux. This takes it again on the running macOS, from the same
files and the same public AudioUnit calls as the installer's collector
(asahi_firmware.lsm2_fill), and writes a directory that
'aurora-speaker-upgrade run --installer-dir DIR' reads on Linux.

Only the readback and its identity are written; the tuning itself always
comes from the restore image on Linux, and Linux takes the readback only
if it was read from byte-identical files, the same AudioDSP component and
this unit (collect.attach_fill). Nothing is sent anywhere.
"""
import json
import os
import subprocess

from . import ipsw
from .asahi_firmware import audio_tuning, lsm2_fill

TUNINGS = "/System/Library/Audio/Tunings"


class FillError(Exception):
    pass


def capture_files(tunings_root, acoustic):
    """The AID's files and the shared files its speaker modes reference,
    keyed as in the restore image's bundle (AudioTuningFWCollection.load)."""
    folder = os.path.join(tunings_root, f"AID{acoustic}")
    if not os.path.isdir(folder):
        raise FillError(f"this macOS has no tuning folder AID{acoustic}")
    files, _ = audio_tuning.read_folder(folder)
    source, db_path = audio_tuning.DATABASE, os.path.join(tunings_root, audio_tuning.DATABASE)
    if os.path.lexists(os.path.join(folder, audio_tuning.AID_DATABASE)):
        source = audio_tuning.aid_database(acoustic)
        db_path = os.path.join(tunings_root, source)
    entry = None
    if os.path.lexists(db_path):
        data = audio_tuning.read_bounded(db_path, audio_tuning.MAX_DATABASE_BYTES)
        if source != audio_tuning.DATABASE and audio_tuning.only_entry(data, acoustic):
            entry = data
        else:
            entry = audio_tuning.database_entry(data, acoustic)
    out = {f"AID{acoustic}/{p}": d for p, d in files.items()}
    if entry is not None:
        for path in sorted(audio_tuning.speaker_references(entry, acoustic)[1]):
            out[path] = audio_tuning.read_shared(tunings_root, path)
    return out


def pinned_builds(paths=None):
    try:
        return [b for b, _ in ipsw.pin(paths)[1]]
    except ipsw.IpswError:
        return []


def collect(out, tunings_root=TUNINGS, run=subprocess.run, readback=None, pins=None):
    """Write out/manifest.json and out/lsm2-param-fill.bin; returns the
    manifest, or None when this Mac's presets need no readback."""
    props = audio_tuning.probe(run)
    if props is None:
        raise FillError("this Mac's device tree has no audio node with an acoustic-id")
    acoustic = audio_tuning.acoustic_id(props[0])
    if acoustic is None:
        raise FillError("malformed acoustic-id")
    board, unit = audio_tuning.probe_identity(run)
    if not unit:
        raise FillError("this Mac's serial number is unreadable, so a readback cannot name its unit")
    build = audio_tuning.os_build(run)
    pins = pinned_builds() if pins is None else pins
    if build not in pins:
        raise FillError(f"this macOS is build {build}; the readback must be taken on a pinned build "
                        f"({', '.join(pins) or 'none found'}): update macOS, or boot one that is")
    files = capture_files(tunings_root, acoustic)
    aid = f"AID{acoustic}"
    try:
        fill = lsm2_fill.collect(files, aid, build, unit, readback=readback)
    except ValueError as e:
        raise FillError(f"lsm2 readback failed: {e}") from None
    if fill is None:
        return None
    manifest = {"kind": "aurora-lsm2-readback", "aid": aid, "acoustic_id": acoustic, "board": board,
                "unit_id": unit, "macos_build": build,
                "lsm2_param_fill": audio_tuning.fill_record(fill, aid, build, unit)}
    os.makedirs(out, mode=0o700)
    for name, data in ((lsm2_fill.NAME, fill),
                       (audio_tuning.MANIFEST, json.dumps(manifest, indent=2, sort_keys=True).encode() + b"\n")):
        fd = os.open(os.path.join(out, name), os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
        with os.fdopen(fd, "wb") as f:
            f.write(data)
    return manifest


def main(argv=None):
    import argparse
    import sys
    ap = argparse.ArgumentParser(prog="collect-lsm2-fill", description=__doc__.split("\n\n")[0])
    ap.add_argument("out", help="the directory to write (must not exist), e.g. on the Linux install's EFI partition")
    a = ap.parse_args(argv)
    if sys.platform != "darwin":
        print("collect-lsm2-fill: run this on the Mac's own macOS", file=sys.stderr)
        return 2
    try:
        m = collect(a.out)
    except (FillError, OSError) as e:
        print(f"collect-lsm2-fill: REFUSED: {e}", file=sys.stderr)
        return 1
    if m is None:
        print("collect-lsm2-fill: this Mac's lsm2 presets are complete: no readback is needed")
        return 0
    print(f"collect-lsm2-fill: wrote {a.out} ({m['aid']}, macOS {m['macos_build']}). On Linux: "
          f"sudo aurora-speaker-upgrade run --installer-dir <this directory>")
    return 0
