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


IDENTITY_KIND = "aurora-lsm2-identity"


def probe_identity(run=subprocess.run):
    """This Mac's {kind, acoustic_id, board, unit_id} from its device tree.
    unit_id is the SHA-256 unit ID (audio_tuning.unit_id), never the serial."""
    props = audio_tuning.probe(run)
    if props is None:
        raise FillError("this Mac's device tree has no audio node with an acoustic-id")
    acoustic = audio_tuning.acoustic_id(props[0])
    if acoustic is None:
        raise FillError("malformed acoustic-id")
    board, unit = audio_tuning.probe_identity(run)
    if not unit:
        raise FillError("this Mac's serial number is unreadable, so a readback cannot name its unit")
    return {"kind": IDENTITY_KIND, "acoustic_id": acoustic, "board": board, "unit_id": unit}


def read_identity(path):
    """An identity written by --identity-out on the Mac whose speakers the
    readback is for. Used inside a macOS virtual machine, which has no
    speakers, no acoustic-id and a serial of its own: the AudioUnit's
    readback depends only on the tuning files and the AudioDSP component
    (both checked on Linux), so the VM reads it for the host Mac's unit."""
    try:
        with open(path, "rb") as f:
            obj = json.loads(f.read(4096))
    except (OSError, ValueError) as e:
        raise FillError(f"identity file unreadable: {e}") from None
    if not isinstance(obj, dict) or obj.get("kind") != IDENTITY_KIND:
        raise FillError("identity file is not an aurora-lsm2-identity")
    acoustic, board, unit = obj.get("acoustic_id"), obj.get("board"), obj.get("unit_id")
    if type(acoustic) is not int or not 0 < acoustic < 100000:
        raise FillError("identity file has a malformed acoustic_id")
    if board is not None and (not isinstance(board, str) or not audio_tuning.BOARD.match(board)):
        raise FillError("identity file has a malformed board")
    if not isinstance(unit, str) or not audio_tuning.UNIT_ID.match(unit):
        raise FillError("identity file has a malformed unit_id")
    return {"kind": IDENTITY_KIND, "acoustic_id": acoustic, "board": board, "unit_id": unit}


def write_private(path, data):
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
    with os.fdopen(fd, "wb") as f:
        f.write(data)


def collect(out, tunings_root=TUNINGS, run=subprocess.run, readback=None, pins=None, identity=None):
    """Write out/manifest.json and out/lsm2-param-fill.bin; returns the
    manifest, or None when this Mac's presets need no readback.
    identity: read_identity()'s result when this macOS is a VM reading for
    its host Mac; None reads this Mac's own device tree."""
    ident = identity or probe_identity(run)
    acoustic, board, unit = ident["acoustic_id"], ident["board"], ident["unit_id"]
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
        write_private(os.path.join(out, name), data)
    return manifest


def main(argv=None):
    import argparse
    import sys
    ap = argparse.ArgumentParser(prog="collect-lsm2-fill", description=__doc__.split("\n\n")[0])
    ap.add_argument("out", help="the directory to write (must not exist), e.g. on the Linux install's EFI partition; "
                    "with --identity-out, the identity file to write")
    ap.add_argument("--identity-out", action="store_true",
                    help="only write this Mac's identity (acoustic ID, board, unit ID; no serial, no Apple data) to OUT, "
                         "for a macOS VM to read for it (macos/fill-vm); works on any macOS")
    ap.add_argument("--identity", metavar="FILE",
                    help="inside a pinned macOS VM: read for the Mac this identity file names instead of this one")
    a = ap.parse_args(argv)
    if sys.platform != "darwin":
        print("collect-lsm2-fill: run this on the Mac's own macOS", file=sys.stderr)
        return 2
    if a.identity_out:
        try:
            ident = probe_identity()
            write_private(a.out, json.dumps(ident, sort_keys=True).encode() + b"\n")
        except (FillError, OSError) as e:
            print(f"collect-lsm2-fill: REFUSED: {e}", file=sys.stderr)
            return 1
        print(f"collect-lsm2-fill: wrote {a.out} (AID{ident['acoustic_id']}, {ident['board']})")
        return 0
    try:
        m = collect(a.out, identity=read_identity(a.identity) if a.identity else None)
    except (FillError, OSError) as e:
        print(f"collect-lsm2-fill: REFUSED: {e}", file=sys.stderr)
        return 1
    if m is None:
        print("collect-lsm2-fill: this Mac's lsm2 presets are complete: no readback is needed")
        return 0
    print(f"collect-lsm2-fill: wrote {a.out} ({m['aid']}, macOS {m['macos_build']}). On Linux: "
          f"sudo aurora-speaker-upgrade run --installer-dir <this directory>")
    return 0
