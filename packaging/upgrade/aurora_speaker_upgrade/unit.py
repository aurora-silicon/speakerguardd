# SPDX-License-Identifier: MIT
# Copyright (c) 2026 The Aurora Silicon Contributors
"""The only values this tool reads from the Mac itself.

Everything per model (the Tunings tree, the DSP database, the AudioDSP
component's lsm2 lattice and BuzzKill matrix) comes from Apple's restore
image (ipsw.py), never from an installed macOS. What is read here differs
from one unit of the same model to the next, so no restore image can carry
it. The allow-list, and why each item is per unit:

- ADT `acoustic-id` (audio node): which tuning this unit's speakers take.
  Units of one board can carry different speaker assemblies.
- ADT `speaker-thiele-small` (audio node): this unit's factory-measured
  speaker parameters (calibration).
- ADT `target-type` and `serial-number` (root): the board name the restore
  image is searched for, and the unit identity a bundle is bound to (only
  the serial number's hash is kept, see audio_tuning.unit_id).
- `/chosen/aurora,speaker-id` (with legacy `asahi,speaker-id` fallback; the
  boot chain reads the speaker strap): which vendor's speakers this unit
  carries, for tunings that select by it.
- The speaker ID recorded in this unit's own installer bundle
  (`installer_speaker_id`), as a fallback when an older boot chain does not
  publish `/chosen/aurora,speaker-id` (or `asahi,speaker-id`). No macOS
  speaker tuning or lsm2 readback is read from the installer bundle.
- Whether the live device tree has a speaker card (dt_speaker_card: an
  enabled apple,macaudio node with a Speaker link). Nothing from it goes
  into the bundle; a boot run uses it to decide whether to wait for the
  card or to say that this kernel's device tree lacks the speaker nodes.

Nothing else is read from the Mac.
"""
import json
import os
import struct

from . import adt_ro
from .asahi_firmware import audio_tuning

CHOSEN_SPID = "/proc/device-tree/chosen/aurora,speaker-id"
DT_SERIAL = "/proc/device-tree/serial-number"
DT = "/proc/device-tree"
INSTALLER_BUNDLES = ("/lib/firmware/vendor/apple/audio-tuning",
                     "/run/aurora-firmware/vendorfw/apple/audio-tuning")
# The HAL's invalid strap value. aura (aura#121) publishes it in
# /chosen/aurora,speaker-id (and legacy asahi,speaker-id) when the strap read
# is invalid, as macOS's IORegistry reports it; the installer keeps it as
# reported in a bundle. It is never a vendor index: it counts as no speaker ID.
INVALID_SPEAKER_ID = 0xFFFF


class UnitError(Exception):
    pass


class Identity:
    """What macOS's IORegistry would say about this unit, from the ADT."""

    def __init__(self, adt_path=None):
        try:
            root = adt_ro.load(adt_path)
        except (OSError, adt_ro.AdtError) as e:
            raise UnitError(f"cannot read the ADT: {e}") from None
        self.target_type = root["props"].get("target-type")
        self.serial = root["props"].get("serial-number")
        audio = [n for _, n in adt_ro.find(root, "audio")
                 if isinstance(n["props"].get("acoustic-id"), bytes)]
        if len(audio) != 1:
            raise UnitError(f"the ADT has {len(audio)} audio nodes with an acoustic-id")
        self.acoustic_raw = audio[0]["props"]["acoustic-id"]
        self.spts = audio[0]["props"].get("speaker-thiele-small")
        self.acoustic = audio_tuning.acoustic_id(self.acoustic_raw)
        if self.acoustic is None:
            raise UnitError("malformed acoustic-id in the ADT")
        self.board = audio_tuning.board_name(self.target_type)
        self.unit = audio_tuning.unit_id(self.serial)

    def matches_dt(self, dt_serial=DT_SERIAL):
        """The Linux device tree names the same unit (aura copies it)."""
        try:
            with open(dt_serial, "rb") as f:
                return audio_tuning.unit_id(f.read()) == self.unit
        except OSError:
            return False


def valid_speaker_id(value):
    return type(value) is int and 0 <= value <= 0xFFFFFFFF and value != INVALID_SPEAKER_ID


def chosen_speaker_id(path=CHOSEN_SPID):
    """The speaker ID the boot chain read from the strap, or None. A missing
    aurora,speaker-id falls back to asahi,speaker-id beside it."""
    paths = [path]
    d, name = os.path.split(path)
    if name == "aurora,speaker-id":
        # LEGACY-ASAHI(2027-02-28): aura before the rename writes only asahi,speaker-id.
        paths.append(os.path.join(d, "asahi,speaker-id"))
    for p in paths:
        try:
            with open(p, "rb") as f:
                data = f.read(16)
            break
        except OSError:
            continue
    else:
        return None
    if len(data) != 4:
        return None
    v = struct.unpack(">I", data)[0]
    return v if valid_speaker_id(v) else None


def _own_manifests(identity, dirs):
    for d in dirs:
        try:
            with open(os.path.join(d, audio_tuning.MANIFEST)) as f:
                m = json.load(f)
        except (OSError, ValueError):
            continue
        if isinstance(m, dict) and identity.unit and m.get("unit_id") == identity.unit:
            yield d, m


def installer_speaker_id(identity, dirs=INSTALLER_BUNDLES):
    """(speaker ID, directory) recorded in this unit's installer bundle, or
    (None, None)."""
    for d, m in _own_manifests(identity, dirs):
        if valid_speaker_id(m.get("speaker_id")):
            return m["speaker_id"], d
    return None, None


def speaker_id(identity, chosen=CHOSEN_SPID, dirs=INSTALLER_BUNDLES):
    """(speaker ID or None, known?, where from)."""
    v = chosen_speaker_id(chosen)
    if v is not None:
        return v, True, "the boot chain (/chosen speaker-id)"
    v, d = installer_speaker_id(identity, dirs)
    if v is not None:
        return v, True, f"this unit's installer bundle ({d})"
    return None, False, "none"


def dt_speaker_card(dt=None):
    """Whether the live device tree describes a speaker card: True for an
    enabled apple,macaudio node at the root with a "Speaker"/"Speakers"
    link (the jack-only card has none), False when the tree is readable
    and has none, None when it cannot be read. Same rule as
    speakerguardd-gate's dt_speaker_node()."""
    dt = dt or DT
    try:
        names = os.listdir(dt)
    except OSError:
        return None
    for d in names:
        node = os.path.join(dt, d)
        try:
            with open(os.path.join(node, "compatible"), "rb") as f:
                if b"apple,macaudio" not in f.read().split(b"\0"):
                    continue
        except OSError:
            continue
        try:
            with open(os.path.join(node, "status"), "rb") as f:
                if f.read().rstrip(b"\0") not in (b"okay", b"ok"):
                    continue
        except FileNotFoundError:
            pass
        except OSError:
            return None
        try:
            links = os.listdir(node)
        except OSError:
            return None
        for c in links:
            try:
                with open(os.path.join(node, c, "link-name"), "rb") as f:
                    if f.read().rstrip(b"\0") in (b"Speaker", b"Speakers"):
                        return True
            except OSError:
                continue
    return False
