# fill-vm: the lsm2 readback from a pinned macOS VM

Some Macs (J713/J813, AID37/AID42) have short lsm2 presets. Their speakers
stay muted on Linux until the upgrader has the lsm2 parameter readback.
Only Apple's AudioDSP AudioUnit of a pinned macOS (27.2 / 27.2.1, see
`../../share/restore-images.json`) can produce that readback. The installer
takes it when it runs on a pinned macOS, and `../collect-lsm2-fill` takes it
later on one. A Mac whose own macOS is another build (a beta, or a newer
or older release) can't load the pinned AudioDSP directly, because dyld
refuses a copied system component. It can run the pinned macOS in a VM
instead.

```
packaging/upgrade/macos/collect-lsm2-fill-vm ~/lsm2-readback
# then, on this Mac's Linux:
sudo aurora-speaker-upgrade run --installer-dir /path/to/lsm2-readback
```

What it does, on the owner's Mac:

1. `collect-lsm2-fill --identity-out` writes this Mac's identity: acoustic
   ID, board and the unit ID (a SHA-256 of the serial, never the serial).
2. It builds `FillVM.swift` with the Command Line Tools and signs it ad hoc
   with the `com.apple.security.virtualization` entitlement.
3. `fill-vm check URL` asks Virtualization.framework whether this macOS can
   host the pinned build. It reads a few MB of Apple's image.
4. `ipsw-vm-subset.py` downloads from Apple only the members that a VM erase
   install uses: about 19.7 GiB of the 23.8 GiB image. It does this with HTTP
   range requests and checks each member against the image's CRC-32.
5. `fill-vm install` creates a sparse 64 GiB disk and restores the image.
   Then it deletes the image.
6. With one admin password, it mounts the VM's Data volume and adds
   `org.aurora-silicon.lsm2-fill.plist`, `guest-collect.sh` and
   `.AppleSetupDone`. The guest then runs the collector at its first boot,
   without Setup Assistant.
7. `fill-vm run` boots the VM headless, with no network and with one shared
   directory. It holds `identity.json`, a pinned standalone Python (the
   guest has none) and the collector. In the guest,
   `collect-lsm2-fill --identity` reads the guest's own
   `/System/Library/Audio/Tunings` with the guest's own AudioDSP, for the
   host's unit. It writes `out/`, and then the guest powers off.
8. It copies `manifest.json` and `lsm2-param-fill.bin` to OUT_DIR (0600) and
   deletes the VM and the downloads (`--keep` keeps them).

If step 6 can't mount the Data volume, or with `--gui`, the VM opens in a
window. Finish Setup Assistant there, then run
`sudo sh "/Volumes/My Shared Files/guest-collect.sh"` in the guest's
Terminal.

The values are checked on Linux as for any readback (`collect.attach_fill`).
The AID, the build, the unit, a configuration digest over byte-identical
tuning files, and the AudioDSP SHA-256 must all match the restore image's.
The readback is a pure function of the tuning files and the AudioDSP code.
The VM has no speakers, so it reads for the host's unit (see the PR for the
check against a native J713 readback).

Disk: the peak is about 40 GiB (image subset + VM). After step 5 it's the VM
alone. Everything lives in `~/aurora-fill-vm` (`--work DIR` elsewhere). The
readback in OUT_DIR is this Mac's private data. Never post it. Post only
its SHA-256 if asked.
