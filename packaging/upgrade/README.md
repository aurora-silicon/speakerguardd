# aurora-speaker-upgrade

Puts an existing install's speakers on speakerguardd v2 with the Mac's own
tuning. speakerguardd v2 is the only speaker protection: this tool never
starts, enables or hands the speakers to an older daemon (speakersafetyd,
speakerguardd 0.1), and never writes the kernel's interface back to the
volume lock ("Speaker Volume Unlock"). Where v2 does not run, no speaker
daemon runs and the kernel's own limit holds the speakers.

```sh
sudo aurora-speaker-upgrade            # collect, compile, self-check, switch (idempotent)
sudo aurora-speaker-upgrade status
sudo aurora-speaker-upgrade --check [--json F]   # dry run: collect, compile, self-check in /run; nothing stored or switched
```

On a dual kernel `--check` lends the speakers to the silent switch test
for a few seconds; an older speaker daemon still running there is stopped
and stays stopped.

`--revert` and `--purge` are gone: there is no older protection to go back
to. Both are refused (exit 1) with that reason and change nothing, so an old
script fails loudly instead of silently doing something else. To stop v2 by
hand, stop its unit (`systemctl stop speakerguardd`, `speakerguardd-v2` in
the distributions): the kernel's own limit then holds the speakers. The next
boot starts it again wherever the gate qualifies the board.

## What it does

1. **Tuning bundle.** The bundle is the installer's own. The installer's
   collector (`asahi_firmware.audio_tuning`, vendored unchanged, see
   `aurora_speaker_upgrade/asahi_firmware/__init__.py`) builds it from one
   source only: Apple's restore image (IPSW) of the pinned macOS release.
   The pin, `share/restore-images.json`, names the release (macOS 27.2, the
   speaker safety stack's, for every Mac whatever macOS it runs) and its
   restore images in order; the first one whose BuildManifest carries this
   Mac's board is used, and its build must be a pinned one. `aea_ro` reads
   it by HTTP ranges, about 26 MB of a 19 GB image, and decrypts it with the
   key Apple publishes for it (a port of the installer's AEA range path,
   macos-firmware-extract@71b413af; `tests/` checks it against that
   reference's vectors). The reader (`ipsw`, `aea_ro`, `apfs_ro`,
   `remotezip`) is the installer's `asahi_firmware`, vendored unchanged, so
   the installer's Linux tools and this tool read restore images with one
   implementation. `apfs_ro` reads its System volume: the Tunings
   tree and the AudioDSP component (lsm2 lattice, BuzzKill quadrature
   matrix). `--ipsw URL` reads the same pinned image from a mirror.
   There is no other source: not the installed macOS, not an older bundle,
   not another build. If no pinned image carries the board, or it cannot be
   read, the tool refuses and the speakers stay as they are.

   Only this unit's own values come from the Mac, all in `unit.py`: the ADT
   exported read-only by the kernel at `/sys/firmware/apple/adt` (or as the
   `adt` MTD partition on older kernels: acoustic-id, speaker-thiele-small,
   target-type, the serial number, of which only its hash is kept), and the
   speaker ID from the boot chain
   (`/chosen/aurora,speaker-id`, with legacy `asahi,speaker-id` fallback, or
   this unit's installer bundle on older boot chains). If the tuning selects
   by speaker ID and neither source has it, the tool refuses. Nothing is
   guessed.

   Short lsm2 presets need a parameter fill (`lsm2-param-fill.bin`,
   manifest `lsm2_param_fill`). The upgrader derives it on Linux directly
   from the staged pinned 27.2 restore image (`lsm2_schema.py` +
   `fill_provider.py`), extracting the AudioDSP component's declarative
   parameter forest structurally across every Mach-O slice and overlaying
   the preset's saved records. No macOS runtime or installer readback is
   used. Full presets need none. `--force` re-fetches from the pinned
   restore image and rebuilds the bundle even when a switch is already on
   record.
   A bundle that carries a record speakerguardd v2 does not read yet
   (`UNREAD_RECORDS` in `collect.py`; none today) is stored without that
   record and its file, and the tool says so: the tuning reader refuses any
   manifest key it does not know.
2. **Storage.** Each fetched bundle is staged into its own content-addressed
   directory under `/var/lib/aurora-speaker-upgrade/bundles/<digest>` (0700,
   root), never touching an older verified bundle. It is never packaged or sent
   anywhere. Once committed, `/var/lib/aurora-speaker-upgrade/interface` names
   the active `bundle=` directory directly (any manual `SGV2_BUNDLE` entry in
   `/etc/speakerguardd/provision.conf` is ignored once a Mac has been switched
   by `aurora-speaker-upgrade`).
3. **Compile and self-check.** speakerguardd v2 compiles the bundle. Its
   self-check (`speakerguardd-selfcheck verify`) then proves the result
   silently. Exit 0 lets the switch go ahead, 1 refuses it, 2 means retry
   later, and 3 is treated as a refusal. The live silent pilots need v2
   running, so the whole check runs again right after the switch; if it does
   not pass, the switch is undone.
4. **Switch, only on a pass.** On kernels with the interlock, the tool
   writes "Speaker Protection" to the kernel's "Speaker Protection
   Interface" control. Its setting lives in
   `/var/lib/aurora-speaker-upgrade/interface`, and the v2 supervisor's
   own `ExecStartPre=speakerguardd-gate interface` applies it before every
   start (a refused switch fails the start). On kernels with only the v2 interface
   (fleet kernels), the switch only restarts the v2 supervisor. On kernels
   without the v2 interface, the tool refuses the switch. Any older
   speaker daemon still running on a dual kernel is stopped before the
   switch and never started again.
5. **A switch that does not go through** (a refusal, or v2 not taking the
   speakers within 30 s) removes the setting and provisioning's pointer to
   the bundle and stops v2; the seat user's session comes back on the
   distribution's graph. No speaker daemon takes over: the kernel returns
   to its volume lock by itself 30 s after the last lease closes, at its
   own limit. On a fleet kernel v2 restarts as it ran before (the
   installer's bundle, where that qualifies), or nothing runs.

Exit codes: 0 done (or nothing to do), 1 refused (nothing switched; no older
daemon starts), 2 not now (retry), 3 internal error (nothing switched),
4 (`--at-boot` only) the restore image was not reachable, or seat0's session
changed during the switch; the unit starts again.

The boot service starts as soon as local filesystems and sound are up
(`DefaultDependencies=no`, `After=basic.target local-fs.target sound.target network.target`),
running in parallel with the first-run setup screen without blocking
`multi-user.target` or `aurora-stage2-commit.service`. The service does not
pull in `network-online.target` on every boot. Only a run that needs tuning
waits for the restore image to become reachable.

During a desktop first-boot setup (`gnome-initial-setup`, `plasma-setup`),
provisioning admits the active setup session on `seat0` so the restore image
fetch, compilation, silent self-check, graph generation, interface switch,
and live pilot verification complete during setup; when the new user logs in,
`handover` moves ownership before their PipeWire starts so their audio
session starts once with the finished speaker graph and never restarts. If
the user finishes setup while an online first-boot switch is still running,
`speakerguardd-graph.service` and `speakerguardd-ready.service` share one
3 s wait budget (`Preparing speakers...`) so the desktop opens promptly while
speakers finish switching in the background and become active under
speakerguardd v2 in the same session.

Real-time priority for PipeWire's speaker loop (`sgv2-speakers`), WirePlumber,
and `speakerguardd-session` is granted directly via systemd resource limits
(`user@.service.d/50-speakerguardd-rt.conf` ceiling `LimitRTPRIO=0:20`,
`LimitNICE=20:-11`, and `LimitRTPRIO=20`, `LimitNICE=-11`, `LimitRTTIME=200ms`
on `pipewire.service`, `wireplumber.service`, and `speakerguardd-session.service`),
avoiding dependence on `rtkit-daemon`'s D-Bus burst limit.

Once v2 runs, the whole self-check runs again with silent streams. If only
its audio graph step refuses (a login's load can stall the graph), it runs a
second time after 10 s (or, if a host without `RLIMIT_RTPRIO` hit
`SCHED_OTHER`, after waiting past rtkit's 20 s burst window, probing rtkit,
and restarting the audio session once). If that fails too, or could not play
its streams (the user logged out), nothing is switched, and it is "not now"
and not a refusal: none is recorded, and a boot run leaves a login notice and
arms a same-session retry timer at 30 s, 1, 2, 5, and 10 minutes.

While speakers are pending or retrying in the current session (for example on
an offline first boot before Wi-Fi is joined), a silent PipeWire placeholder
sink (`sgv2.preparing`, `"Speakers are being prepared"`) is shown so desktop
volume keys report `"Speakers are being prepared"` rather than unplugged
`"External Headphones"`; plugged-in headphones still take priority, and the
placeholder disappears automatically once speakerguardd v2 takes over or
retries stop.

At boot (`aurora-speaker-upgrade.service`, `run --at-boot`), a refusal is
recorded in `/var/lib/aurora-speaker-upgrade/refused.json` and not tried
again until the kernel, the live speaker wiring or sound modules, any of
speakerguardd v2's programs (provisioning, self-check, supervisor, tuning
compiler, plugin), the parity attestation or this tool changes; the unit
counts a refusal as an
outcome, not a failure. `run` by hand always tries again.

If provisioning cannot name a seat user yet at boot (for example on a fresh
install before the first-run wizard creates the user, or on a multi-user Mac
before the first login), the boot run leaves the speakers at the kernel's own
limit, records no refusal, writes `/run/aurora-speaker-upgrade/seat-pending`,
and re-checks `seat0` immediately (so a login racing between provisioning and
writing the marker retries at once rather than staying deferred). Otherwise it
exits 2 (not now), and when the first regular user logs in on `seat0`,
`speakerguardd-seat.path` triggers `speakerguardd-seat.service`, which retries
`aurora-speaker-upgrade.service` for that user; a passing switch or a later
refusal clears the marker.

If the pinned restore image still cannot be reached when the boot run's
network budget (below) runs out, as on a fresh install whose Wi-Fi is joined
in the first-run wizard, the run records no refusal and writes the same
`seat-pending` marker and exits 4. The unit then starts again every 60 s
(`RestartForceExitStatus=4`) with one attempt each, so the switch follows
within about a minute of the network coming up. The next regular login on
`seat0` tries at once, and so does the next boot.

A switch that fails while `seat0`'s session changes (the first-run wizard
ends and the new user logs in) says nothing about the Mac: no refusal is
recorded, and the boot run exits 4 as above.

While a retry switches for the user on `seat0`, the marker names them, and
further `seat0` changes (the wizard's session ends a few seconds after the
login) do not restart it.

An audio graph that is not steady also says nothing lasting about the Mac.
For example, several quick restarts of the audio session use up rtkit's
budget, and PipeWire then gets no real-time priority. The boot run exits 4
then too, at most three times in one boot; after that the next boot tries
again.

A boot run that stored the tuning but did not switch (no seat user yet) does
not fetch it again: the next one uses the stored bundle, without network, as
long as it is intact and nothing it was made from changed (this unit's own
values, this tool's code, the restore image pin). `run` by hand always
fetches.

When a boot run leaves the speakers at the kernel's floor on a kernel that
serves both interfaces (where nothing but this switch puts them on v2), it
says why and what to do in `/run/motd.d/50-aurora-speakers.motd`, which
`pam_motd` shows at a terminal or SSH login: no playback row on record for
this speaker (switch by hand), a refusal (its reason), or no network yet.
A switch removes the notice; `/run` drops it at every reboot.

A boot run waits up to 120 s for the speaker card, because the card's
driver can bind after `sound.target` (on a J413 the card registered a
second after the run). It waits only while the live device tree describes
a speaker card. If the tree has none (no enabled `apple,macaudio` node
with a Speaker link), the run stops at once with "not now" and says that
this kernel's device tree lacks the speaker amp nodes. The speakers stay
at the kernel's own limit, and the next boot on a kernel and boot update
that carries the nodes tries again. A boot run also keeps starting new
attempts at the pinned restore image every 5 s for 180 s (the first run of a
boot only; a retry-start
budget; an attempt started in it runs under the reader's own HTTP
timeouts): on a J413 `network-online.target` was reached before DNS
answered. Only "cannot be read now" is tried again; any answer from the
image is final. After the fetch the run checks that the kernel still
serves the same speaker card (number, ALSA id, interface) before it
changes provisioning or the protection switch; a reprobed or renumbered
card is "not now", with nothing changed. A run by hand
does not wait for either.

The boot unit switches every Mac whose speaker identity (`AID<n>`) has
protected playback evidence in `playback_rows` or is listed in
`boot_allow_aids` (types on which Aurora has already run the speakers on a real
Mac) in speakerguardd v2's gate data (`packaging/session/gate.json`, installed
as `/usr/share/speakerguardd/gate.json`), provided compile, parity, provenance,
policy and self-check pass. Protection types listed in `units_need_playback_rows`
(LSID's static release, e.g. `AID50`) remain strictly gated on `playback_rows`
inside `speakerguardd-provision` and `speakerguardd-gate` for both boot and
manual runs. For models not yet in `playback_rows` or `boot_allow_aids`, the
boot unit leaves the speakers safely muted without collecting or recording a
refusal, and writes a plain one-sentence notice to `/run/aurora-speaker-notice`
naming `sudo aurora-speaker-upgrade`, which runs the silent safety check and
switches the speakers on if all checks pass. When a model genuinely cannot be
enabled (for example an LSID speaker without playback rows, a parity/self-check
refusal, or a kernel without speaker support), the speakers stay safely muted
with a plain one-sentence reason in `/run/aurora-speaker-notice`. `status`
reports `boot_migration`. A new playback row makes the boot unit try a refused
Mac again.

Requirements: python3, python3-cryptography, liblzfse, alsa-utils,
systemd, network access to Apple's CDN and key service, and speakerguardd
v2 (the same release) for the switch. Without liblzfse nothing is
downloaded and no refusal is recorded; the next boot with it goes on.
