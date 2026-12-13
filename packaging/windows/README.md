# speakerguardd v2 on Windows 11 ARM64

Windows support for `speakerguardd` v2 pairs three native ARM64 components with
[`Glass`'s `AppleMcaAudio.sys` (`ACPI\NTAS0080`) and `AppleAopAudio.sys` (`ACPI\AURA8157`)](https://github.com/aurora-silicon/Glass):

| Component | Artifact | Role |
|---|---|---|
| Tuning reader / compiler | `aurora-speaker-tuning.exe` | Validates the Mac's own verified macOS tuning bundle and compiles `SGV2PRM\0` blobs |
| Audio Processing Object (sAPO) | `sgv2_apo.dll` | COM EFX APO loaded by `audiodg.exe` (`{A9E47C12-5B3E-4F81-9C24-7D6E1B3A4850}`), running `sgv2-core` voicing + protection and updating `engine.shm` lock-free |
| Supervisor / Windows Service | `speakerguardd.exe` | Owns the exclusive speaker interlock (`SGV2_ACQUIRE` on `AppleMcaAudio` or `AppleAopAudio`), provisions kernel parameters, enforces operating-point + amp-fault + mute invariants, renews leases, and persists thermal hand-off state across restarts |

## Safety Contract

Both `AppleMcaAudio.sys` and `AppleAopAudio.sys` boot fail-closed:

1. Hardware amps stay muted (`DVC = 0xC8`, TX pins / output inactive) until a
   verified tuning blob is provisioned and an owning `speakerguardd.exe` holds
   a live lease.
2. Closing `speakerguardd.exe` (clean stop or crash) triggers the WDM
   `IRP_MJ_CLEANUP` / `IRP_MJ_CLOSE` preprocess callback in the audio driver,
   immediately revoking the lease and muting the amps.
3. Unmuting physical speaker output requires **both** the device registry
   opt-in (`SpeakerAudible = 1`) **and** an audible lease (`speakerguardd run`
   without `--muted`). Running with `--muted` keeps hardware output silent while
   validating the entire DSP, APO, and kernel interlock path.
4. Non-ATSP boards (such as J813 LSM2) always require a fresh `sgv2_apo.dll`
   heartbeat when audio streams are active; `speakerguardd` refuses to keep a
   lease active if the APO is absent or stale.

## Cross-Building on macOS / Linux

```bash
rustup target add aarch64-pc-windows-gnullvm
./packaging/windows/build-arm64.sh
```

## Installing on Windows 11 ARM64

1. Copy `aurora-speaker-tuning.exe`, `sgv2_apo.dll`, and `speakerguardd.exe`
   into `C:\Program Files\AuroraSilicon\speakerguardd\` (installing under
   `Program Files` ensures `audiodg.exe`'s restricted AppContainer token has
   read/execute access to `sgv2_apo.dll`).
2. Copy the Mac's verified audio-tuning bundle into
   `C:\Windows\System32\drivers\aurora-firmware\apple\audio-tuning\` (or let
   `speakerguardd` discover it on the EFI System Partition).
3. Register the COM sAPO and attach it to the Apple Internal Speakers endpoint
   (pass `--allow-test-signed` on test-signed development builds so `audiodg.exe`
   accepts the test-signed APO DLL, then restart the audio stack so
   `AudioEndpointBuilder` imports `Device Parameters\FX\0`):
   ```powershell
   & "C:\Program Files\AuroraSilicon\speakerguardd\speakerguardd.exe" register-apo --allow-test-signed
   # On AppleMcaAudio (ACPI\NTAS0080):
   pnputil.exe /restart-device "ACPI\NTAS0080\0"
   Restart-Service AudioEndpointBuilder -Force
   Start-Service Audiosrv
   # On AppleAopAudio (ACPI\AURA8157, e.g. J813), reboot instead of restarting the
   # device because AOP firmware cannot be warm-restarted once booted.
   ```
4. Provision `params.bin` (add `--voicing-pre` to compile the Mac's full voicing
   chain alongside protection) and verify hardware identity & amp readback:
   ```powershell
   & "C:\Program Files\AuroraSilicon\speakerguardd\speakerguardd.exe" provision --voicing-pre
   & "C:\Program Files\AuroraSilicon\speakerguardd\speakerguardd.exe" status --json
   ```
5. Install and start the Windows Service (`AuroraSpeakerGuard`):
   ```powershell
   New-Service -Name AuroraSpeakerGuard `
       -BinaryPathName '"C:\Program Files\AuroraSilicon\speakerguardd\speakerguardd.exe" service --voicing-pre' `
       -DisplayName 'Aurora Silicon SpeakerGuard v2' `
       -StartupType Automatic
   Start-Service AuroraSpeakerGuard
   ```
   Pass `--muted` in `-BinaryPathName` to keep physical speaker output silenced
   while testing.
