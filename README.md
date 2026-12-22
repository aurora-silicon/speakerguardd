# speakerguardd

Speaker protection for Apple Silicon Macs that works the way macOS's does: the same protection unit at the same place in the speaker graph, with the amplifier's voltage and current sense as its second input where the Mac has it, driven by that Mac's own tuning and factory calibration.

- **spp3** for the MacBook Air M2/M3, the 15" MacBook Air M4/M5 and all but the newest 14" and 16" MacBook Pro;
- **lsm2** for the MacBook Neo, the 13" MacBook Air M4/M5 and the newest 14" and 16" MacBook Pro;
- **atsp** for Macs without sense, such as the 13" MacBook Pro M1/M2, the MacBook Air M1 and the Mac mini.

The Mac's own tuning names its unit; there is no table of models.

The acceptance bar is 1:1 parity: on identical input, the unit's internal state (power, coil and magnet temperatures, closed-loop correction, every constraint and the final gain) matches macOS's own, quantum by quantum, including the failure cases.

**Status:** in use. speakerguardd 2 is the default speaker protection in Aurora Beta 3 on Arch, Debian, Fedora, NixOS and Ubuntu. The version is still 1.0.0-alpha.2.

- spp3, lsm2 and atsp are all at parity in the shipped policy.
- It drives the speakers only on a Mac that passes the silent self-check with its own tuning. Everywhere else, the kernel's own limit keeps the speakers very quiet.
- Speakers on record as tested at full volume and under sustained load are listed under `playback_rows` in [`gate.json`](packaging/session/gate.json).

## Use it

Install Aurora, or update an existing install. The first start needs the network once, to read the tuning for your Mac from Apple's macOS restore image (about 26 MB). If the speakers stay very quiet after a restart, run it by hand:

```
sudo aurora-speaker-upgrade
sudo aurora-speaker-upgrade status
```

See [aurora-speaker-upgrade](packaging/upgrade/README.md) for what it does and when it refuses.

**Branches:** `main` is speakerguardd 2. Open pull requests against `main`; the old `v2` branch stopped at 1.0.0-alpha.2. The unrelated 0.1.x daemon is frozen on `legacy/v0.1` (security and safety fixes only, last release tagged `v0.1-final`).

## Layout

| Path | What |
|---|---|
| `crates/aurora-speaker-tuning` | Reader and validator for the Mac's tuning bundle that the Aurora installer stores with the vendor firmware |
| `crates/sgv2-core` | The protection framework: one `ProtectionUnit` trait for spp3, lsm2 and atsp; real-time safe |
| `crates/sgv2-lv2` | LV2 host for the core, loaded by the PipeWire filter-chain |
| `crates/sgv2-supervisor` | `speakerguardd`: path integrity and the kernel interlock |
| `crates/sgv2-render` | Offline renderer for the differential rig |
| `crates/sgv2-bench` | Benchmarks |
| `tools/diffrig` | Differential rig against macOS: trace schema, comparator, macOS reference host |
| `packaging` | systemd, SELinux, PipeWire and WirePlumber, the machine gate and self-check (`session`), and `aurora-speaker-upgrade` (`upgrade`) |
| `docs` | [Design](docs/DESIGN.md), [conventions](docs/CONVENTIONS.md), [provenance](docs/PROVENANCE.md), [support for a new Mac](docs/NEW-PLATFORM.md) |

## Build

```
cargo test --workspace
cargo build --release --target aarch64-unknown-linux-musl   # static, for the Macs
```

The LowFlow exact-law path remains the default build, but has not yet passed
its parity gate. A deliberately quieter, separately flagged fallback is available with
`--features sgv2-core/lowflow-conservative`. It retains the saved volume law
and exact lane delay, but fixes enabled LF lanes 6 dB below the saved
attenuation ceiling instead of using the provisional detector/state model.
For the unit's gain bound `g_au >= g_floor`, the fallback therefore guarantees
`g_fallback <= 10^(-6/20) * g_au` sample by sample on enabled LF lanes; disabled
and HF lanes remain exact delays, and muted lanes remain silent.

## Credits

The tuning reader and the installer's collection of the tuning bundle are based on aurora-audio-dsp by saku (MIT). See `crates/aurora-speaker-tuning/LICENSE-aurora-audio-dsp`.

## License

MIT. See [LICENSE](LICENSE).
