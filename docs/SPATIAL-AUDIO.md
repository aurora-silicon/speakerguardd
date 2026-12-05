# Built-in Speaker Spatial Audio

## Two-layer architecture

Apple Silicon Macs with multi-speaker arrays separate Spatial Audio / surround
rendering from physical speaker voicing and protection into two stages:

```text
multichannel apps (5.1 / 7.1 / 7.1.4)
  ──► spatial renderer (12ch 7.1.4 -> 2ch stereo; per-Mac virtual speaker geometry)
  ──► voicing-pre (2ch stereo -> N physical lanes: XTC, EQ, dynamics, active crossover)
  ──► protect (N lanes + sense -> N protected speaker PCM lanes)
  ──► speaker amplifiers (1 / 2 / 4 / 6 physical drivers)
```

1. **Speaker array voicing, crosstalk cancellation, and protection (already on `main`).**
   The built-in speaker DSP graph always takes a 2-channel stereo program input.
   On multi-speaker Macs, `sgv2_core::voicing::Chain` runs that Mac's compiled
   voicing chain, including its crosstalk cancellation FIR matrix (`aufx/axtc/appl`,
   see `docs/xtc-saved-filter.md` and `docs/xtc-startup.md`), volume-dependent
   equalization, multiband dynamics, and active multi-way crossover across the
   physical transducer array:
   - **1 driver (mono):** desktop Macs (Mac mini, Mac Studio) — no spatial playback.
   - **2 drivers (stereo):** stereo laptops (13" MacBook Air M1, MacBook Neo).
   - **4 drivers (2-way stereo):** 2 woofers + 2 tweeters (13" MacBook Air M2–M5,
     13" MacBook Pro M1/M2).
   - **6 drivers (force-cancelling woofer pairs + tweeters):** 4 woofers + 2 tweeters
     (14"/16" MacBook Pro M1–M5, 15" MacBook Air M2–M5, 24" iMac).

2. **Spatial Audio / multichannel virtualization (`sgv2_core::spatial`).**
   When a Mac's tuning bundle advertises built-in speaker spatial playback (present on
   multi-speaker Macs; absent on mono desktops), PipeWire exposes a 12-channel
   7.1.4 sink (`FL FR FC LFE RL RR SL SR TFL TFR TRL TRR`) feeding `sgv2.voicing.<m>`.
   Applications playing 5.1, 7.1, or 7.1.4 multichannel content (movies, games,
   surround music, decoded Atmos beds) deliver all bed channels into
   `sgv2_core::spatial::Engine`, which renders them to stereo using the Mac's own
   per-channel virtual speaker positions (`azimuth`, `elevation`, `distance`,
   `gain`, `delay`) extracted from the user's tuning bundle at provisioning time.
   The rendered stereo stream then enters `sgv2.voicing.<m>`, where the Mac's own
   crosstalk cancellation (`XTC`), multi-way crossover, and speaker protection
   drive the physical speaker array.

## Clean-room DSP and stereo parity

- **No Apple tuning values or binaries in this repository.** Every Mac's virtual
  speaker geometry is read at provisioning time from the user's own verified
  tuning bundle (sourced from the pinned macOS restore image) and compiled into a
  CRC-checked, board- and unit-bound `SGV2SPT\0` artifact.
- **Bit-exact stereo passthrough.** When channels `FC..TRR` are silent,
  `sgv2_core::spatial::Engine` passes `FL` and `FR` through bit-exact with zero
  coloration and zero added latency, preserving SGV2's stereo voicing parity.
- **Psychoacoustic rendering.** When multichannel surround or height content is
  active, the engine crossfades smoothly into a `no_std`, allocation-free
  analytical binauralizer:
  - Woodworth–Schlosberg spherical-head ITD plus per-channel delay;
  - First-order spherical head-shadow ILD filter (Brown & Duda 1998);
  - Front/back pinna shadowing and elevation spectral cues (Blauert bands);
  - 120 Hz second-order Butterworth low-pass mono sum for LFE (`distance == 0`).
- **Speaker protection invariants unchanged.** The spatial stage sits strictly
  upstream of `sgv2.voicing.<m>`, never touches `alsa_output.platform-sound.RawSpeakers`,
  and never alters protection limits, carrier checks, or `sgv2.wiring`.

## Scope notes (Dolby Atmos bitstreams)

Open-source Linux media stacks (FFmpeg, GStreamer, mpv, VLC, Kodi, PipeWire)
decode AC-3, E-AC-3 (5.1/7.1 core bed), TrueHD (7.1), DTS, Opus, and 7.1.4 PCM
directly into PipeWire multichannel streams. Proprietary Dolby Digital Plus
Joint Object Coding (E-AC-3 JOC) object metadata decoding is an upstream media
decoder concern outside `speakerguardd`; once any decoder or game engine outputs
5.1, 7.1, or 7.1.4 PCM into PipeWire, SGV2 virtualizes all bed and height
channels through the Mac's spatial geometry, XTC, and protected speaker array.
