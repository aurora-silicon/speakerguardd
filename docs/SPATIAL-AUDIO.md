# Built-in Speaker Spatial Audio

## Two-layer architecture

Apple Silicon Macs with multi-speaker arrays separate Spatial Audio / surround
rendering from physical speaker voicing and protection into two stages:

```text
multichannel apps (5.1 / 7.1; 7.1.4 downmixed to 7.1 bed by PipeWire)
  ──► spatial renderer (8ch 7.1 -> 2ch stereo; per-Mac virtual speaker geometry)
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
   multi-speaker Macs; absent on mono desktops), the Mac's one speaker sink,
   `sgv2.voicing.<m>` ("<Mac> Speakers"), takes an 8-channel 7.1 program
   (`FL FR FC LFE RL RR SL SR`) with the spatial renderer (`sgv2#spatial-8ch`) in
   front of the voicing (see "One speaker sink" below).
   Keeping the default consumer speaker sink at 8 channels (`7.1`) ensures
   PulseAudio/Wine/Proton clients that negotiate via `PA_STREAM_FIX_CHANNELS`
   receive a standard `<= 8` channel layout (`KSAUDIO_SPEAKER_7POINT1_SURROUND`,
   fixing `speakerguardd#379`). PipeWire cleanly downmixes explicit 7.1.4
   (12-channel) client streams into the 7.1 bed, and the 12-channel LV2 plugin
   (`sgv2#spatial-12ch`) remains registered in `sgv2.lv2` for custom 7.1.4 graphs
   using the same bound `SGV2SPT\0` artifact.
   Applications playing 5.1, 7.1, or 7.1.4 multichannel content (movies, games,
   surround music, decoded Atmos beds) deliver all bed channels into
   `sgv2_core::spatial::Engine`, which renders them to stereo using the Mac's own
   per-channel virtual speaker positions (`azimuth`, `elevation`, `distance`,
   `gain`, `delay`) extracted from the user's tuning bundle at provisioning time.
   The rendered stereo stream then enters `sgv2.voicing.<m>`, where the Mac's own
   crosstalk cancellation (`XTC`), multi-way crossover, and speaker protection
   drive the physical speaker array.

## One speaker sink

macOS lists one speaker device and renders spatial audio behind it; so does
SGV2 (speakerguardd#355). There is no second "(Spatial Audio)" sink:

- The speaker graph (`sgv2-<m>.conf`, `packaging/session/gen.py`) holds two
  variants of the voicing filter-chain, both named `sgv2.voicing.<m>` with the
  description "<Mac> Speakers", `media.class = Audio/Sink` and
  `priority.session = 1000`. The stereo variant is the voicing as before; the
  spatial variant runs `spatial-8ch` in front of the same voicing in the same
  filter graph, so the volume control (`voicing:volume`, which drives the
  voicing's volume-dependent stages), the trims, the output stream to
  `alsa_output.platform-sound.RawSpeakers` and everything after it are
  byte-identical.
- PipeWire loads exactly one of them: each carries a load condition on the
  context property `sgv2.spatial.<m>`, which only the spatial fragment
  (`sgv2-spatial-<m>.conf`) sets. Provisioning writes that fragment only when
  it compiles a valid bound spatial blob, and links it for the session only
  while that blob is whole (`spatial_ready`). Without it (mono Macs, a bundle
  without spatial playback, a refused or missing blob) the stereo sink loads,
  as before.
- WirePlumber's default stays the speaker sink: its name is unchanged, so a
  remembered default on `sgv2.voicing.<m>` stays valid. A default remembered
  on the old separate sink (`sgv2.spatial.<m>`) is moved to
  `sgv2.voicing.<m>` in WirePlumber's state file by
  `speakerguardd-provision graph-user`, which runs before WirePlumber.
- Stereo clients stay stereo into the 8-channel sink with PipeWire's
  default client configuration (no upmix), so FC..SR are silent and the
  renderer passes FL and FR through bit-exact. The remix happens in the
  client stream's own converter, so a user who turns upmixing on for
  clients (`channelmix.upmix-method = simple` or `psd`, `channelmix.lfe-cutoff`,
  `channelmix.fc-cutoff` in `client.conf.d` or `pipewire-pulse.conf.d`)
  fills FC, LFE and the surrounds from stereo, and the renderer then
  renders that upmix spatially: different from the stereo voicing, as with
  any surround source. `channelmix.upmix = false` on the sink cannot
  prevent it (the sink's converter never sees the stereo program; measured
  on PipeWire 1.6.7).
- The voicing has one volume (`voicing:volume`), the sink one per channel.
  PipeWire's filter-chain sets volume control `i % n` from channel `i`, in
  order, so the graph gives it two: `volume_l` and `volume_r` of the
  `#balance` stage ahead of the voicing. The louder side is the voicing's
  volume and the other side's program is turned down by the difference, so a
  desktop's balance works. On the 8-channel spatial sink the last pair (SL,
  SR) wins and the balance applies to the renderer's two outputs; a fade
  between front and rear does nothing.
- When the spatial blob goes bad during a session (removed by a later
  provisioning run, or present but rejected by the renderer), the speaker
  sink is silent until PipeWire restarts with the stereo variant (the next
  login). The renderer is fail-closed silent; a check of its health port
  that falls back at once is not there yet.
- The session helper's stored volume (`voicing-<m>.json`) carries over
  between the stereo, 8-channel, and legacy 12-channel variants: mute kept,
  every channel at the stored record's highest.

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
  upstream of the voicing (in front of it, in the same filter graph), never touches `alsa_output.platform-sound.RawSpeakers`,
  and never alters protection limits, carrier checks, or `sgv2.wiring`.

## Scope notes (Dolby Atmos bitstreams)

Open-source Linux media stacks (FFmpeg, GStreamer, mpv, VLC, Kodi, PipeWire)
decode AC-3, E-AC-3 (5.1/7.1 core bed), TrueHD (7.1), DTS, Opus, and 7.1.4 PCM
directly into PipeWire multichannel streams. Proprietary Dolby Digital Plus
Joint Object Coding (E-AC-3 JOC) object metadata decoding is an upstream media
decoder concern outside `speakerguardd`; once any decoder or game engine outputs
5.1, 7.1, or 7.1.4 PCM into PipeWire, SGV2 virtualizes all bed and height
channels through the Mac's spatial geometry, XTC, and protected speaker array.
