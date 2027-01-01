//! The pre-stage: the Mac's own per-speaker filtering ahead of the unit.
//!
//! On macOS the speaker graph shapes every speaker channel before the
//! protection unit sees it: a high-pass on the program, and per speaker the
//! crossover (the tweeters' high-pass, the woofers' low-pass), shelves,
//! gains and cuts. spp3 itself limits temperature only; how hard a cone is
//! driven at low frequency is set by that filtering. The pre-stage carries
//! it on Linux: per unit channel, a cascade of second-order sections and a
//! gain, compiled from the Mac's tuning (`aurora-speaker-tuning`'s
//! `prestage`) and run in the plugin right before the unit.
//!
//! The compiled response never exceeds unity at any frequency, so the
//! pre-stage only ever takes drive away. The plugin checks that again when
//! it loads the blob and refuses a section that is unstable or a response
//! that gains.
//!
//! Section layout, little-endian, after the unit payload of a version 2
//! blob ([`crate::blob`]):
//!
//! ```text
//! 0   magic "SGV2PRE\0"    16  body_len
//! 8   channels             20  body_crc (CRC-32 of the body)
//! 12  flags
//! 24  body: per channel, sections u32, 0 u32, gain f64,
//!     then per section b0 b1 b2 a1 a2 (f64)
//! ```
//!
//! Each section is `H(z) = (b0 + b1 z^-1 + b2 z^-2) / (1 + a1 z^-1 + a2 z^-2)`.
//!
//! With [`FLAG_DYNAMICS`], a dynamics block follows the channels: the
//! graph's multiband compressor ahead of the unit, as the tuning sets it
//! ([`Dynamics`]), run on every channel after its filters. Layout, f64:
//! crossovers (3), input gain dB, output gain dB, release s, then per band
//! (4) threshold dB, ratio, range dB, makeup dB, mode (0 compress, 1 pass,
//! 2 mute).
//!
//! With [`FLAG_BOXES`], the graph's compressor boxes follow instead (they
//! replace the dynamics block), each run at its own place in the lane:
//! `boxes` u32, 0 u32, then per box, per channel: `split` u32 (how many of
//! the channel's sections run before this box), 0 u32, `gain` f64 (the
//! channel's gain applied right before this box), then the box's
//! [`crate::voicing::mstk::Params`] words (f64). Splits never decrease from
//! box to box. The channel's own `gain` is applied after its last section.
//! [`PreStage::process_block`] runs sections, gains and boxes in that order;
//! a box links its detection across every channel, which is the graph's
//! own linking because channels that share a box channel carry identical
//! filtering up to it (the compiler checks that).
//!
//! With [`FLAG_DYNAMIC_FILTERS`], ordered ToneMeister dynamic slots follow:
//! count and padding, then per slot its compressor-box position, output and
//! sidechain masks, type, per-channel section splits, smoothing switch, and
//! seven f64 saved-law values (range, frequency, quality, ratio, threshold,
//! attack and release). [`PreStage::process_block`] runs each slot at that
//! recorded position. Its gain computer is the unit's 44-point linear-gain
//! B-spline. With time smoothing disabled, a quadrature-envelope controller
//! samples two all-pass branches at a fixed cadence, holds the control value,
//! and low-pass reconstructs it. The audio carrier remains causal and has no
//! added latency.
//!
//! The compressor: a four-band Linkwitz-Riley tree (fourth order, with the
//! second-order allpass compensation that keeps every band in phase, so the
//! bands sum to an allpass); per band, the louder channel's power, held
//! with an instant attack and the tuning's release; the tuning's
//! downward curve (threshold, ratio, range, makeup) on that level; output
//! `out_gain` times the sum of the band gains times the bands of `in_gain`
//! times the input: the unit's own gain staging, makeup and output gain
//! included, as macOS applies it. Its detector is stricter than macOS's
//! (instant attack, the band's peak power, a hard knee at or below macOS's
//! soft one at high level): it never reduces less at full scale.

use crate::blob::{crc32, BlobError};
use crate::MAX_CHANNELS;

pub const MAGIC: [u8; 8] = *b"SGV2PRE\0";
pub const HEAD_LEN: usize = 24;
/// Most sections one channel may carry. The shipped tunings use under 30.
pub const MAX_SECTIONS: usize = 64;
/// The complete voicing runs in a separate upstream plugin. The unit
/// pre-stage is identity and the blob must also carry its bound artifact.
pub const FLAG_EXTERNAL_VOICING: u32 = 1 << 4;
/// `flags` bit: the sections were compiled from the Mac's own speaker graph
/// (its high-pass and crossover included). The supervisor tells the kernel
/// so, and only then does the kernel open the tweeters' amp high-pass.
pub const FLAG_FROM_TUNING: u32 = 1 << 0;
/// `flags` bit: a [`Dynamics`] block follows the channels.
pub const FLAG_DYNAMICS: u32 = 1 << 1;
/// `flags` bit: compressor boxes at their graph places follow the channels
/// (see the module documentation); they replace [`FLAG_DYNAMICS`].
pub const FLAG_BOXES: u32 = 1 << 2;
/// `flags` bit: compressor boxes use the source-OS-aware mstk word layout.
/// Without it, [`FLAG_BOXES`] carries the legacy 25G83-only layout.
pub const FLAG_BOXES_SOURCE_OS: u32 = 1 << 5;
/// `flags` bit: level-dependent ToneMeister filters follow the compressor
/// boxes in the blob and run at their recorded places in the lanes.
pub const FLAG_DYNAMIC_FILTERS: u32 = 1 << 3;
/// Most compressor boxes a shipped lane passes ahead of the unit.
pub const MAX_BOXES: usize = 2;
/// Most level-dependent ToneMeister slots carried by a lane.
pub const MAX_DYNAMIC_FILTERS: usize = 32;
/// Bands of the multiband dynamics.
pub const BANDS: usize = 4;

use crate::voicing::mstk;
use crate::voicing::tone::RealRoot;

/// The level-dependent ToneMeister shapes carried by the pre-stage.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum DynamicKind {
    Notch = 15,
    LowShelf = 17,
    HighShelf = 18,
}

/// One level-dependent filter's saved law.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DynamicFilter {
    pub kind: DynamicKind,
    pub range_db: f64,
    pub frequency_hz: f64,
    pub quality: f64,
    pub ratio: f64,
    pub threshold_db: f64,
    pub attack_ms: f64,
    pub release_ms: f64,
    pub smooth: bool,
}

impl Default for DynamicFilter {
    fn default() -> Self {
        DynamicFilter {
            kind: DynamicKind::Notch,
            range_db: 0.0,
            frequency_hz: 1_000.0,
            quality: 1.0,
            ratio: 1.0,
            threshold_db: 0.0,
            attack_ms: 0.0,
            release_ms: 0.0,
            smooth: false,
        }
    }
}

impl DynamicFilter {
    pub(crate) fn valid(&self, fs: f64) -> bool {
        let finite = |v: f64, lo: f64, hi: f64| v.is_finite() && v >= lo && v <= hi;
        let range_valid = match self.kind {
            DynamicKind::LowShelf => finite(self.range_db, -30.0, 30.0),
            DynamicKind::Notch | DynamicKind::HighShelf => finite(self.range_db, -30.0, 0.0),
        };
        range_valid
            && finite(self.frequency_hz, 1.0, 0.49 * fs)
            && finite(self.quality, 0.01, 100.0)
            && finite(self.ratio, 0.1, 10.0)
            && finite(self.threshold_db, -180.0, 0.0)
            && finite(self.attack_ms, 0.0, 1_000.0)
            && finite(self.release_ms, 0.0, 5_000.0)
    }
}

/// One dynamic slot at its graph place. `before_box` is how many compressor
/// boxes precede it; `split[c]` is how many static sections of channel `c`
/// precede it. The masks address pre-stage channels.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DynamicAt {
    pub before_box: usize,
    pub split: [usize; MAX_CHANNELS],
    pub active_mask: u32,
    pub sidechain_mask: u32,
    pub params: DynamicFilter,
}

impl Default for DynamicAt {
    fn default() -> Self {
        DynamicAt {
            before_box: 0,
            split: [0; MAX_CHANNELS],
            active_mask: 0,
            sidechain_mask: 0,
            params: DynamicFilter::default(),
        }
    }
}

/// One compressor box of the graph, at its place in every lane.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoxAt {
    /// Per channel: how many of its sections run before the box.
    pub split: [usize; MAX_CHANNELS],
    /// Per channel: the gain applied right before the box.
    pub gain: [f64; MAX_CHANNELS],
    pub params: mstk::Params,
}

impl Default for BoxAt {
    fn default() -> Self {
        BoxAt { split: [0; MAX_CHANNELS], gain: [1.0; MAX_CHANNELS], params: mstk::Params::default() }
    }
}
const DYN_WORDS: usize = 6 + 5 * BANDS;

/// How one band of the dynamics treats its signal.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u32)]
pub enum BandMode {
    #[default]
    Compress = 0,
    /// Unity gain, no compression.
    Pass = 1,
    Mute = 2,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Band {
    pub threshold_db: f64,
    pub ratio: f64,
    /// The deepest reduction, dB (0 or below).
    pub range_db: f64,
    pub makeup_db: f64,
    pub mode: BandMode,
}

/// The graph's multiband compressor ahead of the unit, as the tuning sets it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Dynamics {
    pub crossover_hz: [f64; BANDS - 1],
    pub input_gain_db: f64,
    pub output_gain_db: f64,
    pub release_s: f64,
    pub band: [Band; BANDS],
}

impl Dynamics {
    pub(crate) fn valid(&self, fs: f64) -> bool {
        let x = self.crossover_hz;
        let finite = |v: f64, lo: f64, hi: f64| v.is_finite() && v >= lo && v <= hi;
        x[0] > 0.0
            && x[0] < x[1]
            && x[1] < x[2]
            && x[2] < 0.49 * fs
            && finite(self.input_gain_db, -40.0, 40.0)
            && finite(self.output_gain_db, -40.0, 40.0)
            && finite(self.release_s, 1e-4, 10.0)
            && self.band.iter().all(|b| {
                finite(b.threshold_db, -120.0, 0.0)
                    && finite(b.ratio, 1.0, 100.0)
                    && finite(b.range_db, -60.0, 0.0)
                    && finite(b.makeup_db, -40.0, 40.0)
            })
    }

    #[cfg(any(test, feature = "std"))]
    fn words(&self) -> [f64; DYN_WORDS] {
        let mut w = [0.0; DYN_WORDS];
        w[..3].copy_from_slice(&self.crossover_hz);
        w[3] = self.input_gain_db;
        w[4] = self.output_gain_db;
        w[5] = self.release_s;
        for (i, b) in self.band.iter().enumerate() {
            let o = 6 + 5 * i;
            w[o..o + 5].copy_from_slice(&[b.threshold_db, b.ratio, b.range_db, b.makeup_db, b.mode as u32 as f64]);
        }
        w
    }

    fn from_words(w: &[f64; DYN_WORDS]) -> Option<Dynamics> {
        let mut d = Dynamics {
            crossover_hz: [w[0], w[1], w[2]],
            input_gain_db: w[3],
            output_gain_db: w[4],
            release_s: w[5],
            ..Default::default()
        };
        for (i, b) in d.band.iter_mut().enumerate() {
            let o = 6 + 5 * i;
            let m = w[o + 4];
            let mode = if m == 0.0 {
                BandMode::Compress
            } else if m == 1.0 {
                BandMode::Pass
            } else if m == 2.0 {
                BandMode::Mute
            } else {
                return None;
            };
            *b = Band { threshold_db: w[o], ratio: w[o + 1], range_db: w[o + 2], makeup_db: w[o + 3], mode };
        }
        Some(d)
    }
}
/// Largest response the plugin accepts on its check grid (rounding only).
pub const UNITY_TOLERANCE: f64 = 1.0 + 1e-9;
/// What the filters see at most: +120 dBFS. The installed units do not
/// limit their input (an AID13 ToneMeister/MeisterStueck fed +30 dBFS
/// noise runs linear), so the bound sits where no program, however hot,
/// reaches it; it only keeps the state finite on garbage input.
pub const INPUT_BOUND: f32 = 1.0e6;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Section {
    pub b0: f64,
    pub b1: f64,
    pub b2: f64,
    pub a1: f64,
    pub a2: f64,
}

impl Section {
    pub const IDENTITY: Section = Section { b0: 1.0, b1: 0.0, b2: 0.0, a1: 0.0, a2: 0.0 };

    /// The section followed by a flat gain `k` (its numerator scaled).
    pub fn scaled(self, k: f64) -> Section {
        Section { b0: self.b0 * k, b1: self.b1 * k, b2: self.b2 * k, ..self }
    }

    fn finite(&self) -> bool {
        [self.b0, self.b1, self.b2, self.a1, self.a2].iter().all(|v| v.is_finite())
    }

    /// Both poles strictly inside the unit circle (the stability triangle).
    pub fn stable(&self) -> bool {
        self.finite() && self.a2.abs() < 1.0 && self.a1.abs() < 1.0 + self.a2
    }

    /// `|H|` at `f` Hz for sample rate `fs`.
    pub fn magnitude(&self, f: f64, fs: f64) -> f64 {
        let w = 2.0 * core::f64::consts::PI * f / fs;
        let (c1, s1) = (libm::cos(w), -libm::sin(w));
        let (c2, s2) = (libm::cos(2.0 * w), -libm::sin(2.0 * w));
        let nr = self.b0 + self.b1 * c1 + self.b2 * c2;
        let ni = self.b1 * s1 + self.b2 * s2;
        let dr = 1.0 + self.a1 * c1 + self.a2 * c2;
        let di = self.a1 * s1 + self.a2 * s2;
        libm::sqrt((nr * nr + ni * ni) / (dr * dr + di * di))
    }
}

/// One channel's filters, as the compiler hands them over.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Channel {
    pub sections: [Section; MAX_SECTIONS],
    pub count: usize,
    pub gain: f64,
}

impl Channel {
    pub const IDENTITY: Channel = Channel { sections: [Section::IDENTITY; MAX_SECTIONS], count: 0, gain: 1.0 };

    pub fn sections(&self) -> &[Section] {
        &self.sections[..self.count]
    }

    /// `|H|` of the whole channel at `f` Hz.
    pub fn magnitude(&self, f: f64, fs: f64) -> f64 {
        self.sections().iter().fold(self.gain.abs(), |m, s| m * s.magnitude(f, fs))
    }

    /// The largest `|H|` on [`check_grid`] for `fs`.
    pub fn peak(&self, fs: f64) -> f64 {
        let mut peak = 0.0f64;
        check_grid(fs, |f| peak = peak.max(self.magnitude(f, fs)));
        peak
    }
}

/// Calls `visit` with DC, 2048 log-spaced frequencies from 1 Hz to just
/// under Nyquist, and Nyquist.
pub fn check_grid(fs: f64, mut visit: impl FnMut(f64)) {
    const N: usize = 2048;
    let top = 0.4999 * fs;
    visit(0.0);
    for i in 0..N {
        visit(libm::exp(libm::log(top) * i as f64 / (N - 1) as f64));
    }
    visit(0.5 * fs);
}

/// A decoded pre-stage section of a blob.
#[derive(Clone, Debug, PartialEq)]
pub struct Params {
    pub channels: usize,
    pub flags: u32,
    pub channel: [Channel; MAX_CHANNELS],
    /// Present exactly when `flags` has [`FLAG_DYNAMICS`].
    pub dynamics: Option<Dynamics>,
    /// The first `box_count` are present exactly when `flags` has
    /// [`FLAG_BOXES`], in graph order.
    pub boxes: [BoxAt; MAX_BOXES],
    pub box_count: usize,
    /// The first `dynamic_count` entries are present when
    /// [`FLAG_DYNAMIC_FILTERS`] is set, in graph order.
    pub dynamic: [DynamicAt; MAX_DYNAMIC_FILTERS],
    pub dynamic_count: usize,
}

impl Params {
    /// Every channel passes unchanged; nothing derived from a tuning.
    pub fn identity(channels: usize) -> Params {
        Params {
            channels: channels.min(MAX_CHANNELS),
            flags: 0,
            channel: [Channel::IDENTITY; MAX_CHANNELS],
            dynamics: None,
            boxes: [BoxAt::default(); MAX_BOXES],
            box_count: 0,
            dynamic: [DynamicAt::default(); MAX_DYNAMIC_FILTERS],
            dynamic_count: 0,
        }
    }

    /// The compressor boxes, in graph order.
    pub fn boxes(&self) -> &[BoxAt] {
        &self.boxes[..self.box_count.min(MAX_BOXES)]
    }

    pub fn dynamic_filters(&self) -> &[DynamicAt] {
        &self.dynamic[..self.dynamic_count.min(MAX_DYNAMIC_FILTERS)]
    }

    /// `|H|` of channel `c`'s filters and gains at `f` Hz, the boxes left out.
    pub fn linear_magnitude(&self, c: usize, f: f64, fs: f64) -> f64 {
        self.boxes().iter().fold(self.channel[c].magnitude(f, fs), |m, b| m * b.gain[c].abs())
    }

    /// The largest [`Params::linear_magnitude`] of channel `c` on [`check_grid`].
    pub fn linear_peak(&self, c: usize, fs: f64) -> f64 {
        let mut peak = 0.0f64;
        check_grid(fs, |f| peak = peak.max(self.linear_magnitude(c, f, fs)));
        peak
    }

    pub fn from_tuning(&self) -> bool {
        self.flags & FLAG_FROM_TUNING != 0
    }

    /// Encoded section, ready to follow a unit payload.
    #[cfg(any(test, feature = "std"))]
    pub fn encode(&self) -> std::vec::Vec<u8> {
        let mut body = std::vec::Vec::new();
        for ch in &self.channel[..self.channels] {
            body.extend_from_slice(&(ch.count as u32).to_le_bytes());
            body.extend_from_slice(&0u32.to_le_bytes());
            body.extend_from_slice(&ch.gain.to_le_bytes());
            for s in ch.sections() {
                for v in [s.b0, s.b1, s.b2, s.a1, s.a2] {
                    body.extend_from_slice(&v.to_le_bytes());
                }
            }
        }
        let mut flags = self.flags & !(FLAG_DYNAMICS | FLAG_BOXES | FLAG_BOXES_SOURCE_OS | FLAG_DYNAMIC_FILTERS);
        if let Some(d) = &self.dynamics {
            flags |= FLAG_DYNAMICS;
            for v in d.words() {
                body.extend_from_slice(&v.to_le_bytes());
            }
        }
        if self.box_count > 0 {
            flags |= FLAG_BOXES | FLAG_BOXES_SOURCE_OS;
            body.extend_from_slice(&(self.box_count as u32).to_le_bytes());
            body.extend_from_slice(&0u32.to_le_bytes());
            for b in self.boxes() {
                for c in 0..self.channels {
                    body.extend_from_slice(&(b.split[c] as u32).to_le_bytes());
                    body.extend_from_slice(&0u32.to_le_bytes());
                    body.extend_from_slice(&b.gain[c].to_le_bytes());
                }
                let mut w = [0.0f64; mstk::Params::WORDS];
                b.params.to_words(&mut w);
                for v in w {
                    body.extend_from_slice(&v.to_le_bytes());
                }
            }
        }
        if self.dynamic_count > 0 {
            flags |= FLAG_DYNAMIC_FILTERS;
            body.extend_from_slice(&(self.dynamic_count as u32).to_le_bytes());
            body.extend_from_slice(&0u32.to_le_bytes());
            for d in self.dynamic_filters() {
                for v in [d.before_box as u32, d.active_mask, d.sidechain_mask, d.params.kind as u32] {
                    body.extend_from_slice(&v.to_le_bytes());
                }
                for &split in &d.split[..self.channels] {
                    body.extend_from_slice(&(split as u32).to_le_bytes());
                }
                body.extend_from_slice(&(d.params.smooth as u32).to_le_bytes());
                for v in [
                    d.params.range_db,
                    d.params.frequency_hz,
                    d.params.quality,
                    d.params.ratio,
                    d.params.threshold_db,
                    d.params.attack_ms,
                    d.params.release_ms,
                ] {
                    body.extend_from_slice(&v.to_le_bytes());
                }
            }
        }
        let mut out = MAGIC.to_vec();
        for v in [self.channels as u32, flags, body.len() as u32, crc32(&body)] {
            out.extend_from_slice(&v.to_le_bytes());
        }
        out.extend_from_slice(&body);
        out
    }

    /// Decodes and checks a section (`bytes` exactly the section). Refuses
    /// a channel count other than `channels`, an unstable or non-finite
    /// section, and a channel whose response exceeds unity at `fs`.
    pub fn decode(bytes: &[u8], channels: usize, fs: f64) -> Result<Params, BlobError> {
        if bytes.len() < HEAD_LEN {
            return Err(BlobError::Short);
        }
        if bytes[..8] != MAGIC {
            return Err(BlobError::Magic);
        }
        let word = |b: &[u8], i: usize| u32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]]);
        let (n, flags, len, crc) =
            (word(bytes, 8) as usize, word(bytes, 12), word(bytes, 16) as usize, word(bytes, 20));
        if n != channels || n == 0 || n > MAX_CHANNELS {
            return Err(BlobError::Channels);
        }
        let body = &bytes[HEAD_LEN..];
        if body.len() != len {
            return Err(BlobError::Length);
        }
        if crc32(body) != crc {
            return Err(BlobError::Crc);
        }
        let mut p = Params::identity(n);
        p.flags = flags;
        let f64_at = |i: usize| -> Result<f64, BlobError> {
            let b: [u8; 8] = body.get(i..i + 8).ok_or(BlobError::Length)?.try_into().map_err(|_| BlobError::Length)?;
            Ok(f64::from_le_bytes(b))
        };
        let mut at = 0usize;
        for ch in p.channel.iter_mut().take(n) {
            if body.len() < at + 16 {
                return Err(BlobError::Length);
            }
            let count = word(body, at) as usize;
            if count > MAX_SECTIONS || word(body, at + 4) != 0 {
                return Err(BlobError::Length);
            }
            ch.count = count;
            ch.gain = f64_at(at + 8)?;
            at += 16;
            for s in ch.sections.iter_mut().take(count) {
                *s = Section {
                    b0: f64_at(at)?,
                    b1: f64_at(at + 8)?,
                    b2: f64_at(at + 16)?,
                    a1: f64_at(at + 24)?,
                    a2: f64_at(at + 32)?,
                };
                at += 40;
                if !s.stable() {
                    return Err(BlobError::Unstable);
                }
            }
            if !ch.gain.is_finite() {
                return Err(BlobError::Unstable);
            }
        }
        if flags & FLAG_DYNAMICS != 0 {
            let mut w = [0.0; DYN_WORDS];
            for (k, v) in w.iter_mut().enumerate() {
                *v = f64_at(at + 8 * k)?;
            }
            at += 8 * DYN_WORDS;
            let d = Dynamics::from_words(&w).ok_or(BlobError::Length)?;
            if !d.valid(fs) {
                return Err(BlobError::Unstable);
            }
            p.dynamics = Some(d);
        }
        if flags & FLAG_BOXES != 0 {
            if flags & FLAG_DYNAMICS != 0 || body.len() < at + 8 {
                return Err(BlobError::Length);
            }
            let count = word(body, at) as usize;
            if count == 0 || count > MAX_BOXES || word(body, at + 4) != 0 {
                return Err(BlobError::Length);
            }
            at += 8;
            p.box_count = count;
            for k in 0..count {
                let mut b = BoxAt::default();
                for c in 0..n {
                    if body.len() < at + 16 || word(body, at + 4) != 0 {
                        return Err(BlobError::Length);
                    }
                    b.split[c] = word(body, at) as usize;
                    b.gain[c] = f64_at(at + 8)?;
                    at += 16;
                    let floor = if k == 0 { 0 } else { p.boxes[k - 1].split[c] };
                    if b.split[c] < floor || b.split[c] > p.channel[c].count || !b.gain[c].is_finite() {
                        return Err(BlobError::Length);
                    }
                }
                let words =
                    if flags & FLAG_BOXES_SOURCE_OS != 0 { mstk::Params::WORDS } else { mstk::Params::LEGACY_WORDS };
                let mut w = [0.0f64; mstk::Params::WORDS];
                for (i, v) in w.iter_mut().take(words).enumerate() {
                    *v = f64_at(at + 8 * i)?;
                }
                at += 8 * words;
                b.params = mstk::Params::from_words(&w[..words]).ok_or(BlobError::Length)?;
                if !b.params.valid(fs) {
                    return Err(BlobError::Unstable);
                }
                p.boxes[k] = b;
            }
        }
        if flags & FLAG_DYNAMIC_FILTERS != 0 {
            if body.len() < at + 8 {
                return Err(BlobError::Length);
            }
            let count = word(body, at) as usize;
            if count == 0 || count > MAX_DYNAMIC_FILTERS || word(body, at + 4) != 0 {
                return Err(BlobError::Length);
            }
            at += 8;
            p.dynamic_count = count;
            let all_channels = if n == 32 { u32::MAX } else { (1u32 << n) - 1 };
            let mut previous_box = 0;
            let mut previous_split = [0usize; MAX_CHANNELS];
            for k in 0..count {
                if body.len() < at + 16 + 4 * n + 4 + 56 {
                    return Err(BlobError::Length);
                }
                let before_box = word(body, at) as usize;
                let active_mask = word(body, at + 4);
                let sidechain_mask = word(body, at + 8);
                let kind = match word(body, at + 12) {
                    15 => DynamicKind::Notch,
                    17 => DynamicKind::LowShelf,
                    18 => DynamicKind::HighShelf,
                    _ => return Err(BlobError::Length),
                };
                at += 16;
                let mut split = [0usize; MAX_CHANNELS];
                for value in split.iter_mut().take(n) {
                    *value = word(body, at) as usize;
                    at += 4;
                }
                let smooth = match word(body, at) {
                    0 => false,
                    1 => true,
                    _ => return Err(BlobError::Length),
                };
                at += 4;
                let params = DynamicFilter {
                    kind,
                    range_db: f64_at(at)?,
                    frequency_hz: f64_at(at + 8)?,
                    quality: f64_at(at + 16)?,
                    ratio: f64_at(at + 24)?,
                    threshold_db: f64_at(at + 32)?,
                    attack_ms: f64_at(at + 40)?,
                    release_ms: f64_at(at + 48)?,
                    smooth,
                };
                at += 56;
                if before_box < previous_box
                    || before_box > p.box_count
                    || active_mask == 0
                    || active_mask & !all_channels != 0
                    || sidechain_mask == 0
                    || sidechain_mask & !all_channels != 0
                    || !params.valid(fs)
                {
                    return Err(BlobError::Length);
                }
                for c in 0..n {
                    let floor = if before_box == previous_box { previous_split[c] } else { 0 };
                    let ceiling =
                        if before_box < p.box_count { p.boxes[before_box].split[c] } else { p.channel[c].count };
                    if split[c] < floor || split[c] > ceiling {
                        return Err(BlobError::Length);
                    }
                }
                p.dynamic[k] = DynamicAt { before_box, split, active_mask, sidechain_mask, params };
                previous_box = before_box;
                previous_split = split;
            }
        }
        // filters and gains together never exceed unity (the boxes are the
        // graph's own dynamics, carried as macOS stages them)
        for c in 0..n {
            if p.linear_peak(c, fs) > UNITY_TOLERANCE {
                return Err(BlobError::Unstable);
            }
        }
        if flags
            & !(FLAG_FROM_TUNING
                | FLAG_DYNAMICS
                | FLAG_BOXES
                | FLAG_DYNAMIC_FILTERS
                | FLAG_EXTERNAL_VOICING
                | FLAG_BOXES_SOURCE_OS)
            != 0
            || flags & FLAG_BOXES_SOURCE_OS != 0 && flags & FLAG_BOXES == 0
        {
            return Err(BlobError::Length);
        }
        if at != body.len() {
            return Err(BlobError::Length);
        }
        Ok(p)
    }
}

/// Sections of the dynamics' band tree, per channel.
const TREE: usize = 15;

fn butter2(high: bool, fc: f64, fs: f64) -> Section {
    let k = libm::tan(core::f64::consts::PI * fc / fs);
    let r2 = core::f64::consts::SQRT_2;
    let n = 1.0 / (1.0 + r2 * k + k * k);
    let (a1, a2) = (2.0 * (k * k - 1.0) * n, (1.0 - r2 * k + k * k) * n);
    if high {
        Section { b0: n, b1: -2.0 * n, b2: n, a1, a2 }
    } else {
        Section { b0: k * k * n, b1: 2.0 * k * k * n, b2: k * k * n, a1, a2 }
    }
}

/// The allpass a fourth-order Linkwitz-Riley pair sums to.
fn allpass2(fc: f64, fs: f64) -> Section {
    let s = butter2(false, fc, fs);
    Section { b0: s.a2, b1: s.a1, b2: 1.0, a1: s.a1, a2: s.a2 }
}

struct DynRun {
    tree: [Section; TREE],
    in_gain: f64,
    out_scale: f64,
    release: f64,
    band: [Band; BANDS],
    env: [f64; BANDS],
    state: [[[f64; 2]; TREE]; MAX_CHANNELS],
}

impl DynRun {
    fn new(d: &Dynamics, fs: f64) -> DynRun {
        let [f0, f1, f2] = d.crossover_hz;
        let (lp0, hp0, lp1, hp1, lp2, hp2) = (
            butter2(false, f0, fs),
            butter2(true, f0, fs),
            butter2(false, f1, fs),
            butter2(true, f1, fs),
            butter2(false, f2, fs),
            butter2(true, f2, fs),
        );
        let (ap1, ap2) = (allpass2(f1, fs), allpass2(f2, fs));
        DynRun {
            tree: [lp0, lp0, hp0, hp0, ap1, ap2, lp1, lp1, hp1, hp1, ap2, lp2, lp2, hp2, hp2],
            in_gain: libm::pow(10.0, d.input_gain_db / 20.0),
            out_scale: libm::pow(10.0, d.output_gain_db / 20.0),
            release: libm::exp(-1.0 / (d.release_s * fs)),
            band: d.band,
            env: [0.0; BANDS],
            state: [[[0.0; 2]; TREE]; MAX_CHANNELS],
        }
    }

    fn reset(&mut self) {
        self.env = [0.0; BANDS];
        self.state = [[[0.0; 2]; TREE]; MAX_CHANNELS];
    }

    #[inline]
    fn step(s: &Section, z: &mut [f64; 2], v: f64) -> f64 {
        let o = s.b0 * v + z[0];
        z[0] = s.b1 * v - s.a1 * o + z[1];
        z[1] = s.b2 * v - s.a2 * o;
        o
    }

    /// The four bands of one sample of channel `c`.
    fn split(&mut self, c: usize, x: f64) -> [f64; BANDS] {
        let (t, z) = (&self.tree, &mut self.state[c]);
        let mut lo = Self::step(&t[0], &mut z[0], x);
        lo = Self::step(&t[1], &mut z[1], lo);
        let mut hi = Self::step(&t[2], &mut z[2], x);
        hi = Self::step(&t[3], &mut z[3], hi);
        let lo_ap = Self::step(&t[4], &mut z[4], lo);
        let b0 = Self::step(&t[5], &mut z[5], lo_ap);
        let mut mid = Self::step(&t[6], &mut z[6], hi);
        mid = Self::step(&t[7], &mut z[7], mid);
        let mut hh = Self::step(&t[8], &mut z[8], hi);
        hh = Self::step(&t[9], &mut z[9], hh);
        let b1 = Self::step(&t[10], &mut z[10], mid);
        let mut b2 = Self::step(&t[11], &mut z[11], hh);
        b2 = Self::step(&t[12], &mut z[12], b2);
        let mut b3 = Self::step(&t[13], &mut z[13], hh);
        b3 = Self::step(&t[14], &mut z[14], b3);
        [b0, b1, b2, b3]
    }

    fn gain(&self, b: usize) -> f64 {
        let band = &self.band[b];
        match band.mode {
            BandMode::Mute => 0.0,
            BandMode::Pass => 1.0,
            BandMode::Compress => {
                let level = 10.0 * libm::log10(self.env[b].max(1e-30));
                let over = level - band.threshold_db;
                let gr = if over > 0.0 { (1.0 / band.ratio - 1.0) * over } else { 0.0 };
                libm::pow(10.0, (band.makeup_db + gr.max(band.range_db)) / 20.0)
            }
        }
    }

    fn process(&mut self, bufs: &mut [&mut [f32]], frames: usize) {
        let n = bufs.len().min(MAX_CHANNELS);
        let mut split = [[0.0f64; BANDS]; MAX_CHANNELS];
        for i in 0..frames {
            let mut power = [0.0f64; BANDS];
            for c in 0..n {
                let x = bufs[c].get(i).copied().unwrap_or(0.0);
                let x = if x.is_finite() { x.clamp(-INPUT_BOUND, INPUT_BOUND) as f64 } else { 0.0 };
                split[c] = self.split(c, self.in_gain * x);
                for (p, v) in power.iter_mut().zip(split[c].iter()) {
                    *p = p.max(v * v);
                }
            }
            for (e, p) in self.env.iter_mut().zip(power.iter()) {
                *e = p.max(*e * self.release);
            }
            let g = [self.gain(0), self.gain(1), self.gain(2), self.gain(3)];
            for c in 0..n {
                let y = self.out_scale * (0..BANDS).map(|b| g[b] * split[c][b]).sum::<f64>();
                if let Some(o) = bufs[c].get_mut(i) {
                    *o = if y.is_finite() { y as f32 } else { 0.0 };
                }
                if !y.is_finite() {
                    self.state[c] = [[0.0; 2]; TREE];
                }
            }
            if self.env.iter().any(|e| !e.is_finite()) {
                self.env = [0.0; BANDS];
            }
        }
    }
}

/// Running state for one level-dependent ToneMeister slot. The shapes run
/// `dry + (gain - 1) * carrier` (type 15: a fixed carrier, the detector's
/// constant-peak band pass; type 17: a first-order low-pass at twice the
/// corner divided by the current linear gain, so the shelf keeps its zero at
/// twice the corner and moves its pole with the gain; type 18: a fixed
/// first-order high-pass at half the corner). The control law:
///
/// - the side chain passes the detector (type 15: the band pass; type 17/18:
///   a second-order Butterworth low/high-pass at the corner);
/// - two all-pass branches at half and twice the analysis centre form a
///   quadrature pair; their magnitude is taken on the first frame of every
///   16 (the phase carries across render calls) and mapped through the
///   44-point response curve; the Float32 result is held for 16 frames;
/// - the held gain passes a 20 Hz second-order low-pass whose Float32
///   coefficients and histories follow the platform's single-precision
///   multichannel biquad ([`ControlFilter`]), primed at unity.
///
/// The low-pass's near-unity poles make its Float32 arithmetic part of the
/// response: it settles the idle carrier slightly above unity and every
/// held floor a little away from the curve. That is the installed unit's
/// behaviour and is reproduced, not corrected.
struct DynamicRun {
    fs: f64,
    detector: Section,
    component: Section,
    /// Type 17: the shelf's zero (twice the corner), Hz; its carrier
    /// follows the gain frame by frame.
    shelf_zero_hz: Option<f64>,
    detector_filter: ControlFilter,
    component_state: [[f32; 2]; MAX_CHANNELS],
    quadrature: [Section; 2],
    quadrature_filter: [ControlFilter; 2],
    control_phase: usize,
    held: f32,
    control: ControlFilter,
    envelope: f64,
    curve_samples: [f32; DYNAMIC_CURVE_POINTS],
}

const DYNAMIC_CURVE_POINTS: usize = 44;

/// Frames per control-filter call; a multiple of the filter's group.
const CONTROL_CHUNK: usize = 64;

impl DynamicRun {
    fn new(params: &DynamicFilter, fs: f64) -> DynamicRun {
        let detector = match params.kind {
            DynamicKind::Notch => {
                // ToneMeister filter type 14: the prewarped bilinear
                // constant-peak band pass used by both the detector and
                // the fixed parallel carrier.
                let k = libm::tan(core::f64::consts::PI * params.frequency_hz / fs);
                let kq = k / params.quality;
                let k2 = k * k;
                let n = 1.0 / (1.0 + kq + k2);
                Section { b0: kq * n, b1: 0.0, b2: -kq * n, a1: 2.0 * (k2 - 1.0) * n, a2: (1.0 - kq + k2) * n }
            }
            DynamicKind::LowShelf => butter2(false, params.frequency_hz, fs),
            DynamicKind::HighShelf => {
                // ToneMeister filter type 9: a second-order Butterworth
                // high-pass at the saved corner.
                butter2(true, params.frequency_hz, fs)
            }
        };
        let component = match params.kind {
            DynamicKind::Notch => detector,
            DynamicKind::LowShelf => {
                let k = libm::tan(core::f64::consts::PI * 2.0 * params.frequency_hz / fs);
                let n = 1.0 / (1.0 + k);
                Section { b0: k * n, b1: k * n, b2: 0.0, a1: (k - 1.0) * n, a2: 0.0 }
            }
            DynamicKind::HighShelf => {
                let k = libm::tan(core::f64::consts::PI * 0.5 * params.frequency_hz / fs);
                let n = 1.0 / (1.0 + k);
                Section { b0: n, b1: -n, b2: 0.0, a1: (k - 1.0) * n, a2: 0.0 }
            }
        };
        let analysis_hz = match params.kind {
            DynamicKind::Notch => params.frequency_hz,
            DynamicKind::LowShelf => libm::sqrt(params.frequency_hz * 20.0).clamp(40.0, 10_000.0),
            DynamicKind::HighShelf => libm::sqrt(params.frequency_hz * 20_000.0).clamp(40.0, 10_000.0),
        };
        let quadrature = [Self::allpass(0.5 * analysis_hz, 0.37, fs), Self::allpass(2.0 * analysis_hz, 0.37, fs)];
        DynamicRun {
            fs,
            detector,
            component,
            shelf_zero_hz: matches!(params.kind, DynamicKind::LowShelf).then_some(2.0 * params.frequency_hz),
            detector_filter: ControlFilter::zeroed(&detector),
            component_state: [[0.0; 2]; MAX_CHANNELS],
            quadrature,
            quadrature_filter: [ControlFilter::zeroed(&quadrature[0]), ControlFilter::zeroed(&quadrature[1])],
            control_phase: 0,
            held: 1.0,
            control: ControlFilter::new(&Self::lowpass(20.0, f64::from(0.707f32), fs)),
            envelope: 0.0,
            curve_samples: Self::curve_samples(params),
        }
    }

    /// Rebuild the coefficient sets for volume automation without resetting
    /// any detector, controller or carrier history. These ToneMeister shapes
    /// update one fixed parallel carrier in place.
    fn reconfigure(&mut self, params: &DynamicFilter, fs: f64) {
        let fresh = Self::new(params, fs);
        self.fs = fs;
        self.detector = fresh.detector;
        self.detector_filter.set(&fresh.detector);
        self.component = fresh.component;
        self.shelf_zero_hz = fresh.shelf_zero_hz;
        self.curve_samples = fresh.curve_samples;
        self.quadrature = fresh.quadrature;
        self.quadrature_filter[0].set(&fresh.quadrature[0]);
        self.quadrature_filter[1].set(&fresh.quadrature[1]);
        self.control.set(&Self::lowpass(20.0, f64::from(0.707f32), fs));
    }

    fn reset(&mut self) {
        self.detector_filter.reset_zero();
        self.component_state = [[0.0; 2]; MAX_CHANNELS];
        self.quadrature_filter[0].reset_zero();
        self.quadrature_filter[1].reset_zero();
        self.control_phase = 0;
        self.held = 1.0;
        self.control.prime(&Self::lowpass(20.0, f64::from(0.707f32), self.fs), 1.0);
        self.envelope = 0.0;
    }

    fn allpass(frequency_hz: f64, quality: f64, fs: f64) -> Section {
        let w = 2.0 * core::f64::consts::PI * frequency_hz.clamp(1.0, 0.49 * fs) / fs;
        let alpha = libm::sin(w) * libm::sinh(0.5 / quality);
        let n = 1.0 / (1.0 + alpha);
        let a1 = -2.0 * libm::cos(w) * n;
        let a2 = (1.0 - alpha) * n;
        Section { b0: a2, b1: a1, b2: 1.0, a1, a2 }
    }

    fn lowpass(frequency_hz: f64, quality: f64, fs: f64) -> Section {
        let w = 2.0 * core::f64::consts::PI * frequency_hz.clamp(1.0, 0.49 * fs) / fs;
        let alpha = libm::sin(w) * libm::sinh(0.5 / quality);
        let n = 1.0 / (1.0 + alpha);
        let b0 = 0.5 * (1.0 - libm::cos(w)) * n;
        Section { b0, b1: 2.0 * b0, b2: b0, a1: -2.0 * libm::cos(w) * n, a2: (1.0 - alpha) * n }
    }

    #[inline]
    /// Type 17's carrier at linear gain `g`: the prewarped first-order
    /// low-pass at `zero_hz / g` (none outside the representable range).
    fn moving_shelf_carrier(zero_hz: f64, g: f64, fs: f64) -> Option<Section> {
        let corner = zero_hz / g;
        if !(g > 0.0 && corner.is_finite() && corner > 0.0 && corner < 0.5 * fs) {
            return None;
        }
        let k = libm::tan(core::f64::consts::PI * corner / fs);
        let n = 1.0 / (1.0 + k);
        Some(Section { b0: k * n, b1: k * n, b2: 0.0, a1: (k - 1.0) * n, a2: 0.0 })
    }

    fn step_f32(section: &Section, state: &mut [f32; 2], input: f32) -> f32 {
        let (b0, b1, b2, a1, a2) =
            (section.b0 as f32, section.b1 as f32, section.b2 as f32, section.a1 as f32, section.a2 as f32);
        let output = b0 * input + state[0];
        state[0] = b1 * input - a1 * output + state[1];
        state[1] = b2 * input - a2 * output;
        output
    }

    /// This table depends only on the configured law, not the detector
    /// level. Build it at construction and automation updates, retaining the
    /// original Float32 grid accumulation and exponential rounding.
    fn curve_samples(params: &DynamicFilter) -> [f32; DYNAMIC_CURVE_POINTS] {
        const STEP: f32 = 100.0 / 43.0;
        // ToneMeister builds and evaluates this spline entirely in
        // Float32. In particular, it does not clamp the polynomial result:
        // the tiny rounding overshoot of a nominally flat segment is part
        // of the value written to the 20 Hz control filter.
        let ratio = params.ratio as f32;
        let slope = if ratio >= 9.9 { -1.0 } else { 1.0 / ratio.clamp(0.1, 10.0) - 1.0 };
        let lo = (params.range_db as f32).min(0.0);
        let hi = (params.range_db as f32).max(0.0);
        let threshold = params.threshold_db as f32;
        let mut samples = [0.0f32; DYNAMIC_CURVE_POINTS];
        let mut level_db = -100.0f32;
        for sample in &mut samples {
            let gain_db = ((level_db - threshold) * slope).clamp(lo, hi);
            *sample = libm::expf(gain_db * (core::f32::consts::LN_10 / 20.0));
            level_db += STEP;
        }
        samples
    }

    fn curve(&self, level: f64) -> f32 {
        let samples = &self.curve_samples;
        let db = 20.0 * libm::log10f((level as f32).clamp(1e-5, 1.0));
        let x = ((db + 100.0) * 0.43).max(0.0);
        let raw_index = x as usize;
        let i = raw_index.min(43);
        let t = x - raw_index as f32;
        let (previous, current, next, next2) =
            (samples[i.saturating_sub(1)], samples[i], samples[(i + 1).min(43)], samples[(i + 2).min(43)]);
        let a = libm::fmaf(1.0 / 6.0, next2, libm::fmaf(-0.5, next, libm::fmaf(-1.0 / 6.0, previous, 0.5 * current)));
        let b = libm::fmaf(0.5, next, libm::fmaf(0.5, previous, -current));
        let c = libm::fmaf(0.5, next, libm::fmaf(-0.5, previous, 0.0));
        let d = libm::fmaf(1.0 / 6.0, next, libm::fmaf(1.0 / 6.0, previous, (2.0 / 3.0) * current));
        libm::fmaf(t, libm::fmaf(t, libm::fmaf(t, a, b), c), d)
    }

    /// Fills `out[..len]` with sidechain samples for `from..from + len`,
    /// specializing single-channel and stereo-sum masks (0 ULP exact vs `sidechain`).
    #[inline]
    fn fill_sidechain(at: &DynamicAt, bufs: &[&mut [f32]], n: usize, sidechains: usize, from: usize, out: &mut [f32]) {
        let len = out.len();
        let mask = at.sidechain_mask & ((1u32 << n) - 1);
        if sidechains == 2 && mask == 3 {
            let b0 = &bufs[0][from..from + len];
            let b1 = &bufs[1][from..from + len];
            for k in 0..len {
                let v0 = b0[k];
                let v1 = b1[k];
                let s0 = if v0.is_finite() { f64::from(v0.clamp(-INPUT_BOUND, INPUT_BOUND)) } else { 0.0 };
                let s1 = if v1.is_finite() { f64::from(v1.clamp(-INPUT_BOUND, INPUT_BOUND)) } else { 0.0 };
                out[k] = ((s0 + s1) * 0.5) as f32;
            }
        } else if sidechains == 1 {
            let c = mask.trailing_zeros() as usize;
            let bc = &bufs[c][from..from + len];
            for k in 0..len {
                let v = bc[k];
                out[k] = if v.is_finite() { v.clamp(-INPUT_BOUND, INPUT_BOUND) } else { 0.0 };
            }
        } else {
            for (k, sample) in out.iter_mut().enumerate() {
                *sample = Self::sidechain(at, bufs, n, sidechains, from + k) as f32;
            }
        }
    }

    /// The side-chain sample: the mean of the selected channels.
    #[inline]
    fn sidechain(at: &DynamicAt, bufs: &[&mut [f32]], n: usize, sidechains: usize, i: usize) -> f64 {
        let mut input = 0.0;
        for (c, buf) in bufs.iter().enumerate().take(n) {
            if at.sidechain_mask >> c & 1 != 0 {
                let v = buf[i];
                input += if v.is_finite() { f64::from(v.clamp(-INPUT_BOUND, INPUT_BOUND)) } else { 0.0 };
            }
        }
        input / sidechains as f64
    }

    fn process(&mut self, at: &DynamicAt, bufs: &mut [&mut [f32]], frames: usize) {
        let n = bufs.len().min(MAX_CHANNELS);
        let frames = frames.min(bufs.iter().take(n).map(|b| b.len()).min().unwrap_or(0));
        if frames == 0 {
            return;
        }
        let sidechains = (0..n).filter(|c| at.sidechain_mask >> c & 1 != 0).count();
        if sidechains == 0 {
            return;
        }
        if at.params.smooth {
            // Explicit attack/release: a block envelope on the detector.
            let mut sum_sq = 0.0;
            let mut from = 0;
            while from < frames {
                let len = (frames - from).min(CONTROL_CHUNK);
                let mut detected = [0.0f32; CONTROL_CHUNK];
                Self::fill_sidechain(at, bufs, n, sidechains, from, &mut detected[..len]);
                self.detector_filter.run(&mut detected[..len]);
                for &sample in &detected[..len] {
                    sum_sq += f64::from(sample) * f64::from(sample);
                }
                from += len;
            }
            let measured = core::f64::consts::SQRT_2 * libm::sqrt(sum_sq / frames as f64);
            let time_ms = if measured > self.envelope { at.params.attack_ms } else { at.params.release_ms };
            let coefficient =
                if time_ms <= 0.0 { 0.0 } else { libm::exp(-(frames as f64) / (time_ms * self.fs / 1_000.0)) };
            self.envelope += (1.0 - coefficient) * (measured - self.envelope);
            self.held = self.curve(self.envelope);
        }
        let mut gain = [0.0f32; CONTROL_CHUNK];
        let mut from = 0;
        while from < frames {
            let len = (frames - from).min(CONTROL_CHUNK);
            if !at.params.smooth {
                Self::fill_sidechain(at, bufs, n, sidechains, from, &mut gain[..len]);
                self.detector_filter.run(&mut gain[..len]);
                let mut a = gain;
                let mut b = gain;
                self.quadrature_filter[0].run(&mut a[..len]);
                self.quadrature_filter[1].run(&mut b[..len]);
                for k in 0..len {
                    if self.control_phase == 0 {
                        self.envelope = f64::from(libm::sqrtf(a[k] * a[k] + b[k] * b[k]));
                        self.held = self.curve(self.envelope);
                    }
                    self.control_phase = (self.control_phase + 1) & 15;
                    gain[k] = self.held;
                }
            } else {
                gain[..len].fill(self.held);
            }
            self.control.run(&mut gain[..len]);
            if let Some(zero_hz) = self.shelf_zero_hz {
                let mut carriers = [self.component; CONTROL_CHUNK];
                let mut prev_g_bits = u32::MAX;
                let mut prev_carrier = self.component;
                for (carrier, &g) in carriers.iter_mut().zip(gain.iter()).take(len) {
                    let bits = g.to_bits();
                    if bits != prev_g_bits {
                        prev_carrier =
                            Self::moving_shelf_carrier(zero_hz, f64::from(g), self.fs).unwrap_or(self.component);
                        prev_g_bits = bits;
                    }
                    *carrier = prev_carrier;
                }
                #[cfg(target_arch = "aarch64")]
                if n == 2 && at.active_mask == 3 {
                    // SAFETY: NEON is mandatory on aarch64; `bufs.len() >= 2` and `from + len <= bufs[c].len()`.
                    unsafe {
                        use core::arch::aarch64::*;
                        let mut vz0 = vld1_f32([self.component_state[0][0], self.component_state[1][0]].as_ptr());
                        let mut vz1 = vld1_f32([self.component_state[0][1], self.component_state[1][1]].as_ptr());
                        let (b_left, b_rest) = bufs.split_at_mut(1);
                        let s0 = &mut b_left[0][from..from + len];
                        let s1 = &mut b_rest[0][from..from + len];
                        let mut out_pair = [0.0f32; 2];
                        for k in 0..len {
                            let c_sec = &carriers[k];
                            let x0 = s0[k];
                            let x1 = s1[k];
                            let i0 = if x0.is_finite() { x0.clamp(-INPUT_BOUND, INPUT_BOUND) } else { 0.0 };
                            let i1 = if x1.is_finite() { x1.clamp(-INPUT_BOUND, INPUT_BOUND) } else { 0.0 };
                            let vin = vld1_f32([i0, i1].as_ptr());
                            let comp = vadd_f32(vmul_f32(vdup_n_f32(c_sec.b0 as f32), vin), vz0);
                            vz0 = vadd_f32(
                                vsub_f32(
                                    vmul_f32(vdup_n_f32(c_sec.b1 as f32), vin),
                                    vmul_f32(vdup_n_f32(c_sec.a1 as f32), comp),
                                ),
                                vz1,
                            );
                            vz1 = vsub_f32(
                                vmul_f32(vdup_n_f32(c_sec.b2 as f32), vin),
                                vmul_f32(vdup_n_f32(c_sec.a2 as f32), comp),
                            );
                            let vg = vdup_n_f32(gain[k] - 1.0);
                            let vout = vadd_f32(vin, vmul_f32(vg, comp));
                            vst1_f32(out_pair.as_mut_ptr(), vout);
                            s0[k] = if out_pair[0].is_finite() { out_pair[0] } else { 0.0 };
                            s1[k] = if out_pair[1].is_finite() { out_pair[1] } else { 0.0 };
                        }
                        let mut z0_a = [0.0f32; 2];
                        let mut z1_a = [0.0f32; 2];
                        vst1_f32(z0_a.as_mut_ptr(), vz0);
                        vst1_f32(z1_a.as_mut_ptr(), vz1);
                        self.component_state[0] = [z0_a[0], z1_a[0]];
                        self.component_state[1] = [z0_a[1], z1_a[1]];
                    }
                } else {
                    for (c, buf) in bufs.iter_mut().enumerate().take(n) {
                        if at.active_mask >> c & 1 == 0 {
                            continue;
                        }
                        for ((sample, g), carrier) in
                            buf[from..from + len].iter_mut().zip(gain.iter()).zip(carriers.iter())
                        {
                            let input = if sample.is_finite() { sample.clamp(-INPUT_BOUND, INPUT_BOUND) } else { 0.0 };
                            let component = Self::step_f32(carrier, &mut self.component_state[c], input);
                            let output = input + (g - 1.0) * component;
                            *sample = if output.is_finite() { output } else { 0.0 };
                        }
                    }
                }
                #[cfg(not(target_arch = "aarch64"))]
                for (c, buf) in bufs.iter_mut().enumerate().take(n) {
                    if at.active_mask >> c & 1 == 0 {
                        continue;
                    }
                    for ((sample, g), carrier) in buf[from..from + len].iter_mut().zip(gain.iter()).zip(carriers.iter())
                    {
                        let input = if sample.is_finite() { sample.clamp(-INPUT_BOUND, INPUT_BOUND) } else { 0.0 };
                        let component = Self::step_f32(carrier, &mut self.component_state[c], input);
                        let output = input + (g - 1.0) * component;
                        *sample = if output.is_finite() { output } else { 0.0 };
                    }
                }
            } else {
                let (b0, b1, b2) = (self.component.b0 as f32, self.component.b1 as f32, self.component.b2 as f32);
                let (a1, a2) = (self.component.a1 as f32, self.component.a2 as f32);
                #[cfg(target_arch = "aarch64")]
                if n == 2 && at.active_mask == 3 {
                    // SAFETY: NEON is mandatory on aarch64; `bufs.len() >= 2` and `from + len <= bufs[c].len()`.
                    unsafe {
                        use core::arch::aarch64::*;
                        let vb0 = vdup_n_f32(b0);
                        let vb1 = vdup_n_f32(b1);
                        let vb2 = vdup_n_f32(b2);
                        let va1 = vdup_n_f32(a1);
                        let va2 = vdup_n_f32(a2);
                        let mut vz0 = vld1_f32([self.component_state[0][0], self.component_state[1][0]].as_ptr());
                        let mut vz1 = vld1_f32([self.component_state[0][1], self.component_state[1][1]].as_ptr());
                        let (b_left, b_rest) = bufs.split_at_mut(1);
                        let s0 = &mut b_left[0][from..from + len];
                        let s1 = &mut b_rest[0][from..from + len];
                        let mut out_pair = [0.0f32; 2];
                        for k in 0..len {
                            let x0 = s0[k];
                            let x1 = s1[k];
                            let i0 = if x0.is_finite() { x0.clamp(-INPUT_BOUND, INPUT_BOUND) } else { 0.0 };
                            let i1 = if x1.is_finite() { x1.clamp(-INPUT_BOUND, INPUT_BOUND) } else { 0.0 };
                            let vin = vld1_f32([i0, i1].as_ptr());
                            let comp = vadd_f32(vmul_f32(vb0, vin), vz0);
                            vz0 = vadd_f32(vsub_f32(vmul_f32(vb1, vin), vmul_f32(va1, comp)), vz1);
                            vz1 = vsub_f32(vmul_f32(vb2, vin), vmul_f32(va2, comp));
                            let vg = vdup_n_f32(gain[k] - 1.0);
                            let vout = vadd_f32(vin, vmul_f32(vg, comp));
                            vst1_f32(out_pair.as_mut_ptr(), vout);
                            s0[k] = if out_pair[0].is_finite() { out_pair[0] } else { 0.0 };
                            s1[k] = if out_pair[1].is_finite() { out_pair[1] } else { 0.0 };
                        }
                        let mut z0_a = [0.0f32; 2];
                        let mut z1_a = [0.0f32; 2];
                        vst1_f32(z0_a.as_mut_ptr(), vz0);
                        vst1_f32(z1_a.as_mut_ptr(), vz1);
                        self.component_state[0] = [z0_a[0], z1_a[0]];
                        self.component_state[1] = [z0_a[1], z1_a[1]];
                    }
                } else {
                    for (c, buf) in bufs.iter_mut().enumerate().take(n) {
                        if at.active_mask >> c & 1 == 0 {
                            continue;
                        }
                        let [mut z0, mut z1] = self.component_state[c];
                        for (sample, &g) in buf[from..from + len].iter_mut().zip(gain.iter()) {
                            let input = if sample.is_finite() { sample.clamp(-INPUT_BOUND, INPUT_BOUND) } else { 0.0 };
                            let component = b0 * input + z0;
                            z0 = b1 * input - a1 * component + z1;
                            z1 = b2 * input - a2 * component;
                            let output = input + (g - 1.0) * component;
                            *sample = if output.is_finite() { output } else { 0.0 };
                        }
                        self.component_state[c] = [z0, z1];
                    }
                }
                #[cfg(not(target_arch = "aarch64"))]
                for (c, buf) in bufs.iter_mut().enumerate().take(n) {
                    if at.active_mask >> c & 1 == 0 {
                        continue;
                    }
                    let [mut z0, mut z1] = self.component_state[c];
                    for (sample, &g) in buf[from..from + len].iter_mut().zip(gain.iter()) {
                        let input = if sample.is_finite() { sample.clamp(-INPUT_BOUND, INPUT_BOUND) } else { 0.0 };
                        let component = b0 * input + z0;
                        z0 = b1 * input - a1 * component + z1;
                        z1 = b2 * input - a2 * component;
                        let output = input + (g - 1.0) * component;
                        *sample = if output.is_finite() { output } else { 0.0 };
                    }
                    self.component_state[c] = [z0, z1];
                }
            }
            from += len;
        }
    }
}

/// The ToneMeister control low-pass, computed the way the platform's
/// single-precision multichannel biquad computes one section on one channel.
///
/// The unit designs the section in double, rounds the five coefficients to
/// Float32 and hands those (widened) to the platform filter, which:
///
/// - prepares, in double, the first eight terms of the denominator response
///   `D` and of the complete impulse response `H`, each rounded once to
///   Float32;
/// - keeps a transposed state `z1, z2` plus the last two inputs and outputs;
/// - runs every call as whole eight-frame groups, then one four-frame group
///   if four or more frames remain, then single frames; a call boundary
///   restarts that schedule but keeps the state;
/// - evaluates a group as a triangular matrix of `H` over the group's inputs
///   plus `D` over the entry state, lane by lane as one rounded product and
///   a chain of Float32 fused multiply-adds; lanes 4 to 7 of an eight-frame
///   group sum two partial chains (first half of the inputs with `z1`;
///   second half with `z2`) with a final plain addition;
/// - republishes `z1, z2` after a group from its last two inputs and
///   outputs, and steps single frames as fused transposed direct form II.
///
/// With poles this close to unity the Float32 rounding is part of the
/// response (the idle carrier settles at about 1.01366, not at the
/// coefficients' DC gain). The unit primes the filter by running a constant
/// through an identity section before installing the low-pass.
#[derive(Clone, Copy, Debug, PartialEq)]
struct ControlFilter {
    /// Direct coefficients as supplied (Float32 values, widened).
    coefficients: [f64; 5],
    b: [f32; 3],
    a: [f32; 2],
    d: [f32; 8],
    h: [f32; 8],
    z: [f32; 2],
    /// x[n-2], x[n-1], y[n-2], y[n-1]
    history: [f32; 4],
}

impl ControlFilter {
    const IDENTITY: [f64; 5] = [1.0, 0.0, 0.0, 0.0, 0.0];

    fn new(section: &Section) -> ControlFilter {
        let mut filter = ControlFilter {
            coefficients: [0.0; 5],
            b: [0.0; 3],
            a: [0.0; 2],
            d: [0.0; 8],
            h: [0.0; 8],
            z: [0.0; 2],
            history: [0.0; 4],
        };
        filter.prime(section, 1.0);
        filter
    }

    /// A freshly reset platform filter with the section installed and no
    /// priming. ToneMeister uses this for its detector and analytic branches.
    fn zeroed(section: &Section) -> ControlFilter {
        let mut filter = ControlFilter {
            coefficients: [0.0; 5],
            b: [0.0; 3],
            a: [0.0; 2],
            d: [0.0; 8],
            h: [0.0; 8],
            z: [0.0; 2],
            history: [0.0; 4],
        };
        filter.install(Self::rounded(section));
        filter
    }

    fn rounded(section: &Section) -> [f64; 5] {
        [section.b0, section.b1, section.b2, section.a1, section.a2].map(|v| f64::from(v as f32))
    }

    /// Reset, run `value` twice through an identity section, then install
    /// the section.
    fn prime(&mut self, section: &Section, value: f32) {
        self.z = [0.0; 2];
        self.history = [0.0; 4];
        self.install(Self::IDENTITY);
        let mut constant = [value; 2];
        self.run(&mut constant);
        self.install(Self::rounded(section));
    }

    /// Install new coefficients: rebuild the group terms and convert the
    /// published histories to the new transposed state.
    fn set(&mut self, section: &Section) {
        let c = Self::rounded(section);
        if c != self.coefficients {
            self.install(c);
        }
    }

    fn reset_zero(&mut self) {
        self.z = [0.0; 2];
        self.history = [0.0; 4];
    }

    fn install(&mut self, c: [f64; 5]) {
        let [b0, b1, b2, a1, a2] = c;
        let mut g = [0.0f64; 8];
        let mut h = [0.0f64; 8];
        g[0] = 1.0;
        g[1] = -a1;
        for i in 2..8 {
            g[i] = libm::fma(-a1, g[i - 1], (-a2) * g[i - 2]);
        }
        h[0] = b0;
        h[1] = libm::fma(g[1], b0, b1);
        for i in 2..8 {
            h[i] = libm::fma(g[i], b0, libm::fma(g[i - 1], b1, b2 * g[i - 2]));
        }
        self.coefficients = c;
        self.d = g.map(|v| v as f32);
        self.h = h.map(|v| v as f32);
        self.b = [b0 as f32, b1 as f32, b2 as f32];
        self.a = [a1 as f32, a2 as f32];
        let [x2, x1, y2, y1] = self.history.map(f64::from);
        let mut z1 = b1 * x1;
        z1 = libm::fma(b2, x2, z1);
        z1 = libm::fma(-a2, y2, z1);
        z1 = libm::fma(-a1, y1, z1);
        let z2 = libm::fma(b2, x1, (-a2) * y1);
        self.z = [z1 as f32, z2 as f32];
    }

    #[cfg(not(target_arch = "aarch64"))]
    #[inline]
    fn d(&self, k: isize) -> f32 {
        if k < 0 {
            0.0
        } else {
            self.d[k as usize]
        }
    }

    #[cfg(not(target_arch = "aarch64"))]
    #[inline]
    fn h(&self, k: isize) -> f32 {
        if k < 0 {
            0.0
        } else {
            self.h[k as usize]
        }
    }

    /// One lane's chain: a rounded product, then fused multiply-adds.
    #[cfg(not(target_arch = "aarch64"))]
    #[inline]
    fn chain(terms: &[(f32, f32)]) -> f32 {
        let mut acc = terms[0].0 * terms[0].1;
        for &(c, v) in &terms[1..] {
            acc = libm::fmaf(c, v, acc);
        }
        acc
    }

    #[inline]
    fn group4(&self, x: &[f32; 4], y: &mut [f32]) {
        #[cfg(target_arch = "aarch64")]
        // SAFETY: NEON is mandatory on aarch64; `y.len() >= 4` for every caller.
        unsafe {
            use core::arch::aarch64::*;
            debug_assert!(y.len() >= 4);
            let h = self.h;
            let d = self.d;
            let [z1, z2] = self.z;
            let c0 = vld1q_f32([h[0], h[1], h[2], h[3]].as_ptr());
            let c1 = vld1q_f32([0.0, h[0], h[1], h[2]].as_ptr());
            let c2 = vld1q_f32([0.0, 0.0, h[0], h[1]].as_ptr());
            let c3 = vld1q_f32([0.0, 0.0, 0.0, h[0]].as_ptr());
            let d0 = vld1q_f32([d[0], d[1], d[2], d[3]].as_ptr());
            let d1 = vld1q_f32([0.0, d[0], d[1], d[2]].as_ptr());
            let mut acc = vmulq_n_f32(c0, x[0]);
            acc = vfmaq_n_f32(acc, c1, x[1]);
            acc = vfmaq_n_f32(acc, c2, x[2]);
            acc = vfmaq_n_f32(acc, c3, x[3]);
            acc = vfmaq_n_f32(acc, d0, z1);
            acc = vfmaq_n_f32(acc, d1, z2);
            vst1q_f32(y.as_mut_ptr(), acc);
        }
        #[cfg(not(target_arch = "aarch64"))]
        {
            let [z1, z2] = self.z;
            for (i, out) in y.iter_mut().enumerate().take(4) {
                let i = i as isize;
                *out = Self::chain(&[
                    (self.h(i), x[0]),
                    (self.h(i - 1), x[1]),
                    (self.h(i - 2), x[2]),
                    (self.h(i - 3), x[3]),
                    (self.d(i), z1),
                    (self.d(i - 1), z2),
                ]);
            }
        }
    }

    #[cfg(not(target_arch = "aarch64"))]
    #[inline]
    fn group8(&self, x: &[f32; 8], y: &mut [f32]) {
        let [z1, z2] = self.z;
        self.group4(&[x[0], x[1], x[2], x[3]], &mut y[..4]);
        for i in 4..8isize {
            let first = Self::chain(&[
                (self.h(i), x[0]),
                (self.h(i - 1), x[1]),
                (self.h(i - 2), x[2]),
                (self.h(i - 3), x[3]),
                (self.d(i), z1),
            ]);
            let second = Self::chain(&[
                (self.h(i - 4), x[4]),
                (self.d(i - 1), z2),
                (self.h(i - 5), x[5]),
                (self.h(i - 6), x[6]),
                (self.h(i - 7), x[7]),
            ]);
            y[i as usize] = first + second;
        }
    }

    /// The transposed state after a group, from its last two inputs and
    /// outputs (Float32; the zero terms are kept for signed-zero parity).
    fn publish(&mut self, x: (f32, f32), y: (f32, f32)) {
        let [_, b1, b2] = self.b;
        let [a1, a2] = self.a;
        let mut n1 = b2 * x.0;
        let mut n2 = 0.0 * x.0;
        n1 = libm::fmaf(b1, x.1, n1);
        n2 = libm::fmaf(b2, x.1, n2);
        n1 = libm::fmaf(-a2, y.0, n1);
        n2 = libm::fmaf(-0.0, y.0, n2);
        n1 = libm::fmaf(-a1, y.1, n1);
        n2 = libm::fmaf(-a2, y.1, n2);
        self.z = [n1, n2];
    }

    /// Filters one call's frames in place.
    fn run(&mut self, buf: &mut [f32]) {
        let n = buf.len();
        if n == 0 {
            return;
        }
        let (old_x1, old_y1) = (self.history[1], self.history[3]);
        let (mut last_x, mut prev_x) = (0.0f32, 0.0f32);
        let mut at = 0;
        #[cfg(target_arch = "aarch64")]
        if n >= 8 {
            // Hoist the 12 coefficient vectors once for all 8-frame groups.
            // SAFETY: NEON is mandatory on aarch64; `at + 8 <= n` throughout.
            unsafe {
                use core::arch::aarch64::*;
                let h = self.h;
                let d = self.d;
                let [_, b1, b2] = self.b;
                let [a1, a2] = self.a;
                let h03 = vld1q_f32([h[0], h[1], h[2], h[3]].as_ptr());
                let h12 = vld1q_f32([0.0, h[0], h[1], h[2]].as_ptr());
                let h21 = vld1q_f32([0.0, 0.0, h[0], h[1]].as_ptr());
                let h30 = vld1q_f32([0.0, 0.0, 0.0, h[0]].as_ptr());
                let d03 = vld1q_f32([d[0], d[1], d[2], d[3]].as_ptr());
                let d12 = vld1q_f32([0.0, d[0], d[1], d[2]].as_ptr());
                let h47 = vld1q_f32(h.as_ptr().add(4));
                let h36 = vld1q_f32(h.as_ptr().add(3));
                let h25 = vld1q_f32(h.as_ptr().add(2));
                let h14 = vld1q_f32(h.as_ptr().add(1));
                let d47 = vld1q_f32(d.as_ptr().add(4));
                let d36 = vld1q_f32(d.as_ptr().add(3));
                let [mut z1, mut z2] = self.z;
                let p = buf.as_mut_ptr();
                while n - at >= 8 {
                    let x0 = *p.add(at);
                    let x1 = *p.add(at + 1);
                    let x2 = *p.add(at + 2);
                    let x3 = *p.add(at + 3);
                    let x4 = *p.add(at + 4);
                    let x5 = *p.add(at + 5);
                    let x6 = *p.add(at + 6);
                    let x7 = *p.add(at + 7);

                    let mut lo = vmulq_n_f32(h03, x0);
                    lo = vfmaq_n_f32(lo, h12, x1);
                    lo = vfmaq_n_f32(lo, h21, x2);
                    lo = vfmaq_n_f32(lo, h30, x3);
                    lo = vfmaq_n_f32(lo, d03, z1);
                    lo = vfmaq_n_f32(lo, d12, z2);
                    vst1q_f32(p.add(at), lo);

                    let mut first = vmulq_n_f32(h47, x0);
                    first = vfmaq_n_f32(first, h36, x1);
                    first = vfmaq_n_f32(first, h25, x2);
                    first = vfmaq_n_f32(first, h14, x3);
                    first = vfmaq_n_f32(first, d47, z1);

                    let mut second = vmulq_n_f32(h03, x4);
                    second = vfmaq_n_f32(second, d36, z2);
                    second = vfmaq_n_f32(second, h12, x5);
                    second = vfmaq_n_f32(second, h21, x6);
                    second = vfmaq_n_f32(second, h30, x7);

                    let hi = vaddq_f32(first, second);
                    vst1q_f32(p.add(at + 4), hi);

                    let y6 = vgetq_lane_f32::<2>(hi);
                    let y7 = vgetq_lane_f32::<3>(hi);
                    let mut n1 = b2 * x6;
                    let mut n2 = 0.0 * x6;
                    n1 = libm::fmaf(b1, x7, n1);
                    n2 = libm::fmaf(b2, x7, n2);
                    n1 = libm::fmaf(-a2, y6, n1);
                    n2 = libm::fmaf(-0.0, y6, n2);
                    n1 = libm::fmaf(-a1, y7, n1);
                    n2 = libm::fmaf(-a2, y7, n2);
                    z1 = n1;
                    z2 = n2;
                    prev_x = x6;
                    last_x = x7;
                    at += 8;
                }
                self.z = [z1, z2];
            }
        }
        #[cfg(not(target_arch = "aarch64"))]
        while n - at >= 8 {
            let mut x = [0.0f32; 8];
            x.copy_from_slice(&buf[at..at + 8]);
            self.group8(&x, &mut buf[at..at + 8]);
            self.publish((x[6], x[7]), (buf[at + 6], buf[at + 7]));
            (prev_x, last_x) = (x[6], x[7]);
            at += 8;
        }
        if n - at >= 4 {
            let mut x = [0.0f32; 4];
            x.copy_from_slice(&buf[at..at + 4]);
            self.group4(&x, &mut buf[at..at + 4]);
            self.publish((x[2], x[3]), (buf[at + 2], buf[at + 3]));
            (prev_x, last_x) = (x[2], x[3]);
            at += 4;
        }
        let [b0, b1, b2] = self.b;
        let [a1, a2] = self.a;
        while at < n {
            let x = buf[at];
            let [z1, z2] = self.z;
            let y = libm::fmaf(b0, x, z1);
            let t = libm::fmaf(b1, x, z2);
            let next1 = libm::fmaf(-a1, y, t);
            let p = (-a2) * y;
            let next2 = libm::fmaf(b2, x, p);
            self.z = [next1, next2];
            buf[at] = y;
            (prev_x, last_x) = (last_x, x);
            at += 1;
        }
        self.history = if n == 1 { [old_x1, last_x, old_y1, buf[0]] } else { [prev_x, last_x, buf[n - 2], buf[n - 1]] };
    }
}

/// The running pre-stage: transposed direct form II, f64 state.
pub struct PreStage {
    params: Params,
    state: [[[f64; 2]; MAX_SECTIONS]; MAX_CHANNELS],
    dynamics: Option<DynRun>,
    /// Each box's run state (filters and detectors for every channel) is
    /// allocated once here, never in the real-time path.
    boxes: [Option<alloc::boxed::Box<mstk::Run>>; MAX_BOXES],
    dynamic: [Option<DynamicRun>; MAX_DYNAMIC_FILTERS],
}

impl PreStage {
    /// At 48 kHz; see [`PreStage::with_rate`].
    pub fn new(params: Params) -> PreStage {
        PreStage::with_rate(params, 48_000.0)
    }

    /// `fs`: the rate the parameters were checked for (the dynamics'
    /// filters are built for it).
    pub fn with_rate(params: Params, fs: f64) -> PreStage {
        let dynamics = params.dynamics.as_ref().map(|d| DynRun::new(d, fs));
        let boxes = core::array::from_fn(|k| {
            (k < params.box_count.min(MAX_BOXES))
                .then(|| alloc::boxed::Box::new(mstk::Run::new(&params.boxes[k].params, fs, params.channels)))
        });
        let dynamic = core::array::from_fn(|k| {
            (k < params.dynamic_count.min(MAX_DYNAMIC_FILTERS)).then(|| DynamicRun::new(&params.dynamic[k].params, fs))
        });
        PreStage { params, state: [[[0.0; 2]; MAX_SECTIONS]; MAX_CHANNELS], dynamics, boxes, dynamic }
    }

    pub fn params(&self) -> &Params {
        &self.params
    }

    /// Replaces one channel's coefficients without touching its history.
    /// The caller must supply a checked channel. This is bounded and does
    /// not allocate, so graph-parameter updates may use it in real time.
    pub(crate) fn set_channel(&mut self, c: usize, channel: Channel) {
        if c < self.params.channels {
            self.params.channel[c] = channel;
        }
    }

    pub(crate) fn channel_mut(&mut self, c: usize) -> Option<&mut Channel> {
        (c < self.params.channels).then(|| &mut self.params.channel[c])
    }

    /// Carries a running shelf's state over a change of its real root's form
    /// from `from` to `to`, so that the output does not step. Call it once
    /// the new coefficients are in place; `at` is the shelf's first section in
    /// channel `c`. `R` with state `s` goes on exactly as `R^2` with state
    /// `(b0 s, b1 s)` (`R`'s numerator) and an empty `1/R`. The other way, `s`
    /// is what the two sections would give next on no input. Does not
    /// allocate.
    pub(crate) fn carry_real_root(&mut self, c: usize, at: usize, from: RealRoot, to: RealRoot) {
        let k = at + to.section;
        if from.section != to.section
            || from.doubled == to.doubled
            || c >= self.params.channels
            || k + 1 >= MAX_SECTIONS
        {
            return;
        }
        let sections = &self.params.channel[c].sections;
        let [root, next] = [self.state[c][k], self.state[c][k + 1]];
        self.state[c][k..k + 2].copy_from_slice(&if to.doubled {
            let inverse = sections[k + 1];
            let s = root[0] + next[0];
            [[s / inverse.b0, s * inverse.a1 / inverse.b0], [0.0; 2]]
        } else {
            // R's b0 from its unit gain at Nyquist: the shelf's flat gain may
            // be folded into this section's numerator
            let r = sections[k];
            let b0 = (1.0 - r.a1) / (1.0 - r.b1 / r.b0);
            [[root[0] / b0 + next[0], 0.0], [0.0; 2]]
        });
    }

    pub(crate) fn set_dynamic_filter(&mut self, index: usize, params: DynamicFilter, fs: f64) {
        if index < self.params.dynamic_count.min(MAX_DYNAMIC_FILTERS) && params.valid(fs) {
            self.params.dynamic[index].params = params;
            if let Some(run) = &mut self.dynamic[index] {
                run.reconfigure(&params, fs);
            } else {
                self.dynamic[index] = Some(DynamicRun::new(&params, fs));
            }
        }
    }

    /// Clears every filter's history and the dynamics' detectors (stream start).
    pub fn reset(&mut self) {
        self.state = [[[0.0; 2]; MAX_SECTIONS]; MAX_CHANNELS];
        if let Some(d) = &mut self.dynamics {
            d.reset();
        }
        for b in self.boxes.iter_mut().flatten() {
            b.reset();
        }
        for d in self.dynamic.iter_mut().flatten() {
            d.reset();
        }
    }

    /// Runs channel `c`'s sections `from..to` in place on `buf`, then `gain`.
    fn run_sections(&mut self, c: usize, from: usize, to: usize, gain: f64, buf: &mut [f32]) {
        let (Some(ch), Some(z)) = (self.params.channel.get(c), self.state.get_mut(c)) else {
            buf.fill(0.0);
            return;
        };
        let to = to.min(ch.count).min(MAX_SECTIONS);
        let from = from.min(to);
        for y in buf.iter_mut() {
            let mut v = if y.is_finite() { y.clamp(-INPUT_BOUND, INPUT_BOUND) as f64 } else { 0.0 };
            for (s, st) in ch.sections[from..to].iter().zip(z[from..to].iter_mut()) {
                let out = s.b0 * v + st[0];
                st[0] = s.b1 * v - s.a1 * out + st[1];
                st[1] = s.b2 * v - s.a2 * out;
                v = out;
            }
            v *= gain;
            if v.is_finite() {
                *y = v as f32;
            } else {
                for st in z[from..to].iter_mut() {
                    *st = [0.0; 2];
                }
                *y = 0.0;
            }
        }
    }

    /// Float-coefficient counterpart of [`Self::run_sections`] for a
    /// ToneMeister box. Its static cascade rounds after every section and
    /// steps each frame as a fused transposed direct form II, the way the
    /// platform's single-precision multichannel biquad steps a setup of two
    /// or more channels (black-box renders of the installed unit: a
    /// 2-channel box's automated peak matches it bit for bit; the unfused
    /// form leaves a rounding floor up to 8 dB louder, e.g. under a 16 kHz
    /// tone through 80-100 Hz sections).
    fn run_sections_float(&mut self, c: usize, from: usize, to: usize, gain: f64, buf: &mut [f32]) {
        let (Some(ch), Some(z)) = (self.params.channel.get(c), self.state.get_mut(c)) else {
            buf.fill(0.0);
            return;
        };
        let to = to.min(ch.count).min(MAX_SECTIONS);
        let from = from.min(to);
        let mut orig = [0.0f32; 64];
        let g = gain as f32;
        let mut at = 0;
        while at < buf.len() {
            let len = 64.min(buf.len() - at);
            let slice = &mut buf[at..at + len];
            orig[..len].copy_from_slice(slice);
            for y in slice.iter_mut() {
                *y = if y.is_finite() { y.clamp(-INPUT_BOUND, INPUT_BOUND) } else { 0.0 };
            }
            let z_before = *z;
            for (s, st) in ch.sections[from..to].iter().zip(z[from..to].iter_mut()) {
                let (b0, b1, b2) = (s.b0 as f32, s.b1 as f32, s.b2 as f32);
                let (na1, na2) = (-(s.a1 as f32), -(s.a2 as f32));
                let (mut z0, mut z1) = (st[0] as f32, st[1] as f32);
                for y in slice.iter_mut() {
                    let v = *y;
                    let out = libm::fmaf(b0, v, z0);
                    z0 = libm::fmaf(na1, out, libm::fmaf(b1, v, z1));
                    z1 = libm::fmaf(na2, out, b2 * v);
                    *y = out;
                }
                *st = [z0 as f64, z1 as f64];
            }
            let mut all_finite = true;
            for y in slice.iter_mut() {
                let v = *y * g;
                *y = v;
                all_finite &= v.is_finite();
            }
            if !all_finite {
                *z = z_before;
                slice.copy_from_slice(&orig[..len]);
                for y in slice.iter_mut() {
                    let mut v = if y.is_finite() { y.clamp(-INPUT_BOUND, INPUT_BOUND) } else { 0.0 };
                    for (s, st) in ch.sections[from..to].iter().zip(z[from..to].iter_mut()) {
                        let (b0, b1, b2, a1, a2) = (s.b0 as f32, s.b1 as f32, s.b2 as f32, s.a1 as f32, s.a2 as f32);
                        let out = libm::fmaf(b0, v, st[0] as f32);
                        let z0 = libm::fmaf(-a1, out, libm::fmaf(b1, v, st[1] as f32));
                        let z1 = libm::fmaf(-a2, out, b2 * v);
                        *st = [z0 as f64, z1 as f64];
                        v = out;
                    }
                    v *= g;
                    if v.is_finite() {
                        *y = v;
                    } else {
                        for st in z[from..to].iter_mut() {
                            *st = [0.0; 2];
                        }
                        *y = 0.0;
                    }
                }
            }
            at += len;
        }
    }

    /// Runs `from[c]..to[c]` and `gain[c]` on up to 4 channels simultaneously
    /// in NEON `float32x4_t` (0 ULP exact vs `run_sections_float`).
    #[cfg(target_arch = "aarch64")]
    fn run_sections_float_4ch(
        &mut self,
        n: usize,
        from: [usize; 4],
        to: [usize; 4],
        gain: [f64; 4],
        bufs: &mut [&mut [f32]],
        frames: usize,
    ) {
        use core::arch::aarch64::*;
        let mut counts = [0usize; 4];
        let mut max_sec = 0usize;
        for c in 0..n {
            let t = to[c].min(self.params.channel[c].count).min(MAX_SECTIONS);
            let f = from[c].min(t);
            counts[c] = t - f;
            max_sec = max_sec.max(counts[c]);
        }
        let len_all = (0..n).map(|c| frames.min(bufs[c].len())).min().unwrap_or(0);
        if len_all == 0 {
            return;
        }
        if max_sec == 0 {
            for c in 0..n {
                let g = gain[c] as f32;
                for v in &mut bufs[c][..len_all] {
                    let s = if v.is_finite() { v.clamp(-INPUT_BOUND, INPUT_BOUND) } else { 0.0 };
                    let y = s * g;
                    *v = if y.is_finite() { y } else { 0.0 };
                }
            }
            return;
        }
        let mut b0s = [[1.0f32; 4]; MAX_SECTIONS];
        let mut b1s = [[0.0f32; 4]; MAX_SECTIONS];
        let mut b2s = [[0.0f32; 4]; MAX_SECTIONS];
        let mut na1s = [[0.0f32; 4]; MAX_SECTIONS];
        let mut na2s = [[0.0f32; 4]; MAX_SECTIONS];
        for s_idx in 0..max_sec {
            for c in 0..n {
                if s_idx < counts[c] {
                    let s = self.params.channel[c].sections[from[c] + s_idx];
                    b0s[s_idx][c] = s.b0 as f32;
                    b1s[s_idx][c] = s.b1 as f32;
                    b2s[s_idx][c] = s.b2 as f32;
                    na1s[s_idx][c] = -(s.a1 as f32);
                    na2s[s_idx][c] = -(s.a2 as f32);
                }
            }
        }
        let gains = [gain[0] as f32, gain[1] as f32, gain[2] as f32, gain[3] as f32];
        const CHUNK: usize = 256;
        let mut work = [[0.0f32; 4]; CHUNK];
        let mut z_before = [[[0.0f64; 2]; MAX_SECTIONS]; 4];
        let mut at = 0;
        while at < len_all {
            let len = CHUNK.min(len_all - at);
            for i in 0..len {
                let mut lane = [0.0f32; 4];
                for c in 0..n {
                    let v = bufs[c][at + i];
                    lane[c] = if v.is_finite() { v.clamp(-INPUT_BOUND, INPUT_BOUND) } else { 0.0 };
                }
                work[i] = lane;
            }
            for c in 0..n {
                let f = from[c];
                let t = f + counts[c];
                z_before[c][f..t].copy_from_slice(&self.state[c][f..t]);
            }
            // SAFETY: NEON is mandatory on aarch64; `s_idx < max_sec <= MAX_SECTIONS`
            // and `i < len <= CHUNK`.
            unsafe {
                let ptr = work.as_mut_ptr().cast::<f32>();
                let mut s_idx = 0;
                while s_idx + 2 < max_sec {
                    let mut z00_a = [0.0f32; 4];
                    let mut z01_a = [0.0f32; 4];
                    let mut z10_a = [0.0f32; 4];
                    let mut z11_a = [0.0f32; 4];
                    let mut z20_a = [0.0f32; 4];
                    let mut z21_a = [0.0f32; 4];
                    for c in 0..n {
                        if s_idx < counts[c] {
                            let st = self.state[c][from[c] + s_idx];
                            z00_a[c] = st[0] as f32;
                            z01_a[c] = st[1] as f32;
                        }
                        if s_idx + 1 < counts[c] {
                            let st = self.state[c][from[c] + s_idx + 1];
                            z10_a[c] = st[0] as f32;
                            z11_a[c] = st[1] as f32;
                        }
                        if s_idx + 2 < counts[c] {
                            let st = self.state[c][from[c] + s_idx + 2];
                            z20_a[c] = st[0] as f32;
                            z21_a[c] = st[1] as f32;
                        }
                    }
                    let vb00 = vld1q_f32(b0s[s_idx].as_ptr());
                    let vb01 = vld1q_f32(b1s[s_idx].as_ptr());
                    let vb02 = vld1q_f32(b2s[s_idx].as_ptr());
                    let vna01 = vld1q_f32(na1s[s_idx].as_ptr());
                    let vna02 = vld1q_f32(na2s[s_idx].as_ptr());
                    let mut vz00 = vld1q_f32(z00_a.as_ptr());
                    let mut vz01 = vld1q_f32(z01_a.as_ptr());

                    let vb10 = vld1q_f32(b0s[s_idx + 1].as_ptr());
                    let vb11 = vld1q_f32(b1s[s_idx + 1].as_ptr());
                    let vb12 = vld1q_f32(b2s[s_idx + 1].as_ptr());
                    let vna11 = vld1q_f32(na1s[s_idx + 1].as_ptr());
                    let vna12 = vld1q_f32(na2s[s_idx + 1].as_ptr());
                    let mut vz10 = vld1q_f32(z10_a.as_ptr());
                    let mut vz11 = vld1q_f32(z11_a.as_ptr());

                    let vb20 = vld1q_f32(b0s[s_idx + 2].as_ptr());
                    let vb21 = vld1q_f32(b1s[s_idx + 2].as_ptr());
                    let vb22 = vld1q_f32(b2s[s_idx + 2].as_ptr());
                    let vna21 = vld1q_f32(na1s[s_idx + 2].as_ptr());
                    let vna22 = vld1q_f32(na2s[s_idx + 2].as_ptr());
                    let mut vz20 = vld1q_f32(z20_a.as_ptr());
                    let mut vz21 = vld1q_f32(z21_a.as_ptr());

                    for i in 0..len {
                        let p = ptr.add(4 * i);
                        let v = vld1q_f32(p);
                        let o0 = vfmaq_f32(vz00, vb00, v);
                        vz00 = vfmaq_f32(vfmaq_f32(vz01, vb01, v), vna01, o0);
                        vz01 = vfmaq_f32(vmulq_f32(vb02, v), vna02, o0);

                        let o1 = vfmaq_f32(vz10, vb10, o0);
                        vz10 = vfmaq_f32(vfmaq_f32(vz11, vb11, o0), vna11, o1);
                        vz11 = vfmaq_f32(vmulq_f32(vb12, o0), vna12, o1);

                        let o2 = vfmaq_f32(vz20, vb20, o1);
                        vz20 = vfmaq_f32(vfmaq_f32(vz21, vb21, o1), vna21, o2);
                        vz21 = vfmaq_f32(vmulq_f32(vb22, o1), vna22, o2);
                        vst1q_f32(p, o2);
                    }
                    vst1q_f32(z00_a.as_mut_ptr(), vz00);
                    vst1q_f32(z01_a.as_mut_ptr(), vz01);
                    vst1q_f32(z10_a.as_mut_ptr(), vz10);
                    vst1q_f32(z11_a.as_mut_ptr(), vz11);
                    vst1q_f32(z20_a.as_mut_ptr(), vz20);
                    vst1q_f32(z21_a.as_mut_ptr(), vz21);
                    for c in 0..n {
                        if s_idx < counts[c] {
                            self.state[c][from[c] + s_idx] = [z00_a[c] as f64, z01_a[c] as f64];
                        }
                        if s_idx + 1 < counts[c] {
                            self.state[c][from[c] + s_idx + 1] = [z10_a[c] as f64, z11_a[c] as f64];
                        }
                        if s_idx + 2 < counts[c] {
                            self.state[c][from[c] + s_idx + 2] = [z20_a[c] as f64, z21_a[c] as f64];
                        }
                    }
                    s_idx += 3;
                }
                while s_idx + 1 < max_sec {
                    let mut z00_a = [0.0f32; 4];
                    let mut z01_a = [0.0f32; 4];
                    let mut z10_a = [0.0f32; 4];
                    let mut z11_a = [0.0f32; 4];
                    for c in 0..n {
                        if s_idx < counts[c] {
                            let st = self.state[c][from[c] + s_idx];
                            z00_a[c] = st[0] as f32;
                            z01_a[c] = st[1] as f32;
                        }
                        if s_idx + 1 < counts[c] {
                            let st = self.state[c][from[c] + s_idx + 1];
                            z10_a[c] = st[0] as f32;
                            z11_a[c] = st[1] as f32;
                        }
                    }
                    let vb00 = vld1q_f32(b0s[s_idx].as_ptr());
                    let vb01 = vld1q_f32(b1s[s_idx].as_ptr());
                    let vb02 = vld1q_f32(b2s[s_idx].as_ptr());
                    let vna01 = vld1q_f32(na1s[s_idx].as_ptr());
                    let vna02 = vld1q_f32(na2s[s_idx].as_ptr());
                    let mut vz00 = vld1q_f32(z00_a.as_ptr());
                    let mut vz01 = vld1q_f32(z01_a.as_ptr());

                    let vb10 = vld1q_f32(b0s[s_idx + 1].as_ptr());
                    let vb11 = vld1q_f32(b1s[s_idx + 1].as_ptr());
                    let vb12 = vld1q_f32(b2s[s_idx + 1].as_ptr());
                    let vna11 = vld1q_f32(na1s[s_idx + 1].as_ptr());
                    let vna12 = vld1q_f32(na2s[s_idx + 1].as_ptr());
                    let mut vz10 = vld1q_f32(z10_a.as_ptr());
                    let mut vz11 = vld1q_f32(z11_a.as_ptr());

                    for i in 0..len {
                        let p = ptr.add(4 * i);
                        let v = vld1q_f32(p);
                        let o0 = vfmaq_f32(vz00, vb00, v);
                        vz00 = vfmaq_f32(vfmaq_f32(vz01, vb01, v), vna01, o0);
                        vz01 = vfmaq_f32(vmulq_f32(vb02, v), vna02, o0);

                        let o1 = vfmaq_f32(vz10, vb10, o0);
                        vz10 = vfmaq_f32(vfmaq_f32(vz11, vb11, o0), vna11, o1);
                        vz11 = vfmaq_f32(vmulq_f32(vb12, o0), vna12, o1);
                        vst1q_f32(p, o1);
                    }
                    vst1q_f32(z00_a.as_mut_ptr(), vz00);
                    vst1q_f32(z01_a.as_mut_ptr(), vz01);
                    vst1q_f32(z10_a.as_mut_ptr(), vz10);
                    vst1q_f32(z11_a.as_mut_ptr(), vz11);
                    for c in 0..n {
                        if s_idx < counts[c] {
                            self.state[c][from[c] + s_idx] = [z00_a[c] as f64, z01_a[c] as f64];
                        }
                        if s_idx + 1 < counts[c] {
                            self.state[c][from[c] + s_idx + 1] = [z10_a[c] as f64, z11_a[c] as f64];
                        }
                    }
                    s_idx += 2;
                }
                if s_idx < max_sec {
                    let mut z0_a = [0.0f32; 4];
                    let mut z1_a = [0.0f32; 4];
                    for c in 0..n {
                        if s_idx < counts[c] {
                            let st = self.state[c][from[c] + s_idx];
                            z0_a[c] = st[0] as f32;
                            z1_a[c] = st[1] as f32;
                        }
                    }
                    let vb0 = vld1q_f32(b0s[s_idx].as_ptr());
                    let vb1 = vld1q_f32(b1s[s_idx].as_ptr());
                    let vb2 = vld1q_f32(b2s[s_idx].as_ptr());
                    let vna1 = vld1q_f32(na1s[s_idx].as_ptr());
                    let vna2 = vld1q_f32(na2s[s_idx].as_ptr());
                    let mut vz0 = vld1q_f32(z0_a.as_ptr());
                    let mut vz1 = vld1q_f32(z1_a.as_ptr());
                    for i in 0..len {
                        let p = ptr.add(4 * i);
                        let v = vld1q_f32(p);
                        let o = vfmaq_f32(vz0, vb0, v);
                        vz0 = vfmaq_f32(vfmaq_f32(vz1, vb1, v), vna1, o);
                        vz1 = vfmaq_f32(vmulq_f32(vb2, v), vna2, o);
                        vst1q_f32(p, o);
                    }
                    vst1q_f32(z0_a.as_mut_ptr(), vz0);
                    vst1q_f32(z1_a.as_mut_ptr(), vz1);
                    for c in 0..n {
                        if s_idx < counts[c] {
                            self.state[c][from[c] + s_idx] = [z0_a[c] as f64, z1_a[c] as f64];
                        }
                    }
                }
            }
            let mut non_finite = [false; 4];
            for &w in work.iter().take(len) {
                for c in 0..n {
                    let v = w[c] * gains[c];
                    if !v.is_finite() {
                        non_finite[c] = true;
                    }
                }
            }
            for c in 0..n {
                if non_finite[c] {
                    let f = from[c];
                    let t = f + counts[c];
                    self.state[c][f..t].copy_from_slice(&z_before[c][f..t]);
                    self.run_sections_float(c, from[c], to[c], gain[c], &mut bufs[c][at..at + len]);
                } else {
                    let g = gains[c];
                    let out = &mut bufs[c][at..at + len];
                    for i in 0..len {
                        out[i] = work[i][c] * g;
                    }
                }
            }
            at += len;
        }
    }

    /// The whole pre-stage in place on every channel (`bufs[c]` holds
    /// channel `c`'s input and gets its output): each channel's sections
    /// and gains up to the first box, the box (linked), the next sections,
    /// and so on, then the channel's own gain; the dynamics block, if any,
    /// last. Channels the pre-stage does not have are muted. Real time.
    pub fn process_block(&mut self, bufs: &mut [&mut [f32]], frames: usize) {
        let n = bufs.len().min(MAX_CHANNELS);
        for (c, b) in bufs.iter_mut().enumerate().take(n) {
            if c >= self.params.channels {
                b.fill(0.0);
            }
        }
        let n = n.min(self.params.channels);
        let count = self.params.box_count.min(MAX_BOXES);
        let mut from = [0usize; MAX_CHANNELS];
        let mut dynamic_index = 0usize;
        for k in 0..=count {
            while dynamic_index < self.params.dynamic_count.min(MAX_DYNAMIC_FILTERS)
                && self.params.dynamic[dynamic_index].before_box == k
            {
                let at = self.params.dynamic[dynamic_index];
                for c in 0..n {
                    let len = frames.min(bufs[c].len());
                    self.run_sections(c, from[c], at.split[c], 1.0, &mut bufs[c][..len]);
                    from[c] = at.split[c];
                }
                if let Some(run) = &mut self.dynamic[dynamic_index] {
                    run.process(&at, &mut bufs[..n], frames);
                }
                dynamic_index += 1;
            }
            for c in 0..n {
                let len = frames.min(bufs[c].len());
                let (to, gain) = if k < count {
                    (self.params.boxes[k].split[c], self.params.boxes[k].gain[c])
                } else {
                    (self.params.channel[c].count, self.params.channel[c].gain)
                };
                self.run_sections(c, from[c], to, gain, &mut bufs[c][..len]);
                from[c] = to;
            }
            if k < count {
                if let Some(run) = &mut self.boxes[k] {
                    run.process(&mut bufs[..n], frames);
                }
            }
        }
        if let Some(d) = &mut self.dynamics {
            d.process(&mut bufs[..n], frames);
        }
    }

    /// [`Self::process_block`] with the installed Tone box's float static
    /// cascade. Dynamic slots remain linked and ordered across channels.
    pub(crate) fn process_block_float(&mut self, bufs: &mut [&mut [f32]], frames: usize) {
        let n = bufs.len().min(MAX_CHANNELS);
        for (c, b) in bufs.iter_mut().enumerate().take(n) {
            if c >= self.params.channels {
                b.fill(0.0);
            }
        }
        let n = n.min(self.params.channels);
        let count = self.params.box_count.min(MAX_BOXES);
        let mut from = [0usize; MAX_CHANNELS];
        let mut dynamic_index = 0usize;
        for k in 0..=count {
            while dynamic_index < self.params.dynamic_count.min(MAX_DYNAMIC_FILTERS)
                && self.params.dynamic[dynamic_index].before_box == k
            {
                let at = self.params.dynamic[dynamic_index];
                #[cfg(target_arch = "aarch64")]
                if (2..=4).contains(&n) {
                    let mut f4 = [0usize; 4];
                    let mut t4 = [0usize; 4];
                    f4[..n].copy_from_slice(&from[..n]);
                    t4[..n].copy_from_slice(&at.split[..n]);
                    from[..n].copy_from_slice(&at.split[..n]);
                    self.run_sections_float_4ch(n, f4, t4, [1.0; 4], &mut bufs[..n], frames);
                } else {
                    for c in 0..n {
                        let len = frames.min(bufs[c].len());
                        self.run_sections_float(c, from[c], at.split[c], 1.0, &mut bufs[c][..len]);
                        from[c] = at.split[c];
                    }
                }
                #[cfg(not(target_arch = "aarch64"))]
                for c in 0..n {
                    let len = frames.min(bufs[c].len());
                    self.run_sections_float(c, from[c], at.split[c], 1.0, &mut bufs[c][..len]);
                    from[c] = at.split[c];
                }
                if let Some(run) = &mut self.dynamic[dynamic_index] {
                    run.process(&at, &mut bufs[..n], frames);
                }
                dynamic_index += 1;
            }
            #[cfg(target_arch = "aarch64")]
            if (2..=4).contains(&n) {
                let mut f4 = [0usize; 4];
                let mut t4 = [0usize; 4];
                let mut g4 = [1.0f64; 4];
                for c in 0..n {
                    let (to, gain) = if k < count {
                        (self.params.boxes[k].split[c], self.params.boxes[k].gain[c])
                    } else {
                        (self.params.channel[c].count, self.params.channel[c].gain)
                    };
                    f4[c] = from[c];
                    t4[c] = to;
                    g4[c] = gain;
                    from[c] = to;
                }
                self.run_sections_float_4ch(n, f4, t4, g4, &mut bufs[..n], frames);
            } else {
                for c in 0..n {
                    let len = frames.min(bufs[c].len());
                    let (to, gain) = if k < count {
                        (self.params.boxes[k].split[c], self.params.boxes[k].gain[c])
                    } else {
                        (self.params.channel[c].count, self.params.channel[c].gain)
                    };
                    self.run_sections_float(c, from[c], to, gain, &mut bufs[c][..len]);
                    from[c] = to;
                }
            }
            #[cfg(not(target_arch = "aarch64"))]
            for c in 0..n {
                let len = frames.min(bufs[c].len());
                let (to, gain) = if k < count {
                    (self.params.boxes[k].split[c], self.params.boxes[k].gain[c])
                } else {
                    (self.params.channel[c].count, self.params.channel[c].gain)
                };
                self.run_sections_float(c, from[c], to, gain, &mut bufs[c][..len]);
                from[c] = to;
            }
            if k < count {
                if let Some(run) = &mut self.boxes[k] {
                    run.process(&mut bufs[..n], frames);
                }
            }
        }
        if let Some(d) = &mut self.dynamics {
            d.process(&mut bufs[..n], frames);
        }
    }

    /// Runs the dynamics on every channel at once (after [`PreStage::process`]
    /// has filtered each into `bufs`), in place. No dynamics: unchanged.
    /// Real time.
    pub fn process_dynamics(&mut self, bufs: &mut [&mut [f32]], frames: usize) {
        if let Some(d) = &mut self.dynamics {
            d.process(bufs, frames);
        }
    }

    /// Filters channel `c` from `input` into `output` (equal lengths; the
    /// shorter decides). A channel the pre-stage does not have is muted.
    /// Real time: no allocation, no locks, no panics.
    pub fn process(&mut self, c: usize, input: &[f32], output: &mut [f32]) {
        let (Some(ch), Some(z)) = (self.params.channel.get(c), self.state.get_mut(c)) else {
            output.fill(0.0);
            return;
        };
        if c >= self.params.channels {
            output.fill(0.0);
            return;
        }
        let secs = &ch.sections[..ch.count.min(MAX_SECTIONS)];
        for (x, y) in input.iter().zip(output.iter_mut()) {
            let mut v = if x.is_finite() { x.clamp(-INPUT_BOUND, INPUT_BOUND) as f64 } else { 0.0 };
            for (s, st) in secs.iter().zip(z.iter_mut()) {
                let out = s.b0 * v + st[0];
                st[0] = s.b1 * v - s.a1 * out + st[1];
                st[1] = s.b2 * v - s.a2 * out;
                v = out;
            }
            v *= ch.gain;
            if v.is_finite() {
                *y = v as f32;
            } else {
                // never reached with stable sections and bounded input;
                // a poisoned history is cleared rather than kept
                *z = [[0.0; 2]; MAX_SECTIONS];
                *y = 0.0;
            }
        }
    }

    /// The filter-only float path used by a ToneMeister box. The installed
    /// box runs its biquad cascade in float, whose rounding is observable
    /// when many low-frequency sections are cascaded; each frame steps as
    /// in [`Self::run_sections_float`]. The protection pre-stage
    /// deliberately keeps the f64 path above.
    #[allow(dead_code)]
    pub(crate) fn process_float(&mut self, c: usize, input: &[f32], output: &mut [f32]) {
        let len = input.len().min(output.len());
        if c >= self.params.channels || self.params.channel.get(c).is_none() {
            output.fill(0.0);
            return;
        }
        output[..len].copy_from_slice(&input[..len]);
        let count = self.params.channel[c].count;
        let gain = self.params.channel[c].gain;
        self.run_sections_float(c, 0, count, gain, &mut output[..len]);
    }

    /// Filter-only float path across all channels in parallel (uses NEON
    /// 4-channel vectorization on aarch64 for 2..=4 channels).
    pub(crate) fn process_float_multi(&mut self, bufs: &mut [&mut [f32]], frames: usize) {
        let n = bufs.len().min(MAX_CHANNELS);
        for (c, b) in bufs.iter_mut().enumerate().take(n) {
            if c >= self.params.channels {
                b.fill(0.0);
            }
        }
        let n = n.min(self.params.channels);
        #[cfg(target_arch = "aarch64")]
        if (2..=4).contains(&n) {
            let mut to = [0usize; 4];
            let mut gain = [1.0f64; 4];
            for c in 0..n {
                to[c] = self.params.channel[c].count;
                gain[c] = self.params.channel[c].gain;
            }
            self.run_sections_float_4ch(n, [0; 4], to, gain, &mut bufs[..n], frames);
            return;
        }
        for (c, buf) in bufs.iter_mut().enumerate().take(n) {
            let len = frames.min(buf.len());
            let count = self.params.channel[c].count;
            let gain = self.params.channel[c].gain;
            self.run_sections_float(c, 0, count, gain, &mut buf[..len]);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn type_17_shelf_keeps_its_zero_and_moves_its_pole_with_the_gain() {
        // Synthetic corner, not any Mac's.
        let (zero_hz, fs) = (720.0, 48_000.0);
        for g in [0.5, 1.0, 1.5, 3.0] {
            let carrier = DynamicRun::moving_shelf_carrier(zero_hz, g, fs).unwrap();
            // The carrier's corner sits at zero / g (prewarped, so exact).
            let at_corner = carrier.magnitude(zero_hz / g, fs);
            assert!((at_corner - core::f64::consts::FRAC_1_SQRT_2).abs() < 1e-12, "{g} {at_corner}");
            // dry + (g - 1) * carrier: gain g at DC, unity at Nyquist.
            let dc = 1.0 + (g - 1.0) * carrier.magnitude(0.0, fs);
            assert!((dc - g).abs() < 1e-12, "{g} {dc}");
        }
        assert!(DynamicRun::moving_shelf_carrier(zero_hz, 0.0, fs).is_none());
        assert!(DynamicRun::moving_shelf_carrier(zero_hz, 0.01, fs).is_none());
    }

    fn hp2(f0: f64, fs: f64) -> Section {
        // Butterworth high-pass, bilinear with prewarping
        let k = libm::tan(core::f64::consts::PI * f0 / fs);
        let q = core::f64::consts::SQRT_2;
        let n = 1.0 + q * k + k * k;
        Section { b0: 1.0 / n, b1: -2.0 / n, b2: 1.0 / n, a1: 2.0 * (k * k - 1.0) / n, a2: (1.0 - q * k + k * k) / n }
    }

    fn params(ch0: &[Section], gain: f64) -> Params {
        let mut p = Params::identity(2);
        p.flags = FLAG_FROM_TUNING;
        p.channel[0].count = ch0.len();
        p.channel[0].sections[..ch0.len()].copy_from_slice(ch0);
        p.channel[0].gain = gain;
        p
    }

    #[test]
    fn roundtrip_and_checks() {
        let p = params(&[hp2(1000.0, 48_000.0), hp2(1000.0, 48_000.0)], 0.5);
        let b = p.encode();
        assert_eq!(Params::decode(&b, 2, 48_000.0).unwrap(), p);
        assert_eq!(Params::decode(&b, 3, 48_000.0), Err(BlobError::Channels));
        let mut bad = b.clone();
        *bad.last_mut().unwrap() ^= 1;
        assert_eq!(Params::decode(&bad, 2, 48_000.0), Err(BlobError::Crc));
        // a gain above unity is refused, as is an unstable section
        let loud = params(&[hp2(1000.0, 48_000.0)], 1.5).encode();
        assert_eq!(Params::decode(&loud, 2, 48_000.0), Err(BlobError::Unstable));
        let wild = params(&[Section { b0: 1.0, b1: 0.0, b2: 0.0, a1: 0.0, a2: 1.0 }], 1.0).encode();
        assert_eq!(Params::decode(&wild, 2, 48_000.0), Err(BlobError::Unstable));
    }

    #[test]
    fn high_pass_takes_low_frequencies_away() {
        let fs = 48_000.0;
        let mut s = PreStage::new(params(&[hp2(1000.0, fs), hp2(1000.0, fs)], 1.0));
        let n = 48_000;
        let x: std::vec::Vec<f32> =
            (0..n).map(|i| libm::sin(2.0 * core::f64::consts::PI * 100.0 * i as f64 / fs) as f32).collect();
        let mut y = std::vec![0.0f32; n];
        s.process(0, &x, &mut y);
        let peak = y[n / 2..].iter().fold(0.0f32, |m, v| m.max(v.abs()));
        // fourth-order Butterworth at a decade below its corner: -80 dB
        assert!(peak < 1.2e-4 && peak > 0.8e-4, "{peak}");
        // channel 1 has no sections: passes unchanged
        s.process(1, &x, &mut y);
        assert_eq!(x, y);
        // a channel the pre-stage does not have is muted
        s.process(5, &x, &mut y);
        assert!(y.iter().all(|v| *v == 0.0));
    }

    #[test]
    fn tone_float_cascade_steps_fused() {
        // Synthetic section, not any Mac's: a 0 dB 100 Hz peak's poles.
        let s = Section { b0: 1.000_01, b1: -1.998_7, b2: 0.998_72, a1: -1.998_7, a2: 0.998_73 };
        let mut stage = PreStage::new(params(&[s], 1.0));
        let x: std::vec::Vec<f32> = (0..256).map(|i| (0.37 * i as f32).sin() * 0.5).collect();
        let mut y = std::vec![0.0f32; x.len()];
        stage.process_float(0, &x, &mut y);
        let (b0, b1, b2, a1, a2) = (s.b0 as f32, s.b1 as f32, s.b2 as f32, s.a1 as f32, s.a2 as f32);
        let (mut z1, mut z2) = (0.0f32, 0.0f32);
        for (v, out) in x.iter().zip(&y) {
            let o = libm::fmaf(b0, *v, z1);
            z1 = libm::fmaf(-a1, o, libm::fmaf(b1, *v, z2));
            z2 = libm::fmaf(-a2, o, b2 * v);
            assert_eq!(o.to_bits(), out.to_bits());
        }
    }

    fn dyn_params() -> Params {
        let mut p = Params::identity(2);
        p.flags = FLAG_FROM_TUNING | FLAG_DYNAMICS;
        let b = |t: f64, r: f64, rng: f64, mk: f64| Band {
            threshold_db: t,
            ratio: r,
            range_db: rng,
            makeup_db: mk,
            mode: BandMode::Compress,
        };
        p.dynamics = Some(Dynamics {
            crossover_hz: [200.0, 1500.0, 8000.0],
            input_gain_db: -12.0,
            output_gain_db: 14.0,
            release_s: 0.05,
            band: [
                b(-30.0, 4.0, -20.0, 2.0),
                b(-25.0, 2.5, -18.0, 0.0),
                b(-15.0, 1.8, -18.0, 0.0),
                b(-14.0, 1.5, -16.0, 0.0),
            ],
        });
        p
    }

    fn tone(f: f64, a: f64, n: usize) -> std::vec::Vec<f32> {
        (0..n).map(|i| (a * libm::sin(2.0 * core::f64::consts::PI * f * i as f64 / 48_000.0)) as f32).collect()
    }

    fn run_dyn(p: &Params, x: &[f32]) -> std::vec::Vec<f32> {
        let mut s = PreStage::with_rate(p.clone(), 48_000.0);
        let mut a = x.to_vec();
        let mut b = x.to_vec();
        for k in (0..x.len()).step_by(512) {
            let e = (k + 512).min(x.len());
            let mut bufs: [&mut [f32]; 2] = [&mut a[k..e], &mut b[k..e]];
            s.process_dynamics(&mut bufs, e - k);
        }
        a
    }

    fn level(y: &[f32], f: f64) -> f64 {
        let n = y.len() / 2;
        let (mut re, mut im) = (0.0, 0.0);
        for (i, v) in y[n..].iter().enumerate() {
            let w = 2.0 * core::f64::consts::PI * f * (i + n) as f64 / 48_000.0;
            re += *v as f64 * libm::cos(w);
            im += *v as f64 * libm::sin(w);
        }
        20.0 * libm::log10(2.0 * libm::sqrt(re * re + im * im) / n as f64)
    }

    #[test]
    fn dynamics_roundtrip_and_refusals() {
        let p = dyn_params();
        let b = p.encode();
        let d = Params::decode(&b, 2, 48_000.0).unwrap();
        assert_eq!(d, p);
        let mut bad = p.clone();
        bad.dynamics.as_mut().unwrap().crossover_hz = [2000.0, 1500.0, 8000.0];
        assert_eq!(Params::decode(&bad.encode(), 2, 48_000.0), Err(BlobError::Unstable));
        let mut bad = p.clone();
        bad.dynamics.as_mut().unwrap().band[0].ratio = 0.5;
        assert_eq!(Params::decode(&bad.encode(), 2, 48_000.0), Err(BlobError::Unstable));
    }

    #[test]
    fn dynamics_carry_the_units_gain_and_reduce_at_full_scale() {
        let p = dyn_params();
        let n = 24_000;
        // quiet: the unit's own small-signal gain, input + output + the band's
        // makeup (bands sum in phase), never more than the largest of them
        let d = p.dynamics.unwrap();
        let net = d.input_gain_db + d.output_gain_db;
        for (f, band) in [(30.0, 0), (50.0, 0), (500.0, 1), (3500.0, 2), (16_000.0, 3)] {
            let y = run_dyn(&p, &tone(f, 1e-3, n));
            let g = level(&y, f) - 20.0 * libm::log10(1e-3);
            let want = net + d.band[band].makeup_db;
            assert!((g - want).abs() < 0.1, "{f} Hz: {g} dB, want {want}");
        }
        let top = net + d.band.iter().map(|b| b.makeup_db).fold(f64::NEG_INFINITY, f64::max);
        for f in [200.0, 1500.0, 8000.0] {
            let y = run_dyn(&p, &tone(f, 1e-3, n));
            let g = level(&y, f) - 20.0 * libm::log10(1e-3);
            assert!(g <= top + 0.01 && g > net - 0.5, "{f} Hz: {g} dB");
        }
        // full scale in band 0: the hard-knee curve, from the band level
        let y = run_dyn(&p, &tone(80.0, 1.0, n));
        let lvl = d.input_gain_db; // band 0 carries the whole 80 Hz tone (to within 0.1 dB)
        let gr = ((1.0 / 4.0 - 1.0) * (lvl - (-30.0))).max(-20.0);
        let want = d.input_gain_db + d.output_gain_db + 2.0 + gr;
        // within 1 dB: the held power droops between the tone's peaks with
        // the release, so the mean reduction is a little under the curve's
        assert!((level(&y, 80.0) - want).abs() < 1.0, "{} vs {want}", level(&y, 80.0));
        // a muted band takes its range away
        let mut m = dyn_params();
        m.dynamics.as_mut().unwrap().band[0].mode = BandMode::Mute;
        assert!(level(&run_dyn(&m, &tone(50.0, 0.1, n)), 50.0) < -40.0);
    }

    fn dynamic_filter_params(kind: DynamicKind) -> Params {
        let mut p = Params::identity(1);
        p.flags = FLAG_FROM_TUNING | FLAG_DYNAMIC_FILTERS;
        p.dynamic_count = 1;
        p.dynamic[0] = DynamicAt {
            active_mask: 1,
            sidechain_mask: 1,
            params: DynamicFilter {
                kind,
                range_db: match kind {
                    DynamicKind::Notch => -12.0,
                    DynamicKind::LowShelf => 18.0,
                    DynamicKind::HighShelf => -3.6,
                },
                frequency_hz: match kind {
                    DynamicKind::Notch => 1_000.0,
                    DynamicKind::LowShelf => 400.0,
                    DynamicKind::HighShelf => 9_500.0,
                },
                quality: 2.0,
                ratio: match kind {
                    DynamicKind::Notch => 4.0,
                    DynamicKind::LowShelf => 2.5,
                    DynamicKind::HighShelf => 3.0,
                },
                threshold_db: match kind {
                    DynamicKind::Notch => -20.0,
                    DynamicKind::LowShelf => -14.695,
                    DynamicKind::HighShelf => -29.67,
                },
                attack_ms: 20.0,
                release_ms: 100.0,
                smooth: false,
            },
            ..Default::default()
        };
        p
    }

    fn run_filter(p: Params, f: f64, amplitude: f64) -> f64 {
        let n = 48_000;
        let mut signal = tone(f, amplitude, n);
        let mut run = PreStage::with_rate(p, 48_000.0);
        for at in (0..n).step_by(512) {
            let end = (at + 512).min(n);
            let mut bufs = [&mut signal[at..end]];
            run.process_block(&mut bufs, end - at);
        }
        level(&signal, f) - 20.0 * libm::log10(amplitude)
    }

    #[test]
    fn dynamic_filters_roundtrip_and_follow_level() {
        for kind in [DynamicKind::Notch, DynamicKind::LowShelf, DynamicKind::HighShelf] {
            let p = dynamic_filter_params(kind);
            assert_eq!(Params::decode(&p.encode(), 1, 48_000.0).unwrap(), p);
        }
        let notch = dynamic_filter_params(DynamicKind::Notch);
        // Quiet input leaves the carrier at the control filter's idle
        // point: unity or a fraction of a decibel above it.
        let quiet = run_filter(notch.clone(), 1_000.0, 1e-3);
        assert!((-0.001..0.15).contains(&quiet), "{quiet}");
        assert!(run_filter(notch, 1_000.0, 1.0) < -11.5);
        let shelf = dynamic_filter_params(DynamicKind::HighShelf);
        assert!(run_filter(shelf.clone(), 1_000.0, 1.0).abs() < 0.15);
        assert!(run_filter(shelf, 12_000.0, 1.0) < -3.0);
        let low = dynamic_filter_params(DynamicKind::LowShelf);
        let low_band = run_filter(low.clone(), 100.0, 1e-3);
        let high_band = run_filter(low, 4_000.0, 1e-3);
        assert!(low_band > 12.0);
        assert!(high_band < low_band - 5.0);
    }

    #[test]
    fn type18_bounds_the_quadrature_analysis_center() {
        let p = dynamic_filter_params(DynamicKind::HighShelf);
        let run = DynamicRun::new(&p.dynamic[0].params, 48_000.0);
        assert_eq!(run.quadrature[0], DynamicRun::allpass(5_000.0, 0.37, 48_000.0));
        assert_eq!(run.quadrature[1], DynamicRun::allpass(20_000.0, 0.37, 48_000.0));
    }

    #[test]
    fn control_filter_starts_settled_at_its_primed_value() {
        let mut filter = ControlFilter::new(&DynamicRun::lowpass(20.0, f64::from(0.707f32), 48_000.0));
        let mut ones = [1.0f32; 64];
        filter.run(&mut ones);
        assert!(ones.iter().all(|v| (v - 1.0).abs() < 1e-3));
        let mut floor = [0.5f32; 64];
        filter.run(&mut floor);
        // Second-order low-pass: the first frames barely move.
        assert!(floor[0] > 0.999 && floor[63] < floor[0]);
    }

    #[test]
    fn dynamic_filter_control_is_sampled_every_16_frames_across_calls() {
        let p = dynamic_filter_params(DynamicKind::Notch);
        let at = p.dynamic[0];
        let mut whole = DynamicRun::new(&at.params, 48_000.0);
        let mut split = DynamicRun::new(&at.params, 48_000.0);
        let x = tone(1_000.0, 1.0, 1024);
        let mut a = x.clone();
        whole.process(&at, &mut [&mut a], 1024);
        let mut b = x.clone();
        let (left, right) = b.split_at_mut(512);
        split.process(&at, &mut [left], 512);
        split.process(&at, &mut [right], 512);
        assert_eq!(a, b);
        assert_eq!(whole.control_phase, split.control_phase);
    }

    #[test]
    fn dynamic_filter_automation_retains_running_state() {
        let p = dynamic_filter_params(DynamicKind::Notch);
        let at = p.dynamic[0];
        let mut run = DynamicRun::new(&at.params, 48_000.0);
        let mut signal = tone(1_000.0, 1.0, 512);
        run.process(&at, &mut [&mut signal], 512);

        let detector_history = run.detector_filter.history;
        let component_state = run.component_state;
        let quadrature_history = [run.quadrature_filter[0].history, run.quadrature_filter[1].history];
        let control = run.control.history;
        let phase = run.control_phase;
        let held = run.held;
        let envelope = run.envelope;

        let original_curve = run.curve_samples;
        let mut moved = at.params;
        moved.frequency_hz = 1_200.0;
        moved.threshold_db -= 6.0;
        run.reconfigure(&moved, 48_000.0);
        assert_ne!(run.curve_samples, original_curve);
        assert_eq!(run.curve_samples, DynamicRun::new(&moved, 48_000.0).curve_samples);
        assert_eq!(run.detector_filter.history, detector_history);
        assert_eq!(run.component_state, component_state);
        assert_eq!([run.quadrature_filter[0].history, run.quadrature_filter[1].history], quadrature_history);
        assert_eq!(run.control.history, control);
        assert_eq!(run.control_phase, phase);
        assert_eq!(run.held, held);
        assert_eq!(run.envelope, envelope);
    }

    #[test]
    fn garbage_input_keeps_the_state_finite() {
        let fs = 48_000.0;
        let mut s = PreStage::new(params(&[hp2(60.0, fs)], 1.0));
        let x = [f32::NAN, f32::INFINITY, 1e30, -1e30, 0.5];
        let mut y = [0.0f32; 5];
        s.process(0, &x, &mut y);
        assert!(y.iter().all(|v| v.is_finite()));
    }

    /// A hot program is filtered, not limited: the installed units run
    /// linear at +30 dBFS, so only garbage meets the input bound.
    #[test]
    fn hot_input_is_not_limited() {
        let fs = 48_000.0;
        let mut s = PreStage::new(params(&[hp2(60.0, fs)], 1.0));
        let mut q = PreStage::new(params(&[hp2(60.0, fs)], 1.0));
        let x: Vec<f32> = (0..4800).map(|i| (i as f32 * 0.13).sin()).collect();
        let hot: Vec<f32> = x.iter().map(|v| v * 32.0).collect();
        let (mut y, mut z) = (vec![0.0f32; x.len()], vec![0.0f32; x.len()]);
        s.process(0, &x, &mut y);
        q.process(0, &hot, &mut z);
        for (a, b) in y.iter().zip(z.iter()) {
            assert!((a * 32.0 - b).abs() <= 1e-4 * b.abs().max(1.0), "{a} {b}");
        }
    }
}
