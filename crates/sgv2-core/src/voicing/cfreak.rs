// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! The linked look-ahead peak limiter that macOS runs per driver group
//! after the crossover (`aufx/cfrk`, "ControlFreak"): one gain for all the
//! channels it is given, so a group's drivers keep their balance.
//!
//! Behaviour, per frame `k` (`fs` the rate, `L` the look-ahead in frames,
//! `H = L + 1 + hold` frames):
//!
//! * detector `p[k]` = the largest `|x|` over the channels; in true-peak
//!   mode each channel's `|x|` is raised to the largest of its four-times
//!   interpolated values (ITU-R BS.1770-4 Annex 2 interpolator, no added
//!   delay) scaled by [`TRUE_PEAK_SCALE`];
//! * target `t = min(1, C / p)` with the ceiling `C = 10^(threshold/20)`
//!   times [`CEILING_TRIM`];
//! * the fast stage carries at most `MinFastGain` dB (`F = 10^(-mfg/20)`);
//!   what is left goes to a slow gain `s`: its target `u` is
//!   `min(1, t / F)`; `s`
//!   drops to `u` at once and otherwise moves towards it with the release
//!   coefficient selected by the detector history: [`TAU_FAST_S`] while a
//!   five-dB upward detector excursion has fast-release budget left, then
//!   [`TAU_SLOW_S`];
//! * the combined target `s * max(t, F)` is held at its minimum over the
//!   last `H + 1` frames and smoothed by a normalised `L`-tap sine window
//!   (`w[j] = sin(pi (j + 1) / (L + 1))`);
//! * `y_c[k] = g[k] * x_c[k - L]` for every channel.
//!
//! With the optional high-pass (algorithm version 1, location 0) every
//! channel is filtered after the input gain, ahead of the detector and the
//! look-ahead delay: an order-`n` Butterworth high-pass, see
//! [`highpass_sections`].
//!
//! The hold makes the window cover every delayed sample under it, so the
//! output's sample peak never exceeds `C`.
//!
//! State is f64; the unit keeps its slow gain in f32, which moves it by
//! less than 0.005 dB over a 10 s release.
//!
//! Output saturation (algorithm version 1, sine flavor), when switched on,
//! runs per channel ahead of the limiter's detector and delay line:
//!
//! * the signal is oversampled [`OVERSAMPLE`] times through a linear-phase
//!   windowed-sinc low pass `h` ([`FIR_TAPS`] taps at the oversampled rate,
//!   [`FIR_HALF_BASE`] base frames of delay, Kaiser window [`WINDOW_BETA`]
//!   over [`WINDOW_HALF_OS`] oversampled samples each side), cut at
//!   `min(19 kHz - 1 kHz * mode, fs / 2)` (rates up to 48 kHz) or `fs / 4`
//!   (88.2 kHz and up);
//! * on the oversampled signal a de-esser cut `D` (the saved frequency
//!   `f0`, strength `S` dB and Q:
//!   `D(s) = (s^2 + s w0/Q + w0^2) / (s^2 + s w0/(Q g) + w0^2)`,
//!   `g = 10^(-S/20)`, bilinear at the oversampled rate) runs before the
//!   shaper and its exact inverse after it, so it only shapes how hard each
//!   band is driven;
//! * the shaper is `sin(k u) / k` (the drive `k` scales the oversampled
//!   signal ahead of the de-esser cut, the `1/k` make-up the decimated
//!   output), unity slope at zero; `k` is a drive between [`K_MIN`] (no
//!   high-band content) and 1, linked over the channels, set per block
//!   from the ratio of the block's RMS (all channels) through a fixed
//!   high-band weighting to its plain RMS
//!   (`k^2 = DRIVE_C * (ratio + DRIVE_RATIO_FLOOR)`), smoothed in dB (one
//!   pole, [`DRIVE_TAU_S`], from [`start_db`], silent blocks included); a
//!   block is a render call split at [`DRIVE_BLOCK`] frames, and each block
//!   is shaped with its own drive (no look-ahead, no added latency);
//! * the same low pass `h` reconstructs and decimates: a low-level impulse
//!   comes out as `h * h` sampled at the base rate, centred
//!   [`SATURATION_DELAY`] frames late.

use crate::MAX_CHANNELS;
use alloc::boxed::Box;
use alloc::vec;
use alloc::vec::Vec;

/// True-peak mode scales the interpolated values by +0.688 dB.
pub const TRUE_PEAK_SCALE_DB: f64 = 0.688;
/// The unit's sample ceiling sits 0.00002 dB under the threshold.
pub const CEILING_TRIM_DB: f64 = -0.00002;
/// First slow-gain release time constant (towards its target, from below).
pub const TAU_FAST_S: f64 = 0.270;
/// Long slow-gain release time constant (towards its target, from below).
pub const TAU_SLOW_S: f64 = 10.0;
/// Output saturation oversampling factor.
pub const OVERSAMPLE: usize = 3;
/// Delay of each of the two saturation low passes, in base frames.
pub const FIR_HALF_BASE: usize = 12;
/// Taps of the saturation low pass at the oversampled rate.
pub const FIR_TAPS: usize = 2 * FIR_HALF_BASE * OVERSAMPLE + 1;
/// The low pass's window: Kaiser `I0(beta sqrt(1 - (t/T)^2)) / I0(beta)`
/// over the 73 taps, `t` in oversampled samples from the centre.
///
/// TODO(SPEC): pinned black-box. The single filter, factored out of the
/// unit's low-level impulse at 88.2/96/192 kHz (a 25-tap half band), has
/// the same window in base frames at every rate; this Kaiser matches the
/// impulses at 44.1/48/96 kHz to 1.5e-5 and the 48 kHz stop band within
/// 0.06 dB (20 kHz: 0.004 dB). No standard window (Chebyshev, DPSS,
/// cosine sums, Kaiser-formula beta) matches exactly; the recipe is open.
pub const WINDOW_BETA: f64 = 11.143;
pub const WINDOW_HALF_OS: f64 = 38.0;
/// Saturation latency (up plus down low pass), base frames.
pub const SATURATION_DELAY: usize = 2 * FIR_HALF_BASE;
/// The cubic (flavour 1) shaper: `f(CUBIC_SCALE k u) / k` with
/// `f(v) = 1.5 v - 0.5 v^3` (clamped to +-1 past the knee), small-signal
/// slope `1.5 CUBIC_SCALE` (+0.10 dB). Black-box: base-rate (mode 0) ramps,
/// least squares on `[x, x^3]`, residual 1.5e-7 of full scale.
pub const CUBIC_SCALE: f64 = 0.674_484_5;
/// A drive ceiling no block peak reaches: the ceiling switched off.
pub const CEILING_OFF_DB: f64 = 100.0;
/// Shaper drive bounds: `k` in `[K_MIN, 1]`; the low bound is -5 dB
/// (black-box: memoryless mode-0 fits of 100 Hz and 1 kHz ramps settle at
/// `k = 0.562342`, flavor 1 shows the same ratio).
pub const K_MIN: f64 = 0.562_341_325_190_349; // 10^(-1/4)
/// The drive is set once per block: each render call, split into pieces
/// of at most this many frames from its first frame (black-box: renders
/// in 1024-frame calls are bit-identical to 512-frame ones; 128/256/333/
/// 480-frame calls follow this rule, each block's drive from that block,
/// moved by its own length's share of [`DRIVE_TAU_S`]). The drive of a
/// block is set from that block's own input before the block is shaped,
/// so no look-ahead and no added latency are needed for any call size.
pub const DRIVE_BLOCK: usize = 512;
/// Where an oversampled block's new drive takes over, counted from the
/// block's first frame: inside the shaper from this oversampled sample
/// (`3 n + phase`, the upsampler's delay), and as the `1/k` make-up on the
/// decimated output from this frame (the saturation latency). Black-box:
/// switch-instant fits on tone onsets at 40 Hz to 1.6 kHz all land here.
const DRIVE_SWITCH_OS: usize = OVERSAMPLE * FIR_HALF_BASE;
const MAKEUP_SWITCH: usize = 2 * FIR_HALF_BASE;
/// The drive (dB of `k`) follows each block's target with a one-pole of
/// this time constant: a block of `n` frames moves it
/// `1 - exp(-n / (DRIVE_TAU_S fs))` of the way (0.1012 for 512 frames at
/// 48 kHz). Black-box: steps between steady drives decay by exactly that
/// factor per block, and fresh tone onsets back-solve to one constant
/// start state, [`start_db`].
pub const DRIVE_TAU_S: f64 = 0.1;
/// Each block's target (dB of `k`) is
/// `10 log10(DRIVE_C (rms(weighted) / rms(input) + DRIVE_RATIO_FLOOR))`,
/// summed over the channels (the drive is linked), the RMS ratio taken as
/// zero for a silent block. Black-box (tone onsets 20 Hz-2.5 kHz, steps
/// between steady drives, silent gaps): this constant, the floor and the
/// weighting below reproduce every block's drive within 1e-4 dB.
pub const DRIVE_C: f64 = 31.622_776_601_683_793; // 10^1.5
pub const DRIVE_RATIO_FLOOR: f64 = 1e-6;
/// The weighting: a fourth-order Butterworth high pass at
/// [`DRIVE_HP_HZ`] and a second-order Butterworth low pass at
/// [`DRIVE_LP_HZ`], each section an RBJ (bilinear, prewarped) biquad.
pub const DRIVE_HP_HZ: f64 = 7_000.0;
pub const DRIVE_LP_HZ: f64 = 13_000.0;
/// Section Qs of a fourth-order Butterworth (`1 / (2 sin((2k + 1) pi / 8))`)
/// and of a second-order one.
const DRIVE_HP_Q: [f64; 2] = [0.541_196_100_146_197, 1.306_562_964_876_376_5];
const DRIVE_LP_Q: f64 = core::f64::consts::FRAC_1_SQRT_2;
/// Detector movement that adds one fast-release interval.
const RELEASE_STEP_DB: f64 = 5.0;
/// The release selector runs after a 4-by-10 control-rate reduction. Each
/// step adds ten control frames at 48 kHz (and the nearest corresponding
/// count at other rates).
const RELEASE_DECIMATE_1: usize = 4;
const RELEASE_DECIMATE_2: usize = 10;
const RELEASE_CONTROL_DECIMATION: usize = RELEASE_DECIMATE_1 * RELEASE_DECIMATE_2;
const RELEASE_ADD_RATE_HZ: f64 = 5_000.0;
const RELEASE_POWER_WINDOW_S: f64 = 0.030;
const RELEASE_POWER_FLOOR: f64 = 1.0e-10;
const RELEASE_FIR_TAPS: usize = 31;

/// A clean 31-tap least-squares low pass for the first 4:1 reduction.
///
/// Generated with SciPy's BSD-licensed `signal.firls`: pass band 0..0.0755,
/// stop band 0.125..0.5 (cycles/sample), stop weight 1500. The recipe is
/// deliberately public and reproducible; no installed-unit coefficient table
/// is carried here.
const RELEASE_FIR: [f32; RELEASE_FIR_TAPS] = [
    1.498_691_4e-4,
    -7.314_614_5e-4,
    -3.267_145_2e-3,
    -8.002_404e-3,
    -1.475_691_9e-2,
    -2.222_959_1e-2,
    -2.791_541e-2,
    -2.848_869_4e-2,
    -2.064_968_6e-2,
    -2.237_285_7e-3,
    2.674_28e-2,
    6.356_486e-2,
    1.029_868_1e-1,
    1.382_596_3e-1,
    1.627_121_9e-1,
    1.714_600_2e-1,
    1.627_121_9e-1,
    1.382_596_3e-1,
    1.029_868_1e-1,
    6.356_486e-2,
    2.674_28e-2,
    -2.237_285_7e-3,
    -2.064_968_6e-2,
    -2.848_869_4e-2,
    -2.791_541e-2,
    -2.222_959_1e-2,
    -1.475_691_9e-2,
    -8.002_404e-3,
    -3.267_145_2e-3,
    -7.314_614_5e-4,
    1.498_691_4e-4,
];

/// Public Favreau/Pure Data fourth-order quadrature pair, with the measured
/// Float32 numerator normalisation used by the control reducer. Each row is
/// `[b0, b1, b2, a1, a2]` for transposed direct-form II.
const RELEASE_HILBERT: [[[f32; 5]; 2]; 2] = [
    [[0.94657, -1.94630, 1.0, -1.94632, 0.94657], [0.06338, -0.83774, 1.0, -0.83774, 0.06338]],
    [[-0.260502, 0.02569, 1.0, 0.02569, -0.0260502], [1.1058, -2.373, 1.27, -1.8685, 0.870686]],
];

/// ITU-R BS.1770-4 Annex 2 true-peak interpolator, first two phases (the
/// other two are their mirror images).
const BS1770: [[f64; 12]; 2] = [
    [
        0.0017089843750,
        0.0109863281250,
        -0.0196533203125,
        0.0332031250000,
        -0.0594482421875,
        0.1373291015625,
        0.9721679687500,
        -0.1022949218750,
        0.0476074218750,
        -0.0266113281250,
        0.0148925781250,
        -0.0083007812500,
    ],
    [
        -0.0291748046875,
        0.0292968750000,
        -0.0517578125000,
        0.0891113281250,
        -0.1665039062500,
        0.4650878906250,
        0.7797851562500,
        -0.2003173828125,
        0.1015625000000,
        -0.0582275390625,
        0.0330810546875,
        -0.0189208984375,
    ],
];
const TAPS: usize = 12;

/// All four BS.1770 phases in forward tap order (phases 2 and 3 are mirrors of 1 and 0).
const BS1770_PHASES: [[f64; TAPS]; 4] = [
    BS1770[0],
    BS1770[1],
    [
        BS1770[1][11],
        BS1770[1][10],
        BS1770[1][9],
        BS1770[1][8],
        BS1770[1][7],
        BS1770[1][6],
        BS1770[1][5],
        BS1770[1][4],
        BS1770[1][3],
        BS1770[1][2],
        BS1770[1][1],
        BS1770[1][0],
    ],
    [
        BS1770[0][11],
        BS1770[0][10],
        BS1770[0][9],
        BS1770[0][8],
        BS1770[0][7],
        BS1770[0][6],
        BS1770[0][5],
        BS1770[0][4],
        BS1770[0][3],
        BS1770[0][2],
        BS1770[0][1],
        BS1770[0][0],
    ],
];

/// The longest look-ahead and hold the unit offers (1 ms, 20 ms), at up to
/// 192 kHz.
const MAX_LOOKAHEAD_S: f64 = 0.001;
const MAX_HOLD_S: f64 = 0.020;
const MAX_FS: f64 = 192_000.0;
/// Highest high-pass order the unit offers.
pub const MAX_HIGHPASS_ORDER: usize = 10;
const HIGHPASS_SECTIONS: usize = MAX_HIGHPASS_ORDER.div_ceil(2);

/// The high-pass of `order` at `f0`: the bilinear transform, prewarped at
/// the corner, of the analog Butterworth prototype. Pole pairs become
/// second-order sections (`Q = 1 / (2 sin((2k + 1) pi / 2n))`), an odd
/// order's real pole one first-order section. The unit designs them in
/// single precision; at a corner of tens of hertz that rounding moves the
/// poles enough to shift the filter's decaying tail by tenths of a dB, so
/// the design is single precision here too (the filtering is not).
fn highpass_sections(order: usize, f0: f64, fs: f64) -> ([SatSection; HIGHPASS_SECTIONS], usize) {
    let mut s = [SatSection::default(); HIGHPASS_SECTIONS];
    let w = 2.0 * core::f32::consts::PI * f0 as f32 / fs as f32;
    let (sn, cs) = (libm::sinf(w), libm::cosf(w));
    let pairs = order / 2;
    for (k, sec) in s.iter_mut().enumerate().take(pairs) {
        let q = 1.0 / (2.0 * libm::sinf((2 * k + 1) as f32 * core::f32::consts::PI / (2 * order) as f32));
        let alpha = sn / (2.0 * q);
        let a0 = 1.0 + alpha;
        let b = (1.0 + cs) / (2.0 * a0);
        *sec = SatSection {
            b: [f64::from(b), f64::from(-2.0 * b), f64::from(b)],
            a: [f64::from(-2.0 * cs / a0), f64::from((1.0 - alpha) / a0)],
        };
    }
    let mut n = pairs;
    if order % 2 == 1 {
        let k = libm::tanf(w / 2.0);
        let a0 = 1.0 + k;
        s[n] = SatSection { b: [f64::from(1.0 / a0), f64::from(-1.0 / a0), 0.0], a: [f64::from((k - 1.0) / a0), 0.0] };
        n += 1;
    }
    (s, n)
}

#[derive(Clone, Copy, Default)]
struct ReleaseBiquad {
    z: [f32; 2],
}

impl ReleaseBiquad {
    fn run(&mut self, c: &[f32; 5], x: f32) -> f32 {
        let y = x * c[0] + self.z[0];
        self.z[0] = x * c[1] - y * c[3] + self.z[1];
        self.z[1] = x * c[2] - y * c[4];
        y
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Params {
    pub lookahead_s: f64,
    /// The unit's "fast gain release time": a hold, in seconds.
    pub hold_s: f64,
    pub threshold_db: f64,
    pub min_fast_gain_db: f64,
    pub true_peak: bool,
    /// Output saturation oversampling mode (0: none, the shaper runs at the
    /// base rate; 1-7: oversampled).
    pub saturation_mode: u32,
    /// Output saturation flavour: 0 off, 1 the cubic shaper, 2 the sine
    /// shaper.
    pub saturation_flavor: u32,
    /// The block-peak ceiling of the shaper drive, dB: a 512-frame block's
    /// drive is scaled by `min(1, 10^(ceiling/20) / block peak)` (the macOS
    /// 27 unit's "max saturation"; the 25G83 unit has no such ceiling, which
    /// the compiler writes as [`CEILING_OFF_DB`]).
    pub saturation_ceiling_db: f64,
    pub input_gain_db: f64,
    pub output_gain_db: f64,
    /// De-esser centre frequency, strength (dB of cut) and Q; used only
    /// with output saturation.
    pub deesser_hz: f64,
    pub deesser_db: f64,
    pub deesser_q: f64,
    /// Butterworth high-pass order (0: off), corner and location (0: at
    /// the input, ahead of the detector and the look-ahead delay).
    pub highpass_order: u32,
    pub highpass_hz: f64,
    pub highpass_location: u32,
}

impl Params {
    /// All words: the plain ten, the high-pass three, the de-esser three.
    pub const WORDS: usize = 16;
    /// Without the high-pass and the de-esser.
    pub const PLAIN_WORDS: usize = 10;
    pub const LEGACY_WORDS: usize = 8;
    /// With the high-pass: the plain words plus order, corner and location.
    pub const HIGHPASS_WORDS: usize = 13;

    /// The number of words this state needs.
    pub fn words(&self) -> usize {
        if self.saturation_flavor != 0 {
            Self::WORDS
        } else if self.highpass_order != 0 {
            Self::HIGHPASS_WORDS
        } else if self.input_gain_db == 0.0 && self.output_gain_db == 0.0 {
            Self::LEGACY_WORDS
        } else {
            Self::PLAIN_WORDS
        }
    }

    pub fn to_words(&self, out: &mut [f64]) {
        out[..Self::WORDS].copy_from_slice(&[
            self.lookahead_s,
            self.hold_s,
            self.threshold_db,
            self.min_fast_gain_db,
            if self.true_peak { 1.0 } else { 0.0 },
            self.saturation_mode as f64,
            self.saturation_flavor as f64,
            self.saturation_ceiling_db,
            self.input_gain_db,
            self.output_gain_db,
            self.highpass_order as f64,
            self.highpass_hz,
            self.highpass_location as f64,
            self.deesser_hz,
            self.deesser_db,
            self.deesser_q,
        ]);
    }

    pub fn from_words(w: &[f64]) -> Option<Params> {
        if ![Self::LEGACY_WORDS, Self::PLAIN_WORDS, Self::HIGHPASS_WORDS, Self::WORDS].contains(&w.len())
            || w.iter().any(|v| !v.is_finite())
        {
            return None;
        }
        let p = Params {
            lookahead_s: w[0],
            hold_s: w[1],
            threshold_db: w[2],
            min_fast_gain_db: w[3],
            true_peak: match w[4] {
                0.0 => false,
                1.0 => true,
                _ => return None,
            },
            saturation_mode: match w[5] {
                m if m == libm::trunc(m) && (0.0..=7.0).contains(&m) => m as u32,
                _ => return None,
            },
            saturation_flavor: match w[6] {
                0.0 => 0,
                1.0 => 1,
                2.0 => 2,
                _ => return None,
            },
            saturation_ceiling_db: w[7],
            input_gain_db: w.get(8).copied().unwrap_or(0.0),
            output_gain_db: w.get(9).copied().unwrap_or(0.0),
            highpass_order: w.get(10).copied().unwrap_or(0.0) as u32,
            highpass_hz: w.get(11).copied().unwrap_or(0.0),
            highpass_location: w.get(12).copied().unwrap_or(0.0) as u32,
            deesser_hz: w.get(13).copied().unwrap_or(0.0),
            deesser_db: w.get(14).copied().unwrap_or(0.0),
            deesser_q: w.get(15).copied().unwrap_or(0.0),
        };
        if w.len() >= Self::HIGHPASS_WORDS {
            // The 13-word form always carries a high-pass; the full form
            // may leave it off (order 0, corner 0).
            let order = w[10];
            let off = w.len() == Self::WORDS && order == 0.0 && w[11] == 0.0;
            let whole = libm::trunc(order) == order && (1.0..=MAX_HIGHPASS_ORDER as f64).contains(&order);
            if !(off || (whole && p.highpass_hz > 0.0 && p.highpass_hz < 20_000.0)) || w[12] != 0.0 {
                return None;
            }
        }
        let ok = (-120.0..=40.0).contains(&p.input_gain_db)
            && (-120.0..=40.0).contains(&p.output_gain_db)
            && (0.0..=MAX_LOOKAHEAD_S).contains(&p.lookahead_s)
            && (0.0..=MAX_HOLD_S).contains(&p.hold_s)
            && (-40.0..=6.0).contains(&p.threshold_db)
            && (0.0..=40.0).contains(&p.min_fast_gain_db);
        let saturation_ok = if p.saturation_flavor == 0 {
            p.saturation_mode == 0
                && p.saturation_ceiling_db == 0.0
                && p.deesser_hz == 0.0
                && p.deesser_db == 0.0
                && p.deesser_q == 0.0
        } else {
            // A saturating state must carry its de-esser (the 10-word form
            // of earlier artifacts does not).
            w.len() == Self::WORDS
                && (-100.0..=100.0).contains(&p.saturation_ceiling_db)
                // the base-rate (mode 0) de-esser is not established
                && (p.saturation_mode != 0 || p.deesser_db == 0.0)
                && (20.0..=20_000.0).contains(&p.deesser_hz)
                && (0.0..=40.0).contains(&p.deesser_db)
                && (0.05..=20.0).contains(&p.deesser_q)
        };
        (ok && saturation_ok).then_some(p)
    }
}

/// One RBJ-form biquad, transposed direct form II.
#[derive(Clone, Copy, Default)]
struct Biquad {
    b: [f64; 3],
    a: [f64; 2],
}

#[derive(Clone, Copy, Default)]
struct BiquadState {
    z: [f64; 2],
}

impl Biquad {
    fn new(b: [f64; 3], a: [f64; 3]) -> Biquad {
        Biquad { b: [b[0] / a[0], b[1] / a[0], b[2] / a[0]], a: [a[1] / a[0], a[2] / a[0]] }
    }

    fn rbj(high: bool, f0: f64, q: f64, fs: f64) -> Biquad {
        let w0 = 2.0 * core::f64::consts::PI * f0 / fs;
        let (s, c) = (libm::sin(w0), libm::cos(w0));
        let al = s / (2.0 * q);
        let b = if high {
            [(1.0 + c) / 2.0, -(1.0 + c), (1.0 + c) / 2.0]
        } else {
            [(1.0 - c) / 2.0, 1.0 - c, (1.0 - c) / 2.0]
        };
        Biquad::new(b, [1.0 + al, -2.0 * c, 1.0 - al])
    }

    fn run(&self, st: &mut BiquadState, x: f64) -> f64 {
        let y = self.b[0] * x + st.z[0];
        st.z[0] = self.b[1] * x - self.a[0] * y + st.z[1];
        st.z[1] = self.b[2] * x - self.a[1] * y;
        y
    }
}

/// The high-pass sections share the biquad form.
type SatSection = Biquad;
type SatState = BiquadState;

/// The de-esser cut and its inverse at the oversampled rate `fs`.
fn deesser(f0: f64, strength_db: f64, q: f64, fs: f64) -> (Biquad, Biquad) {
    let g = libm::pow(10.0, -strength_db / 20.0);
    let w0 = 2.0 * core::f64::consts::PI * f0.min(0.49 * fs) / fs;
    let (s, c) = (libm::sin(w0), libm::cos(w0));
    let al = s / (2.0 * q);
    let num = [1.0 + al, -2.0 * c, 1.0 - al];
    let den = [1.0 + al / g, -2.0 * c, 1.0 - al / g];
    (Biquad::new(num, den), Biquad::new(den, num))
}

/// Modified Bessel function of the first kind, order zero (power series).
fn bessel_i0(x: f64) -> f64 {
    let q = x * x / 4.0;
    let (mut term, mut sum) = (1.0, 1.0);
    for k in 1..200 {
        term *= q / (k * k) as f64;
        sum += term;
        if term < sum * 1e-17 {
            break;
        }
    }
    sum
}

/// The saturation low pass at the oversampled rate, unity DC gain.
fn saturation_fir(mode: u32, fs: f64) -> [f64; FIR_TAPS] {
    // 32 kHz: every mode cuts at fs/2 (measured); 44.1/48 kHz: per mode;
    // 88.2 kHz and up: fs/4 for every mode.
    let fc = if fs >= 88_000.0 { fs / 4.0 } else { (19_000.0 - 1_000.0 * f64::from(mode)).min(fs / 2.0) };
    let fs_os = fs * OVERSAMPLE as f64;
    let mut h = [0.0; FIR_TAPS];
    let mid = (FIR_TAPS / 2) as f64;
    for (i, v) in h.iter_mut().enumerate() {
        let t = i as f64 - mid;
        let a = 2.0 * fc / fs_os;
        let sinc =
            if t == 0.0 { 1.0 } else { libm::sin(core::f64::consts::PI * a * t) / (core::f64::consts::PI * a * t) };
        let r = t / WINDOW_HALF_OS;
        let win = bessel_i0(WINDOW_BETA * libm::sqrt((1.0 - r * r).max(0.0))) / bessel_i0(WINDOW_BETA);
        *v = a * sinc * win;
    }
    let sum: f64 = h.iter().sum();
    h.iter_mut().for_each(|v| *v /= sum);
    h
}

/// Per-channel output saturation state (double-buffered rings, newest at `*_at`
/// moving backwards so `ring[at..at + len]` is newest-to-oldest contiguously).
#[derive(Clone)]
struct Saturator {
    /// Base-rate input history (double-buffered, newest at `x_at`).
    x: [f64; 2 * PHASE_TAPS],
    x_at: usize,
    /// Oversampled shaper output history (double-buffered, newest at `v_at`).
    v: [f64; 2 * V_RING],
    v_at: usize,
    pre: BiquadState,
    post: BiquadState,
    det: [BiquadState; 3],
}

const PHASE_TAPS: usize = FIR_TAPS.div_ceil(OVERSAMPLE);
/// The decimator reads `v[3n - i]`, `i < FIR_TAPS`, after `v[3n + 2]`.
const V_RING: usize = FIR_TAPS + OVERSAMPLE - 1;

impl Saturator {
    fn new() -> Saturator {
        Saturator {
            x: [0.0; 2 * PHASE_TAPS],
            x_at: 0,
            v: [0.0; 2 * V_RING],
            v_at: 0,
            pre: BiquadState::default(),
            post: BiquadState::default(),
            det: [BiquadState::default(); 3],
        }
    }
}

/// The drive (dB) a fresh or reset unit starts from: the target of a unit
/// ratio (black-box: onsets after silence and at the start back-solve to
/// it; the first blocks after a start are not special).
fn start_db() -> f64 {
    10.0 * libm::log10(DRIVE_C)
}

/// Shared (per box) saturation coefficients and the linked drive.
struct Saturation {
    /// Linear drive ceiling for a block's peak.
    ceiling: f64,
    flavor: u32,
    oversampled: bool,
    h: [f64; FIR_TAPS],
    /// Polyphase slices of `h` for the 3x upsampler: `h_phase[p][j] = h[p + 3*j]`.
    h_phase: [[f64; PHASE_TAPS]; OVERSAMPLE],
    h_phase_len: [usize; OVERSAMPLE],
    pre: Biquad,
    post: Biquad,
    det: [Biquad; 3],
    /// Frames measured in the current drive block.
    pos: usize,
    /// Frames output since the start or a reset; with oversampling the
    /// first [`SATURATION_DELAY`] are silent (black-box: the unit's output
    /// is exactly zero over its latency, no low-pass pre-ringing).
    started: usize,
    /// The block's energies, summed over the channels, of the input and of
    /// the weighted input, and its largest input sample.
    ex: f64,
    eg: f64,
    peak: f64,
    /// Drive time constant, frames.
    tau_frames: f64,
    /// Smoothed drive (dB) and the drive in use (ceiling scale included).
    drive_db: f64,
    k: f64,
    ch: Vec<Saturator>,
    /// Interleaved stereo rings used when `ch.len() == 2` so both channels
    /// share one `float64x2_t` pass without scalar loads/packing.
    x2: [[f64; 2]; 2 * PHASE_TAPS],
    x2_at: usize,
    v2: [[f64; 2]; 2 * V_RING],
    v2_at: usize,
}

impl Saturation {
    fn new(p: &Params, fs: f64, channels: usize) -> Saturation {
        let fs_os = fs * OVERSAMPLE as f64;
        let (pre, post) = deesser(p.deesser_hz, p.deesser_db, p.deesser_q, fs_os);
        let hp = |q| Biquad::rbj(true, DRIVE_HP_HZ.min(0.45 * fs), q, fs);
        let lp = Biquad::rbj(false, DRIVE_LP_HZ.min(0.45 * fs), DRIVE_LP_Q, fs);
        let h = saturation_fir(p.saturation_mode, fs);
        let mut h_phase = [[0.0; PHASE_TAPS]; OVERSAMPLE];
        let mut h_phase_len = [0usize; OVERSAMPLE];
        for phase in 0..OVERSAMPLE {
            let mut i = phase;
            let mut j = 0;
            while i < FIR_TAPS {
                h_phase[phase][j] = h[i];
                i += OVERSAMPLE;
                j += 1;
            }
            h_phase_len[phase] = j;
        }
        Saturation {
            ceiling: db(p.saturation_ceiling_db),
            flavor: p.saturation_flavor,
            oversampled: p.saturation_mode != 0,
            h,
            h_phase,
            h_phase_len,
            pre,
            post,
            det: [hp(DRIVE_HP_Q[0]), hp(DRIVE_HP_Q[1]), lp],
            pos: 0,
            started: 0,
            ex: 0.0,
            eg: 0.0,
            peak: 0.0,
            tau_frames: DRIVE_TAU_S * fs,
            drive_db: start_db(),
            k: 1.0,
            ch: vec![Saturator::new(); channels],
            x2: [[0.0; 2]; 2 * PHASE_TAPS],
            x2_at: 0,
            v2: [[0.0; 2]; 2 * V_RING],
            v2_at: 0,
        }
    }

    fn reset(&mut self) {
        self.pos = 0;
        self.started = 0;
        self.ex = 0.0;
        self.eg = 0.0;
        self.peak = 0.0;
        self.drive_db = start_db();
        self.k = 1.0;
        self.ch.iter_mut().for_each(|c| *c = Saturator::new());
        self.x2 = [[0.0; 2]; 2 * PHASE_TAPS];
        self.x2_at = 0;
        self.v2 = [[0.0; 2]; 2 * V_RING];
        self.v2_at = 0;
    }

    /// Adds `n` stereo frames to the drive block's measurements (0 ULP exact vs `measure`).
    fn measure_stereo(&mut self, piece: &[f64], n: usize) {
        #[cfg(target_arch = "aarch64")]
        // SAFETY: NEON is mandatory on aarch64; `piece.len() >= DRIVE_BLOCK + n` and `self.ch.len() >= 2`.
        unsafe {
            use core::arch::aarch64::*;
            let b00 = vdupq_n_f64(self.det[0].b[0]);
            let b01 = vdupq_n_f64(self.det[0].b[1]);
            let b02 = vdupq_n_f64(self.det[0].b[2]);
            let a00 = vdupq_n_f64(self.det[0].a[0]);
            let a01 = vdupq_n_f64(self.det[0].a[1]);
            let b10 = vdupq_n_f64(self.det[1].b[0]);
            let b11 = vdupq_n_f64(self.det[1].b[1]);
            let b12 = vdupq_n_f64(self.det[1].b[2]);
            let a10 = vdupq_n_f64(self.det[1].a[0]);
            let a11 = vdupq_n_f64(self.det[1].a[1]);
            let b20 = vdupq_n_f64(self.det[2].b[0]);
            let b21 = vdupq_n_f64(self.det[2].b[1]);
            let b22 = vdupq_n_f64(self.det[2].b[2]);
            let a20 = vdupq_n_f64(self.det[2].a[0]);
            let a21 = vdupq_n_f64(self.det[2].a[1]);
            let (s0, s1) = (&self.ch[0].det, &self.ch[1].det);
            let mut z00 = vld1q_f64([s0[0].z[0], s1[0].z[0]].as_ptr());
            let mut z01 = vld1q_f64([s0[0].z[1], s1[0].z[1]].as_ptr());
            let mut z10 = vld1q_f64([s0[1].z[0], s1[1].z[0]].as_ptr());
            let mut z11 = vld1q_f64([s0[1].z[1], s1[1].z[1]].as_ptr());
            let mut z20 = vld1q_f64([s0[2].z[0], s1[2].z[0]].as_ptr());
            let mut z21 = vld1q_f64([s0[2].z[1], s1[2].z[1]].as_ptr());
            let p0 = piece.as_ptr();
            let p1 = piece.as_ptr().add(DRIVE_BLOCK);
            let mut ex = self.ex;
            let mut eg = self.eg;
            let mut peak = self.peak;
            for i in 0..n {
                let x0 = *p0.add(i);
                let x1 = *p1.add(i);
                let x = vld1q_f64([x0, x1].as_ptr());
                let y0 = vaddq_f64(vmulq_f64(b00, x), z00);
                z00 = vaddq_f64(vsubq_f64(vmulq_f64(b01, x), vmulq_f64(a00, y0)), z01);
                z01 = vsubq_f64(vmulq_f64(b02, x), vmulq_f64(a01, y0));
                let y1 = vaddq_f64(vmulq_f64(b10, y0), z10);
                z10 = vaddq_f64(vsubq_f64(vmulq_f64(b11, y0), vmulq_f64(a10, y1)), z11);
                z11 = vsubq_f64(vmulq_f64(b12, y0), vmulq_f64(a11, y1));
                let y2 = vaddq_f64(vmulq_f64(b20, y1), z20);
                z20 = vaddq_f64(vsubq_f64(vmulq_f64(b21, y1), vmulq_f64(a20, y2)), z21);
                z21 = vsubq_f64(vmulq_f64(b22, y1), vmulq_f64(a21, y2));
                let g0 = vgetq_lane_f64::<0>(y2);
                let g1 = vgetq_lane_f64::<1>(y2);
                ex += x0 * x0;
                eg += g0 * g0;
                peak = peak.max(libm::fabs(x0));
                ex += x1 * x1;
                eg += g1 * g1;
                peak = peak.max(libm::fabs(x1));
            }
            self.ex = ex;
            self.eg = eg;
            self.peak = peak;
            let mut t = [0.0f64; 2];
            vst1q_f64(t.as_mut_ptr(), z00);
            self.ch[0].det[0].z[0] = t[0];
            self.ch[1].det[0].z[0] = t[1];
            vst1q_f64(t.as_mut_ptr(), z01);
            self.ch[0].det[0].z[1] = t[0];
            self.ch[1].det[0].z[1] = t[1];
            vst1q_f64(t.as_mut_ptr(), z10);
            self.ch[0].det[1].z[0] = t[0];
            self.ch[1].det[1].z[0] = t[1];
            vst1q_f64(t.as_mut_ptr(), z11);
            self.ch[0].det[1].z[1] = t[0];
            self.ch[1].det[1].z[1] = t[1];
            vst1q_f64(t.as_mut_ptr(), z20);
            self.ch[0].det[2].z[0] = t[0];
            self.ch[1].det[2].z[0] = t[1];
            vst1q_f64(t.as_mut_ptr(), z21);
            self.ch[0].det[2].z[1] = t[0];
            self.ch[1].det[2].z[1] = t[1];
        }
        #[cfg(not(target_arch = "aarch64"))]
        for i in 0..n {
            self.measure(0, piece[i]);
            self.measure(1, piece[DRIVE_BLOCK + i]);
        }
    }

    /// Adds one frame of one channel to the drive block's measurements.
    fn measure(&mut self, c: usize, x: f64) {
        let s = &mut self.ch[c];
        let mut g = x;
        for (bq, st) in self.det.iter().zip(s.det.iter_mut()) {
            g = bq.run(st, g);
        }
        self.ex += x * x;
        self.eg += g * g;
        self.peak = self.peak.max(libm::fabs(x));
    }

    /// Ends a drive block of `self.pos` frames (measured, not yet shaped):
    /// the linked drive moves towards the block's target, and the block's
    /// peak sets the drive ceiling's scale (`min(1, ceiling / peak)`, the
    /// macOS 27 unit's "max saturation"; off on 25G83).
    fn end_block(&mut self) {
        let ratio = if self.ex > 0.0 { libm::sqrt(self.eg / self.ex) } else { 0.0 };
        let target = 10.0 * libm::log10(DRIVE_C * (ratio + DRIVE_RATIO_FLOOR));
        let alpha = 1.0 - libm::exp(-(self.pos as f64) / self.tau_frames);
        self.drive_db += alpha * (target - self.drive_db);
        let scale = if self.peak > self.ceiling { self.ceiling / self.peak } else { 1.0 };
        self.k = libm::pow(10.0, self.drive_db / 20.0).clamp(K_MIN, 1.0) * scale;
        self.ex = 0.0;
        self.eg = 0.0;
        self.peak = 0.0;
        self.pos = 0;
    }

    /// The added delay, base frames.
    fn delay(&self) -> usize {
        if self.oversampled {
            SATURATION_DELAY
        } else {
            0
        }
    }

    /// The shaper on an already driven value `v` (`k` times the signal).
    fn shape_driven(flavor: u32, v: f64) -> f64 {
        if flavor == 1 {
            let u = CUBIC_SCALE * v;
            if u > 1.0 {
                1.0
            } else if u < -1.0 {
                -1.0
            } else {
                1.5 * u - 0.5 * u * u * u
            }
        } else {
            libm::sin(v)
        }
    }

    /// The memoryless shaper with its make-up, `f(k d) / k`.
    fn shape(flavor: u32, k: f64, d: f64) -> f64 {
        Self::shape_driven(flavor, k * d) / k
    }

    /// One base-rate sample of channel `c`: with oversampling its
    /// oversampled samples are driven by `k[phase]` ahead of the de-esser
    /// cut and shaped, and the decimated output is divided by `makeup`
    /// (returned [`SATURATION_DELAY`] frames late); at the base rate
    /// (mode 0) the sample is shaped with `k[0]` and its make-up.
    #[inline]
    fn run(&mut self, c: usize, x: f64, k: [f64; OVERSAMPLE], makeup: f64) -> f64 {
        let h = &self.h;
        let flavor = self.flavor;
        if !self.oversampled {
            return Self::shape(flavor, k[0], x);
        }
        let s = &mut self.ch[c];
        let x_at = if s.x_at == 0 { PHASE_TAPS - 1 } else { s.x_at - 1 };
        s.x_at = x_at;
        s.x[x_at] = x;
        s.x[x_at + PHASE_TAPS] = x;
        for (phase, &kp) in k.iter().enumerate() {
            let len = self.h_phase_len[phase];
            let mut u = 0.0;
            for (&hv, &xv) in self.h_phase[phase][..len].iter().zip(&s.x[x_at..x_at + len]) {
                u += hv * xv;
            }
            u *= OVERSAMPLE as f64;
            let d = self.pre.run(&mut s.pre, kp * u);
            let shaped = Self::shape_driven(flavor, d);
            let v = self.post.run(&mut s.post, shaped);
            let v_at = if s.v_at == 0 { V_RING - 1 } else { s.v_at - 1 };
            s.v_at = v_at;
            s.v[v_at] = v;
            s.v[v_at + V_RING] = v;
        }
        let start = s.v_at + (OVERSAMPLE - 1);
        let mut y = 0.0;
        for (&hv, &vv) in h.iter().zip(&s.v[start..start + FIR_TAPS]) {
            y += hv * vv;
        }
        y / makeup
    }

    /// Runs one block (`0..n`) of stereo saturation: computes all 3 upsample
    /// phases together per sample, shapes into a contiguous oversampled buffer,
    /// then decimates 4 base-rate outputs at a time (0 ULP exact vs `run`).
    #[allow(clippy::too_many_arguments)]
    fn run_stereo_block(
        &mut self,
        piece: &[f64],
        n: usize,
        k_before: f64,
        k_after: f64,
        switch_os: usize,
        switch_makeup: usize,
        out: &mut [[f64; 2]],
    ) {
        let flavor = self.flavor;
        if !self.oversampled {
            for i in 0..n {
                let k0 = if OVERSAMPLE * i < switch_os { k_before } else { k_after };
                out[i] = [Self::shape(flavor, k0, piece[i]), Self::shape(flavor, k0, piece[DRIVE_BLOCK + i])];
            }
            self.started = self.started.saturating_add(n);
            return;
        }
        // Contiguous oversampled scratch: old tail `FIR_TAPS - 1` followed by `3 * n` new samples.
        // `v_buf[idx]` stores oldest-to-newest: index `FIR_TAPS - 1 + 3*i + p` is `v[3*i + p]`.
        let mut v_buf = [[0.0f64; 2]; FIR_TAPS + OVERSAMPLE * DRIVE_BLOCK];
        let delay_tail = FIR_TAPS - 1;
        // Copy previous `FIR_TAPS - 1` samples from `self.v2` (newest at `self.v2_at` -> oldest).
        for j in 0..delay_tail {
            v_buf[delay_tail - 1 - j] = self.v2[self.v2_at + j];
        }

        let len0 = self.h_phase_len[0];
        let len1 = self.h_phase_len[1];
        let len2 = self.h_phase_len[2];
        let min_len = len0.min(len1).min(len2);

        #[cfg(target_arch = "aarch64")]
        // SAFETY: NEON is mandatory on aarch64; `piece`, `x2`, `v_buf` are in bounds.
        unsafe {
            use core::arch::aarch64::*;
            let pre_b0 = vdupq_n_f64(self.pre.b[0]);
            let pre_b1 = vdupq_n_f64(self.pre.b[1]);
            let pre_b2 = vdupq_n_f64(self.pre.b[2]);
            let pre_a0 = vdupq_n_f64(self.pre.a[0]);
            let pre_a1 = vdupq_n_f64(self.pre.a[1]);
            let post_b0 = vdupq_n_f64(self.post.b[0]);
            let post_b1 = vdupq_n_f64(self.post.b[1]);
            let post_b2 = vdupq_n_f64(self.post.b[2]);
            let post_a0 = vdupq_n_f64(self.post.a[0]);
            let post_a1 = vdupq_n_f64(self.post.a[1]);
            let mut pre_z0 = vld1q_f64([self.ch[0].pre.z[0], self.ch[1].pre.z[0]].as_ptr());
            let mut pre_z1 = vld1q_f64([self.ch[0].pre.z[1], self.ch[1].pre.z[1]].as_ptr());
            let mut post_z0 = vld1q_f64([self.ch[0].post.z[0], self.ch[1].post.z[0]].as_ptr());
            let mut post_z1 = vld1q_f64([self.ch[0].post.z[1], self.ch[1].post.z[1]].as_ptr());
            let v_os = vdupq_n_f64(OVERSAMPLE as f64);
            let v_cs = vdupq_n_f64(CUBIC_SCALE);
            let v_one = vdupq_n_f64(1.0);
            let v_neg_one = vdupq_n_f64(-1.0);
            let v_c15 = vdupq_n_f64(1.5);
            let v_c05 = vdupq_n_f64(0.5);

            for i in 0..n {
                let x = [piece[i], piece[DRIVE_BLOCK + i]];
                let x_at = if self.x2_at == 0 { PHASE_TAPS - 1 } else { self.x2_at - 1 };
                self.x2_at = x_at;
                self.x2[x_at] = x;
                self.x2[x_at + PHASE_TAPS] = x;

                // All 3 upsample phases share one pass over `x2`, hiding vaddq_f64 latency.
                let u = Self::upsample3_stereo(
                    &self.h_phase[0][..len0],
                    &self.h_phase[1][..len1],
                    &self.h_phase[2][..len2],
                    min_len,
                    &self.x2[x_at..x_at + PHASE_TAPS],
                );

                let os = OVERSAMPLE * i;
                for phase in 0..OVERSAMPLE {
                    let kp = if os + phase < switch_os { k_before } else { k_after };
                    let inp = vmulq_f64(vdupq_n_f64(kp), vmulq_f64(vld1q_f64(u[phase].as_ptr()), v_os));
                    let d = vaddq_f64(vmulq_f64(pre_b0, inp), pre_z0);
                    pre_z0 = vaddq_f64(vsubq_f64(vmulq_f64(pre_b1, inp), vmulq_f64(pre_a0, d)), pre_z1);
                    pre_z1 = vsubq_f64(vmulq_f64(pre_b2, inp), vmulq_f64(pre_a1, d));
                    let sh = if flavor == 1 {
                        let cu = vmulq_f64(v_cs, d);
                        let poly = vsubq_f64(vmulq_f64(v_c15, cu), vmulq_f64(vmulq_f64(vmulq_f64(v_c05, cu), cu), cu));
                        let gt = vcgtq_f64(cu, v_one);
                        let lt = vcltq_f64(cu, v_neg_one);
                        vbslq_f64(gt, v_one, vbslq_f64(lt, v_neg_one, poly))
                    } else {
                        vld1q_f64([libm::sin(vgetq_lane_f64::<0>(d)), libm::sin(vgetq_lane_f64::<1>(d))].as_ptr())
                    };
                    let vo = vaddq_f64(vmulq_f64(post_b0, sh), post_z0);
                    post_z0 = vaddq_f64(vsubq_f64(vmulq_f64(post_b1, sh), vmulq_f64(post_a0, vo)), post_z1);
                    post_z1 = vsubq_f64(vmulq_f64(post_b2, sh), vmulq_f64(post_a1, vo));
                    vst1q_f64(v_buf[delay_tail + os + phase].as_mut_ptr(), vo);
                }
            }
            let mut t = [0.0f64; 2];
            vst1q_f64(t.as_mut_ptr(), pre_z0);
            self.ch[0].pre.z[0] = t[0];
            self.ch[1].pre.z[0] = t[1];
            vst1q_f64(t.as_mut_ptr(), pre_z1);
            self.ch[0].pre.z[1] = t[0];
            self.ch[1].pre.z[1] = t[1];
            vst1q_f64(t.as_mut_ptr(), post_z0);
            self.ch[0].post.z[0] = t[0];
            self.ch[1].post.z[0] = t[1];
            vst1q_f64(t.as_mut_ptr(), post_z1);
            self.ch[0].post.z[1] = t[0];
            self.ch[1].post.z[1] = t[1];
        }
        #[cfg(not(target_arch = "aarch64"))]
        for i in 0..n {
            let x = [piece[i], piece[DRIVE_BLOCK + i]];
            let x_at = if self.x2_at == 0 { PHASE_TAPS - 1 } else { self.x2_at - 1 };
            self.x2_at = x_at;
            self.x2[x_at] = x;
            self.x2[x_at + PHASE_TAPS] = x;

            let u = Self::upsample3_stereo(
                &self.h_phase[0][..len0],
                &self.h_phase[1][..len1],
                &self.h_phase[2][..len2],
                min_len,
                &self.x2[x_at..x_at + PHASE_TAPS],
            );

            let os = OVERSAMPLE * i;
            for phase in 0..OVERSAMPLE {
                let kp = if os + phase < switch_os { k_before } else { k_after };
                let u0 = u[phase][0] * OVERSAMPLE as f64;
                let u1 = u[phase][1] * OVERSAMPLE as f64;
                let d0 = self.pre.run(&mut self.ch[0].pre, kp * u0);
                let d1 = self.pre.run(&mut self.ch[1].pre, kp * u1);
                let sh0 = Self::shape_driven(flavor, d0);
                let sh1 = Self::shape_driven(flavor, d1);
                let v0 = self.post.run(&mut self.ch[0].post, sh0);
                let v1 = self.post.run(&mut self.ch[1].post, sh1);
                v_buf[delay_tail + os + phase] = [v0, v1];
            }
        }

        // Write final `V_RING` samples back to `self.v2` for the next block.
        let total_v = delay_tail + OVERSAMPLE * n;
        let keep = V_RING.min(total_v);
        self.v2_at = 0;
        for j in 0..keep {
            let val = v_buf[total_v - 1 - j];
            self.v2[j] = val;
            self.v2[j + V_RING] = val;
        }

        // Decimate: `y[i] = sum_{t=0..FIR_TAPS} h[t] * v_buf[delay_tail + 3*i - t]`.
        // Compute 4 base-rate outputs simultaneously to hide 3-cycle vaddq_f64 latency.
        let delay = self.delay();
        let started0 = self.started;
        let mut i = 0;
        while i + 4 <= n {
            let ys = Self::decimate4_stereo(&self.h, &v_buf, delay_tail + OVERSAMPLE * i);
            for m in 0..4 {
                if started0 + i + m < delay {
                    out[i + m] = [0.0, 0.0];
                } else {
                    let makeup = if i + m < switch_makeup { k_before } else { k_after };
                    out[i + m] = [ys[m][0] / makeup, ys[m][1] / makeup];
                }
            }
            i += 4;
        }
        while i < n {
            if started0 + i < delay {
                out[i] = [0.0, 0.0];
            } else {
                let y = Self::decimate1_stereo(&self.h, &v_buf, delay_tail + OVERSAMPLE * i);
                let makeup = if i < switch_makeup { k_before } else { k_after };
                out[i] = [y[0] / makeup, y[1] / makeup];
            }
            i += 1;
        }
        self.started = started0.saturating_add(n);
    }

    #[inline]
    fn upsample3_stereo(
        h0: &[f64],
        h1: &[f64],
        h2: &[f64],
        min_len: usize,
        hist: &[[f64; 2]],
    ) -> [[f64; 2]; OVERSAMPLE] {
        #[cfg(target_arch = "aarch64")]
        // SAFETY: NEON is mandatory on aarch64; all indices stay in bounds.
        unsafe {
            use core::arch::aarch64::*;
            let p0 = h0.as_ptr();
            let p1 = h1.as_ptr();
            let p2 = h2.as_ptr();
            let ph = hist.as_ptr().cast::<f64>();
            let mut a0 = vdupq_n_f64(0.0);
            let mut a1 = vdupq_n_f64(0.0);
            let mut a2 = vdupq_n_f64(0.0);
            for j in 0..min_len {
                let x = vld1q_f64(ph.add(2 * j));
                a0 = vaddq_f64(a0, vmulq_f64(vdupq_n_f64(*p0.add(j)), x));
                a1 = vaddq_f64(a1, vmulq_f64(vdupq_n_f64(*p1.add(j)), x));
                a2 = vaddq_f64(a2, vmulq_f64(vdupq_n_f64(*p2.add(j)), x));
            }
            for j in min_len..h0.len() {
                let x = vld1q_f64(ph.add(2 * j));
                a0 = vaddq_f64(a0, vmulq_f64(vdupq_n_f64(*p0.add(j)), x));
            }
            for j in min_len..h1.len() {
                let x = vld1q_f64(ph.add(2 * j));
                a1 = vaddq_f64(a1, vmulq_f64(vdupq_n_f64(*p1.add(j)), x));
            }
            for j in min_len..h2.len() {
                let x = vld1q_f64(ph.add(2 * j));
                a2 = vaddq_f64(a2, vmulq_f64(vdupq_n_f64(*p2.add(j)), x));
            }
            let mut out = [[0.0f64; 2]; OVERSAMPLE];
            vst1q_f64(out[0].as_mut_ptr(), a0);
            vst1q_f64(out[1].as_mut_ptr(), a1);
            vst1q_f64(out[2].as_mut_ptr(), a2);
            out
        }
        #[cfg(not(target_arch = "aarch64"))]
        {
            let _ = min_len;
            [Self::dot_stereo(h0, hist), Self::dot_stereo(h1, hist), Self::dot_stereo(h2, hist)]
        }
    }

    #[inline]
    fn decimate4_stereo(h: &[f64; FIR_TAPS], v_buf: &[[f64; 2]], base: usize) -> [[f64; 2]; 4] {
        #[cfg(target_arch = "aarch64")]
        // SAFETY: NEON is mandatory on aarch64; `base >= FIR_TAPS - 1` and
        // `base + 9 < v_buf.len()`.
        unsafe {
            use core::arch::aarch64::*;
            let ph = h.as_ptr();
            let pv = v_buf.as_ptr().cast::<f64>();
            let mut a0 = vdupq_n_f64(0.0);
            let mut a1 = vdupq_n_f64(0.0);
            let mut a2 = vdupq_n_f64(0.0);
            let mut a3 = vdupq_n_f64(0.0);
            for t in 0..FIR_TAPS {
                let hv = vdupq_n_f64(*ph.add(t));
                let idx = base - t;
                a0 = vaddq_f64(a0, vmulq_f64(hv, vld1q_f64(pv.add(2 * idx))));
                a1 = vaddq_f64(a1, vmulq_f64(hv, vld1q_f64(pv.add(2 * (idx + 3)))));
                a2 = vaddq_f64(a2, vmulq_f64(hv, vld1q_f64(pv.add(2 * (idx + 6)))));
                a3 = vaddq_f64(a3, vmulq_f64(hv, vld1q_f64(pv.add(2 * (idx + 9)))));
            }
            let mut out = [[0.0f64; 2]; 4];
            vst1q_f64(out[0].as_mut_ptr(), a0);
            vst1q_f64(out[1].as_mut_ptr(), a1);
            vst1q_f64(out[2].as_mut_ptr(), a2);
            vst1q_f64(out[3].as_mut_ptr(), a3);
            out
        }
        #[cfg(not(target_arch = "aarch64"))]
        {
            let mut out = [[0.0f64; 2]; 4];
            for (t, &hv) in h.iter().enumerate() {
                let idx = base - t;
                for (m, slot) in out.iter_mut().enumerate() {
                    let v = v_buf[idx + 3 * m];
                    slot[0] += hv * v[0];
                    slot[1] += hv * v[1];
                }
            }
            out
        }
    }

    #[inline]
    fn decimate1_stereo(h: &[f64; FIR_TAPS], v_buf: &[[f64; 2]], base: usize) -> [f64; 2] {
        let mut y = [0.0f64; 2];
        for t in 0..FIR_TAPS {
            let hv = h[t];
            let v = v_buf[base - t];
            y[0] += hv * v[0];
            y[1] += hv * v[1];
        }
        y
    }

    #[cfg(not(target_arch = "aarch64"))]
    #[inline]
    fn dot_stereo(taps: &[f64], hist: &[[f64; 2]]) -> [f64; 2] {
        let mut y0 = 0.0;
        let mut y1 = 0.0;
        for (&hv, xv) in taps.iter().zip(hist.iter()) {
            y0 += hv * xv[0];
            y1 += hv * xv[1];
        }
        [y0, y1]
    }
}

/// Sliding minimum over the last `cap` values (monotonic queue in a fixed
/// ring).
struct MinHold {
    val: Box<[f64]>,
    at: Box<[u64]>,
    head: usize,
    len: usize,
    cap: usize,
    now: u64,
}

impl MinHold {
    fn new(cap: usize) -> Self {
        MinHold {
            val: vec![0.0; cap].into_boxed_slice(),
            at: vec![0; cap].into_boxed_slice(),
            head: 0,
            len: 0,
            cap,
            now: 0,
        }
    }

    fn reset(&mut self) {
        self.head = 0;
        self.len = 0;
        self.now = 0;
    }

    /// Pushes `v` and returns the minimum of the last `cap` values pushed
    /// (values before the first push count as 1).
    fn push(&mut self, v: f64) -> f64 {
        let cap = self.cap;
        // drop values that have left the window
        while self.len > 0 && self.now - self.at[self.head] >= cap as u64 {
            self.head = if self.head + 1 == cap { 0 } else { self.head + 1 };
            self.len -= 1;
        }
        // drop values no smaller than v from the back
        while self.len > 0 {
            let sum = self.head + self.len - 1;
            let back = if sum >= cap { sum - cap } else { sum };
            if self.val[back] >= v {
                self.len -= 1;
            } else {
                break;
            }
        }
        let sum = self.head + self.len;
        let slot = if sum >= cap { sum - cap } else { sum };
        self.val[slot] = v;
        self.at[slot] = self.now;
        self.len += 1;
        self.now += 1;
        let m = self.val[self.head];
        if self.now < cap as u64 {
            m.min(1.0)
        } else {
            m
        }
    }
}

pub struct Run {
    channels: usize,
    lookahead: usize,
    true_peak: bool,
    ceiling: f64,
    floor: f64,
    tp_scale: f64,
    a_fast: f32,
    a_slow: f32,
    release_up: f32,
    release_down: f32,
    release_anchor: f32,
    fast_release_left: usize,
    fast_release_add: usize,
    fast_release: bool,
    release_became_slow: bool,
    fast_lookahead_pole: f32,
    release_decimate_1_at: usize,
    release_decimate_2_at: usize,
    release_fir_state: [f32; 2 * RELEASE_FIR_TAPS],
    release_fir_at: usize,
    release_hilbert: [[ReleaseBiquad; 2]; 2],
    release_power: Box<[f32]>,
    release_power_at: usize,
    release_power_sum: f64,
    /// Window weights, `w[j]` applies to the held target `j` frames ago.
    weight: Box<[f64]>,
    /// Precomputed `sum(weight[j] * 1.0)` in exact loop order for the unity fast path.
    weight_sum_one: f64,
    /// Ring of the last `lookahead` held targets.
    held: Box<[f64]>,
    held_at: usize,
    /// Number of consecutive `1.0` entries at the front of `held` (capped at `lookahead`).
    held_ones: usize,
    target: MinHold,
    slow: f32,
    /// Per channel: the last `lookahead` input samples (ring) and the last
    /// `TAPS` for the interpolator (ring).
    line: Box<[f32]>,
    line_at: usize,
    hist: Box<[f64]>,
    /// Interleaved stereo ring for true-peak interpolation (`[ch0, ch1]`).
    hist2: [[f64; 2]; 2 * TAPS],
    hist_at: usize,
    input_gain: f64,
    output_gain: f64,
    /// Per channel: the current drive block after the input gain and
    /// high-pass.
    piece: Box<[f64]>,
    saturation: Option<Box<Saturation>>,
    highpass: [SatSection; HIGHPASS_SECTIONS],
    highpass_sections: usize,
    highpass_state: [[SatState; HIGHPASS_SECTIONS]; MAX_CHANNELS],
}

impl Run {
    pub fn new(p: &Params, fs: f64, channels: usize) -> Run {
        let fs = if fs.is_finite() { fs.clamp(1.0, MAX_FS) } else { 48_000.0 };
        let channels = channels.clamp(1, MAX_CHANNELS);
        let lookahead = libm::round(p.lookahead_s * fs).max(1.0) as usize;
        let window = lookahead + 2 + libm::round(p.hold_s * fs) as usize;
        let mut weight = vec![0.0; lookahead].into_boxed_slice();
        for (j, w) in weight.iter_mut().enumerate() {
            *w = libm::sin(core::f64::consts::PI * (j + 1) as f64 / (lookahead + 1) as f64);
        }
        let sum: f64 = weight.iter().sum();
        weight.iter_mut().for_each(|w| *w /= sum);
        let fs_f32 = fs as f32;
        let coef = |tau: f32| 1.0 - libm::expf(-1.0 / (tau * fs_f32));
        let a_fast = coef(TAU_FAST_S as f32);
        let (highpass, highpass_sections) = if p.highpass_order > 0 {
            highpass_sections(p.highpass_order as usize, p.highpass_hz, fs)
        } else {
            ([SatSection::default(); HIGHPASS_SECTIONS], 0)
        };
        Run {
            channels,
            lookahead,
            true_peak: p.true_peak,
            ceiling: db(p.threshold_db + CEILING_TRIM_DB),
            floor: db(-p.min_fast_gain_db),
            tp_scale: db(TRUE_PEAK_SCALE_DB),
            a_fast,
            a_slow: coef(TAU_SLOW_S as f32),
            release_up: db(RELEASE_STEP_DB) as f32,
            release_down: db(-RELEASE_STEP_DB) as f32,
            release_anchor: 0.0,
            fast_release_left: 0,
            fast_release_add: libm::ceil(fs / RELEASE_ADD_RATE_HZ) as usize,
            fast_release: true,
            release_became_slow: false,
            fast_lookahead_pole: libm::powf(1.0 - a_fast, lookahead as f32),
            release_decimate_1_at: 0,
            release_decimate_2_at: 0,
            release_fir_state: [0.0; 2 * RELEASE_FIR_TAPS],
            release_fir_at: 0,
            release_hilbert: [[ReleaseBiquad::default(); 2]; 2],
            release_power: vec![
                0.0;
                libm::round(fs / RELEASE_CONTROL_DECIMATION as f64 * RELEASE_POWER_WINDOW_S).max(1.0)
                    as usize
            ]
            .into_boxed_slice(),
            release_power_at: 0,
            release_power_sum: 0.0,
            weight_sum_one: {
                let mut s = 0.0;
                for &w in &weight {
                    s += w * 1.0;
                }
                s
            },
            weight,
            held: vec![1.0; 2 * lookahead].into_boxed_slice(),
            held_at: 0,
            held_ones: lookahead,
            target: MinHold::new(window),
            slow: 1.0,
            line: vec![0.0; lookahead * channels].into_boxed_slice(),
            line_at: 0,
            hist: vec![0.0; 2 * TAPS * channels].into_boxed_slice(),
            hist2: [[0.0; 2]; 2 * TAPS],
            hist_at: 0,
            input_gain: db(p.input_gain_db),
            output_gain: db(p.output_gain_db),
            piece: vec![0.0; DRIVE_BLOCK * channels].into_boxed_slice(),
            saturation: (p.saturation_flavor != 0).then(|| Box::new(Saturation::new(p, fs, channels))),
            highpass,
            highpass_sections,
            highpass_state: [[SatState::default(); HIGHPASS_SECTIONS]; MAX_CHANNELS],
        }
    }

    pub fn reset(&mut self) {
        self.held.iter_mut().for_each(|v| *v = 1.0);
        self.held_at = 0;
        self.held_ones = self.lookahead;
        self.target.reset();
        self.slow = 1.0;
        self.release_anchor = 0.0;
        self.fast_release_left = 0;
        self.fast_release = true;
        self.release_became_slow = false;
        self.release_decimate_1_at = 0;
        self.release_decimate_2_at = 0;
        self.release_fir_state = [0.0; 2 * RELEASE_FIR_TAPS];
        self.release_fir_at = 0;
        self.release_hilbert = [[ReleaseBiquad::default(); 2]; 2];
        self.release_power.fill(0.0);
        self.release_power_at = 0;
        self.release_power_sum = 0.0;
        self.line.iter_mut().for_each(|v| *v = 0.0);
        self.line_at = 0;
        self.hist.iter_mut().for_each(|v| *v = 0.0);
        self.hist2 = [[0.0; 2]; 2 * TAPS];
        self.hist_at = 0;
        if let Some(s) = &mut self.saturation {
            s.reset();
        }
        self.highpass_state = [[SatState::default(); HIGHPASS_SECTIONS]; MAX_CHANNELS];
    }

    pub fn latency(&self) -> usize {
        self.lookahead + self.saturation.as_ref().map_or(0, |s| s.delay())
    }

    /// Advances the linked release detector by one audio-rate sample.
    #[inline]
    fn release_control(&mut self, linked: f32) {
        let at = if self.release_fir_at == 0 { RELEASE_FIR_TAPS - 1 } else { self.release_fir_at - 1 };
        self.release_fir_at = at;
        self.release_fir_state[at] = linked;
        self.release_fir_state[at + RELEASE_FIR_TAPS] = linked;
        if self.release_decimate_1_at == 0 {
            let mut filtered = 0.0f32;
            let hist = &self.release_fir_state[at..at + RELEASE_FIR_TAPS];
            #[cfg(target_arch = "aarch64")]
            // SAFETY: NEON is mandatory on aarch64; both slices have length RELEASE_FIR_TAPS (31).
            unsafe {
                use core::arch::aarch64::*;
                let pt = RELEASE_FIR.as_ptr();
                let ph = hist.as_ptr();
                let mut i = 0;
                while i + 4 <= RELEASE_FIR_TAPS {
                    let prod = vmulq_f32(vld1q_f32(pt.add(i)), vld1q_f32(ph.add(i)));
                    filtered += vgetq_lane_f32::<0>(prod);
                    filtered += vgetq_lane_f32::<1>(prod);
                    filtered += vgetq_lane_f32::<2>(prod);
                    filtered += vgetq_lane_f32::<3>(prod);
                    i += 4;
                }
                while i < RELEASE_FIR_TAPS {
                    filtered += *pt.add(i) * *ph.add(i);
                    i += 1;
                }
            }
            #[cfg(not(target_arch = "aarch64"))]
            for (&tap, &hv) in RELEASE_FIR.iter().zip(hist) {
                filtered += tap * hv;
            }

            let mut quadrature = [filtered; 2];
            for ((value, states), coefficients) in
                quadrature.iter_mut().zip(self.release_hilbert.iter_mut()).zip(RELEASE_HILBERT.iter())
            {
                for (state, coefficient) in states.iter_mut().zip(coefficients) {
                    *value = state.run(coefficient, *value);
                }
            }
            let magnitude = libm::sqrtf(quadrature[0] * quadrature[0] + quadrature[1] * quadrature[1]);

            if self.release_decimate_2_at == 0 {
                let was_fast = self.fast_release;
                let value = magnitude * magnitude;
                self.release_power_sum -= f64::from(self.release_power[self.release_power_at]);
                self.release_power_sum += f64::from(value);
                self.release_power[self.release_power_at] = value;
                let next_at = self.release_power_at + 1;
                self.release_power_at = if next_at == self.release_power.len() { 0 } else { next_at };
                let level = (self.release_power_sum / self.release_power.len() as f64 + RELEASE_POWER_FLOOR) as f32;
                if level > self.release_anchor * self.release_up {
                    self.release_anchor = level;
                    self.fast_release_left = self.fast_release_left.saturating_add(self.fast_release_add);
                } else if level < self.release_anchor * self.release_down {
                    self.release_anchor = level;
                }
                self.fast_release = self.fast_release_left > 0;
                self.fast_release_left = self.fast_release_left.saturating_sub(1);
                self.release_became_slow = was_fast && !self.fast_release;
            }
            self.release_decimate_2_at =
                if self.release_decimate_2_at + 1 == RELEASE_DECIMATE_2 { 0 } else { self.release_decimate_2_at + 1 };
        }
        self.release_decimate_1_at =
            if self.release_decimate_1_at + 1 == RELEASE_DECIMATE_1 { 0 } else { self.release_decimate_1_at + 1 };
    }

    /// The linked gain for this frame, given the newest input frame.
    #[inline]
    fn gain(&mut self, peak: f64) -> f64 {
        let t = if peak > self.ceiling { self.ceiling / peak } else { 1.0 };
        // `slow_target` has window 1, so its sliding minimum is always the input.
        let u = (t / self.floor).min(1.0) as f32;
        if self.release_became_slow && u > 0.99 {
            // The native 10x/4x coefficient return is aligned to the start
            // of the look-ahead interval. Undo the fast-pole moves made over
            // that interval when the held coefficient changes to slow.
            self.slow = 1.0 - (1.0 - self.slow) / self.fast_lookahead_pole;
            self.release_became_slow = false;
        }
        if u < self.slow {
            self.slow = u;
        } else {
            let a = if self.fast_release { self.a_fast } else { self.a_slow };
            self.slow += a * (u - self.slow);
        }
        let h = self.target.push(f64::from(self.slow) * t.max(self.floor));
        let l = self.lookahead;
        let held_at = if self.held_at == 0 { l - 1 } else { self.held_at - 1 };
        self.held_at = held_at;
        self.held[held_at] = h;
        self.held[held_at + l] = h;
        if h.to_bits() == 1.0f64.to_bits() {
            if self.held_ones < l {
                self.held_ones += 1;
            }
            if self.held_ones == l {
                return self.weight_sum_one.min(1.0);
            }
        } else {
            self.held_ones = 0;
        }
        let mut g = 0.0;
        #[cfg(target_arch = "aarch64")]
        // SAFETY: NEON is mandatory on aarch64; `weight.len() == l` and `held_at + l <= 2 * l`.
        unsafe {
            use core::arch::aarch64::*;
            let pw = self.weight.as_ptr();
            let ph = self.held.as_ptr().add(held_at);
            let mut j = 0;
            while j + 2 <= l {
                let prod = vmulq_f64(vld1q_f64(pw.add(j)), vld1q_f64(ph.add(j)));
                g += vgetq_lane_f64::<0>(prod);
                g += vgetq_lane_f64::<1>(prod);
                j += 2;
            }
            if j < l {
                g += *pw.add(j) * *ph.add(j);
            }
        }
        #[cfg(not(target_arch = "aarch64"))]
        for (&w, &hv) in self.weight.iter().zip(&self.held[held_at..held_at + l]) {
            g += w * hv;
        }
        g.min(1.0)
    }

    /// In-place on `channels` buffers of at least `frames` samples.
    ///
    /// The call is run in blocks of at most [`DRIVE_BLOCK`] frames from its
    /// first frame, as the unit renders a call: each block is measured
    /// first and shaped with its own drive.
    pub fn process(&mut self, bufs: &mut [&mut [f32]], frames: usize) {
        let ch = self.channels.min(bufs.len());
        let frames = bufs[..ch].iter().fold(frames, |n, b| n.min(b.len()));
        let mut at = 0;
        while at < frames {
            let n = DRIVE_BLOCK.min(frames - at);
            self.process_block(bufs, ch, at, n);
            at += n;
        }
    }

    /// Computes BS.1770 4-phase stereo true-peak magnitudes for `sat_buf[..n]`
    /// into `peaks[..n]`, updating `self.hist2` / `self.hist_at`.
    /// Outlined to eliminate register spills in `process_block` and unrolled
    /// 2 frames at a time (0 ULP exact vs per-frame loop).
    #[allow(clippy::needless_range_loop)]
    #[inline(never)]
    fn true_peak_stereo_block(&mut self, sat_buf: &[[f64; 2]], n: usize, peaks: &mut [f64]) {
        let mut xbuf = [[0.0f64; 2]; TAPS - 1 + DRIVE_BLOCK];
        let tail = TAPS - 1;
        // `self.hist2[self.hist_at + j]` is oldest-increasing (newest at `hist_at`).
        // Store oldest-to-newest in `xbuf` so frame `i`'s `t`-th oldest sample is `xbuf[tail + i - t]`.
        for j in 0..tail {
            xbuf[tail - 1 - j] = self.hist2[self.hist_at + j];
        }
        xbuf[tail..tail + n].copy_from_slice(&sat_buf[..n]);
        let total = tail + n;
        let keep = TAPS.min(total);
        self.hist_at = 0;
        for j in 0..keep {
            let v = xbuf[total - 1 - j];
            self.hist2[j] = v;
            self.hist2[j + TAPS] = v;
        }
        let tp_scale = self.tp_scale;
        #[cfg(target_arch = "aarch64")]
        // SAFETY: NEON is mandatory on aarch64; `tail + i - t` stays in `0..tail + n`.
        unsafe {
            use core::arch::aarch64::*;
            let px = xbuf.as_ptr().cast::<f64>();
            let mut i = 0;
            while i + 4 <= n {
                let base = tail + i;
                let mut a0 = vdupq_n_f64(0.0);
                let mut a1 = vdupq_n_f64(0.0);
                let mut a2 = vdupq_n_f64(0.0);
                let mut a3 = vdupq_n_f64(0.0);
                let mut b0 = vdupq_n_f64(0.0);
                let mut b1 = vdupq_n_f64(0.0);
                let mut b2 = vdupq_n_f64(0.0);
                let mut b3 = vdupq_n_f64(0.0);
                let mut c0 = vdupq_n_f64(0.0);
                let mut c1 = vdupq_n_f64(0.0);
                let mut c2 = vdupq_n_f64(0.0);
                let mut c3 = vdupq_n_f64(0.0);
                let mut d0 = vdupq_n_f64(0.0);
                let mut d1 = vdupq_n_f64(0.0);
                let mut d2 = vdupq_n_f64(0.0);
                let mut d3 = vdupq_n_f64(0.0);
                let mut h0 = vld1q_f64(px.add(2 * base));
                let mut h1 = vld1q_f64(px.add(2 * (base + 1)));
                let mut h2 = vld1q_f64(px.add(2 * (base + 2)));
                let mut h3 = vld1q_f64(px.add(2 * (base + 3)));
                for t in 0..TAPS {
                    let k0 = vdupq_n_f64(BS1770_PHASES[0][t]);
                    let k1 = vdupq_n_f64(BS1770_PHASES[1][t]);
                    let k2 = vdupq_n_f64(BS1770_PHASES[2][t]);
                    let k3 = vdupq_n_f64(BS1770_PHASES[3][t]);
                    a0 = vaddq_f64(a0, vmulq_f64(k0, h0));
                    b0 = vaddq_f64(b0, vmulq_f64(k0, h1));
                    c0 = vaddq_f64(c0, vmulq_f64(k0, h2));
                    d0 = vaddq_f64(d0, vmulq_f64(k0, h3));
                    a1 = vaddq_f64(a1, vmulq_f64(k1, h0));
                    b1 = vaddq_f64(b1, vmulq_f64(k1, h1));
                    c1 = vaddq_f64(c1, vmulq_f64(k1, h2));
                    d1 = vaddq_f64(d1, vmulq_f64(k1, h3));
                    a2 = vaddq_f64(a2, vmulq_f64(k2, h0));
                    b2 = vaddq_f64(b2, vmulq_f64(k2, h1));
                    c2 = vaddq_f64(c2, vmulq_f64(k2, h2));
                    d2 = vaddq_f64(d2, vmulq_f64(k2, h3));
                    a3 = vaddq_f64(a3, vmulq_f64(k3, h0));
                    b3 = vaddq_f64(b3, vmulq_f64(k3, h1));
                    c3 = vaddq_f64(c3, vmulq_f64(k3, h2));
                    d3 = vaddq_f64(d3, vmulq_f64(k3, h3));
                    if t + 1 < TAPS {
                        h3 = h2;
                        h2 = h1;
                        h1 = h0;
                        h0 = vld1q_f64(px.add(2 * (base - t - 1)));
                    }
                }
                let bests = [
                    vmaxnmq_f64(vmaxnmq_f64(vabsq_f64(a0), vabsq_f64(a1)), vmaxnmq_f64(vabsq_f64(a2), vabsq_f64(a3))),
                    vmaxnmq_f64(vmaxnmq_f64(vabsq_f64(b0), vabsq_f64(b1)), vmaxnmq_f64(vabsq_f64(b2), vabsq_f64(b3))),
                    vmaxnmq_f64(vmaxnmq_f64(vabsq_f64(c0), vabsq_f64(c1)), vmaxnmq_f64(vabsq_f64(c2), vabsq_f64(c3))),
                    vmaxnmq_f64(vmaxnmq_f64(vabsq_f64(d0), vabsq_f64(d1)), vmaxnmq_f64(vabsq_f64(d2), vabsq_f64(d3))),
                ];
                for m in 0..4 {
                    let x = sat_buf[i + m];
                    let p0 = libm::fabs(x[0]).max(tp_scale * vgetq_lane_f64::<0>(bests[m]));
                    let p1 = libm::fabs(x[1]).max(tp_scale * vgetq_lane_f64::<1>(bests[m]));
                    peaks[i + m] = p0.max(p1);
                }
                i += 4;
            }
            while i < n {
                let base0 = tail + i;
                let mut a0 = vdupq_n_f64(0.0);
                let mut a1 = vdupq_n_f64(0.0);
                let mut a2 = vdupq_n_f64(0.0);
                let mut a3 = vdupq_n_f64(0.0);
                for t in 0..TAPS {
                    let h0 = vld1q_f64(px.add(2 * (base0 - t)));
                    a0 = vaddq_f64(a0, vmulq_f64(vdupq_n_f64(BS1770_PHASES[0][t]), h0));
                    a1 = vaddq_f64(a1, vmulq_f64(vdupq_n_f64(BS1770_PHASES[1][t]), h0));
                    a2 = vaddq_f64(a2, vmulq_f64(vdupq_n_f64(BS1770_PHASES[2][t]), h0));
                    a3 = vaddq_f64(a3, vmulq_f64(vdupq_n_f64(BS1770_PHASES[3][t]), h0));
                }
                let best0 =
                    vmaxnmq_f64(vmaxnmq_f64(vabsq_f64(a0), vabsq_f64(a1)), vmaxnmq_f64(vabsq_f64(a2), vabsq_f64(a3)));
                let x0 = sat_buf[i];
                let p00 = libm::fabs(x0[0]).max(tp_scale * vgetq_lane_f64::<0>(best0));
                let p01 = libm::fabs(x0[1]).max(tp_scale * vgetq_lane_f64::<1>(best0));
                peaks[i] = p00.max(p01);
                i += 1;
            }
        }
        #[cfg(not(target_arch = "aarch64"))]
        for i in 0..n {
            let base = tail + i;
            let (mut p00, mut p10, mut p20, mut p30) = (0.0, 0.0, 0.0, 0.0);
            let (mut p01, mut p11, mut p21, mut p31) = (0.0, 0.0, 0.0, 0.0);
            for t in 0..TAPS {
                let h = xbuf[base - t];
                p00 += BS1770_PHASES[0][t] * h[0];
                p10 += BS1770_PHASES[1][t] * h[0];
                p20 += BS1770_PHASES[2][t] * h[0];
                p30 += BS1770_PHASES[3][t] * h[0];
                p01 += BS1770_PHASES[0][t] * h[1];
                p11 += BS1770_PHASES[1][t] * h[1];
                p21 += BS1770_PHASES[2][t] * h[1];
                p31 += BS1770_PHASES[3][t] * h[1];
            }
            let b0 = libm::fabs(p00).max(libm::fabs(p10)).max(libm::fabs(p20)).max(libm::fabs(p30));
            let b1 = libm::fabs(p01).max(libm::fabs(p11)).max(libm::fabs(p21)).max(libm::fabs(p31));
            let x = sat_buf[i];
            peaks[i] = libm::fabs(x[0]).max(tp_scale * b0).max(libm::fabs(x[1]).max(tp_scale * b1));
        }
    }

    /// Frames `at..at + n` of the call: one drive block.
    fn process_block(&mut self, bufs: &mut [&mut [f32]], ch: usize, at: usize, n: usize) {
        for (c, b) in bufs[..ch].iter().enumerate() {
            let state = &mut self.highpass_state[c];
            for (i, v) in self.piece[c * DRIVE_BLOCK..c * DRIVE_BLOCK + n].iter_mut().enumerate() {
                let s = b[at + i];
                let mut x = if s.is_finite() { f64::from(s) } else { 0.0 };
                x *= self.input_gain;
                for (section, st) in self.highpass[..self.highpass_sections].iter().zip(state.iter_mut()) {
                    x = section.run(st, x);
                }
                *v = x;
            }
        }
        // the previous block's drive and this block's (measured first)
        let (mut k_before, mut k_after, mut switch_os, mut switch_makeup) = (1.0, 1.0, 0, 0);
        if let Some(s) = &mut self.saturation {
            if ch == 2 && self.channels == 2 {
                s.measure_stereo(&self.piece, n);
            } else {
                for i in 0..n {
                    for c in 0..ch {
                        s.measure(c, self.piece[c * DRIVE_BLOCK + i]);
                    }
                }
            }
            k_before = s.k;
            s.pos = n;
            s.end_block();
            k_after = s.k;
            if s.oversampled {
                (switch_os, switch_makeup) = (DRIVE_SWITCH_OS, MAKEUP_SWITCH);
            }
        }
        let l = self.lookahead;
        if ch == 2 && self.channels == 2 {
            let mut sat_buf = [[0.0f64; 2]; DRIVE_BLOCK];
            if let Some(s) = &mut self.saturation {
                s.run_stereo_block(&self.piece, n, k_before, k_after, switch_os, switch_makeup, &mut sat_buf[..n]);
            } else {
                for (i, slot) in sat_buf.iter_mut().enumerate().take(n) {
                    *slot = [self.piece[i], self.piece[DRIVE_BLOCK + i]];
                }
            }
            let mut peaks = [0.0f64; DRIVE_BLOCK];
            if self.true_peak {
                self.true_peak_stereo_block(&sat_buf[..n], n, &mut peaks[..n]);
            } else {
                for i in 0..n {
                    let x = sat_buf[i];
                    let hist_at = if self.hist_at == 0 { TAPS - 1 } else { self.hist_at - 1 };
                    self.hist_at = hist_at;
                    self.hist2[hist_at] = x;
                    self.hist2[hist_at + TAPS] = x;
                    peaks[i] = libm::fabs(x[0]).max(libm::fabs(x[1]));
                }
            }
            for i in 0..n {
                let x = sat_buf[i];
                let linked = (x[0] as f32) + (x[1] as f32);
                self.release_control(linked);
                let g = self.gain(peaks[i]);
                let line_at = self.line_at;
                let d0 = self.line[line_at];
                let d1 = self.line[l + line_at];
                self.line[line_at] = x[0] as f32;
                self.line[l + line_at] = x[1] as f32;
                bufs[0][at + i] = (f64::from(d0) * g * self.output_gain) as f32;
                bufs[1][at + i] = (f64::from(d1) * g * self.output_gain) as f32;
                self.line_at = if line_at + 1 == l { 0 } else { line_at + 1 };
            }
            return;
        }
        for i in 0..n {
            let mut peak = 0.0f64;
            let mut linked = 0.0f32;
            let mut frame = [0.0f64; MAX_CHANNELS];
            let hist_at = if self.hist_at == 0 { TAPS - 1 } else { self.hist_at - 1 };
            self.hist_at = hist_at;
            for (c, slot) in frame[..ch].iter_mut().enumerate() {
                let mut x = self.piece[c * DRIVE_BLOCK + i];
                if let Some(s) = &mut self.saturation {
                    // the block's drive takes over inside the shaper from
                    // oversampled sample `switch_os` of the block and as
                    // the 1/k make-up from output frame `switch_makeup`
                    let os = OVERSAMPLE * i;
                    let k = core::array::from_fn(|p| if os + p < switch_os { k_before } else { k_after });
                    let makeup = if i < switch_makeup { k_before } else { k_after };
                    x = s.run(c, x, k, makeup);
                    if s.started < s.delay() {
                        x = 0.0;
                    }
                }
                *slot = x;
                let hist = &mut self.hist[c * (2 * TAPS)..(c + 1) * (2 * TAPS)];
                hist[hist_at] = x;
                hist[hist_at + TAPS] = x;
                let mut a = libm::fabs(x);
                if self.true_peak {
                    let win = &hist[hist_at..hist_at + TAPS];
                    let mut best = 0.0f64;
                    for phase in &BS1770_PHASES {
                        let mut acc = 0.0;
                        for (&coef, &hv) in phase.iter().zip(win.iter()) {
                            acc += coef * hv;
                        }
                        best = best.max(libm::fabs(acc));
                    }
                    a = a.max(self.tp_scale * best);
                }
                peak = peak.max(a);
                linked += x as f32;
            }
            if let Some(s) = &mut self.saturation {
                s.started = s.started.saturating_add(1);
            }
            self.release_control(linked);
            let g = self.gain(peak);
            for (c, b) in bufs[..ch].iter_mut().enumerate() {
                let slot = c * l + self.line_at;
                let delayed = self.line[slot];
                self.line[slot] = frame[c] as f32;
                b[at + i] = (f64::from(delayed) * g * self.output_gain) as f32;
            }
            self.line_at = if self.line_at + 1 == l { 0 } else { self.line_at + 1 };
        }
    }
}

fn db(v: f64) -> f64 {
    libm::pow(10.0, v / 20.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec::Vec;
    use proptest::prelude::*;

    fn params(threshold_db: f64, true_peak: bool) -> Params {
        Params {
            lookahead_s: 0.0005,
            hold_s: 0.0005,
            threshold_db,
            min_fast_gain_db: 20.0,
            true_peak,
            saturation_mode: 0,
            saturation_flavor: 0,
            saturation_ceiling_db: 0.0,
            deesser_hz: 0.0,
            deesser_db: 0.0,
            deesser_q: 0.0,
            input_gain_db: 0.0,
            output_gain_db: 0.0,
            highpass_order: 0,
            highpass_hz: 0.0,
            highpass_location: 0,
        }
    }

    fn render(p: &Params, chans: &[Vec<f32>]) -> Vec<Vec<f32>> {
        let mut r = Run::new(p, 48_000.0, chans.len());
        let mut out: Vec<Vec<f32>> = chans.to_vec();
        let mut refs: Vec<&mut [f32]> = out.iter_mut().map(|v| v.as_mut_slice()).collect();
        let n = refs[0].len();
        r.process(&mut refs, n);
        out
    }

    #[test]
    fn highpass_is_a_butterworth_at_the_input() {
        let mut p = params(0.0, false);
        p.highpass_order = 3;
        p.highpass_hz = 40.0;
        let mut w = [0.0; Params::WORDS];
        p.to_words(&mut w);
        assert_eq!(Params::from_words(&w[..Params::HIGHPASS_WORDS]), Some(p));
        assert_eq!(Params::from_words(&w), Some(p));
        let mut bad = w;
        bad[12] = 1.0; // output location is not carried
        assert_eq!(Params::from_words(&bad), None);
        bad = w;
        bad[10] = 11.0;
        assert_eq!(Params::from_words(&bad), None);
        // below the threshold: the corner is 3 dB down, the pass band flat,
        // an octave under the corner 18 dB down (third order)
        for (f, want) in [(40.0, -3.0103), (1000.0, 0.0), (20.0, -18.1)] {
            let n = 96_000;
            let x: Vec<f32> = (0..n)
                .map(|k| 0.01 * libm::sin(2.0 * core::f64::consts::PI * f * k as f64 / 48_000.0) as f32)
                .collect();
            let y = render(&p, core::slice::from_ref(&x));
            let rms = |v: &[f32]| libm::sqrt(v.iter().map(|s| f64::from(*s).powi(2)).sum::<f64>() / v.len() as f64);
            let g = 20.0 * libm::log10(rms(&y[0][n / 2..]) / rms(&x[n / 2..]));
            assert!((g - want).abs() < 0.05, "{f} Hz: {g}");
        }
    }

    #[test]
    fn flavor_one_is_the_cubic_soft_clipper_in_the_drive_frame() {
        // small-signal slope 1.5 s (+0.10 dB), cubic term 0.5 s^3 k^2
        for k in [1.0, K_MIN] {
            let y = |x: f64| Saturation::shape(1, k, x);
            assert!((y(1e-4) / 1e-4 - 1.5 * CUBIC_SCALE).abs() < 1e-8);
            let x = 0.9;
            let want = 1.5 * CUBIC_SCALE * x - 0.5 * CUBIC_SCALE.powi(3) * k * k * x * x * x;
            assert!((y(x) - want).abs() < 1e-12);
            // odd, and flat past the knee
            assert_eq!(y(-x), -y(x));
            assert_eq!(Saturation::shape(1, k, 10.0), 1.0 / k);
        }
        assert!((Saturation::shape(2, 1.0, 0.5) - libm::sin(0.5)).abs() < 1e-15);
    }

    #[test]
    fn release_control_fir_is_symmetric() {
        for i in 0..RELEASE_FIR_TAPS {
            assert_eq!(RELEASE_FIR[i].to_bits(), RELEASE_FIR[RELEASE_FIR_TAPS - 1 - i].to_bits());
        }
    }

    #[test]
    fn release_control_cadence_and_reset_are_stable() {
        let p = params(0.0, false);
        let mut run = Run::new(&p, 48_000.0, 2);
        for _ in 0..512 {
            run.release_control(0.002);
        }
        assert_eq!(run.release_decimate_1_at, 0);
        assert_eq!(run.release_decimate_2_at, 8);
        run.reset();
        assert_eq!(run.release_decimate_1_at, 0);
        assert_eq!(run.release_decimate_2_at, 0);
        assert!(run.release_fir_state.iter().all(|value| *value == 0.0));
    }

    #[test]
    fn gain_stages_surround_the_detector_and_delay() {
        let mut p = params(-12.0, false);
        p.input_gain_db = 6.0;
        p.output_gain_db = -3.0;
        let x: Vec<f32> = (0..2048).map(|k| if k < 512 { 0.6 } else { 0.01 }).collect();
        let scaled: Vec<f32> = x.iter().map(|x| (f64::from(*x) * db(p.input_gain_db)) as f32).collect();
        let y = render(&p, &[x]);
        let mut reference = p;
        reference.input_gain_db = 0.0;
        reference.output_gain_db = 0.0;
        let expected = render(&reference, &[scaled]);
        for (a, b) in y[0].iter().zip(&expected[0]) {
            assert!((f64::from(*a) - f64::from(*b) * db(p.output_gain_db)).abs() < 1e-6);
        }
    }

    #[test]
    fn words_round_trip_and_refuse() {
        let p = params(-2.0, true);
        let mut w = [0.0; Params::WORDS];
        p.to_words(&mut w);
        assert_eq!(Params::from_words(&w), Some(p));
        assert_eq!(Params::from_words(&w[..Params::LEGACY_WORDS]), Some(p));
        w[4] = 0.5;
        assert_eq!(Params::from_words(&w), None);
        w[4] = 0.0;
        w[0] = 0.01;
        assert_eq!(Params::from_words(&w), None);
        assert_eq!(Params::from_words(&w[..4]), None);
    }

    #[test]
    fn below_threshold_is_a_pure_delay() {
        let x: Vec<f32> = (0..2000).map(|k| 0.5 * libm::sin(k as f64 * 0.05) as f32).collect();
        let y = render(&params(0.0, false), &[x.clone(), x.clone()]);
        let r = Run::new(&params(0.0, false), 48_000.0, 2);
        let l = r.latency();
        assert_eq!(l, 24);
        for k in 0..2000 - l {
            assert_eq!(y[0][k + l], x[k]);
            assert_eq!(y[1][k + l], x[k]);
        }
    }

    #[test]
    fn impulse_gain_shape_and_link() {
        // a lone +12 dB sample on channel 0: the linked gain ramps over the
        // look-ahead, holds, ramps back, and channel 1 follows it.
        let n = 400;
        let mut a = vec![0.0f32; n];
        a[100] = 4.0;
        let probe = vec![0.001f32; n];
        let y = render(&params(0.0, false), &[a, probe]);
        let g: Vec<f64> = y[1].iter().map(|v| f64::from(*v) / 0.001).collect();
        let c = db(CEILING_TRIM_DB) / 4.0;
        assert!((g[99] - 1.0).abs() < 1e-6);
        assert!(g[100] < 1.0 && g[100] > 0.99);
        for (k, v) in g.iter().enumerate().take(150).skip(123) {
            assert!((v - c).abs() < 1e-6, "hold at {k}: {v}");
        }
        assert!(g[150] > c && (g[172] - 1.0).abs() > 1e-6 && (g[173] - 1.0).abs() < 1e-6);
        assert!(f64::from(y[0][124]) <= db(CEILING_TRIM_DB) + 1e-6);
    }

    #[test]
    fn slow_gain_takes_the_reduction_past_min_fast_gain() {
        // +32 dB sample: 20 dB fast, 12 dB slow; after the fast stage
        // releases the slow gain is left and recovers slowly.
        let n = 3000;
        let mut a = vec![0.0f32; n];
        a[100] = 40.0;
        let probe = vec![0.001f32; n];
        let y = render(&params(0.0, false), &[a, probe]);
        let g = |k: usize| f64::from(y[1][k]) / 0.001;
        assert!((g(124) - db(CEILING_TRIM_DB) / 40.0).abs() < 1e-6);
        let s = g(180);
        assert!(s > 0.24 && s < 0.26, "{s}");
        assert!(g(2000) > s && g(2000) < 0.5);
    }

    #[test]
    fn true_peak_reads_intersample_peaks() {
        // a held DC level reads 1.0016 x the true-peak scale in true-peak mode
        let n = 600;
        let a = vec![2.0f32; n];
        let probe = vec![0.001f32; n];
        let y = render(&params(0.0, true), &[a, probe]);
        let g = f64::from(y[1][500]) / 0.001;
        let sum: f64 = BS1770[0].iter().sum();
        let want = db(CEILING_TRIM_DB) / (2.0 * sum * db(TRUE_PEAK_SCALE_DB));
        assert!((g - want).abs() < 1e-6, "{g} {want}");
    }

    fn saturating(mode: u32) -> Params {
        let mut p = params(0.0, false);
        p.lookahead_s = 0.001;
        p.saturation_mode = mode;
        p.saturation_flavor = 2;
        p.saturation_ceiling_db = 0.3;
        p.deesser_hz = 10_000.0;
        p.deesser_db = 10.0;
        p.deesser_q = 1.0;
        p
    }

    fn tone_gain(p: &Params, f: f64, amp: f64) -> f64 {
        let n = 24_000;
        let x: Vec<f32> =
            (0..n).map(|k| (amp * libm::sin(2.0 * core::f64::consts::PI * f * k as f64 / 48_000.0)) as f32).collect();
        let y = render(p, &[x]);
        let (mut c, mut s) = (0.0, 0.0);
        let l = Run::new(p, 48_000.0, 1).latency();
        for (k, v) in y[0].iter().enumerate().skip(n / 2) {
            let ph = 2.0 * core::f64::consts::PI * f * (k - l) as f64 / 48_000.0;
            c += f64::from(*v) * libm::cos(ph);
            s += f64::from(*v) * libm::sin(ph);
        }
        libm::sqrt(c * c + s * s) * 2.0 / (n / 2) as f64 / amp
    }

    #[test]
    fn saturation_low_level_response_is_linear_phase_and_cut_by_mode() {
        for mode in 1..=7 {
            let p = saturating(mode);
            let r = Run::new(&p, 48_000.0, 1);
            assert_eq!(r.latency(), 48 + SATURATION_DELAY);
            let mut x = vec![0.0f32; 400];
            x[100] = 1e-4;
            let y = render(&p, &[x]);
            let c = 100 + r.latency();
            let sum: f64 = y[0].iter().map(|v| f64::from(*v) / 1e-4).sum();
            assert!((sum - 1.0).abs() < 1e-4, "mode {mode}: dc {sum}");
            for d in 1..30 {
                let (a, b) = (f64::from(y[0][c - d]), f64::from(y[0][c + d]));
                assert!((a - b).abs() < 1e-9, "mode {mode}: asymmetric at {d}: {a} {b} centre {}", y[0][c]);
            }
            // the composite is the low pass applied twice: -12 dB at its cut
            let cut = 19_000.0 - 1_000.0 * f64::from(mode);
            let g = tone_gain(&p, cut, 1e-3);
            assert!((20.0 * libm::log10(g) + 12.04).abs() < 0.2, "mode {mode}: {} dB at {cut}", 20.0 * libm::log10(g));
        }
        assert!(20.0 * libm::log10(tone_gain(&saturating(3), 20_000.0, 1e-3)) < -60.0);
    }

    #[test]
    fn saturation_drive_follows_high_band_content() {
        // a low tone settles at the soft drive, a 5 kHz one at full drive
        // (cut by the de-esser), so the 5 kHz tone compresses less
        let mut p = saturating(3);
        p.threshold_db = 6.0;
        let comp = |f: f64, d: f64| 20.0 * libm::log10(tone_gain(&p, f, 0.5) / tone_gain(&p, f, 1e-3)) - d;
        let lf = comp(300.0, 0.0);
        // sin(k u) / k with k = 9/16 at amplitude 0.5: 2 J1(z) / z
        let z: f64 = K_MIN * 0.5;
        let want = 20.0 * libm::log10(1.0 - z * z / 8.0 + z * z * z * z / 192.0);
        assert!((lf - want).abs() < 0.002, "{lf} {want}");
        let mut r = Run::new(&p, 48_000.0, 1);
        let mut x: Vec<f32> = (0..48_000)
            .map(|k| (0.5 * libm::sin(2.0 * core::f64::consts::PI * 5_000.0 * k as f64 / 48_000.0)) as f32)
            .collect();
        r.process(&mut [&mut x[..]], 48_000);
        assert_eq!(r.saturation.as_ref().map(|s| s.k), Some(1.0));
    }

    #[test]
    fn non_finite_input_is_silence() {
        let mut a = vec![0.1f32; 64];
        a[10] = f32::NAN;
        a[11] = f32::INFINITY;
        let y = render(&params(0.0, true), &[a]);
        assert!(y[0].iter().all(|v| v.is_finite() && v.abs() <= 0.1));
    }

    proptest! {
        #[test]
        fn sample_ceiling_holds(
            thr in -6.0f64..0.0,
            tp in any::<bool>(),
            mfg in 3.0f64..30.0,
            hold in 0.0f64..0.002,
            seed in any::<u64>(),
            level_db in -10.0f64..40.0,
            ch in 1usize..5,
        ) {
            let p = Params {
                lookahead_s: 0.0005,
                hold_s: hold,
                threshold_db: thr,
                min_fast_gain_db: mfg,
                true_peak: tp,
                saturation_mode: 0,
                saturation_flavor: 0,
                saturation_ceiling_db: 0.0,
                deesser_hz: 0.0,
                deesser_db: 0.0,
                deesser_q: 0.0,
            input_gain_db: 0.0,
            output_gain_db: 0.0,
            highpass_order: 0,
            highpass_hz: 0.0,
            highpass_location: 0,
            };
            let mut s = seed | 1;
            let amp = db(level_db);
            let chans: Vec<Vec<f32>> = (0..ch).map(|_| (0..1500).map(|k| {
                s ^= s << 13; s ^= s >> 7; s ^= s << 17;
                let r = (s >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0;
                let burst = if (k / 200) % 2 == 0 { 1.0 } else { 0.05 };
                (amp * burst * r) as f32
            }).collect()).collect();
            let y = render(&p, &chans);
            let c = db(thr + CEILING_TRIM_DB) * (1.0 + 1e-6);
            for v in y.iter().flatten() {
                prop_assert!(v.is_finite() && f64::from(v.abs()) <= c, "{v} > {c}");
            }
        }
    }
}
