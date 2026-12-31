// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! The linked four-band dynamics box used ahead of speaker protection.
//!
//! The parameter compiler supplies the Audio Unit's saved controls.  This
//! module contains no machine tuning.  Detection uses the Butterworth half
//! of each Linkwitz-Riley band and is linked by taking the largest channel
//! magnitude.  Algorithms zero through two measure a phase-invariant complex
//! envelope; algorithm three retains the real-waveform estimator.  Overshoot
//! compensation sends each band-local detector signal through the same
//! four-band analysis bank once more and max-links that separate magnitude
//! arm into the ordinary detector state.  Audio filtering and saturation
//! remain per channel.
//! Construction owns all storage; [`Run::process`] allocates
//! nothing and accepts arbitrary frame counts.

use crate::MAX_CHANNELS;

pub const BANDS: usize = 4;
const XOVERS: usize = BANDS - 1;
pub const MAX_AUTOMATION_POINTS: usize = 16;
const MAX_FILTERS: usize = 32;
const MAX_DETECTOR_FILTERS: usize = 10;
const MAX_DETECTOR_WINDOW: usize = 1921;
const QUADRATURE_STAGES: usize = 4;
const MAX_GAIN_SRC_TAPS: usize = 225;
/// The pre-stage bound (+120 dBFS): garbage only, never a program level.
const INPUT_BOUND: f32 = crate::prestage::INPUT_BOUND;
const CURVE_POINTS: usize = 11;

/// Processing selected for one analysis band.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u32)]
pub enum BandMode {
    #[default]
    Active = 0,
    Pass = 1,
    Mute = 2,
}

/// The three piecewise level branches and gain staging of one band.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Band {
    pub mode: BandMode,
    pub down_threshold_db: f64,
    pub down_ratio: f64,
    /// Most downward gain change, in dB (zero or negative).
    pub down_range_db: f64,
    pub up_threshold_db: f64,
    pub up_ratio: f64,
    /// Most upward gain change, in dB (zero or positive).
    pub up_range_db: f64,
    pub exp_threshold_db: f64,
    pub exp_ratio: f64,
    pub makeup_db: f64,
    pub input_gain_db: f64,
    /// `None` disables the band waveshaper; otherwise the saved flavor.
    pub saturation: Option<u32>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AutomationPoint {
    pub input: f64,
    pub value: f64,
}

/// A piecewise-linear automation curve for one band's downward threshold.
/// An empty curve leaves the saved threshold unchanged.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ThresholdAutomation {
    pub points: [AutomationPoint; MAX_AUTOMATION_POINTS],
    pub count: usize,
}

impl Default for ThresholdAutomation {
    fn default() -> Self {
        Self { points: [AutomationPoint::default(); MAX_AUTOMATION_POINTS], count: 0 }
    }
}

impl ThresholdAutomation {
    fn valid(&self, input_min: f64, input_max: f64) -> bool {
        self.count <= MAX_AUTOMATION_POINTS
            && (self.count == 0 || self.count >= 2)
            && self.points[..self.count].iter().enumerate().all(|(i, p)| {
                p.input.is_finite()
                    && p.value.is_finite()
                    && (input_min..=input_max).contains(&p.input)
                    && (-120.0..=0.0).contains(&p.value)
                    && (i == 0 || p.input > self.points[i - 1].input)
            })
    }

    fn value(&self, input: f64) -> Option<f64> {
        let points = &self.points[..self.count];
        let first = *points.first()?;
        if input <= first.input {
            return Some(first.value);
        }
        for pair in points.windows(2) {
            let (a, b) = (pair[0], pair[1]);
            if input <= b.input {
                let t = (input - a.input) / (b.input - a.input);
                return Some(a.value + t * (b.value - a.value));
            }
        }
        Some(points[points.len() - 1].value)
    }
}

impl Default for Band {
    fn default() -> Self {
        Self {
            mode: BandMode::Active,
            down_threshold_db: -10.0,
            down_ratio: 1.0,
            down_range_db: -10.0,
            up_threshold_db: -40.0,
            up_ratio: 1.0,
            up_range_db: 10.0,
            exp_threshold_db: -70.0,
            exp_ratio: 1.0,
            makeup_db: 0.0,
            input_gain_db: 0.0,
            saturation: None,
        }
    }
}

/// A saved compressor state, independent of any graph or machine.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Params {
    pub crossover_hz: [f64; XOVERS],
    /// The unit accepts continuous order controls. Processing truncates each
    /// value and rounds odd orders up to the next even Linkwitz-Riley order;
    /// the original control is retained by encoding.
    pub crossover_order: [f64; XOVERS],
    pub input_gain_db: f64,
    pub output_gain_db: f64,
    pub bandwidth_compensation: bool,
    pub release_s: f64,
    pub release_on: bool,
    pub render_quality: u32,
    pub overshoot_compensation: bool,
    pub algorithm: u32,
    /// Whether an automated algorithm-3 box follows the 25G83 law: the
    /// eight-frame pick with band zero's selected-rate producer. macOS 27
    /// keeps the per-band cadence instead (see `cadence`). Unknown source
    /// builds deliberately retain the established 25G83 law.
    pub selected_rate_band_zero: bool,
    pub automation_input: f64,
    pub automation_min: f64,
    pub automation_max: f64,
    pub threshold_automation: [ThresholdAutomation; BANDS],
    pub band: [Band; BANDS],
}

impl Default for Params {
    fn default() -> Self {
        Self {
            crossover_hz: [100.0, 1000.0, 10_000.0],
            crossover_order: [4.0, 6.0, 4.0],
            input_gain_db: 0.0,
            output_gain_db: 0.0,
            bandwidth_compensation: true,
            release_s: 0.05,
            release_on: false,
            render_quality: 0,
            overshoot_compensation: false,
            algorithm: 0,
            selected_rate_band_zero: true,
            automation_input: 0.0,
            automation_min: -100.0,
            automation_max: 0.0,
            threshold_automation: [ThresholdAutomation::default(); BANDS],
            band: [Band::default(); BANDS],
        }
    }
}

impl Params {
    const LEGACY_HEAD_WORDS: usize = 17;
    const HEAD_WORDS: usize = 18;
    const BAND_WORDS: usize = 13;
    const AUTOMATION_WORDS: usize = 1 + 2 * MAX_AUTOMATION_POINTS;
    /// The original word count. Decoding it selects the 25G83 law.
    pub const LEGACY_WORDS: usize = Self::LEGACY_HEAD_WORDS + BANDS * (Self::BAND_WORDS + Self::AUTOMATION_WORDS);
    pub const WORDS: usize = Self::HEAD_WORDS + BANDS * (Self::BAND_WORDS + Self::AUTOMATION_WORDS);

    pub fn to_words(&self, out: &mut [f64]) {
        if out.len() < Self::WORDS {
            return;
        }
        out[..Self::WORDS].fill(0.0);
        out[0..3].copy_from_slice(&self.crossover_hz);
        out[3..6].copy_from_slice(&self.crossover_order);
        out[6] = self.input_gain_db;
        out[7] = self.output_gain_db;
        out[8] = self.bandwidth_compensation as u8 as f64;
        out[9] = self.release_s;
        out[10] = self.release_on as u8 as f64;
        out[11] = self.render_quality as f64;
        out[12] = self.overshoot_compensation as u8 as f64;
        out[13] = self.algorithm as f64;
        out[14] = self.automation_input;
        out[15] = self.automation_min;
        out[16] = self.automation_max;
        out[17] = self.selected_rate_band_zero as u8 as f64;
        for (i, b) in self.band.iter().enumerate() {
            let o = Self::HEAD_WORDS + i * Self::BAND_WORDS;
            out[o..o + Self::BAND_WORDS].copy_from_slice(&[
                b.mode as u32 as f64,
                b.down_threshold_db,
                b.down_ratio,
                b.down_range_db,
                b.up_threshold_db,
                b.up_ratio,
                b.up_range_db,
                b.exp_threshold_db,
                b.exp_ratio,
                b.makeup_db,
                b.input_gain_db,
                b.saturation.is_some() as u8 as f64,
                b.saturation.unwrap_or(0) as f64,
            ]);
        }
        let base = Self::HEAD_WORDS + BANDS * Self::BAND_WORDS;
        for (band, curve) in self.threshold_automation.iter().enumerate() {
            let o = base + band * Self::AUTOMATION_WORDS;
            out[o] = curve.count as f64;
            for (i, point) in curve.points.iter().enumerate() {
                out[o + 1 + 2 * i] = point.input;
                out[o + 2 + 2 * i] = point.value;
            }
        }
    }

    pub fn from_words(w: &[f64]) -> Option<Params> {
        if !matches!(w.len(), Self::LEGACY_WORDS | Self::WORDS) || w.iter().any(|v| !v.is_finite()) {
            return None;
        }
        let boolean = |v: f64| {
            if v == 0.0 {
                Some(false)
            } else if v == 1.0 {
                Some(true)
            } else {
                None
            }
        };
        let integer = |v: f64, hi: u32| {
            if v >= 0.0 && v <= hi as f64 && libm::floor(v) == v {
                Some(v as u32)
            } else {
                None
            }
        };
        let head_words = if w.len() == Self::WORDS { Self::HEAD_WORDS } else { Self::LEGACY_HEAD_WORDS };
        let mut p = Params {
            crossover_hz: [w[0], w[1], w[2]],
            crossover_order: [w[3], w[4], w[5]],
            input_gain_db: w[6],
            output_gain_db: w[7],
            bandwidth_compensation: boolean(w[8])?,
            release_s: w[9],
            release_on: boolean(w[10])?,
            render_quality: integer(w[11], 2)?,
            overshoot_compensation: boolean(w[12])?,
            algorithm: integer(w[13], 3)?,
            selected_rate_band_zero: if head_words == Self::HEAD_WORDS { boolean(w[17])? } else { true },
            automation_input: w[14],
            automation_min: w[15],
            automation_max: w[16],
            ..Default::default()
        };
        for (i, b) in p.band.iter_mut().enumerate() {
            let o = head_words + i * Self::BAND_WORDS;
            let mode = match integer(w[o], 2)? {
                0 => BandMode::Active,
                1 => BandMode::Pass,
                _ => BandMode::Mute,
            };
            let sat = boolean(w[o + 11])?;
            let flavor = integer(w[o + 12], 4)?;
            *b = Band {
                mode,
                down_threshold_db: w[o + 1],
                down_ratio: w[o + 2],
                down_range_db: w[o + 3],
                up_threshold_db: w[o + 4],
                up_ratio: w[o + 5],
                up_range_db: w[o + 6],
                exp_threshold_db: w[o + 7],
                exp_ratio: w[o + 8],
                makeup_db: w[o + 9],
                input_gain_db: w[o + 10],
                saturation: sat.then_some(flavor),
            };
        }
        let base = head_words + BANDS * Self::BAND_WORDS;
        for (band, curve) in p.threshold_automation.iter_mut().enumerate() {
            let o = base + band * Self::AUTOMATION_WORDS;
            let count = integer(w[o], MAX_AUTOMATION_POINTS as u32)? as usize;
            curve.count = count;
            for (i, point) in curve.points.iter_mut().enumerate() {
                point.input = w[o + 1 + 2 * i];
                point.value = w[o + 2 + 2 * i];
            }
        }
        p.valid(192_000.0).then_some(p)
    }

    /// Every control in range for sample rate `fs`.
    pub fn valid(&self, fs: f64) -> bool {
        let finite = |v: f64, lo: f64, hi: f64| v.is_finite() && v >= lo && v <= hi;
        self.crossover_hz[0] > 0.0
            && self.crossover_hz[0] < self.crossover_hz[1]
            && self.crossover_hz[1] < self.crossover_hz[2]
            && self.crossover_hz[2] < 0.49 * fs
            && self.crossover_order.iter().all(|v| finite(*v, 2.0, 20.0))
            && finite(self.input_gain_db, -40.0, 40.0)
            && finite(self.output_gain_db, -40.0, 40.0)
            && finite(self.release_s, 0.0, 1.0)
            && finite(self.automation_input, -100.0, 100.0)
            && finite(self.automation_min, -1000.0, 1000.0)
            && finite(self.automation_max, -1000.0, 1000.0)
            && self.automation_min <= self.automation_max
            && self.threshold_automation.iter().all(|curve| curve.valid(self.automation_min, self.automation_max))
            && self.band.iter().all(|b| {
                finite(b.down_threshold_db, -120.0, 0.0)
                    && finite(b.down_ratio, 1.0, 20.0)
                    && finite(b.down_range_db, -60.0, 0.0)
                    && finite(b.up_threshold_db, -120.0, 0.0)
                    && finite(b.up_ratio, 1.0, 20.0)
                    && finite(b.up_range_db, 0.0, 60.0)
                    && finite(b.exp_threshold_db, -120.0, 0.0)
                    && finite(b.exp_ratio, 1.0, 20.0)
                    && finite(b.makeup_db, -40.0, 40.0)
                    && finite(b.input_gain_db, -40.0, 40.0)
                    && b.saturation.is_none_or(|v| v <= 4)
            })
    }
}

#[derive(Clone, Copy)]
struct Section {
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
}

impl Section {
    const ID: Self = Self { b0: 1.0, b1: 0.0, b2: 0.0, a1: 0.0, a2: 0.0 };
}

#[derive(Clone, Copy)]
struct Path {
    section: [Section; MAX_FILTERS],
    count: usize,
}

#[derive(Clone, Copy)]
struct DetectorPath {
    section: [Section; MAX_DETECTOR_FILTERS],
    count: usize,
}

#[derive(Clone, Copy)]
struct HalfStage {
    low: Path,
    high: Path,
    high_sign: f64,
}

impl HalfStage {
    const EMPTY: Self = Self { low: Path::EMPTY, high: Path::EMPTY, high_sign: 1.0 };
}

impl DetectorPath {
    const EMPTY: Self = Self { section: [Section::ID; MAX_DETECTOR_FILTERS], count: 0 };

    fn push(&mut self, s: Section) {
        if let Some(slot) = self.section.get_mut(self.count) {
            *slot = s;
            self.count += 1;
        }
    }
}

impl Path {
    const EMPTY: Self = Self { section: [Section::ID; MAX_FILTERS], count: 0 };

    fn push(&mut self, s: Section) {
        if let Some(slot) = self.section.get_mut(self.count) {
            *slot = s;
            self.count += 1;
        }
    }
}

/// The Linkwitz-Riley order the unit runs for a saved order control: the
/// control truncated to an integer, then rounded up to the next even order
/// (2, 4, 6, ... 20). Measured: 3 and 4.5 render as 4, 5 as 6, 7 as 8.
pub fn effective_order(control: f64) -> usize {
    let n = libm::floor(control).clamp(2.0, 20.0) as usize;
    n + (n & 1)
}

/// Butterworth sections of order `n` (bilinear, prewarped to `fc`).
fn push_butter(path: &mut Path, high: bool, n: usize, fc: f64, fs: f64) {
    let k = libm::tan(core::f64::consts::PI * fc / fs);
    for i in 0..n / 2 {
        let q2 = 2.0 * libm::sin(core::f64::consts::PI * (2 * i + 1) as f64 / (2 * n) as f64);
        let d = 1.0 + q2 * k + k * k;
        let (a1, a2) = (2.0 * (k * k - 1.0) / d, (1.0 - q2 * k + k * k) / d);
        let (b0, b1, b2) = if high { (1.0 / d, -2.0 / d, 1.0 / d) } else { (k * k / d, 2.0 * k * k / d, k * k / d) };
        path.push(Section { b0, b1, b2, a1, a2 });
    }
    if n % 2 != 0 {
        let d = 1.0 + k;
        let (b0, b1) = if high { (1.0 / d, -1.0 / d) } else { (k / d, k / d) };
        path.push(Section { b0, b1, b2: 0.0, a1: (k - 1.0) / d, a2: 0.0 });
    }
}

/// The complete Butterworth half of order `n` for the real-waveform
/// detector, including the first-order section of an odd `n`.  Black-box
/// (installed unit, steady tones, algorithm 3 and quality 2): an edge whose
/// Linkwitz-Riley half is odd (order controls 2, 5-6, 9-10) compresses like
/// the full Butterworth half; dropping its first-order section read up to
/// 1.4 dB too much compression at that edge, an order-2 edge none at all.
fn push_detector_butter(path: &mut DetectorPath, high: bool, n: usize, fc: f64, fs: f64) {
    let k = libm::tan(core::f64::consts::PI * fc / fs);
    for i in 0..n / 2 {
        let q2 = 2.0 * libm::sin(core::f64::consts::PI * (2 * i + 1) as f64 / (2 * n) as f64);
        let d = 1.0 + q2 * k + k * k;
        let (a1, a2) = (2.0 * (k * k - 1.0) / d, (1.0 - q2 * k + k * k) / d);
        let (b0, b1, b2) = if high { (1.0 / d, -2.0 / d, 1.0 / d) } else { (k * k / d, 2.0 * k * k / d, k * k / d) };
        path.push(Section { b0, b1, b2, a1, a2 });
    }
    if n % 2 != 0 {
        let d = 1.0 + k;
        let (b0, b1) = if high { (1.0 / d, -1.0 / d) } else { (k / d, k / d) };
        path.push(Section { b0, b1, b2: 0.0, a1: (k - 1.0) / d, a2: 0.0 });
    }
}

#[cfg(test)]
/// One side of a Linkwitz-Riley crossover of even order `n`: the Butterworth
/// of order `n / 2` twice. When `n / 2` is odd the high side is inverted so
/// that low plus high is an allpass.
fn push_lr(path: &mut Path, high: bool, n: usize, fc: f64, fs: f64) {
    push_butter(path, high, n / 2, fc, fs);
    push_butter(path, high, n / 2, fc, fs);
    if high && (n / 2) % 2 == 1 {
        path.push(Section { b0: -1.0, b1: 0.0, b2: 0.0, a1: 0.0, a2: 0.0 });
    }
}

/// The allpass a Linkwitz-Riley pair of even order `n` sums to (low plus
/// high, with the inversion above).
fn push_lr_allpass(path: &mut Path, n: usize, fc: f64, fs: f64) {
    // A Butterworth of order m has denominator D(s); the LR sum is
    // D(-s)/D(s) up to sign. Built per Butterworth section as its own allpass.
    let m = n / 2;
    let k = libm::tan(core::f64::consts::PI * fc / fs);
    for i in 0..m / 2 {
        let q2 = 2.0 * libm::sin(core::f64::consts::PI * (2 * i + 1) as f64 / (2 * m) as f64);
        let d = 1.0 + q2 * k + k * k;
        let (a1, a2) = (2.0 * (k * k - 1.0) / d, (1.0 - q2 * k + k * k) / d);
        path.push(Section { b0: a2, b1: a1, b2: 1.0, a1, a2 });
    }
    if m % 2 != 0 {
        let d = 1.0 + k;
        let a1 = (k - 1.0) / d;
        // first order: (1 - s) / (1 + s) = (a1 + z^-1) / (1 + a1 z^-1)
        path.push(Section { b0: a1, b1: 1.0, b2: 0.0, a1, a2: 0.0 });
    }
}

#[cfg(test)]
/// The unit's band tree, measured: the program splits at the middle
/// crossover first; the low side splits at the lowest crossover and passes
/// the highest crossover's allpass, the high side splits at the highest and
/// passes the lowest crossover's allpass, so the four bands sum to one
/// allpass.
fn paths(p: &Params, fs: f64) -> [Path; BANDS] {
    let mut v = [Path::EMPTY; BANDS];
    let n = p.crossover_order.map(effective_order);
    let f = p.crossover_hz;
    push_lr(&mut v[0], false, n[1], f[1], fs);
    push_lr(&mut v[0], false, n[0], f[0], fs);
    push_lr_allpass(&mut v[0], n[2], f[2], fs);
    push_lr(&mut v[1], false, n[1], f[1], fs);
    push_lr(&mut v[1], true, n[0], f[0], fs);
    push_lr_allpass(&mut v[1], n[2], f[2], fs);
    push_lr(&mut v[2], true, n[1], f[1], fs);
    push_lr(&mut v[2], false, n[2], f[2], fs);
    push_lr_allpass(&mut v[2], n[0], f[0], fs);
    push_lr(&mut v[3], true, n[1], f[1], fs);
    push_lr(&mut v[3], true, n[2], f[2], fs);
    push_lr_allpass(&mut v[3], n[0], f[0], fs);
    v
}

/// Analysis and synthesis each run one Butterworth half. Applying a moving
/// gain between these halves is not equivalent to the collapsed LR path.
fn half_stages(p: &Params, fs: f64) -> [HalfStage; XOVERS] {
    let mut out = [HalfStage::EMPTY; XOVERS];
    for (stage, item) in out.iter_mut().enumerate() {
        let half_order = effective_order(p.crossover_order[stage]) / 2;
        push_butter(&mut item.low, false, half_order, p.crossover_hz[stage], fs);
        push_butter(&mut item.high, true, half_order, p.crossover_hz[stage], fs);
        item.high_sign = if half_order % 2 == 0 { 1.0 } else { -1.0 };
    }
    out
}

fn append_path(output: &mut Path, input: &Path) {
    for section in &input.section[..input.count] {
        output.push(*section);
    }
}

fn append_half(output: &mut Path, stage: &HalfStage, high: bool) {
    append_path(output, if high { &stage.high } else { &stage.low });
    if high && stage.high_sign < 0.0 {
        output.push(Section { b0: -1.0, ..Section::ID });
    }
}

/// Continue each analysis branch independently after its moving gain. The
/// active crossover halves complete the Linkwitz-Riley branches, while the
/// nonparticipating full allpasses retain the collapsed bank's neutral path.
/// Every quality and algorithm uses this one tree. Black-box (installed unit,
/// quality 1): band 2's gain lands later than a sequential bank whose
/// lowest crossover runs first would put it (its first two milliseconds read
/// up to 0.18 dB louder), and algorithm 0's multirate band 0 releases as if
/// the middle crossover's low half sat ahead of its lowest one; with the
/// middle-first analysis and the per-band synthesis below, every probe window
/// matches within 0.03 dB and the neutral bank stays an allpass.
fn half_synthesis_paths(p: &Params, fs: f64, half: &[HalfStage; XOVERS]) -> [Path; BANDS] {
    let mut out = [Path::EMPTY; BANDS];
    let tree: [&[(usize, bool)]; BANDS] =
        [&[(1, false), (0, false)], &[(1, false), (0, true)], &[(1, true), (2, false)], &[(1, true), (2, true)]];
    let passing = [2, 2, 0, 0];
    for (band, path) in out.iter_mut().enumerate() {
        for &(stage, high) in tree[band] {
            append_half(path, &half[stage], high);
        }
        let stage = passing[band];
        let mut allpass = Path::EMPTY;
        push_lr_allpass(&mut allpass, effective_order(p.crossover_order[stage]), p.crossover_hz[stage], fs);
        append_path(path, &allpass);
    }
    out
}

/// Detector paths use one Butterworth half of each Linkwitz-Riley branch.
/// Their magnitudes are consequently the square root of the audio bands'
/// magnitudes.  Phase-equalising allpasses are unnecessary before magnitude
/// detection.
fn detector_paths(p: &Params, fs: f64) -> [DetectorPath; BANDS] {
    let mut v = [DetectorPath::EMPTY; BANDS];
    let n = p.crossover_order.map(effective_order);
    let f = p.crossover_hz;
    push_detector_butter(&mut v[0], false, n[1] / 2, f[1], fs);
    push_detector_butter(&mut v[0], false, n[0] / 2, f[0], fs);
    push_detector_butter(&mut v[1], false, n[1] / 2, f[1], fs);
    push_detector_butter(&mut v[1], true, n[0] / 2, f[0], fs);
    push_detector_butter(&mut v[2], true, n[1] / 2, f[1], fs);
    push_detector_butter(&mut v[2], false, n[2] / 2, f[2], fs);
    push_detector_butter(&mut v[3], true, n[1] / 2, f[1], fs);
    push_detector_butter(&mut v[3], true, n[2] / 2, f[2], fs);
    v
}

/// Overshoot compensation (parameter 69) is a phase-compensation stage that
/// sits between a band's detector components and their magnitude.  It is a
/// cascade of the decramped matched-Z peaks of `tone::peak`, one just inside
/// each edge of the band, so each band reads louder towards its own edges.
/// Both components see the same filter, so a steady tone reaches the gain
/// law `|H(f)|` louder than without the stage.  Placement, width and lift
/// follow from an order alone, so any saved state compiles without board
/// data.
const PHASE_LIFT_DB: f64 = 3.41;

fn phase_edge_ratio(order: f64) -> f64 {
    1.0 - libm::exp(
        -0.000_950_566_55 * order * order * order + 0.038_869_36 * order * order - 0.548_316_7 * order + 0.002_123_865,
    )
}

fn phase_peak(order: f64, frequency: f64, fs: f64) -> Section {
    // tone::peak takes the analog quality before its lift is folded in.
    let lift = libm::pow(10.0, PHASE_LIFT_DB / 40.0);
    let q = (-0.1 + 0.320_909_08 * order) / lift;
    let s = super::tone::peak(PHASE_LIFT_DB, frequency.min(0.49 * fs), q, fs);
    Section { b0: s.b0, b1: s.b1, b2: s.b2, a1: s.a1, a2: s.a2 }
}

/// Each band builds both of its peaks from one order: the saved order
/// control (truncated) of its upper edge, or of the last edge for the top
/// band.  Each band's stage runs at `band_rates[b]`, the rate its detector
/// components are picked at.
fn phase_paths(p: &Params, band_rates: [f64; BANDS]) -> [DetectorPath; BANDS] {
    let mut out = [DetectorPath::EMPTY; BANDS];
    for (b, path) in out.iter_mut().enumerate() {
        let order = libm::floor(p.crossover_order[b.min(XOVERS - 1)]).clamp(2.0, 20.0);
        let ratio = phase_edge_ratio(order);
        let rate = band_rates[b];
        if b > 0 {
            path.push(phase_peak(order, p.crossover_hz[b - 1] / ratio, rate));
        }
        if b < XOVERS {
            path.push(phase_peak(order, p.crossover_hz[b] * ratio, rate));
        }
    }
    out
}

/// Band 0 of the real-waveform picking detectors (algorithm 3, or quality
/// 2) feeds its phase stage every second frame; between those frames the
/// band's level is not refreshed.
fn phase_band_zero_factor(p: &Params) -> usize {
    if p.overshoot_compensation && (p.algorithm >= 3 || p.render_quality >= 2) {
        2
    } else {
        1
    }
}

#[inline]
fn db_amp(db: f64) -> f64 {
    libm::pow(10.0, db / 20.0)
}

fn curve_points(p: Band, top_db: f64) -> [f64; CURVE_POINTS] {
    let mut out = [1.0; CURVE_POINTS];
    let step = (100.0 + top_db) / (CURVE_POINTS - 1) as f64;
    let makeup = db_amp(p.makeup_db);
    for (i, gain) in out.iter_mut().enumerate() {
        let level = -100.0 + i as f64 * step;
        let change = if level < p.up_threshold_db {
            ((1.0 - 1.0 / p.up_ratio) * (p.up_threshold_db - level)).min(p.up_range_db)
        } else if level >= p.down_threshold_db {
            ((1.0 / p.down_ratio - 1.0) * (level - p.down_threshold_db)).max(p.down_range_db)
        } else {
            0.0
        };
        let mut v = db_amp(p.makeup_db + change);
        if level < p.exp_threshold_db {
            let exp = db_amp((level - p.exp_threshold_db) * (p.exp_ratio - 1.0));
            v = (v * exp).max(makeup);
        }
        *gain = v;
    }
    out
}

#[inline]
fn spline_gain(points: &[f64; CURVE_POINTS], level_db: f64, top_db: f64) -> f64 {
    let z = ((level_db.clamp(-100.0, top_db) + 100.0) * 10.0 / (100.0 + top_db)).clamp(0.0, 10.0);
    let i = libm::floor(z) as usize;
    let t = z - i as f64;
    let p0 = points[i.saturating_sub(1)];
    let p1 = points[i];
    let p2 = points[(i + 1).min(CURVE_POINTS - 1)];
    let p3 = points[(i + 2).min(CURVE_POINTS - 1)];
    let c3 = (-p0 + 3.0 * p1 - 3.0 * p2 + p3) / 6.0;
    let c2 = (p0 - 2.0 * p1 + p2) / 2.0;
    let c1 = (-p0 + p2) / 2.0;
    let c0 = (p0 + 4.0 * p1 + p2) / 6.0;
    ((c3 * t + c2) * t + c1) * t + c0
}

/// Allocation-free monotonic queue for an exact trailing-window maximum.
/// The largest installed window is 10 ms; storage covers rates through
/// 192 kHz, while construction clamps hostile rates to the fixed bound.
#[derive(Clone, Copy)]
struct SlidingMax {
    value: [f64; MAX_DETECTOR_WINDOW],
    index: [u64; MAX_DETECTOR_WINDOW],
    head: usize,
    len: usize,
    next: u64,
}

/// State for four cascaded second-order allpasses. Each section implements
/// `(a^2 - z^-2) / (1 - a^2 z^-2)` with two interleaved delay lanes.
#[derive(Clone, Copy, Default)]
struct QuadratureArm {
    input_delay: [[f32; 2]; QUADRATURE_STAGES],
    output_delay: [[f32; 2]; QUADRATURE_STAGES],
}

impl QuadratureArm {
    #[cfg(any(test, not(target_arch = "aarch64")))]
    #[inline]
    fn push(&mut self, mut input: f32, coefficient: &[f32; QUADRATURE_STAGES], phase: usize) -> f32 {
        for (stage, &a_squared) in coefficient.iter().enumerate() {
            let output =
                a_squared * input - self.input_delay[stage][phase] + a_squared * self.output_delay[stage][phase];
            self.input_delay[stage][phase] = input;
            self.output_delay[stage][phase] = output;
            input = output;
        }
        input
    }
}

/// Phase-invariant envelope used by algorithms 0-2 at qualities 0 and 1.
///
/// These are Olli Niemitalo's public-domain 90-degree allpass coefficients
/// from <https://yehar.com/blog/?p=368>. The installed unit uses the same
/// topology: arm A has one additional sample of delay and the detector takes
/// `sqrt(B(v)^2 + (z^-1 A(v))^2)`. The coefficients are the public design,
/// not values fitted to machine captures.
#[derive(Clone, Copy, Default)]
struct QuadratureEnvelope {
    arm_a: QuadratureArm,
    arm_b: QuadratureArm,
    arm_a_delay: f32,
    phase: usize,
}

impl QuadratureEnvelope {
    const A: [f32; QUADRATURE_STAGES] = [
        0.692_387_8_f32 * 0.692_387_8_f32,
        0.936_065_43_f32 * 0.936_065_43_f32,
        0.988_229_5_f32 * 0.988_229_5_f32,
        0.998_748_84_f32 * 0.998_748_84_f32,
    ];
    const B: [f32; QUADRATURE_STAGES] = [
        0.402_192_12_f32 * 0.402_192_12_f32,
        0.856_171_1_f32 * 0.856_171_1_f32,
        0.972_290_93_f32 * 0.972_290_93_f32,
        0.995_288_5_f32 * 0.995_288_5_f32,
    ];

    fn reset(&mut self) {
        *self = Self::default();
    }

    /// The envelope alone (the detector now reads the half-bank components).
    #[cfg(test)]
    #[inline]
    fn push(&mut self, input: f64) -> f64 {
        let input = input as f32;
        let b = self.arm_b.push(input, &Self::B, self.phase);
        let a = self.arm_a.push(input, &Self::A, self.phase);
        let delayed_a = self.arm_a_delay;
        self.arm_a_delay = a;
        self.phase ^= 1;
        libm::sqrt((b * b + delayed_a * delayed_a) as f64)
    }

    /// The audio path of the same pair: `(z^-1 A(x) + B(x)) / sqrt(2)`.
    /// Both arms are allpass and stay 90 degrees apart, so the sum is an
    /// allpass with unity magnitude whose group delay matches the detector
    /// envelope above.  Measured against the installed unit's impulse
    /// response, quality 0/1 differs from quality 2 by exactly this allpass
    /// in every band (within 1.3 degrees from 15 Hz to 22 kHz at 48 kHz).
    #[cfg(test)]
    #[inline]
    fn push_audio(&mut self, input: f64) -> f64 {
        let (delayed_a, b) = self.push_components(input as f32);
        ((b + delayed_a) as f64) * core::f64::consts::FRAC_1_SQRT_2
    }

    #[inline]
    fn push_components(&mut self, input: f32) -> (f32, f32) {
        #[cfg(target_arch = "aarch64")]
        // SAFETY: NEON is mandatory on aarch64; all arrays have length QUADRATURE_STAGES (4).
        unsafe {
            use core::arch::aarch64::*;
            let phase = self.phase;
            let mut v = vdup_n_f32(input);
            for s in 0..QUADRATURE_STAGES {
                let a2 = vld1_f32([Self::A[s], Self::B[s]].as_ptr());
                let xd = vld1_f32([self.arm_a.input_delay[s][phase], self.arm_b.input_delay[s][phase]].as_ptr());
                let yd = vld1_f32([self.arm_a.output_delay[s][phase], self.arm_b.output_delay[s][phase]].as_ptr());
                let o = vadd_f32(vsub_f32(vmul_f32(a2, v), xd), vmul_f32(a2, yd));
                let mut tv = [0.0f32; 2];
                let mut to = [0.0f32; 2];
                vst1_f32(tv.as_mut_ptr(), v);
                vst1_f32(to.as_mut_ptr(), o);
                self.arm_a.input_delay[s][phase] = tv[0];
                self.arm_b.input_delay[s][phase] = tv[1];
                self.arm_a.output_delay[s][phase] = to[0];
                self.arm_b.output_delay[s][phase] = to[1];
                v = o;
            }
            let mut out = [0.0f32; 2];
            vst1_f32(out.as_mut_ptr(), v);
            let delayed_a = self.arm_a_delay;
            self.arm_a_delay = out[0];
            self.phase = phase ^ 1;
            (delayed_a, out[1])
        }
        #[cfg(not(target_arch = "aarch64"))]
        {
            let b = self.arm_b.push(input, &Self::B, self.phase);
            let a = self.arm_a.push(input, &Self::A, self.phase);
            let delayed_a = self.arm_a_delay;
            self.arm_a_delay = a;
            self.phase ^= 1;
            (delayed_a, b)
        }
    }

    /// Stereo 4-lane NEON counterpart of `push_components`: runs `(arm_a[0],
    /// arm_b[0], arm_a[1], arm_b[1])` simultaneously in one `float32x4_t`
    /// register over a chunk (0 ULP exact vs scalar `push_components`).
    #[inline]
    fn push_components_stereo(
        q0: &mut QuadratureEnvelope,
        q1: &mut QuadratureEnvelope,
        inp: &[[f64; 2]],
        out_a: &mut [[f64; 2]],
        out_b: &mut [[f64; 2]],
    ) {
        #[cfg(target_arch = "aarch64")]
        // SAFETY: NEON is mandatory on aarch64; slices have matching lengths.
        unsafe {
            use core::arch::aarch64::*;
            debug_assert!(q0.phase == q1.phase);
            let len = inp.len();
            let c0 = vld1q_f32([Self::A[0], Self::B[0], Self::A[0], Self::B[0]].as_ptr());
            let c1 = vld1q_f32([Self::A[1], Self::B[1], Self::A[1], Self::B[1]].as_ptr());
            let c2 = vld1q_f32([Self::A[2], Self::B[2], Self::A[2], Self::B[2]].as_ptr());
            let c3 = vld1q_f32([Self::A[3], Self::B[3], Self::A[3], Self::B[3]].as_ptr());
            let coeffs = [c0, c1, c2, c3];
            let mut xd = [[vdupq_n_f32(0.0); 2]; QUADRATURE_STAGES];
            let mut yd = [[vdupq_n_f32(0.0); 2]; QUADRATURE_STAGES];
            for s in 0..QUADRATURE_STAGES {
                for p in 0..2 {
                    xd[s][p] = vld1q_f32(
                        [
                            q0.arm_a.input_delay[s][p],
                            q0.arm_b.input_delay[s][p],
                            q1.arm_a.input_delay[s][p],
                            q1.arm_b.input_delay[s][p],
                        ]
                        .as_ptr(),
                    );
                    yd[s][p] = vld1q_f32(
                        [
                            q0.arm_a.output_delay[s][p],
                            q0.arm_b.output_delay[s][p],
                            q1.arm_a.output_delay[s][p],
                            q1.arm_b.output_delay[s][p],
                        ]
                        .as_ptr(),
                    );
                }
            }
            let mut phase = q0.phase;
            let mut da0 = q0.arm_a_delay;
            let mut da1 = q1.arm_a_delay;
            let mut res = [0.0f32; 4];
            for i in 0..len {
                let x0 = inp[i][0] as f32;
                let x1 = inp[i][1] as f32;
                let mut v = vld1q_f32([x0, x0, x1, x1].as_ptr());
                for s in 0..QUADRATURE_STAGES {
                    let a2 = coeffs[s];
                    let o = vaddq_f32(vsubq_f32(vmulq_f32(a2, v), xd[s][phase]), vmulq_f32(a2, yd[s][phase]));
                    xd[s][phase] = v;
                    yd[s][phase] = o;
                    v = o;
                }
                vst1q_f32(res.as_mut_ptr(), v);
                out_a[i] = [f64::from(da0), f64::from(da1)];
                out_b[i] = [f64::from(res[1]), f64::from(res[3])];
                da0 = res[0];
                da1 = res[2];
                phase ^= 1;
            }
            q0.phase = phase;
            q1.phase = phase;
            q0.arm_a_delay = da0;
            q1.arm_a_delay = da1;
            let mut tmp = [0.0f32; 4];
            for s in 0..QUADRATURE_STAGES {
                for p in 0..2 {
                    vst1q_f32(tmp.as_mut_ptr(), xd[s][p]);
                    q0.arm_a.input_delay[s][p] = tmp[0];
                    q0.arm_b.input_delay[s][p] = tmp[1];
                    q1.arm_a.input_delay[s][p] = tmp[2];
                    q1.arm_b.input_delay[s][p] = tmp[3];
                    vst1q_f32(tmp.as_mut_ptr(), yd[s][p]);
                    q0.arm_a.output_delay[s][p] = tmp[0];
                    q0.arm_b.output_delay[s][p] = tmp[1];
                    q1.arm_a.output_delay[s][p] = tmp[2];
                    q1.arm_b.output_delay[s][p] = tmp[3];
                }
            }
        }
        #[cfg(not(target_arch = "aarch64"))]
        {
            for i in 0..inp.len() {
                let (a0, b0) = q0.push_components(inp[i][0] as f32);
                let (a1, b1) = q1.push_components(inp[i][1] as f32);
                out_a[i] = [f64::from(a0), f64::from(a1)];
                out_b[i] = [f64::from(b0), f64::from(b1)];
            }
        }
    }
}

/// The mode-4 arm law keeps a direct gain and a 50 Hz bilinear low-pass copy.
/// The difference drives a second quadrature pair; its two components rotate
/// the audio arms during a gain transition. A bounded power-ratio crossfade
/// selects the direct or corrected path. This is asymmetric by construction:
/// on release `gain / lowpass > 1`, so the crossfade clamps to the corrected
/// path and retains the allpass state that produces the native overshoot.
#[derive(Clone, Copy)]
struct Mode4Gain {
    b: f32,
    a: f32,
    previous_input: f32,
    previous_output: f32,
    quadrature: QuadratureEnvelope,
}

#[derive(Clone, Copy, Default)]
struct Mode4Mix {
    gain: f32,
    lowpass: f32,
    arm_a: f32,
    arm_b: f32,
    correction_weight: f32,
}

impl Mode4Gain {
    fn new(sample_rate: f64) -> Self {
        let k = libm::tan(core::f64::consts::PI * 50.0 / sample_rate);
        let b = (k / (1.0 + k)) as f32;
        Self {
            b,
            a: ((1.0 - k) / (1.0 + k)) as f32,
            previous_input: 0.0,
            previous_output: 0.0,
            quadrature: QuadratureEnvelope::default(),
        }
    }

    fn reset(&mut self) {
        self.previous_input = 0.0;
        self.previous_output = 0.0;
        self.quadrature.reset();
    }

    /// Fast real-only variant of [`Self::step`] for paths that only consume
    /// `Mode4Mix::real_gain()` (non-analytic cadence, or the top band).
    /// Skips the unused quadrature allpass pair (bit-identical output).
    #[inline]
    fn step_real(&mut self, gain: f64) -> f64 {
        let gain = gain as f32;
        let lowpass = libm::fmaf(self.b, gain, libm::fmaf(self.b, self.previous_input, self.a * self.previous_output));
        self.previous_input = gain;
        self.previous_output = lowpass;
        let ratio = mode4_ratio(gain, lowpass);
        let ratio_squared = ratio * ratio;
        let weight = (1.0 - ratio_squared).clamp(0.0, 1.0);
        f64::from(gain * weight + lowpass * (1.0 - weight))
    }

    /// Batches `Mode4Gain::step` + `Mode4Mix::apply` + `saturate` + `scale`
    /// over a stereo chunk for a full-rate (`band_factor == 1`) analytic band `b < BANDS - 1`.
    /// Keeps the 4-stage quadrature allpass state in NEON registers across the
    /// entire chunk (0 ULP exact vs per-sample `step` + `apply`).
    #[allow(clippy::too_many_arguments)]
    #[inline]
    fn apply_chunk_stereo(
        &mut self,
        gains: &[f64],
        ba: &[[f64; 2]],
        bb: &[[f64; 2]],
        sat: Option<u32>,
        out: &mut [[f64; 2]],
    ) {
        let len = gains.len();
        #[cfg(target_arch = "aarch64")]
        // SAFETY: NEON is mandatory on aarch64; all slices have at least `len` elements.
        unsafe {
            use core::arch::aarch64::*;
            let b = self.b;
            let a = self.a;
            let mut prev_in = self.previous_input;
            let mut prev_out = self.previous_output;
            let c0 = vld1_f32([QuadratureEnvelope::A[0], QuadratureEnvelope::B[0]].as_ptr());
            let c1 = vld1_f32([QuadratureEnvelope::A[1], QuadratureEnvelope::B[1]].as_ptr());
            let c2 = vld1_f32([QuadratureEnvelope::A[2], QuadratureEnvelope::B[2]].as_ptr());
            let c3 = vld1_f32([QuadratureEnvelope::A[3], QuadratureEnvelope::B[3]].as_ptr());
            let coeffs = [c0, c1, c2, c3];
            let q = &mut self.quadrature;
            let mut xd = [[vdup_n_f32(0.0); 2]; QUADRATURE_STAGES];
            let mut yd = [[vdup_n_f32(0.0); 2]; QUADRATURE_STAGES];
            for s in 0..QUADRATURE_STAGES {
                for p in 0..2 {
                    xd[s][p] = vld1_f32([q.arm_a.input_delay[s][p], q.arm_b.input_delay[s][p]].as_ptr());
                    yd[s][p] = vld1_f32([q.arm_a.output_delay[s][p], q.arm_b.output_delay[s][p]].as_ptr());
                }
            }
            let mut phase = q.phase;
            let mut da = q.arm_a_delay;
            let mut tmp = [0.0f32; 2];
            for i in 0..len {
                let gain = gains[i] as f32;
                let lowpass = libm::fmaf(b, gain, libm::fmaf(b, prev_in, a * prev_out));
                prev_in = gain;
                prev_out = lowpass;
                let mut v = vdup_n_f32(gain - lowpass);
                for s in 0..QUADRATURE_STAGES {
                    let a2 = coeffs[s];
                    let o = vadd_f32(vsub_f32(vmul_f32(a2, v), xd[s][phase]), vmul_f32(a2, yd[s][phase]));
                    xd[s][phase] = v;
                    yd[s][phase] = o;
                    v = o;
                }
                vst1_f32(tmp.as_mut_ptr(), v);
                let arm_a = da;
                da = tmp[0];
                let arm_b = tmp[1];
                phase ^= 1;
                let ratio = mode4_ratio(gain, lowpass);
                let correction_weight = (1.0 - ratio * ratio).clamp(0.0, 1.0);
                let m4 = Mode4Mix { gain, lowpass, arm_a, arm_b, correction_weight };
                let o0 = m4.apply(ba[i][0], bb[i][0]);
                let o1 = m4.apply(ba[i][1], bb[i][1]);
                out[i] = [Run::saturate(sat, o0), Run::saturate(sat, o1)];
            }
            self.previous_input = prev_in;
            self.previous_output = prev_out;
            q.phase = phase;
            q.arm_a_delay = da;
            for s in 0..QUADRATURE_STAGES {
                for p in 0..2 {
                    vst1_f32(tmp.as_mut_ptr(), xd[s][p]);
                    q.arm_a.input_delay[s][p] = tmp[0];
                    q.arm_b.input_delay[s][p] = tmp[1];
                    vst1_f32(tmp.as_mut_ptr(), yd[s][p]);
                    q.arm_a.output_delay[s][p] = tmp[0];
                    q.arm_b.output_delay[s][p] = tmp[1];
                }
            }
        }
        #[cfg(not(target_arch = "aarch64"))]
        for i in 0..len {
            let m4 = self.step(gains[i]);
            let o0 = m4.apply(ba[i][0], bb[i][0]);
            let o1 = m4.apply(ba[i][1], bb[i][1]);
            out[i] = [Run::saturate(sat, o0), Run::saturate(sat, o1)];
        }
    }

    #[inline]
    fn step(&mut self, gain: f64) -> Mode4Mix {
        let gain = gain as f32;
        let lowpass = libm::fmaf(self.b, gain, libm::fmaf(self.b, self.previous_input, self.a * self.previous_output));
        self.previous_input = gain;
        self.previous_output = lowpass;
        let (arm_a, arm_b) = self.quadrature.push_components(gain - lowpass);
        let ratio = mode4_ratio(gain, lowpass);
        let ratio_squared = ratio * ratio;
        let correction_weight = (1.0 - ratio_squared).clamp(0.0, 1.0);
        Mode4Mix { gain, lowpass, arm_a, arm_b, correction_weight }
    }
}

impl Mode4Mix {
    /// The bounded crossfade as one real gain: `w * g + (1 - w) * l`.
    /// Black-box (installed unit, quality 2 and algorithm 3, every band):
    /// the attack carries the lobe that peaks where the 50 Hz companion is
    /// twice the gain, and recovery after a short burst follows the
    /// companion; with it every probe window matches within 0.03 dB.
    #[inline]
    fn real_gain(self) -> f64 {
        let weight = self.correction_weight;
        f64::from(self.gain * weight + self.lowpass * (1.0 - weight))
    }

    #[inline]
    fn apply_real(self, arm_a: f64, arm_b: f64) -> f64 {
        let gain = self.gain * self.correction_weight + self.lowpass * (1.0 - self.correction_weight);
        (((arm_a as f32 + arm_b as f32) * gain) * core::f32::consts::FRAC_1_SQRT_2) as f64
    }

    #[inline]
    fn apply(self, arm_a: f64, arm_b: f64) -> f64 {
        let arm_a = arm_a as f32;
        let arm_b = arm_b as f32;
        let sum = arm_a + arm_b;
        let direct = (sum * self.gain) * core::f32::consts::FRAC_1_SQRT_2;
        let rotated = arm_a * self.arm_a + arm_b * self.arm_b;
        let corrected = (sum * self.lowpass + rotated) * core::f32::consts::FRAC_1_SQRT_2;
        let direct_weight = self.correction_weight;
        (corrected * (1.0 - direct_weight) + direct * direct_weight) as f64
    }
}

#[inline]
fn mode4_ratio(numerator: f32, denominator: f32) -> f32 {
    if denominator == 0.0 {
        return if numerator == 0.0 { 0.0 } else { f32::INFINITY };
    }
    #[cfg(target_arch = "aarch64")]
    {
        use core::arch::aarch64::{vrecpes_f32, vrecpss_f32};
        // SAFETY: scalar NEON reciprocal instructions have no memory effects
        // and are available on every AArch64 target supported by this crate.
        unsafe {
            let mut reciprocal = vrecpes_f32(denominator);
            reciprocal *= vrecpss_f32(denominator, reciprocal);
            let step = vrecpss_f32(denominator, reciprocal);
            (reciprocal * numerator) * step
        }
    }
    #[cfg(not(target_arch = "aarch64"))]
    {
        numerator / denominator
    }
}

/// Causal polyphase-equivalent interpolator used for a reduced-rate gain
/// vector. The reference algorithm constructs the FIR by convolving a normalized
/// one-millisecond sine window with the linear interpolation kernel. Running
/// the zero-stuffed convolution one audio frame at a time makes slice phase
/// explicit and keeps arbitrary process block sizes bit-for-bit continuous.
#[derive(Clone, Copy)]
struct GainSrc {
    #[cfg(test)]
    taps: [f32; MAX_GAIN_SRC_TAPS],
    poly_taps: [f32; MAX_GAIN_SRC_TAPS],
    poly_off: [u16; 9],
    prod_ring: [f32; 2 * MAX_GAIN_SRC_TAPS],
    prod_cap: usize,
    prod_pos: usize,
    prod_const_v: f32,
    prod_const_run: usize,
    poly_const_valid: u8,
    poly_const_out: [f32; 8],
    #[cfg(test)]
    len: usize,
    factor: usize,
    phase: usize,
}

impl GainSrc {
    const EMPTY: Self = Self {
        #[cfg(test)]
        taps: [0.0; MAX_GAIN_SRC_TAPS],
        poly_taps: [0.0; MAX_GAIN_SRC_TAPS],
        poly_off: [0; 9],
        prod_ring: [0.0; 2 * MAX_GAIN_SRC_TAPS],
        prod_cap: 1,
        prod_pos: 0,
        prod_const_v: 1.0,
        prod_const_run: 0,
        poly_const_valid: 0,
        poly_const_out: [0.0; 8],
        #[cfg(test)]
        len: 1,
        factor: 1,
        phase: 0,
    };

    fn new(factor: usize, fs: f64) -> Self {
        Self::shortened(factor, fs, 0)
    }

    /// The same interpolator with its sine window `shorten` taps shorter
    /// (see `band_zero_gain_lead`).
    fn shortened(factor: usize, fs: f64, shorten: usize) -> Self {
        let factor = factor.clamp(1, 8);
        let window_len = (libm::round(fs / 1000.0) as usize).saturating_sub(shorten).clamp(1, 192);
        let triangle_len = 2 * factor - 1;
        let len = (window_len + triangle_len - 1).min(MAX_GAIN_SRC_TAPS);
        let mut window = [0.0f32; 192];
        let mut sum = 0.0f32;
        for (i, value) in window[..window_len].iter_mut().enumerate() {
            *value = libm::sin(core::f64::consts::PI * (i + 1) as f64 / (window_len + 1) as f64) as f32;
            sum += *value;
        }
        for value in &mut window[..window_len] {
            *value /= sum;
        }
        let prod_cap = len.div_ceil(factor).max(1);
        let mut taps = [0.0f32; MAX_GAIN_SRC_TAPS];
        for (i, tap) in taps[..len].iter_mut().enumerate() {
            let mut value = 0.0f32;
            let first = i.saturating_sub(triangle_len - 1);
            let last = i.min(window_len - 1);
            for (j, window_value) in window.iter().enumerate().take(last + 1).skip(first) {
                let k = i - j;
                let triangle = if k < factor { (k + 1) as f32 } else { (triangle_len - k) as f32 } / factor as f32;
                value += *window_value * triangle;
            }
            *tap = value;
        }
        let mut out = Self {
            #[cfg(test)]
            taps,
            #[cfg(test)]
            len,
            factor,
            prod_cap,
            ..Self::EMPTY
        };
        let mut off = 0usize;
        for p in 0..factor {
            out.poly_off[p] = off as u16;
            for &tap in taps[p..len].iter().step_by(factor) {
                out.poly_taps[off] = tap;
                off += 1;
            }
        }
        out.poly_off[factor] = off as u16;
        out.reset();
        out
    }

    /// Start from the history of a producer that has held unity gain: every
    /// earlier producer slot holds 1.0, the inserted slots stay zero.
    /// Black-box (installed unit): the first milliseconds of a stream carry
    /// no gain ramp; a zero history cost up to 1.1 dB in the first 10 ms.
    fn reset(&mut self) {
        self.prod_ring[..2 * self.prod_cap].fill(1.0);
        self.prod_pos = 0;
        self.prod_const_v = 1.0;
        self.prod_const_run = self.prod_cap;
        self.poly_const_valid = 0;
        self.phase = 0;
    }

    /// The producer supplies a value every `factor` frames, starting at
    /// frame zero. All other ring entries are the explicit inserted zeros.
    #[inline]
    fn step(&mut self, input: Option<f64>) -> f64 {
        let phase = self.phase;
        if phase == 0 {
            let cap = self.prod_cap;
            let pos = if self.prod_pos == 0 { cap - 1 } else { self.prod_pos - 1 };
            let v = input.unwrap_or(0.0) as f32;
            self.prod_ring[pos] = v;
            self.prod_ring[pos + cap] = v;
            self.prod_pos = pos;
            if v.to_bits() == self.prod_const_v.to_bits() {
                if self.prod_const_run < cap {
                    self.prod_const_run += 1;
                }
            } else {
                self.prod_const_v = v;
                self.prod_const_run = 1;
                self.poly_const_valid = 0;
            }
        }
        let next_phase = if phase + 1 == self.factor { 0 } else { phase + 1 };
        if self.prod_const_run == self.prod_cap && (self.poly_const_valid >> phase) & 1 != 0 {
            self.phase = next_phase;
            return self.poly_const_out[phase] as f64;
        }
        let off = self.poly_off[phase] as usize;
        let end = self.poly_off[phase + 1] as usize;
        let taps = &self.poly_taps[off..end];
        let hist = &self.prod_ring[self.prod_pos..self.prod_pos + taps.len()];
        // Keep the original order of every nonzero product and addition.
        // Omitting inserted zero products does not reassociate the sum or
        // fuse any operation; the accumulator still starts at positive zero.
        let mut output = 0.0f32;
        #[cfg(target_arch = "aarch64")]
        {
            use core::arch::aarch64::*;
            let len = taps.len();
            // SAFETY: NEON is mandatory on aarch64; `i + 4 <= len` stays in bounds of both slices.
            unsafe {
                let pt = taps.as_ptr();
                let ph = hist.as_ptr();
                let mut i = 0;
                while i + 4 <= len {
                    let prod = vmulq_f32(vld1q_f32(pt.add(i)), vld1q_f32(ph.add(i)));
                    output += vgetq_lane_f32::<0>(prod);
                    output += vgetq_lane_f32::<1>(prod);
                    output += vgetq_lane_f32::<2>(prod);
                    output += vgetq_lane_f32::<3>(prod);
                    i += 4;
                }
                while i < len {
                    output += *pt.add(i) * *ph.add(i);
                    i += 1;
                }
            }
        }
        #[cfg(not(target_arch = "aarch64"))]
        for (&tap, &h) in taps.iter().zip(hist.iter()) {
            output += tap * h;
        }
        if self.prod_const_run == self.prod_cap {
            self.poly_const_out[phase] = output;
            self.poly_const_valid |= 1 << phase;
        }
        self.phase = next_phase;
        output as f64
    }
}

/// How the reduced-rate detector obtains one value per update.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Cadence {
    /// Every Nth detector-band sample, no prefilter (algorithm 3 and every
    /// quality-2 setting).
    Pick,
    /// A box carrying threshold automation renders in eight-frame
    /// automation sub-blocks and picks one real-waveform detector sample per
    /// sub-block in every band.
    PickEight,
    /// The phase-zero complex magnitude from each fixed eight-frame group
    /// (algorithms 0-2 at quality 0 and 1, at the band's actual rate).
    AnalyticPick,
}

/// Observable cadence of the unit's gain updates (black-box: the first
/// output sample that a level step moves, swept over the step's offset).
/// Algorithm 3, and quality 2 with any algorithm, update bands 2-3 every
/// fourth frame and drop the samples in between: a tone whose samples
/// alternate at that stride swings the gain by more than 12 dB with its
/// start phase.  Algorithms 0-2 at quality 0 and 1 update all four bands
/// every eight frames at 44.1, 48 and 96 kHz alike, and their steady gain
/// does not depend on a tone's phase in any band.  With saved threshold
/// automation (AU parameter 79 curves) the picking cadence is eight frames
/// in every band instead: the onset sawtooth has period 8 in bands 1-3 and
/// tones at multiples of fs/16 swing the gain with their start phase; the
/// same preset without its automation curves returns to [1, 2, 4, 4].  With
/// overshoot compensation off, that eight-frame pick of the Butterworth-half
/// magnitude reproduces the unit's steady tone gains above 300 Hz exactly.
fn cadence(p: &Params) -> Cadence {
    let picks = p.algorithm >= 3 || p.render_quality >= 2;
    // macOS 27's units keep the per-band cadence for an automated
    // algorithm-3 box (black-box, 26B8125, threshold automation, release
    // 5/20/80 ms: with the eight-frame pick the gain recovered up to 5.8 dB
    // early after a burst; with [1, 2, 4, 4] and the per-band windows it
    // follows within 0.02 dB RMS). Algorithms 0-2 were not measured there.
    let eight = p.selected_rate_band_zero || p.algorithm < 3;
    if picks && eight && p.threshold_automation.iter().any(|curve| curve.count != 0) {
        Cadence::PickEight
    } else if picks {
        Cadence::Pick
    } else {
        Cadence::AnalyticPick
    }
}

fn detector_factors(p: &Params) -> [usize; BANDS] {
    // The embedded compressor, including its window and release state, runs
    // at fs / N; its gain vector is sent through the separate causal outer
    // SRC above.
    match cadence(p) {
        Cadence::Pick => [1, 2, 4, 4],
        Cadence::PickEight => [8; BANDS],
        Cadence::AnalyticPick => [8; BANDS],
    }
}

/// Reduce band zero until the first image reaches the active producer's
/// Butterworth stop-band budget. Algorithm zero uses 50 dB at quality 1 and
/// 40 dB at qualities 0 and 2 (black-box image spacing, quality 2 equals
/// quality 0 at every crossover and rate measured). The real-waveform
/// threshold-automation producer uses 100 dB at quality 1 and 65 dB at
/// qualities 0 and 2 before its eight-frame pick. Consequently a quality-1
/// 150 Hz edge at 48 kHz selects factors 1/8/15/23 for effective orders
/// 4/8/10/12. The transition to factor 15 is exactly where the Butterworth
/// half first needs section index 2. Algorithm zero instead budgets with
/// half the truncated order control, which is fractional for odd orders.
fn band_zero_factor(p: &Params, fs: f64) -> usize {
    let automated_pick = p.selected_rate_band_zero && cadence(p) == Cadence::PickEight && p.algorithm >= 3;
    if (!automated_pick && p.algorithm != 0) || p.band[0].mode != BandMode::Active {
        return 1;
    }
    let half_order = if automated_pick {
        (effective_order(p.crossover_order[0]) / 2) as f64
    } else {
        // Half of the saved order control (truncated), not of the even
        // Linkwitz-Riley order the bank runs: an order-3 edge budgets a
        // 9 dB/octave slope and so selects a higher band-zero rate than
        // order 4. Black-box (installed unit, algorithm 0, every quality):
        // rounding odd orders up held a loud bass onset 4-5 dB over the
        // unit's for about 20 ms; with this half every probe window over
        // orders 2-11, fractional controls and edges 100-900 Hz matches
        // within 0.003 dB.
        libm::floor(p.crossover_order[0].clamp(2.0, 20.0)) * 0.5
    };
    let edge = p.crossover_hz[0].min(p.crossover_hz[1] / 1.25).min(p.crossover_hz[2] / (1.25 * 1.25));
    let budget = if automated_pick {
        if p.render_quality == 1 {
            100.0
        } else {
            65.0
        }
    } else if p.render_quality == 1 {
        50.0
    } else {
        40.0
    };
    let separation = 2.0 * libm::pow(2.0, budget / (6.0 * half_order));
    libm::floor(fs / (separation * edge)).max(1.0) as usize
}

/// Algorithm 0 applies the same stop-band image budget to every bounded
/// lower band (`b < XOVERS`), not only band zero.
fn band_rate_factors(p: &Params, fs: f64) -> [usize; BANDS] {
    let mut factors = [1; BANDS];
    factors[0] = band_zero_factor(p, fs);
    if p.algorithm != 0 {
        return factors;
    }
    let budget = if p.render_quality == 1 { 50.0 } else { 40.0 };
    for (b, factor) in factors.iter_mut().enumerate().take(XOVERS).skip(1) {
        if p.band[b].mode != BandMode::Active {
            continue;
        }
        let half_order = libm::floor(p.crossover_order[b].clamp(2.0, 20.0)) * 0.5;
        let mut edge = p.crossover_hz[b];
        if b + 1 < XOVERS {
            edge = edge.min(p.crossover_hz[b + 1] / 1.25);
        }
        let separation = 2.0 * libm::pow(2.0, budget / (6.0 * half_order));
        *factor = libm::floor(fs / (separation * edge)).max(1.0) as usize;
    }
    factors
}

/// How many taps band 0's gain interpolator window is shorter on an
/// automated algorithm-3 box whose detectors keep the per-band cadence (the
/// macOS 27 units, see `cadence`). Those units still budget band 0 at the
/// reduced rate the automated pick selects (`band_zero_factor`'s automated
/// branch: 100 dB at quality 1, 65 dB otherwise) and apply each reduced-rate
/// gain over its whole group, so band 0's gain leads by about half a group.
/// The interpolator reproduces that lead when its one-millisecond window
/// loses `factor - 1` taps. Black-box (26B8125 units, MBC alone, 125 Hz
/// steps from -40 dBFS to full scale at eight phases, band-0 edges
/// 100-400 Hz x orders 6-12): the gain after the step then follows the
/// unit within 0.20 dB in every 4 ms window (up to 1.29 dB louder with the
/// full window); steady tones are unchanged. Every other box keeps the full
/// window.
fn band_zero_gain_lead(p: &Params, fs: f64) -> usize {
    let automated = p.threshold_automation.iter().any(|curve| curve.count != 0);
    if cadence(p) != Cadence::Pick || !automated || p.algorithm < 3 || p.band[0].mode != BandMode::Active {
        return 0;
    }
    let half_order = (effective_order(p.crossover_order[0]) / 2) as f64;
    let edge = p.crossover_hz[0].min(p.crossover_hz[1] / 1.25).min(p.crossover_hz[2] / (1.25 * 1.25));
    let budget = if p.render_quality == 1 { 100.0 } else { 65.0 };
    let separation = 2.0 * libm::pow(2.0, budget / (6.0 * half_order));
    let factor = libm::floor(fs / (separation * edge)).max(1.0) as usize;
    factor - 1
}

impl SlidingMax {
    const EMPTY: Self =
        Self { value: [0.0; MAX_DETECTOR_WINDOW], index: [0; MAX_DETECTOR_WINDOW], head: 0, len: 0, next: 0 };

    #[inline]
    fn push(&mut self, value: f64, window: usize) -> f64 {
        let now = self.next;
        self.next = self.next.wrapping_add(1);
        while self.len != 0 && now.wrapping_sub(self.index[self.head]) >= window as u64 {
            let next_head = self.head + 1;
            self.head = if next_head == MAX_DETECTOR_WINDOW { 0 } else { next_head };
            self.len -= 1;
        }
        while self.len != 0 {
            let sum = self.head + self.len - 1;
            let back = if sum >= MAX_DETECTOR_WINDOW { sum - MAX_DETECTOR_WINDOW } else { sum };
            if self.value[back] > value {
                break;
            }
            self.len -= 1;
        }
        let sum = self.head + self.len;
        let back = if sum >= MAX_DETECTOR_WINDOW { sum - MAX_DETECTOR_WINDOW } else { sum };
        self.value[back] = value;
        self.index[back] = now;
        self.len += 1;
        self.value[self.head]
    }
}

/// The real-time state of one linked compressor instance.
pub struct Run {
    half_stage: [HalfStage; XOVERS],
    half_synthesis_path: [Path; BANDS],
    detector_path: [DetectorPath; BANDS],
    band: [Band; BANDS],
    base_band: [Band; BANDS],
    threshold_automation: [ThresholdAutomation; BANDS],
    in_gain: f64,
    out_gain: f64,
    band_in: [f64; BANDS],
    detector_bandwidth: [f64; BANDS],
    curve: [[f64; CURVE_POINTS]; BANDS],
    curve_top_db: f64,
    release: [f64; BANDS],
    release_on: bool,
    overshoot_compensation: bool,
    channels: usize,
    env: [f64; BANDS],
    gain_state: [f64; BANDS],
    last_env_bits: [u64; BANDS],
    last_target: [f64; BANDS],
    detector_window: [usize; BANDS],
    detector_factor: [usize; BANDS],
    detector_phase: [usize; BANDS],
    detector_max: [SlidingMax; BANDS],
    audio_quadrature: [QuadratureEnvelope; MAX_CHANNELS],
    mode4_gain: [Mode4Gain; BANDS],
    band_factor: [usize; BANDS],
    band_phase: [usize; BANDS],
    analytic_pick: bool,
    /// On the host-rate threshold-automation path, band 0's gain is computed
    /// from the previous eight-frame sub-block's pick. Black-box (installed
    /// unit, AID44 strip): band-0 attacks at full scale came 0.1 to 0.2 dB
    /// too early in their first 10 ms; one sub-block of lag brings every
    /// per-box probe within 0.034 dB. A selected-rate band-0 producer instead
    /// consumes its current pick; retaining this lag after rate selection
    /// delays a high-order attack by 64 to 184 host frames.
    band_zero_pick_lag: bool,
    band_zero_previous_pick: f64,
    gain_src: [GainSrc; BANDS],
    half_analysis_low_a: [[[[f32; 2]; MAX_FILTERS]; XOVERS]; MAX_CHANNELS],
    half_analysis_high_a: [[[[f32; 2]; MAX_FILTERS]; XOVERS]; MAX_CHANNELS],
    half_analysis_low_b: [[[[f32; 2]; MAX_FILTERS]; XOVERS]; MAX_CHANNELS],
    half_analysis_high_b: [[[[f32; 2]; MAX_FILTERS]; XOVERS]; MAX_CHANNELS],
    half_synthesis_state: [[[[f32; 2]; MAX_FILTERS]; BANDS]; MAX_CHANNELS],
    detector_state: [[[[f32; 2]; MAX_DETECTOR_FILTERS]; BANDS]; MAX_CHANNELS],
    phase_path: [DetectorPath; BANDS],
    phase_state: [[[[[f32; 2]; MAX_DETECTOR_FILTERS]; BANDS]; MAX_CHANNELS]; 2],
    phase_band_zero_factor: usize,
    phase_band_zero_phase: usize,
}

impl Run {
    pub fn new(p: &Params, fs: f64, channels: usize) -> Run {
        let fs = if fs.is_finite() && fs > 1.0 { fs } else { 48_000.0 };
        let valid = p.valid(fs);
        let q = if valid { p } else { &Params::default() };
        let curve_top_db = if q.algorithm >= 2 { 20.0 } else { 0.0 };
        let edges = [0.0, q.crossover_hz[0], q.crossover_hz[1], q.crossover_hz[2], 20_000.0];
        let reference_edges = [0.0, 100.0, 1000.0, 10_000.0, 20_000.0];
        let mut detector_bandwidth = [1.0; BANDS];
        if q.bandwidth_compensation {
            for b in 0..BANDS {
                // The component applies the normalized reference-band width
                // directly to its detector magnitude.  This is deliberately
                // not converted through sqrt: doing so raises the detector in
                // wide low bands and lowers it in narrow upper bands, tilting
                // the multiband gain away from the saved curve.
                detector_bandwidth[b] = (reference_edges[b + 1] - reference_edges[b]) / (edges[b + 1] - edges[b]);
            }
        }
        let detector_factor = detector_factors(q);
        // Mode 4 shares one two-millisecond odd trailing maximum across all
        // four arms. At the fixed eight-frame cadence this is 11/13/25
        // updates at 44.1/48/96 kHz before any outer band-rate reduction.
        // The eight-frame automation pick shares that window too. Black-box
        // (installed 25G83 unit, a box with threshold automation): with the
        // per-band 10/8/2/1 ms windows, low tones at full scale compressed
        // up to 0.33 dB too far and steps down released up to 1 dB late.
        let window_ms = match cadence(q) {
            Cadence::AnalyticPick | Cadence::PickEight => [2.0; BANDS],
            Cadence::Pick => [10.0, 8.0, 2.0, 1.0],
        };
        let mut detector_window = core::array::from_fn(|b| {
            ((libm::round(window_ms[b] * fs / (1000.0 * detector_factor[b] as f64)) as usize) | 1)
                .clamp(1, MAX_DETECTOR_WINDOW)
        });
        let mut release = core::array::from_fn(|b| {
            if q.release_s > 0.0 {
                libm::exp(-(detector_factor[b] as f64) / (q.release_s * fs))
            } else {
                0.0
            }
        });
        let band_factor = band_rate_factors(q, fs);
        let band_rate = core::array::from_fn::<f64, BANDS, _>(|b| fs / band_factor[b] as f64);
        for b in 0..BANDS {
            if band_factor[b] > 1 {
                detector_window[b] =
                    ((libm::round(window_ms[b] * band_rate[b] / (1000.0 * detector_factor[b] as f64)) as usize) | 1)
                        .clamp(1, MAX_DETECTOR_WINDOW);
                release[b] = if q.release_s > 0.0 {
                    libm::exp(-(detector_factor[b] as f64) / (q.release_s * band_rate[b]))
                } else {
                    0.0
                };
            }
        }
        let half_stage = half_stages(q, fs);
        let mut phase_rates = band_rate;
        if cadence(q) != Cadence::AnalyticPick {
            phase_rates[0] = band_rate[0] / phase_band_zero_factor(q) as f64;
        }
        let mut run = Run {
            half_stage,
            half_synthesis_path: half_synthesis_paths(q, fs, &half_stage),
            detector_path: detector_paths(q, fs),
            band: q.band,
            base_band: q.band,
            threshold_automation: q.threshold_automation,
            in_gain: db_amp(q.input_gain_db),
            out_gain: db_amp(q.output_gain_db),
            band_in: q.band.map(|b| db_amp(b.input_gain_db)),
            detector_bandwidth,
            curve: q.band.map(|b| curve_points(b, curve_top_db)),
            curve_top_db,
            release,
            release_on: q.release_on,
            overshoot_compensation: q.overshoot_compensation,
            channels: channels.min(MAX_CHANNELS),
            env: [0.0; BANDS],
            // The linear gain state starts at unity and the rest gain
            // (makeup included) is reached through the release: black-box,
            // a band with +3.5 dB makeup starts 3.5 dB low and recovers over
            // the release time on the installed unit.
            gain_state: [1.0; BANDS],
            last_env_bits: [u64::MAX; BANDS],
            last_target: [1.0; BANDS],
            detector_window,
            detector_factor,
            detector_phase: [0; BANDS],
            detector_max: [SlidingMax::EMPTY; BANDS],
            audio_quadrature: [QuadratureEnvelope::default(); MAX_CHANNELS],
            mode4_gain: core::array::from_fn(|b| Mode4Gain::new(band_rate[b])),
            band_factor,
            band_phase: [0; BANDS],
            analytic_pick: cadence(q) == Cadence::AnalyticPick,
            band_zero_pick_lag: cadence(q) == Cadence::PickEight && !(q.algorithm >= 3 && band_factor[0] > 1),
            band_zero_previous_pick: 0.0,
            gain_src: core::array::from_fn(|b| {
                if b == 0 {
                    GainSrc::shortened(detector_factor[0], band_rate[0], band_zero_gain_lead(q, fs))
                } else {
                    GainSrc::new(detector_factor[b], band_rate[b])
                }
            }),
            half_analysis_low_a: [[[[0.0; 2]; MAX_FILTERS]; XOVERS]; MAX_CHANNELS],
            half_analysis_high_a: [[[[0.0; 2]; MAX_FILTERS]; XOVERS]; MAX_CHANNELS],
            half_analysis_low_b: [[[[0.0; 2]; MAX_FILTERS]; XOVERS]; MAX_CHANNELS],
            half_analysis_high_b: [[[[0.0; 2]; MAX_FILTERS]; XOVERS]; MAX_CHANNELS],
            half_synthesis_state: [[[[0.0; 2]; MAX_FILTERS]; BANDS]; MAX_CHANNELS],
            detector_state: [[[[0.0; 2]; MAX_DETECTOR_FILTERS]; BANDS]; MAX_CHANNELS],
            phase_path: phase_paths(q, phase_rates),
            phase_state: [[[[[0.0; 2]; MAX_DETECTOR_FILTERS]; BANDS]; MAX_CHANNELS]; 2],
            phase_band_zero_factor: phase_band_zero_factor(q),
            phase_band_zero_phase: 0,
        };
        run.set_automation_input(q.automation_input);
        run
    }

    pub fn reset(&mut self) {
        self.env = [0.0; BANDS];
        self.gain_state = [1.0; BANDS];
        self.last_env_bits = [u64::MAX; BANDS];
        self.last_target = [1.0; BANDS];
        self.detector_max = [SlidingMax::EMPTY; BANDS];
        self.detector_phase = [0; BANDS];
        self.band_zero_previous_pick = 0.0;
        for envelope in &mut self.audio_quadrature {
            envelope.reset();
        }
        self.phase_band_zero_phase = 0;
        for src in &mut self.gain_src {
            src.reset();
        }
        for gain in &mut self.mode4_gain {
            gain.reset();
        }
        self.band_phase = [0; BANDS];
        self.half_analysis_low_a = [[[[0.0; 2]; MAX_FILTERS]; XOVERS]; MAX_CHANNELS];
        self.half_analysis_high_a = [[[[0.0; 2]; MAX_FILTERS]; XOVERS]; MAX_CHANNELS];
        self.half_analysis_low_b = [[[[0.0; 2]; MAX_FILTERS]; XOVERS]; MAX_CHANNELS];
        self.half_analysis_high_b = [[[[0.0; 2]; MAX_FILTERS]; XOVERS]; MAX_CHANNELS];
        self.half_synthesis_state = [[[[0.0; 2]; MAX_FILTERS]; BANDS]; MAX_CHANNELS];
        self.detector_state = [[[[0.0; 2]; MAX_DETECTOR_FILTERS]; BANDS]; MAX_CHANNELS];
        self.phase_state = [[[[[0.0; 2]; MAX_DETECTOR_FILTERS]; BANDS]; MAX_CHANNELS]; 2];
    }

    /// Stereo counterpart of `phase_stage` for `arm`, band `b` across `c = 0, 1`.
    #[inline]
    fn phase_stage_2ch(&mut self, arm: usize, b: usize, v: [f64; 2]) -> [f64; 2] {
        let path = &self.phase_path[b];
        let (st0, st_rest) = self.phase_state[arm].split_at_mut(1);
        let (z0_slice, z1_slice) = (&mut st0[0][b], &mut st_rest[0][b]);
        #[cfg(target_arch = "aarch64")]
        // SAFETY: NEON is mandatory on aarch64; `path.count <= MAX_DETECTOR_FILTERS`.
        unsafe {
            use core::arch::aarch64::*;
            let mut vv = vld1q_f64(v.as_ptr());
            let mut tmp = [0.0f32; 2];
            for (s, (z0, z1)) in path.section[..path.count].iter().zip(z0_slice.iter_mut().zip(z1_slice.iter_mut())) {
                let b0 = vdupq_n_f64(s.b0);
                let b1 = vdupq_n_f64(s.b1);
                let b2 = vdupq_n_f64(s.b2);
                let a1 = vdupq_n_f64(s.a1);
                let a2 = vdupq_n_f64(s.a2);
                let vz0 = vld1q_f64([z0[0] as f64, z1[0] as f64].as_ptr());
                let vz1 = vld1q_f64([z0[1] as f64, z1[1] as f64].as_ptr());
                let o = vaddq_f64(vmulq_f64(b0, vv), vz0);
                let n0 = vaddq_f64(vsubq_f64(vmulq_f64(b1, vv), vmulq_f64(a1, o)), vz1);
                let n1 = vsubq_f64(vmulq_f64(b2, vv), vmulq_f64(a2, o));
                vst1_f32(tmp.as_mut_ptr(), vcvt_f32_f64(n0));
                z0[0] = tmp[0];
                z1[0] = tmp[1];
                vst1_f32(tmp.as_mut_ptr(), vcvt_f32_f64(n1));
                z0[1] = tmp[0];
                z1[1] = tmp[1];
                vv = o;
            }
            let mut out = [0.0f64; 2];
            vst1q_f64(out.as_mut_ptr(), vv);
            out
        }
        #[cfg(not(target_arch = "aarch64"))]
        {
            let mut v0 = v[0];
            let mut v1 = v[1];
            for (s, (z0, z1)) in path.section[..path.count].iter().zip(z0_slice.iter_mut().zip(z1_slice.iter_mut())) {
                let o0 = s.b0 * v0 + z0[0] as f64;
                z0[0] = (s.b1 * v0 - s.a1 * o0 + z0[1] as f64) as f32;
                z0[1] = (s.b2 * v0 - s.a2 * o0) as f32;
                v0 = o0;
                let o1 = s.b0 * v1 + z1[0] as f64;
                z1[0] = (s.b1 * v1 - s.a1 * o1 + z1[1] as f64) as f32;
                z1[1] = (s.b2 * v1 - s.a2 * o1) as f32;
                v1 = o1;
            }
            [v0, v1]
        }
    }

    /// One component through band `b`'s phase stage (Float32 state).
    #[inline]
    fn phase_stage(&mut self, arm: usize, c: usize, b: usize, mut v: f64) -> f64 {
        let path = &self.phase_path[b];
        for (s, z) in path.section[..path.count].iter().zip(self.phase_state[arm][c][b].iter_mut()) {
            let o = s.b0 * v + z[0] as f64;
            z[0] = (s.b1 * v - s.a1 * o + z[1] as f64) as f32;
            z[1] = (s.b2 * v - s.a2 * o) as f32;
            v = o;
        }
        v
    }

    pub fn latency(&self) -> usize {
        0
    }

    /// Sets the box automation input (AU parameter 79). Curves are clamped
    /// at their endpoints and update only the four downward thresholds.
    pub fn set_automation_input(&mut self, input: f64) {
        if !input.is_finite() {
            return;
        }
        for band in 0..BANDS {
            let mut next = self.base_band[band];
            if let Some(threshold) = self.threshold_automation[band].value(input) {
                next.down_threshold_db = threshold;
            }
            self.band[band] = next;
            self.curve[band] = curve_points(next, self.curve_top_db);
            self.last_env_bits[band] = u64::MAX;
        }
    }

    #[cfg(test)]
    pub(crate) fn down_threshold_db(&self, band: usize) -> Option<f64> {
        self.band.get(band).map(|state| state.down_threshold_db)
    }

    #[inline]
    fn half_analyze(
        stages: &[HalfStage; XOVERS],
        band_in: &[f64; BANDS],
        low_state: &mut [[[f32; 2]; MAX_FILTERS]; XOVERS],
        high_state: &mut [[[f32; 2]; MAX_FILTERS]; XOVERS],
        input: f64,
    ) -> [f64; BANDS] {
        // Middle crossover first at every quality: bands 0/1 split from its
        // low half, bands 2/3 from its high half.
        let low_mid = Self::run_detector_path(&stages[1].low, &mut low_state[1], input);
        let high_mid = Self::run_detector_path(&stages[1].high, &mut high_state[1], input);
        [
            Self::run_detector_path(&stages[0].low, &mut low_state[0], low_mid) * band_in[0],
            Self::run_detector_path(&stages[0].high, &mut high_state[0], low_mid) * band_in[1],
            Self::run_detector_path(&stages[2].low, &mut low_state[2], high_mid) * band_in[2],
            Self::run_detector_path(&stages[2].high, &mut high_state[2], high_mid) * band_in[3],
        ]
    }

    /// Runs a section cascade over a stereo block `buf[..len]` with Float32
    /// state rounding after each sample, bit-identical to `run_detector_path`.
    /// Pipelines pairs of sections on aarch64 to halve buffer traffic.
    #[inline]
    fn run_sections_block_2ch(
        sections: &[Section],
        state0: &mut [[f32; 2]],
        state1: &mut [[f32; 2]],
        buf: &mut [[f64; 2]],
    ) {
        #[cfg(target_arch = "aarch64")]
        // SAFETY: NEON is mandatory on aarch64; every pointer read/write stays
        // within `buf` (16-byte `[f64; 2]` elements) and `sections.len()` is
        // bounded by `state0.len().min(state1.len())`.
        unsafe {
            use core::arch::aarch64::*;
            let len = buf.len();
            let base = buf.as_mut_ptr().cast::<f64>();
            let n_sec = sections.len();
            let mut si = 0;
            while si + 1 < n_sec {
                let s0 = &sections[si];
                let s1 = &sections[si + 1];
                let b00 = vdupq_n_f64(s0.b0);
                let b01 = vdupq_n_f64(s0.b1);
                let b02 = vdupq_n_f64(s0.b2);
                let a01 = vdupq_n_f64(s0.a1);
                let a02 = vdupq_n_f64(s0.a2);
                let mut z00 = vld1q_f64([state0[si][0] as f64, state1[si][0] as f64].as_ptr());
                let mut z01 = vld1q_f64([state0[si][1] as f64, state1[si][1] as f64].as_ptr());

                let b10 = vdupq_n_f64(s1.b0);
                let b11 = vdupq_n_f64(s1.b1);
                let b12 = vdupq_n_f64(s1.b2);
                let a11 = vdupq_n_f64(s1.a1);
                let a12 = vdupq_n_f64(s1.a2);
                let mut z10 = vld1q_f64([state0[si + 1][0] as f64, state1[si + 1][0] as f64].as_ptr());
                let mut z11 = vld1q_f64([state0[si + 1][1] as f64, state1[si + 1][1] as f64].as_ptr());

                for i in 0..len {
                    let p = base.add(2 * i);
                    let v = vld1q_f64(p);
                    let o0 = vaddq_f64(vmulq_f64(b00, v), z00);
                    let n00 = vaddq_f64(vsubq_f64(vmulq_f64(b01, v), vmulq_f64(a01, o0)), z01);
                    let n01 = vsubq_f64(vmulq_f64(b02, v), vmulq_f64(a02, o0));
                    z00 = vcvt_f64_f32(vcvt_f32_f64(n00));
                    z01 = vcvt_f64_f32(vcvt_f32_f64(n01));

                    let o1 = vaddq_f64(vmulq_f64(b10, o0), z10);
                    let n10 = vaddq_f64(vsubq_f64(vmulq_f64(b11, o0), vmulq_f64(a11, o1)), z11);
                    let n11 = vsubq_f64(vmulq_f64(b12, o0), vmulq_f64(a12, o1));
                    z10 = vcvt_f64_f32(vcvt_f32_f64(n10));
                    z11 = vcvt_f64_f32(vcvt_f32_f64(n11));
                    vst1q_f64(p, o1);
                }
                let mut tmp = [0.0f32; 2];
                vst1_f32(tmp.as_mut_ptr(), vcvt_f32_f64(z00));
                state0[si][0] = tmp[0];
                state1[si][0] = tmp[1];
                vst1_f32(tmp.as_mut_ptr(), vcvt_f32_f64(z01));
                state0[si][1] = tmp[0];
                state1[si][1] = tmp[1];
                vst1_f32(tmp.as_mut_ptr(), vcvt_f32_f64(z10));
                state0[si + 1][0] = tmp[0];
                state1[si + 1][0] = tmp[1];
                vst1_f32(tmp.as_mut_ptr(), vcvt_f32_f64(z11));
                state0[si + 1][1] = tmp[0];
                state1[si + 1][1] = tmp[1];
                si += 2;
            }
            if si < n_sec {
                let s = &sections[si];
                let b0 = vdupq_n_f64(s.b0);
                let b1 = vdupq_n_f64(s.b1);
                let b2 = vdupq_n_f64(s.b2);
                let a1 = vdupq_n_f64(s.a1);
                let a2 = vdupq_n_f64(s.a2);
                let mut z0 = vld1q_f64([state0[si][0] as f64, state1[si][0] as f64].as_ptr());
                let mut z1 = vld1q_f64([state0[si][1] as f64, state1[si][1] as f64].as_ptr());
                for i in 0..len {
                    let p = base.add(2 * i);
                    let v = vld1q_f64(p);
                    let o = vaddq_f64(vmulq_f64(b0, v), z0);
                    let n0 = vaddq_f64(vsubq_f64(vmulq_f64(b1, v), vmulq_f64(a1, o)), z1);
                    let n1 = vsubq_f64(vmulq_f64(b2, v), vmulq_f64(a2, o));
                    z0 = vcvt_f64_f32(vcvt_f32_f64(n0));
                    z1 = vcvt_f64_f32(vcvt_f32_f64(n1));
                    vst1q_f64(p, o);
                }
                let mut out0 = [0.0f32; 2];
                let mut out1 = [0.0f32; 2];
                vst1_f32(out0.as_mut_ptr(), vcvt_f32_f64(z0));
                vst1_f32(out1.as_mut_ptr(), vcvt_f32_f64(z1));
                state0[si][0] = out0[0];
                state1[si][0] = out0[1];
                state0[si][1] = out1[0];
                state1[si][1] = out1[1];
            }
        }
        #[cfg(not(target_arch = "aarch64"))]
        {
            for (s, (st0, st1)) in sections.iter().zip(state0.iter_mut().zip(state1.iter_mut())) {
                let (b0, b1, b2, a1, a2) = (s.b0, s.b1, s.b2, s.a1, s.a2);
                let (mut z00, mut z01) = (st0[0], st0[1]);
                let (mut z10, mut z11) = (st1[0], st1[1]);
                for pair in buf.iter_mut() {
                    let v0 = pair[0];
                    let o0 = b0 * v0 + z00 as f64;
                    z00 = (b1 * v0 - a1 * o0 + z01 as f64) as f32;
                    z01 = (b2 * v0 - a2 * o0) as f32;
                    pair[0] = o0;
                    let v1 = pair[1];
                    let o1 = b0 * v1 + z10 as f64;
                    z10 = (b1 * v1 - a1 * o1 + z11 as f64) as f32;
                    z11 = (b2 * v1 - a2 * o1) as f32;
                    pair[1] = o1;
                }
                *st0 = [z00, z01];
                *st1 = [z10, z11];
            }
        }
    }

    /// Runs the same section cascade over two independent stereo blocks `buf_a`
    /// and `buf_b` in lockstep (4 independent lanes), hiding biquad recurrence
    /// latency across the two quadrature arms in `analytic_pick` mode.
    #[inline]
    fn run_sections_block_2ch_pair(
        sections: &[Section],
        state_a0: &mut [[f32; 2]],
        state_a1: &mut [[f32; 2]],
        buf_a: &mut [[f64; 2]],
        state_b0: &mut [[f32; 2]],
        state_b1: &mut [[f32; 2]],
        buf_b: &mut [[f64; 2]],
    ) {
        #[cfg(target_arch = "aarch64")]
        // SAFETY: NEON is mandatory on aarch64; `buf_a.len() == buf_b.len()`.
        unsafe {
            use core::arch::aarch64::*;
            let len = buf_a.len().min(buf_b.len());
            let base_a = buf_a.as_mut_ptr().cast::<f64>();
            let base_b = buf_b.as_mut_ptr().cast::<f64>();
            let n_sec = sections.len();
            let mut si = 0;
            while si + 1 < n_sec {
                let s0 = &sections[si];
                let s1 = &sections[si + 1];
                let b00 = vdupq_n_f64(s0.b0);
                let b01 = vdupq_n_f64(s0.b1);
                let b02 = vdupq_n_f64(s0.b2);
                let a01 = vdupq_n_f64(s0.a1);
                let a02 = vdupq_n_f64(s0.a2);
                let mut za00 = vld1q_f64([state_a0[si][0] as f64, state_a1[si][0] as f64].as_ptr());
                let mut za01 = vld1q_f64([state_a0[si][1] as f64, state_a1[si][1] as f64].as_ptr());
                let mut zb00 = vld1q_f64([state_b0[si][0] as f64, state_b1[si][0] as f64].as_ptr());
                let mut zb01 = vld1q_f64([state_b0[si][1] as f64, state_b1[si][1] as f64].as_ptr());

                let b10 = vdupq_n_f64(s1.b0);
                let b11 = vdupq_n_f64(s1.b1);
                let b12 = vdupq_n_f64(s1.b2);
                let a11 = vdupq_n_f64(s1.a1);
                let a12 = vdupq_n_f64(s1.a2);
                let mut za10 = vld1q_f64([state_a0[si + 1][0] as f64, state_a1[si + 1][0] as f64].as_ptr());
                let mut za11 = vld1q_f64([state_a0[si + 1][1] as f64, state_a1[si + 1][1] as f64].as_ptr());
                let mut zb10 = vld1q_f64([state_b0[si + 1][0] as f64, state_b1[si + 1][0] as f64].as_ptr());
                let mut zb11 = vld1q_f64([state_b0[si + 1][1] as f64, state_b1[si + 1][1] as f64].as_ptr());

                for i in 0..len {
                    let pa = base_a.add(2 * i);
                    let pb = base_b.add(2 * i);
                    let va = vld1q_f64(pa);
                    let vb = vld1q_f64(pb);

                    let oa0 = vaddq_f64(vmulq_f64(b00, va), za00);
                    let ob0 = vaddq_f64(vmulq_f64(b00, vb), zb00);
                    let na00 = vaddq_f64(vsubq_f64(vmulq_f64(b01, va), vmulq_f64(a01, oa0)), za01);
                    let nb00 = vaddq_f64(vsubq_f64(vmulq_f64(b01, vb), vmulq_f64(a01, ob0)), zb01);
                    let na01 = vsubq_f64(vmulq_f64(b02, va), vmulq_f64(a02, oa0));
                    let nb01 = vsubq_f64(vmulq_f64(b02, vb), vmulq_f64(a02, ob0));
                    za00 = vcvt_f64_f32(vcvt_f32_f64(na00));
                    zb00 = vcvt_f64_f32(vcvt_f32_f64(nb00));
                    za01 = vcvt_f64_f32(vcvt_f32_f64(na01));
                    zb01 = vcvt_f64_f32(vcvt_f32_f64(nb01));

                    let oa1 = vaddq_f64(vmulq_f64(b10, oa0), za10);
                    let ob1 = vaddq_f64(vmulq_f64(b10, ob0), zb10);
                    let na10 = vaddq_f64(vsubq_f64(vmulq_f64(b11, oa0), vmulq_f64(a11, oa1)), za11);
                    let nb10 = vaddq_f64(vsubq_f64(vmulq_f64(b11, ob0), vmulq_f64(a11, ob1)), zb11);
                    let na11 = vsubq_f64(vmulq_f64(b12, oa0), vmulq_f64(a12, oa1));
                    let nb11 = vsubq_f64(vmulq_f64(b12, ob0), vmulq_f64(a12, ob1));
                    za10 = vcvt_f64_f32(vcvt_f32_f64(na10));
                    zb10 = vcvt_f64_f32(vcvt_f32_f64(nb10));
                    za11 = vcvt_f64_f32(vcvt_f32_f64(na11));
                    zb11 = vcvt_f64_f32(vcvt_f32_f64(nb11));

                    vst1q_f64(pa, oa1);
                    vst1q_f64(pb, ob1);
                }
                let mut tmp = [0.0f32; 2];
                vst1_f32(tmp.as_mut_ptr(), vcvt_f32_f64(za00));
                state_a0[si][0] = tmp[0];
                state_a1[si][0] = tmp[1];
                vst1_f32(tmp.as_mut_ptr(), vcvt_f32_f64(za01));
                state_a0[si][1] = tmp[0];
                state_a1[si][1] = tmp[1];
                vst1_f32(tmp.as_mut_ptr(), vcvt_f32_f64(zb00));
                state_b0[si][0] = tmp[0];
                state_b1[si][0] = tmp[1];
                vst1_f32(tmp.as_mut_ptr(), vcvt_f32_f64(zb01));
                state_b0[si][1] = tmp[0];
                state_b1[si][1] = tmp[1];

                vst1_f32(tmp.as_mut_ptr(), vcvt_f32_f64(za10));
                state_a0[si + 1][0] = tmp[0];
                state_a1[si + 1][0] = tmp[1];
                vst1_f32(tmp.as_mut_ptr(), vcvt_f32_f64(za11));
                state_a0[si + 1][1] = tmp[0];
                state_a1[si + 1][1] = tmp[1];
                vst1_f32(tmp.as_mut_ptr(), vcvt_f32_f64(zb10));
                state_b0[si + 1][0] = tmp[0];
                state_b1[si + 1][0] = tmp[1];
                vst1_f32(tmp.as_mut_ptr(), vcvt_f32_f64(zb11));
                state_b0[si + 1][1] = tmp[0];
                state_b1[si + 1][1] = tmp[1];
                si += 2;
            }
            if si < n_sec {
                let s = &sections[si];
                let b0 = vdupq_n_f64(s.b0);
                let b1 = vdupq_n_f64(s.b1);
                let b2 = vdupq_n_f64(s.b2);
                let a1 = vdupq_n_f64(s.a1);
                let a2 = vdupq_n_f64(s.a2);
                let mut za0 = vld1q_f64([state_a0[si][0] as f64, state_a1[si][0] as f64].as_ptr());
                let mut za1 = vld1q_f64([state_a0[si][1] as f64, state_a1[si][1] as f64].as_ptr());
                let mut zb0 = vld1q_f64([state_b0[si][0] as f64, state_b1[si][0] as f64].as_ptr());
                let mut zb1 = vld1q_f64([state_b0[si][1] as f64, state_b1[si][1] as f64].as_ptr());
                for i in 0..len {
                    let pa = base_a.add(2 * i);
                    let pb = base_b.add(2 * i);
                    let va = vld1q_f64(pa);
                    let vb = vld1q_f64(pb);
                    let oa = vaddq_f64(vmulq_f64(b0, va), za0);
                    let ob = vaddq_f64(vmulq_f64(b0, vb), zb0);
                    let na0 = vaddq_f64(vsubq_f64(vmulq_f64(b1, va), vmulq_f64(a1, oa)), za1);
                    let nb0 = vaddq_f64(vsubq_f64(vmulq_f64(b1, vb), vmulq_f64(a1, ob)), zb1);
                    let na1 = vsubq_f64(vmulq_f64(b2, va), vmulq_f64(a2, oa));
                    let nb1 = vsubq_f64(vmulq_f64(b2, vb), vmulq_f64(a2, ob));
                    za0 = vcvt_f64_f32(vcvt_f32_f64(na0));
                    zb0 = vcvt_f64_f32(vcvt_f32_f64(nb0));
                    za1 = vcvt_f64_f32(vcvt_f32_f64(na1));
                    zb1 = vcvt_f64_f32(vcvt_f32_f64(nb1));
                    vst1q_f64(pa, oa);
                    vst1q_f64(pb, ob);
                }
                let mut tmp = [0.0f32; 2];
                vst1_f32(tmp.as_mut_ptr(), vcvt_f32_f64(za0));
                state_a0[si][0] = tmp[0];
                state_a1[si][0] = tmp[1];
                vst1_f32(tmp.as_mut_ptr(), vcvt_f32_f64(za1));
                state_a0[si][1] = tmp[0];
                state_a1[si][1] = tmp[1];
                vst1_f32(tmp.as_mut_ptr(), vcvt_f32_f64(zb0));
                state_b0[si][0] = tmp[0];
                state_b1[si][0] = tmp[1];
                vst1_f32(tmp.as_mut_ptr(), vcvt_f32_f64(zb1));
                state_b0[si][1] = tmp[0];
                state_b1[si][1] = tmp[1];
            }
        }
        #[cfg(not(target_arch = "aarch64"))]
        {
            Self::run_sections_block_2ch(sections, state_a0, state_a1, buf_a);
            Self::run_sections_block_2ch(sections, state_b0, state_b1, buf_b);
        }
    }

    /// Runs two independent stereo cascades (with different section lists) in
    /// lockstep to fill multiple FP pipelines during synthesis.
    #[allow(clippy::too_many_arguments)]
    #[inline]
    fn run_two_cascades_2ch(
        sec_p: &[Section],
        st_p0: &mut [[f32; 2]],
        st_p1: &mut [[f32; 2]],
        buf_p: &mut [[f64; 2]],
        sec_q: &[Section],
        st_q0: &mut [[f32; 2]],
        st_q1: &mut [[f32; 2]],
        buf_q: &mut [[f64; 2]],
    ) {
        #[cfg(target_arch = "aarch64")]
        let common = sec_p.len().min(sec_q.len());
        #[cfg(target_arch = "aarch64")]
        // SAFETY: NEON is mandatory on aarch64; `buf_p.len() == buf_q.len()`.
        unsafe {
            use core::arch::aarch64::*;
            let len = buf_p.len().min(buf_q.len());
            let base_p = buf_p.as_mut_ptr().cast::<f64>();
            let base_q = buf_q.as_mut_ptr().cast::<f64>();
            for si in 0..common {
                let sp = &sec_p[si];
                let sq = &sec_q[si];
                let bp0 = vdupq_n_f64(sp.b0);
                let bp1 = vdupq_n_f64(sp.b1);
                let bp2 = vdupq_n_f64(sp.b2);
                let ap1 = vdupq_n_f64(sp.a1);
                let ap2 = vdupq_n_f64(sp.a2);
                let mut zp0 = vld1q_f64([st_p0[si][0] as f64, st_p1[si][0] as f64].as_ptr());
                let mut zp1 = vld1q_f64([st_p0[si][1] as f64, st_p1[si][1] as f64].as_ptr());

                let bq0 = vdupq_n_f64(sq.b0);
                let bq1 = vdupq_n_f64(sq.b1);
                let bq2 = vdupq_n_f64(sq.b2);
                let aq1 = vdupq_n_f64(sq.a1);
                let aq2 = vdupq_n_f64(sq.a2);
                let mut zq0 = vld1q_f64([st_q0[si][0] as f64, st_q1[si][0] as f64].as_ptr());
                let mut zq1 = vld1q_f64([st_q0[si][1] as f64, st_q1[si][1] as f64].as_ptr());

                for i in 0..len {
                    let pp = base_p.add(2 * i);
                    let pq = base_q.add(2 * i);
                    let vp = vld1q_f64(pp);
                    let vq = vld1q_f64(pq);
                    let op = vaddq_f64(vmulq_f64(bp0, vp), zp0);
                    let oq = vaddq_f64(vmulq_f64(bq0, vq), zq0);
                    let np0 = vaddq_f64(vsubq_f64(vmulq_f64(bp1, vp), vmulq_f64(ap1, op)), zp1);
                    let nq0 = vaddq_f64(vsubq_f64(vmulq_f64(bq1, vq), vmulq_f64(aq1, oq)), zq1);
                    let np1 = vsubq_f64(vmulq_f64(bp2, vp), vmulq_f64(ap2, op));
                    let nq1 = vsubq_f64(vmulq_f64(bq2, vq), vmulq_f64(aq2, oq));
                    zp0 = vcvt_f64_f32(vcvt_f32_f64(np0));
                    zq0 = vcvt_f64_f32(vcvt_f32_f64(nq0));
                    zp1 = vcvt_f64_f32(vcvt_f32_f64(np1));
                    zq1 = vcvt_f64_f32(vcvt_f32_f64(nq1));
                    vst1q_f64(pp, op);
                    vst1q_f64(pq, oq);
                }
                let mut tmp = [0.0f32; 2];
                vst1_f32(tmp.as_mut_ptr(), vcvt_f32_f64(zp0));
                st_p0[si][0] = tmp[0];
                st_p1[si][0] = tmp[1];
                vst1_f32(tmp.as_mut_ptr(), vcvt_f32_f64(zp1));
                st_p0[si][1] = tmp[0];
                st_p1[si][1] = tmp[1];
                vst1_f32(tmp.as_mut_ptr(), vcvt_f32_f64(zq0));
                st_q0[si][0] = tmp[0];
                st_q1[si][0] = tmp[1];
                vst1_f32(tmp.as_mut_ptr(), vcvt_f32_f64(zq1));
                st_q0[si][1] = tmp[0];
                st_q1[si][1] = tmp[1];
            }
        }
        #[cfg(not(target_arch = "aarch64"))]
        let common = 0;
        if common < sec_p.len() {
            Self::run_sections_block_2ch(&sec_p[common..], &mut st_p0[common..], &mut st_p1[common..], buf_p);
        }
        if common < sec_q.len() {
            Self::run_sections_block_2ch(&sec_q[common..], &mut st_q0[common..], &mut st_q1[common..], buf_q);
        }
    }

    #[allow(clippy::too_many_arguments)]
    #[inline]
    fn half_analyze_block_2ch_ab(
        stages: &[HalfStage; XOVERS],
        band_in: &[f64; BANDS],
        low_a: &mut [[[[f32; 2]; MAX_FILTERS]; XOVERS]; MAX_CHANNELS],
        high_a: &mut [[[[f32; 2]; MAX_FILTERS]; XOVERS]; MAX_CHANNELS],
        low_b: &mut [[[[f32; 2]; MAX_FILTERS]; XOVERS]; MAX_CHANNELS],
        high_b: &mut [[[[f32; 2]; MAX_FILTERS]; XOVERS]; MAX_CHANNELS],
        in_a: &[[f64; 2]],
        in_b: &[[f64; 2]],
        out_a: &mut [[[f64; 2]; 64]; BANDS],
        out_b: &mut [[[f64; 2]; 64]; BANDS],
    ) {
        let len = in_a.len();
        let (la0, la_r) = low_a.split_at_mut(1);
        let (ha0, ha_r) = high_a.split_at_mut(1);
        let (lb0, lb_r) = low_b.split_at_mut(1);
        let (hb0, hb_r) = high_b.split_at_mut(1);
        let (la0, la1) = (&mut la0[0], &mut la_r[0]);
        let (ha0, ha1) = (&mut ha0[0], &mut ha_r[0]);
        let (lb0, lb1) = (&mut lb0[0], &mut lb_r[0]);
        let (hb0, hb1) = (&mut hb0[0], &mut hb_r[0]);

        let mut low_mid_a = [[0.0f64; 2]; 64];
        let mut high_mid_a = [[0.0f64; 2]; 64];
        let mut low_mid_b = [[0.0f64; 2]; 64];
        let mut high_mid_b = [[0.0f64; 2]; 64];
        low_mid_a[..len].copy_from_slice(in_a);
        high_mid_a[..len].copy_from_slice(in_a);
        low_mid_b[..len].copy_from_slice(in_b);
        high_mid_b[..len].copy_from_slice(in_b);

        Self::run_sections_block_2ch_pair(
            &stages[1].low.section[..stages[1].low.count],
            &mut la0[1],
            &mut la1[1],
            &mut low_mid_a[..len],
            &mut lb0[1],
            &mut lb1[1],
            &mut low_mid_b[..len],
        );
        Self::run_sections_block_2ch_pair(
            &stages[1].high.section[..stages[1].high.count],
            &mut ha0[1],
            &mut ha1[1],
            &mut high_mid_a[..len],
            &mut hb0[1],
            &mut hb1[1],
            &mut high_mid_b[..len],
        );

        out_a[0][..len].copy_from_slice(&low_mid_a[..len]);
        out_a[1][..len].copy_from_slice(&low_mid_a[..len]);
        out_a[2][..len].copy_from_slice(&high_mid_a[..len]);
        out_a[3][..len].copy_from_slice(&high_mid_a[..len]);
        out_b[0][..len].copy_from_slice(&low_mid_b[..len]);
        out_b[1][..len].copy_from_slice(&low_mid_b[..len]);
        out_b[2][..len].copy_from_slice(&high_mid_b[..len]);
        out_b[3][..len].copy_from_slice(&high_mid_b[..len]);

        Self::run_sections_block_2ch_pair(
            &stages[0].low.section[..stages[0].low.count],
            &mut la0[0],
            &mut la1[0],
            &mut out_a[0][..len],
            &mut lb0[0],
            &mut lb1[0],
            &mut out_b[0][..len],
        );
        Self::run_sections_block_2ch_pair(
            &stages[0].high.section[..stages[0].high.count],
            &mut ha0[0],
            &mut ha1[0],
            &mut out_a[1][..len],
            &mut hb0[0],
            &mut hb1[0],
            &mut out_b[1][..len],
        );
        Self::run_sections_block_2ch_pair(
            &stages[2].low.section[..stages[2].low.count],
            &mut la0[2],
            &mut la1[2],
            &mut out_a[2][..len],
            &mut lb0[2],
            &mut lb1[2],
            &mut out_b[2][..len],
        );
        Self::run_sections_block_2ch_pair(
            &stages[2].high.section[..stages[2].high.count],
            &mut ha0[2],
            &mut ha1[2],
            &mut out_a[3][..len],
            &mut hb0[2],
            &mut hb1[2],
            &mut out_b[3][..len],
        );
        for b in 0..BANDS {
            let g = band_in[b];
            for i in 0..len {
                out_a[b][i][0] *= g;
                out_a[b][i][1] *= g;
                out_b[b][i][0] *= g;
                out_b[b][i][1] *= g;
            }
        }
    }

    #[inline]
    fn half_analyze_block_2ch(
        stages: &[HalfStage; XOVERS],
        band_in: &[f64; BANDS],
        low_state: &mut [[[[f32; 2]; MAX_FILTERS]; XOVERS]; MAX_CHANNELS],
        high_state: &mut [[[[f32; 2]; MAX_FILTERS]; XOVERS]; MAX_CHANNELS],
        input: &[[f64; 2]],
        out: &mut [[[f64; 2]; 64]; BANDS],
    ) {
        let len = input.len();
        let (low0, low_rest) = low_state.split_at_mut(1);
        let (high0, high_rest) = high_state.split_at_mut(1);
        let (low0, low1) = (&mut low0[0], &mut low_rest[0]);
        let (high0, high1) = (&mut high0[0], &mut high_rest[0]);

        let mut low_mid = [[0.0f64; 2]; 64];
        let mut high_mid = [[0.0f64; 2]; 64];
        low_mid[..len].copy_from_slice(input);
        high_mid[..len].copy_from_slice(input);
        Self::run_two_cascades_2ch(
            &stages[1].low.section[..stages[1].low.count],
            &mut low0[1],
            &mut low1[1],
            &mut low_mid[..len],
            &stages[1].high.section[..stages[1].high.count],
            &mut high0[1],
            &mut high1[1],
            &mut high_mid[..len],
        );

        let (b01, b23) = out.split_at_mut(2);
        let (b0, b1) = b01.split_at_mut(1);
        let (b2, b3) = b23.split_at_mut(1);
        b0[0][..len].copy_from_slice(&low_mid[..len]);
        b1[0][..len].copy_from_slice(&low_mid[..len]);
        b2[0][..len].copy_from_slice(&high_mid[..len]);
        b3[0][..len].copy_from_slice(&high_mid[..len]);

        Self::run_two_cascades_2ch(
            &stages[0].low.section[..stages[0].low.count],
            &mut low0[0],
            &mut low1[0],
            &mut b0[0][..len],
            &stages[0].high.section[..stages[0].high.count],
            &mut high0[0],
            &mut high1[0],
            &mut b1[0][..len],
        );
        Self::run_two_cascades_2ch(
            &stages[2].low.section[..stages[2].low.count],
            &mut low0[2],
            &mut low1[2],
            &mut b2[0][..len],
            &stages[2].high.section[..stages[2].high.count],
            &mut high0[2],
            &mut high1[2],
            &mut b3[0][..len],
        );
        for b in 0..BANDS {
            let g = band_in[b];
            for p in &mut out[b][..len] {
                p[0] *= g;
                p[1] *= g;
            }
        }
    }

    #[inline]
    fn half_synthesize_block_2ch(
        paths: &[Path; BANDS],
        state: &mut [[[[f32; 2]; MAX_FILTERS]; BANDS]; MAX_CHANNELS],
        bands: &mut [[[f64; 2]; 64]; BANDS],
        out: &mut [[f64; 2]],
    ) {
        let len = out.len();
        let (st0, st_rest) = state.split_at_mut(1);
        let (st0, st1) = (&mut st0[0], &mut st_rest[0]);
        let (b01, b23) = bands.split_at_mut(2);
        let (b0, b1) = b01.split_at_mut(1);
        let (b2, b3) = b23.split_at_mut(1);
        let (st0_01, st0_23) = st0.split_at_mut(2);
        let (st0_0, st0_1) = st0_01.split_at_mut(1);
        let (st0_2, st0_3) = st0_23.split_at_mut(1);
        let (st1_01, st1_23) = st1.split_at_mut(2);
        let (st1_0, st1_1) = st1_01.split_at_mut(1);
        let (st1_2, st1_3) = st1_23.split_at_mut(1);

        Self::run_two_cascades_2ch(
            &paths[0].section[..paths[0].count],
            &mut st0_0[0],
            &mut st1_0[0],
            &mut b0[0][..len],
            &paths[1].section[..paths[1].count],
            &mut st0_1[0],
            &mut st1_1[0],
            &mut b1[0][..len],
        );
        Self::run_two_cascades_2ch(
            &paths[2].section[..paths[2].count],
            &mut st0_2[0],
            &mut st1_2[0],
            &mut b2[0][..len],
            &paths[3].section[..paths[3].count],
            &mut st0_3[0],
            &mut st1_3[0],
            &mut b3[0][..len],
        );
        for i in 0..len {
            out[i][0] = b0[0][i][0] + b1[0][i][0] + b2[0][i][0] + b3[0][i][0];
            out[i][1] = b0[0][i][1] + b1[0][i][1] + b2[0][i][1] + b3[0][i][1];
        }
    }

    #[inline]
    fn half_synthesize(
        paths: &[Path; BANDS],
        state: &mut [[[f32; 2]; MAX_FILTERS]; BANDS],
        bands: [f64; BANDS],
    ) -> f64 {
        let mut output = 0.0;
        for band in 0..BANDS {
            output += Self::run_detector_path(&paths[band], &mut state[band], bands[band]);
        }
        output
    }

    #[inline]
    fn detect(&mut self, c: usize, x: f64, phase_band_zero_sample: bool) -> ([f64; BANDS], [f64; BANDS]) {
        let mut base = [0.0; BANDS];
        let mut overshoot = [0.0; BANDS];
        if self.analytic_pick {
            return (base, overshoot);
        }
        for b in 0..BANDS {
            if self.band_factor[b] > 1 {
                continue;
            }
            let mut v = x;
            for i in 0..self.detector_path[b].count {
                let s = self.detector_path[b].section[i];
                let z = &mut self.detector_state[c][b][i];
                let o = s.b0 * v + z[0] as f64;
                z[0] = (s.b1 * v - s.a1 * o + z[1] as f64) as f32;
                z[1] = (s.b2 * v - s.a2 * o) as f32;
                v = o;
            }
            let scale = self.band_in[b] * self.detector_bandwidth[b];
            base[b] = (v.abs() * scale) as f32 as f64;
            // The real-waveform detectors pick |stage(band waveform)|; the
            // analytic detector compensates its two components in `process`.
            let phase_stage_sample = b != 0 || phase_band_zero_sample;
            if self.overshoot_compensation && phase_stage_sample {
                let phase = self.phase_stage(0, c, b, v);
                overshoot[b] = (phase.abs() * scale) as f32 as f64;
            }
        }
        (base, overshoot)
    }

    /// Single-precision-state biquad cascade (the detector's storage width).
    #[inline]
    fn run_detector_path(path: &Path, state: &mut [[f32; 2]; MAX_FILTERS], mut v: f64) -> f64 {
        for (s, z) in path.section[..path.count].iter().zip(state.iter_mut()) {
            let o = s.b0 * v + z[0] as f64;
            z[0] = (s.b1 * v - s.a1 * o + z[1] as f64) as f32;
            z[1] = (s.b2 * v - s.a2 * o) as f32;
            v = o;
        }
        v
    }

    fn gain(&mut self, b: usize) -> f64 {
        let p = self.band[b];
        if p.mode == BandMode::Mute {
            return 0.0;
        }
        if p.mode == BandMode::Pass {
            return 1.0;
        }
        let level = 20.0 * libm::log10(self.env[b].max(1e-5));
        spline_gain(&self.curve[b], level, self.curve_top_db)
    }

    #[inline]
    fn window_max(&mut self, b: usize, value: f64) -> f64 {
        self.detector_max[b].push(value, self.detector_window[b])
    }

    #[inline]
    fn update_gain(&mut self, b: usize, held: f64) -> f64 {
        self.env[b] = held;
        let bits = held.to_bits();
        let target = if bits == self.last_env_bits[b] {
            self.last_target[b]
        } else {
            let t = self.gain(b);
            self.last_env_bits[b] = bits;
            self.last_target[b] = t;
            t
        };
        let recovery = if self.release_on { self.release[b] } else { 0.0 };
        let gain =
            if target <= self.gain_state[b] { target } else { target + (self.gain_state[b] - target) * recovery };
        self.gain_state[b] = gain;
        gain
    }

    #[inline]
    fn saturate(flavor: Option<u32>, x: f64) -> f64 {
        let Some(f) = flavor else { return x };
        match f {
            0 => x.clamp(-1.0, 1.0),
            1 => {
                let v = x.clamp(-2.965, 2.965);
                1.011_726_737 * v - 0.153_421_387 * v * v * v
            }
            2 => libm::sin(x),
            3 => libm::sin(x.clamp(-core::f64::consts::FRAC_PI_2, core::f64::consts::FRAC_PI_2)),
            4 => 0.5 * (x + libm::sin(x)),
            _ => x,
        }
    }

    #[inline]
    /// The band saturator shapes the gained band, as on the analytic path.
    /// Black-box (installed unit, AID37/42 strips with every band on
    /// flavour 1): shaping before the gain left full-scale tones 0.05 to
    /// 0.09 dB low; after the gain every per-box probe is within 0.02 dB.
    fn band_output(flavor: Option<u32>, gain: f64, x: f64) -> f64 {
        Self::saturate(flavor, gain * x)
    }

    /// Vectorized stereo analytic envelope magnitude:
    /// `out[i] = max_c( (f64::from(sqrtf((a[i][c] as f32)^2 + (b[i][c] as f32)^2)) * bw) as f32 as f64 )`
    /// 0 ULP bit-exact vs scalar `libm::sqrtf`.
    #[inline]
    fn analytic_env_chunk(ba: &[[f64; 2]], bb: &[[f64; 2]], bw: f64, out: &mut [f64]) {
        let len = out.len();
        #[cfg(target_arch = "aarch64")]
        // SAFETY: NEON is mandatory on aarch64; `ba`, `bb`, `out` all cover `len` frames.
        unsafe {
            use core::arch::aarch64::*;
            let pa = ba.as_ptr().cast::<f64>();
            let pb = bb.as_ptr().cast::<f64>();
            let vbw = vdupq_n_f64(bw);
            let mut i = 0;
            while i + 1 < len {
                let a0 = vcvt_f32_f64(vld1q_f64(pa.add(2 * i)));
                let a1 = vcvt_f32_f64(vld1q_f64(pa.add(2 * i + 2)));
                let b0 = vcvt_f32_f64(vld1q_f64(pb.add(2 * i)));
                let b1 = vcvt_f32_f64(vld1q_f64(pb.add(2 * i + 2)));
                let a4 = vcombine_f32(a0, a1);
                let b4 = vcombine_f32(b0, b1);
                let mag4 = vsqrtq_f32(vaddq_f32(vmulq_f32(a4, a4), vmulq_f32(b4, b4)));
                let m0 = vcvt_f32_f64(vmulq_f64(vcvt_f64_f32(vget_low_f32(mag4)), vbw));
                let m1 = vcvt_f32_f64(vmulq_f64(vcvt_f64_f32(vget_high_f32(mag4)), vbw));
                let d00 = f64::from(vget_lane_f32::<0>(m0));
                let d01 = f64::from(vget_lane_f32::<1>(m0));
                let d10 = f64::from(vget_lane_f32::<0>(m1));
                let d11 = f64::from(vget_lane_f32::<1>(m1));
                out[i] = d00.max(d01);
                out[i + 1] = d10.max(d11);
                i += 2;
            }
            if i < len {
                let a0 = vcvt_f32_f64(vld1q_f64(pa.add(2 * i)));
                let b0 = vcvt_f32_f64(vld1q_f64(pb.add(2 * i)));
                let mag = vsqrt_f32(vadd_f32(vmul_f32(a0, a0), vmul_f32(b0, b0)));
                let m = vcvt_f32_f64(vmulq_f64(vcvt_f64_f32(mag), vbw));
                out[i] = f64::from(vget_lane_f32::<0>(m)).max(f64::from(vget_lane_f32::<1>(m)));
            }
        }
        #[cfg(not(target_arch = "aarch64"))]
        for i in 0..len {
            let a0 = ba[i][0] as f32;
            let q0 = bb[i][0] as f32;
            let a1 = ba[i][1] as f32;
            let q1 = bb[i][1] as f32;
            let d0 = (f64::from(libm::sqrtf(a0 * a0 + q0 * q0)) * bw) as f32 as f64;
            let d1 = (f64::from(libm::sqrtf(a1 * a1 + q1 * q1)) * bw) as f32 as f64;
            out[i] = d0.max(d1);
        }
    }

    #[inline]
    fn stereo_state_is_finite(&self) -> bool {
        self.half_analysis_low_a[..2].iter().flatten().flatten().flatten().all(|v| v.is_finite())
            && self.half_analysis_high_a[..2].iter().flatten().flatten().flatten().all(|v| v.is_finite())
            && (!self.analytic_pick
                || (self.half_analysis_low_b[..2].iter().flatten().flatten().flatten().all(|v| v.is_finite())
                    && self.half_analysis_high_b[..2].iter().flatten().flatten().flatten().all(|v| v.is_finite())))
            && self.half_synthesis_state[..2].iter().flatten().flatten().flatten().all(|v| v.is_finite())
    }

    pub fn process(&mut self, bufs: &mut [&mut [f32]], frames: usize) {
        let n = bufs.len().min(self.channels).min(MAX_CHANNELS);
        if n == 2 && bufs[0].len() >= frames && bufs[1].len() >= frames && self.stereo_state_is_finite() {
            self.process_stereo(bufs, frames);
            return;
        }
        let mut bands_a = [[0.0; BANDS]; MAX_CHANNELS];
        let mut bands_b = [[0.0; BANDS]; MAX_CHANNELS];
        for i in 0..frames {
            let band_sample: [bool; BANDS] = core::array::from_fn(|b| self.band_phase[b] == 0);
            let phase_band_zero_sample = self.phase_band_zero_phase == 0;
            let mut detector = [0.0f64; BANDS];
            let mut overshoot = [0.0f64; BANDS];
            for c in 0..n {
                let x = bufs[c].get(i).copied().unwrap_or(0.0);
                let x = if x.is_finite() { x.clamp(-INPUT_BOUND, INPUT_BOUND) as f64 } else { 0.0 };
                let input = self.in_gain * x;
                // Mode 4 keeps the two analytic components separate through
                // the band tree. They collapse only after the coupled gain
                // recurrence below; quality 2 keeps the real path.
                if self.analytic_pick {
                    let (a, b) = self.audio_quadrature[c].push_components(input as f32);
                    bands_a[c] = Self::half_analyze(
                        &self.half_stage,
                        &self.band_in,
                        &mut self.half_analysis_low_a[c],
                        &mut self.half_analysis_high_a[c],
                        f64::from(a),
                    );
                    bands_b[c] = Self::half_analyze(
                        &self.half_stage,
                        &self.band_in,
                        &mut self.half_analysis_low_b[c],
                        &mut self.half_analysis_high_b[c],
                        f64::from(b),
                    );
                } else {
                    // The real path takes the same analysis halves; its gain
                    // sits between them and the synthesis halves too.
                    bands_a[c] = Self::half_analyze(
                        &self.half_stage,
                        &self.band_in,
                        &mut self.half_analysis_low_a[c],
                        &mut self.half_analysis_high_a[c],
                        input,
                    );
                }
                let (mut detected, mut overshoot_arm) = self.detect(c, input, phase_band_zero_sample);
                if !self.analytic_pick {
                    for b in 0..BANDS {
                        if self.band_factor[b] > 1 && band_sample[b] {
                            detected[b] = (bands_a[c][b].abs() * self.detector_bandwidth[b]) as f32 as f64;
                            if self.overshoot_compensation && (b != 0 || phase_band_zero_sample) {
                                let phase = self.phase_stage(0, c, b, bands_a[c][b]);
                                overshoot_arm[b] = (phase.abs() * self.detector_bandwidth[b]) as f32 as f64;
                            }
                        }
                    }
                }
                if self.overshoot_compensation && self.analytic_pick {
                    for b in 0..BANDS {
                        if self.band_factor[b] > 1 && !band_sample[b] {
                            continue;
                        }
                        let a = self.phase_stage(0, c, b, bands_a[c][b]) as f32;
                        let q = self.phase_stage(1, c, b, bands_b[c][b]) as f32;
                        overshoot_arm[b] =
                            (f64::from(libm::sqrtf(a * a + q * q)) * self.detector_bandwidth[b]) as f32 as f64;
                    }
                }
                for b in 0..BANDS {
                    let detected = if self.analytic_pick {
                        let a = bands_a[c][b] as f32;
                        let q = bands_b[c][b] as f32;
                        (f64::from(libm::sqrtf(a * a + q * q)) * self.detector_bandwidth[b]) as f32 as f64
                    } else {
                        detected[b]
                    };
                    detector[b] = detector[b].max(detected);
                    overshoot[b] = overshoot[b].max(overshoot_arm[b]);
                }
            }
            let mut gain = [0.0; BANDS];
            for (b, mut p) in detector.into_iter().enumerate() {
                if self.band_factor[b] > 1 && !band_sample[b] {
                    continue;
                }
                if self.overshoot_compensation {
                    // The compensated components replace the band's own.
                    p = overshoot[b];
                }
                let update = self.detector_phase[b] == 0;
                let input = if update {
                    if b == 0 && self.band_zero_pick_lag {
                        p = core::mem::replace(&mut self.band_zero_previous_pick, p);
                    }
                    let held = self.window_max(b, p);
                    // Every algorithm releases the post-curve linear gain.
                    // Reduction applies immediately; recovery is a one-pole
                    // at the embedded detector rate.  Quality changes the
                    // detector producer and cadence, not this gain state.
                    Some(self.update_gain(b, held))
                } else {
                    None
                };
                gain[b] = match self.band[b].mode {
                    BandMode::Active => self.gain_src[b].step(input),
                    BandMode::Pass => 1.0,
                    BandMode::Mute => 0.0,
                };
                self.detector_phase[b] += 1;
                if self.detector_phase[b] == self.detector_factor[b] {
                    self.detector_phase[b] = 0;
                }
            }
            let mode4: [Mode4Mix; BANDS] = core::array::from_fn(|b| {
                if self.band_factor[b] > 1 && !band_sample[b] {
                    Mode4Mix::default()
                } else {
                    self.mode4_gain[b].step(gain[b])
                }
            });
            for c in 0..n {
                let mut processed = [0.0; BANDS];
                for b in 0..BANDS {
                    processed[b] = if self.analytic_pick {
                        let output = if self.band_factor[b] > 1 && !band_sample[b] {
                            0.0
                        } else if b + 1 == BANDS {
                            mode4[b].apply_real(bands_a[c][b], bands_b[c][b])
                        } else {
                            mode4[b].apply(bands_a[c][b], bands_b[c][b])
                        };
                        let scale = if self.band_factor[b] > 1 { self.band_factor[b] as f64 } else { 1.0 };
                        Self::saturate(self.band[b].saturation, output) * scale
                    } else if self.band_factor[b] > 1 {
                        if band_sample[b] {
                            Self::band_output(self.band[b].saturation, mode4[b].real_gain(), bands_a[c][b])
                                * self.band_factor[b] as f64
                        } else {
                            0.0
                        }
                    } else {
                        Self::band_output(self.band[b].saturation, mode4[b].real_gain(), bands_a[c][b])
                    };
                }
                let mut y =
                    Self::half_synthesize(&self.half_synthesis_path, &mut self.half_synthesis_state[c], processed);
                y *= self.out_gain;
                if let Some(out) = bufs[c].get_mut(i) {
                    *out = if y.is_finite() { y as f32 } else { 0.0 };
                }
                if !y.is_finite() {
                    self.half_analysis_low_a[c] = [[[0.0; 2]; MAX_FILTERS]; XOVERS];
                    self.half_analysis_high_a[c] = [[[0.0; 2]; MAX_FILTERS]; XOVERS];
                    self.half_analysis_low_b[c] = [[[0.0; 2]; MAX_FILTERS]; XOVERS];
                    self.half_analysis_high_b[c] = [[[0.0; 2]; MAX_FILTERS]; XOVERS];
                    self.half_synthesis_state[c] = [[[0.0; 2]; MAX_FILTERS]; BANDS];
                    self.audio_quadrature[c].reset();
                }
            }
            if self.env.iter().any(|v| !v.is_finite()) {
                self.env = [0.0; BANDS];
            }
            for b in 0..BANDS {
                self.band_phase[b] += 1;
                if self.band_phase[b] == self.band_factor[b] {
                    self.band_phase[b] = 0;
                }
            }
            if self.analytic_pick || self.band_factor[0] == 1 || band_sample[0] {
                self.phase_band_zero_phase += 1;
                if self.phase_band_zero_phase == self.phase_band_zero_factor {
                    self.phase_band_zero_phase = 0;
                }
            }
        }
    }

    fn process_stereo(&mut self, bufs: &mut [&mut [f32]], frames: usize) {
        const CHUNK: usize = 64;
        let mut in_raw = [[0.0f64; 2]; CHUNK];
        let mut in_a = [[0.0f64; 2]; CHUNK];
        let mut in_b = [[0.0f64; 2]; CHUNK];
        let mut bands_a = [[[0.0f64; 2]; CHUNK]; BANDS];
        let mut bands_b = [[[0.0f64; 2]; CHUNK]; BANDS];
        let mut det_raw = [[[0.0f64; 2]; CHUNK]; BANDS];
        let mut processed = [[[0.0f64; 2]; CHUNK]; BANDS];
        let mut synth_out = [[0.0f64; 2]; CHUNK];

        let mut at = 0;
        while at < frames {
            let len = CHUNK.min(frames - at);
            let in_gain = self.in_gain;
            for i in 0..len {
                let x0 = bufs[0][at + i];
                let x1 = bufs[1][at + i];
                let s0 = if x0.is_finite() { x0.clamp(-INPUT_BOUND, INPUT_BOUND) as f64 } else { 0.0 };
                let s1 = if x1.is_finite() { x1.clamp(-INPUT_BOUND, INPUT_BOUND) as f64 } else { 0.0 };
                in_raw[i] = [in_gain * s0, in_gain * s1];
            }
            if self.analytic_pick {
                let (q0, q_rest) = self.audio_quadrature.split_at_mut(1);
                QuadratureEnvelope::push_components_stereo(
                    &mut q0[0],
                    &mut q_rest[0],
                    &in_raw[..len],
                    &mut in_a[..len],
                    &mut in_b[..len],
                );
                Self::half_analyze_block_2ch_ab(
                    &self.half_stage,
                    &self.band_in,
                    &mut self.half_analysis_low_a,
                    &mut self.half_analysis_high_a,
                    &mut self.half_analysis_low_b,
                    &mut self.half_analysis_high_b,
                    &in_a[..len],
                    &in_b[..len],
                    &mut bands_a,
                    &mut bands_b,
                );
            } else {
                in_a[..len].copy_from_slice(&in_raw[..len]);
                Self::half_analyze_block_2ch(
                    &self.half_stage,
                    &self.band_in,
                    &mut self.half_analysis_low_a,
                    &mut self.half_analysis_high_a,
                    &in_a[..len],
                    &mut bands_a,
                );
                // Pair bands with band_factor <= 1 into run_two_cascades_2ch for
                // both detector_path and (when active every sample) phase_path.
                let mut full_bands = [0usize; BANDS];
                let mut n_full = 0usize;
                for (b, slot) in det_raw.iter_mut().enumerate().take(BANDS) {
                    if self.band_factor[b] <= 1 {
                        slot[..len].copy_from_slice(&in_raw[..len]);
                        full_bands[n_full] = b;
                        n_full += 1;
                    }
                }
                let (ds0, ds_rest) = self.detector_state.split_at_mut(1);
                let (ds0, ds1) = (&mut ds0[0], &mut ds_rest[0]);
                let mut fi = 0;
                while fi + 1 < n_full {
                    let b0 = full_bands[fi];
                    let b1 = full_bands[fi + 1];
                    let (d_lo, d_hi) = det_raw.split_at_mut(b1);
                    let (s0_lo, s0_hi) = ds0.split_at_mut(b1);
                    let (s1_lo, s1_hi) = ds1.split_at_mut(b1);
                    Self::run_two_cascades_2ch(
                        &self.detector_path[b0].section[..self.detector_path[b0].count],
                        &mut s0_lo[b0],
                        &mut s1_lo[b0],
                        &mut d_lo[b0][..len],
                        &self.detector_path[b1].section[..self.detector_path[b1].count],
                        &mut s0_hi[0],
                        &mut s1_hi[0],
                        &mut d_hi[0][..len],
                    );
                    fi += 2;
                }
                if fi < n_full {
                    let b = full_bands[fi];
                    Self::run_sections_block_2ch(
                        &self.detector_path[b].section[..self.detector_path[b].count],
                        &mut ds0[b],
                        &mut ds1[b],
                        &mut det_raw[b][..len],
                    );
                }
                if self.overshoot_compensation {
                    // For any full-rate band whose phase_stage runs every sample,
                    // run phase_path as a 64-frame NEON block right in place on
                    // det_raw[b] (since detector[b] is unused when overshoot is on).
                    let mut ph_bands = [0usize; BANDS];
                    let mut n_ph = 0usize;
                    for &b in &full_bands[..n_full] {
                        if b != 0 || self.phase_band_zero_factor == 1 {
                            ph_bands[n_ph] = b;
                            n_ph += 1;
                        }
                    }
                    let (ps0, ps_rest) = self.phase_state[0].split_at_mut(1);
                    let (ps0, ps1) = (&mut ps0[0], &mut ps_rest[0]);
                    let mut pi = 0;
                    while pi + 1 < n_ph {
                        let b0 = ph_bands[pi];
                        let b1 = ph_bands[pi + 1];
                        let (d_lo, d_hi) = det_raw.split_at_mut(b1);
                        let (p0_lo, p0_hi) = ps0.split_at_mut(b1);
                        let (p1_lo, p1_hi) = ps1.split_at_mut(b1);
                        Self::run_two_cascades_2ch(
                            &self.phase_path[b0].section[..self.phase_path[b0].count],
                            &mut p0_lo[b0],
                            &mut p1_lo[b0],
                            &mut d_lo[b0][..len],
                            &self.phase_path[b1].section[..self.phase_path[b1].count],
                            &mut p0_hi[0],
                            &mut p1_hi[0],
                            &mut d_hi[0][..len],
                        );
                        pi += 2;
                    }
                    if pi < n_ph {
                        let b = ph_bands[pi];
                        Self::run_sections_block_2ch(
                            &self.phase_path[b].section[..self.phase_path[b].count],
                            &mut ps0[b],
                            &mut ps1[b],
                            &mut det_raw[b][..len],
                        );
                    }
                }
            }

            if self.analytic_pick {
                // Precompute full-rate band phase compensation and analytic
                // envelope magnitudes in vectorized chunks (0 ULP exact).
                let mut env_buf = [[0.0f64; CHUNK]; BANDS];
                let mut phase_a = [[0.0f64; 2]; CHUNK];
                let mut phase_b = [[0.0f64; 2]; CHUNK];
                for b in 0..BANDS {
                    let bw = self.detector_bandwidth[b];
                    if !self.overshoot_compensation {
                        Self::analytic_env_chunk(&bands_a[b][..len], &bands_b[b][..len], bw, &mut env_buf[b][..len]);
                    } else if self.band_factor[b] <= 1 {
                        phase_a[..len].copy_from_slice(&bands_a[b][..len]);
                        phase_b[..len].copy_from_slice(&bands_b[b][..len]);
                        let (ps_a, ps_b_rest) = self.phase_state.split_at_mut(1);
                        let (pa0, pa_r) = ps_a[0].split_at_mut(1);
                        let (pb0, pb_r) = ps_b_rest[0].split_at_mut(1);
                        Self::run_sections_block_2ch_pair(
                            &self.phase_path[b].section[..self.phase_path[b].count],
                            &mut pa0[0][b],
                            &mut pa_r[0][b],
                            &mut phase_a[..len],
                            &mut pb0[0][b],
                            &mut pb_r[0][b],
                            &mut phase_b[..len],
                        );
                        Self::analytic_env_chunk(&phase_a[..len], &phase_b[..len], bw, &mut env_buf[b][..len]);
                    }
                }

                // Process each band independently across the chunk: full-rate bands
                // keep Mode4Gain's quadrature state in NEON registers across all 64
                // frames, while decimated bands step only on their sampled frames.
                for b in 0..BANDS {
                    let bf = self.band_factor[b];
                    let lag = b == 0 && self.band_zero_pick_lag;
                    let mode = self.band[b].mode;
                    let det_fac = self.detector_factor[b];
                    let sat = self.band[b].saturation;
                    if bf <= 1 {
                        let mut gains = [0.0f64; CHUNK];
                        for i in 0..len {
                            let mut p = env_buf[b][i];
                            let update = self.detector_phase[b] == 0;
                            let input = if update {
                                if lag {
                                    p = core::mem::replace(&mut self.band_zero_previous_pick, p);
                                }
                                let held = self.window_max(b, p);
                                Some(self.update_gain(b, held))
                            } else {
                                None
                            };
                            gains[i] = match mode {
                                BandMode::Active => self.gain_src[b].step(input),
                                BandMode::Pass => 1.0,
                                BandMode::Mute => 0.0,
                            };
                            let np = self.detector_phase[b] + 1;
                            self.detector_phase[b] = if np == det_fac { 0 } else { np };
                        }
                        if b + 1 == BANDS {
                            for i in 0..len {
                                let g = self.mode4_gain[b].step_real(gains[i]) as f32;
                                let o0 = (((bands_a[b][i][0] as f32 + bands_b[b][i][0] as f32) * g)
                                    * core::f32::consts::FRAC_1_SQRT_2) as f64;
                                let o1 = (((bands_a[b][i][1] as f32 + bands_b[b][i][1] as f32) * g)
                                    * core::f32::consts::FRAC_1_SQRT_2) as f64;
                                processed[b][i] = [Self::saturate(sat, o0), Self::saturate(sat, o1)];
                            }
                        } else {
                            self.mode4_gain[b].apply_chunk_stereo(
                                &gains[..len],
                                &bands_a[b][..len],
                                &bands_b[b][..len],
                                sat,
                                &mut processed[b][..len],
                            );
                        }
                    } else {
                        let scale = bf as f64;
                        let z = Self::saturate(sat, 0.0) * scale;
                        let bw = self.detector_bandwidth[b];
                        let mut bp = self.band_phase[b];
                        for i in 0..len {
                            if bp != 0 {
                                processed[b][i] = [z, z];
                            } else {
                                let mut p = if self.overshoot_compensation {
                                    let pa0 = self.phase_stage(0, 0, b, bands_a[b][i][0]) as f32;
                                    let pq0 = self.phase_stage(1, 0, b, bands_b[b][i][0]) as f32;
                                    let o0 = (f64::from(libm::sqrtf(pa0 * pa0 + pq0 * pq0)) * bw) as f32 as f64;
                                    let pa1 = self.phase_stage(0, 1, b, bands_a[b][i][1]) as f32;
                                    let pq1 = self.phase_stage(1, 1, b, bands_b[b][i][1]) as f32;
                                    let o1 = (f64::from(libm::sqrtf(pa1 * pa1 + pq1 * pq1)) * bw) as f32 as f64;
                                    o0.max(o1)
                                } else {
                                    env_buf[b][i]
                                };
                                let update = self.detector_phase[b] == 0;
                                let input = if update {
                                    if lag {
                                        p = core::mem::replace(&mut self.band_zero_previous_pick, p);
                                    }
                                    let held = self.window_max(b, p);
                                    Some(self.update_gain(b, held))
                                } else {
                                    None
                                };
                                let gain_b = match mode {
                                    BandMode::Active => self.gain_src[b].step(input),
                                    BandMode::Pass => 1.0,
                                    BandMode::Mute => 0.0,
                                };
                                let np = self.detector_phase[b] + 1;
                                self.detector_phase[b] = if np == det_fac { 0 } else { np };
                                if b + 1 == BANDS {
                                    let g = self.mode4_gain[b].step_real(gain_b) as f32;
                                    let o0 = (((bands_a[b][i][0] as f32 + bands_b[b][i][0] as f32) * g)
                                        * core::f32::consts::FRAC_1_SQRT_2)
                                        as f64;
                                    let o1 = (((bands_a[b][i][1] as f32 + bands_b[b][i][1] as f32) * g)
                                        * core::f32::consts::FRAC_1_SQRT_2)
                                        as f64;
                                    processed[b][i] =
                                        [Self::saturate(sat, o0) * scale, Self::saturate(sat, o1) * scale];
                                } else {
                                    let m4 = self.mode4_gain[b].step(gain_b);
                                    let o0 = m4.apply(bands_a[b][i][0], bands_b[b][i][0]);
                                    let o1 = m4.apply(bands_a[b][i][1], bands_b[b][i][1]);
                                    processed[b][i] =
                                        [Self::saturate(sat, o0) * scale, Self::saturate(sat, o1) * scale];
                                }
                            }
                            bp += 1;
                            if bp == bf {
                                bp = 0;
                            }
                        }
                        self.band_phase[b] = bp;
                    }
                }
                if self.env.iter().any(|v| !v.is_finite()) {
                    self.env = [0.0; BANDS];
                }
                self.phase_band_zero_phase = (self.phase_band_zero_phase + len) % self.phase_band_zero_factor;
            } else {
                let overshoot_on = self.overshoot_compensation;
                let phase_b0_full = self.phase_band_zero_factor == 1;
                for i in 0..len {
                    let phase_band_zero_sample = self.phase_band_zero_phase == 0;
                    let mut band0_sampled = false;
                    for b in 0..BANDS {
                        let bf = self.band_factor[b];
                        let sampled = self.band_phase[b] == 0;
                        if b == 0 {
                            band0_sampled = sampled;
                        }
                        if bf > 1 && !sampled {
                            processed[b][i] = [0.0, 0.0];
                            continue;
                        }
                        let mut p = if bf > 1 {
                            let bw = self.detector_bandwidth[b];
                            if overshoot_on {
                                if b != 0 || phase_band_zero_sample {
                                    let [p0, p1] = self.phase_stage_2ch(0, b, bands_a[b][i]);
                                    let o0 = (p0.abs() * bw) as f32 as f64;
                                    let o1 = (p1.abs() * bw) as f32 as f64;
                                    o0.max(o1)
                                } else {
                                    0.0
                                }
                            } else {
                                let d0 = (bands_a[b][i][0].abs() * bw) as f32 as f64;
                                let d1 = (bands_a[b][i][1].abs() * bw) as f32 as f64;
                                d0.max(d1)
                            }
                        } else {
                            let scale = self.band_in[b] * self.detector_bandwidth[b];
                            let v = det_raw[b][i];
                            if overshoot_on {
                                if b != 0 || phase_b0_full {
                                    // `phase_path` was already run as a block on `det_raw[b]`.
                                    let o0 = (v[0].abs() * scale) as f32 as f64;
                                    let o1 = (v[1].abs() * scale) as f32 as f64;
                                    o0.max(o1)
                                } else if phase_band_zero_sample {
                                    let [p0, p1] = self.phase_stage_2ch(0, b, v);
                                    let o0 = (p0.abs() * scale) as f32 as f64;
                                    let o1 = (p1.abs() * scale) as f32 as f64;
                                    o0.max(o1)
                                } else {
                                    0.0
                                }
                            } else {
                                let d0 = (v[0].abs() * scale) as f32 as f64;
                                let d1 = (v[1].abs() * scale) as f32 as f64;
                                d0.max(d1)
                            }
                        };

                        let update = self.detector_phase[b] == 0;
                        let input = if update {
                            if b == 0 && self.band_zero_pick_lag {
                                p = core::mem::replace(&mut self.band_zero_previous_pick, p);
                            }
                            let held = self.window_max(b, p);
                            Some(self.update_gain(b, held))
                        } else {
                            None
                        };
                        let gain_b = match self.band[b].mode {
                            BandMode::Active => self.gain_src[b].step(input),
                            BandMode::Pass => 1.0,
                            BandMode::Mute => 0.0,
                        };
                        self.detector_phase[b] += 1;
                        if self.detector_phase[b] == self.detector_factor[b] {
                            self.detector_phase[b] = 0;
                        }

                        let g = self.mode4_gain[b].step_real(gain_b);
                        let sat = self.band[b].saturation;
                        if bf > 1 {
                            let s = bf as f64;
                            processed[b][i] = [
                                Self::band_output(sat, g, bands_a[b][i][0]) * s,
                                Self::band_output(sat, g, bands_a[b][i][1]) * s,
                            ];
                        } else {
                            processed[b][i] = [
                                Self::band_output(sat, g, bands_a[b][i][0]),
                                Self::band_output(sat, g, bands_a[b][i][1]),
                            ];
                        }
                    }

                    if self.env.iter().any(|v| !v.is_finite()) {
                        self.env = [0.0; BANDS];
                    }
                    for b in 0..BANDS {
                        self.band_phase[b] += 1;
                        if self.band_phase[b] == self.band_factor[b] {
                            self.band_phase[b] = 0;
                        }
                    }
                    if self.band_factor[0] == 1 || band0_sampled {
                        self.phase_band_zero_phase += 1;
                        if self.phase_band_zero_phase == self.phase_band_zero_factor {
                            self.phase_band_zero_phase = 0;
                        }
                    }
                }
            }

            Self::half_synthesize_block_2ch(
                &self.half_synthesis_path,
                &mut self.half_synthesis_state,
                &mut processed,
                &mut synth_out[..len],
            );

            let out_gain = self.out_gain;
            let mut non_finite = [false; 2];
            for i in 0..len {
                let y0 = synth_out[i][0] * out_gain;
                let y1 = synth_out[i][1] * out_gain;
                if y0.is_finite() {
                    bufs[0][at + i] = y0 as f32;
                } else {
                    bufs[0][at + i] = 0.0;
                    non_finite[0] = true;
                }
                if y1.is_finite() {
                    bufs[1][at + i] = y1 as f32;
                } else {
                    bufs[1][at + i] = 0.0;
                    non_finite[1] = true;
                }
            }
            for (c, &nf) in non_finite.iter().enumerate() {
                if nf {
                    self.half_analysis_low_a[c] = [[[0.0; 2]; MAX_FILTERS]; XOVERS];
                    self.half_analysis_high_a[c] = [[[0.0; 2]; MAX_FILTERS]; XOVERS];
                    self.half_analysis_low_b[c] = [[[0.0; 2]; MAX_FILTERS]; XOVERS];
                    self.half_analysis_high_b[c] = [[[0.0; 2]; MAX_FILTERS]; XOVERS];
                    self.half_synthesis_state[c] = [[[0.0; 2]; MAX_FILTERS]; BANDS];
                    self.audio_quadrature[c].reset();
                }
            }
            at += len;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn params() -> Params {
        Params {
            crossover_hz: [200.0, 1500.0, 8000.0],
            crossover_order: [4.0; 3],
            input_gain_db: -12.0,
            output_gain_db: 14.0,
            release_s: 0.05,
            release_on: true,
            band: [Band {
                down_threshold_db: -30.0,
                down_ratio: 4.0,
                down_range_db: -20.0,
                up_threshold_db: -50.0,
                up_ratio: 1.0,
                exp_threshold_db: -90.0,
                exp_ratio: 1.0,
                ..Band::default()
            }; BANDS],
            ..Params::default()
        }
    }

    fn tone(f: f64, a: f64, n: usize) -> std::vec::Vec<f32> {
        (0..n).map(|i| (a * libm::sin(2.0 * core::f64::consts::PI * f * i as f64 / 48_000.0)) as f32).collect()
    }

    fn level(x: &[f32], f: f64) -> f64 {
        let start = x.len() / 2;
        let (mut re, mut im) = (0.0, 0.0);
        for (i, v) in x[start..].iter().enumerate() {
            let w = 2.0 * core::f64::consts::PI * f * (i + start) as f64 / 48_000.0;
            re += *v as f64 * libm::cos(w);
            im += *v as f64 * libm::sin(w);
        }
        20.0 * libm::log10(2.0 * libm::sqrt(re * re + im * im) / (x.len() - start) as f64)
    }

    #[test]
    fn words_round_trip_and_validate() {
        let mut p = params();
        p.automation_min = -100.0;
        p.automation_max = 0.0;
        p.band[2].saturation = Some(1);
        let mut w = [0.0; Params::WORDS];
        p.to_words(&mut w);
        assert_eq!(Params::from_words(&w), Some(p));
        let legacy = [&w[..17], &w[18..]].concat();
        let mut expected = p;
        expected.selected_rate_band_zero = true;
        assert_eq!(legacy.len(), Params::LEGACY_WORDS);
        assert_eq!(Params::from_words(&legacy), Some(expected));
        w[3] = 21.0;
        assert!(Params::from_words(&w).is_none());
    }

    #[test]
    fn threshold_automation_interpolates_and_clamps() {
        let mut p = params();
        p.automation_input = -15.0;
        p.automation_min = -30.0;
        p.automation_max = 0.0;
        p.threshold_automation[0].count = 3;
        p.threshold_automation[0].points[..3].copy_from_slice(&[
            AutomationPoint { input: -30.0, value: -10.0 },
            AutomationPoint { input: -10.0, value: -20.0 },
            AutomationPoint { input: 0.0, value: -24.0 },
        ]);
        let mut run = Run::new(&p, 48_000.0, 1);
        assert_eq!(run.band[0].down_threshold_db, -17.5);
        run.set_automation_input(-100.0);
        assert_eq!(run.band[0].down_threshold_db, -10.0);
        run.set_automation_input(10.0);
        assert_eq!(run.band[0].down_threshold_db, -24.0);
        assert_eq!(run.band[1].down_threshold_db, p.band[1].down_threshold_db);
    }

    #[test]
    fn fourth_order_bank_reconstructs_and_compresses() {
        let mut quiet = tone(997.0, 1e-4, 48_000);
        let input = level(&quiet, 997.0);
        let mut r = Run::new(&params(), 48_000.0, 1);
        r.process(&mut [&mut quiet], 48_000);
        assert!((level(&quiet, 997.0) - input - 2.0).abs() < 0.08);

        let mut loud = tone(80.0, 1.0, 48_000);
        let mut r = Run::new(&params(), 48_000.0, 1);
        r.process(&mut [&mut loud], 48_000);
        assert!(level(&loud, 80.0) < 1.0);
    }

    #[test]
    fn order_controls_round_up_to_even_linkwitz_riley_orders() {
        for (control, order) in [(2.0, 2), (3.0, 4), (4.0, 4), (4.5, 4), (5.0, 6), (6.0, 6), (7.0, 8), (20.0, 20)] {
            assert_eq!(effective_order(control), order, "control {control}");
        }
    }

    /// Response of one band path at `f`, as a magnitude.
    fn band_magnitude(path: &Path, f: f64) -> f64 {
        sections_magnitude(&path.section[..path.count], f)
    }

    fn detector_band_magnitude(path: &DetectorPath, f: f64) -> f64 {
        sections_magnitude(&path.section[..path.count], f)
    }

    fn sections_magnitude(sections: &[Section], f: f64) -> f64 {
        let w = 2.0 * core::f64::consts::PI * f / 48_000.0;
        let (c1, s1, c2, s2) = (libm::cos(w), libm::sin(w), libm::cos(2.0 * w), libm::sin(2.0 * w));
        let mut m = 1.0;
        for s in sections {
            let (nr, ni) = (s.b0 + s.b1 * c1 + s.b2 * c2, -s.b1 * s1 - s.b2 * s2);
            let (dr, di) = (1.0 + s.a1 * c1 + s.a2 * c2, -s.a1 * s1 - s.a2 * s2);
            m *= libm::sqrt((nr * nr + ni * ni) / (dr * dr + di * di));
        }
        m
    }

    /// Band levels of the unit measured offline on synthetic controls
    /// (crossovers 300, 1500, 6000 Hz): the middle-first tree, not a
    /// sequential one (that differs by 1.6 dB at band 0, 1 kHz, order 4).
    #[test]
    fn band_tree_matches_the_units_measured_levels() {
        let cases: [(f64, usize, f64, f64); 8] = [
            (4.0, 0, 1000.0, -43.5),
            (4.0, 1, 100.0, -38.2),
            (4.0, 2, 1000.0, -15.7),
            (4.0, 3, 3000.0, -26.4),
            (6.0, 0, 600.0, -36.3),
            (6.0, 2, 3000.0, -0.2),
            (2.0, 1, 1000.0, -3.9),
            (2.0, 3, 1500.0, -31.5),
        ];
        for (order, band, f, db) in cases {
            let mut p = params();
            p.crossover_hz = [300.0, 1500.0, 6000.0];
            p.crossover_order = [order; 3];
            p.algorithm = 3;
            let v = paths(&p, 48_000.0);
            let got = 20.0 * libm::log10(band_magnitude(&v[band], f));
            assert!((got - db).abs() < 0.1, "order {order} band {band} at {f} Hz: {got} dB, unit {db} dB");
        }
    }

    #[test]
    fn bands_sum_to_an_allpass_and_cross_at_minus_6_db() {
        for order in [2.0, 3.0, 4.0, 6.0, 8.0] {
            let mut p = params();
            p.crossover_order = [order; 3];
            p.input_gain_db = 0.0;
            p.output_gain_db = 0.0;
            p.algorithm = 1;
            p.render_quality = 1;
            p.release_on = false;
            for b in p.band.iter_mut() {
                b.mode = BandMode::Pass;
                b.saturation = None;
            }
            let v = paths(&p, 48_000.0);
            for (i, fc) in p.crossover_hz.iter().enumerate() {
                // the two bands meeting at crossover i are each -6 dB there
                let (lo, hi) = (band_magnitude(&v[i], *fc), band_magnitude(&v[i + 1], *fc));
                assert!((20.0 * libm::log10(lo) + 6.02).abs() < 0.3, "order {order} xo {i} low {lo}");
                assert!((20.0 * libm::log10(hi) + 6.02).abs() < 0.3, "order {order} xo {i} high {hi}");
            }
            for f in [40.0, 300.0, 1000.0, 3000.0, 12_000.0] {
                let mut x = tone(f, 0.25, 24_000);
                let mut run = Run::new(&p, 48_000.0, 1);
                run.process(&mut [&mut x], 24_000);
                // Quality 1 runs the audio through the quadrature pair, whose
                // arms are 90 +- 0.7 degrees apart above 30 Hz: the sum is
                // unity within 0.06 dB.
                assert!((level(&x, f) - 20.0 * libm::log10(0.25)).abs() < 0.07, "order {order} at {f} Hz");
            }
        }
    }

    #[test]
    fn algorithms_one_and_two_share_the_fixed_recombination_path() {
        let mut expected = None;
        for algorithm in 1..=2 {
            let mut p = params();
            p.algorithm = algorithm;
            p.render_quality = 1;
            p.input_gain_db = 0.0;
            p.output_gain_db = 0.0;
            for band in &mut p.band {
                band.mode = BandMode::Pass;
                band.saturation = None;
            }
            let mut impulse = std::vec![0.0; 4096];
            impulse[0] = 1.0;
            Run::new(&p, 48_000.0, 1).process(&mut [&mut impulse], 4096);
            if let Some(expected) = &expected {
                assert_eq!(&impulse, expected);
            } else {
                expected = Some(impulse);
            }
        }
    }

    #[test]
    fn detector_is_the_butterworth_half_of_each_audio_band() {
        // Odd Linkwitz-Riley halves (controls 2, 5, 6, 9, 10) included, and
        // the mixed orders of saved tunings.
        let orders: [[f64; XOVERS]; 11] = [
            [4.0; 3],
            [2.0; 3],
            [3.0; 3],
            [5.0; 3],
            [6.0; 3],
            [8.0; 3],
            [9.0; 3],
            [10.0; 3],
            [20.0; 3],
            [9.0, 5.0, 6.0],
            [8.5, 9.0, 8.0],
        ];
        for order in orders {
            let mut p = params();
            p.algorithm = 3;
            p.crossover_order = order;
            let audio = paths(&p, 48_000.0);
            let detector = detector_paths(&p, 48_000.0);
            for b in 0..BANDS {
                for f in [40.0, 200.0, 1000.0, 1500.0, 5000.0, 8000.0, 16_000.0] {
                    let a = band_magnitude(&audio[b], f);
                    let d = detector_band_magnitude(&detector[b], f);
                    assert!((a - d * d).abs() < 1e-10, "orders {order:?} band {b} at {f} Hz: audio {a}, detector {d}");
                }
            }
        }
    }

    #[test]
    fn bandwidth_compensation_applies_the_normalized_band_width() {
        let mut p = params();
        p.crossover_hz = [400.0, 1600.0, 8000.0];
        p.bandwidth_compensation = true;
        let run = Run::new(&p, 48_000.0, 1);
        let expected = [100.0 / 400.0, 900.0 / 1200.0, 9000.0 / 6400.0, 10_000.0 / 12_000.0];
        for (got, expected) in run.detector_bandwidth.into_iter().zip(expected) {
            assert!((got - expected).abs() < 1e-12, "got {got}, expected {expected}");
        }

        p.bandwidth_compensation = false;
        assert_eq!(Run::new(&p, 48_000.0, 1).detector_bandwidth, [1.0; BANDS]);
    }

    #[test]
    fn detector_cadences_scale_windows_and_pick_phase_zero() {
        // Keep only the small observable state on the debug test stack.
        let cadence = |p: &Params, fs: f64| {
            let run = alloc::boxed::Box::new(Run::new(p, fs, 1));
            (run.detector_factor, run.detector_window, run.release, run.band_factor, run.analytic_pick)
        };
        let p0 = params();
        let (factor, window, release, band_factor, _) = cadence(&p0, 48_000.0);
        assert_eq!(factor, [8; BANDS]);
        assert_eq!(band_factor, [11, 1, 1, 1]);
        assert_eq!(window, [1, 13, 13, 13]);
        for b in 0..BANDS {
            let rate = 48_000.0 / band_factor[b] as f64;
            let embedded_fs = rate / factor[b] as f64;
            assert!((release[b] - libm::exp(-1.0 / (p0.release_s * embedded_fs))).abs() < 1e-12);
        }
        let (_, window, _, band_factor, _) = cadence(&p0, 96_000.0);
        assert_eq!(band_factor, [23, 3, 1, 1]);
        assert_eq!(window, [1, 9, 25, 25]);

        let mut p = params();
        p.algorithm = 3;
        let (factor, window, _, _, _) = cadence(&p, 48_000.0);
        assert_eq!(factor, [1, 2, 4, 4]);
        assert_eq!(window, [481, 193, 25, 13]);
        p.algorithm = 0;
        p.render_quality = 2;
        assert_eq!(cadence(&p, 48_000.0).0, [1, 2, 4, 4]);

        // Threshold automation switches the picking cadence to eight frames.
        let mut automated = p;
        automated.threshold_automation[0].count = 2;
        automated.threshold_automation[0].points[0] = AutomationPoint { input: -100.0, value: -20.0 };
        automated.threshold_automation[0].points[1] = AutomationPoint { input: 0.0, value: -30.0 };
        let (factor, window, _, _, analytic_pick) = cadence(&automated, 48_000.0);
        assert_eq!(factor, [8; BANDS]);
        // It shares the two-millisecond window; algorithm 0 also reduces
        // band 0 here (M = 11 at 48 kHz), so that window counts band-rate
        // updates.
        assert_eq!(window, [1, 13, 13, 13]);
        assert!(!analytic_pick);
        // macOS 27, algorithm 3: automation keeps the per-band cadence.
        let mut automated27 = automated;
        automated27.algorithm = 3;
        automated27.render_quality = 1;
        automated27.selected_rate_band_zero = false;
        let (factor, window, _, band_factor, _) = cadence(&automated27, 48_000.0);
        assert_eq!((factor, window, band_factor), ([1, 2, 4, 4], [481, 193, 25, 13], [1; BANDS]));
        assert!(!alloc::boxed::Box::new(Run::new(&automated27, 48_000.0, 1)).band_zero_pick_lag);
        // The 25G83 law keeps the eight-frame pick and its 2 ms window.
        automated27.selected_rate_band_zero = true;
        assert_eq!(cadence(&automated27, 48_000.0).0, [8; BANDS]);
        assert!(alloc::boxed::Box::new(Run::new(&automated, 48_000.0, 1)).band_zero_pick_lag);
        assert!(!alloc::boxed::Box::new(Run::new(&p, 48_000.0, 1)).band_zero_pick_lag);

        let mut max = SlidingMax::EMPTY;
        assert_eq!(max.push(9.0, 3), 9.0);
        assert_eq!(max.push(7.0, 3), 9.0);
        assert_eq!(max.push(8.0, 3), 9.0);
        // The 9 has left, but the lower 8 is still in the trailing window.
        assert_eq!(max.push(1.0, 3), 8.0);
        assert_eq!(max.push(2.0, 3), 8.0);
        assert_eq!(max.push(3.0, 3), 3.0);
    }

    #[test]
    fn algorithm_zero_band_rate_matches_the_stopband_budget() {
        let mut p = params();
        p.algorithm = 0;
        p.render_quality = 0;
        p.crossover_hz[1..].copy_from_slice(&[6000.0, 16_000.0]);
        for (x0, expected) in
            [(100.0, 23), (150.0, 15), (200.0, 11), (250.0, 9), (300.0, 7), (400.0, 5), (500.0, 4), (600.0, 3)]
        {
            p.crossover_hz[0] = x0;
            assert_eq!(band_zero_factor(&p, 48_000.0), expected, "q0 x0={x0}");
        }
        p.render_quality = 1;
        for (x0, expected) in [(100.0, 13), (150.0, 8), (200.0, 6), (250.0, 5), (300.0, 4), (1000.0, 1)] {
            p.crossover_hz[0] = x0;
            assert_eq!(band_zero_factor(&p, 48_000.0), expected, "q1 x0={x0}");
        }
        p.crossover_hz[0] = 200.0;
        assert_eq!(band_zero_factor(&p, 96_000.0), 13);
        p.render_quality = 2;
        assert_eq!(band_zero_factor(&p, 48_000.0), 11);
        p.algorithm = 2;
        assert_eq!(band_zero_factor(&p, 48_000.0), 1);
    }

    #[test]
    fn algorithm_zero_reduces_higher_bounded_bands_by_the_same_budget() {
        let mut p = params();
        p.algorithm = 0;
        p.render_quality = 1;
        p.crossover_hz = [260.0, 1050.0, 5850.0];
        p.crossover_order = [4.0, 6.0, 4.0];
        assert_eq!(band_rate_factors(&p, 48_000.0), [5, 3, 1, 1]);

        p.band[1].mode = BandMode::Pass;
        assert_eq!(band_rate_factors(&p, 48_000.0), [5, 1, 1, 1]);

        p.band[1].mode = BandMode::Active;
        p.render_quality = 0;
        p.crossover_hz = [260.0, 1050.0, 2000.0];
        p.crossover_order = [4.0, 6.0, 6.0];
        assert_eq!(band_rate_factors(&p, 48_000.0), [9, 4, 2, 1]);

        p.algorithm = 1;
        assert_eq!(band_rate_factors(&p, 48_000.0), [1, 1, 1, 1]);
    }

    #[test]
    fn band_zero_gain_lead_only_on_automated_per_band_cadence() {
        let mut p = params();
        p.algorithm = 3;
        p.render_quality = 1;
        p.selected_rate_band_zero = false;
        p.crossover_hz = [150.0, 975.0, 9000.0];
        // No threshold automation: full window.
        assert_eq!(band_zero_gain_lead(&p, 48_000.0), 0);
        p.threshold_automation[0].count = 2;
        p.threshold_automation[0].points[..2].copy_from_slice(&[
            AutomationPoint { input: -64.0, value: -30.0 },
            AutomationPoint { input: 0.0, value: -20.0 },
        ]);
        // The automated pick's budget: factors 3/8/15/23 at orders 6/8/10/12.
        for (order, lead) in [(6.0, 2), (8.0, 7), (9.0, 14), (10.0, 14), (12.0, 22)] {
            p.crossover_order[0] = order;
            assert_eq!(band_zero_gain_lead(&p, 48_000.0), lead, "order {order}");
        }
        // A shallow edge needs no reduced rate, so no lead.
        p.crossover_order[0] = 4.0;
        p.crossover_hz[0] = 400.0;
        assert_eq!(band_zero_gain_lead(&p, 48_000.0), 0);
        p.crossover_order[0] = 10.0;
        p.crossover_hz[0] = 150.0;
        // The eight-frame automated pick (25G83 units) and algorithms 0-2 keep the full window.
        p.selected_rate_band_zero = true;
        assert_eq!(band_zero_gain_lead(&p, 48_000.0), 0);
        p.selected_rate_band_zero = false;
        p.algorithm = 2;
        assert_eq!(band_zero_gain_lead(&p, 48_000.0), 0);
        // A zero lead is the ordinary interpolator.
        let a = GainSrc::new(1, 48_000.0);
        let b = GainSrc::shortened(1, 48_000.0, 0);
        assert_eq!(a.len, b.len);
        assert_eq!(a.taps[..a.len], b.taps[..b.len]);
        assert_eq!(GainSrc::shortened(1, 48_000.0, 14).len, 34);
    }

    #[test]
    fn algorithm_zero_band_rate_budgets_the_truncated_order_control() {
        // Odd and fractional controls keep their own slope in the budget
        // (half of the truncated control), although the bank runs the next
        // even Linkwitz-Riley order.
        let mut p = params();
        p.algorithm = 0;
        p.render_quality = 1;
        p.crossover_hz = [250.0, 6000.0, 16_000.0];
        for (order, expected) in
            [(2.0, 1), (2.5, 1), (3.0, 2), (3.5, 2), (4.0, 5), (4.5, 5), (5.0, 9), (7.0, 18), (9.0, 26)]
        {
            p.crossover_order[0] = order;
            assert_eq!(band_zero_factor(&p, 48_000.0), expected, "order {order}");
        }
        assert_eq!(effective_order(3.0), effective_order(4.0));
    }

    #[test]
    fn algorithm_zero_odd_edge_catches_the_onset_sooner() {
        // A loud low tone after silence through an order-3 lowest edge (an
        // order-4 bank with a faster band-zero rate): the steady level is
        // that of order 4, while the faster rate catches the onset sooner
        // and so passes clearly less level in the first 20 ms.
        let fs = 48_000.0;
        let mut p = params();
        p.algorithm = 0;
        p.render_quality = 1;
        p.crossover_hz = [250.0, 1350.0, 6800.0];
        p.input_gain_db = 0.0;
        p.output_gain_db = 0.0;
        let render = |order: f64| {
            let mut q = p;
            q.crossover_order = [order, order, 4.0];
            let mut run = Run::new(&q, fs, 1);
            let mut x = std::vec![0.0f32; 4800];
            x.extend(tone(125.0, 0.5, 24_000));
            run.process(&mut [&mut x[..]], 28_800);
            x
        };
        let rms = |x: &[f32]| libm::sqrt(x.iter().map(|v| f64::from(*v) * f64::from(*v)).sum::<f64>() / x.len() as f64);
        let (odd, even) = (render(3.0), render(4.0));
        let onset = 20.0 * libm::log10(rms(&odd[4800..5760]) / rms(&even[4800..5760]));
        let steady = 20.0 * libm::log10(rms(&odd[19_200..]) / rms(&even[19_200..]));
        assert!(steady.abs() < 0.05, "steady {steady}");
        assert!(onset < -0.5, "onset {onset}");
    }

    #[test]
    fn threshold_automation_uses_quality_specific_band_zero_budgets() {
        let mut p = params();
        p.algorithm = 3;
        p.render_quality = 1;
        p.crossover_hz.copy_from_slice(&[150.0, 1000.0, 9000.0]);
        assert_eq!(band_zero_factor(&p, 48_000.0), 1);

        p.threshold_automation[0].count = 2;
        p.threshold_automation[0].points[0] = AutomationPoint { input: -100.0, value: -20.0 };
        p.threshold_automation[0].points[1] = AutomationPoint { input: 0.0, value: -30.0 };
        for (order, expected) in [(4.0, 1), (7.0, 8), (8.0, 8), (9.0, 15), (10.0, 15), (12.0, 23)] {
            p.crossover_order[0] = order;
            assert_eq!(band_zero_factor(&p, 48_000.0), expected, "order {order}");
            assert_eq!(Run::new(&p, 48_000.0, 1).band_zero_pick_lag, expected == 1, "order {order}");
        }

        // macOS 27 keeps the per-band cadence: no band-zero reduction and
        // no eight-frame pick lag.
        p.selected_rate_band_zero = false;
        assert_eq!(band_zero_factor(&p, 48_000.0), 1);
        assert!(!Run::new(&p, 48_000.0, 1).band_zero_pick_lag);
        p.selected_rate_band_zero = true;

        p.render_quality = 2;
        p.crossover_hz.copy_from_slice(&[250.0, 1500.0, 8000.0]);
        for (order, expected) in [(9.0, 21), (12.0, 27)] {
            p.crossover_order[0] = order;
            assert_eq!(band_zero_factor(&p, 48_000.0), expected, "quality 2 order {order}");
            assert!(!Run::new(&p, 48_000.0, 1).band_zero_pick_lag);
        }
    }

    #[test]
    fn quality_two_releases_the_linear_gain() {
        let mut p = params();
        p.algorithm = 3;
        p.render_quality = 2;
        p.release_on = true;
        let mut run = Run::new(&p, 48_000.0, 1);
        run.gain_state[0] = 0.25;

        let recovering = run.update_gain(0, 1e-5);
        let target = run.gain(0);
        let expected = target + (0.25 - target) * run.release[0];
        assert!((recovering - expected).abs() < 1e-12);

        let reducing = run.update_gain(0, 1.0);
        assert_eq!(reducing, run.gain(0));
        assert!(reducing < recovering);
    }

    #[test]
    fn quadrature_envelope_is_phase_invariant_and_sums_tones() {
        let single = |frequency: f64, phase: f64| {
            let mut envelope = QuadratureEnvelope::default();
            let mut maximum = 0.0f64;
            for i in 0..48_000 {
                let angle = 2.0 * core::f64::consts::PI * frequency * i as f64 / 48_000.0 + phase;
                let value = envelope.push(0.5 * libm::sin(angle));
                if i >= 47_520 {
                    maximum = maximum.max(value);
                }
            }
            maximum
        };
        for frequency in [50.0, 400.0, 2500.0, 15_000.0] {
            let a = single(frequency, 0.0);
            let b = single(frequency, 1.3);
            assert!((a - b).abs() < 2e-3, "{frequency} Hz phase spread: {a} vs {b}");
            assert!((a - 0.5).abs() < 0.04, "{frequency} Hz magnitude: {a}");
        }

        for phase in [0.0, core::f64::consts::FRAC_PI_2] {
            let mut envelope = QuadratureEnvelope::default();
            let mut maximum = 0.0f64;
            for i in 0..48_000 {
                let t = i as f64 / 48_000.0;
                let input = 0.2 * libm::sin(2.0 * core::f64::consts::PI * 50.0 * t)
                    + 0.2 * libm::sin(2.0 * core::f64::consts::PI * 150.0 * t + phase);
                let value = envelope.push(input);
                if i >= 47_520 {
                    maximum = maximum.max(value);
                }
            }
            assert!((maximum - 0.4).abs() < 0.03, "two-tone phase {phase}: {maximum}");
        }
    }

    #[test]
    fn gain_src_starts_from_unity_and_has_unity_dc() {
        for factor in [1, 2, 4] {
            let mut src = GainSrc::new(factor, 48_000.0);
            let first = src.step(Some(1.0));
            assert!((first - 1.0).abs() < 2e-6, "factor {factor}: {first}");
            let mut output = first;
            for i in 1..512 {
                output = src.step((i % factor == 0).then_some(1.0));
            }
            assert!((output - 1.0).abs() < 2e-6, "factor {factor}: {output}");
            src.reset();
            let restarted = src.step(Some(1.0));
            assert!((restarted - 1.0).abs() < 2e-6, "factor {factor}: {restarted}");
        }
    }

    #[test]
    fn polyphase_gain_src_matches_zero_stuffed_convolution_bits() {
        // Independent direct FIR oracle: include every inserted zero, wrap
        // the history with modular indexing, and preserve sequential sums.
        let primed_history = |len: usize, factor: usize| {
            let mut h = vec![0.0f32; len];
            let mut back = factor;
            while back <= len {
                h[(len - back) % len] = 1.0;
                back += factor;
            }
            h
        };
        for fs in [8_000.0, 44_100.0, 48_000.0, 96_000.0, 192_000.0] {
            for factor in [1, 2, 4, 8] {
                let mut src = GainSrc::new(factor, fs);
                // Both start from the primed unity history.
                let mut history = primed_history(src.len, factor);
                let mut cursor = 0;
                let mut random = 0x1234_5678u32;
                for frame in 0..4096 {
                    if frame == 2048 {
                        src.reset();
                        history = primed_history(src.len, factor);
                        cursor = 0;
                    }
                    random = random.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                    let value = match frame % 11 {
                        0 => -0.0f32,
                        1 => f32::from_bits(1),
                        2 => -f32::from_bits(1),
                        _ => (random as i32) as f32 / i32::MAX as f32,
                    };
                    let input = (frame % factor == 0).then_some(value as f64);
                    history[cursor] = input.unwrap_or(0.0) as f32;
                    let mut expected = 0.0f32;
                    for k in 0..src.len {
                        expected += src.taps[k] * history[(cursor + src.len - k) % src.len];
                    }
                    assert_eq!(
                        src.step(input).to_bits(),
                        (expected as f64).to_bits(),
                        "fs {fs}, factor {factor}, frame {frame}"
                    );
                    cursor = (cursor + 1) % src.len;
                }
            }
        }
    }

    #[test]
    fn detector_and_gain_src_are_slice_invariant() {
        let p = params();
        let mut whole = tone(2500.0, 0.8, 4096);
        let mut split = whole.clone();
        let mut run = Run::new(&p, 48_000.0, 1);
        run.process(&mut [&mut whole], 4096);
        let mut run = Run::new(&p, 48_000.0, 1);
        let (a, rest) = split.split_at_mut(333);
        run.process(&mut [a], 333);
        let (b, rest) = rest.split_at_mut(1789);
        run.process(&mut [b], 1789);
        let rest_len = rest.len();
        run.process(&mut [rest], rest_len);
        assert_eq!(whole, split);
    }

    #[test]
    fn phase_stage_lifts_each_band_towards_its_own_edges() {
        let mut p = params();
        p.overshoot_compensation = true;
        let run = Run::new(&p, 48_000.0, 1);
        assert_eq!(run.phase_path.map(|path| path.count), [1, 2, 2, 1]);
        let lift = |b: usize, f: f64| {
            let path = run.phase_path[b];
            sections_magnitude(&path.section[..path.count], f)
        };
        // Bands above band 0 run at the host rate; each reads louder just
        // inside its edges than at its centre, and the stage never cuts.
        for b in 1..BANDS {
            for f in [550.0, 1400.0, 3500.0, 7000.0, 12_000.0] {
                assert!(lift(b, f) >= 1.0 - 1e-6, "band {b} {f} Hz");
            }
        }
        assert!(lift(1, 1200.0) > lift(1, 550.0));
        assert!(lift(1, 260.0) > lift(1, 550.0));
        assert!(lift(3, 9000.0) > lift(3, 16_000.0));

        // A band takes both of its peaks from the order of its upper edge,
        // designed at that band's actual detector rate.
        let mut q = p;
        q.crossover_order = [4.0, 8.0, 4.0];
        let mixed = Run::new(&q, 48_000.0, 1);
        assert_eq!(mixed.band_factor[1], 5);
        let r = phase_edge_ratio(8.0);
        let expected = phase_peak(8.0, q.crossover_hz[0] / r, 48_000.0 / mixed.band_factor[1] as f64);
        let got = mixed.phase_path[1].section[0];
        assert_eq!([got.b0, got.a1, got.a2], [expected.b0, expected.a1, expected.a2]);

        p.algorithm = 3;
        p.render_quality = 2;
        assert_eq!(Run::new(&p, 48_000.0, 1).phase_band_zero_factor, 2);
        p.overshoot_compensation = false;
        assert_eq!(Run::new(&p, 48_000.0, 1).phase_band_zero_factor, 1);
    }

    #[test]
    fn reset_clears_the_analysis_and_phase_stage() {
        let mut run = Run::new(&params(), 48_000.0, 1);
        run.env = [0.25; BANDS];
        run.phase_state[0][0][0][0] = [0.25; 2];
        run.half_analysis_low_a[0][0][0] = [0.25; 2];
        run.audio_quadrature[0].arm_b.output_delay[0][1] = 0.25;
        run.reset();
        assert_eq!(run.audio_quadrature[0].arm_b.output_delay, [[0.0; 2]; QUADRATURE_STAGES]);
        assert_eq!(run.env, [0.0; BANDS]);
        assert_eq!(run.phase_state[0][0][0][0], [0.0; 2]);
        assert_eq!(run.half_analysis_low_a[0][0][0], [0.0; 2]);
    }

    #[test]
    fn audio_quadrature_is_a_unity_allpass() {
        for frequency in [30.0, 100.0, 1_000.0, 6_000.0, 15_000.0] {
            let mut pair = QuadratureEnvelope::default();
            let n = 96_000;
            let mut output = std::vec::Vec::with_capacity(n);
            for i in 0..n {
                let x = 0.5 * libm::sin(2.0 * core::f64::consts::PI * frequency * i as f64 / 48_000.0);
                output.push(pair.push_audio(x) as f32);
            }
            let got = level(&output[n / 2..], frequency);
            // 90 +- 0.7 degrees between the arms above 30 Hz: unity within 0.06 dB.
            assert!((got - 20.0 * libm::log10(0.5)).abs() < 0.07, "{frequency} Hz: {got} dB");
        }
    }

    #[test]
    fn mode4_gain_uses_the_50_hz_bilinear_arm_recurrence() {
        for sample_rate in [44_100.0, 48_000.0, 96_000.0] {
            let mut state = Mode4Gain::new(sample_rate);
            let k = libm::tan(core::f64::consts::PI * 50.0 / sample_rate);
            let first = state.step(1.0);
            assert_eq!(first.lowpass, (k / (1.0 + k)) as f32);
            for _ in 0..(sample_rate as usize) {
                state.step(1.0);
            }
            assert!((state.previous_output - 1.0).abs() < 2e-5);
        }
    }

    #[test]
    fn mode4_power_ratio_is_directional_and_complementary() {
        let reducing = {
            let ratio = mode4_ratio(0.25, 0.5);
            (1.0 - ratio * ratio).clamp(0.0, 1.0)
        };
        let recovering = {
            let ratio = mode4_ratio(0.5, 0.25);
            (1.0 - ratio * ratio).clamp(0.0, 1.0)
        };
        assert!((reducing - 0.75).abs() < 1e-5);
        assert_eq!(recovering, 0.0);
        assert_eq!(reducing + (1.0 - reducing), 1.0);
    }

    #[test]
    fn mode4_real_arm_crossfades_the_direct_and_companion_gains() {
        let mix = Mode4Mix { gain: 0.25, lowpass: 0.5, correction_weight: 0.75, ..Mode4Mix::default() };
        let expected = (0.75 * 0.25 + 0.25 * 0.5) * core::f32::consts::SQRT_2;
        assert!((mix.apply_real(1.0, 1.0) as f32 - expected).abs() < 1e-6);
    }

    #[test]
    fn quality_two_audio_path_has_no_quadrature_allpass() {
        let mut p = params();
        p.render_quality = 2;
        let mut run = Run::new(&p, 48_000.0, 1);
        let mut x = [0.0f32; 64];
        x[0] = 0.01;
        run.process(&mut [&mut x[..]], 64);
        assert!(!run.analytic_pick);
        assert_eq!(run.audio_quadrature[0].arm_b.input_delay, [[0.0; 2]; QUADRATURE_STAGES]);
    }

    #[test]
    fn spline_curve_softens_the_knee_range_and_expander() {
        let band = Band { down_threshold_db: -20.0, down_ratio: 4.0, down_range_db: -6.0, ..Band::default() };
        let legacy = curve_points(band, 0.0);
        let modern = curve_points(band, 20.0);
        assert!((spline_gain(&legacy, -32.0, 0.0) - 1.0).abs() < 1e-12);
        assert!(spline_gain(&modern, -32.0, 20.0) < 1.0);
        assert!(20.0 * libm::log10(spline_gain(&modern, 0.0, 20.0)) > -6.0);

        // Expansion only removes upward gain and stops at makeup.
        let expanded = curve_points(
            Band {
                up_threshold_db: -30.0,
                up_ratio: 2.0,
                up_range_db: 10.0,
                exp_threshold_db: -60.0,
                exp_ratio: 2.0,
                ..Band::default()
            },
            20.0,
        );
        assert!((expanded[0] - 1.0).abs() < 1e-12);
    }

    #[test]
    fn every_saturation_flavor_is_odd_and_bounded_on_program_input() {
        for flavor in 0..=4 {
            for x in [-1.0, -0.25, 0.0, 0.25, 1.0] {
                let y = Run::saturate(Some(flavor), x);
                assert!(y.is_finite());
                assert!((y + Run::saturate(Some(flavor), -x)).abs() < 1e-12);
                assert!(y.abs() <= 1.1);
            }
        }
    }

    #[test]
    fn saturation_follows_detector_gain() {
        assert_eq!(Run::band_output(Some(0), 0.25, 2.0), 0.5);
        assert_eq!(Run::band_output(Some(0), 1.0, 2.0), 1.0);
        assert_eq!(Run::band_output(None, 0.25, 2.0), 0.5);
    }

    #[test]
    fn upward_expander_link_and_saturation_are_bounded() {
        let mut p = params();
        p.input_gain_db = 0.0;
        p.output_gain_db = 0.0;
        p.band[0].down_ratio = 1.0;
        p.band[0].up_threshold_db = -30.0;
        p.band[0].up_ratio = 2.0;
        p.band[0].up_range_db = 10.0;
        let mut left = tone(80.0, 0.5, 24_000);
        let mut right = tone(80.0, 1e-3, 24_000);
        let before = level(&right, 80.0);
        let mut r = Run::new(&p, 48_000.0, 2);
        r.process(&mut [&mut left, &mut right], 24_000);
        // The loud channel's detector prevents an upward boost on either.
        assert!(level(&right, 80.0) - before < 0.1);
        assert!(Run::saturate(Some(4), 1.0).abs() <= 1.0);
    }

    #[test]
    fn non_fourth_orders_and_garbage_stay_finite() {
        let mut p = params();
        p.crossover_order = [3.0, 4.5, 8.0];
        let mut x = [f32::NAN, f32::INFINITY, -1e30, 1e30, 0.5];
        let mut r = Run::new(&p, 48_000.0, 1);
        r.process(&mut [&mut x], 5);
        assert!(x.iter().all(|v| v.is_finite()));
        assert_eq!(r.latency(), 0);
        r.reset();
    }
}
