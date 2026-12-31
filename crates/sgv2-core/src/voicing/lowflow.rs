// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! AULowFlow (`aufx/flow/appl`), a 256-frame look-ahead velocity limiter.
//!
//! Low-frequency lanes come first and their corresponding high-frequency
//! lanes follow. Each pair supplies an electromechanical velocity detector
//! and an acoustic masking detector. Only low-frequency lanes are gained;
//! every lane receives the fixed delay. `SystemVolume` changes only the
//! saved attenuation ceiling; [`Run::set_volume`] is RT-safe.
//!
//! The default (exact) build is a fixed-hop STFT gain shaper. Each 128-frame
//! hop, the velocity target from the two previously completed hops sets a
//! water-fill cap on the Hann-window magnitudes of the affected bins, and the
//! per-bin gains (immediate attack, saved release) scale the square-root Hann
//! analysis spectrum before overlap-add. A separate detector transforms a
//! `latency + 128` frame sliding history through a unit-energy Hann. It
//! weights the velocity-filtered LF lane by the saved pressure-response
//! magnitude and the HF lane by the saved tweeter-response magnitude, sums
//! the two, reduces squared magnitudes on the unit's 99-band grid, and holds
//! and smooths the resulting linked mask level. The velocity detector and the
//! LF half of the mask share the same velocity-filter output.
//!
//! The optional `lowflow-conservative` compile feature is deliberately not an
//! exact-law claim. It applies a fixed ceiling 6 dB below the saved
//! volume-dependent ceiling to every enabled low-frequency lane. This makes
//! the fallback independent of the unresolved detector transition and release
//! history while retaining the saved volume law and the exact lane delay.
//! Since the unit's instantaneous gain is bounded below by its saved ceiling,
//! `g_fallback <= 10^(-6/20) * g_unit` sample by sample. Disabled and HF lanes
//! remain exact delays, while muted lanes remain silent.

use crate::MAX_CHANNELS;
use alloc::{boxed::Box, vec, vec::Vec};

pub const LATENCY_FRAMES: usize = 256;
/// True when this build carries the `lowflow-conservative` fallback. The
/// default build's detector/state law has not passed the never-louder rig,
/// so the tuning compiler reports an active LowFlow box as a gap unless this
/// is set.
pub const CONSERVATIVE: bool = cfg!(feature = "lowflow-conservative");
pub const RESPONSE_TAPS: usize = 1024;
pub const MAX_MODELS: usize = MAX_CHANNELS / 2;
#[cfg(not(feature = "lowflow-conservative"))]
const SPECTRAL_HOP: usize = 128;
#[cfg(not(feature = "lowflow-conservative"))]
const MASK_BANDS: usize = 99;
#[cfg(not(feature = "lowflow-conservative"))]
const MASK_DIRECT_BANDS: usize = 74;
#[cfg(not(feature = "lowflow-conservative"))]
const MASK_REFERENCE_FS: f64 = 48_000.0;
const MODEL_SCALARS: usize = 28;
const MAX_FS: f64 = 192_000.0;
const CONSERVATIVE_GUARD_DB: f64 = 6.0;
#[cfg(not(feature = "lowflow-conservative"))]
const MAX_MASK_VELOCITY: f32 = 1.2;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Model {
    pub bl: f64,
    pub kms: f64,
    pub kms_front_port: f64,
    pub mms: f64,
    pub mms_front_port: f64,
    pub reb: f64,
    pub rms: f64,
    pub rms_front_port: f64,
    pub analog_gain: f64,
    pub tweeter_gain: f64,
    pub mask_band_min_hz: f64,
    pub mask_band_max_hz: f64,
    pub min_velocity: f64,
    pub min_mask_energy_db: f64,
    pub mid_velocity: f64,
    pub mid_mask_energy_db: f64,
    pub high_velocity: f64,
    pub high_mask_energy_db: f64,
    pub max_mask_energy_db: f64,
    pub mask_attack_s: f64,
    pub mask_release_s: f64,
    pub max_attenuation_db: f64,
    pub release_s: f64,
    pub min_frequency_hz: f64,
    pub max_frequency_hz: f64,
    pub mid_attenuation_db: f64,
    pub mid_level_db: f64,
    pub enabled: bool,
    pub mute: bool,
    pub pressure_response: [f64; RESPONSE_TAPS],
    pub tweeter_response: [f64; RESPONSE_TAPS],
}

impl Default for Model {
    fn default() -> Self {
        Self {
            bl: 0.0,
            kms: 0.0,
            kms_front_port: 0.0,
            mms: 0.0,
            mms_front_port: 0.0,
            reb: 0.0,
            rms: 0.0,
            rms_front_port: 0.0,
            analog_gain: 0.0,
            tweeter_gain: 0.0,
            mask_band_min_hz: 0.0,
            mask_band_max_hz: 0.0,
            min_velocity: 0.0,
            min_mask_energy_db: 0.0,
            mid_velocity: 0.0,
            mid_mask_energy_db: 0.0,
            high_velocity: 0.0,
            high_mask_energy_db: 0.0,
            max_mask_energy_db: 0.0,
            mask_attack_s: 0.0,
            mask_release_s: 0.0,
            max_attenuation_db: 0.0,
            release_s: 0.0,
            min_frequency_hz: 0.0,
            max_frequency_hz: 0.0,
            mid_attenuation_db: 0.0,
            mid_level_db: 0.0,
            enabled: false,
            mute: false,
            pressure_response: [0.0; RESPONSE_TAPS],
            tweeter_response: [0.0; RESPONSE_TAPS],
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Params {
    pub model_count: usize,
    pub link_channel_energies: bool,
    pub latency_frames: usize,
    /// Use the guarded whole-lane fallback because the exact sidecar model is incomplete.
    pub conservative_fallback: bool,
    pub models: [Model; MAX_MODELS],
}

impl Params {
    const MODEL_WORDS: usize = MODEL_SCALARS + 2 * RESPONSE_TAPS;
    pub const WORDS: usize = 4 + MAX_MODELS * Self::MODEL_WORDS;

    pub fn to_words(&self, out: &mut [f64]) {
        if out.len() < Self::WORDS {
            return;
        }
        out.fill(0.0);
        out[0] = self.model_count as f64;
        out[1] = f64::from(self.link_channel_energies);
        out[2] = self.latency_frames as f64;
        out[3] = f64::from(self.conservative_fallback);
        for (i, model) in self.models.iter().enumerate() {
            let at = 4 + i * Self::MODEL_WORDS;
            out[at..at + MODEL_SCALARS].copy_from_slice(&scalars(model));
            out[at + MODEL_SCALARS..at + MODEL_SCALARS + RESPONSE_TAPS].copy_from_slice(&model.pressure_response);
            out[at + MODEL_SCALARS + RESPONSE_TAPS..at + Self::MODEL_WORDS].copy_from_slice(&model.tweeter_response);
        }
    }

    pub fn from_words(words: &[f64]) -> Option<Self> {
        if words.len() != Self::WORDS || words.iter().any(|v| !v.is_finite()) {
            return None;
        }
        let model_count = usize::try_from(words[0] as i64).ok()?;
        if words[0] != model_count as f64 || !(1..=MAX_MODELS).contains(&model_count) {
            return None;
        }
        let link_channel_energies = bool_word(words[1])?;
        let latency_frames = usize::try_from(words[2] as i64).ok()?;
        if words[2] != latency_frames as f64 || !matches!(latency_frames, 256 | 384 | 512) {
            return None;
        }
        let conservative_fallback = bool_word(words[3])?;
        let mut models = [Model::default(); MAX_MODELS];
        for (i, model) in models.iter_mut().enumerate() {
            let at = 4 + i * Self::MODEL_WORDS;
            *model = from_scalars(&words[at..at + MODEL_SCALARS])?;
            model.pressure_response.copy_from_slice(&words[at + MODEL_SCALARS..at + MODEL_SCALARS + RESPONSE_TAPS]);
            model.tweeter_response.copy_from_slice(&words[at + MODEL_SCALARS + RESPONSE_TAPS..at + Self::MODEL_WORDS]);
        }
        (models[..model_count].iter().all(valid_model) && models[model_count..].iter().all(|m| *m == Model::default()))
            .then_some(Self { model_count, link_channel_energies, latency_frames, conservative_fallback, models })
    }
}

fn scalars(m: &Model) -> [f64; MODEL_SCALARS] {
    [
        m.bl,
        m.kms,
        m.kms_front_port,
        m.mms,
        m.mms_front_port,
        m.reb,
        m.rms,
        m.rms_front_port,
        m.analog_gain,
        m.tweeter_gain,
        m.mask_band_min_hz,
        m.mask_band_max_hz,
        m.min_velocity,
        m.min_mask_energy_db,
        m.mid_velocity,
        m.mid_mask_energy_db,
        m.high_velocity,
        m.high_mask_energy_db,
        m.max_mask_energy_db,
        m.mask_attack_s,
        m.mask_release_s,
        m.max_attenuation_db,
        m.release_s,
        m.min_frequency_hz,
        m.max_frequency_hz,
        m.mid_attenuation_db,
        m.mid_level_db,
        f64::from(m.enabled) + 2.0 * f64::from(m.mute),
    ]
}

fn from_scalars(s: &[f64]) -> Option<Model> {
    let (enabled, mute) = match s[27] {
        0.0 => (false, false),
        1.0 => (true, false),
        2.0 => (false, true),
        3.0 => (true, true),
        _ => return None,
    };
    Some(Model {
        bl: s[0],
        kms: s[1],
        kms_front_port: s[2],
        mms: s[3],
        mms_front_port: s[4],
        reb: s[5],
        rms: s[6],
        rms_front_port: s[7],
        analog_gain: s[8],
        tweeter_gain: s[9],
        mask_band_min_hz: s[10],
        mask_band_max_hz: s[11],
        min_velocity: s[12],
        min_mask_energy_db: s[13],
        mid_velocity: s[14],
        mid_mask_energy_db: s[15],
        high_velocity: s[16],
        high_mask_energy_db: s[17],
        max_mask_energy_db: s[18],
        mask_attack_s: s[19],
        mask_release_s: s[20],
        max_attenuation_db: s[21],
        release_s: s[22],
        min_frequency_hz: s[23],
        max_frequency_hz: s[24],
        mid_attenuation_db: s[25],
        mid_level_db: s[26],
        enabled,
        mute,
        ..Model::default()
    })
}

fn bool_word(v: f64) -> Option<bool> {
    match v {
        0.0 => Some(false),
        1.0 => Some(true),
        _ => None,
    }
}

fn valid_model(m: &Model) -> bool {
    [
        m.bl,
        m.kms,
        m.kms_front_port,
        m.mms,
        m.mms_front_port,
        m.reb,
        m.rms,
        m.rms_front_port,
        m.analog_gain,
        m.tweeter_gain,
        m.min_velocity,
        m.mid_velocity,
        m.high_velocity,
    ]
    .iter()
    .all(|v| *v > 0.0 && v.is_finite())
        && m.mask_band_min_hz >= 0.0
        && m.mask_band_max_hz > m.mask_band_min_hz
        && m.min_mask_energy_db <= m.mid_mask_energy_db
        && m.mid_mask_energy_db <= m.high_mask_energy_db
        && m.high_mask_energy_db <= m.max_mask_energy_db
        && (0.0..=5.0).contains(&m.mask_attack_s)
        && (0.0..=5.0).contains(&m.mask_release_s)
        && (0.0..=24.0).contains(&m.max_attenuation_db)
        && (0.0..=24.0).contains(&m.mid_attenuation_db)
        && (-100.0..0.0).contains(&m.mid_level_db)
        && (0.0..=5.0).contains(&m.release_s)
        && m.min_frequency_hz >= 0.0
        && m.max_frequency_hz > m.min_frequency_hz
        && m.max_frequency_hz <= MAX_FS / 2.0
}

#[cfg(feature = "lowflow-conservative")]
#[derive(Clone, Copy)]
struct Biquad {
    b0: f64,
    b1: f64,
    b2: f64,
    a1: f64,
    a2: f64,
    z1: f64,
    z2: f64,
}

/// The cone and front port are two mechanical impedances driven by the same
/// voice-coil current. The electrical damping therefore belongs to their
/// common denominator; treating it as two independent dampers changes both
/// the cancellation notch and the onset ringing.
#[cfg(not(feature = "lowflow-conservative"))]
struct VelocityCascade {
    input_gain: f32,
    sections: [VelocityBiquad; 2],
}

#[cfg(not(feature = "lowflow-conservative"))]
#[derive(Clone, Copy, Default)]
struct VelocityBiquad {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    z1: f32,
    z2: f32,
}

#[cfg(not(feature = "lowflow-conservative"))]
impl VelocityBiquad {
    fn from_analog(mut c: [f32; 5], fs: f64) -> Self {
        // Unprewarped bilinear transform at the stream sample rate `fs`
        // (bit-exact with 2 * 48_000 at 48 kHz).
        // Intermediates are double precision and coefficient words are
        // rounded back to float before use.
        let k = 2.0 * fs;
        let b0 = f64::from(c[0]);
        let b1 = f64::from(c[1]);
        let b2 = f64::from(c[2]);
        let a1 = f64::from(c[3]);
        let a2 = f64::from(c[4]);
        let k2 = k * k;
        let d = k2 + a1 * k + a2;
        c[0] = ((b0 * k2 + b1 * k + b2) / d) as f32;
        c[1] = ((-2.0 * b0 * k2 + 2.0 * b2) / d) as f32;
        c[2] = ((b0 * k2 - b1 * k + b2) / d) as f32;
        c[3] = ((-2.0 * k2 + 2.0 * a2) / d) as f32;
        c[4] = ((k2 - a1 * k + a2) / d) as f32;
        Self { b0: c[0], b1: c[1], b2: c[2], a1: c[3], a2: c[4], z1: 0.0, z2: 0.0 }
    }

    fn run(&mut self, x: f32) -> f32 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        if y.is_finite() {
            y
        } else {
            0.0
        }
    }

    fn reset(&mut self) {
        self.z1 = 0.0;
        self.z2 = 0.0;
    }
}

#[cfg(not(feature = "lowflow-conservative"))]
impl VelocityCascade {
    fn new(model: &Model, fs: f64) -> Self {
        // Preserve the binary's float32 construction order.  Let Zc and Zp
        // be the cone and port mechanical impedances and e = Bl^2/Reb.  The
        // shared-current transfer is
        //
        //   Bl/Reb * s*(Zc + Zp) / (Zc*Zp + e*s*(Zc + Zp)).
        let bl = model.bl as f32;
        let reb = model.reb as f32;
        let mc = model.mms as f32;
        let mp = model.mms_front_port as f32;
        let rc = model.rms as f32;
        let rp = model.rms_front_port as f32;
        let kc = model.kms as f32;
        let kp = model.kms_front_port as f32;
        let force = bl / reb;
        let electrical = bl * force;
        let numerator = [force * (mc + mp), force * (rc + rp), force * (kc + kp)];
        let d1 = libm::fmaf(electrical, mc + mp, libm::fmaf(mc, rp, mp * rc));
        let d2 = libm::fmaf(electrical, rc + rp, libm::fmaf(kc, mp, libm::fmaf(mc, kp, rc * rp)));
        let d3 = libm::fmaf(electrical, kc + kp, libm::fmaf(kc, rp, rc * kp));
        let denominator = [mc * mp, d1, d2, d3, kc * kp];

        let zero_b = (f64::from(numerator[1]) / f64::from(numerator[0])) as f32;
        let zero_c = (f64::from(numerator[2]) / f64::from(numerator[0])) as f32;
        let mut poles = factor_quartic(denominator);
        // The companion-matrix eigensolver returns the higher-frequency pair
        // first; section ordering matters once each section rounds its state.
        poles.sort_by(|a, b| b.1.total_cmp(&a.1));
        let gain = numerator[0] / denominator[0];
        let first = VelocityBiquad::from_analog([1.0, zero_b, zero_c, poles[0].0 as f32, poles[0].1 as f32], fs);
        let second = VelocityBiquad::from_analog([0.0, gain, 0.0, poles[1].0 as f32, poles[1].1 as f32], fs);
        Self { input_gain: model.analog_gain as f32, sections: [first, second] }
    }

    fn run(&mut self, x: f32) -> f32 {
        let mut y = x * self.input_gain;
        for section in &mut self.sections {
            y = section.run(y);
        }
        y
    }

    fn reset(&mut self) {
        for section in &mut self.sections {
            section.reset();
        }
    }
}

#[cfg(not(feature = "lowflow-conservative"))]
fn factor_quartic(c: [f32; 5]) -> [(f64, f64); 2] {
    let lead = f64::from(c[0]);
    let a = f64::from(c[1]) / lead;
    let b = f64::from(c[2]) / lead;
    let cc = f64::from(c[3]) / lead;
    let d = f64::from(c[4]) / lead;
    let p = b - 3.0 * a * a / 8.0;
    let q = a * a * a / 8.0 - a * b / 2.0 + cc;
    let r = -3.0 * a * a * a * a / 256.0 + a * a * b / 16.0 - a * cc / 4.0 + d;

    // Ferrari's factorisation follows from
    // (y^2 + u*y + v) * (y^2 - u*y + w), where y = s + a/4.
    let cubic_a = 2.0 * p;
    let cubic_b = p * p - 4.0 * r;
    let cubic_c = -q * q;
    let depressed_p = cubic_b - cubic_a * cubic_a / 3.0;
    let depressed_q = 2.0 * cubic_a * cubic_a * cubic_a / 27.0 - cubic_a * cubic_b / 3.0 + cubic_c;
    let discriminant = depressed_q * depressed_q / 4.0 + depressed_p * depressed_p * depressed_p / 27.0;
    let z = if discriminant >= 0.0 {
        libm::cbrt(-depressed_q / 2.0 + libm::sqrt(discriminant))
            + libm::cbrt(-depressed_q / 2.0 - libm::sqrt(discriminant))
            - cubic_a / 3.0
    } else {
        let magnitude = 2.0 * libm::sqrt(-depressed_p / 3.0);
        let cosine = ((3.0 * depressed_q / (2.0 * depressed_p)) * libm::sqrt(-3.0 / depressed_p)).clamp(-1.0, 1.0);
        let phase = libm::acos(cosine);
        (0..3)
            .map(|index| magnitude * libm::cos((phase + 2.0 * core::f64::consts::PI * index as f64) / 3.0))
            .map(|root| root - cubic_a / 3.0)
            .fold(0.0_f64, f64::max)
    };
    let u = libm::sqrt(z);
    let v = (p + z - q / u) / 2.0;
    let w = (p + z + q / u) / 2.0;
    let shift = a / 4.0;
    [(2.0 * shift + u, shift * shift + u * shift + v), (2.0 * shift - u, shift * shift - u * shift + w)]
}

#[cfg(feature = "lowflow-conservative")]
impl Biquad {
    fn run(&mut self, x: f64) -> f64 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        if y.is_finite() {
            y
        } else {
            0.0
        }
    }
    fn reset(&mut self) {
        self.z1 = 0.0;
        self.z2 = 0.0;
    }
    #[cfg(feature = "lowflow-conservative")]
    fn identity() -> Self {
        Self { b0: 1.0, b1: 0.0, b2: 0.0, a1: 0.0, a2: 0.0, z1: 0.0, z2: 0.0 }
    }
    #[cfg(feature = "lowflow-conservative")]
    fn butterworth(fs: f64, hz: f64, highpass: bool) -> Self {
        if hz <= 0.0 {
            return Self::identity();
        }
        let w = libm::tan(core::f64::consts::PI * hz.min(fs * 0.49) / fs);
        let n = 1.0 / (1.0 + core::f64::consts::SQRT_2 * w + w * w);
        let (b0, b1, b2) = if highpass { (n, -2.0 * n, n) } else { (w * w * n, 2.0 * w * w * n, w * w * n) };
        Self {
            b0,
            b1,
            b2,
            a1: 2.0 * (w * w - 1.0) * n,
            a2: (1.0 - core::f64::consts::SQRT_2 * w + w * w) * n,
            z1: 0.0,
            z2: 0.0,
        }
    }
    fn velocity(fs: f64, mass: f64, damping: f64, stiffness: f64, force: f64) -> Self {
        let k = 2.0 * fs;
        let d0 = mass * k * k + damping * k + stiffness;
        Self {
            b0: force * k / d0,
            b1: 0.0,
            b2: -force * k / d0,
            a1: (-2.0 * mass * k * k + 2.0 * stiffness) / d0,
            a2: (mass * k * k - damping * k + stiffness) / d0,
            z1: 0.0,
            z2: 0.0,
        }
    }
}

struct State {
    #[cfg(feature = "lowflow-conservative")]
    mask_hp: Biquad,
    #[cfg(feature = "lowflow-conservative")]
    mask_lp: Biquad,
    #[cfg(feature = "lowflow-conservative")]
    mask_hp2: Biquad,
    #[cfg(feature = "lowflow-conservative")]
    mask_lp2: Biquad,
    #[cfg(feature = "lowflow-conservative")]
    cone: Biquad,
    #[cfg(feature = "lowflow-conservative")]
    front: Biquad,
    #[cfg(not(feature = "lowflow-conservative"))]
    velocity: VelocityCascade,
    #[cfg(feature = "lowflow-conservative")]
    pressure_taps: Box<[f64]>,
    #[cfg(feature = "lowflow-conservative")]
    tweeter_taps: Box<[f64]>,
    #[cfg(feature = "lowflow-conservative")]
    woofer_history: Box<[f64]>,
    #[cfg(feature = "lowflow-conservative")]
    tweeter_history: Box<[f64]>,
    #[cfg(feature = "lowflow-conservative")]
    history_at: usize,
    #[cfg(feature = "lowflow-conservative")]
    mask_energy: f64,
    #[cfg(feature = "lowflow-conservative")]
    mask_attack: f64,
    #[cfg(feature = "lowflow-conservative")]
    mask_release: f64,
    #[cfg(feature = "lowflow-conservative")]
    gain: f64,
    #[cfg(feature = "lowflow-conservative")]
    gain_release: f64,
    floor: f64,
    #[cfg(feature = "lowflow-conservative")]
    conservative_floor: f64,
    #[cfg(not(feature = "lowflow-conservative"))]
    velocity_block_energy: f64,
    #[cfg(not(feature = "lowflow-conservative"))]
    velocity_block_frames: usize,
    #[cfg(not(feature = "lowflow-conservative"))]
    hop_velocity: f64,
    #[cfg(not(feature = "lowflow-conservative"))]
    velocity_history: [f64; 2],
    #[cfg(not(feature = "lowflow-conservative"))]
    mask: MaskDetector,
    #[cfg(not(feature = "lowflow-conservative"))]
    mask_output_db: f64,
    #[cfg(not(feature = "lowflow-conservative"))]
    spectral: Spectral,
}

#[cfg(all(test, not(feature = "lowflow-conservative")))]
#[derive(Clone, Copy, Default)]
struct Complex {
    re: f64,
    im: f64,
}

/// Precomputed split-complex (SoA) radix-4/2 (and optional outer radix-3) FFT
/// plan for `n` in `{pow2, 3 * pow2}`. Storing real and imaginary parts in
/// separate contiguous arrays lets `float64x2_t` NEON execute two full
/// butterflies in parallel with zero lane shuffles. All tables are allocated
/// once at construction; forward/inverse routines are strictly allocation-free.
#[cfg(not(feature = "lowflow-conservative"))]
struct FftPlan {
    n: usize,
    /// Inner power-of-two sub-FFT length (`n` if power of two, else `n / 3`).
    m: usize,
    /// True when `n == 3 * m`.
    has_radix3: bool,
    /// True when the first stage of the `m`-point sub-FFT is radix-2 (odd log2(m)).
    first_radix2: bool,
    /// Digit-reversal permutation of length `m` for the DIT stages `[2?, 4, 4, ...]`.
    perm: Box<[usize]>,
    /// SoA radix-4 stage twiddles: for each stage with quarter-size `s > 1`,
    /// laid out as `w1[0..s], w2[0..s], w3[0..s]`.
    fwd_r4_re: Box<[f64]>,
    fwd_r4_im: Box<[f64]>,
    inv_r4_re: Box<[f64]>,
    inv_r4_im: Box<[f64]>,
    /// SoA outer radix-3 twiddles of length `2 * m`: `w1[0..m], w2[0..m]`.
    fwd_r3_re: Box<[f64]>,
    fwd_r3_im: Box<[f64]>,
    inv_r3_re: Box<[f64]>,
    inv_r3_im: Box<[f64]>,
    /// Twiddles for length-`2 * n` real-to-complex unpack / complex-to-real pack:
    /// `exp(-2*pi*i*k / (2*n))` for `k in 0..n/2 + 1`.
    r2c_re: Box<[f64]>,
    r2c_im: Box<[f64]>,
}

#[cfg(not(feature = "lowflow-conservative"))]
impl FftPlan {
    fn new(n: usize) -> Self {
        let (has_radix3, m) = if n.is_power_of_two() {
            (false, n)
        } else {
            assert_eq!(n % 3, 0, "FftPlan length {n} must be 2^k or 3*2^k");
            assert!((n / 3).is_power_of_two(), "FftPlan length {n} must be 2^k or 3*2^k");
            (true, n / 3)
        };
        assert!(m >= 16, "FftPlan radix-2/4 sub-length {m} (from n={n}) must be >= 16");
        let log2_m = m.trailing_zeros() as usize;
        let first_radix2 = (log2_m & 1) == 1;

        let mut radices = Vec::new();
        if first_radix2 {
            radices.push(2usize);
        }
        radices.resize(radices.len() + log2_m / 2, 4usize);

        let mut perm = vec![0usize; m];
        for (i, slot) in perm.iter_mut().enumerate() {
            let mut idx = i;
            let mut rev = 0usize;
            for &r in &radices {
                rev = rev * r + (idx % r);
                idx /= r;
            }
            *slot = rev;
        }

        let mut fwd_r4_re = Vec::new();
        let mut fwd_r4_im = Vec::new();
        let mut inv_r4_re = Vec::new();
        let mut inv_r4_im = Vec::new();
        let mut s = if first_radix2 { 2usize } else { 1usize };
        while s < m {
            let span = s * 4;
            if s > 1 {
                for mult in 1..=3usize {
                    for k in 0..s {
                        let phase = -2.0 * core::f64::consts::PI * (k * mult) as f64 / span as f64;
                        let c = libm::cos(phase);
                        let sn = libm::sin(phase);
                        fwd_r4_re.push(c);
                        fwd_r4_im.push(sn);
                        inv_r4_re.push(c);
                        inv_r4_im.push(-sn);
                    }
                }
            }
            s = span;
        }

        let mut fwd_r3_re = Vec::new();
        let mut fwd_r3_im = Vec::new();
        let mut inv_r3_re = Vec::new();
        let mut inv_r3_im = Vec::new();
        if has_radix3 {
            fwd_r3_re.reserve_exact(2 * m);
            fwd_r3_im.reserve_exact(2 * m);
            inv_r3_re.reserve_exact(2 * m);
            inv_r3_im.reserve_exact(2 * m);
            for mult in 1..=2usize {
                for k in 0..m {
                    let phase = -2.0 * core::f64::consts::PI * (k * mult) as f64 / n as f64;
                    let c = libm::cos(phase);
                    let sn = libm::sin(phase);
                    fwd_r3_re.push(c);
                    fwd_r3_im.push(sn);
                    inv_r3_re.push(c);
                    inv_r3_im.push(-sn);
                }
            }
        }

        let half_r2c = n / 2 + 1;
        let mut r2c_re = Vec::with_capacity(half_r2c);
        let mut r2c_im = Vec::with_capacity(half_r2c);
        for k in 0..half_r2c {
            let phase = -2.0 * core::f64::consts::PI * k as f64 / (2 * n) as f64;
            r2c_re.push(libm::cos(phase));
            r2c_im.push(libm::sin(phase));
        }

        Self {
            n,
            m,
            has_radix3,
            first_radix2,
            perm: perm.into_boxed_slice(),
            fwd_r4_re: fwd_r4_re.into_boxed_slice(),
            fwd_r4_im: fwd_r4_im.into_boxed_slice(),
            inv_r4_re: inv_r4_re.into_boxed_slice(),
            inv_r4_im: inv_r4_im.into_boxed_slice(),
            fwd_r3_re: fwd_r3_re.into_boxed_slice(),
            fwd_r3_im: fwd_r3_im.into_boxed_slice(),
            inv_r3_re: inv_r3_re.into_boxed_slice(),
            inv_r3_im: inv_r3_im.into_boxed_slice(),
            r2c_re: r2c_re.into_boxed_slice(),
            r2c_im: r2c_im.into_boxed_slice(),
        }
    }

    #[inline]
    fn fft_m_soa(&self, re: &mut [f64], im: &mut [f64], inverse: bool) {
        let m = self.m;
        debug_assert_eq!(re.len(), m);
        debug_assert_eq!(im.len(), m);
        let (tw_re, tw_im) =
            if inverse { (&self.inv_r4_re, &self.inv_r4_im) } else { (&self.fwd_r4_re, &self.fwd_r4_im) };
        let mut tw_at = 0usize;

        let mut s = if self.first_radix2 {
            // Stage 0: radix-2 with unit twiddles.
            #[cfg(target_arch = "aarch64")]
            // SAFETY: NEON is mandatory on aarch64; `m >= 8` is a multiple of 4.
            unsafe {
                use core::arch::aarch64::*;
                let pr = re.as_mut_ptr();
                let pi = im.as_mut_ptr();
                let mut base = 0;
                while base + 4 <= m {
                    let ar = vld2q_f64(pr.add(base));
                    let ai = vld2q_f64(pi.add(base));
                    vst2q_f64(pr.add(base), float64x2x2_t(vaddq_f64(ar.0, ar.1), vsubq_f64(ar.0, ar.1)));
                    vst2q_f64(pi.add(base), float64x2x2_t(vaddq_f64(ai.0, ai.1), vsubq_f64(ai.0, ai.1)));
                    base += 4;
                }
                while base < m {
                    let (a_r, b_r) = (re[base], re[base + 1]);
                    let (a_i, b_i) = (im[base], im[base + 1]);
                    re[base] = a_r + b_r;
                    re[base + 1] = a_r - b_r;
                    im[base] = a_i + b_i;
                    im[base + 1] = a_i - b_i;
                    base += 2;
                }
            }
            #[cfg(not(target_arch = "aarch64"))]
            {
                let mut base = 0;
                while base < m {
                    let (a_r, b_r) = (re[base], re[base + 1]);
                    let (a_i, b_i) = (im[base], im[base + 1]);
                    re[base] = a_r + b_r;
                    re[base + 1] = a_r - b_r;
                    im[base] = a_i + b_i;
                    im[base + 1] = a_i - b_i;
                    base += 2;
                }
            }
            2
        } else {
            // Stage 0: radix-4 with unit twiddles.
            #[cfg(target_arch = "aarch64")]
            // SAFETY: NEON is mandatory on aarch64; `m >= 16` is a multiple of 8.
            unsafe {
                use core::arch::aarch64::*;
                let pr = re.as_mut_ptr();
                let pi = im.as_mut_ptr();
                let mut base = 0;
                if !inverse {
                    while base + 8 <= m {
                        let xr = vld4q_f64(pr.add(base));
                        let xi = vld4q_f64(pi.add(base));
                        let t0r = vaddq_f64(xr.0, xr.2);
                        let t1r = vsubq_f64(xr.0, xr.2);
                        let t2r = vaddq_f64(xr.1, xr.3);
                        let t3r = vsubq_f64(xr.1, xr.3);
                        let t0i = vaddq_f64(xi.0, xi.2);
                        let t1i = vsubq_f64(xi.0, xi.2);
                        let t2i = vaddq_f64(xi.1, xi.3);
                        let t3i = vsubq_f64(xi.1, xi.3);
                        vst4q_f64(
                            pr.add(base),
                            float64x2x4_t(
                                vaddq_f64(t0r, t2r),
                                vaddq_f64(t1r, t3i),
                                vsubq_f64(t0r, t2r),
                                vsubq_f64(t1r, t3i),
                            ),
                        );
                        vst4q_f64(
                            pi.add(base),
                            float64x2x4_t(
                                vaddq_f64(t0i, t2i),
                                vsubq_f64(t1i, t3r),
                                vsubq_f64(t0i, t2i),
                                vaddq_f64(t1i, t3r),
                            ),
                        );
                        base += 8;
                    }
                } else {
                    while base + 8 <= m {
                        let xr = vld4q_f64(pr.add(base));
                        let xi = vld4q_f64(pi.add(base));
                        let t0r = vaddq_f64(xr.0, xr.2);
                        let t1r = vsubq_f64(xr.0, xr.2);
                        let t2r = vaddq_f64(xr.1, xr.3);
                        let t3r = vsubq_f64(xr.1, xr.3);
                        let t0i = vaddq_f64(xi.0, xi.2);
                        let t1i = vsubq_f64(xi.0, xi.2);
                        let t2i = vaddq_f64(xi.1, xi.3);
                        let t3i = vsubq_f64(xi.1, xi.3);
                        vst4q_f64(
                            pr.add(base),
                            float64x2x4_t(
                                vaddq_f64(t0r, t2r),
                                vsubq_f64(t1r, t3i),
                                vsubq_f64(t0r, t2r),
                                vaddq_f64(t1r, t3i),
                            ),
                        );
                        vst4q_f64(
                            pi.add(base),
                            float64x2x4_t(
                                vaddq_f64(t0i, t2i),
                                vaddq_f64(t1i, t3r),
                                vsubq_f64(t0i, t2i),
                                vsubq_f64(t1i, t3r),
                            ),
                        );
                        base += 8;
                    }
                }
            }
            #[cfg(not(target_arch = "aarch64"))]
            {
                let mut base = 0;
                while base < m {
                    let (x0r, x1r, x2r, x3r) = (re[base], re[base + 1], re[base + 2], re[base + 3]);
                    let (x0i, x1i, x2i, x3i) = (im[base], im[base + 1], im[base + 2], im[base + 3]);
                    let (t0r, t1r, t2r, t3r) = (x0r + x2r, x0r - x2r, x1r + x3r, x1r - x3r);
                    let (t0i, t1i, t2i, t3i) = (x0i + x2i, x0i - x2i, x1i + x3i, x1i - x3i);
                    re[base] = t0r + t2r;
                    im[base] = t0i + t2i;
                    re[base + 2] = t0r - t2r;
                    im[base + 2] = t0i - t2i;
                    if !inverse {
                        re[base + 1] = t1r + t3i;
                        im[base + 1] = t1i - t3r;
                        re[base + 3] = t1r - t3i;
                        im[base + 3] = t1i + t3r;
                    } else {
                        re[base + 1] = t1r - t3i;
                        im[base + 1] = t1i + t3r;
                        re[base + 3] = t1r + t3i;
                        im[base + 3] = t1i - t3r;
                    }
                    base += 4;
                }
            }
            4
        };

        while s < m {
            let span = s * 4;
            let w1r = &tw_re[tw_at..tw_at + s];
            let w2r = &tw_re[tw_at + s..tw_at + 2 * s];
            let w3r = &tw_re[tw_at + 2 * s..tw_at + 3 * s];
            let w1i = &tw_im[tw_at..tw_at + s];
            let w2i = &tw_im[tw_at + s..tw_at + 2 * s];
            let w3i = &tw_im[tw_at + 2 * s..tw_at + 3 * s];
            tw_at += 3 * s;

            #[cfg(target_arch = "aarch64")]
            // SAFETY: NEON is mandatory on aarch64; `s >= 2` is even, `base + 3*s + k + 2 <= m`.
            unsafe {
                use core::arch::aarch64::*;
                let pr = re.as_mut_ptr();
                let pi = im.as_mut_ptr();
                let pw1r = w1r.as_ptr();
                let pw2r = w2r.as_ptr();
                let pw3r = w3r.as_ptr();
                let pw1i = w1i.as_ptr();
                let pw2i = w2i.as_ptr();
                let pw3i = w3i.as_ptr();
                let mut base = 0;
                if !inverse {
                    while base < m {
                        let r0 = pr.add(base);
                        let r1 = pr.add(base + s);
                        let r2 = pr.add(base + 2 * s);
                        let r3 = pr.add(base + 3 * s);
                        let i0 = pi.add(base);
                        let i1 = pi.add(base + s);
                        let i2 = pi.add(base + 2 * s);
                        let i3 = pi.add(base + 3 * s);
                        let mut k = 0;
                        while k < s {
                            let x0r = vld1q_f64(r0.add(k));
                            let x0i = vld1q_f64(i0.add(k));
                            let a1r = vld1q_f64(r1.add(k));
                            let a1i = vld1q_f64(i1.add(k));
                            let a2r = vld1q_f64(r2.add(k));
                            let a2i = vld1q_f64(i2.add(k));
                            let a3r = vld1q_f64(r3.add(k));
                            let a3i = vld1q_f64(i3.add(k));

                            let v1r = vld1q_f64(pw1r.add(k));
                            let v1i = vld1q_f64(pw1i.add(k));
                            let x1r = vsubq_f64(vmulq_f64(a1r, v1r), vmulq_f64(a1i, v1i));
                            let x1i = vaddq_f64(vmulq_f64(a1r, v1i), vmulq_f64(a1i, v1r));

                            let v2r = vld1q_f64(pw2r.add(k));
                            let v2i = vld1q_f64(pw2i.add(k));
                            let x2r = vsubq_f64(vmulq_f64(a2r, v2r), vmulq_f64(a2i, v2i));
                            let x2i = vaddq_f64(vmulq_f64(a2r, v2i), vmulq_f64(a2i, v2r));

                            let v3r = vld1q_f64(pw3r.add(k));
                            let v3i = vld1q_f64(pw3i.add(k));
                            let x3r = vsubq_f64(vmulq_f64(a3r, v3r), vmulq_f64(a3i, v3i));
                            let x3i = vaddq_f64(vmulq_f64(a3r, v3i), vmulq_f64(a3i, v3r));

                            let t0r = vaddq_f64(x0r, x2r);
                            let t1r = vsubq_f64(x0r, x2r);
                            let t2r = vaddq_f64(x1r, x3r);
                            let t3r = vsubq_f64(x1r, x3r);
                            let t0i = vaddq_f64(x0i, x2i);
                            let t1i = vsubq_f64(x0i, x2i);
                            let t2i = vaddq_f64(x1i, x3i);
                            let t3i = vsubq_f64(x1i, x3i);

                            vst1q_f64(r0.add(k), vaddq_f64(t0r, t2r));
                            vst1q_f64(i0.add(k), vaddq_f64(t0i, t2i));
                            vst1q_f64(r1.add(k), vaddq_f64(t1r, t3i));
                            vst1q_f64(i1.add(k), vsubq_f64(t1i, t3r));
                            vst1q_f64(r2.add(k), vsubq_f64(t0r, t2r));
                            vst1q_f64(i2.add(k), vsubq_f64(t0i, t2i));
                            vst1q_f64(r3.add(k), vsubq_f64(t1r, t3i));
                            vst1q_f64(i3.add(k), vaddq_f64(t1i, t3r));
                            k += 2;
                        }
                        base += span;
                    }
                } else {
                    while base < m {
                        let r0 = pr.add(base);
                        let r1 = pr.add(base + s);
                        let r2 = pr.add(base + 2 * s);
                        let r3 = pr.add(base + 3 * s);
                        let i0 = pi.add(base);
                        let i1 = pi.add(base + s);
                        let i2 = pi.add(base + 2 * s);
                        let i3 = pi.add(base + 3 * s);
                        let mut k = 0;
                        while k < s {
                            let x0r = vld1q_f64(r0.add(k));
                            let x0i = vld1q_f64(i0.add(k));
                            let a1r = vld1q_f64(r1.add(k));
                            let a1i = vld1q_f64(i1.add(k));
                            let a2r = vld1q_f64(r2.add(k));
                            let a2i = vld1q_f64(i2.add(k));
                            let a3r = vld1q_f64(r3.add(k));
                            let a3i = vld1q_f64(i3.add(k));

                            let v1r = vld1q_f64(pw1r.add(k));
                            let v1i = vld1q_f64(pw1i.add(k));
                            let x1r = vsubq_f64(vmulq_f64(a1r, v1r), vmulq_f64(a1i, v1i));
                            let x1i = vaddq_f64(vmulq_f64(a1r, v1i), vmulq_f64(a1i, v1r));

                            let v2r = vld1q_f64(pw2r.add(k));
                            let v2i = vld1q_f64(pw2i.add(k));
                            let x2r = vsubq_f64(vmulq_f64(a2r, v2r), vmulq_f64(a2i, v2i));
                            let x2i = vaddq_f64(vmulq_f64(a2r, v2i), vmulq_f64(a2i, v2r));

                            let v3r = vld1q_f64(pw3r.add(k));
                            let v3i = vld1q_f64(pw3i.add(k));
                            let x3r = vsubq_f64(vmulq_f64(a3r, v3r), vmulq_f64(a3i, v3i));
                            let x3i = vaddq_f64(vmulq_f64(a3r, v3i), vmulq_f64(a3i, v3r));

                            let t0r = vaddq_f64(x0r, x2r);
                            let t1r = vsubq_f64(x0r, x2r);
                            let t2r = vaddq_f64(x1r, x3r);
                            let t3r = vsubq_f64(x1r, x3r);
                            let t0i = vaddq_f64(x0i, x2i);
                            let t1i = vsubq_f64(x0i, x2i);
                            let t2i = vaddq_f64(x1i, x3i);
                            let t3i = vsubq_f64(x1i, x3i);

                            vst1q_f64(r0.add(k), vaddq_f64(t0r, t2r));
                            vst1q_f64(i0.add(k), vaddq_f64(t0i, t2i));
                            vst1q_f64(r1.add(k), vsubq_f64(t1r, t3i));
                            vst1q_f64(i1.add(k), vaddq_f64(t1i, t3r));
                            vst1q_f64(r2.add(k), vsubq_f64(t0r, t2r));
                            vst1q_f64(i2.add(k), vsubq_f64(t0i, t2i));
                            vst1q_f64(r3.add(k), vaddq_f64(t1r, t3i));
                            vst1q_f64(i3.add(k), vsubq_f64(t1i, t3r));
                            k += 2;
                        }
                        base += span;
                    }
                }
            }
            #[cfg(not(target_arch = "aarch64"))]
            {
                let mut base = 0;
                while base < m {
                    for k in 0..s {
                        let x0r = re[base + k];
                        let x0i = im[base + k];
                        let (a1r, a1i) = (re[base + s + k], im[base + s + k]);
                        let (a2r, a2i) = (re[base + 2 * s + k], im[base + 2 * s + k]);
                        let (a3r, a3i) = (re[base + 3 * s + k], im[base + 3 * s + k]);
                        let x1r = a1r * w1r[k] - a1i * w1i[k];
                        let x1i = a1r * w1i[k] + a1i * w1r[k];
                        let x2r = a2r * w2r[k] - a2i * w2i[k];
                        let x2i = a2r * w2i[k] + a2i * w2r[k];
                        let x3r = a3r * w3r[k] - a3i * w3i[k];
                        let x3i = a3r * w3i[k] + a3i * w3r[k];
                        let (t0r, t1r, t2r, t3r) = (x0r + x2r, x0r - x2r, x1r + x3r, x1r - x3r);
                        let (t0i, t1i, t2i, t3i) = (x0i + x2i, x0i - x2i, x1i + x3i, x1i - x3i);
                        re[base + k] = t0r + t2r;
                        im[base + k] = t0i + t2i;
                        re[base + 2 * s + k] = t0r - t2r;
                        im[base + 2 * s + k] = t0i - t2i;
                        if !inverse {
                            re[base + s + k] = t1r + t3i;
                            im[base + s + k] = t1i - t3r;
                            re[base + 3 * s + k] = t1r - t3i;
                            im[base + 3 * s + k] = t1i + t3r;
                        } else {
                            re[base + s + k] = t1r - t3i;
                            im[base + s + k] = t1i + t3r;
                            re[base + 3 * s + k] = t1r + t3i;
                            im[base + 3 * s + k] = t1i - t3r;
                        }
                    }
                    base += span;
                }
            }
            s = span;
        }
    }

    /// Split-complex FFT of length `self.n` (divides by `self.n` when `inverse` is true).
    fn execute_soa(&self, re: &mut [f64], im: &mut [f64], scr_re: &mut [f64], scr_im: &mut [f64], inverse: bool) {
        let n = self.n;
        let m = self.m;
        debug_assert_eq!(re.len(), n);
        debug_assert_eq!(im.len(), n);
        if !self.has_radix3 {
            for (i, &src_idx) in self.perm.iter().enumerate() {
                scr_re[i] = re[src_idx];
                scr_im[i] = im[src_idx];
            }
            self.fft_m_soa(&mut scr_re[..m], &mut scr_im[..m], inverse);
            if inverse {
                let scale = 1.0 / n as f64;
                for i in 0..m {
                    re[i] = scr_re[i] * scale;
                    im[i] = scr_im[i] * scale;
                }
            } else {
                re.copy_from_slice(&scr_re[..m]);
                im.copy_from_slice(&scr_im[..m]);
            }
            return;
        }

        // Gather all 3 strided sub-transforms in digit-reversed order directly into scratch.
        for r in 0..3 {
            let dr = &mut scr_re[r * m..(r + 1) * m];
            let di = &mut scr_im[r * m..(r + 1) * m];
            for (i, &p) in self.perm.iter().enumerate() {
                let idx = 3 * p + r;
                dr[i] = re[idx];
                di[i] = im[idx];
            }
            self.fft_m_soa(dr, di, inverse);
        }

        const SQRT3_HALF: f64 = 0.866025403784438646763723170752936183;
        let (tw_re, tw_im) =
            if inverse { (&self.inv_r3_re, &self.inv_r3_im) } else { (&self.fwd_r3_re, &self.fwd_r3_im) };
        let scale = if inverse { 1.0 / n as f64 } else { 1.0 };
        let c = if inverse { SQRT3_HALF } else { -SQRT3_HALF };

        #[cfg(target_arch = "aarch64")]
        // SAFETY: NEON is mandatory on aarch64; `m >= 8` is even, slices have length `3 * m`.
        unsafe {
            use core::arch::aarch64::*;
            let sr0 = scr_re.as_ptr();
            let sr1 = scr_re.as_ptr().add(m);
            let sr2 = scr_re.as_ptr().add(2 * m);
            let si0 = scr_im.as_ptr();
            let si1 = scr_im.as_ptr().add(m);
            let si2 = scr_im.as_ptr().add(2 * m);
            let dr0 = re.as_mut_ptr();
            let dr1 = re.as_mut_ptr().add(m);
            let dr2 = re.as_mut_ptr().add(2 * m);
            let di0 = im.as_mut_ptr();
            let di1 = im.as_mut_ptr().add(m);
            let di2 = im.as_mut_ptr().add(2 * m);
            let w1r = tw_re.as_ptr();
            let w2r = tw_re.as_ptr().add(m);
            let w1i = tw_im.as_ptr();
            let w2i = tw_im.as_ptr().add(m);
            let v_half = vdupq_n_f64(0.5);
            let v_c = vdupq_n_f64(c);
            let v_scale = vdupq_n_f64(scale);
            let mut k = 0;
            while k < m {
                let x0r = vld1q_f64(sr0.add(k));
                let x0i = vld1q_f64(si0.add(k));
                let a1r = vld1q_f64(sr1.add(k));
                let a1i = vld1q_f64(si1.add(k));
                let a2r = vld1q_f64(sr2.add(k));
                let a2i = vld1q_f64(si2.add(k));
                let v1r = vld1q_f64(w1r.add(k));
                let v1i = vld1q_f64(w1i.add(k));
                let v2r = vld1q_f64(w2r.add(k));
                let v2i = vld1q_f64(w2i.add(k));
                let x1r = vsubq_f64(vmulq_f64(a1r, v1r), vmulq_f64(a1i, v1i));
                let x1i = vaddq_f64(vmulq_f64(a1r, v1i), vmulq_f64(a1i, v1r));
                let x2r = vsubq_f64(vmulq_f64(a2r, v2r), vmulq_f64(a2i, v2i));
                let x2i = vaddq_f64(vmulq_f64(a2r, v2i), vmulq_f64(a2i, v2r));
                let t1r = vaddq_f64(x1r, x2r);
                let t1i = vaddq_f64(x1i, x2i);
                let t2r = vsubq_f64(x1r, x2r);
                let t2i = vsubq_f64(x1i, x2i);
                let midr = vsubq_f64(x0r, vmulq_f64(v_half, t1r));
                let midi = vsubq_f64(x0i, vmulq_f64(v_half, t1i));
                let rotr = vmulq_f64(v_c, t2i);
                let roti = vmulq_f64(v_c, t2r);
                let y0r = vaddq_f64(x0r, t1r);
                let y0i = vaddq_f64(x0i, t1i);
                let y1r = vsubq_f64(midr, rotr);
                let y1i = vaddq_f64(midi, roti);
                let y2r = vaddq_f64(midr, rotr);
                let y2i = vsubq_f64(midi, roti);
                if inverse {
                    vst1q_f64(dr0.add(k), vmulq_f64(y0r, v_scale));
                    vst1q_f64(di0.add(k), vmulq_f64(y0i, v_scale));
                    vst1q_f64(dr1.add(k), vmulq_f64(y1r, v_scale));
                    vst1q_f64(di1.add(k), vmulq_f64(y1i, v_scale));
                    vst1q_f64(dr2.add(k), vmulq_f64(y2r, v_scale));
                    vst1q_f64(di2.add(k), vmulq_f64(y2i, v_scale));
                } else {
                    vst1q_f64(dr0.add(k), y0r);
                    vst1q_f64(di0.add(k), y0i);
                    vst1q_f64(dr1.add(k), y1r);
                    vst1q_f64(di1.add(k), y1i);
                    vst1q_f64(dr2.add(k), y2r);
                    vst1q_f64(di2.add(k), y2i);
                }
                k += 2;
            }
        }
        #[cfg(not(target_arch = "aarch64"))]
        for k in 0..m {
            let (x0r, x0i) = (scr_re[k], scr_im[k]);
            let (a1r, a1i) = (scr_re[m + k], scr_im[m + k]);
            let (a2r, a2i) = (scr_re[2 * m + k], scr_im[2 * m + k]);
            let x1r = a1r * tw_re[k] - a1i * tw_im[k];
            let x1i = a1r * tw_im[k] + a1i * tw_re[k];
            let x2r = a2r * tw_re[m + k] - a2i * tw_im[m + k];
            let x2i = a2r * tw_im[m + k] + a2i * tw_re[m + k];
            let t1r = x1r + x2r;
            let t1i = x1i + x2i;
            let t2r = x1r - x2r;
            let t2i = x1i - x2i;
            let midr = x0r - 0.5 * t1r;
            let midi = x0i - 0.5 * t1i;
            let rotr = -c * t2i;
            let roti = c * t2r;
            re[k] = (x0r + t1r) * scale;
            im[k] = (x0i + t1i) * scale;
            re[m + k] = (midr + rotr) * scale;
            im[m + k] = (midi + roti) * scale;
            re[2 * m + k] = (midr - rotr) * scale;
            im[2 * m + k] = (midi - roti) * scale;
        }
    }

    /// Real-to-complex forward FFT of length `2 * self.n` producing `self.n + 1` bins.
    #[allow(clippy::too_many_arguments)]
    fn forward_real_soa(
        &self,
        pack_re: &mut [f64],
        pack_im: &mut [f64],
        scr_re: &mut [f64],
        scr_im: &mut [f64],
        bins_re: &mut [f64],
        bins_im: &mut [f64],
    ) {
        let half = self.n;
        self.execute_soa(pack_re, pack_im, scr_re, scr_im, false);
        bins_re[0] = pack_re[0] + pack_im[0];
        bins_im[0] = 0.0;
        bins_re[half] = pack_re[0] - pack_im[0];
        bins_im[half] = 0.0;
        let q = half / 2;
        for k in 1..q {
            let (zkr, zki) = (pack_re[k], pack_im[k]);
            let (zmkr, zmki) = (pack_re[half - k], pack_im[half - k]);
            let (er, ei) = (0.5 * (zkr + zmkr), 0.5 * (zki - zmki));
            let (or, oi) = (0.5 * (zki + zmki), 0.5 * (zmkr - zkr));
            let (wr, wi) = (self.r2c_re[k], self.r2c_im[k]);
            let rr = or * wr - oi * wi;
            let ri = or * wi + oi * wr;
            bins_re[k] = er + rr;
            bins_im[k] = ei + ri;
            bins_re[half - k] = er - rr;
            bins_im[half - k] = ri - ei;
        }
        if half % 2 == 0 {
            bins_re[q] = pack_re[q];
            bins_im[q] = -pack_im[q];
        }
    }

    /// Complex-to-real inverse FFT from `self.n + 1` conjugate-symmetric bins
    /// to `2 * self.n` real samples stored as `pack_re[k] = out[2k]`, `pack_im[k] = out[2k+1]`.
    #[allow(clippy::too_many_arguments)]
    fn inverse_real_soa(
        &self,
        bins_re: &[f64],
        bins_im: &[f64],
        pack_re: &mut [f64],
        pack_im: &mut [f64],
        scr_re: &mut [f64],
        scr_im: &mut [f64],
    ) {
        let half = self.n;
        let x0 = bins_re[0];
        let xh = bins_re[half];
        pack_re[0] = 0.5 * (x0 + xh);
        pack_im[0] = 0.5 * (x0 - xh);
        let q = half / 2;
        for k in 1..q {
            let (xkr, xki) = (bins_re[k], bins_im[k]);
            let (xmkr, xmki) = (bins_re[half - k], bins_im[half - k]);
            let (er, ei) = (0.5 * (xkr + xmkr), 0.5 * (xki - xmki));
            let (orr, ori) = (0.5 * (xkr - xmkr), 0.5 * (xki + xmki));
            let (wr, wi) = (self.r2c_re[k], -self.r2c_im[k]);
            let (or, oi) = (orr * wr - ori * wi, orr * wi + ori * wr);
            pack_re[k] = er - oi;
            pack_im[k] = ei + or;
            pack_re[half - k] = er + oi;
            pack_im[half - k] = or - ei;
        }
        if half % 2 == 0 {
            pack_re[q] = bins_re[q];
            pack_im[q] = -bins_im[q];
        }
        self.execute_soa(pack_re, pack_im, scr_re, scr_im, true);
    }
}

/// Acoustic-mask analyzer whose `n`-frame sliding history advances by the
/// same 128-frame hop as the limiter STFT but has its own unit-energy Hann and
/// response-magnitude reduction.
#[cfg(not(feature = "lowflow-conservative"))]
struct MaskDetector {
    n: usize,
    at: usize,
    low_history: Box<[f64]>,
    high_history: Box<[f64]>,
    /// Dual-real packed split-complex FFT buffers: `re = windowed low`, `im = windowed high`.
    re: Box<[f64]>,
    im: Box<[f64]>,
    /// Unweighted LF (velocity) magnitudes of the latest hop; the limiter's
    /// water-fill detector.
    low_magnitude: Box<[f64]>,
    scratch_re: Box<[f64]>,
    scratch_im: Box<[f64]>,
    fft: FftPlan,
    window: Box<[f64]>,
    pressure_magnitude: Box<[f64]>,
    tweeter_magnitude: Box<[f64]>,
    boundaries: [usize; MASK_BANDS],
    band_energy: [f64; MASK_BANDS],
    mask_start: usize,
    mask_end: usize,
    concentration: f64,
    peak_db: f64,
    db: f64,
    attack: f64,
    release: f64,
}

#[cfg(not(feature = "lowflow-conservative"))]
impl MaskDetector {
    fn new(model: &Model, fs: f64, latency: usize) -> Self {
        let n = latency.saturating_add(SPECTRAL_HOP).clamp(2 * SPECTRAL_HOP, 4 * SPECTRAL_HOP);
        let mut window = vec![0.0; n];
        for (i, value) in window.iter_mut().enumerate() {
            let phase = 2.0 * core::f64::consts::PI * i as f64 / n as f64;
            *value = 0.5 - 0.5 * libm::cos(phase);
        }
        let norm = libm::sqrt(window.iter().map(|value| value * value).sum::<f64>()).max(1.0e-30);
        for value in &mut window {
            *value /= norm;
        }
        let fft = FftPlan::new(n);
        let pressure_magnitude = response_magnitude_at(&model.pressure_response, n, 1.0, fs, &fft);
        let tweeter_magnitude = response_magnitude_at(&model.tweeter_response, n, model.tweeter_gain, fs, &fft);
        let boundaries = mask_boundaries(n, fs);
        let lower_hz = |band: usize| {
            if band == 0 {
                0.0
            } else {
                boundaries[band - 1] as f64 * fs / n as f64
            }
        };
        let upper_hz = |band: usize| boundaries[band] as f64 * fs / n as f64;
        let closest = |hz: f64, edge: &dyn Fn(usize) -> f64| {
            (0..MASK_BANDS).min_by(|a, b| (edge(*a) - hz).abs().total_cmp(&(edge(*b) - hz).abs())).unwrap_or(0)
        };
        let mask_start = closest(model.mask_band_min_hz, &lower_hz);
        let mask_end = closest(model.mask_band_max_hz, &upper_hz).max(mask_start + 1).min(MASK_BANDS);
        Self {
            n,
            at: 0,
            low_history: vec![0.0; n].into_boxed_slice(),
            high_history: vec![0.0; n].into_boxed_slice(),
            re: vec![0.0; n].into_boxed_slice(),
            im: vec![0.0; n].into_boxed_slice(),
            low_magnitude: vec![0.0; n / 2 + 1].into_boxed_slice(),
            scratch_re: vec![0.0; n].into_boxed_slice(),
            scratch_im: vec![0.0; n].into_boxed_slice(),
            fft,
            window: window.into_boxed_slice(),
            pressure_magnitude,
            tweeter_magnitude,
            boundaries,
            band_energy: [0.0; MASK_BANDS],
            mask_start,
            mask_end,
            concentration: 1.0,
            peak_db: 0.0,
            db: 0.0,
            attack: hop_coefficient(model.mask_attack_s, fs),
            release: hop_coefficient(model.mask_release_s, fs),
        }
    }

    fn reset(&mut self) {
        self.at = 0;
        self.low_history.fill(0.0);
        self.high_history.fill(0.0);
        self.re.fill(0.0);
        self.im.fill(0.0);
        self.low_magnitude.fill(0.0);
        self.scratch_re.fill(0.0);
        self.scratch_im.fill(0.0);
        self.band_energy.fill(0.0);
        self.concentration = 1.0;
        self.peak_db = 0.0;
        self.db = 0.0;
    }

    /// Runs one completed 128-frame hop through the dual-real packed SoA FFT
    /// and updates `self.low_magnitude` and `self.db`.
    fn analyze_hop(&mut self) {
        let n = self.n;
        for i in 0..n {
            let w = self.window[i];
            self.re[i] = self.low_history[i] * w;
            self.im[i] = self.high_history[i] * w;
        }
        self.fft.execute_soa(&mut self.re, &mut self.im, &mut self.scratch_re, &mut self.scratch_im, false);
        let half = n / 2;
        let bin_count = half + 1;
        let mut sum = 0.0;
        let mut square_sum = 0.0;

        // Bin 0 (DC).
        let (lm0, hm0) = (libm::fabs(self.re[0]), libm::fabs(self.im[0]));
        self.low_magnitude[0] = lm0;
        let m0 = 2.0 * lm0 * self.pressure_magnitude[0] + 2.0 * hm0 * self.tweeter_magnitude[0];
        let m02 = m0 * m0;
        sum += m0;
        square_sum += m02;
        self.band_energy[0] = m02;
        self.scratch_re[0] = m02;

        // Bins 1..half: unpack both real spectra and compute magnitudes via NEON `vsqrtq_f64`.
        #[cfg(target_arch = "aarch64")]
        // SAFETY: NEON is mandatory on aarch64; `bin + 1 < half` stays within `1..half` and `n - bin - 1 >= half + 1`.
        unsafe {
            use core::arch::aarch64::*;
            let pre = self.re.as_ptr();
            let pim = self.im.as_ptr();
            let p_pres = self.pressure_magnitude.as_ptr();
            let p_tw = self.tweeter_magnitude.as_ptr();
            let p_lm = self.low_magnitude.as_mut_ptr();
            let p_scr = self.scratch_re.as_mut_ptr();
            let v_half = vdupq_n_f64(0.5);
            let v_two = vdupq_n_f64(2.0);
            let mut bin = 1usize;
            while bin + 1 < half {
                let zkr = vld1q_f64(pre.add(bin));
                let zki = vld1q_f64(pim.add(bin));
                // Load `[n - bin - 1, n - bin]` then reverse to `[n - bin, n - bin - 1]`.
                let mr_raw = vld1q_f64(pre.add(n - bin - 1));
                let mi_raw = vld1q_f64(pim.add(n - bin - 1));
                let zmkr = vextq_f64::<1>(mr_raw, mr_raw);
                let zmki = vextq_f64::<1>(mi_raw, mi_raw);
                let lr = vmulq_f64(v_half, vaddq_f64(zkr, zmkr));
                let li = vmulq_f64(v_half, vsubq_f64(zki, zmki));
                let hr = vmulq_f64(v_half, vaddq_f64(zki, zmki));
                let hi = vmulq_f64(v_half, vsubq_f64(zmkr, zkr));
                let lm = vsqrtq_f64(vaddq_f64(vmulq_f64(lr, lr), vmulq_f64(li, li)));
                let hm = vsqrtq_f64(vaddq_f64(vmulq_f64(hr, hr), vmulq_f64(hi, hi)));
                vst1q_f64(p_lm.add(bin), lm);
                let low = vmulq_f64(vmulq_f64(v_two, lm), vld1q_f64(p_pres.add(bin)));
                let high = vmulq_f64(vmulq_f64(v_two, hm), vld1q_f64(p_tw.add(bin)));
                let mag = vaddq_f64(low, high);
                let mag2 = vmulq_f64(mag, mag);
                vst1q_f64(p_scr.add(bin), mag2);
                let m_a = vgetq_lane_f64::<0>(mag);
                let m_b = vgetq_lane_f64::<1>(mag);
                let m2_a = vgetq_lane_f64::<0>(mag2);
                let m2_b = vgetq_lane_f64::<1>(mag2);
                sum += m_a;
                square_sum += m2_a;
                sum += m_b;
                square_sum += m2_b;
                if bin + 1 < MASK_DIRECT_BANDS {
                    self.band_energy[bin] = m2_a;
                    self.band_energy[bin + 1] = m2_b;
                } else {
                    if bin < MASK_DIRECT_BANDS {
                        self.band_energy[bin] = m2_a;
                    } else if bin < self.band_energy.len() {
                        self.band_energy[bin] = 0.0;
                    }
                    if bin + 1 < MASK_DIRECT_BANDS {
                        self.band_energy[bin + 1] = m2_b;
                    } else if bin + 1 < self.band_energy.len() {
                        self.band_energy[bin + 1] = 0.0;
                    }
                }
                bin += 2;
            }
            while bin < half {
                let (zkr, zki) = (self.re[bin], self.im[bin]);
                let (zmkr, zmki) = (self.re[n - bin], self.im[n - bin]);
                let lr = 0.5 * (zkr + zmkr);
                let li = 0.5 * (zki - zmki);
                let hr = 0.5 * (zki + zmki);
                let hi = 0.5 * (zmkr - zkr);
                let (low_mag, high_mag) = pair_magnitude(lr * lr + li * li, hr * hr + hi * hi);
                self.low_magnitude[bin] = low_mag;
                let magnitude =
                    2.0 * low_mag * self.pressure_magnitude[bin] + 2.0 * high_mag * self.tweeter_magnitude[bin];
                let mag2 = magnitude * magnitude;
                sum += magnitude;
                square_sum += mag2;
                if bin < MASK_DIRECT_BANDS {
                    self.band_energy[bin] = mag2;
                } else if bin < self.band_energy.len() {
                    self.band_energy[bin] = 0.0;
                }
                self.scratch_re[bin] = mag2;
                bin += 1;
            }
        }
        #[cfg(not(target_arch = "aarch64"))]
        for bin in 1..half {
            let (zkr, zki) = (self.re[bin], self.im[bin]);
            let (zmkr, zmki) = (self.re[n - bin], self.im[n - bin]);
            let lr = 0.5 * (zkr + zmkr);
            let li = 0.5 * (zki - zmki);
            let hr = 0.5 * (zki + zmki);
            let hi = 0.5 * (zmkr - zkr);
            let (low_mag, high_mag) = pair_magnitude(lr * lr + li * li, hr * hr + hi * hi);
            self.low_magnitude[bin] = low_mag;
            let magnitude = 2.0 * low_mag * self.pressure_magnitude[bin] + 2.0 * high_mag * self.tweeter_magnitude[bin];
            let mag2 = magnitude * magnitude;
            sum += magnitude;
            square_sum += mag2;
            if bin < MASK_DIRECT_BANDS {
                self.band_energy[bin] = mag2;
            } else if bin < self.band_energy.len() {
                self.band_energy[bin] = 0.0;
            }
            self.scratch_re[bin] = mag2;
        }

        // Bin half (Nyquist).
        let (lmh, hmh) = (libm::fabs(self.re[half]), libm::fabs(self.im[half]));
        self.low_magnitude[half] = lmh;
        let mh = 2.0 * lmh * self.pressure_magnitude[half] + 2.0 * hmh * self.tweeter_magnitude[half];
        let mh2 = mh * mh;
        sum += mh;
        square_sum += mh2;
        if half < MASK_DIRECT_BANDS {
            self.band_energy[half] = mh2;
        } else if half < self.band_energy.len() {
            self.band_energy[half] = 0.0;
        }
        self.scratch_re[half] = mh2;

        let concentration = libm::sqrt(bin_count as f64 * square_sum) / (sum + 1.0e-9);
        self.concentration = 0.1 * self.concentration + 0.9 * concentration;
        for band in MASK_DIRECT_BANDS..MASK_BANDS {
            let start = self.boundaries[band - 1].min(bin_count);
            let end = self.boundaries[band].clamp(start + 1, bin_count);
            self.band_energy[band] = self.scratch_re[start..end].iter().sum::<f64>() / (end - start) as f64;
        }
        let region = &mut self.band_energy[self.mask_start..self.mask_end];
        let region_len = region.len();
        let middle = region_len / 2;
        let (left, mid_ref, _) = region.select_nth_unstable_by(middle, f64::total_cmp);
        let mid_val = *mid_ref;
        let median = if region_len % 2 == 0 {
            let prev = left.iter().copied().max_by(f64::total_cmp).unwrap_or(mid_val);
            0.5 * (prev + mid_val)
        } else {
            mid_val
        };
        let raw_db = 10.0 * libm::log10(libm::fabs(median + 1.0e-30) + 1.0e-20) + 97.0
            - concentration_penalty_db(self.concentration);
        self.peak_db = mask_hold(self.peak_db, raw_db);
        let alpha = if self.peak_db > self.db { self.attack } else { self.release };
        self.db += alpha * (self.peak_db - self.db);
    }

    /// Adds one pre-delay LF/HF frame and returns a new smoothed level at the
    /// end of each 128-frame hop.
    #[inline]
    fn push(&mut self, low: f32, high: f32) -> Option<f64> {
        if self.at == 0 {
            self.low_history.copy_within(SPECTRAL_HOP.., 0);
            self.high_history.copy_within(SPECTRAL_HOP.., 0);
        }
        let history_at = self.n - SPECTRAL_HOP + self.at;
        self.low_history[history_at] = f64::from(finite(low));
        self.high_history[history_at] = f64::from(finite(high));
        self.at += 1;
        if self.at != SPECTRAL_HOP {
            return None;
        }
        self.at = 0;
        self.analyze_hop();
        Some(self.db)
    }

    /// Pushes a complete 128-frame hop when `self.at == 0` and immediately runs
    /// the hop analysis.
    fn push_full_hop(&mut self, low: &[f64; SPECTRAL_HOP], high: &[f64; SPECTRAL_HOP]) {
        debug_assert_eq!(self.at, 0);
        self.low_history.copy_within(SPECTRAL_HOP.., 0);
        self.high_history.copy_within(SPECTRAL_HOP.., 0);
        let tail = self.n - SPECTRAL_HOP;
        self.low_history[tail..].copy_from_slice(low);
        self.high_history[tail..].copy_from_slice(high);
        self.analyze_hop();
    }
}

/// A concentrated (tonal) spectrum earns less masking credit than a flat one:
/// no penalty at concentration 1, 12 dB at 4 and above.
#[cfg(not(feature = "lowflow-conservative"))]
fn concentration_penalty_db(concentration: f64) -> f64 {
    4.0 * (concentration.clamp(1.0, 4.0) - 1.0)
}

/// Two-sided hold of the mask level: a rise of more than 3 dB is taken as is;
/// a fall of more than 12 dB re-anchors the hold 12 dB above the new level,
/// from which the release smoothing then decays.
#[cfg(not(feature = "lowflow-conservative"))]
fn mask_hold(held: f64, level: f64) -> f64 {
    if level > held + 3.0 {
        level
    } else if level + 12.0 < held {
        level + 12.0
    } else {
        held
    }
}

#[cfg(not(feature = "lowflow-conservative"))]
#[inline(always)]
fn pair_magnitude(a2: f64, b2: f64) -> (f64, f64) {
    #[cfg(target_arch = "aarch64")]
    // SAFETY: NEON `vsqrtq_f64` is IEEE-754 exact and mandatory on aarch64.
    unsafe {
        use core::arch::aarch64::*;
        let v = vsqrtq_f64(vld1q_f64([a2, b2].as_ptr()));
        (vgetq_lane_f64::<0>(v), vgetq_lane_f64::<1>(v))
    }
    #[cfg(not(target_arch = "aarch64"))]
    {
        (libm::sqrt(a2), libm::sqrt(b2))
    }
}

#[cfg(not(feature = "lowflow-conservative"))]
fn response_magnitude(taps: &[f64], n: usize, gain: f64, fft: &FftPlan) -> Box<[f64]> {
    let mut re = vec![0.0; n];
    let mut im = vec![0.0; n];
    for (dst, tap) in re.iter_mut().zip(taps) {
        *dst = *tap;
    }
    let mut scr_re = vec![0.0; n];
    let mut scr_im = vec![0.0; n];
    fft.execute_soa(&mut re, &mut im, &mut scr_re, &mut scr_im, false);
    (0..n / 2 + 1).map(|k| libm::sqrt(re[k] * re[k] + im[k] * im[k]) * gain).collect::<Vec<_>>().into_boxed_slice()
}

#[cfg(not(feature = "lowflow-conservative"))]
fn response_magnitude_at(ir: &[f64], n: usize, gain: f64, fs: f64, fft: &FftPlan) -> Box<[f64]> {
    if fs == MASK_REFERENCE_FS {
        return response_magnitude(ir, n, gain, fft);
    }
    let ref_n = RESPONSE_TAPS.max(n).next_power_of_two();
    let ref_fft = FftPlan::new(ref_n);
    let ref_mag = response_magnitude(ir, ref_n, gain, &ref_fft);
    let ref_bins = ref_n / 2;
    let mut out = vec![0.0; n / 2 + 1];
    for (k, slot) in out.iter_mut().enumerate() {
        let hz = k as f64 * fs / n as f64;
        if hz >= MASK_REFERENCE_FS * 0.5 {
            *slot = 0.0;
            continue;
        }
        let pos = hz * ref_n as f64 / MASK_REFERENCE_FS;
        let lo = (libm::floor(pos) as usize).min(ref_bins);
        let hi = (lo + 1).min(ref_bins);
        let frac = (pos - lo as f64).clamp(0.0, 1.0);
        *slot = ref_mag[lo] + frac * (ref_mag[hi] - ref_mag[lo]);
    }
    out.into_boxed_slice()
}

#[cfg(not(feature = "lowflow-conservative"))]
fn mask_boundaries(n: usize, fs: f64) -> [usize; MASK_BANDS] {
    let mut centres = [0.0; MASK_BANDS];
    for (index, centre) in centres.iter_mut().enumerate() {
        *centre = bark_hz(index as f64 * 0.25) * n as f64 / fs;
    }
    let mut cumulative = [0; MASK_BANDS];
    cumulative[0] = (libm::round(centres[0]) as usize).max(1);
    for index in 1..MASK_BANDS {
        let width = (libm::round(centres[index] - centres[index - 1]) as usize).max(1);
        cumulative[index] = cumulative[index - 1] + width;
    }
    let mut provisional = [0; MASK_BANDS];
    provisional[0] = 1;
    for index in 1..MASK_BANDS {
        provisional[index] = (cumulative[index - 1] + 1).max(libm::round(centres[index]) as usize);
    }
    let mut widths = [0; MASK_BANDS - 1];
    for (index, width) in widths.iter_mut().enumerate() {
        *width = provisional[index + 1] - provisional[index];
    }
    widths.sort_unstable();
    let mut boundaries = [0; MASK_BANDS];
    boundaries[0] = 1;
    for index in 1..MASK_BANDS {
        boundaries[index] = boundaries[index - 1] + widths[index - 1];
    }
    boundaries
}

#[cfg(not(feature = "lowflow-conservative"))]
fn bark_hz(bark: f64) -> f64 {
    let adjusted = if bark < 2.0 {
        (bark - 0.3) / 0.85
    } else if bark > 20.1 {
        (bark + 4.422) / 1.22
    } else {
        bark
    };
    1960.0 * (adjusted + 0.53) / (26.28 - adjusted)
}

/// Fixed-hop frequency-selective gain application. Construction allocates all
/// scratch; [`Spectral::prepare_hop`] and [`Spectral::render_hop`] are
/// allocation-free.
///
/// Each hop transforms the newest `n` low-lane frames through the square-root
/// Hann analysis window that is also the overlap-add synthesis window. The
/// water-fill cap is found on the mask detector's Hann-window magnitudes of
/// the velocity-filtered low lane, and the resulting per-bin gains scale the
/// analysis spectrum. The Hann window confines a steady tone to its own and
/// the two neighbouring bins, so tones outside the affected interval do not
/// leak into the capped bins.
#[cfg(not(feature = "lowflow-conservative"))]
struct Spectral {
    n: usize,
    min_bin: usize,
    max_bin: usize,
    history: Box<[f64]>,
    overlap: Box<[f64]>,
    window: Box<[f64]>,
    /// Positive-frequency spectrum (`n / 2 + 1` bins), split-complex.
    bins_re: Box<[f64]>,
    bins_im: Box<[f64]>,
    detector_magnitude: Box<[f64]>,
    /// Length-`n / 2` split-complex work buffers for real-to-complex / complex-to-real FFT.
    pack_re: Box<[f64]>,
    pack_im: Box<[f64]>,
    scr_re: Box<[f64]>,
    scr_im: Box<[f64]>,
    half_fft: FftPlan,
    gains: Box<[f64]>,
    target: f64,
    release: f64,
}

#[cfg(not(feature = "lowflow-conservative"))]
impl Spectral {
    fn new(model: &Model, fs: f64, latency: usize) -> Self {
        let n = latency.saturating_add(SPECTRAL_HOP).clamp(2 * SPECTRAL_HOP, 4 * SPECTRAL_HOP);
        let mut window = vec![0.0; n];
        for (i, value) in window.iter_mut().enumerate() {
            let phase = 2.0 * core::f64::consts::PI * i as f64 / n as f64;
            let hann = 0.5 - 0.5 * libm::cos(phase);
            *value = libm::sqrt((hann * SPECTRAL_HOP as f64 / n as f64).max(0.0));
        }
        let min_bin = libm::round(model.min_frequency_hz * n as f64 / fs) as usize;
        let max_bin = libm::round(model.max_frequency_hz * n as f64 / fs) as usize;
        let half = n / 2;
        let bin_count = half + 1;
        Self {
            n,
            min_bin: min_bin.min(bin_count - 1),
            max_bin: max_bin.clamp(1, bin_count),
            history: vec![0.0; n].into_boxed_slice(),
            overlap: vec![0.0; n].into_boxed_slice(),
            window: window.into_boxed_slice(),
            bins_re: vec![0.0; bin_count].into_boxed_slice(),
            bins_im: vec![0.0; bin_count].into_boxed_slice(),
            detector_magnitude: vec![0.0; bin_count].into_boxed_slice(),
            pack_re: vec![0.0; half].into_boxed_slice(),
            pack_im: vec![0.0; half].into_boxed_slice(),
            scr_re: vec![0.0; half].into_boxed_slice(),
            scr_im: vec![0.0; half].into_boxed_slice(),
            half_fft: FftPlan::new(half),
            gains: vec![1.0; bin_count].into_boxed_slice(),
            target: 1.0,
            release: hop_coefficient(model.release_s, fs),
        }
    }

    fn reset(&mut self) {
        self.history.fill(0.0);
        self.overlap.fill(0.0);
        self.bins_re.fill(0.0);
        self.bins_im.fill(0.0);
        self.detector_magnitude.fill(0.0);
        self.pack_re.fill(0.0);
        self.pack_im.fill(0.0);
        self.scr_re.fill(0.0);
        self.scr_im.fill(0.0);
        self.gains.fill(1.0);
        self.target = 1.0;
    }

    fn set_target(&mut self, target: f64) {
        self.target = target.clamp(0.0, 1.0);
    }

    /// Takes the water-fill detector magnitudes for the current hop.
    fn set_detector(&mut self, magnitude: &[f64]) {
        self.detector_magnitude.copy_from_slice(&magnitude[..self.detector_magnitude.len()]);
    }

    /// Shifts one completed low-lane hop into the analysis history and
    /// transforms it through the analysis window.
    fn prepare_hop(&mut self, low: &[f32]) {
        debug_assert_eq!(low.len(), SPECTRAL_HOP);
        self.history.copy_within(SPECTRAL_HOP.., 0);
        let tail = self.n - SPECTRAL_HOP;
        for (dst, src) in self.history[tail..].iter_mut().zip(low.iter()) {
            *dst = f64::from(finite(*src));
        }
        let half = self.n / 2;
        #[cfg(target_arch = "aarch64")]
        // SAFETY: NEON is mandatory on aarch64; `half` is even, `history`/`window` have length `2 * half`.
        unsafe {
            use core::arch::aarch64::*;
            let ph = self.history.as_ptr();
            let pw = self.window.as_ptr();
            let pr = self.pack_re.as_mut_ptr();
            let pi = self.pack_im.as_mut_ptr();
            let mut k = 0;
            while k + 2 <= half {
                let h = vld2q_f64(ph.add(2 * k));
                let w = vld2q_f64(pw.add(2 * k));
                vst1q_f64(pr.add(k), vmulq_f64(h.0, w.0));
                vst1q_f64(pi.add(k), vmulq_f64(h.1, w.1));
                k += 2;
            }
        }
        #[cfg(not(target_arch = "aarch64"))]
        for k in 0..half {
            self.pack_re[k] = self.history[2 * k] * self.window[2 * k];
            self.pack_im[k] = self.history[2 * k + 1] * self.window[2 * k + 1];
        }
        self.half_fft.forward_real_soa(
            &mut self.pack_re,
            &mut self.pack_im,
            &mut self.scr_re,
            &mut self.scr_im,
            &mut self.bins_re,
            &mut self.bins_im,
        );
    }

    fn render_hop(&mut self, io: &mut [f32]) {
        debug_assert_eq!(io.len(), SPECTRAL_HOP);
        for k in 0..self.gains.len() {
            let g = self.gains[k];
            self.bins_re[k] *= g;
            self.bins_im[k] *= g;
        }
        self.half_fft.inverse_real_soa(
            &self.bins_re,
            &self.bins_im,
            &mut self.pack_re,
            &mut self.pack_im,
            &mut self.scr_re,
            &mut self.scr_im,
        );
        let half = self.n / 2;
        #[cfg(target_arch = "aarch64")]
        // SAFETY: NEON is mandatory on aarch64; `half` is even, `overlap`/`window` have length `2 * half`.
        unsafe {
            use core::arch::aarch64::*;
            let po = self.overlap.as_mut_ptr();
            let pw = self.window.as_ptr();
            let pr = self.pack_re.as_ptr();
            let pi = self.pack_im.as_ptr();
            let v2 = vdupq_n_f64(2.0);
            let mut k = 0;
            while k + 2 <= half {
                let ov = vld2q_f64(po.add(2 * k));
                let w = vld2q_f64(pw.add(2 * k));
                let r = vld1q_f64(pr.add(k));
                let im = vld1q_f64(pi.add(k));
                let n0 = vaddq_f64(ov.0, vmulq_f64(vmulq_f64(v2, w.0), r));
                let n1 = vaddq_f64(ov.1, vmulq_f64(vmulq_f64(v2, w.1), im));
                vst2q_f64(po.add(2 * k), float64x2x2_t(n0, n1));
                k += 2;
            }
        }
        #[cfg(not(target_arch = "aarch64"))]
        for k in 0..half {
            self.overlap[2 * k] += 2.0 * self.window[2 * k] * self.pack_re[k];
            self.overlap[2 * k + 1] += 2.0 * self.window[2 * k + 1] * self.pack_im[k];
        }
        for (dst, value) in io.iter_mut().zip(&self.overlap[..SPECTRAL_HOP]) {
            *dst = if value.is_finite() { *value as f32 } else { 0.0 };
        }
        self.overlap.copy_within(SPECTRAL_HOP.., 0);
        self.overlap[self.n - SPECTRAL_HOP..].fill(0.0);
        self.target = 1.0;
    }

    /// Water-fill on the detector magnitudes `a[k]` of the affected bins: a
    /// cap `C` with `rms(min(a, C)) ~= target * rms(a)`, then per bin
    /// `min(C / a, 1)`, with immediate attack and the saved per-bin release.
    fn update_gains(&mut self) {
        let start = self.min_bin.min(self.gains.len());
        let end = self.max_bin.max(start).min(self.gains.len());
        let cap = if self.target < 1.0 && start < end {
            waterfill_cap(&self.detector_magnitude[start..end], self.target)
        } else {
            f64::INFINITY
        };
        for (bin, gain) in self.gains.iter_mut().enumerate() {
            let target = if (start..end).contains(&bin) && cap.is_finite() {
                let magnitude = self.detector_magnitude[bin];
                if magnitude > 0.0 {
                    (cap / magnitude).clamp(0.0, 1.0)
                } else {
                    1.0
                }
            } else {
                1.0
            };
            let released = *gain + self.release * (target - *gain);
            *gain = target.min(released).clamp(0.0, 1.0);
        }
    }
}

#[cfg(all(test, not(feature = "lowflow-conservative")))]
fn transform(values: &mut [Complex], _scratch: &mut [Complex], _twiddles: &[Complex], inverse: bool) {
    let n = values.len();
    let plan = FftPlan::new(n);
    let mut re: Vec<f64> = values.iter().map(|c| c.re).collect();
    let mut im: Vec<f64> = values.iter().map(|c| c.im).collect();
    let mut scr_re = vec![0.0; n];
    let mut scr_im = vec![0.0; n];
    plan.execute_soa(&mut re, &mut im, &mut scr_re, &mut scr_im, inverse);
    for (dst, (&r, &i)) in values.iter_mut().zip(re.iter().zip(im.iter())) {
        *dst = Complex { re: r, im: i };
    }
}

pub struct Run {
    channels: usize,
    models: usize,
    link_masks: bool,
    params: [Model; MAX_MODELS],
    state: Box<[State]>,
    line: Box<[f32]>,
    line_at: usize,
    latency_frames: usize,
    #[cfg(not(feature = "lowflow-conservative"))]
    conservative_fallback: bool,
    volume_db: f64,
}

impl Run {
    pub fn new(params: &Params, fs: f64, channels: usize) -> Self {
        let fs = if fs.is_finite() { fs.clamp(8_000.0, MAX_FS) } else { 48_000.0 };
        let channels = channels.clamp(1, MAX_CHANNELS);
        let models = params.model_count.min(channels / 2).min(MAX_MODELS);
        let mut state = Vec::with_capacity(models);
        for m in &params.models[..models] {
            #[cfg(feature = "lowflow-conservative")]
            let electrical_damping = m.bl * m.bl / m.reb;
            #[cfg(feature = "lowflow-conservative")]
            let force = m.bl / m.reb * m.analog_gain;
            state.push(State {
                #[cfg(feature = "lowflow-conservative")]
                mask_hp: Biquad::butterworth(fs, m.mask_band_min_hz, true),
                #[cfg(feature = "lowflow-conservative")]
                mask_lp: Biquad::butterworth(fs, m.mask_band_max_hz, false),
                #[cfg(feature = "lowflow-conservative")]
                mask_hp2: Biquad::butterworth(fs, m.mask_band_min_hz, true),
                #[cfg(feature = "lowflow-conservative")]
                mask_lp2: Biquad::butterworth(fs, m.mask_band_max_hz, false),
                #[cfg(feature = "lowflow-conservative")]
                cone: Biquad::velocity(fs, m.mms, m.rms + electrical_damping, m.kms, force),
                #[cfg(feature = "lowflow-conservative")]
                front: Biquad::velocity(
                    fs,
                    m.mms_front_port,
                    m.rms_front_port + electrical_damping,
                    m.kms_front_port,
                    force,
                ),
                #[cfg(not(feature = "lowflow-conservative"))]
                velocity: VelocityCascade::new(m, fs),
                #[cfg(feature = "lowflow-conservative")]
                pressure_taps: m.pressure_response.to_vec().into_boxed_slice(),
                #[cfg(feature = "lowflow-conservative")]
                tweeter_taps: m.tweeter_response.to_vec().into_boxed_slice(),
                #[cfg(feature = "lowflow-conservative")]
                woofer_history: vec![0.0; RESPONSE_TAPS].into_boxed_slice(),
                #[cfg(feature = "lowflow-conservative")]
                tweeter_history: vec![0.0; RESPONSE_TAPS].into_boxed_slice(),
                #[cfg(feature = "lowflow-conservative")]
                history_at: 0,
                #[cfg(feature = "lowflow-conservative")]
                mask_energy: 0.0,
                #[cfg(feature = "lowflow-conservative")]
                mask_attack: coefficient(m.mask_attack_s, fs),
                #[cfg(feature = "lowflow-conservative")]
                mask_release: coefficient(m.mask_release_s, fs),
                #[cfg(feature = "lowflow-conservative")]
                gain: 1.0,
                #[cfg(feature = "lowflow-conservative")]
                gain_release: gain_release_coefficient(m.release_s, fs),
                floor: 1.0,
                #[cfg(feature = "lowflow-conservative")]
                conservative_floor: 1.0,
                #[cfg(not(feature = "lowflow-conservative"))]
                velocity_block_energy: 0.0,
                #[cfg(not(feature = "lowflow-conservative"))]
                velocity_block_frames: 0,
                #[cfg(not(feature = "lowflow-conservative"))]
                hop_velocity: 0.0,
                #[cfg(not(feature = "lowflow-conservative"))]
                velocity_history: [0.0; 2],
                #[cfg(not(feature = "lowflow-conservative"))]
                mask: MaskDetector::new(m, fs, params.latency_frames),
                #[cfg(not(feature = "lowflow-conservative"))]
                mask_output_db: 0.0,
                #[cfg(not(feature = "lowflow-conservative"))]
                spectral: Spectral::new(m, fs, params.latency_frames),
            });
        }
        let mut run = Self {
            channels,
            models,
            link_masks: params.link_channel_energies,
            params: params.models,
            state: state.into_boxed_slice(),
            line: vec![0.0; channels * params.latency_frames].into_boxed_slice(),
            line_at: 0,
            latency_frames: params.latency_frames,
            #[cfg(not(feature = "lowflow-conservative"))]
            conservative_fallback: params.conservative_fallback,
            volume_db: 0.0,
        };
        run.set_volume(0.0);
        run
    }

    /// Sets graph `mvol`/parameter 4 in dB without allocation or locking.
    pub fn set_volume(&mut self, db: f64) {
        self.volume_db = if db.is_finite() { db.clamp(-100.0, 0.0) } else { -100.0 };
        for (state, model) in self.state.iter_mut().zip(self.params.iter()) {
            let t = ((self.volume_db - model.mid_level_db) / -model.mid_level_db).clamp(0.0, 1.0);
            let attenuation = model.mid_attenuation_db + t * (model.max_attenuation_db - model.mid_attenuation_db);
            state.floor = db_gain(-attenuation);
            #[cfg(feature = "lowflow-conservative")]
            {
                state.conservative_floor = db_gain(-(attenuation + CONSERVATIVE_GUARD_DB));
            }
        }
    }

    pub fn reset(&mut self) {
        self.line.fill(0.0);
        self.line_at = 0;
        for state in self.state.iter_mut() {
            #[cfg(feature = "lowflow-conservative")]
            state.cone.reset();
            #[cfg(feature = "lowflow-conservative")]
            state.front.reset();
            #[cfg(feature = "lowflow-conservative")]
            {
                state.mask_hp.reset();
                state.mask_lp.reset();
                state.mask_hp2.reset();
                state.mask_lp2.reset();
                state.woofer_history.fill(0.0);
                state.tweeter_history.fill(0.0);
                state.history_at = 0;
                state.mask_energy = 0.0;
            }
            #[cfg(feature = "lowflow-conservative")]
            {
                state.gain = 1.0;
            }
            #[cfg(not(feature = "lowflow-conservative"))]
            {
                state.velocity.reset();
                state.velocity_block_energy = 0.0;
                state.velocity_block_frames = 0;
                state.hop_velocity = 0.0;
                state.velocity_history = [0.0; 2];
                state.mask.reset();
                state.mask_output_db = 0.0;
                state.spectral.reset();
            }
        }
    }

    pub fn latency(&self) -> usize {
        self.latency_frames
    }

    /// Offline diagnostics: the linked mask level (dB) and newest completed
    /// hop velocity of one model, as of the last processed hop.
    #[doc(hidden)]
    pub fn probe(&self, model: usize) -> [f64; 2] {
        #[cfg(not(feature = "lowflow-conservative"))]
        {
            self.state.get(model).map_or([0.0; 2], |state| [state.mask_output_db, state.velocity_history[0]])
        }
        #[cfg(feature = "lowflow-conservative")]
        {
            let _ = model;
            [0.0; 2]
        }
    }

    #[allow(clippy::needless_range_loop)] // one frame across planar buffers
    #[cfg(feature = "lowflow-conservative")]
    pub fn process(&mut self, bufs: &mut [&mut [f32]], frames: usize) {
        let channels = self.channels.min(bufs.len());
        let frames = bufs[..channels].iter().fold(frames, |n, b| n.min(b.len()));
        for frame in 0..frames {
            let mut energies = [0.0; MAX_MODELS];
            #[cfg(not(feature = "lowflow-conservative"))]
            let mut velocities = [0.0; MAX_MODELS];
            // The conservative law never reads the detector. In that build,
            // do not run its masking FIRs or advance its unobservable state.
            // This is a compile-time choice; a running instance cannot switch
            // back to the detector law and observe a different history.
            if !CONSERVATIVE {
                for c in 0..self.models {
                    let woofer = f64::from(finite(bufs[c][frame]));
                    let tweeter = f64::from(finite(bufs[c + self.models][frame]));
                    let state = &mut self.state[c];
                    state.woofer_history[state.history_at] = woofer;
                    state.tweeter_history[state.history_at] = tweeter;
                    let pressure = fir(&state.pressure_taps, &state.woofer_history, state.history_at)
                        * self.params[c].analog_gain
                        + fir(&state.tweeter_taps, &state.tweeter_history, state.history_at)
                            * self.params[c].tweeter_gain;
                    state.history_at = (state.history_at + 1) % RESPONSE_TAPS;
                    let mask_band =
                        state.mask_lp2.run(state.mask_lp.run(state.mask_hp2.run(state.mask_hp.run(pressure))));
                    energies[c] = mask_band * mask_band;
                    #[cfg(not(feature = "lowflow-conservative"))]
                    {
                        let band = state.detector_lp.run(state.detector_hp.run(woofer));
                        let velocity = state.cone.run(band) + state.front.run(band);
                        velocities[c] = state.velocity_scale * libm::fabs(velocity);
                    }
                }
                if self.link_masks && self.models > 1 {
                    let total: f64 = energies[..self.models].iter().sum();
                    energies[..self.models].fill(total);
                }
            }
            for c in 0..self.models {
                let model = &self.params[c];
                let state = &mut self.state[c];
                if !CONSERVATIVE {
                    let alpha = if energies[c] > state.mask_energy { state.mask_attack } else { state.mask_release };
                    state.mask_energy += alpha * (energies[c] - state.mask_energy);
                }
                #[cfg(not(feature = "lowflow-conservative"))]
                let limit = {
                    let energy_db = 10.0 * libm::log10(state.mask_energy.max(1.0e-30));
                    velocity_limit(model, energy_db)
                };
                #[cfg(feature = "lowflow-conservative")]
                let target = if !model.enabled {
                    1.0
                } else if model.mute {
                    0.0
                } else {
                    state.conservative_floor
                };
                #[cfg(not(feature = "lowflow-conservative"))]
                let target = if !model.enabled {
                    1.0
                } else if model.mute {
                    0.0
                } else if velocities[c] > limit {
                    (limit / velocities[c]).max(state.floor)
                } else {
                    1.0
                };
                if target < state.gain {
                    state.gain = target;
                } else {
                    state.gain += state.gain_release * (target - state.gain);
                }
            }
            for c in 0..channels {
                let slot = c * self.latency_frames + self.line_at;
                let delayed = self.line[slot];
                self.line[slot] = finite(bufs[c][frame]);
                bufs[c][frame] =
                    if c < self.models { (f64::from(delayed) * self.state[c].gain) as f32 } else { delayed };
            }
            self.line_at = (self.line_at + 1) % self.latency_frames;
        }
    }

    #[allow(clippy::needless_range_loop)] // one frame across planar buffers
    #[cfg(not(feature = "lowflow-conservative"))]
    pub fn process(&mut self, bufs: &mut [&mut [f32]], frames: usize) {
        let channels = self.channels.min(bufs.len());
        let frames = bufs[..channels].iter().fold(frames, |n, b| n.min(b.len()));
        let mut chunk_at = 0;
        while chunk_at < frames {
            let chunk_frames = SPECTRAL_HOP.min(frames - chunk_at);
            let full_hop = chunk_frames == SPECTRAL_HOP;
            let aligned_fast = full_hop
                && !self.conservative_fallback
                && self.latency_frames >= SPECTRAL_HOP
                && self.state[..self.models].iter().all(|s| s.mask.at == 0 && s.velocity_block_frames == 0);
            if aligned_fast {
                let mut low_hop = [0.0f64; SPECTRAL_HOP];
                let mut high_hop = [0.0f64; SPECTRAL_HOP];
                for c in 0..self.models {
                    let state = &mut self.state[c];
                    let woofer = &bufs[c][chunk_at..chunk_at + SPECTRAL_HOP];
                    let has_tweeter = c + self.models < channels;
                    let tweeter: &[f32] =
                        if has_tweeter { &bufs[c + self.models][chunk_at..chunk_at + SPECTRAL_HOP] } else { &[] };
                    let ig = state.velocity.input_gain;
                    let s0 = state.velocity.sections[0];
                    let s1 = state.velocity.sections[1];
                    let (mut z01, mut z02) = (s0.z1, s0.z2);
                    let (mut z11, mut z12) = (s1.z1, s1.z2);
                    let mut hop_vel = state.hop_velocity;
                    for blk in 0..(SPECTRAL_HOP / 8) {
                        let base = blk * 8;
                        let mut energy = 0.0f64;
                        for k in 0..8 {
                            let i = base + k;
                            let w = finite(woofer[i]);
                            let t = if has_tweeter { finite(tweeter[i]) } else { 0.0 };
                            let x0 = w * ig;
                            let y0_raw = s0.b0 * x0 + z01;
                            z01 = s0.b1 * x0 - s0.a1 * y0_raw + z02;
                            z02 = s0.b2 * x0 - s0.a2 * y0_raw;
                            let y0 = if y0_raw.is_finite() { y0_raw } else { 0.0 };
                            let y1_raw = s1.b0 * y0 + z11;
                            z11 = s1.b1 * y0 - s1.a1 * y1_raw + z12;
                            z12 = s1.b2 * y0 - s1.a2 * y1_raw;
                            let vel = if y1_raw.is_finite() { y1_raw } else { 0.0 };
                            let vel_d = f64::from(vel);
                            low_hop[i] = vel_d;
                            high_hop[i] = f64::from(t);
                            energy += vel_d * vel_d;
                        }
                        let rms = libm::sqrt(energy / 8.0);
                        hop_vel = hop_vel.max(rms);
                    }
                    state.velocity.sections[0].z1 = z01;
                    state.velocity.sections[0].z2 = z02;
                    state.velocity.sections[1].z1 = z11;
                    state.velocity.sections[1].z2 = z12;
                    state.hop_velocity = hop_vel;
                    state.mask.push_full_hop(&low_hop, &high_hop);
                }
                if self.link_masks && self.models > 1 {
                    let linked = self.state[..self.models].iter().map(|state| state.mask.db).fold(0.0_f64, f64::max);
                    for state in &mut self.state[..self.models] {
                        state.mask_output_db = linked;
                    }
                } else {
                    for state in &mut self.state[..self.models] {
                        state.mask_output_db = state.mask.db.max(0.0);
                    }
                }
                // Advance delay line for all channels in 1 or 2 contiguous slices.
                let lat = self.latency_frames;
                let line_at = self.line_at;
                let first = SPECTRAL_HOP.min(lat - line_at);
                let second = SPECTRAL_HOP - first;
                for c in 0..channels {
                    let base = c * lat;
                    let io = &mut bufs[c][chunk_at..chunk_at + SPECTRAL_HOP];
                    if c >= self.models {
                        let mut tmp = [0.0f32; SPECTRAL_HOP];
                        for (dst, &src) in tmp.iter_mut().zip(io.iter()) {
                            *dst = finite(src);
                        }
                        io[..first].copy_from_slice(&self.line[base + line_at..base + line_at + first]);
                        self.line[base + line_at..base + line_at + first].copy_from_slice(&tmp[..first]);
                        if second > 0 {
                            io[first..].copy_from_slice(&self.line[base..base + second]);
                            self.line[base..base + second].copy_from_slice(&tmp[first..]);
                        }
                    } else {
                        // LF lanes keep `io` intact for `spectral.prepare_hop`; only update delay ring.
                        for (dst, &src) in
                            self.line[base + line_at..base + line_at + first].iter_mut().zip(&io[..first])
                        {
                            *dst = finite(src);
                        }
                        if second > 0 {
                            for (dst, &src) in self.line[base..base + second].iter_mut().zip(&io[first..]) {
                                *dst = finite(src);
                            }
                        }
                    }
                }
                self.line_at = (line_at + SPECTRAL_HOP) % lat;
            } else {
                for frame in chunk_at..chunk_at + chunk_frames {
                    for c in 0..self.models {
                        let woofer_sample = finite(bufs[c][frame]);
                        let tweeter_sample =
                            if c + self.models < channels { finite(bufs[c + self.models][frame]) } else { 0.0 };
                        let state = &mut self.state[c];
                        let velocity = state.velocity.run(woofer_sample);
                        state.mask.push(velocity, tweeter_sample);
                        let velocity = f64::from(velocity);
                        state.velocity_block_energy += velocity * velocity;
                        state.velocity_block_frames += 1;
                        // The physical detector reports the largest 8-frame RMS
                        // in each spectral hop, preserving the signed cone/front
                        // cancellation before energy is measured.
                        if state.velocity_block_frames == 8 {
                            let rms = libm::sqrt(state.velocity_block_energy / 8.0);
                            state.hop_velocity = state.hop_velocity.max(rms);
                            state.velocity_block_energy = 0.0;
                            state.velocity_block_frames = 0;
                        }
                    }
                    if self.link_masks && self.models > 1 {
                        let linked =
                            self.state[..self.models].iter().map(|state| state.mask.db).fold(0.0_f64, f64::max);
                        for state in &mut self.state[..self.models] {
                            state.mask_output_db = linked;
                        }
                    } else {
                        for state in &mut self.state[..self.models] {
                            state.mask_output_db = state.mask.db.max(0.0);
                        }
                    }
                    for c in 0..channels {
                        let slot = c * self.latency_frames + self.line_at;
                        let delayed = self.line[slot];
                        self.line[slot] = finite(bufs[c][frame]);
                        if c >= self.models {
                            bufs[c][frame] = delayed;
                        } else if self.conservative_fallback || !full_hop {
                            let fallback = self.state[c].floor * db_gain(-CONSERVATIVE_GUARD_DB);
                            bufs[c][frame] = (f64::from(delayed) * fallback) as f32;
                        }
                    }
                    self.line_at = (self.line_at + 1) % self.latency_frames;
                }
            }
            if full_hop && !self.conservative_fallback {
                for c in 0..self.models {
                    self.state[c].spectral.prepare_hop(&bufs[c][chunk_at..chunk_at + chunk_frames]);
                }
                for c in 0..self.models {
                    let model = &self.params[c];
                    let state = &mut self.state[c];
                    let limit = velocity_limit(model, state.mask_output_db);
                    let target = detector_target(model.enabled, model.mute, state.floor, limit, state.velocity_history);
                    state.spectral.set_target(target);
                    state.spectral.set_detector(&state.mask.low_magnitude);
                    // The mask runtime has already transformed the current
                    // detector hop. Target/water-fill and gain release run
                    // before the current output transform consumes that
                    // released vector.
                    state.spectral.update_gains();
                    // The target controls the frame already in flight, so the
                    // just-completed detector hop becomes history afterwards.
                    state.velocity_history = [state.hop_velocity, state.velocity_history[0]];
                    state.hop_velocity = 0.0;
                    if model.mute {
                        bufs[c][chunk_at..chunk_at + chunk_frames].fill(0.0);
                        state.spectral.reset();
                    } else {
                        state.spectral.render_hop(&mut bufs[c][chunk_at..chunk_at + chunk_frames]);
                    }
                }
            } else {
                for state in self.state.iter_mut() {
                    state.spectral.reset();
                }
            }
            chunk_at += chunk_frames;
        }
    }
}

#[cfg(not(feature = "lowflow-conservative"))]
fn detector_target(enabled: bool, mute: bool, floor: f64, limit: f64, velocity_history: [f64; 2]) -> f64 {
    if !enabled {
        return 1.0;
    }
    if mute {
        return 0.0;
    }
    let velocity = limit.max(velocity_history[0]).max(velocity_history[1]);
    if velocity > 0.0 {
        (limit / velocity).clamp(floor, 1.0)
    } else {
        1.0
    }
}

#[cfg(feature = "lowflow-conservative")]
fn coefficient(seconds: f64, fs: f64) -> f64 {
    if seconds <= 0.0 {
        1.0
    } else {
        1.0 - libm::exp(-1.0 / (seconds * fs))
    }
}
#[cfg(feature = "lowflow-conservative")]
fn gain_release_coefficient(seconds: f64, fs: f64) -> f64 {
    coefficient(seconds, fs)
}
/// The water-fill cap search: regula falsi on `rms(min(a, C)) - target *
/// rms(a)` from the bracket `[0, max(a)]`, stopping at the first iterate whose
/// clipped-to-reference RMS ratio is within 0.01 of the target. The stop is
/// part of the law: the cap is not refined further.
#[cfg(not(feature = "lowflow-conservative"))]
fn waterfill_cap(magnitude: &[f64], target: f64) -> f64 {
    const RATIO_TOLERANCE: f64 = 0.01;
    const MAX_STEPS: usize = 64;
    let count = magnitude.len() as f64;
    let reference = libm::sqrt(magnitude.iter().map(|a| a * a).sum::<f64>() / count);
    let wanted = target * reference;
    if wanted.is_nan() || wanted <= 0.0 {
        return f64::INFINITY;
    }
    let clipped_rms = |cap: f64| libm::sqrt(magnitude.iter().map(|a| a.min(cap) * a.min(cap)).sum::<f64>() / count);
    let (mut lo, mut hi) = (0.0, magnitude.iter().copied().fold(0.0_f64, f64::max));
    let (mut below, mut above) = (-wanted, reference - wanted);
    let mut step = 0;
    loop {
        let cap = lo + (hi - lo) * -below / (above - below);
        let error = clipped_rms(cap) - wanted;
        step += 1;
        if libm::fabs(error) < RATIO_TOLERANCE * reference || step == MAX_STEPS {
            return cap;
        }
        if error > 0.0 {
            hi = cap;
            above = error;
        } else {
            lo = cap;
            below = error;
        }
    }
}

#[cfg(not(feature = "lowflow-conservative"))]
fn hop_coefficient(seconds: f64, fs: f64) -> f64 {
    if seconds <= 0.0 {
        1.0
    } else {
        1.0 - libm::exp(-(SPECTRAL_HOP as f64) / (seconds * fs))
    }
}
#[cfg(feature = "lowflow-conservative")]
fn fir(taps: &[f64], history: &[f64], newest: usize) -> f64 {
    let mut sum = 0.0;
    let mut at = newest;
    for tap in taps {
        sum += *tap * history[at];
        at = if at == 0 { history.len() - 1 } else { at - 1 };
    }
    sum
}
#[cfg(not(feature = "lowflow-conservative"))]
fn velocity_limit(m: &Model, energy_db: f64) -> f64 {
    let energy = energy_db as f32;
    let min_mask = m.min_mask_energy_db as f32;
    let mid_mask = m.mid_mask_energy_db as f32;
    let high_mask = m.high_mask_energy_db as f32;
    let max_mask = m.max_mask_energy_db as f32;
    let min_velocity = m.min_velocity as f32;
    let mid_velocity = m.mid_velocity as f32;
    let high_velocity = m.high_velocity as f32;
    if energy <= min_mask {
        return f64::from(min_velocity);
    }
    if energy < mid_mask {
        let slope = (mid_velocity - min_velocity) / (mid_mask - min_mask);
        return f64::from(libm::fmaf(slope, energy - min_mask, min_velocity));
    }
    if energy < high_mask {
        let slope = (high_velocity - mid_velocity) / (high_mask - mid_mask);
        return f64::from(libm::fmaf(slope, energy - mid_mask, mid_velocity));
    }
    // The final segment reaches the fixed fourth velocity knot at the saved
    // maximum mask energy. It is a line, not a clamp: still-higher mask
    // levels continue to raise the allowed velocity.
    if max_mask > high_mask {
        let slope = (MAX_MASK_VELOCITY - high_velocity) / (max_mask - high_mask);
        f64::from(libm::fmaf(slope, energy - high_mask, high_velocity))
    } else {
        f64::from(high_velocity)
    }
}
fn finite(x: f32) -> f32 {
    if x.is_finite() {
        x
    } else {
        0.0
    }
}
fn db_gain(db: f64) -> f64 {
    libm::pow(10.0, db / 20.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec::Vec;

    fn synthetic() -> Params {
        let mut models = [Model::default(); MAX_MODELS];
        for model in &mut models[..2] {
            *model = Model {
                bl: 1.2,
                kms: 6_000.0,
                kms_front_port: 70_000.0,
                mms: 0.001,
                mms_front_port: 0.0008,
                reb: 4.0,
                rms: 1.0,
                rms_front_port: 3.0,
                analog_gain: 8.0,
                tweeter_gain: 8.0,
                mask_band_min_hz: 4_000.0,
                mask_band_max_hz: 14_000.0,
                min_velocity: 0.04,
                min_mask_energy_db: -10.0,
                mid_velocity: 0.08,
                mid_mask_energy_db: 10.0,
                high_velocity: 0.16,
                high_mask_energy_db: 30.0,
                max_mask_energy_db: 40.0,
                mask_attack_s: 0.0,
                mask_release_s: 0.05,
                max_attenuation_db: 12.0,
                release_s: 0.05,
                min_frequency_hz: 300.0,
                max_frequency_hz: 2_500.0,
                mid_attenuation_db: 0.0,
                mid_level_db: -30.0,
                enabled: true,
                mute: false,
                pressure_response: {
                    let mut x = [0.0; RESPONSE_TAPS];
                    x[0] = 1.0;
                    x
                },
                tweeter_response: {
                    let mut x = [0.0; RESPONSE_TAPS];
                    x[0] = 0.02;
                    x
                },
            };
        }
        Params {
            model_count: 2,
            link_channel_energies: true,
            latency_frames: LATENCY_FRAMES,
            conservative_fallback: false,
            models,
        }
    }

    fn sine(hz: f64, amp: f32, n: usize) -> Vec<f32> {
        (0..n).map(|i| amp * libm::sin(2.0 * core::f64::consts::PI * hz * i as f64 / 48_000.0) as f32).collect()
    }

    #[test]
    fn words_round_trip_and_reject_damage() {
        let p = synthetic();
        let mut words = vec![0.0; Params::WORDS];
        p.to_words(&mut words);
        assert_eq!(Params::from_words(&words), Some(p));
        words[12] = f64::NAN;
        assert_eq!(Params::from_words(&words), None);
    }

    #[test]
    fn upper_lanes_are_exact_delay() {
        let p = synthetic();
        let mut run = Run::new(&p, 48_000.0, 4);
        let mut b = [vec![0.0; 1024], vec![0.0; 1024], sine(8_000.0, 0.7, 1024), sine(9_000.0, 0.5, 1024)];
        let original = b.clone();
        let mut refs: Vec<&mut [f32]> = b.iter_mut().map(Vec::as_mut_slice).collect();
        run.process(&mut refs, 1024);
        assert_eq!(&b[2][LATENCY_FRAMES..], &original[2][..1024 - LATENCY_FRAMES]);
        assert_eq!(&b[3][LATENCY_FRAMES..], &original[3][..1024 - LATENCY_FRAMES]);
    }

    #[cfg(not(feature = "lowflow-conservative"))]
    #[test]
    fn mixed_radix_transforms_round_trip() {
        for n in [256, 384, 512] {
            let mut values: Vec<_> =
                (0..n).map(|i| Complex { re: libm::sin(0.031 * i as f64), im: libm::cos(0.017 * i as f64) }).collect();
            let original = values.clone();
            let mut scratch = vec![Complex::default(); n];
            let twiddles: Vec<_> = (0..n)
                .map(|i| {
                    let phase = -2.0 * core::f64::consts::PI * i as f64 / n as f64;
                    Complex { re: libm::cos(phase), im: libm::sin(phase) }
                })
                .collect();
            transform(&mut values, &mut scratch, &twiddles, false);
            // Check forward transform against direct DFT at sample bins.
            for &bin in &[0, 1, 7, n / 4, n / 2, n - 1] {
                let (mut dr, mut di) = (0.0, 0.0);
                for (t, src) in original.iter().enumerate() {
                    let ph = -2.0 * core::f64::consts::PI * (bin * t) as f64 / n as f64;
                    let (c, s) = (libm::cos(ph), libm::sin(ph));
                    dr += src.re * c - src.im * s;
                    di += src.re * s + src.im * c;
                }
                assert!((values[bin].re - dr).abs() < 1.0e-9, "n={n} bin={bin} re");
                assert!((values[bin].im - di).abs() < 1.0e-9, "n={n} bin={bin} im");
            }
            transform(&mut values, &mut scratch, &twiddles, true);
            for (actual, expected) in values.iter().zip(original) {
                assert!((actual.re - expected.re).abs() < 1.0e-9);
                assert!((actual.im - expected.im).abs() < 1.0e-9);
            }
            // Check real-to-complex and complex-to-real round-trip against direct DFT.
            let real_in: Vec<f64> =
                (0..n).map(|i| libm::sin(0.043 * i as f64) + 0.3 * libm::cos(0.11 * i as f64)).collect();
            let half = n / 2;
            let half_plan = FftPlan::new(half);
            let mut pr: Vec<f64> = (0..half).map(|k| real_in[2 * k]).collect();
            let mut pi: Vec<f64> = (0..half).map(|k| real_in[2 * k + 1]).collect();
            let mut sr = vec![0.0; half];
            let mut si = vec![0.0; half];
            let mut br = vec![0.0; half + 1];
            let mut bi = vec![0.0; half + 1];
            half_plan.forward_real_soa(&mut pr, &mut pi, &mut sr, &mut si, &mut br, &mut bi);
            for &bin in &[0, 1, 13, half / 2, half - 1, half] {
                let (mut dr, mut di) = (0.0, 0.0);
                for (t, &x) in real_in.iter().enumerate() {
                    let ph = -2.0 * core::f64::consts::PI * (bin * t) as f64 / n as f64;
                    dr += x * libm::cos(ph);
                    di += x * libm::sin(ph);
                }
                assert!((br[bin] - dr).abs() < 1.0e-9, "rfft n={n} bin={bin} re");
                assert!((bi[bin] - di).abs() < 1.0e-9, "rfft n={n} bin={bin} im");
            }
            half_plan.inverse_real_soa(&br, &bi, &mut pr, &mut pi, &mut sr, &mut si);
            for k in 0..half {
                assert!((pr[k] - real_in[2 * k]).abs() < 1.0e-9);
                assert!((pi[k] - real_in[2 * k + 1]).abs() < 1.0e-9);
            }
        }
    }

    #[cfg(not(feature = "lowflow-conservative"))]
    #[test]
    fn disabled_lower_lane_is_unity_with_reported_latency() {
        let mut p = synthetic();
        p.models[0].enabled = false;
        p.models[1].enabled = false;
        let mut run = Run::new(&p, 48_000.0, 4);
        let mut b = [sine(400.0, 0.7, 2048), vec![0.0; 2048], vec![0.0; 2048], vec![0.0; 2048]];
        let original = b[0].clone();
        let mut refs: Vec<&mut [f32]> = b.iter_mut().map(Vec::as_mut_slice).collect();
        run.process(&mut refs, 2048);
        for (actual, expected) in b[0][LATENCY_FRAMES..].iter().zip(&original[..2048 - LATENCY_FRAMES]) {
            assert!((actual - expected).abs() < 2.0e-5, "{actual} != {expected}");
        }
    }

    #[cfg(not(feature = "lowflow-conservative"))]
    #[test]
    fn waterfill_hits_band_rms_target() {
        let p = synthetic();
        let mut spectral = Spectral::new(&p.models[0], 48_000.0, LATENCY_FRAMES);
        spectral.min_bin = 2;
        spectral.max_bin = 7;
        spectral.release = 1.0;
        for (i, magnitude) in [1.0, 2.0, 4.0, 8.0, 16.0].into_iter().enumerate() {
            spectral.detector_magnitude[2 + i] = magnitude;
        }
        spectral.target = 0.4;
        spectral.update_gains();
        let before = [1.0_f64, 2.0, 4.0, 8.0, 16.0];
        let input_rms = libm::sqrt(before.iter().map(|v| v * v).sum::<f64>() / before.len() as f64);
        let output_rms = libm::sqrt(
            before
                .iter()
                .enumerate()
                .map(|(i, value)| (value * spectral.gains[2 + i]) * (value * spectral.gains[2 + i]))
                .sum::<f64>()
                / before.len() as f64,
        );
        assert!((output_rms / input_rms - 0.4).abs() < 0.01);
        assert!(spectral.gains[0] == 1.0 && spectral.gains[8] == 1.0);
    }

    #[cfg(not(feature = "lowflow-conservative"))]
    #[test]
    fn waterfill_cap_stops_at_the_first_iterate_within_tolerance() {
        // Two nearly equal bins: the first regula-falsi iterate `target * max`
        // clips both and lands within 0.01 of the ratio, so it is kept.
        let magnitude = [1.0, 0.9747];
        let reference = libm::sqrt((1.0 + 0.9747 * 0.9747) / 2.0);
        assert!((waterfill_cap(&magnitude, 0.3) - 0.3).abs() < 1.0e-12);
        assert!((0.3 / reference - 0.3) > 0.003);
        // A spread spectrum needs several iterates; the result honours the
        // tolerance but is not the exact solution.
        let magnitude = [0.1346, 0.8751, 1.0, 0.25];
        let reference = libm::sqrt(magnitude.iter().map(|a| a * a).sum::<f64>() / 4.0);
        let cap = waterfill_cap(&magnitude, 0.3);
        let clipped = libm::sqrt(magnitude.iter().map(|a: &f64| a.min(cap) * a.min(cap)).sum::<f64>() / 4.0);
        assert!((clipped / reference - 0.3).abs() < 0.01);
        assert!((clipped / reference - 0.3).abs() > 1.0e-4);
        assert_eq!(waterfill_cap(&[0.0, 0.0], 0.5), f64::INFINITY);
    }

    #[cfg(not(feature = "lowflow-conservative"))]
    #[test]
    fn detector_target_uses_two_completed_hops() {
        assert_eq!(detector_target(false, false, 0.25, 0.5, [2.0, 4.0]), 1.0);
        assert_eq!(detector_target(true, true, 0.25, 0.5, [2.0, 4.0]), 0.0);
        assert_eq!(detector_target(true, false, 0.25, 0.5, [0.2, 0.4]), 1.0);
        assert_eq!(detector_target(true, false, 0.1, 0.5, [2.0, 4.0]), 0.125);
        assert_eq!(detector_target(true, false, 0.25, 0.5, [2.0, 4.0]), 0.25);
    }

    #[cfg(not(feature = "lowflow-conservative"))]
    #[test]
    fn velocity_curve_uses_and_extrapolates_the_fourth_knot() {
        let model = synthetic().models[0];
        assert_eq!(velocity_limit(&model, model.high_mask_energy_db), f64::from(model.high_velocity as f32));
        assert_eq!(velocity_limit(&model, model.max_mask_energy_db), f64::from(MAX_MASK_VELOCITY));
        let expected = libm::fmaf(2.0, MAX_MASK_VELOCITY - model.high_velocity as f32, model.high_velocity as f32);
        assert_eq!(velocity_limit(&model, 50.0), f64::from(expected));
    }

    #[cfg(not(feature = "lowflow-conservative"))]
    #[test]
    fn coupled_velocity_cascade_is_stable_and_has_two_distinct_modes() {
        let factors = factor_quartic([1.0, 6.0, 38.0, 80.0, 200.0]);
        let rebuilt = [
            1.0,
            factors[0].0 + factors[1].0,
            factors[0].1 + factors[1].1 + factors[0].0 * factors[1].0,
            factors[0].0 * factors[1].1 + factors[1].0 * factors[0].1,
            factors[0].1 * factors[1].1,
        ];
        for (actual, expected) in rebuilt.into_iter().zip([1.0, 6.0, 38.0, 80.0, 200.0]) {
            assert!((actual - expected).abs() < 1.0e-9);
        }
        let model = synthetic().models[0];
        let mut velocity = VelocityCascade::new(&model, MASK_REFERENCE_FS);
        assert!(velocity.sections.iter().all(|section| {
            [section.b0, section.b1, section.b2, section.a1, section.a2].iter().all(|value| value.is_finite())
                && section.a2.abs() < 1.0
        }));
        assert_ne!(velocity.sections[0].a1, velocity.sections[1].a1);
        let peak =
            (0..4096).map(|frame| velocity.run(if frame == 0 { 1.0 } else { 0.0 }).abs()).fold(0.0_f32, f32::max);
        assert!(peak.is_finite() && peak > 0.0);
    }

    #[cfg(not(feature = "lowflow-conservative"))]
    #[test]
    fn mask_grid_has_the_recovered_384_point_boundaries() {
        let boundaries = mask_boundaries(384, MASK_REFERENCE_FS);
        for (index, boundary) in boundaries[..MASK_DIRECT_BANDS].iter().enumerate() {
            assert_eq!(*boundary, index + 1);
        }
        assert_eq!(
            &boundaries[MASK_DIRECT_BANDS..],
            &[
                76, 78, 80, 82, 84, 86, 88, 90, 92, 95, 98, 101, 104, 107, 111, 115, 119, 124, 129, 135, 141, 148, 156,
                165, 175
            ]
        );
    }

    #[cfg(not(feature = "lowflow-conservative"))]
    #[test]
    fn mask_reads_high_lane_before_its_output_delay() {
        let p = synthetic();
        let mut run = Run::new(&p, 48_000.0, 4);
        let mut b = [vec![0.0; 128], vec![0.0; 128], vec![0.0; 128], vec![0.0; 128]];
        b[2][64] = 0.7;
        let mut refs: Vec<&mut [f32]> = b.iter_mut().map(Vec::as_mut_slice).collect();
        run.process(&mut refs, 128);
        assert!(run.state[0].mask.db > 0.0);
        assert!(run.state[0].mask_output_db > 0.0);
        assert!(b[2].iter().all(|value| *value == 0.0));
    }

    #[cfg(not(feature = "lowflow-conservative"))]
    #[test]
    fn mask_low_lane_is_the_velocity_filter_output() {
        let p = synthetic();
        let mut expected_filter = VelocityCascade::new(&p.models[0], MASK_REFERENCE_FS);
        let expected = expected_filter.run(0.7);
        let mut run = Run::new(&p, 48_000.0, 4);
        let mut b = [vec![0.7], vec![0.0], vec![0.0], vec![0.0]];
        let mut refs: Vec<&mut [f32]> = b.iter_mut().map(Vec::as_mut_slice).collect();
        run.process(&mut refs, 1);
        let detector = &run.state[0].mask;
        assert_eq!(detector.low_history[detector.n - SPECTRAL_HOP], f64::from(expected));
        // Unit impulse response: the LF weighting carries no second input gain.
        assert!((detector.pressure_magnitude[0] - 1.0).abs() < 1.0e-12);
        assert!((detector.tweeter_magnitude[0] - 0.16).abs() < 1.0e-12);
    }

    #[cfg(not(feature = "lowflow-conservative"))]
    #[test]
    fn tonal_spectra_earn_less_mask_credit() {
        assert_eq!(concentration_penalty_db(0.0), 0.0);
        assert_eq!(concentration_penalty_db(1.0), 0.0);
        assert_eq!(concentration_penalty_db(2.5), 6.0);
        assert_eq!(concentration_penalty_db(4.0), 12.0);
        assert_eq!(concentration_penalty_db(9.0), 12.0);
    }

    #[cfg(not(feature = "lowflow-conservative"))]
    #[test]
    fn mask_hold_rises_freely_and_reanchors_large_falls() {
        assert_eq!(mask_hold(10.0, 13.5), 13.5);
        assert_eq!(mask_hold(10.0, 12.9), 10.0);
        assert_eq!(mask_hold(10.0, -1.9), 10.0);
        assert_eq!(mask_hold(10.0, -2.5), 9.5);
        assert_eq!(mask_hold(40.0, -115.0), -103.0);
    }

    #[cfg(not(feature = "lowflow-conservative"))]
    #[test]
    fn flagged_fallback_uses_guarded_ceiling() {
        let mut p = synthetic();
        p.conservative_fallback = true;
        let mut run = Run::new(&p, 48_000.0, 4);
        let source = sine(400.0, 0.7, 1024);
        let mut b = [source.clone(), vec![0.0; 1024], vec![0.0; 1024], vec![0.0; 1024]];
        let mut refs: Vec<&mut [f32]> = b.iter_mut().map(Vec::as_mut_slice).collect();
        run.process(&mut refs, 1024);
        let ceiling = db_gain(-(12.0 + CONSERVATIVE_GUARD_DB));
        for (actual, input) in b[0][LATENCY_FRAMES..].iter().zip(&source[..1024 - LATENCY_FRAMES]) {
            assert!(f64::from(actual.abs()) <= f64::from(input.abs()) * ceiling + 1.0e-6);
        }
    }

    #[test]
    fn volume_interpolates_only_attenuation_floor() {
        let p = synthetic();
        let mut run = Run::new(&p, 48_000.0, 4);
        assert!((run.state[0].floor - db_gain(-12.0)).abs() < 1.0e-12);
        run.set_volume(-15.0);
        assert!((run.state[0].floor - db_gain(-6.0)).abs() < 1.0e-12);
        run.set_volume(-30.0);
        assert!((run.state[0].floor - 1.0).abs() < 1.0e-12);
    }

    #[test]
    fn zero_release_is_immediate() {
        #[cfg(feature = "lowflow-conservative")]
        {
            assert_eq!(coefficient(0.0, 48_000.0), 1.0);
            assert!(coefficient(0.05, 48_000.0) < 1.0);
        }
        #[cfg(not(feature = "lowflow-conservative"))]
        {
            assert_eq!(hop_coefficient(0.0, 48_000.0), 1.0);
            assert!(hop_coefficient(0.05, 48_000.0) < 1.0);
        }
    }

    #[cfg(feature = "lowflow-conservative")]
    #[test]
    fn conservative_mode_uses_guarded_fixed_ceiling() {
        let p = synthetic();
        let mut run = Run::new(&p, 48_000.0, 4);
        assert!((run.state[0].conservative_floor - db_gain(-18.0)).abs() < 1.0e-12);
        run.set_volume(-15.0);
        assert!((run.state[0].conservative_floor - db_gain(-12.0)).abs() < 1.0e-12);
        run.set_volume(-30.0);
        assert!((run.state[0].conservative_floor - db_gain(-6.0)).abs() < 1.0e-12);
        assert!(run.state[0].conservative_floor <= run.state[0].floor * db_gain(-CONSERVATIVE_GUARD_DB) + 1.0e-12);
    }

    #[test]
    fn reset_clears_delay_and_detectors() {
        let p = synthetic();
        let mut run = Run::new(&p, 48_000.0, 4);
        let mut b = [vec![1.0; 512], vec![0.0; 512], vec![0.0; 512], vec![0.0; 512]];
        let mut refs: Vec<&mut [f32]> = b.iter_mut().map(Vec::as_mut_slice).collect();
        run.process(&mut refs, 512);
        run.reset();
        assert!(run.line.iter().all(|v| *v == 0.0));
        #[cfg(feature = "lowflow-conservative")]
        {
            assert!(run.state.iter().all(|s| s.mask_energy == 0.0));
            assert!(run.state.iter().all(|s| s.gain == 1.0));
        }
        #[cfg(not(feature = "lowflow-conservative"))]
        {
            assert!(run.state.iter().all(|s| s.spectral.gains.iter().all(|g| *g == 1.0)));
            assert!(run.state.iter().all(|s| s.spectral.history.iter().all(|v| *v == 0.0)));
            assert!(run.state.iter().all(|s| s.velocity_history == [0.0; 2]));
            assert!(run.state.iter().all(|s| s.mask.db == 0.0 && s.mask.at == 0));
        }
    }

    #[test]
    fn from_words_rejects_unsupported_latency_frames() {
        let p = synthetic();
        let mut words = vec![0.0; Params::WORDS];
        p.to_words(&mut words);
        for ok_delay in [256usize, 384, 512] {
            words[2] = ok_delay as f64;
            let parsed = Params::from_words(&words).expect("supported delay must parse");
            assert_eq!(parsed.latency_frames, ok_delay);
        }
        for bad_delay in [0usize, 1, 128, 300, 320, 640, 4096] {
            words[2] = bad_delay as f64;
            assert!(Params::from_words(&words).is_none(), "delay {bad_delay} must be refused");
        }
    }
}
