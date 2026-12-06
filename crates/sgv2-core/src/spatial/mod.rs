// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! Built-in speaker spatial audio renderer (7.1.4 multichannel to stereo).
//!
//! Renders up to 12 surround and height channels (`FL, FR, FC, LFE, RL, RR,
//! SL, SR, TFL, TFR, TRL, TRR`) into stereo feeding the Mac's downstream
//! voicing chain (per-Mac crosstalk cancellation, crossover, and protection).
//! Stereo-only inputs (`FC..TRR` silent) pass through bit-exact. Storage is
//! allocated in [`Engine::new`]; [`Engine::process`] and [`Engine::reset`]
//! never allocate, lock, or call the OS.

pub mod artifact;

use alloc::boxed::Box;
use core::f64::consts::PI;

pub const CHANNELS: usize = 12;
pub const CH_FL: usize = 0;
pub const CH_FR: usize = 1;
pub const CH_FC: usize = 2;
pub const CH_LFE: usize = 3;
pub const CH_RL: usize = 4;
pub const CH_RR: usize = 5;
pub const CH_SL: usize = 6;
pub const CH_SR: usize = 7;
pub const CH_TFL: usize = 8;
pub const CH_TFR: usize = 9;
pub const CH_TRL: usize = 10;
pub const CH_TRR: usize = 11;

const MAX_DELAY: usize = 256;
const DELAY_MASK: usize = MAX_DELAY - 1;
const HEAD_RADIUS_M: f64 = 0.0875;
const SPEED_OF_SOUND_MPS: f64 = 343.0;
const FADE_FRAMES: usize = 512;
const HOLD_FRAMES: u64 = 96_000;
const ACTIVE_EPS: f32 = 3.0e-6;
pub const MAX_DELAY_S: f64 = 0.004;

/// Virtual speaker geometry for one bed channel, from the Mac's tuning bundle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChannelSpec {
    pub azimuth_deg: f64,
    pub elevation_deg: f64,
    pub distance: f64,
    pub gain: f64,
    pub delay_s: f64,
}

impl ChannelSpec {
    pub const fn new(azimuth_deg: f64, elevation_deg: f64, distance: f64, gain: f64, delay_s: f64) -> Self {
        Self { azimuth_deg, elevation_deg, distance, gain, delay_s }
    }
    pub fn valid(&self) -> bool {
        let ok = |v: f64, lo: f64, hi: f64| v.is_finite() && (lo..=hi).contains(&v);
        ok(self.azimuth_deg, -180.0, 180.0)
            && ok(self.elevation_deg, -90.0, 90.0)
            && ok(self.distance, 0.0, 10.0)
            && ok(self.gain, 0.0, 4.0)
            && ok(self.delay_s, 0.0, MAX_DELAY_S)
    }
}

/// Compiled spatializer parameters for one Mac.
#[derive(Clone, Debug, PartialEq)]
pub struct Params {
    pub sample_rate: u32,
    pub channels: [ChannelSpec; CHANNELS],
}

impl Params {
    /// Standard ITU-R BS.2051 7.1.4 angles (fallback for unoverridden channels and tests).
    pub fn standard(sample_rate: u32) -> Self {
        let s = ChannelSpec::new;
        Self {
            sample_rate,
            channels: [
                s(-30.0, 0.0, 1.0, 1.0, 0.0),
                s(30.0, 0.0, 1.0, 1.0, 0.0),
                s(0.0, 0.0, 1.0, 1.0, 0.0),
                s(0.0, 0.0, 0.0, 1.0, 0.0),
                s(-135.0, 0.0, 1.0, 1.0, 0.0),
                s(135.0, 0.0, 1.0, 1.0, 0.0),
                s(-90.0, 0.0, 1.0, 1.0, 0.0),
                s(90.0, 0.0, 1.0, 1.0, 0.0),
                s(-45.0, 35.0, 1.0, 1.0, 0.0),
                s(45.0, 35.0, 1.0, 1.0, 0.0),
                s(-135.0, 35.0, 1.0, 1.0, 0.0),
                s(135.0, 35.0, 1.0, 1.0, 0.0),
            ],
        }
    }
    pub fn valid(&self) -> bool {
        (8_000..=384_000).contains(&self.sample_rate) && self.channels.iter().all(ChannelSpec::valid)
    }
}

#[derive(Clone, Copy)]
struct Biquad {
    b: [f64; 3],
    a: [f64; 2],
    z: [f64; 2],
}

impl Biquad {
    const IDENTITY: Self = Self { b: [1.0, 0.0, 0.0], a: [0.0, 0.0], z: [0.0, 0.0] };
    fn new(b: [f64; 3], a: [f64; 2]) -> Self {
        Self { b, a, z: [0.0, 0.0] }
    }
    fn reset(&mut self) {
        self.z = [0.0, 0.0];
    }
    #[inline]
    fn tick(&mut self, x: f64) -> f64 {
        let y = self.b[0] * x + self.z[0];
        self.z[0] = self.b[1] * x - self.a[0] * y + self.z[1];
        self.z[1] = self.b[2] * x - self.a[1] * y;
        y
    }
    fn head_shadow(alpha: f64, fs: f64) -> Self {
        let k = fs * HEAD_RADIUS_M / SPEED_OF_SOUND_MPS;
        let inv = 1.0 / (1.0 + k);
        Self::new([(1.0 + alpha * k) * inv, (1.0 - alpha * k) * inv, 0.0], [(1.0 - k) * inv, 0.0])
    }
    fn lowpass(fc: f64, q: f64, fs: f64) -> Self {
        let w = 2.0 * PI * fc.min(0.45 * fs) / fs;
        let (s, c) = (libm::sin(w), libm::cos(w));
        let (alpha, inv) = (s / (2.0 * q), 1.0 / (1.0 + s / (2.0 * q)));
        Self::new(
            [(1.0 - c) * 0.5 * inv, (1.0 - c) * inv, (1.0 - c) * 0.5 * inv],
            [-2.0 * c * inv, (1.0 - alpha) * inv],
        )
    }
    fn high_shelf(fc: f64, gain_db: f64, fs: f64) -> Self {
        if libm::fabs(gain_db) < 1e-6 {
            return Self::IDENTITY;
        }
        let a = libm::pow(10.0, gain_db / 40.0);
        let w = 2.0 * PI * fc.min(0.45 * fs) / fs;
        let (s, c) = (libm::sin(w), libm::cos(w));
        let t = libm::sqrt(2.0 * a) * s;
        let inv = 1.0 / ((a + 1.0) - (a - 1.0) * c + t);
        Self::new(
            [
                a * ((a + 1.0) + (a - 1.0) * c + t) * inv,
                -2.0 * a * ((a - 1.0) + (a + 1.0) * c) * inv,
                a * ((a + 1.0) + (a - 1.0) * c - t) * inv,
            ],
            [2.0 * ((a - 1.0) - (a + 1.0) * c) * inv, ((a + 1.0) - (a - 1.0) * c - t) * inv],
        )
    }
    fn peak(fc: f64, q: f64, gain_db: f64, fs: f64) -> Self {
        if libm::fabs(gain_db) < 1e-6 {
            return Self::IDENTITY;
        }
        let a = libm::pow(10.0, gain_db / 40.0);
        let w = 2.0 * PI * fc.min(0.45 * fs) / fs;
        let (s, c) = (libm::sin(w), libm::cos(w));
        let alpha = s / (2.0 * q);
        let inv = 1.0 / (1.0 + alpha / a);
        Self::new(
            [(1.0 + alpha * a) * inv, -2.0 * c * inv, (1.0 - alpha * a) * inv],
            [-2.0 * c * inv, (1.0 - alpha / a) * inv],
        )
    }
}

struct DelayLine {
    buf: [f64; MAX_DELAY],
    pos: usize,
}

impl DelayLine {
    fn new() -> Self {
        Self { buf: [0.0; MAX_DELAY], pos: 0 }
    }
    fn reset(&mut self) {
        self.buf.fill(0.0);
        self.pos = 0;
    }
    #[inline]
    fn write_read(&mut self, x: f64, dl: f64, dr: f64) -> (f64, f64) {
        self.buf[self.pos] = x;
        let tap = |d: f64| {
            let d = d.clamp(0.0, (MAX_DELAY - 2) as f64);
            let i0 = d as usize;
            let p0 = (self.pos + MAX_DELAY - i0) & DELAY_MASK;
            let p1 = (p0 + MAX_DELAY - 1) & DELAY_MASK;
            self.buf[p0] + (d - i0 as f64) * (self.buf[p1] - self.buf[p0])
        };
        let out = (tap(dl), tap(dr));
        self.pos = (self.pos + 1) & DELAY_MASK;
        out
    }
}

struct ChannelState {
    gain: [f64; 2],
    delay: [f64; 2],
    pre: Biquad,
    elev: Biquad,
    shadow: [Biquad; 2],
    line: DelayLine,
}

fn head_alpha(theta_rad: f64) -> f64 {
    let c = libm::cos(theta_rad.clamp(0.0, PI));
    1.0 + if c >= 0.0 { 0.15 } else { 0.75 } * c
}

impl ChannelState {
    fn new(spec: &ChannelSpec, fs: f64) -> Self {
        let base = (spec.delay_s * fs).clamp(0.0, (MAX_DELAY - 2) as f64);
        if spec.distance == 0.0 {
            let g = spec.gain * core::f64::consts::FRAC_1_SQRT_2;
            return Self {
                gain: [g, g],
                delay: [base, base],
                pre: Biquad::lowpass(120.0, core::f64::consts::FRAC_1_SQRT_2, fs),
                elev: Biquad::IDENTITY,
                shadow: [Biquad::IDENTITY; 2],
                line: DelayLine::new(),
            };
        }
        let (az, el) = (spec.azimuth_deg.to_radians(), spec.elevation_deg.to_radians());
        let x = (libm::sin(az) * libm::cos(el)).clamp(-1.0, 1.0);
        let y = (libm::cos(az) * libm::cos(el)).clamp(-1.0, 1.0);
        let z = libm::sin(el).clamp(-1.0, 1.0);
        let phi = libm::asin(libm::fabs(x));
        let itd = (HEAD_RADIUS_M / SPEED_OF_SOUND_MPS) * (phi + libm::sin(phi)) * fs;
        let delay = if x >= 0.0 { [base + itd, base] } else { [base, base + itd] };
        let gain = [spec.gain * libm::sqrt(0.5 * (1.0 - 0.65 * x)), spec.gain * libm::sqrt(0.5 * (1.0 + 0.65 * x))];
        let shadow = [
            Biquad::head_shadow(head_alpha(libm::acos((-x).clamp(-1.0, 1.0))), fs),
            Biquad::head_shadow(head_alpha(libm::acos(x.clamp(-1.0, 1.0))), fs),
        ];
        let pre = if y < 0.0 { Biquad::high_shelf(3_500.0, 4.5 * y, fs) } else { Biquad::IDENTITY };
        let elev = if z > 0.08 { Biquad::peak(8_000.0, 1.0, 3.5 * z, fs) } else { Biquad::IDENTITY };
        Self { gain, delay, pre, elev, shadow, line: DelayLine::new() }
    }
    fn reset(&mut self) {
        self.pre.reset();
        self.elev.reset();
        self.shadow[0].reset();
        self.shadow[1].reset();
        self.line.reset();
    }
}

/// Real-time 7.1.4 to stereo spatializer.
pub struct Engine {
    ch: Box<[ChannelState; CHANNELS]>,
    mix: f64,
    hold: u64,
}

impl Engine {
    pub fn new(params: Params) -> Option<Self> {
        if !params.valid() {
            return None;
        }
        let fs = f64::from(params.sample_rate);
        Some(Self {
            ch: Box::new(core::array::from_fn(|i| ChannelState::new(&params.channels[i], fs))),
            mix: 0.0,
            hold: 0,
        })
    }
    pub fn latency(&self) -> usize {
        0
    }
    pub fn spatial_active(&self) -> bool {
        self.mix > 0.0 || self.hold > 0
    }
    pub fn reset(&mut self) {
        self.ch.iter_mut().for_each(ChannelState::reset);
        self.mix = 0.0;
        self.hold = 0;
    }
    pub fn process(&mut self, inputs: &[&[f32]; CHANNELS], output: &mut [&mut [f32]; 2], frames: usize) {
        let mut n = frames.min(output[0].len()).min(output[1].len());
        for inp in inputs {
            n = n.min(inp.len());
        }
        if n == 0 {
            return;
        }
        let surround = inputs[2..].iter().any(|ch| ch[..n].iter().any(|&s| s.is_finite() && s.abs() > ACTIVE_EPS));
        if surround {
            self.hold = HOLD_FRAMES;
        }
        if self.hold == 0 && self.mix == 0.0 {
            for i in 0..n {
                output[0][i] = if inputs[CH_FL][i].is_finite() { inputs[CH_FL][i] } else { 0.0 };
                output[1][i] = if inputs[CH_FR][i].is_finite() { inputs[CH_FR][i] } else { 0.0 };
            }
            return;
        }
        let step = 1.0 / FADE_FRAMES as f64;
        for i in 0..n {
            let target = if self.hold > 0 { 1.0 } else { 0.0 };
            if !surround && self.hold > 0 {
                self.hold -= 1;
            }
            self.mix = if self.mix < target { (self.mix + step).min(1.0) } else { (self.mix - step).max(0.0) };
            let (mut sl, mut sr) = (0.0, 0.0);
            for (c, st) in self.ch.iter_mut().enumerate() {
                let x = if inputs[c][i].is_finite() { f64::from(inputs[c][i]) } else { 0.0 };
                let (dl, dr) = st.line.write_read(st.elev.tick(st.pre.tick(x)), st.delay[0], st.delay[1]);
                sl += st.shadow[0].tick(dl) * st.gain[0];
                sr += st.shadow[1].tick(dr) * st.gain[1];
            }
            let pl = if inputs[CH_FL][i].is_finite() { f64::from(inputs[CH_FL][i]) } else { 0.0 };
            let pr = if inputs[CH_FR][i].is_finite() { f64::from(inputs[CH_FR][i]) } else { 0.0 };
            let m = self.mix;
            output[0][i] = finite_f32(pl * (1.0 - m) + sl * m);
            output[1][i] = finite_f32(pr * (1.0 - m) + sr * m);
        }
        if self.hold == 0 && self.mix == 0.0 {
            self.ch.iter_mut().for_each(ChannelState::reset);
        }
    }
}

#[inline]
fn finite_f32(x: f64) -> f32 {
    if !x.is_finite() {
        0.0
    } else {
        x.clamp(-(f32::MAX as f64), f32::MAX as f64) as f32
    }
}
