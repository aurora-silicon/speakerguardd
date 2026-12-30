//! VarEQ (`aufx/vrq2`): the volume-dependent EQ ahead of the compressor.
//!
//! The unit holds five equalizer settings ("elements"), each an element gain
//! and eight second-order bands, and four volume breakpoints. The graph's
//! master volume scalar (`mvsc`, 0..1) picks the setting: element 0 at or
//! below the first breakpoint, element `k` at breakpoint `k + 1`, element 4
//! at full volume, and in between the two neighbouring elements' parameters
//! are interpolated linearly in the volume (frequency in Hz, gains in dB,
//! bandwidth in octaves). Only the compiled parameters cross into this
//! crate; every value comes from the Mac's own saved state.
//!
//! Behaviour (black-box measured on the unit, see the box notes):
//! - Peaking: `a = (1 + α, -2 cos w, 1 - α)`, `b = (1 + αG, -2 cos w, 1 - αG)`
//!   with `α = sin w · sinh(ln 2 / 2 · bw · w / sin w)`, `G = 10^(g/20)`; the
//!   denominator does not depend on the gain.
//! - Ordinary shelves use the cookbook slope-1 design; bandwidth is unused.
//!   Resonant low shelves use the peaking band's octave-bandwidth alpha.
//! - A resonant/plain low-shelf type transition linearly interpolates the
//!   numerator coefficients and the denominator poles' radius and angle.
//!   Only nonzero-gain conjugate-pole endpoints are currently carried.
//! - Low and high pass: second-order Butterworth (Q = 1/√2); a low pass at or
//!   above Nyquist is a wire.
//! - A band that is on in only one of the two neighbouring elements fades by
//!   the on side's weight `s`: gain bands scale their gain by `s` and keep
//!   the on side's frequency and bandwidth; a low pass moves from Nyquist to
//!   its frequency; a high pass takes `s` times the upper element's
//!   frequency, never below [`HP_FADE_FLOOR_HZ`].
//! - A new setting is reached by a linear crossfade of the outputs of the old
//!   and the new setting over [`FADE_S`], started by any change of the volume
//!   value (even one that keeps the setting); a volume change during a fade waits
//!   for the fade's end and then fades to the latest volume. A change before
//!   the first processed frame applies at once.
//! - The new filter bank starts from zero state, then is primed with the whole
//!   previous host slice (its output is discarded) before it processes the
//!   first crossfade slice. This makes the handoff depend on host slice size.

use alloc::vec;
use alloc::vec::Vec;
use libm::{acos, cos, pow, sin, sinh, sqrt};

pub const BANDS: usize = 8;
pub const ELEMENTS: usize = 5;
pub const BREAKPOINTS: usize = ELEMENTS - 1;
pub const MAX_CHANNELS: usize = 8;
/// Maximum host slice retained to prime a newly selected filter bank.
///
/// The plugin and differential hosts cap their real-time slices at this size.
pub const MAX_SLICE_FRAMES: usize = 4096;
/// Crossfade time between two settings.
pub const FADE_S: f64 = 0.020;
/// Lowest high-pass frequency while a high pass fades in or out.
pub const HP_FADE_FLOOR_HZ: f64 = 40.0;

const BAND_WORDS: usize = 5;
const ELEMENT_WORDS: usize = 1 + BANDS * BAND_WORDS;
const GAIN_MIN_DB: f64 = -96.0;
const GAIN_MAX_DB: f64 = 24.0;
/// The unit's pre-gain range tops out at +12 dB.
const PRE_GAIN_MAX_DB: f64 = 12.0;
const BW_MIN: f64 = 0.01;
const BW_MAX: f64 = 10.0;
const FREQ_MAX_HZ: f64 = 1.0e6;

/// Band filter type, numbered as the unit stores it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Peak = 0,
    LowPass = 1,
    HighPass = 2,
    LowShelf = 7,
    HighShelf = 8,
    ResonantLowShelf = 9,
}

impl Kind {
    pub fn from_code(code: f64) -> Option<Kind> {
        if !code.is_finite() || libm::trunc(code) != code {
            return None;
        }
        match code as i64 {
            0 => Some(Kind::Peak),
            1 => Some(Kind::LowPass),
            2 => Some(Kind::HighPass),
            7 => Some(Kind::LowShelf),
            8 => Some(Kind::HighShelf),
            9 => Some(Kind::ResonantLowShelf),
            _ => None,
        }
    }

    fn has_gain(self) -> bool {
        matches!(self, Kind::Peak | Kind::LowShelf | Kind::HighShelf | Kind::ResonantLowShelf)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Band {
    pub on: bool,
    pub kind: Kind,
    pub freq_hz: f64,
    pub gain_db: f64,
    pub bw_oct: f64,
}

impl Default for Band {
    fn default() -> Self {
        Self { on: false, kind: Kind::Peak, freq_hz: 1000.0, gain_db: 0.0, bw_oct: 1.0 }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Element {
    pub gain_db: f64,
    pub bands: [Band; BANDS],
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Params {
    /// The unit's pre-gain (dB), applied with the element gain.
    pub pre_gain_db: f64,
    /// Volume scalars at which elements 0..3 sit; element 4 sits at 1.
    pub breakpoints: [f64; BREAKPOINTS],
    pub elements: [Element; ELEMENTS],
}

impl Params {
    pub const WORDS: usize = 1 + BREAKPOINTS + ELEMENTS * ELEMENT_WORDS;

    fn valid(&self) -> bool {
        let gain_ok = |g: f64| g.is_finite() && (GAIN_MIN_DB..=GAIN_MAX_DB).contains(&g);
        if !(gain_ok(self.pre_gain_db) && self.pre_gain_db <= PRE_GAIN_MAX_DB) {
            return false;
        }
        let mut prev = 0.0;
        for &b in &self.breakpoints {
            if !(b.is_finite() && b > prev && b < 1.0) {
                return false;
            }
            prev = b;
        }
        for e in &self.elements {
            if !gain_ok(e.gain_db) {
                return false;
            }
            for b in &e.bands {
                let freq_ok = b.freq_hz > 0.0 && b.freq_hz <= FREQ_MAX_HZ;
                let bw_ok = (BW_MIN..=BW_MAX).contains(&b.bw_oct);
                if !freq_ok || !gain_ok(b.gain_db) || !bw_ok {
                    return false;
                }
            }
        }
        // Two neighbouring settings with the same band on must agree on its
        // type: the unit's law across a type change is not specified.
        for pair in self.elements.windows(2) {
            for (a, b) in pair[0].bands.iter().zip(pair[1].bands.iter()) {
                if a.on && b.on && a.kind != b.kind && !shelf_transition(a.kind, b.kind) {
                    return false;
                }
            }
        }
        true
    }

    /// Encodes exactly [`WORDS`](Self::WORDS) words; a wrong-sized
    /// destination is left untouched.
    pub fn to_words(&self, out: &mut [f64]) {
        if out.len() != Self::WORDS {
            return;
        }
        out[0] = self.pre_gain_db;
        out[1..1 + BREAKPOINTS].copy_from_slice(&self.breakpoints);
        for (i, e) in self.elements.iter().enumerate() {
            let at = 1 + BREAKPOINTS + i * ELEMENT_WORDS;
            out[at] = e.gain_db;
            for (j, b) in e.bands.iter().enumerate() {
                let w = &mut out[at + 1 + j * BAND_WORDS..at + 1 + (j + 1) * BAND_WORDS];
                w[0] = if b.on { 1.0 } else { 0.0 };
                w[1] = b.kind as i64 as f64;
                w[2] = b.freq_hz;
                w[3] = b.gain_db;
                w[4] = b.bw_oct;
            }
        }
    }

    pub fn from_words(words: &[f64]) -> Option<Params> {
        if words.len() != Self::WORDS {
            return None;
        }
        let mut p = Params { pre_gain_db: words[0], ..Params::default() };
        p.breakpoints.copy_from_slice(&words[1..1 + BREAKPOINTS]);
        for (i, e) in p.elements.iter_mut().enumerate() {
            let at = 1 + BREAKPOINTS + i * ELEMENT_WORDS;
            e.gain_db = words[at];
            for (j, b) in e.bands.iter_mut().enumerate() {
                let w = &words[at + 1 + j * BAND_WORDS..at + 1 + (j + 1) * BAND_WORDS];
                b.on = if w[0] == 1.0 {
                    true
                } else if w[0] == 0.0 {
                    false
                } else {
                    return None;
                };
                b.kind = Kind::from_code(w[1])?;
                b.freq_hz = w[2];
                b.gain_db = w[3];
                b.bw_oct = w[4];
            }
        }
        p.valid().then_some(p)
    }
}

/// Normalized biquad `b0, b1, b2, a1, a2`.
type Coeffs = [f64; 5];

fn db_to_lin(db: f64) -> f64 {
    pow(10.0, db / 20.0)
}

fn lerp(a: f64, b: f64, w: f64) -> f64 {
    a + (b - a) * w
}

fn norm(b: [f64; 3], a: [f64; 3]) -> Coeffs {
    [b[0] / a[0], b[1] / a[0], b[2] / a[0], a[1] / a[0], a[2] / a[0]]
}

/// One band's filter at sample rate `fs`, or `None` for a wire.
fn design(kind: Kind, f: f64, g: f64, bw: f64, fs: f64) -> Option<Coeffs> {
    let nyq = fs / 2.0;
    if f.is_nan() || f <= 0.0 || f >= nyq {
        // A low pass at or above Nyquist passes everything; the compiler
        // refuses every other band there, so a hostile block gets a wire.
        return None;
    }
    if kind.has_gain() && g == 0.0 {
        return None;
    }
    let w = 2.0 * core::f64::consts::PI * f / fs;
    let (s, c) = (sin(w), cos(w));
    Some(match kind {
        Kind::Peak => {
            let al = s * sinh(core::f64::consts::LN_2 / 2.0 * bw * w / s);
            let gl = db_to_lin(g);
            norm([1.0 + al * gl, -2.0 * c, 1.0 - al * gl], [1.0 + al, -2.0 * c, 1.0 - al])
        }
        Kind::LowPass | Kind::HighPass => {
            let al = s / core::f64::consts::SQRT_2;
            let (b0, b1) =
                if kind == Kind::LowPass { ((1.0 - c) / 2.0, 1.0 - c) } else { ((1.0 + c) / 2.0, -(1.0 + c)) };
            norm([b0, b1, b0], [1.0 + al, -2.0 * c, 1.0 - al])
        }
        Kind::LowShelf | Kind::HighShelf | Kind::ResonantLowShelf => {
            let a = pow(10.0, g / 40.0);
            let alpha = if kind == Kind::ResonantLowShelf {
                s * sinh(core::f64::consts::LN_2 / 2.0 * bw * w / s)
            } else {
                s / core::f64::consts::SQRT_2
            };
            let sa = 2.0 * sqrt(a) * alpha;
            let (ap, am) = (a + 1.0, a - 1.0);
            if matches!(kind, Kind::LowShelf | Kind::ResonantLowShelf) {
                norm(
                    [a * (ap - am * c + sa), 2.0 * a * (am - ap * c), a * (ap - am * c - sa)],
                    [ap + am * c + sa, -2.0 * (am + ap * c), ap + am * c - sa],
                )
            } else {
                norm(
                    [a * (ap + am * c + sa), -2.0 * a * (am + ap * c), a * (ap + am * c - sa)],
                    [ap - am * c + sa, 2.0 * (am - ap * c), ap - am * c - sa],
                )
            }
        }
    })
}

fn shelf_transition(a: Kind, b: Kind) -> bool {
    matches!((a, b), (Kind::LowShelf, Kind::ResonantLowShelf) | (Kind::ResonantLowShelf, Kind::LowShelf))
}

/// Interpolate numerator coefficients and the denominator's pole radius
/// and angle. The caller has established two complex-conjugate pole pairs.
fn blend_shelves(a: Coeffs, b: Coeffs, w: f64) -> Coeffs {
    if w <= 0.0 {
        return a;
    }
    if w >= 1.0 {
        return b;
    }
    let (ra, rb) = (sqrt(a[4]), sqrt(b[4]));
    let ta = acos((-a[3] / (2.0 * ra)).clamp(-1.0, 1.0));
    let tb = acos((-b[3] / (2.0 * rb)).clamp(-1.0, 1.0));
    let r = lerp(ra, rb, w);
    [lerp(a[0], b[0], w), lerp(a[1], b[1], w), lerp(a[2], b[2], w), -2.0 * r * cos(lerp(ta, tb, w)), r * r]
}

impl Params {
    /// Mixed resonant/plain shelves carry nonzero-gain conjugate-pole pairs.
    /// Other type changes, zero-gain endpoints and real poles remain refused.
    pub fn transitions_valid_at(&self, fs: f64) -> bool {
        if !fs.is_finite() || fs <= 0.0 {
            return false;
        }
        for band in self.elements.iter().flat_map(|element| element.bands.iter()) {
            if band.on && band.kind == Kind::ResonantLowShelf {
                if !(band.freq_hz > 0.0 && band.freq_hz < fs / 2.0) {
                    return false;
                }
                if let Some(c) = design(band.kind, band.freq_hz, band.gain_db, band.bw_oct, fs) {
                    if c.iter().any(|v| !v.is_finite())
                        || c[4].abs() >= 1.0
                        || 1.0 + c[3] + c[4] <= 0.0
                        || 1.0 - c[3] + c[4] <= 0.0
                    {
                        return false;
                    }
                }
            }
        }
        self.elements.windows(2).all(|pair| {
            pair[0].bands.iter().zip(pair[1].bands.iter()).all(|(a, b)| {
                if a.on && b.on && a.kind == Kind::ResonantLowShelf && b.kind == Kind::ResonantLowShelf {
                    let w = 2.0 * core::f64::consts::PI * a.freq_hz.max(b.freq_hz) / fs;
                    let alpha = sin(w) * sinh(core::f64::consts::LN_2 / 2.0 * a.bw_oct.max(b.bw_oct) * w / sin(w));
                    if !alpha.is_finite() {
                        return false;
                    }
                }
                if !a.on || !b.on || a.kind == b.kind {
                    return true;
                }
                if !shelf_transition(a.kind, b.kind) || a.gain_db == 0.0 || b.gain_db == 0.0 {
                    return false;
                }
                [a, b].iter().all(|band| {
                    design(band.kind, band.freq_hz, band.gain_db, band.bw_oct, fs)
                        .is_some_and(|c| c[4] > 0.0 && c[4] < 1.0 && c[3] * c[3] < 4.0 * c[4])
                })
            })
        })
    }
}

/// One resolved setting: the output gain and each band's filter.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Setting {
    gain: f64,
    filters: [Option<Coeffs>; BANDS],
}

fn resolve(p: &Params, volume: f64, fs: f64) -> Setting {
    let v = if volume.is_finite() { volume.clamp(0.0, 1.0) } else { 1.0 };
    let at = |i: usize| if i < BREAKPOINTS { p.breakpoints[i] } else { 1.0 };
    let (lo, hi, w) = if v <= at(0) {
        (0, 0, 0.0)
    } else {
        let i = (1..ELEMENTS).find(|&i| v <= at(i)).unwrap_or(ELEMENTS - 1);
        (i - 1, i, (v - at(i - 1)) / (at(i) - at(i - 1)))
    };
    let (el, eh) = (&p.elements[lo], &p.elements[hi]);
    let gain = db_to_lin(lerp(el.gain_db, eh.gain_db, w) + p.pre_gain_db);
    let mut filters = [None; BANDS];
    for (k, f) in filters.iter_mut().enumerate() {
        let (a, b) = (&el.bands[k], &eh.bands[k]);
        *f = match (a.on, b.on) {
            (false, false) => None,
            (true, true) if a.kind != b.kind => {
                let ca = design(a.kind, a.freq_hz, a.gain_db, a.bw_oct, fs).unwrap_or([1.0, 0.0, 0.0, 0.0, 0.0]);
                let cb = design(b.kind, b.freq_hz, b.gain_db, b.bw_oct, fs).unwrap_or([1.0, 0.0, 0.0, 0.0, 0.0]);
                Some(blend_shelves(ca, cb, w))
            }
            (true, true) => design(
                a.kind,
                lerp(a.freq_hz, b.freq_hz, w),
                lerp(a.gain_db, b.gain_db, w),
                lerp(a.bw_oct, b.bw_oct, w),
                fs,
            ),
            (lo_on, _) => {
                let (on, s) = if lo_on { (a, 1.0 - w) } else { (b, w) };
                match on.kind {
                    Kind::LowPass => design(on.kind, lerp(fs / 2.0, on.freq_hz, s), 0.0, on.bw_oct, fs),
                    Kind::HighPass => design(on.kind, (s * b.freq_hz).max(HP_FADE_FLOOR_HZ), 0.0, on.bw_oct, fs),
                    _ => design(on.kind, on.freq_hz, s * on.gain_db, on.bw_oct, fs),
                }
            }
        };
    }
    Setting { gain, filters }
}

/// Direct-form-I state per channel and band: `x1, x2, y1, y2`.
type State = [[[f64; 4]; BANDS]; MAX_CHANNELS];

fn run_setting(s: &Setting, st: &mut [[f64; 4]; BANDS], x: f64) -> f64 {
    let mut v = x;
    for (f, z) in s.filters.iter().zip(st.iter_mut()) {
        if let Some([b0, b1, b2, a1, a2]) = f {
            let y = b0 * v + b1 * z[0] + b2 * z[1] - a1 * z[2] - a2 * z[3];
            *z = [v, z[0], y, z[2]];
            v = y;
        }
    }
    v * s.gain
}

/// Runs a resolved setting over a stereo block (`bufs[0..2]`, `frames` samples)
/// in band-outer order with `float64x2_t` NEON on aarch64 (0 ULP exact vs `run_setting`).
#[allow(clippy::too_many_arguments)]
fn run_setting_stereo_block(
    s: &Setting,
    st0: &mut [[f64; 4]; BANDS],
    st1: &mut [[f64; 4]; BANDS],
    b0: &mut [f32],
    b1: &mut [f32],
    prev0: &mut [f32],
    prev1: &mut [f32],
    frames: usize,
) {
    let mut active = [0usize; BANDS];
    let mut n_act = 0usize;
    for (k, f) in s.filters.iter().enumerate() {
        if f.is_some() {
            active[n_act] = k;
            n_act += 1;
        }
    }
    const CHUNK: usize = 64;
    let mut work = [[0.0f64; 2]; CHUNK];
    let keep_from = frames.saturating_sub(MAX_SLICE_FRAMES);
    let gain = s.gain;
    let mut at = 0;
    while at < frames {
        let len = CHUNK.min(frames - at);
        for (i, slot) in work.iter_mut().enumerate().take(len) {
            let idx = at + i;
            let x0 = if b0[idx].is_finite() { b0[idx] as f64 } else { 0.0 };
            let x1 = if b1[idx].is_finite() { b1[idx] as f64 } else { 0.0 };
            if idx >= keep_from {
                let p = idx - keep_from;
                prev0[p] = x0 as f32;
                prev1[p] = x1 as f32;
            }
            *slot = [x0, x1];
        }
        #[cfg(target_arch = "aarch64")]
        // SAFETY: NEON is mandatory on aarch64; `i < len <= CHUNK` and active indices `< BANDS`.
        unsafe {
            use core::arch::aarch64::*;
            let ptr = work.as_mut_ptr().cast::<f64>();
            let mut ai = 0;
            while ai + 1 < n_act {
                let k0 = active[ai];
                let k1 = active[ai + 1];
                let [c0_b0, c0_b1, c0_b2, c0_a1, c0_a2] = s.filters[k0].unwrap_unchecked();
                let [c1_b0, c1_b1, c1_b2, c1_a1, c1_a2] = s.filters[k1].unwrap_unchecked();
                let vb00 = vdupq_n_f64(c0_b0);
                let vb01 = vdupq_n_f64(c0_b1);
                let vb02 = vdupq_n_f64(c0_b2);
                let va01 = vdupq_n_f64(c0_a1);
                let va02 = vdupq_n_f64(c0_a2);
                let mut x01 = vld1q_f64([st0[k0][0], st1[k0][0]].as_ptr());
                let mut x02 = vld1q_f64([st0[k0][1], st1[k0][1]].as_ptr());
                let mut y01 = vld1q_f64([st0[k0][2], st1[k0][2]].as_ptr());
                let mut y02 = vld1q_f64([st0[k0][3], st1[k0][3]].as_ptr());

                let vb10 = vdupq_n_f64(c1_b0);
                let vb11 = vdupq_n_f64(c1_b1);
                let vb12 = vdupq_n_f64(c1_b2);
                let va11 = vdupq_n_f64(c1_a1);
                let va12 = vdupq_n_f64(c1_a2);
                let mut x11 = vld1q_f64([st0[k1][0], st1[k1][0]].as_ptr());
                let mut x12 = vld1q_f64([st0[k1][1], st1[k1][1]].as_ptr());
                let mut y11 = vld1q_f64([st0[k1][2], st1[k1][2]].as_ptr());
                let mut y12 = vld1q_f64([st0[k1][3], st1[k1][3]].as_ptr());

                for i in 0..len {
                    let p = ptr.add(2 * i);
                    let v = vld1q_f64(p);
                    let o0 = vsubq_f64(
                        vsubq_f64(
                            vaddq_f64(vaddq_f64(vmulq_f64(vb00, v), vmulq_f64(vb01, x01)), vmulq_f64(vb02, x02)),
                            vmulq_f64(va01, y01),
                        ),
                        vmulq_f64(va02, y02),
                    );
                    x02 = x01;
                    x01 = v;
                    y02 = y01;
                    y01 = o0;

                    let o1 = vsubq_f64(
                        vsubq_f64(
                            vaddq_f64(vaddq_f64(vmulq_f64(vb10, o0), vmulq_f64(vb11, x11)), vmulq_f64(vb12, x12)),
                            vmulq_f64(va11, y11),
                        ),
                        vmulq_f64(va12, y12),
                    );
                    x12 = x11;
                    x11 = o0;
                    y12 = y11;
                    y11 = o1;
                    vst1q_f64(p, o1);
                }
                let mut t = [0.0f64; 2];
                vst1q_f64(t.as_mut_ptr(), x01);
                st0[k0][0] = t[0];
                st1[k0][0] = t[1];
                vst1q_f64(t.as_mut_ptr(), x02);
                st0[k0][1] = t[0];
                st1[k0][1] = t[1];
                vst1q_f64(t.as_mut_ptr(), y01);
                st0[k0][2] = t[0];
                st1[k0][2] = t[1];
                vst1q_f64(t.as_mut_ptr(), y02);
                st0[k0][3] = t[0];
                st1[k0][3] = t[1];

                vst1q_f64(t.as_mut_ptr(), x11);
                st0[k1][0] = t[0];
                st1[k1][0] = t[1];
                vst1q_f64(t.as_mut_ptr(), x12);
                st0[k1][1] = t[0];
                st1[k1][1] = t[1];
                vst1q_f64(t.as_mut_ptr(), y11);
                st0[k1][2] = t[0];
                st1[k1][2] = t[1];
                vst1q_f64(t.as_mut_ptr(), y12);
                st0[k1][3] = t[0];
                st1[k1][3] = t[1];
                ai += 2;
            }
            if ai < n_act {
                let k = active[ai];
                let [cb0, cb1, cb2, ca1, ca2] = s.filters[k].unwrap_unchecked();
                let vb0 = vdupq_n_f64(cb0);
                let vb1 = vdupq_n_f64(cb1);
                let vb2 = vdupq_n_f64(cb2);
                let va1 = vdupq_n_f64(ca1);
                let va2 = vdupq_n_f64(ca2);
                let mut x1 = vld1q_f64([st0[k][0], st1[k][0]].as_ptr());
                let mut x2 = vld1q_f64([st0[k][1], st1[k][1]].as_ptr());
                let mut y1 = vld1q_f64([st0[k][2], st1[k][2]].as_ptr());
                let mut y2 = vld1q_f64([st0[k][3], st1[k][3]].as_ptr());
                for i in 0..len {
                    let p = ptr.add(2 * i);
                    let v = vld1q_f64(p);
                    let o = vsubq_f64(
                        vsubq_f64(
                            vaddq_f64(vaddq_f64(vmulq_f64(vb0, v), vmulq_f64(vb1, x1)), vmulq_f64(vb2, x2)),
                            vmulq_f64(va1, y1),
                        ),
                        vmulq_f64(va2, y2),
                    );
                    x2 = x1;
                    x1 = v;
                    y2 = y1;
                    y1 = o;
                    vst1q_f64(p, o);
                }
                let mut t = [0.0f64; 2];
                vst1q_f64(t.as_mut_ptr(), x1);
                st0[k][0] = t[0];
                st1[k][0] = t[1];
                vst1q_f64(t.as_mut_ptr(), x2);
                st0[k][1] = t[0];
                st1[k][1] = t[1];
                vst1q_f64(t.as_mut_ptr(), y1);
                st0[k][2] = t[0];
                st1[k][2] = t[1];
                vst1q_f64(t.as_mut_ptr(), y2);
                st0[k][3] = t[0];
                st1[k][3] = t[1];
            }
        }
        #[cfg(not(target_arch = "aarch64"))]
        for &k in &active[..n_act] {
            if let Some([cb0, cb1, cb2, ca1, ca2]) = s.filters[k] {
                let (mut x01, mut x02, mut y01, mut y02) = (st0[k][0], st0[k][1], st0[k][2], st0[k][3]);
                let (mut x11, mut x12, mut y11, mut y12) = (st1[k][0], st1[k][1], st1[k][2], st1[k][3]);
                for pair in &mut work[..len] {
                    let v0 = pair[0];
                    let o0 = cb0 * v0 + cb1 * x01 + cb2 * x02 - ca1 * y01 - ca2 * y02;
                    x02 = x01;
                    x01 = v0;
                    y02 = y01;
                    y01 = o0;
                    pair[0] = o0;
                    let v1 = pair[1];
                    let o1 = cb0 * v1 + cb1 * x11 + cb2 * x12 - ca1 * y11 - ca2 * y12;
                    x12 = x11;
                    x11 = v1;
                    y12 = y11;
                    y11 = o1;
                    pair[1] = o1;
                }
                st0[k] = [x01, x02, y01, y02];
                st1[k] = [x11, x12, y11, y12];
            }
        }
        for i in 0..len {
            b0[at + i] = (work[i][0] * gain) as f32;
            b1[at + i] = (work[i][1] * gain) as f32;
        }
        at += len;
    }
}

pub struct Run {
    params: Params,
    fs: f64,
    channels: usize,
    enabled: bool,
    cur: Setting,
    cur_state: State,
    next: Setting,
    next_state: State,
    fade_len: usize,
    /// Frames into the running crossfade, `None` when not fading.
    fade: Option<usize>,
    pending: Option<f64>,
    /// The volume scalar of the current (or, while fading, the next) setting.
    volume: f64,
    started: bool,
    /// Previous host slice, channel-major. A new bank is primed from it.
    previous_input: Vec<f32>,
    previous_frames: usize,
}

impl Run {
    /// Builds the box at full volume (`mvsc` = 1).
    pub fn new(params: &Params, fs: f64, channels: usize) -> Run {
        let enabled = params.valid()
            && params.transitions_valid_at(fs)
            && fs.is_finite()
            && fs > 0.0
            && (1..=MAX_CHANNELS).contains(&channels);
        let fs_ok = if fs.is_finite() && fs > 0.0 { fs } else { 48_000.0 };
        let cur = resolve(params, 1.0, fs_ok);
        let fade_len = libm::round(FADE_S * fs_ok).max(1.0) as usize;
        Run {
            params: *params,
            fs: fs_ok,
            channels: channels.min(MAX_CHANNELS),
            enabled,
            cur,
            cur_state: [[[0.0; 4]; BANDS]; MAX_CHANNELS],
            next: cur,
            next_state: [[[0.0; 4]; BANDS]; MAX_CHANNELS],
            fade_len,
            fade: None,
            pending: None,
            volume: 1.0,
            started: false,
            previous_input: vec![0.0; MAX_CHANNELS * MAX_SLICE_FRAMES],
            previous_frames: 0,
        }
    }

    /// The graph's master volume scalar (`mvsc`). Takes effect at the next
    /// processed frame (at once before the first one, or after a reset).
    pub fn set_volume_scalar(&mut self, mvsc: f64) {
        if mvsc.is_finite() {
            self.pending = Some(mvsc);
            if !self.started {
                self.take_pending();
            }
        }
    }

    pub fn reset(&mut self) {
        if self.fade.take().is_some() {
            self.cur = self.next;
        }
        self.cur_state = [[[0.0; 4]; BANDS]; MAX_CHANNELS];
        self.next_state = self.cur_state;
        self.started = false;
        self.previous_frames = 0;
        self.take_pending();
    }

    pub fn latency(&self) -> usize {
        0
    }

    fn take_pending(&mut self) {
        let Some(v) = self.pending.take() else { return };
        let v = v.clamp(0.0, 1.0);
        let s = resolve(&self.params, v, self.fs);
        if !self.started {
            self.cur = s;
            self.next = s;
        } else if v != self.volume {
            // The unit fades on every change of the volume value, even one
            // that resolves to the same setting; that fade still holds off
            // the next change until it ends.
            self.next = s;
            self.next_state = [[[0.0; 4]; BANDS]; MAX_CHANNELS];
            for c in 0..self.channels {
                let history = &self.previous_input[c * MAX_SLICE_FRAMES..c * MAX_SLICE_FRAMES + self.previous_frames];
                for &x in history {
                    let _ = run_setting(&self.next, &mut self.next_state[c], x as f64);
                }
            }
            self.fade = Some(0);
        }
        self.volume = v;
    }

    pub fn process(&mut self, bufs: &mut [&mut [f32]], frames: usize) {
        if !self.enabled {
            return;
        }
        let ch = self.channels.min(bufs.len());
        let frames = bufs[..ch].iter().fold(frames, |n, b| n.min(b.len()));
        // Parameter changes are consumed only at render-call boundaries. A
        // change held during a fade therefore starts on the call after that
        // fade finishes, matching the unit's slice-based handoff.
        if self.fade.is_none() && self.pending.is_some() {
            self.take_pending();
        }
        if frames > 0 && ch == 2 && self.fade.is_none() {
            self.started = true;
            let (b0, rest) = bufs.split_at_mut(1);
            let (st0, st_rest) = self.cur_state.split_at_mut(1);
            let (prev0, prev_rest) = self.previous_input.split_at_mut(MAX_SLICE_FRAMES);
            run_setting_stereo_block(
                &self.cur,
                &mut st0[0],
                &mut st_rest[0],
                b0[0],
                rest[0],
                prev0,
                &mut prev_rest[..MAX_SLICE_FRAMES],
                frames,
            );
            self.previous_frames = frames.min(MAX_SLICE_FRAMES);
            return;
        }
        let keep_from = frames.saturating_sub(MAX_SLICE_FRAMES);
        for i in 0..frames {
            self.started = true;
            match self.fade {
                None => {
                    for (c, b) in bufs[..ch].iter_mut().enumerate() {
                        let x = if b[i].is_finite() { b[i] as f64 } else { 0.0 };
                        if i >= keep_from {
                            self.previous_input[c * MAX_SLICE_FRAMES + i - keep_from] = x as f32;
                        }
                        b[i] = run_setting(&self.cur, &mut self.cur_state[c], x) as f32;
                    }
                }
                Some(k) => {
                    let r = k as f64 / self.fade_len as f64;
                    for (c, b) in bufs[..ch].iter_mut().enumerate() {
                        let x = if b[i].is_finite() { b[i] as f64 } else { 0.0 };
                        if i >= keep_from {
                            self.previous_input[c * MAX_SLICE_FRAMES + i - keep_from] = x as f32;
                        }
                        let yo = run_setting(&self.cur, &mut self.cur_state[c], x);
                        let yn = run_setting(&self.next, &mut self.next_state[c], x);
                        b[i] = ((1.0 - r) * yo + r * yn) as f32;
                    }
                    if k + 1 >= self.fade_len {
                        self.cur = self.next;
                        self.cur_state = self.next_state;
                        self.fade = None;
                    } else {
                        self.fade = Some(k + 1);
                    }
                }
            }
        }
        self.previous_frames = frames.min(MAX_SLICE_FRAMES);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn synthetic() -> Params {
        let mut p = Params { breakpoints: [0.2, 0.4, 0.6, 0.8], ..Params::default() };
        for (i, e) in p.elements.iter_mut().enumerate() {
            e.gain_db = i as f64;
            e.bands[0] =
                Band { on: true, kind: Kind::LowShelf, freq_hz: 150.0, gain_db: 12.0 - 3.0 * i as f64, bw_oct: 0.5 };
        }
        p.elements[4].bands[7] = Band { on: true, kind: Kind::HighPass, freq_hz: 100.0, gain_db: 0.0, bw_oct: 0.5 };
        p
    }

    #[test]
    fn words_round_trip() {
        let p = synthetic();
        let mut w = [0.0; Params::WORDS];
        p.to_words(&mut w);
        assert_eq!(Params::from_words(&w), Some(p));
        w[1] = 0.9; // breakpoints out of order
        assert_eq!(Params::from_words(&w), None);
    }

    #[test]
    fn type_change_between_neighbours_is_refused() {
        let mut p = synthetic();
        p.elements[1].bands[0].kind = Kind::HighShelf;
        let mut w = [0.0; Params::WORDS];
        p.to_words(&mut w);
        assert_eq!(Params::from_words(&w), None);
    }

    #[test]
    fn resonant_shelf_has_requested_asymptotes_and_bandwidth() {
        for gain in [-12.0, -3.0, 6.0, 12.0] {
            let magnitude = |f: f64, bw| {
                let [b0, b1, b2, a1, a2] = design(Kind::ResonantLowShelf, 900.0, gain, bw, 48_000.0).unwrap();
                let w = 2.0 * core::f64::consts::PI * f / 48_000.0;
                let num = (b0 + b1 * cos(w) + b2 * cos(2.0 * w)).hypot(b1 * sin(w) + b2 * sin(2.0 * w));
                let den = (1.0 + a1 * cos(w) + a2 * cos(2.0 * w)).hypot(a1 * sin(w) + a2 * sin(2.0 * w));
                20.0 * libm::log10(num / den)
            };
            assert!((magnitude(0.0, 0.5) - gain).abs() < 1e-9);
            assert!(magnitude(24_000.0, 0.5).abs() < 1e-9);
            assert!((magnitude(900.0, 0.5) - gain / 2.0).abs() < 1e-9);
            assert!((magnitude(600.0, 0.5) - magnitude(600.0, 2.0)).abs() > 0.1);
        }
    }

    #[test]
    fn hostile_resonant_shelf_design_is_refused_at_the_stream_rate() {
        let mut p = synthetic();
        for e in &mut p.elements {
            e.bands[0] = Band { on: true, kind: Kind::ResonantLowShelf, freq_hz: 23_999.0, gain_db: 6.0, bw_oct: 10.0 };
        }
        assert!(!p.transitions_valid_at(48_000.0));
    }

    #[test]
    fn mixed_shelf_poles_remain_stable_and_endpoints_are_exact() {
        let a = design(Kind::ResonantLowShelf, 900.0, 6.0, 0.5, 48_000.0).unwrap();
        let b = design(Kind::LowShelf, 1800.0, 3.0, 0.5, 48_000.0).unwrap();
        assert_eq!(blend_shelves(a, b, 0.0), a);
        assert_eq!(blend_shelves(a, b, 1.0), b);
        for i in 1..100 {
            let c = blend_shelves(a, b, i as f64 / 100.0);
            assert!(c[4] > 0.0 && c[4] < 1.0);
            assert!(1.0 + c[3] + c[4] > 0.0 && 1.0 - c[3] + c[4] > 0.0);
        }
        let mut p = synthetic();
        p.elements[0].bands[0].kind = Kind::ResonantLowShelf;
        assert!(p.valid() && p.transitions_valid_at(48_000.0));
        p.elements[0].bands[0].gain_db = 0.0;
        assert!(!p.transitions_valid_at(48_000.0));
        p.elements[0].bands[0].gain_db = 6.0;
        p.elements[0].bands[0].bw_oct = 10.0;
        assert!(!p.transitions_valid_at(48_000.0));
    }

    #[test]
    fn element_gain_interpolates_in_db() {
        let p = synthetic();
        let s = resolve(&p, 0.3, 48_000.0);
        assert!((20.0 * libm::log10(s.gain) - 0.5).abs() < 1e-12);
        assert_eq!(resolve(&p, -1.0, 48_000.0), resolve(&p, 0.1, 48_000.0));
        assert_eq!(resolve(&p, 2.0, 48_000.0), resolve(&p, 1.0, 48_000.0));
    }

    #[test]
    fn high_pass_fade_floor() {
        let p = synthetic();
        // 5 % of the way into element 4: 5 Hz, held at the floor.
        let s = resolve(&p, 0.81, 48_000.0);
        let floor = design(Kind::HighPass, HP_FADE_FLOOR_HZ, 0.0, 0.5, 48_000.0);
        assert_eq!(s.filters[7], floor);
    }

    #[test]
    fn crossfade_is_linear_and_twenty_ms() {
        let mut p = Params { breakpoints: [0.2, 0.4, 0.6, 0.8], ..Params::default() };
        p.elements[4].gain_db = -12.0;
        let mut r = Run::new(&p, 48_000.0, 1);
        r.set_volume_scalar(0.8);
        let mut a = [0.5f32; 64];
        r.process(&mut [&mut a], 64);
        assert_eq!(a[63], 0.5);
        r.set_volume_scalar(1.0);
        let mut b = [0.5f32; 2000];
        r.process(&mut [&mut b], 2000);
        let g = db_to_lin(-12.0);
        assert_eq!(b[0], 0.5);
        assert!(((b[480] as f64) - 0.5 * (0.5 + 0.5 * g)).abs() < 1e-6);
        assert!(((b[960] as f64) - 0.5 * g).abs() < 1e-6);
    }

    #[test]
    fn a_volume_change_within_one_setting_still_holds_off_the_next() {
        let mut p = Params { breakpoints: [0.2, 0.4, 0.6, 0.8], ..Params::default() };
        p.elements[4].gain_db = -12.0;
        let mut r = Run::new(&p, 48_000.0, 1);
        r.set_volume_scalar(0.05);
        let mut a = [0.5f32; 64];
        r.process(&mut [&mut a], 64);
        r.set_volume_scalar(0.1); // same setting: a silent fade
        r.process(&mut [&mut a], 64);
        r.set_volume_scalar(1.0); // waits for that fade
        let mut b = [0.5f32; 896];
        r.process(&mut [&mut b], 896);
        assert_eq!(b[895], 0.5);
        let mut c = [0.5f32; 4];
        r.process(&mut [&mut c], 4);
        assert_eq!(c[0], 0.5);
        assert!(c[1] < 0.5);
    }

    #[test]
    fn new_bank_is_primed_from_the_previous_host_slice() {
        let p = synthetic();
        let mut r = Run::new(&p, 48_000.0, 1);
        let input: [f32; 64] = core::array::from_fn(|i| i as f32 / 64.0 - 0.5);
        let mut rendered = input;
        r.process(&mut [&mut rendered], input.len());

        r.set_volume_scalar(0.8);
        r.take_pending();

        let next = resolve(&p, 0.8, 48_000.0);
        let mut expected = [[0.0; 4]; BANDS];
        for x in input {
            let _ = run_setting(&next, &mut expected, x as f64);
        }
        assert_eq!(r.next_state[0], expected);
        assert_ne!(r.next_state[0], r.cur_state[0]);
    }

    #[test]
    fn non_finite_input_is_silence() {
        let mut r = Run::new(&synthetic(), 48_000.0, 2);
        let mut a = [f32::NAN, 0.0, f32::INFINITY, 0.0];
        let mut b = [0.0f32; 4];
        r.process(&mut [&mut a, &mut b], 4);
        assert!(a.iter().all(|x| x.is_finite()));
    }
}
