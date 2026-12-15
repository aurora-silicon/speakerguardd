// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! The per-microphone noise-floor suppressor (`aufx/sens`).
//!
//! It runs on the graph's blocks of `hop` samples per microphone with its
//! own short-time transform: a frame of `2 hop` samples (the previous block
//! and this one), the power-complementary [`super::Window::Quadrant`]
//! window, `hop + 1` bins, and `hop` samples of latency. Per frame and
//! microphone (`k` a bin, `M` the minimum length, ID 12):
//!
//! ```text
//! P(k)  = |X(k)|^2 / (2 hop Pw)            periodogram of the windowed frame
//!                                          over the window's mean power Pw
//! B(k)  = (1/M) sum P(k .. k+M-1)          box over M bins from k up
//!                                          (zeros past Nyquist)
//! S(k)  = a_s S(k) + (1 - a_s) B(k)        a_s = exp(-hop/(Fs tau_s))
//! N(k)  = profile_m(k + 1) * multiplier    (the last bin: its own entry)
//! g(k)  = clip(S / (S + N), floor, 1)
//! ```
//!
//! then the artifact step (when enabled), the gain smoother
//! `G = a_g G + (1 - a_g) g` (`a_g = exp(-hop/(Fs tau_g))`), and
//! `Y(k) = X(k) G(k) output`, `X` the windowed frame's spectrum.
//!
//! **Artifact step.** Every box of this unit is "centred" `(M - 1) / 2`
//! bins above the bin it writes: a box of `L` bins for bin `k` averages
//! `k - (L - M)/2 .. k + (L + M)/2 - 1`, counting zeros below DC and past
//! Nyquist (the PSD box above is the `L = M` case). The retained-signal
//! probability of the frame is `p = sum g^2 S / sum S`. While `p` is at
//! or over the threshold the gain is not smoothed in frequency; under it
//! the gain is boxed over `L = 2 M - 1 + 2 round(2 scale (threshold - p)
//! / threshold)` bins. With the aggressive switch the gain is multiplied
//! by the box of the local mask `1 / (1 + exp(-MASK_SLOPE (g - threshold)))`
//! (`L` bins under the threshold, `M` bins otherwise). The result is
//! clipped to `[floor, 1]` again.
//!
//! **Placement.** Before the chain's analysis transform the unit runs on
//! time-domain blocks as above ([`Run::process`]). After it (a graph wiring
//! the analysis spectra into the unit) it takes each microphone's analysis
//! spectrum as `X` directly ([`Run::process_spectrum`]): the same frame
//! (the chain's frames fall on the graph's blocks), the same periodogram
//! and gain law, and no transform pair of its own, so no block of latency.
//!
//! TODO(SPEC): the clean behaviour summary fixes the law above up to the
//! estimator and the artifact step's exact shape. The periodogram with its
//! `M`-bin box, the box placement, the threshold switch of the gain box,
//! the mask's input and slope ([`MASK_SLOPE`]) and the profile's one-bin
//! offset are the best fit to black-box renders of the installed unit
//! (impulses exact; stationary noise 0.25 to 1 dB over the profile within
//! about 27 dB difference SNR per frame), not a specification. Stationary
//! narrow-band peaks (a held tone) come out about 0.4 dB louder than the
//! unit, which pulls them down within about 100 ms by a mechanism not
//! identified yet.

use super::fft::{Complex, Fft};
use super::Window;
use alloc::vec;
use alloc::vec::Vec;

/// The local mask's slope (per unit of gain). Fitted, see the module notes.
pub const MASK_SLOPE: f64 = 15.0;
/// Cap on per-bin periodogram power so prefix sums across all bins never
/// overflow f64 to `inf - inf = NaN`. Far above any f32 sample squared.
const MAX_BIN_POWER: f64 = 1e290;

/// The suppressor's compiled parameters (the strip preset's global scope,
/// IDs 0..13, and the bound noise profile).
#[derive(Clone, Debug, PartialEq)]
pub struct Sens {
    pub mics: usize,
    /// Block, and half the frame.
    pub hop: usize,
    /// ID 0: pass the input through (still `hop` samples late).
    pub bypass: bool,
    /// ID 3, ms.
    pub signal_ms: f64,
    /// ID 4, ms.
    pub gain_ms: f64,
    /// ID 5, dB.
    pub output_db: f64,
    /// ID 6, dB.
    pub floor_db: f64,
    /// ID 7, linear on power.
    pub multiplier: f64,
    /// ID 9.
    pub artifact: bool,
    /// ID 10.
    pub threshold: f64,
    /// ID 11.
    pub scale: f64,
    /// ID 12, bins: the PSD box and the base of the artifact step's boxes.
    pub min_len: usize,
    /// ID 13.
    pub aggressive: bool,
    /// Noise power per microphone and bin, `m * bins + k`, in the PSD's
    /// sample-squared normalization.
    pub profile: Vec<f64>,
}

impl Sens {
    pub fn bins(&self) -> usize {
        self.hop + 1
    }

    pub fn valid(&self, mics: usize, fs: f64) -> bool {
        let fin = |v: f64| v.is_finite();
        self.mics == mics
            && (2..=super::MAX_HOP).contains(&self.hop)
            && Fft::new(2 * self.hop).is_some()
            && fin(self.signal_ms)
            && (0.0..=10_000.0).contains(&self.signal_ms)
            && fin(self.gain_ms)
            && (0.0..=10_000.0).contains(&self.gain_ms)
            && fin(self.output_db)
            && self.output_db.abs() <= super::MAX_GAIN_DB
            && fin(self.floor_db)
            && self.floor_db <= 0.0
            && self.floor_db >= -200.0
            && fin(self.multiplier)
            && self.multiplier >= 0.0
            && fin(self.threshold)
            && (0.0..=1.0).contains(&self.threshold)
            && fin(self.scale)
            && (0.0..=1000.0).contains(&self.scale)
            && (1..=self.hop).contains(&self.min_len)
            && self.profile.len() == mics * self.bins()
            && self.profile.iter().all(|v| v.is_finite() && *v >= 0.0)
            && fs > 0.0
    }
}

/// Smoothing coefficient `exp(-hop / (Fs tau))`; 0 for no smoothing.
fn coef(hop: usize, fs: f64, ms: f64) -> f64 {
    if ms <= 0.0 {
        0.0
    } else {
        libm::exp(-(hop as f64) / (fs * ms / 1000.0))
    }
}

/// The running suppressor. Every buffer is made in [`Run::new`].
pub struct Run {
    p: Sens,
    fft: Fft,
    window: Vec<f64>,
    /// `1 / (2 hop Pw)`, `Pw` the window's mean power.
    pnorm: f64,
    a_s: f64,
    a_g: f64,
    floor: f64,
    out: f64,
    /// Per mic, the previous block.
    prev: Vec<Vec<f64>>,
    /// Per mic, the synthesis overlap (second half of the last frame).
    ola: Vec<Vec<f64>>,
    /// Per mic and bin, the signal PSD and the smoothed gain.
    s: Vec<f64>,
    g: Vec<f64>,
    // scratch
    frame: Vec<Complex>,
    raw: Vec<f64>,
    mask: Vec<f64>,
    /// Prefix sums for the boxes (`bins + 1`).
    cum: Vec<f64>,
    tmp: Vec<f64>,
}

impl Run {
    /// `None` if the transform cannot be built. Not real time.
    pub fn new(p: &Sens, fs: f64) -> Option<Run> {
        let n = 2 * p.hop;
        let window: Vec<f64> = (0..n).map(|i| Window::Quadrant.at(i, n, false)).collect();
        Self::with_window(p, fs, window)
    }

    /// As [`Run::new`], with the frame's window given (`2 hop` samples):
    /// the periodogram's normalization is that window's mean power. The
    /// frequency-placed stage passes the chain's analysis window, whose
    /// spectra it is given ([`Run::process_spectrum`]). Not real time.
    pub fn with_window(p: &Sens, fs: f64, window: Vec<f64>) -> Option<Run> {
        let n = 2 * p.hop;
        let bins = p.bins();
        if window.len() != n {
            return None;
        }
        let wpow = window.iter().map(|w| w * w).sum::<f64>() / n as f64;
        if !(wpow.is_finite() && wpow > 0.0) {
            return None;
        }
        Some(Run {
            fft: Fft::new(n)?,
            window,
            pnorm: 1.0 / (n as f64 * wpow),
            a_s: coef(p.hop, fs, p.signal_ms),
            a_g: coef(p.hop, fs, p.gain_ms),
            floor: libm::pow(10.0, p.floor_db / 20.0),
            out: libm::pow(10.0, p.output_db / 20.0),
            prev: vec![vec![0.0; p.hop]; p.mics],
            ola: vec![vec![0.0; p.hop]; p.mics],
            s: vec![0.0; p.mics * bins],
            g: vec![1.0; p.mics * bins],
            frame: vec![Complex::ZERO; n],
            raw: vec![0.0; bins],
            mask: vec![0.0; bins],
            cum: vec![0.0; bins + 1],
            tmp: vec![0.0; bins],
            p: p.clone(),
        })
    }

    pub fn reset(&mut self) {
        self.prev.iter_mut().chain(self.ola.iter_mut()).for_each(|v| v.fill(0.0));
        self.s.fill(0.0);
        self.g.fill(1.0);
    }

    /// `src` boxed over `len` bins into `dst`: bin `k` gets the sum of
    /// `src[k - back ..= k - back + len - 1]` over `len`, the bins outside
    /// `0..bins` counting as zeros. `cum` holds `bins + 1` prefix sums.
    fn boxed(cum: &mut [f64], src: &[f64], dst: &mut [f64], len: usize, back: usize) {
        let bins = src.len();
        cum[0] = 0.0;
        for k in 0..bins {
            cum[k + 1] = cum[k] + src[k];
        }
        let inv = 1.0 / len as f64;
        for (k, d) in dst.iter_mut().enumerate() {
            // [lo, hi) clipped to the bins
            let lo = k.saturating_sub(back).min(bins);
            let hi = (k + len).saturating_sub(back).min(bins);
            *d = if hi > lo { (cum[hi] - cum[lo]) * inv } else { 0.0 };
        }
    }

    /// The periodogram of `frame` (the windowed frame's spectrum) into
    /// `raw`, boxed over the minimum length from each bin up.
    fn psd(&mut self) {
        Self::periodogram(&self.frame, self.pnorm, &mut self.tmp);
        Self::boxed(&mut self.cum, &self.tmp, &mut self.raw, self.p.min_len, 0);
    }

    /// `|x(k)|^2 pnorm` into `dst` (as many bins as `dst` holds).
    fn periodogram(x: &[Complex], pnorm: f64, dst: &mut [f64]) {
        for (t, c) in dst.iter_mut().zip(x) {
            if !c.re.is_finite() || !c.im.is_finite() {
                *t = 0.0;
            } else {
                let p = (c.re * c.re + c.im * c.im) * pnorm;
                *t = if p.is_finite() { p.min(MAX_BIN_POWER) } else { MAX_BIN_POWER };
            }
        }
    }

    /// The gain of one frame for mic `m` from `raw` into `g`.
    fn gain(&mut self, m: usize) {
        let bins = self.p.bins();
        let s = &mut self.s[m * bins..(m + 1) * bins];
        let prof = &self.p.profile[m * bins..(m + 1) * bins];
        // the profile sits one bin up (measured; see the module notes)
        let shifted = prof[1..].iter().chain(&prof[bins - 1..]);
        for ((sv, r), (t, nz)) in s.iter_mut().zip(&self.raw).zip(self.tmp.iter_mut().zip(shifted)) {
            *sv = self.a_s * *sv + (1.0 - self.a_s) * r;
            let noise = nz * self.p.multiplier;
            *t = if !noise.is_finite() {
                self.floor
            } else {
                let d = *sv + noise;
                if !d.is_finite() {
                    if *sv >= noise {
                        1.0
                    } else {
                        self.floor
                    }
                } else if d > 0.0 {
                    (*sv / d).clamp(self.floor, 1.0)
                } else {
                    1.0
                }
            };
        }
        if self.p.artifact {
            let (mut kept, mut all) = (0.0, 0.0);
            for (t, sv) in self.tmp.iter().zip(s.iter()) {
                kept += t * t * sv;
                all += sv;
            }
            let prob =
                if all > 0.0 && all.is_finite() && kept.is_finite() { (kept / all).clamp(0.0, 1.0) } else { 1.0 };
            let ml = self.p.min_len;
            let thr = self.p.threshold;
            // under the threshold: the gain and mask boxes grow
            let low = prob < thr && thr > 0.0;
            let len =
                if low { 2 * ml - 1 + 2 * libm::round(2.0 * self.p.scale * (thr - prob) / thr) as usize } else { ml };
            let back = (len - ml) / 2;
            if self.p.aggressive {
                for (mk, t) in self.raw.iter_mut().zip(&self.tmp) {
                    *mk = 1.0 / (1.0 + libm::exp(-MASK_SLOPE * (t - thr)));
                }
                Self::boxed(&mut self.cum, &self.raw, &mut self.mask, len, back);
            } else {
                self.mask.fill(1.0);
            }
            if low {
                self.raw.copy_from_slice(&self.tmp);
                Self::boxed(&mut self.cum, &self.raw, &mut self.tmp, len, back);
            }
            for (t, mk) in self.tmp.iter_mut().zip(&self.mask) {
                *t = (*t * mk).clamp(self.floor, 1.0);
            }
        }
        let g = &mut self.g[m * bins..(m + 1) * bins];
        for (gv, t) in g.iter_mut().zip(&self.tmp) {
            *gv = self.a_g * *gv + (1.0 - self.a_g) * t;
        }
    }

    /// The frequency-placed suppressor: mic `m`'s spectrum of one analysis
    /// frame (`x[..hop + 1]`, the frame windowed by the window this run was
    /// made with), suppressed in place. The same law, frame and arithmetic
    /// as [`Run::process`] on that frame, without its own transform pair and
    /// so without its block of latency. DC and Nyquist come out real, as the
    /// time-domain stage's inverse transform makes them. A bypassed stage is
    /// refused by the compiler here (its timing on the spectrum is not
    /// characterised) and passes the spectrum unchanged. Real time.
    pub fn process_spectrum(&mut self, m: usize, x: &mut [Complex]) {
        let hop = self.p.hop;
        let bins = self.p.bins();
        if m >= self.p.mics || x.len() < bins || self.p.bypass {
            return;
        }
        for v in &mut x[..bins] {
            if !v.re.is_finite() || !v.im.is_finite() {
                *v = Complex::ZERO;
            }
        }
        Self::periodogram(&x[..bins], self.pnorm, &mut self.tmp);
        Self::boxed(&mut self.cum, &self.tmp, &mut self.raw, self.p.min_len, 0);
        self.gain(m);
        let g = &self.g[m * bins..(m + 1) * bins];
        x[0] = Complex::new(x[0].re * g[0] * self.out, 0.0);
        x[hop] = Complex::new(x[hop].re * g[hop] * self.out, 0.0);
        for (v, gk) in x[1..hop].iter_mut().zip(&g[1..hop]) {
            let s = gk * self.out;
            *v = Complex::new(v.re * s, v.im * s);
        }
    }

    /// One block of `hop` samples per microphone, in place: the output is
    /// the input `hop` samples late, suppressed. Real time.
    pub fn process(&mut self, blocks: &mut [Vec<f32>]) {
        let hop = self.p.hop;
        let n = 2 * hop;
        let bins = self.p.bins();
        for (m, blk) in blocks.iter_mut().enumerate().take(self.p.mics) {
            let blk = &mut blk[..hop];
            // A non-finite sample would stay in the smoothers and the
            // overlap-add for good: take it as silence, as the engine does
            // ahead of its stages (this keeps a direct caller safe too).
            for x in blk.iter_mut().filter(|x| !x.is_finite()) {
                *x = 0.0;
            }
            if self.p.bypass {
                for (x, p) in blk.iter_mut().zip(self.prev[m].iter_mut()) {
                    let v = f64::from(*x);
                    *x = *p as f32;
                    *p = v;
                }
                continue;
            }
            for (i, (fr, w)) in self.frame.iter_mut().zip(&self.window).enumerate() {
                let v = if i < hop { self.prev[m][i] } else { f64::from(blk[i - hop]) };
                *fr = Complex::new(w * v, 0.0);
            }
            for (p, x) in self.prev[m].iter_mut().zip(blk.iter()) {
                *p = f64::from(*x);
            }
            self.fft.forward(&mut self.frame);
            self.psd();
            self.gain(m);
            let g = &self.g[m * bins..(m + 1) * bins];
            self.frame[0] = Complex::new(self.frame[0].re * g[0] * self.out, 0.0);
            self.frame[hop] = Complex::new(self.frame[hop].re * g[hop] * self.out, 0.0);
            for (k, gk) in g.iter().enumerate().take(hop).skip(1) {
                let v = self.frame[k];
                let s = gk * self.out;
                self.frame[k] = Complex::new(v.re * s, v.im * s);
                self.frame[n - k] = self.frame[k].conj();
            }
            self.fft.inverse(&mut self.frame);
            let ola = &mut self.ola[m];
            for (i, (x, o)) in blk.iter_mut().zip(ola.iter_mut()).enumerate() {
                *x = (*o + self.frame[i].re * self.window[i]) as f32;
                *o = self.frame[i + hop].re * self.window[i + hop];
            }
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    pub(crate) fn params(mics: usize, hop: usize) -> Sens {
        Sens {
            mics,
            hop,
            bypass: false,
            signal_ms: 12.0,
            gain_ms: 6.0,
            output_db: 0.0,
            floor_db: -10.0,
            multiplier: 1.4,
            artifact: true,
            threshold: 0.35,
            scale: 9.0,
            min_len: 4,
            aggressive: true,
            profile: vec![1e-10; mics * (hop + 1)],
        }
    }

    fn noise(n: usize, amp: f64, seed: u64) -> Vec<f32> {
        let mut s = seed;
        (0..n)
            .map(|_| {
                // sum of 4 uniforms, about unit variance after scaling
                let mut acc = 0.0;
                for _ in 0..4 {
                    s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                    acc += (s >> 11) as f64 / (1u64 << 53) as f64 - 0.5;
                }
                (acc * amp * 1.732) as f32
            })
            .collect()
    }

    fn run(p: &Sens, x: &[Vec<f32>]) -> Vec<Vec<f32>> {
        let mut r = Run::new(p, 48_000.0).unwrap();
        let mut y: Vec<Vec<f32>> = x.to_vec();
        let hop = p.hop;
        let mut blocks = vec![vec![0.0f32; hop]; p.mics];
        for at in (0..x[0].len() / hop).map(|b| b * hop) {
            for (b, c) in blocks.iter_mut().zip(x) {
                b.copy_from_slice(&c[at..at + hop]);
            }
            r.process(&mut blocks);
            for (yc, b) in y.iter_mut().zip(&blocks) {
                yc[at..at + hop].copy_from_slice(b);
            }
        }
        y
    }

    fn rms(x: &[f32]) -> f64 {
        (x.iter().map(|v| f64::from(*v).powi(2)).sum::<f64>() / x.len() as f64).sqrt()
    }

    #[test]
    fn non_finite_input_is_silence_and_the_state_recovers() {
        let p = params(2, 480);
        let mut x = vec![noise(48_000, 0.05, 3), noise(48_000, 0.05, 4)];
        for v in &mut x[0][4_800..4_900] {
            *v = f32::NAN;
        }
        x[1][9_600] = f32::INFINITY;
        x[1][9_601] = f32::NEG_INFINITY;
        let y = run(&p, &x);
        assert!(y.iter().all(|c| c.iter().all(|v| v.is_finite())));
        // well after the bad samples the output tracks the clean input again
        let clean = run(&p, &[noise(48_000, 0.05, 3), noise(48_000, 0.05, 4)]);
        for (a, b) in y.iter().zip(&clean) {
            let tail = 38_400..48_000;
            assert!((rms(&a[tail.clone()]) / rms(&b[tail])).ln().abs() < 0.01);
        }
    }

    #[test]
    fn the_quadrant_window_is_power_complementary_and_near_vorbis() {
        for n in 0..480 {
            let a = Window::Quadrant.at(n, 960, false);
            let b = Window::Quadrant.at(n + 480, 960, false);
            assert!((a * a + b * b - 1.0).abs() < 1e-12);
            assert!((a - Window::Vorbis.at(n, 960, false)).abs() < 0.01);
        }
    }

    #[test]
    fn loud_signals_pass_one_block_late_and_noise_falls_to_the_floor() {
        let p = params(2, 480);
        let n = 48_000;
        // loud: noise with no energy near Nyquist (the artifact step's
        // boxcar ends at Nyquist, which tapers the top few bins)
        let white = noise(n + 3, 1e-2, 1);
        let loud: Vec<f32> = white.windows(4).map(|w| w.iter().sum::<f32>() / 4.0).collect();
        let quiet = noise(n, 1e-7, 2);
        let y = run(&p, &[loud.clone(), quiet.clone()]);
        // loud: the input 480 samples late, within a small error
        let err: Vec<f32> = (10_000..n).map(|i| y[0][i] - loud[i - 480]).collect();
        assert!(rms(&err) < 1e-3 * rms(&loud), "loud error {}", rms(&err) / rms(&loud));
        // quiet (well under the profile): attenuated to the floor gain
        let g = rms(&y[1][10_000..]) / rms(&quiet[10_000 - 480..n - 480]);
        assert!((20.0 * g.log10() + 10.0).abs() < 0.2, "quiet gain {} dB", 20.0 * g.log10());
    }

    #[test]
    fn the_frequency_placed_stage_is_the_same_law_on_the_same_frames() {
        // the time-domain stage frames [previous block, this block]; the
        // frequency-placed one is handed that frame's windowed spectrum
        let p = params(2, 480);
        let mut t = Run::new(&p, 48_000.0).unwrap();
        let w: Vec<f64> = (0..960).map(|i| Window::Quadrant.at(i, 960, false)).collect();
        let mut f = Run::with_window(&p, 48_000.0, w.clone()).unwrap();
        let mut fft = Fft::new(960).unwrap();
        // noise near the profile level with a level step, so the gain moves
        let x: Vec<Vec<f32>> = (0..2)
            .map(|c| {
                let mut v = noise(48_000, 1e-5, 10 + c as u64);
                v[24_000..].iter_mut().for_each(|s| *s *= 30.0);
                v
            })
            .collect();
        let mut blocks = vec![vec![0.0f32; 480]; 2];
        let mut spec = vec![Complex::ZERO; 960];
        for b in 0..x[0].len() / 480 {
            for (blk, c) in blocks.iter_mut().zip(&x) {
                blk.copy_from_slice(&c[b * 480..(b + 1) * 480]);
            }
            t.process(&mut blocks);
            for (m, c) in x.iter().enumerate() {
                for (i, v) in spec.iter_mut().enumerate() {
                    let at = (b * 480 + i).checked_sub(480);
                    let s = at.map_or(0.0, |a| f64::from(c[a]));
                    *v = Complex::new(s * w[i], 0.0);
                }
                fft.forward(&mut spec);
                let before: Vec<Complex> = spec[..481].to_vec();
                f.process_spectrum(m, &mut spec);
                // the same gain, bit for bit, applied to the same spectrum
                let g = &f.g[m * 481..(m + 1) * 481];
                assert_eq!(g, &t.g[m * 481..(m + 1) * 481], "block {b} mic {m}");
                for k in 1..480 {
                    let want = before[k].re * g[k];
                    assert_eq!(spec[k].re, want, "block {b} mic {m} bin {k}");
                }
                assert_eq!((spec[0].im, spec[480].im), (0.0, 0.0));
            }
        }
        // and the gain did move: the floor before the step, near 1 after
        let g = &f.g[..481];
        assert!(g[100] > 0.9, "{}", g[100]);
    }

    #[test]
    fn a_window_of_the_wrong_length_or_no_power_is_refused() {
        let p = params(1, 480);
        assert!(Run::with_window(&p, 48_000.0, vec![1.0; 959]).is_none());
        assert!(Run::with_window(&p, 48_000.0, vec![0.0; 960]).is_none());
    }

    #[test]
    fn bypass_is_a_pure_block_delay() {
        let mut p = params(1, 240);
        p.bypass = true;
        let x = noise(4800, 0.1, 3);
        let y = run(&p, core::slice::from_ref(&x));
        assert!((240..4800).all(|i| y[0][i] == x[i - 240]));
    }

    #[test]
    fn the_psd_of_white_noise_is_flat_at_its_variance() {
        let p = params(1, 480);
        let mut r = Run::new(&p, 48_000.0).unwrap();
        let x = noise(960, 0.1, 4);
        for (f, (v, w)) in r.frame.iter_mut().zip(x.iter().zip(&r.window)) {
            *f = Complex::new(f64::from(*v) * w, 0.0);
        }
        let var = x.iter().map(|v| f64::from(*v).powi(2)).sum::<f64>() / 960.0;
        r.fft.forward(&mut r.frame);
        r.psd();
        // the box ends at Nyquist: the top bins see zeros
        let mean = r.raw[1..470].iter().sum::<f64>() / 469.0;
        assert!((mean / var - 1.0).abs() < 0.1, "{mean} vs {var}");
        // a box of a periodogram: positive, centred on the variance
        let mut v: Vec<f64> = r.raw[..470].iter().map(|v| v / var).collect();
        assert!(v.iter().all(|x| *x > 0.0));
        v.sort_by(f64::total_cmp);
        assert!(v[235] > 0.6 && v[235] < 1.4, "median {}", v[235]);
    }

    #[test]
    fn the_boxes_count_zeros_outside_the_bins() {
        let src = [1.0, 2.0, 3.0, 4.0, 5.0];
        let mut dst = [0.0; 5];
        let mut cum = [0.0; 6];
        // from each bin up
        Run::boxed(&mut cum, &src, &mut dst, 3, 0);
        let want = [2.0, 3.0, 4.0, 9.0 / 3.0, 5.0 / 3.0];
        for (d, w) in dst.iter().zip(want) {
            assert!((d - w).abs() < 1e-12, "{dst:?}");
        }
        // reaching one bin below
        Run::boxed(&mut cum, &src, &mut dst, 3, 1);
        let want = [1.0, 2.0, 3.0, 4.0, 3.0];
        for (d, w) in dst.iter().zip(want) {
            assert!((d - w).abs() < 1e-12, "{dst:?}");
        }
        // longer than the bins
        Run::boxed(&mut cum, &src, &mut dst, 9, 4);
        assert!(dst.iter().all(|d| *d <= 15.0 / 9.0 + 1e-12));
        assert!((dst[4] - 15.0 / 9.0).abs() < 1e-12, "{dst:?}");
    }

    #[test]
    fn process_spectrum_sanitizes_nonfinite_and_overflowing_bins_and_recovers() {
        let mut p = params(1, 480);
        let mut r = Run::new(&p, 48_000.0).unwrap();
        let bins = p.bins();
        for bad in [Complex::new(f64::NAN, 0.0), Complex::new(f64::INFINITY, -1.0), Complex::new(1e200, 1e200)] {
            let mut spec = vec![Complex::new(1.0, 0.5); bins];
            spec[10] = bad;
            r.process_spectrum(0, &mut spec);
            assert!(spec.iter().all(|c| c.re.is_finite() && c.im.is_finite()), "non-finite output after {bad:?}");
            assert!(r.s.iter().all(|v| v.is_finite()), "non-finite PSD state after {bad:?}");
            assert!(r.g.iter().all(|v| v.is_finite()), "non-finite gain state after {bad:?}");
            // Subsequent clean block must remain finite across all bins.
            let mut clean = vec![Complex::new(0.25, -0.25); bins];
            r.process_spectrum(0, &mut clean);
            assert!(clean.iter().all(|c| c.re.is_finite() && c.im.is_finite()));
        }
        // Extreme finite profile * multiplier that overflows f64 must clamp to floor, never NaN.
        p.profile.fill(f64::MAX);
        p.multiplier = 2.0;
        assert!(p.valid(1, 48_000.0));
        let mut r = Run::new(&p, 48_000.0).unwrap();
        let mut spec = vec![Complex::new(1e200, 0.0); bins];
        r.process_spectrum(0, &mut spec);
        assert!(spec.iter().all(|c| c.re.is_finite() && c.im.is_finite()));
        assert!(r.g.iter().all(|v| v.is_finite()));
    }
}
