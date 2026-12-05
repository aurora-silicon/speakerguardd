// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! A small mixed-radix complex FFT (radices 2, 3, 4 and 5), for the
//! microphone chain's short-time transform.
//!
//! Decimation in time: the input is permuted once by mixed-radix digit
//! reversal, then each stage combines `p` sub-transforms of length `m` into
//! one of length `p m` in place, with a direct `p`-point DFT per butterfly.
//! Every table is made in [`Fft::new`]; [`Fft::forward`] and
//! [`Fft::inverse`] do not allocate. Arithmetic is f64.
//!
//! Forward is unscaled (`X[k] = sum x[n] e^{-2 pi i k n / N}`); inverse
//! scales by `1/N`, so `inverse(forward(x)) == x`.
//!
//! Two bodies compute the same transform:
//!
//! * the scalar reference ([`Fft::forward_scalar`], [`Fft::inverse_scalar`]):
//!   a direct `p`-point DFT per butterfly, its twiddles looked up per
//!   product;
//! * the fast body ([`Fft::forward_fast`], [`Fft::inverse_fast`]): the same
//!   factorization and digit reversal, each stage's twiddles in a table made
//!   by [`Fft::new`] (the same values) and dedicated radix-2, 3, 4 and 5
//!   butterflies. On aarch64 its complex arithmetic is NEON, one `f64x2`
//!   per complex value (FMA in the twiddle products); elsewhere it is plain
//!   f64. The inverse is `conj(forward(conj x)) / N`.
//!
//! [`Fft::forward`] and [`Fft::inverse`] are the fast body on aarch64 and
//! the scalar reference elsewhere, so other hosts compute exactly what they
//! did before the fast body existed. The two bodies differ only in rounding
//! (re-associated butterflies, FMA): for unit-scale input the difference is
//! below `1e-13` of the transform's largest magnitude at every size up to
//! [`MAX_SIZE`] (tested), far under the chain's f32 sample resolution.

use alloc::vec;
use alloc::vec::Vec;

/// Largest transform the chain builds (a 1024-bin analysis frame).
pub const MAX_SIZE: usize = 4096;
const MAX_STAGES: usize = 16;

/// `repr(C)`: the fast body loads a value as one `f64x2` (`re`, `im`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[repr(C)]
pub struct Complex {
    pub re: f64,
    pub im: f64,
}

impl Complex {
    pub const ZERO: Complex = Complex { re: 0.0, im: 0.0 };
    #[inline]
    pub fn new(re: f64, im: f64) -> Complex {
        Complex { re, im }
    }
    #[inline]
    pub fn times(self, o: Complex) -> Complex {
        Complex { re: self.re * o.re - self.im * o.im, im: self.re * o.im + self.im * o.re }
    }
    #[inline]
    pub fn plus(self, o: Complex) -> Complex {
        Complex { re: self.re + o.re, im: self.im + o.im }
    }
    #[inline]
    pub fn conj(self) -> Complex {
        Complex { re: self.re, im: -self.im }
    }
}

#[derive(Clone, Debug)]
pub struct Fft {
    n: usize,
    /// Radices, outermost first.
    factors: [usize; MAX_STAGES],
    stages: usize,
    /// `perm[i]`: the input index that lands at position `i`.
    perm: Vec<usize>,
    /// `e^{-2 pi i j / N}` for `j` in `0..N`.
    twiddle: Vec<Complex>,
    /// The fast body's twiddles, stage by stage in its order (innermost
    /// first), then `k` in `0..m`, then `q` in `1..p`: `W^{q k N / (p m)}`
    /// as `[re, re, -im, im]` (the two `f64x2` factors of a product).
    stage_tw: Vec<[f64; 4]>,
    scratch: Vec<Complex>,
}

impl Fft {
    /// `None` unless `n` is in `1..=MAX_SIZE` and has no prime factor above 5.
    pub fn new(n: usize) -> Option<Fft> {
        if n == 0 || n > MAX_SIZE {
            return None;
        }
        let mut factors = [0usize; MAX_STAGES];
        let mut stages = 0;
        let mut rest = n;
        for p in [4usize, 2, 3, 5] {
            while rest % p == 0 {
                if stages == MAX_STAGES {
                    return None;
                }
                factors[stages] = p;
                stages += 1;
                rest /= p;
            }
        }
        if rest != 1 {
            return None;
        }
        // digit reversal: n = r0 + p0 (r1 + p1 (r2 + ...)) lands at
        // r0 M0 + r1 M1 + ..., M_i = N / (p0 ... p_i)
        let mut perm = vec![0usize; n];
        for src in 0..n {
            let (mut v, mut m, mut pos) = (src, n, 0usize);
            for &p in &factors[..stages] {
                m /= p;
                pos += (v % p) * m;
                v /= p;
            }
            perm[pos] = src;
        }
        let twiddle: Vec<Complex> = (0..n)
            .map(|j| {
                let a = -2.0 * core::f64::consts::PI * j as f64 / n as f64;
                Complex::new(libm::cos(a), libm::sin(a))
            })
            .collect();
        let mut stage_tw = Vec::new();
        let mut m = 1usize;
        for s in (0..stages).rev() {
            let p = factors[s];
            let step = n / (p * m);
            for k in 0..m {
                for q in 1..p {
                    let t = twiddle[(q * k * step) % n];
                    stage_tw.push([t.re, t.re, -t.im, t.im]);
                }
            }
            m *= p;
        }
        Some(Fft { n, factors, stages, perm, twiddle, stage_tw, scratch: vec![Complex::ZERO; n] })
    }

    pub fn len(&self) -> usize {
        self.n
    }

    pub fn is_empty(&self) -> bool {
        self.n == 0
    }

    /// In place, unscaled. `data.len()` must be [`Fft::len`]; a shorter
    /// slice is left untouched. The fast body on aarch64, the scalar
    /// reference elsewhere (see the module notes).
    #[inline]
    pub fn forward(&mut self, data: &mut [Complex]) {
        #[cfg(target_arch = "aarch64")]
        self.forward_fast(data);
        #[cfg(not(target_arch = "aarch64"))]
        self.forward_scalar(data);
    }

    /// In place, scaled by `1/N`. `data.len()` must be [`Fft::len`]; a
    /// shorter slice is left untouched. The fast body on aarch64, the scalar
    /// reference elsewhere.
    #[inline]
    pub fn inverse(&mut self, data: &mut [Complex]) {
        #[cfg(target_arch = "aarch64")]
        self.inverse_fast(data);
        #[cfg(not(target_arch = "aarch64"))]
        self.inverse_scalar(data);
    }

    /// [`Fft::forward`] by the scalar reference.
    pub fn forward_scalar(&mut self, data: &mut [Complex]) {
        self.run(data, false);
    }

    /// [`Fft::inverse`] by the scalar reference.
    pub fn inverse_scalar(&mut self, data: &mut [Complex]) {
        if data.len() < self.n {
            return;
        }
        self.run(data, true);
        let s = 1.0 / self.n as f64;
        for v in data.iter_mut().take(self.n) {
            v.re *= s;
            v.im *= s;
        }
    }

    /// [`Fft::forward`] by the fast body (NEON on aarch64).
    pub fn forward_fast(&mut self, data: &mut [Complex]) {
        if data.len() < self.n {
            return;
        }
        self.run_fast(&mut data[..self.n], false);
    }

    /// [`Fft::inverse`] by the fast body (NEON on aarch64).
    pub fn inverse_fast(&mut self, data: &mut [Complex]) {
        if data.len() < self.n {
            return;
        }
        let data = &mut data[..self.n];
        self.run_fast(data, true);
        // conj back and scale in one pass
        let s = 1.0 / self.n as f64;
        let k = v::pair(s, -s);
        for x in data.iter_mut() {
            v::store(x, v::mul(v::load(x), k));
        }
    }

    /// The fast body on `data` (exactly `N` long); `conj`: conjugate the
    /// input on the way in (the inverse; the caller conjugates the output).
    fn run_fast(&mut self, data: &mut [Complex], conj: bool) {
        let n = self.n;
        let flip = v::pair(1.0, if conj { -1.0 } else { 1.0 });
        for (d, &src) in self.scratch.iter_mut().zip(&self.perm) {
            v::store(d, v::mul(v::load(&data[src]), flip));
        }
        data.copy_from_slice(&self.scratch);
        let mut tw = &self.stage_tw[..];
        let mut m = 1usize;
        for s in (0..self.stages).rev() {
            let p = self.factors[s];
            let l = p * m;
            let (here, rest) = tw.split_at(m * (p - 1));
            tw = rest;
            let mut block = 0;
            while block < n {
                let d = &mut data[block..block + l];
                match p {
                    2 => radix2(d, m, here),
                    3 => radix3(d, m, here),
                    4 => radix4(d, m, here),
                    _ => radix5(d, m, here),
                }
                block += l;
            }
            m = l;
        }
    }

    fn run(&mut self, data: &mut [Complex], inverse: bool) {
        let n = self.n;
        if data.len() < n {
            return;
        }
        for (i, &src) in self.perm.iter().enumerate() {
            self.scratch[i] = data[src];
        }
        data[..n].copy_from_slice(&self.scratch);
        let tw = |j: usize| -> Complex {
            let t = self.twiddle[j % n];
            if inverse {
                t.conj()
            } else {
                t
            }
        };
        // innermost stage first: sub-transform length m grows to p m
        let mut m = 1usize;
        for s in (0..self.stages).rev() {
            let p = self.factors[s];
            let l = p * m;
            let step = n / l;
            let mut t = [Complex::ZERO; 5];
            let mut block = 0;
            while block < n {
                for k in 0..m {
                    for (q, tq) in t.iter_mut().enumerate().take(p) {
                        *tq = data[block + q * m + k].times(tw(q * k * step));
                    }
                    for u in 0..p {
                        let mut acc = Complex::ZERO;
                        for (q, tq) in t.iter().enumerate().take(p) {
                            acc = acc.plus(tq.times(tw((q * u % p) * (n / p))));
                        }
                        data[block + k + m * u] = acc;
                    }
                }
                block += l;
            }
            m = l;
        }
    }
}

/// `acc[k] += W(k) x[k]` over the shortest of the three, `W(k)` as
/// `[re, im]`: the scalar reference of [`cmac`].
#[inline]
pub fn cmac_scalar(acc: &mut [Complex], w: &[[f64; 2]], x: &[Complex]) {
    for ((a, wk), xk) in acc.iter_mut().zip(w).zip(x) {
        *a = a.plus(Complex::new(wk[0], wk[1]).times(*xk));
    }
}

/// `acc[k] += W(k) x[k]`: the beams' multiply-accumulate over the bins.
/// On aarch64, NEON with one `f64x2` per value and the product's two
/// halves fused into the sum; elsewhere [`cmac_scalar`]. The fused
/// products change only rounding (`2^-52` of each product's magnitude).
#[inline]
pub fn cmac(acc: &mut [Complex], w: &[[f64; 2]], x: &[Complex]) {
    #[cfg(target_arch = "aarch64")]
    {
        let negpos = v::pair(-1.0, 1.0);
        for ((a, wk), xk) in acc.iter_mut().zip(w).zip(x) {
            let xv = v::load(xk);
            let r = v::fma(v::load(a), xv, v::splat(wk[0]));
            v::store(a, v::fma(r, v::swap(xv), v::mul(v::splat(wk[1]), negpos)));
        }
    }
    #[cfg(not(target_arch = "aarch64"))]
    cmac_scalar(acc, w, x);
}

/// `t[q] = d[q m + k] W_q` for `q` in `0..P` (`W_0 = 1`, the rest from
/// `tw`; `k = 0` needs no product).
#[inline(always)]
fn load_twiddled<const P: usize>(d: &[Complex], m: usize, k: usize, tw: &[[f64; 4]]) -> [v::V; P] {
    let mut t = [v::zero(); P];
    t[0] = v::load(&d[k]);
    if k == 0 {
        for (q, tq) in t.iter_mut().enumerate().skip(1) {
            *tq = v::load(&d[q * m]);
        }
    } else {
        let w = &tw[k * (P - 1)..(k + 1) * (P - 1)];
        for (q, tq) in t.iter_mut().enumerate().skip(1) {
            *tq = v::mul_tw(v::load(&d[q * m + k]), &w[q - 1]);
        }
    }
    t
}

fn radix2(d: &mut [Complex], m: usize, tw: &[[f64; 4]]) {
    for k in 0..m {
        let [t0, t1] = load_twiddled::<2>(d, m, k, tw);
        v::store(&mut d[k], v::add(t0, t1));
        v::store(&mut d[k + m], v::sub(t0, t1));
    }
}

fn radix3(d: &mut [Complex], m: usize, tw: &[[f64; 4]]) {
    // W3 = e^{-2 pi i / 3} = c - i s
    let c = v::splat(-0.5);
    let s = v::splat(0.866_025_403_784_438_6);
    for k in 0..m {
        let [t0, t1, t2] = load_twiddled::<3>(d, m, k, tw);
        let sum = v::add(t1, t2);
        let a = v::fma(t0, sum, c);
        let b = v::mul(v::times_neg_i(v::sub(t1, t2)), s);
        v::store(&mut d[k], v::add(t0, sum));
        v::store(&mut d[k + m], v::add(a, b));
        v::store(&mut d[k + 2 * m], v::sub(a, b));
    }
}

fn radix4(d: &mut [Complex], m: usize, tw: &[[f64; 4]]) {
    for k in 0..m {
        let [t0, t1, t2, t3] = load_twiddled::<4>(d, m, k, tw);
        let a0 = v::add(t0, t2);
        let a1 = v::sub(t0, t2);
        let a2 = v::add(t1, t3);
        let a3 = v::times_neg_i(v::sub(t1, t3));
        v::store(&mut d[k], v::add(a0, a2));
        v::store(&mut d[k + m], v::add(a1, a3));
        v::store(&mut d[k + 2 * m], v::sub(a0, a2));
        v::store(&mut d[k + 3 * m], v::sub(a1, a3));
    }
}

fn radix5(d: &mut [Complex], m: usize, tw: &[[f64; 4]]) {
    // cos and sin of 2 pi / 5 and 4 pi / 5
    let c1 = v::splat(0.309_016_994_374_947_45);
    let c2 = v::splat(-0.809_016_994_374_947_5);
    let s1 = v::splat(0.951_056_516_295_153_5);
    let s2 = v::splat(0.587_785_252_292_473_1);
    for k in 0..m {
        let [t0, t1, t2, t3, t4] = load_twiddled::<5>(d, m, k, tw);
        let p14 = v::add(t1, t4);
        let m14 = v::sub(t1, t4);
        let p23 = v::add(t2, t3);
        let m23 = v::sub(t2, t3);
        let a1 = v::fma(v::fma(t0, p14, c1), p23, c2);
        let a2 = v::fma(v::fma(t0, p14, c2), p23, c1);
        let b1 = v::times_neg_i(v::fma(v::mul(m14, s1), m23, s2));
        let b2 = v::times_neg_i(v::sub(v::mul(m14, s2), v::mul(m23, s1)));
        v::store(&mut d[k], v::add(t0, v::add(p14, p23)));
        v::store(&mut d[k + m], v::add(a1, b1));
        v::store(&mut d[k + 2 * m], v::add(a2, b2));
        v::store(&mut d[k + 3 * m], v::sub(a2, b2));
        v::store(&mut d[k + 4 * m], v::sub(a1, b1));
    }
}

/// The fast body's complex arithmetic: one `f64x2` (`re`, `im`) per value
/// with NEON on aarch64, the same operations in plain f64 elsewhere.
#[cfg(target_arch = "aarch64")]
mod v {
    use super::Complex;
    use core::arch::aarch64::*;

    pub type V = float64x2_t;

    #[inline(always)]
    pub fn zero() -> V {
        // SAFETY: NEON is baseline on aarch64.
        unsafe { vdupq_n_f64(0.0) }
    }
    #[inline(always)]
    pub fn splat(a: f64) -> V {
        // SAFETY: NEON is baseline on aarch64.
        unsafe { vdupq_n_f64(a) }
    }
    #[inline(always)]
    pub fn pair(a: f64, b: f64) -> V {
        // SAFETY: reads two f64 from a local array.
        unsafe { vld1q_f64([a, b].as_ptr()) }
    }
    #[inline(always)]
    pub fn load(x: &Complex) -> V {
        // SAFETY: `Complex` is `repr(C)`, two f64.
        unsafe { vld1q_f64(x as *const Complex as *const f64) }
    }
    #[inline(always)]
    pub fn store(x: &mut Complex, a: V) {
        // SAFETY: `Complex` is `repr(C)`, two f64.
        unsafe { vst1q_f64(x as *mut Complex as *mut f64, a) }
    }
    #[inline(always)]
    pub fn add(a: V, b: V) -> V {
        // SAFETY: NEON is baseline on aarch64.
        unsafe { vaddq_f64(a, b) }
    }
    #[inline(always)]
    pub fn sub(a: V, b: V) -> V {
        // SAFETY: NEON is baseline on aarch64.
        unsafe { vsubq_f64(a, b) }
    }
    #[inline(always)]
    pub fn mul(a: V, b: V) -> V {
        // SAFETY: NEON is baseline on aarch64.
        unsafe { vmulq_f64(a, b) }
    }
    /// `a + b c`.
    #[inline(always)]
    pub fn fma(a: V, b: V, c: V) -> V {
        // SAFETY: NEON is baseline on aarch64.
        unsafe { vfmaq_f64(a, b, c) }
    }
    /// `(im, re)`.
    #[inline(always)]
    pub fn swap(a: V) -> V {
        // SAFETY: NEON is baseline on aarch64.
        unsafe { vextq_f64::<1>(a, a) }
    }
    /// `a (-i)` = `(im, -re)`.
    #[inline(always)]
    pub fn times_neg_i(a: V) -> V {
        mul(swap(a), pair(1.0, -1.0))
    }
    /// `a w`, `w` as `[re, re, -im, im]`.
    #[inline(always)]
    pub fn mul_tw(a: V, w: &[f64; 4]) -> V {
        // SAFETY: `w` holds four f64.
        unsafe {
            let p = w.as_ptr();
            vfmaq_f64(vmulq_f64(a, vld1q_f64(p)), vextq_f64::<1>(a, a), vld1q_f64(p.add(2)))
        }
    }
}

#[cfg(not(target_arch = "aarch64"))]
mod v {
    use super::Complex;

    pub type V = [f64; 2];

    #[inline(always)]
    pub fn zero() -> V {
        [0.0; 2]
    }
    #[inline(always)]
    pub fn splat(a: f64) -> V {
        [a; 2]
    }
    #[inline(always)]
    pub fn pair(a: f64, b: f64) -> V {
        [a, b]
    }
    #[inline(always)]
    pub fn load(x: &Complex) -> V {
        [x.re, x.im]
    }
    #[inline(always)]
    pub fn store(x: &mut Complex, a: V) {
        *x = Complex::new(a[0], a[1]);
    }
    #[inline(always)]
    pub fn add(a: V, b: V) -> V {
        [a[0] + b[0], a[1] + b[1]]
    }
    #[inline(always)]
    pub fn sub(a: V, b: V) -> V {
        [a[0] - b[0], a[1] - b[1]]
    }
    #[inline(always)]
    pub fn mul(a: V, b: V) -> V {
        [a[0] * b[0], a[1] * b[1]]
    }
    /// `a + b c`.
    #[inline(always)]
    pub fn fma(a: V, b: V, c: V) -> V {
        [a[0] + b[0] * c[0], a[1] + b[1] * c[1]]
    }
    /// `a (-i)` = `(im, -re)`.
    #[inline(always)]
    pub fn times_neg_i(a: V) -> V {
        [a[1], -a[0]]
    }
    /// `a w`, `w` as `[re, re, -im, im]`.
    #[inline(always)]
    pub fn mul_tw(a: V, w: &[f64; 4]) -> V {
        [a[0] * w[0] + a[1] * w[2], a[1] * w[1] + a[0] * w[3]]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_entry_point_leaves_a_short_slice_untouched() {
        let mut f = Fft::new(12).unwrap();
        let x: Vec<Complex> = (0..7).map(|i| Complex::new(i as f64 + 1.0, 0.5 - i as f64)).collect();
        type Entry = fn(&mut Fft, &mut [Complex]);
        let entries: [(&str, Entry); 6] = [
            ("forward", Fft::forward),
            ("inverse", Fft::inverse),
            ("forward_scalar", Fft::forward_scalar),
            ("inverse_scalar", Fft::inverse_scalar),
            ("forward_fast", Fft::forward_fast),
            ("inverse_fast", Fft::inverse_fast),
        ];
        for (name, run) in entries {
            let mut y = x.clone();
            run(&mut f, &mut y);
            for (a, b) in y.iter().zip(&x) {
                assert!(a.re == b.re && a.im == b.im, "{name} changed a short slice");
            }
        }
    }

    fn dft(x: &[Complex]) -> Vec<Complex> {
        let n = x.len();
        (0..n)
            .map(|k| {
                let mut acc = Complex::ZERO;
                for (j, v) in x.iter().enumerate() {
                    let a = -2.0 * core::f64::consts::PI * ((j * k) % n) as f64 / n as f64;
                    acc = acc.plus(v.times(Complex::new(libm::cos(a), libm::sin(a))));
                }
                acc
            })
            .collect()
    }

    #[test]
    fn matches_the_direct_dft_for_mixed_sizes() {
        for n in [1usize, 2, 3, 4, 5, 8, 12, 15, 60, 96, 120, 960] {
            let mut f = Fft::new(n).unwrap();
            let x: Vec<Complex> =
                (0..n).map(|i| Complex::new(libm::sin(i as f64 * 0.37 + 0.1), libm::cos(i as f64 * 1.3))).collect();
            let want = dft(&x);
            let mut got = x.clone();
            f.forward(&mut got);
            for (a, b) in got.iter().zip(&want) {
                assert!((a.re - b.re).abs() < 1e-9 * n as f64 && (a.im - b.im).abs() < 1e-9 * n as f64, "n={n}");
            }
            f.inverse(&mut got);
            for (a, b) in got.iter().zip(&x) {
                assert!((a.re - b.re).abs() < 1e-12 && (a.im - b.im).abs() < 1e-12, "n={n}");
            }
        }
    }

    fn smooth(n: usize) -> bool {
        let mut r = n;
        for p in [2usize, 3, 5] {
            while r % p == 0 {
                r /= p;
            }
        }
        r == 1
    }

    fn signal(n: usize, seed: u64) -> Vec<Complex> {
        let mut s = seed;
        let mut u = || {
            s = s.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
            (s >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
        };
        (0..n).map(|_| Complex::new(u(), u())).collect()
    }

    fn max_abs(x: &[Complex]) -> f64 {
        x.iter().fold(0.0f64, |m, v| m.max(v.re.abs()).max(v.im.abs()))
    }

    fn max_diff(a: &[Complex], b: &[Complex]) -> f64 {
        a.iter().zip(b).fold(0.0f64, |m, (x, y)| m.max((x.re - y.re).abs()).max((x.im - y.im).abs()))
    }

    /// The fast body against the scalar reference at every size the
    /// transform takes: within `1e-13` of the largest output magnitude,
    /// both ways.
    #[test]
    fn the_fast_body_matches_the_scalar_reference_at_every_size() {
        for n in (1..=MAX_SIZE).filter(|&n| smooth(n)) {
            let mut f = Fft::new(n).unwrap();
            let x = signal(n, n as u64);
            let (mut a, mut b) = (x.clone(), x.clone());
            f.forward_scalar(&mut a);
            f.forward_fast(&mut b);
            let d = max_diff(&a, &b);
            assert!(d <= 1e-13 * max_abs(&a), "forward n={n}: {d:e}");
            let (mut c, mut e) = (a.clone(), a.clone());
            f.inverse_scalar(&mut c);
            f.inverse_fast(&mut e);
            let d = max_diff(&c, &e);
            assert!(d <= 1e-13 * max_abs(&c), "inverse n={n}: {d:e}");
            assert!(max_diff(&e, &x) <= 1e-13, "round trip n={n}");
        }
    }

    #[test]
    fn the_fast_body_leaves_short_slices_alone_and_ignores_the_tail() {
        let mut f = Fft::new(960).unwrap();
        let x = signal(959, 1);
        let mut y = x.clone();
        f.forward_fast(&mut y);
        f.inverse_fast(&mut y);
        assert_eq!(x, y);
        let mut long = signal(961, 2);
        let tail = long[960];
        let mut want = long[..960].to_vec();
        f.forward_scalar(&mut want);
        f.forward_fast(&mut long);
        assert_eq!(long[960], tail);
        assert!(max_diff(&long[..960], &want) <= 1e-13 * max_abs(&want));
    }

    #[test]
    fn cmac_matches_the_scalar_reference() {
        for n in [0usize, 1, 2, 3, 481, 1025] {
            let x = signal(n, 7);
            let w: Vec<[f64; 2]> = signal(n, 8).iter().map(|c| [c.re, c.im]).collect();
            let mut a = signal(n, 9);
            let mut b = a.clone();
            cmac_scalar(&mut a, &w, &x);
            cmac(&mut b, &w, &x);
            assert!(max_diff(&a, &b) <= 1e-15, "n={n}");
        }
    }

    #[test]
    fn refuses_other_primes_and_bad_sizes() {
        assert!(Fft::new(0).is_none());
        assert!(Fft::new(7).is_none());
        assert!(Fft::new(962).is_none());
        assert!(Fft::new(MAX_SIZE * 2).is_none());
    }
}
