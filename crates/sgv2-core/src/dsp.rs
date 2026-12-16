//! Per-channel vector kernels for the real-time path.
//!
//! Every function works on one channel's contiguous `f32` slice, does not
//! allocate, and has a NEON body on aarch64 (all Apple Silicon) with a
//! scalar body elsewhere, so the same code runs in host tests on x86_64.
//! The NEON bodies process 16 samples per iteration with four independent
//! accumulators, which hides the FMA latency on Firestorm/Avalanche cores.
//!
//! Reductions accumulate in `f32` lanes and finish in `f64`: over one
//! 512-frame block the relative error is below 1e-6, far inside the
//! differential tolerances, and the result does not depend on how the host
//! split the block (callers accumulate block sums in `f64`).

#[cfg(target_arch = "aarch64")]
use core::arch::aarch64::*;

/// Sum of squares of `x`.
#[inline]
pub fn sum_sq(x: &[f32]) -> f64 {
    #[cfg(target_arch = "aarch64")]
    unsafe {
        let n = x.len();
        let p = x.as_ptr();
        let mut a0 = vdupq_n_f32(0.0);
        let mut a1 = vdupq_n_f32(0.0);
        let mut a2 = vdupq_n_f32(0.0);
        let mut a3 = vdupq_n_f32(0.0);
        let mut i = 0;
        while i + 16 <= n {
            let v0 = vld1q_f32(p.add(i));
            let v1 = vld1q_f32(p.add(i + 4));
            let v2 = vld1q_f32(p.add(i + 8));
            let v3 = vld1q_f32(p.add(i + 12));
            a0 = vfmaq_f32(a0, v0, v0);
            a1 = vfmaq_f32(a1, v1, v1);
            a2 = vfmaq_f32(a2, v2, v2);
            a3 = vfmaq_f32(a3, v3, v3);
            i += 16;
        }
        let s = vaddq_f32(vaddq_f32(a0, a1), vaddq_f32(a2, a3));
        let mut acc = vaddvq_f32(s) as f64;
        while i < n {
            let v = *p.add(i) as f64;
            acc += v * v;
            i += 1;
        }
        acc
    }
    #[cfg(not(target_arch = "aarch64"))]
    {
        x.iter().map(|&v| (v as f64) * (v as f64)).sum()
    }
}

/// Sum of `a[n] * b[n]` (in-phase V/I product).
#[inline]
pub fn dot(a: &[f32], b: &[f32]) -> f64 {
    let n = a.len().min(b.len());
    #[cfg(target_arch = "aarch64")]
    unsafe {
        let (pa, pb) = (a.as_ptr(), b.as_ptr());
        let mut a0 = vdupq_n_f32(0.0);
        let mut a1 = vdupq_n_f32(0.0);
        let mut a2 = vdupq_n_f32(0.0);
        let mut a3 = vdupq_n_f32(0.0);
        let mut i = 0;
        while i + 16 <= n {
            a0 = vfmaq_f32(a0, vld1q_f32(pa.add(i)), vld1q_f32(pb.add(i)));
            a1 = vfmaq_f32(a1, vld1q_f32(pa.add(i + 4)), vld1q_f32(pb.add(i + 4)));
            a2 = vfmaq_f32(a2, vld1q_f32(pa.add(i + 8)), vld1q_f32(pb.add(i + 8)));
            a3 = vfmaq_f32(a3, vld1q_f32(pa.add(i + 12)), vld1q_f32(pb.add(i + 12)));
            i += 16;
        }
        let s = vaddq_f32(vaddq_f32(a0, a1), vaddq_f32(a2, a3));
        let mut acc = vaddvq_f32(s) as f64;
        while i < n {
            acc += *pa.add(i) as f64 * *pb.add(i) as f64;
            i += 1;
        }
        acc
    }
    #[cfg(not(target_arch = "aarch64"))]
    {
        a[..n].iter().zip(&b[..n]).map(|(&x, &y)| x as f64 * y as f64).sum()
    }
}

/// `sum a[n] * b[n]` in f32, sequential: the scalar reference of
/// [`dot_f32`] (the lsm2 FIR banks).
#[inline]
pub fn dot_f32_scalar(a: &[f32], b: &[f32]) -> f32 {
    let n = a.len().min(b.len());
    let mut acc = 0.0f32;
    for i in 0..n {
        acc += a[i] * b[i];
    }
    acc
}

/// `sum a[n] * b[n]` in f32: the lsm2 FIR banks' kernel. On aarch64, NEON
/// with four independent 4-lane FMA accumulators (16 products per
/// iteration), the lanes summed pairwise at the end; elsewhere the scalar
/// reference. The re-association changes only rounding: the difference
/// from [`dot_f32_scalar`] is below `n * 2^-23 * sum |a[n] b[n]|` (tested
/// at `2e-6` of that sum for the 319- and 1,024-tap banks).
#[inline]
pub fn dot_f32(a: &[f32], b: &[f32]) -> f32 {
    #[cfg(target_arch = "aarch64")]
    // SAFETY: every access is below `n`, the shorter of the two slices.
    unsafe {
        let n = a.len().min(b.len());
        let (pa, pb) = (a.as_ptr(), b.as_ptr());
        let mut a0 = vdupq_n_f32(0.0);
        let mut a1 = vdupq_n_f32(0.0);
        let mut a2 = vdupq_n_f32(0.0);
        let mut a3 = vdupq_n_f32(0.0);
        let mut i = 0;
        while i + 16 <= n {
            a0 = vfmaq_f32(a0, vld1q_f32(pa.add(i)), vld1q_f32(pb.add(i)));
            a1 = vfmaq_f32(a1, vld1q_f32(pa.add(i + 4)), vld1q_f32(pb.add(i + 4)));
            a2 = vfmaq_f32(a2, vld1q_f32(pa.add(i + 8)), vld1q_f32(pb.add(i + 8)));
            a3 = vfmaq_f32(a3, vld1q_f32(pa.add(i + 12)), vld1q_f32(pb.add(i + 12)));
            i += 16;
        }
        while i + 4 <= n {
            a0 = vfmaq_f32(a0, vld1q_f32(pa.add(i)), vld1q_f32(pb.add(i)));
            i += 4;
        }
        let mut acc = vaddvq_f32(vaddq_f32(vaddq_f32(a0, a1), vaddq_f32(a2, a3)));
        while i < n {
            acc += *pa.add(i) * *pb.add(i);
            i += 1;
        }
        acc
    }
    #[cfg(not(target_arch = "aarch64"))]
    {
        dot_f32_scalar(a, b)
    }
}

/// Computes a 2-band × 2-sample tile of FIR dot products:
/// `[[dot_f32(taps0, &x[0..n]), dot_f32(taps0, &x[1..n+1])],
///   [dot_f32(taps1, &x[0..n]), dot_f32(taps1, &x[1..n+1])]]`
/// using direct unaligned NEON loads (no `vextq_f32` ALU overhead) while
/// preserving the exact 4-accumulator reduction of [`dot_f32`] (0 ULP exact).
#[inline]
pub fn dot_f32_2x2(taps0: &[f32], taps1: &[f32], x: &[f32]) -> [[f32; 2]; 2] {
    let n = taps0.len().min(taps1.len());
    assert!(x.len() > n);
    #[cfg(target_arch = "aarch64")]
    // SAFETY: NEON is mandatory on aarch64; `n <= taps0.len().min(taps1.len())`
    // and `x.len() > n` (i.e. `n + 1 <= x.len()`), checked above.
    unsafe {
        let pt0 = taps0.as_ptr();
        let pt1 = taps1.as_ptr();
        let px = x.as_ptr();
        let mut a00_0 = vdupq_n_f32(0.0);
        let mut a00_1 = vdupq_n_f32(0.0);
        let mut a00_2 = vdupq_n_f32(0.0);
        let mut a00_3 = vdupq_n_f32(0.0);
        let mut a01_0 = vdupq_n_f32(0.0);
        let mut a01_1 = vdupq_n_f32(0.0);
        let mut a01_2 = vdupq_n_f32(0.0);
        let mut a01_3 = vdupq_n_f32(0.0);
        let mut a10_0 = vdupq_n_f32(0.0);
        let mut a10_1 = vdupq_n_f32(0.0);
        let mut a10_2 = vdupq_n_f32(0.0);
        let mut a10_3 = vdupq_n_f32(0.0);
        let mut a11_0 = vdupq_n_f32(0.0);
        let mut a11_1 = vdupq_n_f32(0.0);
        let mut a11_2 = vdupq_n_f32(0.0);
        let mut a11_3 = vdupq_n_f32(0.0);

        let mut i = 0;
        while i + 16 <= n {
            let x0_0 = vld1q_f32(px.add(i));
            let x1_0 = vld1q_f32(px.add(i + 1));
            let t0_0 = vld1q_f32(pt0.add(i));
            let t1_0 = vld1q_f32(pt1.add(i));
            a00_0 = vfmaq_f32(a00_0, t0_0, x0_0);
            a01_0 = vfmaq_f32(a01_0, t0_0, x1_0);
            a10_0 = vfmaq_f32(a10_0, t1_0, x0_0);
            a11_0 = vfmaq_f32(a11_0, t1_0, x1_0);

            let x0_1 = vld1q_f32(px.add(i + 4));
            let x1_1 = vld1q_f32(px.add(i + 5));
            let t0_1 = vld1q_f32(pt0.add(i + 4));
            let t1_1 = vld1q_f32(pt1.add(i + 4));
            a00_1 = vfmaq_f32(a00_1, t0_1, x0_1);
            a01_1 = vfmaq_f32(a01_1, t0_1, x1_1);
            a10_1 = vfmaq_f32(a10_1, t1_1, x0_1);
            a11_1 = vfmaq_f32(a11_1, t1_1, x1_1);

            let x0_2 = vld1q_f32(px.add(i + 8));
            let x1_2 = vld1q_f32(px.add(i + 9));
            let t0_2 = vld1q_f32(pt0.add(i + 8));
            let t1_2 = vld1q_f32(pt1.add(i + 8));
            a00_2 = vfmaq_f32(a00_2, t0_2, x0_2);
            a01_2 = vfmaq_f32(a01_2, t0_2, x1_2);
            a10_2 = vfmaq_f32(a10_2, t1_2, x0_2);
            a11_2 = vfmaq_f32(a11_2, t1_2, x1_2);

            let x0_3 = vld1q_f32(px.add(i + 12));
            let x1_3 = vld1q_f32(px.add(i + 13));
            let t0_3 = vld1q_f32(pt0.add(i + 12));
            let t1_3 = vld1q_f32(pt1.add(i + 12));
            a00_3 = vfmaq_f32(a00_3, t0_3, x0_3);
            a01_3 = vfmaq_f32(a01_3, t0_3, x1_3);
            a10_3 = vfmaq_f32(a10_3, t1_3, x0_3);
            a11_3 = vfmaq_f32(a11_3, t1_3, x1_3);

            i += 16;
        }
        while i + 4 <= n {
            let x0 = vld1q_f32(px.add(i));
            let x1 = vld1q_f32(px.add(i + 1));
            let t0 = vld1q_f32(pt0.add(i));
            let t1 = vld1q_f32(pt1.add(i));
            a00_0 = vfmaq_f32(a00_0, t0, x0);
            a01_0 = vfmaq_f32(a01_0, t0, x1);
            a10_0 = vfmaq_f32(a10_0, t1, x0);
            a11_0 = vfmaq_f32(a11_0, t1, x1);
            i += 4;
        }
        let mut r00 = vaddvq_f32(vaddq_f32(vaddq_f32(a00_0, a00_1), vaddq_f32(a00_2, a00_3)));
        let mut r01 = vaddvq_f32(vaddq_f32(vaddq_f32(a01_0, a01_1), vaddq_f32(a01_2, a01_3)));
        let mut r10 = vaddvq_f32(vaddq_f32(vaddq_f32(a10_0, a10_1), vaddq_f32(a10_2, a10_3)));
        let mut r11 = vaddvq_f32(vaddq_f32(vaddq_f32(a11_0, a11_1), vaddq_f32(a11_2, a11_3)));
        while i < n {
            let xv0 = *px.add(i);
            let xv1 = *px.add(i + 1);
            let tv0 = *pt0.add(i);
            let tv1 = *pt1.add(i);
            r00 += tv0 * xv0;
            r01 += tv0 * xv1;
            r10 += tv1 * xv0;
            r11 += tv1 * xv1;
            i += 1;
        }
        [[r00, r01], [r10, r11]]
    }
    #[cfg(not(target_arch = "aarch64"))]
    {
        [
            [dot_f32_scalar(taps0, &x[..n]), dot_f32_scalar(taps0, &x[1..1 + n])],
            [dot_f32_scalar(taps1, &x[..n]), dot_f32_scalar(taps1, &x[1..1 + n])],
        ]
    }
}

/// Computes four consecutive FIR outputs `[dot_f32(taps, &x[0..n]),
/// dot_f32(taps, &x[1..n+1]), dot_f32(taps, &x[2..n+2]), dot_f32(taps, &x[3..n+3])]`
/// in one pass over `taps` and `x`, using `vextq_f32` on aarch64 to cut memory
/// loads by 4x while preserving the exact 4-accumulator reduction of [`dot_f32`].
#[inline]
pub fn dot_f32_4(taps: &[f32], x: &[f32]) -> [f32; 4] {
    let n = taps.len();
    assert!(x.len() >= n + 3);
    #[cfg(target_arch = "aarch64")]
    // SAFETY: NEON is mandatory on aarch64; `n == taps.len()` and `x.len() >= n + 3`
    // are checked above. Inside the 16-tap loop, `x4` only uses a 4-lane load when
    // `i + 20 <= x.len()` and otherwise loads only the 3 remaining in-bounds elements
    // `x[i + 16..i + 19]` (`i + 18 < n + 3 <= x.len()`).
    unsafe {
        let pt = taps.as_ptr();
        let px = x.as_ptr();
        let mut s0_0 = vdupq_n_f32(0.0);
        let mut s0_1 = vdupq_n_f32(0.0);
        let mut s0_2 = vdupq_n_f32(0.0);
        let mut s0_3 = vdupq_n_f32(0.0);
        let mut s1_0 = vdupq_n_f32(0.0);
        let mut s1_1 = vdupq_n_f32(0.0);
        let mut s1_2 = vdupq_n_f32(0.0);
        let mut s1_3 = vdupq_n_f32(0.0);
        let mut s2_0 = vdupq_n_f32(0.0);
        let mut s2_1 = vdupq_n_f32(0.0);
        let mut s2_2 = vdupq_n_f32(0.0);
        let mut s2_3 = vdupq_n_f32(0.0);
        let mut s3_0 = vdupq_n_f32(0.0);
        let mut s3_1 = vdupq_n_f32(0.0);
        let mut s3_2 = vdupq_n_f32(0.0);
        let mut s3_3 = vdupq_n_f32(0.0);

        let mut i = 0;
        if n >= 16 {
            let mut x0 = vld1q_f32(px);
            while i + 16 <= n {
                let x1 = vld1q_f32(px.add(i + 4));
                let x2 = vld1q_f32(px.add(i + 8));
                let x3 = vld1q_f32(px.add(i + 12));
                let x4 = if i + 20 <= x.len() {
                    vld1q_f32(px.add(i + 16))
                } else {
                    vld1q_f32([*px.add(i + 16), *px.add(i + 17), *px.add(i + 18), 0.0].as_ptr())
                };

                let t0 = vld1q_f32(pt.add(i));
                s0_0 = vfmaq_f32(s0_0, t0, x0);
                s1_0 = vfmaq_f32(s1_0, t0, vextq_f32::<1>(x0, x1));
                s2_0 = vfmaq_f32(s2_0, t0, vextq_f32::<2>(x0, x1));
                s3_0 = vfmaq_f32(s3_0, t0, vextq_f32::<3>(x0, x1));

                let t1 = vld1q_f32(pt.add(i + 4));
                s0_1 = vfmaq_f32(s0_1, t1, x1);
                s1_1 = vfmaq_f32(s1_1, t1, vextq_f32::<1>(x1, x2));
                s2_1 = vfmaq_f32(s2_1, t1, vextq_f32::<2>(x1, x2));
                s3_1 = vfmaq_f32(s3_1, t1, vextq_f32::<3>(x1, x2));

                let t2 = vld1q_f32(pt.add(i + 8));
                s0_2 = vfmaq_f32(s0_2, t2, x2);
                s1_2 = vfmaq_f32(s1_2, t2, vextq_f32::<1>(x2, x3));
                s2_2 = vfmaq_f32(s2_2, t2, vextq_f32::<2>(x2, x3));
                s3_2 = vfmaq_f32(s3_2, t2, vextq_f32::<3>(x2, x3));

                let t3 = vld1q_f32(pt.add(i + 12));
                s0_3 = vfmaq_f32(s0_3, t3, x3);
                s1_3 = vfmaq_f32(s1_3, t3, vextq_f32::<1>(x3, x4));
                s2_3 = vfmaq_f32(s2_3, t3, vextq_f32::<2>(x3, x4));
                s3_3 = vfmaq_f32(s3_3, t3, vextq_f32::<3>(x3, x4));

                x0 = x4;
                i += 16;
            }
        }
        while i + 4 <= n {
            let t0 = vld1q_f32(pt.add(i));
            s0_0 = vfmaq_f32(s0_0, t0, vld1q_f32(px.add(i)));
            s1_0 = vfmaq_f32(s1_0, t0, vld1q_f32(px.add(i + 1)));
            s2_0 = vfmaq_f32(s2_0, t0, vld1q_f32(px.add(i + 2)));
            s3_0 = vfmaq_f32(s3_0, t0, vld1q_f32(px.add(i + 3)));
            i += 4;
        }
        let mut r0 = vaddvq_f32(vaddq_f32(vaddq_f32(s0_0, s0_1), vaddq_f32(s0_2, s0_3)));
        let mut r1 = vaddvq_f32(vaddq_f32(vaddq_f32(s1_0, s1_1), vaddq_f32(s1_2, s1_3)));
        let mut r2 = vaddvq_f32(vaddq_f32(vaddq_f32(s2_0, s2_1), vaddq_f32(s2_2, s2_3)));
        let mut r3 = vaddvq_f32(vaddq_f32(vaddq_f32(s3_0, s3_1), vaddq_f32(s3_2, s3_3)));
        while i < n {
            let tv = *pt.add(i);
            r0 += tv * *px.add(i);
            r1 += tv * *px.add(i + 1);
            r2 += tv * *px.add(i + 2);
            r3 += tv * *px.add(i + 3);
            i += 1;
        }
        [r0, r1, r2, r3]
    }
    #[cfg(not(target_arch = "aarch64"))]
    {
        [
            dot_f32_scalar(taps, &x[..n]),
            dot_f32_scalar(taps, &x[1..1 + n]),
            dot_f32_scalar(taps, &x[2..2 + n]),
            dot_f32_scalar(taps, &x[3..3 + n]),
        ]
    }
}

/// Largest `|x[n]|`, NaN-propagating as "infinite" (a non-finite sample
/// must never look quiet to a peak check).
#[inline]
pub fn peak_abs(x: &[f32]) -> f32 {
    #[cfg(target_arch = "aarch64")]
    unsafe {
        let n = x.len();
        let p = x.as_ptr();
        let mut m0 = vdupq_n_f32(0.0);
        let mut m1 = vdupq_n_f32(0.0);
        let mut i = 0;
        while i + 8 <= n {
            // vmaxq propagates NaN, unlike vmaxnmq.
            m0 = vmaxq_f32(m0, vabsq_f32(vld1q_f32(p.add(i))));
            m1 = vmaxq_f32(m1, vabsq_f32(vld1q_f32(p.add(i + 4))));
            i += 8;
        }
        let mut m = vmaxvq_f32(vmaxq_f32(m0, m1));
        while i < n {
            let v = (*p.add(i)).abs();
            m = if v.is_nan() || v > m { v } else { m };
            i += 1;
        }
        if m.is_nan() {
            f32::INFINITY
        } else {
            m
        }
    }
    #[cfg(not(target_arch = "aarch64"))]
    {
        let mut m = 0.0f32;
        for &v in x {
            let a = v.abs();
            if a.is_nan() {
                return f32::INFINITY;
            }
            m = m.max(a);
        }
        m
    }
}

/// `y[n] = g * x[n]`.
#[inline]
pub fn scale_to(x: &[f32], g: f32, y: &mut [f32]) {
    let n = x.len().min(y.len());
    #[cfg(target_arch = "aarch64")]
    unsafe {
        let (px, py) = (x.as_ptr(), y.as_mut_ptr());
        let vg = vdupq_n_f32(g);
        let mut i = 0;
        while i + 16 <= n {
            vst1q_f32(py.add(i), vmulq_f32(vld1q_f32(px.add(i)), vg));
            vst1q_f32(py.add(i + 4), vmulq_f32(vld1q_f32(px.add(i + 4)), vg));
            vst1q_f32(py.add(i + 8), vmulq_f32(vld1q_f32(px.add(i + 8)), vg));
            vst1q_f32(py.add(i + 12), vmulq_f32(vld1q_f32(px.add(i + 12)), vg));
            i += 16;
        }
        while i < n {
            *py.add(i) = *px.add(i) * g;
            i += 1;
        }
    }
    #[cfg(not(target_arch = "aarch64"))]
    for (o, &v) in y[..n].iter_mut().zip(&x[..n]) {
        *o = v * g;
    }
}

/// `y[n] = a[n] * b[n]`.
#[inline]
pub fn mul_to(a: &[f32], b: &[f32], y: &mut [f32]) {
    let n = a.len().min(b.len()).min(y.len());
    #[cfg(target_arch = "aarch64")]
    // SAFETY: every access is below `n`, the shortest of the three slices.
    unsafe {
        let (pa, pb, py) = (a.as_ptr(), b.as_ptr(), y.as_mut_ptr());
        let mut i = 0;
        while i + 16 <= n {
            vst1q_f32(py.add(i), vmulq_f32(vld1q_f32(pa.add(i)), vld1q_f32(pb.add(i))));
            vst1q_f32(py.add(i + 4), vmulq_f32(vld1q_f32(pa.add(i + 4)), vld1q_f32(pb.add(i + 4))));
            vst1q_f32(py.add(i + 8), vmulq_f32(vld1q_f32(pa.add(i + 8)), vld1q_f32(pb.add(i + 8))));
            vst1q_f32(py.add(i + 12), vmulq_f32(vld1q_f32(pa.add(i + 12)), vld1q_f32(pb.add(i + 12))));
            i += 16;
        }
        while i < n {
            *py.add(i) = *pa.add(i) * *pb.add(i);
            i += 1;
        }
    }
    #[cfg(not(target_arch = "aarch64"))]
    for ((o, &x), &g) in y[..n].iter_mut().zip(&a[..n]).zip(&b[..n]) {
        *o = x * g;
    }
}

/// `y[n] = bound1(a[n]) * b[n]`: the program held to digital full scale
/// (a non-finite sample 0) times the gain. Returns whether any `a[n]` was
/// non-finite. For `|a[n]| <= 1` the result is bit-identical to `mul_to`.
#[inline]
pub fn mul_bounded_to(a: &[f32], b: &[f32], y: &mut [f32]) -> bool {
    mul_clamped_to(a, b, y, 1.0)
}

/// `y[n] = meter1(a[n]) * b[n]`: the program as the model meters see it,
/// times the gain. Returns whether any `a[n]` was non-finite.
#[inline]
pub fn mul_metered_to(a: &[f32], b: &[f32], y: &mut [f32]) -> bool {
    mul_clamped_to(a, b, y, METER_FS)
}

/// `y[n] = clamp1(a[n], lim) * b[n]`, a non-finite `a[n]` 0; returns
/// whether any `a[n]` was non-finite. For `|a[n]| <= lim` bit-identical to
/// `mul_to`.
#[inline]
pub fn mul_clamped_to(a: &[f32], b: &[f32], y: &mut [f32], lim: f32) -> bool {
    let n = a.len().min(b.len()).min(y.len());
    #[cfg(not(target_arch = "aarch64"))]
    let (i, mut bad) = (0, false);
    #[cfg(target_arch = "aarch64")]
    // SAFETY: every access is below `n`, the shortest of the three slices.
    let (i, mut bad) = unsafe {
        let mut i = 0;
        let (pa, pb, py) = (a.as_ptr(), b.as_ptr(), y.as_mut_ptr());
        let one = vdupq_n_f32(lim);
        let neg = vdupq_n_f32(-lim);
        let inf = vdupq_n_f32(f32::INFINITY);
        let zero = vdupq_n_f32(0.0);
        let mut nf = vdupq_n_u32(0);
        while i + 4 <= n {
            let x = vld1q_f32(pa.add(i));
            // |x| < inf is false for NaN and for +-inf
            let fin = vcltq_f32(vabsq_f32(x), inf);
            let c = vbslq_f32(fin, vminq_f32(vmaxq_f32(x, neg), one), zero);
            vst1q_f32(py.add(i), vmulq_f32(c, vld1q_f32(pb.add(i))));
            nf = vorrq_u32(nf, vmvnq_u32(fin));
            i += 4;
        }
        (i, vmaxvq_u32(nf) != 0)
    };
    for ((o, &x), &g) in y[i..n].iter_mut().zip(&a[i..n]).zip(&b[i..n]) {
        bad |= !x.is_finite();
        *o = if x.abs() < f32::INFINITY { x.clamp(-lim, lim) } else { 0.0 } * g;
    }
    bad
}

/// In-place `x[n] *= g`.
#[inline]
pub fn scale_in_place(x: &mut [f32], g: f32) {
    #[cfg(target_arch = "aarch64")]
    unsafe {
        let n = x.len();
        let p = x.as_mut_ptr();
        let vg = vdupq_n_f32(g);
        let mut i = 0;
        while i + 16 <= n {
            vst1q_f32(p.add(i), vmulq_f32(vld1q_f32(p.add(i)), vg));
            vst1q_f32(p.add(i + 4), vmulq_f32(vld1q_f32(p.add(i + 4)), vg));
            vst1q_f32(p.add(i + 8), vmulq_f32(vld1q_f32(p.add(i + 8)), vg));
            vst1q_f32(p.add(i + 12), vmulq_f32(vld1q_f32(p.add(i + 12)), vg));
            i += 16;
        }
        while i < n {
            *p.add(i) *= g;
            i += 1;
        }
    }
    #[cfg(not(target_arch = "aarch64"))]
    for v in x.iter_mut() {
        *v *= g;
    }
}

/// `y[n] = g * x[n]` and returns the sum of squares of the *input* and of
/// the *output* in one pass (spp3 needs the unprotected drive power for its
/// gain target and the protected drive power for its thermal model).
#[inline]
pub fn scale_to_with_power(x: &[f32], g: f32, y: &mut [f32]) -> (f64, f64) {
    let n = x.len().min(y.len());
    #[cfg(target_arch = "aarch64")]
    unsafe {
        let (px, py) = (x.as_ptr(), y.as_mut_ptr());
        let vg = vdupq_n_f32(g);
        let mut a0 = vdupq_n_f32(0.0);
        let mut a1 = vdupq_n_f32(0.0);
        let mut a2 = vdupq_n_f32(0.0);
        let mut a3 = vdupq_n_f32(0.0);
        let mut i = 0;
        while i + 16 <= n {
            let v0 = vld1q_f32(px.add(i));
            let v1 = vld1q_f32(px.add(i + 4));
            let v2 = vld1q_f32(px.add(i + 8));
            let v3 = vld1q_f32(px.add(i + 12));
            a0 = vfmaq_f32(a0, v0, v0);
            a1 = vfmaq_f32(a1, v1, v1);
            a2 = vfmaq_f32(a2, v2, v2);
            a3 = vfmaq_f32(a3, v3, v3);
            vst1q_f32(py.add(i), vmulq_f32(v0, vg));
            vst1q_f32(py.add(i + 4), vmulq_f32(v1, vg));
            vst1q_f32(py.add(i + 8), vmulq_f32(v2, vg));
            vst1q_f32(py.add(i + 12), vmulq_f32(v3, vg));
            i += 16;
        }
        let s = vaddq_f32(vaddq_f32(a0, a1), vaddq_f32(a2, a3));
        let mut acc = vaddvq_f32(s) as f64;
        while i < n {
            let v = *px.add(i);
            acc += v as f64 * v as f64;
            *py.add(i) = v * g;
            i += 1;
        }
        let gg = g as f64 * g as f64;
        (acc, acc * gg)
    }
    #[cfg(not(target_arch = "aarch64"))]
    {
        let mut acc = 0.0f64;
        for (o, &v) in y[..n].iter_mut().zip(&x[..n]) {
            acc += v as f64 * v as f64;
            *o = v * g;
        }
        (acc, acc * g as f64 * g as f64)
    }
}

/// A block accumulator whose result does not depend on how the block was
/// split into host calls: the sample at block frame `k` always lands in
/// lane `k % 16`, every lane adds its samples in frame order, and the lanes
/// are reduced in a fixed order at the end. Multiplies and adds are kept
/// separate (never fused), in the NEON body and the scalar head/tail alike,
/// so both paths round identically. The NEON body is the same four-register
/// unrolled loop as `sum_sq`, run whenever the segment is lane-aligned.
#[derive(Clone, Copy, Debug)]
pub struct LaneAcc {
    lanes: [f32; 16],
}

impl Default for LaneAcc {
    fn default() -> Self {
        Self::new()
    }
}

impl LaneAcc {
    pub const fn new() -> Self {
        LaneAcc { lanes: [0.0; 16] }
    }

    pub fn clear(&mut self) {
        self.lanes = [0.0; 16];
    }

    /// The block total, reduced in a fixed order.
    pub fn total(&self) -> f64 {
        self.lanes.iter().map(|&v| v as f64).sum()
    }

    pub fn is_finite(&self) -> bool {
        self.lanes.iter().all(|v| v.is_finite())
    }

    /// Add `a[n] * b[n]` for a segment whose first frame is block frame
    /// `phase` (use the same slice twice for squares).
    #[inline]
    pub fn add_prod(&mut self, a: &[f32], b: &[f32], phase: usize) {
        let n = a.len().min(b.len());
        let mut i = 0;
        let mut lane = phase & 15;
        // scalar head up to the next lane-0 frame
        while i < n && lane != 0 {
            self.lanes[lane] += a[i] * b[i];
            i += 1;
            lane = (lane + 1) & 15;
        }
        #[cfg(target_arch = "aarch64")]
        // SAFETY: loads stay inside `a[..n]`/`b[..n]` (i + 16 <= n); the
        // lane array is 16 f32s, stored back as four 4-lane vectors.
        unsafe {
            let (pa, pb) = (a.as_ptr(), b.as_ptr());
            let l = self.lanes.as_mut_ptr();
            let mut a0 = vld1q_f32(l);
            let mut a1 = vld1q_f32(l.add(4));
            let mut a2 = vld1q_f32(l.add(8));
            let mut a3 = vld1q_f32(l.add(12));
            while i + 16 <= n {
                a0 = vaddq_f32(a0, vmulq_f32(vld1q_f32(pa.add(i)), vld1q_f32(pb.add(i))));
                a1 = vaddq_f32(a1, vmulq_f32(vld1q_f32(pa.add(i + 4)), vld1q_f32(pb.add(i + 4))));
                a2 = vaddq_f32(a2, vmulq_f32(vld1q_f32(pa.add(i + 8)), vld1q_f32(pb.add(i + 8))));
                a3 = vaddq_f32(a3, vmulq_f32(vld1q_f32(pa.add(i + 12)), vld1q_f32(pb.add(i + 12))));
                i += 16;
            }
            vst1q_f32(l, a0);
            vst1q_f32(l.add(4), a1);
            vst1q_f32(l.add(8), a2);
            vst1q_f32(l.add(12), a3);
        }
        // scalar tail (and the whole body off aarch64), lane 0 onward
        let mut lane = 0;
        while i < n {
            self.lanes[lane] += a[i] * b[i];
            i += 1;
            lane = (lane + 1) & 15;
        }
    }

    #[inline]
    pub fn add_sq(&mut self, x: &[f32], phase: usize) {
        self.add_prod(x, x, phase);
    }
}

/// Float32 sum-of-squares accumulator used by the speaker thermal meters.
///
/// Samples are accumulated with fused multiply-add into eight four-lane
/// vectors. The last four vectors (16 samples) are held aside: the eight
/// main accumulators are combined by halves first, then that tail is fused
/// into the four results. Two more halves and an adjacent-pair horizontal
/// reduction finish the sum. Keeping this state across calls makes the
/// result independent of how a thermal update was split by the host while
/// retaining the native 256-frame reduction order.
#[derive(Clone, Copy, Debug)]
pub struct PowerAcc {
    lanes: [f32; 32],
    tail: [f32; 16],
    frames: usize,
}

impl Default for PowerAcc {
    fn default() -> Self {
        Self::new()
    }
}

impl PowerAcc {
    pub const fn new() -> Self {
        PowerAcc { lanes: [0.0; 32], tail: [0.0; 16], frames: 0 }
    }

    pub fn clear(&mut self) {
        self.lanes = [0.0; 32];
        self.tail = [0.0; 16];
        self.frames = 0;
    }

    #[inline]
    pub fn add_sq(&mut self, x: &[f32], phase: usize) {
        debug_assert_eq!(self.frames, phase);
        for &v in x {
            let slot = self.frames & 15;
            if self.frames >= 16 {
                let lane = (self.frames - 16) & 31;
                let old = self.tail[slot];
                self.lanes[lane] = libm::fmaf(old, old, self.lanes[lane]);
            }
            self.tail[slot] = v;
            self.frames += 1;
        }
    }

    /// The Float32 block total in the native vector reduction order.
    pub fn total(&self) -> f32 {
        let mut half = [0.0f32; 16];
        for (i, v) in half.iter_mut().enumerate() {
            *v = self.lanes[i] + self.lanes[i + 16];
        }
        let tail_n = self.frames.min(16);
        let tail_start = if self.frames >= 16 { self.frames & 15 } else { 0 };
        for (i, v) in half.iter_mut().take(tail_n).enumerate() {
            let x = self.tail[(tail_start + i) & 15];
            *v = libm::fmaf(x, x, *v);
        }
        let mut quarter = [0.0f32; 8];
        for (i, v) in quarter.iter_mut().enumerate() {
            *v = half[i] + half[i + 8];
        }
        let mut vector = [0.0f32; 4];
        for (i, v) in vector.iter_mut().enumerate() {
            *v = quarter[i] + quarter[i + 4];
        }
        (vector[0] + vector[1]) + (vector[2] + vector[3])
    }
}

/// Replace every non-finite sample with 0 and return how many there were.
/// (Apple's graph has a non-finite guard at its head; the unit keeps one of
/// its own so a NaN can never poison the thermal state.)
#[inline]
pub fn sanitize(x: &mut [f32]) -> usize {
    let mut bad = 0;
    for v in x.iter_mut() {
        if !v.is_finite() {
            *v = 0.0;
            bad += 1;
        }
    }
    bad
}

/// One sample held to digital full scale: `clamp(x, -1, 1)`, a non-finite
/// sample 0. Every output sample goes through it, so no unit ever hands
/// the converter more than full scale or a non-finite value.
#[inline]
pub fn bound1(x: f32) -> f32 {
    if x.abs() < f32::INFINITY {
        x.clamp(-1.0, 1.0)
    } else {
        0.0
    }
}

/// The bound on what the model meters see, in units of full scale. The
/// meters follow the reference, which meters the program unclamped (a
/// tuning's own EQ can peak slightly over full scale, and under-metering is
/// the less protective direction); 16 FS is far above any real program yet
/// keeps every square sum finite (16 lanes of at most 1024 samples of
/// 256 FS^2 per update) and keeps NaN and Inf out of the model.
pub const METER_FS: f32 = 16.0;

/// One sample as the model meters see it: `clamp(x, -METER_FS, METER_FS)`,
/// a non-finite sample 0.
#[inline]
pub fn meter1(x: f32) -> f32 {
    if x.abs() < f32::INFINITY {
        x.clamp(-METER_FS, METER_FS)
    } else {
        0.0
    }
}

/// [`meter1`] in place.
#[inline]
pub fn meter(x: &mut [f32]) {
    for v in x.iter_mut() {
        *v = meter1(*v);
    }
}

/// [`bound1`] in place; returns how many samples were non-finite.
#[inline]
pub fn bound(x: &mut [f32]) -> usize {
    let mut bad = 0;
    for v in x.iter_mut() {
        bad += !v.is_finite() as usize;
        *v = bound1(*v);
    }
    bad
}

/// Deinterleave `frames` frames of `ch`-channel S16 into per-channel f32
/// (`out[c][n]`), scaled to [-1, 1). Used by the direct-ALSA sense reader
/// and by the bench; the LV2 path receives planar f32 from PipeWire.
pub fn deinterleave_s16(src: &[i16], ch: usize, out: &mut [&mut [f32]]) {
    const K: f32 = 1.0 / 32768.0;
    let frames = src.len() / ch.max(1);
    for (c, o) in out.iter_mut().enumerate().take(ch) {
        let m = frames.min(o.len());
        let o = &mut o[..m];
        for (n, s) in o.iter_mut().enumerate() {
            *s = src[n * ch + c] as f32 * K;
        }
    }
}

/// One sample held to `±lim` (a non-finite sample 0).
#[inline]
pub fn clamp1(x: f32, lim: f32) -> f32 {
    if x.abs() < f32::INFINITY {
        x.clamp(-lim, lim)
    } else {
        0.0
    }
}

/// [`clamp1`] in place.
#[inline]
pub fn clamp_in_place(x: &mut [f32], lim: f32) {
    for v in x.iter_mut() {
        *v = clamp1(*v, lim);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sig(n: usize, seed: u32) -> Vec<f32> {
        let mut s = seed;
        (0..n)
            .map(|_| {
                s = s.wrapping_mul(1664525).wrapping_add(1013904223);
                (s >> 8) as f32 / (1u32 << 24) as f32 * 2.0 - 1.0
            })
            .collect()
    }

    #[test]
    fn kernels_match_scalar() {
        for n in [0, 1, 7, 15, 16, 17, 96, 511, 512, 1024, 1031] {
            let x = sig(n, 3 + n as u32);
            let y = sig(n, 9 + n as u32);
            let ss: f64 = x.iter().map(|&v| v as f64 * v as f64).sum();
            assert!((sum_sq(&x) - ss).abs() <= 1e-5 * ss.max(1.0), "sum_sq {n}");
            let d: f64 = x.iter().zip(&y).map(|(&a, &b)| a as f64 * b as f64).sum();
            assert!((dot(&x, &y) - d).abs() <= 1e-5 * ss.max(1.0), "dot {n}");
            let pk = x.iter().fold(0.0f32, |m, v| m.max(v.abs()));
            assert_eq!(peak_abs(&x), pk);
            let mut o = vec![0.0; n];
            let (pi, po) = scale_to_with_power(&x, 0.5, &mut o);
            assert!((pi - ss).abs() <= 1e-5 * ss.max(1.0));
            assert!((po - ss * 0.25).abs() <= 1e-5 * ss.max(1.0));
            for i in 0..n {
                assert_eq!(o[i], x[i] * 0.5);
            }
        }
    }

    #[test]
    fn lane_acc_is_split_invariant_and_matches_scalar() {
        let x = sig(2048, 5);
        let mut whole = LaneAcc::new();
        whole.add_sq(&x, 0);
        let exact: f64 = x.iter().map(|&v| v as f64 * v as f64).sum();
        assert!((whole.total() - exact).abs() < 1e-5 * exact);
        for split in [1usize, 3, 7, 16, 17, 100, 511] {
            let mut a = LaneAcc::new();
            let mut pos = 0;
            while pos < x.len() {
                let n = split.min(x.len() - pos);
                a.add_sq(&x[pos..pos + n], pos);
                pos += n;
            }
            assert_eq!(a.total().to_bits(), whole.total().to_bits(), "split {split}");
        }
    }

    #[test]
    fn power_acc_is_split_invariant() {
        let x = sig(2048, 17);
        let mut whole = PowerAcc::new();
        whole.add_sq(&x, 0);
        for split in [1usize, 3, 7, 16, 31, 32, 33, 100, 511] {
            let mut a = PowerAcc::new();
            let mut pos = 0;
            while pos < x.len() {
                let n = split.min(x.len() - pos);
                a.add_sq(&x[pos..pos + n], pos);
                pos += n;
            }
            assert_eq!(a.total().to_bits(), whole.total().to_bits(), "split {split}");
        }
    }

    #[test]
    fn power_acc_matches_256_frame_reduction() {
        let x: Vec<f32> = (0..256).map(|i| (((i * 37) % 257) - 128) as f32 / 127.0).collect();
        let mut a = PowerAcc::new();
        a.add_sq(&x, 0);
        assert_eq!(a.total().to_bits(), 0x42ae_5a30);
    }

    #[test]
    fn peak_sees_nan() {
        let mut x = vec![0.1f32; 40];
        x[33] = f32::NAN;
        assert_eq!(peak_abs(&x), f32::INFINITY);
        x[33] = 0.0;
        x[3] = f32::NAN;
        assert_eq!(peak_abs(&x), f32::INFINITY);
    }

    #[test]
    fn dot_f32_4_matches_dot_f32() {
        for n in [0usize, 1, 2, 3, 4, 7, 15, 16, 17, 31, 32, 33, 63, 64, 191, 319] {
            let taps = sig(n, 11 + n as u32);
            let x = sig(n + 3, 29 + n as u32);
            let got = dot_f32_4(&taps, &x);
            for (k, &v) in got.iter().enumerate() {
                let want = dot_f32(&taps, &x[k..k + n]);
                assert_eq!(v.to_bits(), want.to_bits(), "n={n} k={k}: got {v} want {want}");
            }
        }
    }

    #[test]
    fn dot_f32_2x2_matches_dot_f32() {
        for n in [0usize, 1, 2, 3, 4, 7, 15, 16, 17, 31, 32, 33, 63, 64, 191, 319] {
            let taps0 = sig(n, 13 + n as u32);
            let taps1 = sig(n, 47 + n as u32);
            let x = sig(n + 1, 71 + n as u32);
            let got = dot_f32_2x2(&taps0, &taps1, &x);
            for k in 0..2 {
                assert_eq!(got[0][k].to_bits(), dot_f32(&taps0, &x[k..k + n]).to_bits(), "b=0 n={n} k={k}");
                assert_eq!(got[1][k].to_bits(), dot_f32(&taps1, &x[k..k + n]).to_bits(), "b=1 n={n} k={k}");
            }
        }
    }

    #[test]
    #[should_panic]
    fn dot_f32_4_panics_on_short_input() {
        let taps = sig(16, 1);
        let x = sig(18, 2);
        let _ = dot_f32_4(&taps, &x);
    }

    #[test]
    #[should_panic]
    fn dot_f32_2x2_panics_on_short_input() {
        let taps0 = sig(16, 1);
        let taps1 = sig(16, 2);
        let x = sig(16, 3);
        let _ = dot_f32_2x2(&taps0, &taps1, &x);
    }
}
