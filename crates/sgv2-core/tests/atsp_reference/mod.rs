//! Independent ATSP gain calculations for the unit and integration tests.

fn coefficients(rate: f64) -> (f32, f32, f32, f32) {
    // RBJ low pass from the documented frequency and Q. As in the filter,
    // quantize the coefficients before expanding the block responses.
    let w = 2.0 * core::f64::consts::PI * 20.0 / rate;
    let alpha = libm::sin(w) / (2.0 * 0.651_333_3);
    let cos = libm::cos(w);
    let b0 = ((1.0 - cos) / 2.0 / (1.0 + alpha)) as f32;
    let b1 = 2.0 * b0;
    let a1 = (-2.0 * cos / (1.0 + alpha)) as f32;
    let a2 = ((1.0 - alpha) / (1.0 + alpha)) as f32;
    (b0, b1, a1, a2)
}

/// Express both multichannel paths in terms of the preceding two
/// samples. A one-frame fragment rounds the feedback product first,
/// whereas the transposed path rounds the feedforward product first.
pub fn multichannel(rate: f64, x: &[f32], fragments: &[usize]) -> Vec<f32> {
    let (b0, b1, a1, a2) = coefficients(rate);
    let (mut x1, mut x2, mut y1, mut y2) = (0.0, 0.0, 0.0, 0.0);
    let mut out = Vec::with_capacity(x.len());
    for &size in fragments.iter().cycle() {
        let end = (out.len() + size).min(x.len());
        let single = end - out.len() == 1;
        for &v in &x[out.len()..end] {
            let z = if single { b0.mul_add(x2, -a2 * y2) } else { (-a2).mul_add(y2, b0 * x2) };
            let y = b0.mul_add(v, (-a1).mul_add(y1, b1.mul_add(x1, z)));
            (x2, x1, y2, y1) = (x1, v, y1, y);
            out.push(y);
        }
        if end == x.len() {
            break;
        }
    }
    out
}

/// Mono groups each call into eights, then a possible four, then singles.
pub fn mono(rate: f64, x: &[f32], sizes: &[usize]) -> Vec<f32> {
    let (b0, b1, a1, a2) = coefficients(rate);
    // G = 1/A, H = b0 (1 + z^-1)^2 G. Form both in f64.
    let mut g = [0.0f64; 10];
    g[2] = 1.0;
    for i in 3..10 {
        g[i] = -f64::from(a1) * g[i - 1] - f64::from(a2) * g[i - 2];
    }
    let gg = |i: isize| g[(i + 2) as usize] as f32;
    let hh = |i: isize| {
        if i < 0 {
            return 0.0;
        }
        let k = i as usize;
        (f64::from(b0) * (g[k + 2] + 2.0 * g[k + 1] + g[k])) as f32
    };
    let fma = f32::mul_add;
    let (mut s1, mut s2) = (0.0f32, 0.0f32);
    let mut out = Vec::with_capacity(x.len());
    let (mut i, mut k) = (0, 0);
    while i < x.len() {
        let m = sizes[k % sizes.len()].min(x.len() - i);
        let call = &x[i..i + m];
        let mut j = 0;
        while j < m {
            let group = if m - j >= 8 {
                8
            } else if m - j >= 4 {
                4
            } else {
                1
            };
            let xs = &call[j..j + group];
            let mut y = [0.0f32; 8];
            if group == 1 {
                let yy = fma(b0, xs[0], s1);
                let n1 = fma(-a1, yy, fma(b1, xs[0], s2));
                let n2 = fma(b0, xs[0], -a2 * yy);
                (s1, s2) = (n1, n2);
                out.push(yy);
                j += 1;
                continue;
            }
            for (kk, yk) in y.iter_mut().enumerate().take(group) {
                let kk = kk as isize;
                let mut lo = hh(kk) * xs[0];
                for t in 1..4 {
                    lo = fma(hh(kk - t), xs[t as usize], lo);
                }
                lo = fma(gg(kk), s1, lo);
                *yk = if kk < 4 {
                    fma(gg(kk - 1), s2, lo)
                } else {
                    let mut hi = hh(kk - 4) * xs[4];
                    hi = fma(gg(kk - 1), s2, hi);
                    for t in 5..8 {
                        hi = fma(hh(kk - t), xs[t as usize], hi);
                    }
                    lo + hi
                };
            }
            let (p, q) = (group - 2, group - 1);
            let n1 = fma(-a1, y[q], fma(-a2, y[p], fma(b1, xs[q], b0 * xs[p])));
            let n2 = fma(-a2, y[q], fma(0.0, y[p], fma(b0, xs[q], 0.0 * xs[p])));
            (s1, s2) = (n1, n2);
            out.extend_from_slice(&y[..group]);
            j += group;
        }
        i += m;
        k += 1;
    }
    out
}
