// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! Timing of the microphone chain, whole and by part, on synthetic noise.
//!
//! ```text
//! mic-bench --tunings-root DIR --aid N [--seconds S]
//! ```
//!
//! Compiles the AID's chain (`aurora_speaker_tuning::mic`), renders `S`
//! seconds (default 20) of independent noise per microphone in 480-frame
//! host blocks and prints the real-time factor of the whole chain and of
//! reduced chains (no post stages, no pre stages, no frequency stages, the
//! bare transform and beam), so the parts' shares follow by difference, and
//! one transform pair alone by each body (`mic::fft`: the scalar reference
//! and the fast body, NEON on aarch64) with the two bodies' largest
//! difference. No tuning data is part of this repository.

use aurora_speaker_tuning::bundle::Bundle;
use aurora_speaker_tuning::mic;
use aurora_speaker_tuning::Diagnostics;
use sgv2_core::mic::fft::{Complex, Fft};
use sgv2_core::mic::{Engine, Params, Stage};
use std::hint::black_box;
use std::time::Instant;

fn usage() -> ! {
    eprintln!("usage: mic-bench --tunings-root DIR --aid N [--seconds S]");
    std::process::exit(2)
}

fn noise(n: usize, seed: u32) -> Vec<f32> {
    let mut s = seed.wrapping_mul(2_654_435_761).wrapping_add(1);
    (0..n)
        .map(|_| {
            s = s.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            ((s >> 8) as f32 / (1u32 << 24) as f32 * 2.0 - 1.0) * 0.1
        })
        .collect()
}

/// Seconds of wall time per second of audio.
fn time(p: &Params, x: &[Vec<f32>]) -> f64 {
    let mut p = p.clone();
    p.partial = p.pre.iter().chain(&p.post).any(|s| matches!(s, Stage::Identity(_)));
    let mut e = Engine::new(p.clone()).unwrap_or_else(|| {
        eprintln!("reduced chain refused");
        std::process::exit(1)
    });
    let n = x[0].len();
    let mut y = vec![0.0f32; 480];
    let t = Instant::now();
    let mut at = 0;
    while at + 480 <= n {
        let ins: Vec<&[f32]> = x.iter().map(|c| &c[at..at + 480]).collect();
        e.process(&ins, &mut y, 480);
        black_box(&y);
        at += 480;
    }
    t.elapsed().as_secs_f64() / (n as f64 / p.sample_rate as f64)
}

fn main() {
    let mut it = std::env::args().skip(1);
    let (mut root, mut aid, mut secs) = (None, None, 20.0f64);
    while let Some(a) = it.next() {
        let mut v = || it.next().unwrap_or_else(|| usage());
        match a.as_str() {
            "--tunings-root" => root = Some(std::path::PathBuf::from(v())),
            "--aid" => aid = v().trim_start_matches("AID").parse::<u32>().ok(),
            "--seconds" => secs = v().parse().unwrap_or_else(|_| usage()),
            _ => usage(),
        }
    }
    let b = Bundle::from_tunings_root(&root.unwrap_or_else(|| usage()), aid.unwrap_or_else(|| usage())).unwrap_or_else(
        |e| {
            eprintln!("{e}");
            std::process::exit(1)
        },
    );
    let mut d = Diagnostics::default();
    let opts = mic::Options { allow_partial: true, ..Default::default() };
    let c = mic::compile(&b, &opts, &mut d).unwrap_or_else(|e| {
        eprintln!("{e}");
        std::process::exit(1)
    });
    let p = c.params.unwrap_or_else(|| {
        eprintln!("no chain: {:?}", c.report.refusals);
        std::process::exit(1)
    });
    let n = (secs * p.sample_rate as f64) as usize;
    let x: Vec<Vec<f32>> = (0..p.mics).map(|m| noise(n, m as u32 + 1)).collect();

    let full = time(&p, &x);
    let mut q = p.clone();
    q.post.clear();
    let no_post = time(&q, &x);
    q.pre.clear();
    let no_pre = time(&q, &x);
    q.freq.clear();
    let no_freq = time(&q, &x);
    q.refs.clear();
    let bare = time(&q, &x);

    // one analysis + one synthesis transform at the chain's size, by each
    // body, and how far the two bodies' spectra differ
    let size = p.stft.size;
    let mut f = Fft::new(size).unwrap();
    let x0: Vec<Complex> = (0..size).map(|i| Complex::new(x[0][i] as f64, 0.0)).collect();
    let reps = 20_000;
    let pair = |f: &mut Fft, fast: bool| {
        let mut buf = x0.clone();
        let t = Instant::now();
        for _ in 0..reps {
            if fast {
                f.forward_fast(&mut buf);
                f.inverse_fast(&mut buf);
            } else {
                f.forward_scalar(&mut buf);
                f.inverse_scalar(&mut buf);
            }
            black_box(&mut buf);
        }
        t.elapsed().as_secs_f64() / reps as f64 * 1e6
    };
    let pair_scalar_us = pair(&mut f, false);
    let pair_fast_us = pair(&mut f, true);
    let (mut a, mut b) = (x0.clone(), x0.clone());
    f.forward_scalar(&mut a);
    f.forward_fast(&mut b);
    let peak = a.iter().fold(0.0f64, |m, v| m.max(v.re.abs()).max(v.im.abs()));
    let diff = a.iter().zip(&b).fold(0.0f64, |m, (u, v)| m.max((u.re - v.re).abs()).max((u.im - v.im).abs()));
    let frames_per_s = p.sample_rate as f64 / p.stft.hop as f64;

    let pct = |v: f64| 100.0 * v / full;
    println!(
        "{}",
        serde_json::json!({
            "aid": aid,
            "mics": p.mics,
            "hop": p.stft.hop,
            "pre": p.pre.len(),
            "refs": p.refs.len(),
            "freq": p.freq.len(),
            "post": p.post.len(),
            "rtf_full": full,
            "rtf_no_post": no_post,
            "rtf_no_pre": no_pre,
            "rtf_no_freq": no_freq,
            "rtf_bare": bare,
            "share_post_pct": pct(full - no_post),
            "share_pre_pct": pct(no_post - no_pre),
            "share_freq_pct": pct(no_pre - no_freq),
            "share_refs_pct": pct(no_freq - bare),
            "share_bare_pct": pct(bare),
            "engine_fft": if cfg!(target_arch = "aarch64") { "fast" } else { "scalar" },
            "fft_pair_scalar_us": pair_scalar_us,
            "fft_pair_fast_us": pair_fast_us,
            "fft_pair_scalar_rtf_per_frame_rate": pair_scalar_us * 1e-6 * frames_per_s,
            "fft_fast_vs_scalar_max_rel": diff / peak,
        })
    );
}
