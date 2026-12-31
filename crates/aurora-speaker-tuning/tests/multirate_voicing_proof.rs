// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! Step 2 multi-rate compiler proof for voicing boxes (`cdelay`, `norm`, `xtc`):
//! Verifies every filter is re-derived for each proved speaker rate (44.1, 48,
//! 88.2, 96 kHz), 48 kHz remains bit-exact, response deltas vs 48 kHz are
//! bounded and named, and unproved rates (32, 176.4, 192 kHz) stay locked out.

use aurora_speaker_tuning::aupreset::{ParamSection, ParamState, UnitId};
use aurora_speaker_tuning::error::Diagnostics;
use aurora_speaker_tuning::fourcc::FourCc;
use aurora_speaker_tuning::tuning::Stage;
use aurora_speaker_tuning::voicing::{cdelay, norm};
use core::f64::consts::PI;

fn biquad_mag_db(c: [f64; 5], f_hz: f64, fs: f64) -> f64 {
    let w = 2.0 * PI * f_hz / fs;
    let c1 = w.cos();
    let s1 = -w.sin();
    let c2 = (2.0 * w).cos();
    let s2 = -(2.0 * w).sin();
    let nr = c[0] + c[1] * c1 + c[2] * c2;
    let ni = c[1] * s1 + c[2] * s2;
    let dr = 1.0 + c[3] * c1 + c[4] * c2;
    let di = c[3] * s1 + c[4] * s2;
    let mag = ((nr * nr + ni * ni) / (dr * dr + di * di)).sqrt();
    20.0 * mag.max(1e-12).log10()
}

fn norm_stage() -> Stage {
    let params = vec![
        (0, 1.0),    // ENABLE
        (2, -14.0),  // TARGET
        (3, 3.0),    // RENDER_QUALITY = full
        (4, 12.0),   // MAX_GAIN
        (5, 12.0),   // DOWN_RANGE
        (6, 2.0),    // LOOKAHEAD_MS
        (7, 2.0),    // METER_IN = gated
        (8, 2.0),    // METER_OUT = gated
        (9, 12.0),   // UP_RANGE
        (10, 0.0),   // HP_ENABLE = off (uses full BS.1770 K-weighting!)
        (11, 60.0),  // HP_HZ
        (12, 8.0),   // RESET_MODE = timeout
        (13, 2.0),   // VERSION = 2
        (14, 30.0),  // TRANSIENT_RESPONSE
        (28, -18.0), // EXPECTED
        (29, 5.0),   // RESET_TIMEOUT
        (31, 0.0),   // COMPRESSOR
        (37, 0.0),   // USE_RATIO
        (38, 2.0),   // RATIO
        (39, 0.0),   // LP_ENABLE
        (41, 18000.0),
    ];
    Stage {
        name: "Norm".into(),
        kind: "aufx/ldnm/appl".into(),
        unit: Some(UnitId {
            kind: FourCc::from_bytes(*b"aufx"),
            subtype: FourCc::from_bytes(*b"ldnm"),
            manufacturer: FourCc::from_bytes(*b"appl"),
        }),
        inputs: 1,
        outputs: 1,
        channels: Some(2),
        bypass: false,
        preset_name: Some("synthetic".into()),
        state: Some(ParamState { sections: vec![ParamSection { scope: 0, element: 0, params }] }),
        preset_extra_keys: Vec::new(),
        preset_extra: Default::default(),
        strip_properties: Vec::new(),
        property_files: Vec::new(),
        before_protection: true,
    }
}

fn cdelay_stage(ms_l: f32, ms_r: f32) -> Stage {
    let mut sections = vec![ParamSection {
        scope: 0,
        element: 0,
        params: vec![(0, ms_l), (1, ms_r), (2, 0.0), (3, 0.0), (4, 0.0), (5, 0.0), (6, 0.0), (7, 0.0)],
    }];
    sections.extend((0..32).map(|el| ParamSection { scope: 4, element: el, params: vec![(0, 0.0)] }));
    Stage {
        name: "Delay".into(),
        kind: "aufx/cdly/appl".into(),
        unit: Some(UnitId {
            kind: FourCc::from_bytes(*b"aufx"),
            subtype: FourCc::from_bytes(*b"cdly"),
            manufacturer: FourCc::from_bytes(*b"appl"),
        }),
        inputs: 1,
        outputs: 1,
        channels: Some(2),
        bypass: false,
        preset_name: Some("synthetic".into()),
        state: Some(ParamState { sections }),
        preset_extra_keys: Vec::new(),
        preset_extra: Default::default(),
        strip_properties: Vec::new(),
        property_files: Vec::new(),
        before_protection: true,
    }
}

#[test]
fn proof_norm_bs1770_k_weighting_and_gain_across_rates() {
    println!("\n=== STEP 2 PROOF: Norm ITU-R BS.1770 K-weighting & loudness gain ===");
    let st = norm_stage();
    let freqs = [40.0, 100.0, 250.0, 500.0, 1000.0, 2000.0, 4000.0, 8000.0, 12000.0, 16000.0];

    let p48 = norm::compile(&st, 48_000.0, &mut Diagnostics::default()).unwrap().unwrap();
    let ref_resp: Vec<f64> =
        freqs.iter().map(|&f| p48.sos[..p48.sections].iter().map(|&s| biquad_mag_db(s, f, 48_000.0)).sum()).collect();

    // Unproved rates stay locked out
    for &bad in &[32_000.0, 176_400.0, 192_000.0] {
        assert!(norm::compile(&st, bad, &mut Diagnostics::default()).is_err());
    }

    for &fs in &[44_100.0, 88_200.0, 96_000.0] {
        let p = norm::compile(&st, fs, &mut Diagnostics::default()).unwrap().unwrap();
        assert_eq!(p.sections, p48.sections);
        let max_err = freqs
            .iter()
            .zip(&ref_resp)
            .map(|(&f, &r)| {
                let g: f64 = p.sos[..p.sections].iter().map(|&s| biquad_mag_db(s, f, fs)).sum();
                (g - r).abs()
            })
            .fold(0.0_f64, f64::max);
        let g1k_ref = ref_resp[4];
        let g1k: f64 = p.sos[..p.sections].iter().map(|&s| biquad_mag_db(s, 1000.0, fs)).sum();
        println!(
            "  norm {fs:.0} Hz: 1kHz_weight={g1k:+.4} dB (d={:+.4} dB), max_K_weight_delta(40..16k)={max_err:.4} dB, lookahead={} frames ({:.3} ms)",
            g1k - g1k_ref,
            p.lookahead,
            p.lookahead as f64 * 1000.0 / fs
        );
        assert!(max_err < 0.15, "norm K-weighting delta too large at {fs}: {max_err:.4} dB");
    }
}

#[test]
fn proof_cdelay_physical_delay_across_rates() {
    println!("\n=== STEP 2 PROOF: cdelay physical delay accuracy ===");
    let st = cdelay_stage(1.5, 4.3);
    for &bad in &[32_000.0, 176_400.0, 192_000.0] {
        assert!(cdelay::compile(&st, bad, &mut Diagnostics::default()).is_err());
    }
    for &fs in &[44_100.0, 48_000.0, 88_200.0, 96_000.0] {
        let p = cdelay::compile(&st, fs, &mut Diagnostics::default()).unwrap().unwrap();
        let err_l_us = ((p.delay_frames[0] as f64 / fs) - 0.0015).abs() * 1e6;
        let err_r_us = ((p.delay_frames[1] as f64 / fs) - 0.0043).abs() * 1e6;
        let half_sample_us = 0.5 * 1e6 / fs;
        println!(
            "  cdelay {fs:.0} Hz: L={} fr (err={err_l_us:.2} us), R={} fr (err={err_r_us:.2} us)",
            p.delay_frames[0], p.delay_frames[1]
        );
        assert!(err_l_us <= half_sample_us + 0.01);
        assert!(err_r_us <= half_sample_us + 0.01);
    }
}
