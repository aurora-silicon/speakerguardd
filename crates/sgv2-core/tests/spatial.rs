// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

use sgv2_core::blob::{machine_field, BlobError};
use sgv2_core::spatial::artifact::{self, Binding};
use sgv2_core::spatial::{
    ChannelSpec, Engine, Params, CHANNELS, CH_FC, CH_FL, CH_FR, CH_LFE, CH_RL, CH_SL, CH_SR, CH_TFL,
};

fn sine(freq: f64, frames: usize, amp: f32) -> Vec<f32> {
    (0..frames).map(|i| amp * (2.0 * std::f64::consts::PI * freq * i as f64 / 48_000.0).sin() as f32).collect()
}

fn rms(x: &[f32]) -> f64 {
    let s: f64 = x.iter().map(|&v| f64::from(v) * f64::from(v)).sum();
    (s / x.len().max(1) as f64).sqrt()
}

fn run_engine(engine: &mut Engine, bufs: &[Vec<f32>; CHANNELS], frames: usize) -> (Vec<f32>, Vec<f32>) {
    let mut l = vec![0.0f32; frames];
    let mut r = vec![0.0f32; frames];
    let ins: [&[f32]; CHANNELS] = std::array::from_fn(|c| &bufs[c][..frames]);
    engine.process(&ins, &mut [&mut l[..], &mut r[..]], frames);
    (l, r)
}

#[test]
fn stereo_only_is_bit_exact_passthrough() {
    let mut engine = Engine::new(Params::standard(48_000)).unwrap();
    let n = 1024;
    let mut bufs: [Vec<f32>; CHANNELS] = std::array::from_fn(|_| vec![0.0; n]);
    bufs[CH_FL] = sine(1_000.0, n, 0.5);
    bufs[CH_FR] = sine(2_500.0, n, 0.3);
    let (l, r) = run_engine(&mut engine, &bufs, n);
    assert!(!engine.spatial_active());
    assert_eq!(l, bufs[CH_FL]);
    assert_eq!(r, bufs[CH_FR]);
}

#[test]
fn side_channels_produce_expected_ild_and_itd() {
    let mut engine = Engine::new(Params::standard(48_000)).unwrap();
    let n = 4096;
    let mut bufs: [Vec<f32>; CHANNELS] = std::array::from_fn(|_| vec![0.0; n]);
    // Side-left 3 kHz tone: left ear must be substantially louder than right.
    bufs[CH_SL] = sine(3_000.0, n, 0.5);
    let (l, r) = run_engine(&mut engine, &bufs, n);
    assert!(engine.spatial_active());
    assert!(rms(&l[1024..]) > 2.0 * rms(&r[1024..]), "SL left={} right={}", rms(&l[1024..]), rms(&r[1024..]));

    // Side-right impulse: right ear must arrive earlier than left (Woodworth ITD).
    engine.reset();
    let mut imp: [Vec<f32>; CHANNELS] = std::array::from_fn(|_| vec![0.0; 2048]);
    // Prime fade into spatial mode with tiny DC on FC, then fire SR impulse at frame 1024.
    imp[CH_FC].fill(1e-4);
    imp[CH_SR][1024] = 1.0;
    let (il, ir) = run_engine(&mut engine, &imp, 2048);
    let peak_l = il[1000..1120].iter().enumerate().max_by(|a, b| a.1.abs().partial_cmp(&b.1.abs()).unwrap()).unwrap().0;
    let peak_r = ir[1000..1120].iter().enumerate().max_by(|a, b| a.1.abs().partial_cmp(&b.1.abs()).unwrap()).unwrap().0;
    assert!(peak_l > peak_r + 10, "expected contralateral left ITD > 10 samples: peak_l={peak_l} peak_r={peak_r}");
}

#[test]
fn center_and_lfe_are_symmetric_and_lfe_is_lowpassed() {
    let mut engine = Engine::new(Params::standard(48_000)).unwrap();
    let n = 4096;
    let mut fc: [Vec<f32>; CHANNELS] = std::array::from_fn(|_| vec![0.0; n]);
    fc[CH_FC] = sine(1_000.0, n, 0.5);
    let (l, r) = run_engine(&mut engine, &fc, n);
    for (a, b) in l.iter().zip(&r) {
        assert!((a - b).abs() < 1e-6);
    }

    engine.reset();
    let mut lfe_lo: [Vec<f32>; CHANNELS] = std::array::from_fn(|_| vec![0.0; n]);
    lfe_lo[CH_LFE] = sine(50.0, n, 0.5);
    let (ll, rl) = run_engine(&mut engine, &lfe_lo, n);
    assert!((rms(&ll[1024..]) - rms(&rl[1024..])).abs() < 1e-6);

    engine.reset();
    let mut lfe_hi: [Vec<f32>; CHANNELS] = std::array::from_fn(|_| vec![0.0; n]);
    lfe_hi[CH_LFE] = sine(2_000.0, n, 0.5);
    let (lh, _) = run_engine(&mut engine, &lfe_hi, n);
    assert!(rms(&ll[1024..]) > 50.0 * rms(&lh[1024..]), "LFE must reject 2 kHz");
}

#[test]
fn rear_and_height_spectral_cues_differ_from_front() {
    let n = 4096;
    let mut e_rear = Engine::new(Params::standard(48_000)).unwrap();
    let mut rear: [Vec<f32>; CHANNELS] = std::array::from_fn(|_| vec![0.0; n]);
    rear[CH_RL] = sine(8_000.0, n, 0.5);
    let (rl, rr) = run_engine(&mut e_rear, &rear, n);

    let mut e_top = Engine::new(Params::standard(48_000)).unwrap();
    let mut top: [Vec<f32>; CHANNELS] = std::array::from_fn(|_| vec![0.0; n]);
    top[CH_TFL] = sine(8_000.0, n, 0.5);
    let (tl, tr) = run_engine(&mut e_top, &top, n);

    let rear_e = rms(&rl[1024..]) + rms(&rr[1024..]);
    let top_e = rms(&tl[1024..]) + rms(&tr[1024..]);
    assert!(top_e > rear_e * 1.4, "8 kHz elevation cue ({top_e}) must exceed rear shadow ({rear_e})");
}

#[test]
fn hostile_nonfinite_inputs_produce_finite_output() {
    let mut engine = Engine::new(Params::standard(48_000)).unwrap();
    let n = 512;
    let mut bufs: [Vec<f32>; CHANNELS] = std::array::from_fn(|_| vec![0.0; n]);
    bufs[CH_FL][0] = f32::NAN;
    bufs[CH_FR][1] = f32::INFINITY;
    bufs[CH_SL][2] = f32::NEG_INFINITY;
    bufs[CH_FC][3] = 0.25;
    let (l, r) = run_engine(&mut engine, &bufs, n);
    assert!(l.iter().all(|v| v.is_finite()));
    assert!(r.iter().all(|v| v.is_finite()));
}

#[test]
fn artifact_roundtrip_and_corruption_checks() {
    let p = Params::standard(48_000);
    let b = Binding { machine: machine_field("j000").unwrap(), acoustic_id: 99, unit: [0xAB; artifact::UNIT_LEN] };
    let bytes = artifact::encode(&p, &b).unwrap();
    assert_eq!(bytes.len(), artifact::TOTAL_LEN);
    let (h, dec) = artifact::decode(&bytes).unwrap();
    assert_eq!(h.sample_rate, 48_000);
    assert_eq!(h.channels, CHANNELS as u32);
    assert_eq!(h.binding, b);
    assert_eq!(h.binding.machine(), Some("j000"));
    assert!(h.binding.unit_bound());
    assert_eq!(dec, p);

    let mut bad_crc = bytes.clone();
    bad_crc[artifact::HEADER_LEN] ^= 1;
    assert_eq!(artifact::decode(&bad_crc), Err(BlobError::Crc));

    let mut bad_magic = bytes.clone();
    bad_magic[0] = b'X';
    assert_eq!(artifact::decode(&bad_magic), Err(BlobError::Magic));

    assert_eq!(artifact::decode(&bytes[..bytes.len() - 1]), Err(BlobError::Length));

    let mut bad_params = p;
    bad_params.channels[0] = ChannelSpec::new(200.0, 0.0, 1.0, 1.0, 0.0);
    assert!(artifact::encode(&bad_params, &b).is_none());
    assert!(Engine::new(bad_params).is_none());
}

#[test]
fn binding_rejects_trailing_non_nul_machine_bytes() {
    let p = Params::standard(48_000);
    let bad = Binding { machine: *b"j000\0BAD", acoustic_id: 99, unit: [0xAB; artifact::UNIT_LEN] };
    assert_eq!(bad.machine(), None);
    assert!(artifact::encode(&p, &bad).is_none());

    let good = Binding { machine: machine_field("j000").unwrap(), acoustic_id: 99, unit: [0xAB; artifact::UNIT_LEN] };
    let mut raw = artifact::encode(&p, &good).unwrap();
    raw[24..32].copy_from_slice(b"j000\0BAD");
    let crc = sgv2_core::blob::crc32(&raw[..artifact::TOTAL_LEN - 4]);
    raw[artifact::TOTAL_LEN - 4..].copy_from_slice(&crc.to_le_bytes());
    assert_eq!(artifact::decode(&raw), Err(BlobError::Length));
}
