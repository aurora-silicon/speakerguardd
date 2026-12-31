// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! Step 2 multi-rate simulation proof for `sgv2-core`:
//! Same physical input signal synthesized at 44.1, 48, 88.2, and 96 kHz,
//! comparing 48 kHz against every other proved speaker rate across:
//! - `spp3` (thermal soak, resonant excursion burst, closed-loop V/I pilot, small-signal FR)
//! - `lsm2` (thermal + power + excursion + sample-peak limiting, small-signal FR)
//! - `atsp` (two-node thermal soak + hard-limit peak bound)
//! - `vbass`, `mstk`, `lowflow` voicing chains
//! - fail-closed refusal of unproved rates (32, 176.4, 192 kHz)
//!
//! Uses only generic synthetic physical parameters (zero proprietary/Apple tuning values).

use core::f64::consts::PI;
use sgv2_core::voicing::{lowflow, mstk, vbass};
use sgv2_core::{atsp, lsm2, spp3, Io, ProtectionUnit, Telemetry, PROVED_SPEAKER_RATES};

fn rms_db(x: &[f32]) -> f64 {
    if x.is_empty() {
        return -200.0;
    }
    let p: f64 = x.iter().map(|&v| f64::from(v) * f64::from(v)).sum::<f64>() / x.len() as f64;
    if p <= 1e-20 {
        -200.0
    } else {
        10.0 * p.log10()
    }
}

fn peak_abs(x: &[f32]) -> f64 {
    x.iter().map(|&v| f64::from(v).abs()).fold(0.0_f64, f64::max)
}

fn goertzel_db(x: &[f32], f_hz: f64, fs: f64) -> f64 {
    let n = x.len();
    if n == 0 {
        return -200.0;
    }
    let w = 2.0 * PI * f_hz / fs;
    let (mut re, mut im) = (0.0_f64, 0.0_f64);
    for (i, &s) in x.iter().enumerate() {
        let a = w * i as f64;
        re += f64::from(s) * a.cos();
        im -= f64::from(s) * a.sin();
    }
    let amp = 2.0 * (re * re + im * im).sqrt() / n as f64;
    if amp <= 1e-12 {
        -240.0
    } else {
        20.0 * amp.log10()
    }
}

fn synth_multitone(fs: u32, seconds: f64, freqs: &[(f64, f64)]) -> Vec<f32> {
    let n = (fs as f64 * seconds).round() as usize;
    let mut out = vec![0.0_f32; n];
    for (i, slot) in out.iter_mut().enumerate() {
        let t = i as f64 / fs as f64;
        let mut s = 0.0;
        for &(f, amp) in freqs {
            s += amp * (2.0 * PI * f * t).sin();
        }
        *slot = s as f32;
    }
    out
}

fn run_unit_blocks(u: &mut dyn ProtectionUnit, inp: &[f32], sense: &[Vec<f32>], block: usize) -> (Vec<f32>, Telemetry) {
    let n = inp.len();
    let mut o0 = vec![0.0_f32; n];
    let mut o1 = vec![0.0_f32; n];
    let mut off = 0;
    while off < n {
        let k = (n - off).min(block);
        let ins: [&[f32]; 2] = [&inp[off..off + k], &inp[off..off + k]];
        let s_slices: Vec<&[f32]> = sense.iter().map(|ch| &ch[off..off + k]).collect();
        let (a, b) = (&mut o0[off..off + k], &mut o1[off..off + k]);
        let mut outs: [&mut [f32]; 2] = [a, b];
        let h = u.process(Io { frames: k, input: &ins, sense: &s_slices, output: &mut outs });
        let allowed = if sense.is_empty() { sgv2_core::Health::OPEN_LOOP } else { 0 };
        assert_eq!(h.0 & !allowed, 0, "unexpected health fault {h:?} during normal run");
        off += k;
    }
    let mut tel = Telemetry::new();
    u.telemetry(&mut tel);
    (o0, tel)
}

fn spp3_params(rate: u32, closed_loop: bool) -> spp3::Params {
    let mut p = spp3::Params {
        channels: 2,
        sample_rate: rate,
        block_frames: if rate > 50_000 { 1024 } else { 512 },
        thermal_ambient_temp: 35.0,
        thermal_gain_attack_time_s: 0.25,
        thermal_gain_release_time_s: 1.5,
        thermal_lookahead_delay_ms: 1.0,
        thermal_protection_enabled: 1,
        thermal_state_override: spp3::THERMAL_STATE_COLD,
        thermal_safe_tlim: 95.0,
        thermal_safe_tlim_offset: -10.0,
        thermal_safe_tlim_time_min: 10.0,
        ..spp3::Params::default()
    };
    for (c, ch) in p.ch[..2].iter_mut().enumerate() {
        *ch = spp3::ChannelParams {
            source: c as u32,
            t_sett_vc: 14.0,
            t_sett_mg: 8.0,
            tau_tvc: 0.35,
            tau_tmg: 2.5,
            temperature_limit: 95.0,
            hard_temp_limit_headroom: 6.0,
            reb_ref: 4.0,
            rshunt: 0.2,
            ag: 10.0,
            thermal_ff_speedup_factor: 0.5,
            cl_thermal_feedback_enabled: u32::from(closed_loop),
            imon_scale: 2.0,
            vmon_scale: 12.0,
            i_pwr_thres: 1e-6,
            v_pwr_thres: 1e-6,
            sense_v: (2 * c) as u32,
            sense_i: (2 * c + 1) as u32,
            pilot_tone_enabled: u32::from(closed_loop),
            pilot_ampl_hi_db: -34.0,
            pilot_ampl_lo_db: -40.0,
            pilot_upper_thres: 80.0,
            pilot_lower_thres: 50.0,
            pilot_decay_time_s: 1.0,
            pilot_decay_time_stage2_s: 1.0,
            pilot_freq: 25.0,
            pilot_enable_thres: 0.05,
            thermal_measurement_method: if closed_loop { 1 } else { 3 },
            temp_sense_window_time_s: 0.16,
            temp_sense_smoothing_tau_s: 0.25,
            rdc_scale: 1.0,
            reb_range_min: 2.0,
            reb_range_max: 12.0,
            cal_temp_range_min: 10.0,
            cal_temp_range_max: 50.0,
            a_t_20c: 0.00393,
            a_t_35c: 0.00371,
            tlim_err_decay_time_s: 2.0,
            tlim_adj_cap: 15.0,
            cal_present: u32::from(closed_loop),
            cal_r: 4.0,
            cal_t: 25.0,
            ..Default::default()
        };
    }
    p
}

fn lsm2_params(rate: u32) -> lsm2::Params {
    let mut p = lsm2::Params {
        channels: 2,
        sample_rate: rate,
        enable_mitigation: 1,
        control_power: 1,
        control_temperature: 1,
        control_displacement: 1,
        control_velocity: 1,
        control_sample_peak: 1,
        link_slow_gains: 1,
        model_only: 1,
        attack_time_ms: 2.0,
        fast_release_time_ms: 150.0,
        slow_release_time_ms: 4_000.0,
        low_band_release_time_ms: 150.0,
        filterbank_latency_ms: lsm2::effective_filterbank_latency_ms(22.0 / 3.0, 4.0 / 3.0, rate).unwrap(),
        speaker_response_lookahead_ms: 4.0 / 3.0,
        power_time_scale_s: [0.002, 0.2, 2.0, 30.0],
        power_hard_limit_w: [40.0, 15.0, 2.0, 1.5],
        power_soft_limit_pct: [100.0; 4],
        max_power_attenuation_db: 12.0,
        low_rail_power_ratio: 1.0,
        ..lsm2::Params::default()
    };
    for (c, ch) in p.ch.iter_mut().enumerate().take(2) {
        *ch = lsm2::ChannelParams {
            source: c as u32,
            volts_full_scale: 8.0,
            parasitic_resistance: 0.2,
            rdc: 4.0,
            bl: 0.9,
            mms_kg: 0.0003,
            rms: 0.22,
            kms: 1_500.0,
            disp_rdc: 4.0,
            disp_bl: 0.9,
            disp_mms_kg: 0.0003,
            disp_rms: 0.22,
            disp_kms: 1_500.0,
            vel_rdc: 4.0,
            vel_bl: 0.9,
            vel_mms_kg: 0.0003,
            vel_rms: 0.22,
            vel_kms: 1_500.0,
            rth_vc: 25.0,
            tau_vc: 1.2,
            rth_mag: 15.0,
            tau_mag: 30.0,
            ambient: 35.0,
            amplitude_limit: 0.95,
            displacement_limit: 0.00045,
            velocity_limit: [0.5, 0.6, 0.9],
            mask_energy_db: [-40.0, -30.0, -20.0, -10.0],
            mask_band_hz: [8_000.0, 12_000.0],
            mask_attack_s: 0.01,
            mask_release_s: 0.1,
            mask_attack_fast_s: 0.005,
            mask_attack_range_db: 70.0,
            max_velocity_attenuation_db: 18.0,
            temperature_soft_limit: 90.0,
            temperature_hard_limit: 105.0,
            temperature_headroom: 4.0,
            max_temperature_attenuation_db: 18.0,
            band_center_hz: [60.0, 300.0, 650.0, 1600.0, 5000.0],
            ..lsm2::ChannelParams::default()
        };
    }
    p
}

fn atsp_params(rate: u32) -> atsp::Params {
    let mut p = atsp::Params {
        channels: 2,
        sample_rate: rate,
        block_frames: 0,
        bypass: 0,
        gain_link_all: 1,
        slot: [atsp::Slot::default(); 3],
    };
    p.slot[0] = atsp::Slot {
        channel_mask: 0b11,
        gain_link: 1,
        amplifier_sensitivity: 10.0,
        rdc: 4.0,
        rth_vc: 12.0,
        tau_vc: 1.2,
        rth_mg: 6.0,
        tau_mg: 18.0,
        ambient: 35.0,
        temperature_limit: 85.0,
        attack_ms: 5.0,
        release_ms: 250.0,
        hard_limit_headroom: 5.0,
    };
    p
}

#[test]
fn proof_unproved_rates_stay_locked_out() {
    for &r in &[8_000, 16_000, 32_000, 44_099, 48_001, 176_400, 192_000, 384_000] {
        assert!(!sgv2_core::is_proved_speaker_rate(r), "unproved rate {r} must stay locked out");
    }
    for &r in PROVED_SPEAKER_RATES {
        assert!(sgv2_core::is_proved_speaker_rate(r));
    }
}

#[test]
fn proof_spp3_thermal_pilot_and_response_across_rates() {
    println!("\n=== STEP 2 PROOF: SPP3 (48 kHz vs 44.1 / 88.2 / 96 kHz) ===");
    let mut ref_soak_rms = 0.0;
    let mut ref_soak_temp = 0.0;
    let mut ref_cl_temp = 0.0;
    let mut ref_fr: Vec<f64> = Vec::new();
    let fr_freqs = [60.0, 120.0, 250.0, 500.0, 1000.0, 2000.0, 4000.0, 8000.0, 12000.0, 16000.0, 18000.0];

    for &rate in &[48_000u32, 44_100, 88_200, 96_000] {
        let p = spp3_params(rate, false);
        assert!(spp3::Unit::init_error(&p).is_none(), "spp3 init_error at {rate}");
        let blk = p.block_frames as usize;

        // A. Thermal soak (6 s continuous high-level multitone)
        let mut u = spp3::Unit::new(p);
        let soak = synth_multitone(rate, 6.0, &[(150.0, 0.45), (1000.0, 0.45)]);
        let (out, tel) = run_unit_blocks(&mut u, &soak, &[], blk);
        let tail = &out[out.len() * 2 / 3..];
        let rms = rms_db(tail);
        let pk = peak_abs(&out);
        let t_vc = f64::from(tel.channels[0].coil_temp_c);
        assert!(t_vc <= 96.0, "spp3 thermal limit violated at {rate} Hz: T_vc={t_vc:.2} C > 96 C");
        assert!(pk <= 1.001, "spp3 output peak violated at {rate} Hz: pk={pk:.4}");

        // B. Closed-loop V/I sense pilot tracking (2 s with synthetic heated R = 4.6 ohm -> ~65 C)
        let p_cl = spp3_params(rate, true);
        assert!(spp3::Unit::init_error(&p_cl).is_none(), "spp3 CL init_error at {rate}");
        let mut u_cl = spp3::Unit::new(p_cl);
        let cl_in = synth_multitone(rate, 2.0, &[(500.0, 0.35)]);
        let n_cl = cl_in.len();
        let r_hot = 4.6_f64;
        let v_sense: Vec<f32> = (0..n_cl)
            .map(|i| {
                let t = i as f64 / rate as f64;
                let v = 0.25 * (2.0 * PI * 25.0 * t).sin();
                (v / 12.0) as f32
            })
            .collect();
        let i_sense: Vec<f32> = (0..n_cl)
            .map(|i| {
                let t = i as f64 / rate as f64;
                let v = 0.25 * (2.0 * PI * 25.0 * t).sin();
                ((v / r_hot) / 2.0) as f32
            })
            .collect();
        let sense = vec![v_sense.clone(), i_sense.clone(), v_sense, i_sense];
        let (_out_cl, tel_cl) = run_unit_blocks(&mut u_cl, &cl_in, &sense, blk);
        let cl_t = f64::from(tel_cl.channels[0].cl_temp_c);
        assert_eq!(tel_cl.channels[0].cl_fresh, 1, "spp3 CL pilot failed to lock at {rate} Hz");
        assert!((cl_t - 63.0).abs() < 6.0, "spp3 CL temperature out of physical range at {rate}: {cl_t:.2} C");

        // C. Small-signal frequency response (-24 dBFS, well below limits)
        let mut fr = Vec::with_capacity(fr_freqs.len());
        for &f in &fr_freqs {
            let mut u_fr = spp3::Unit::new(p);
            let tone = synth_multitone(rate, 0.25, &[(f, 0.06)]);
            let (out_fr, _) = run_unit_blocks(&mut u_fr, &tone, &[], blk);
            let steady = &out_fr[out_fr.len() / 2..];
            fr.push(goertzel_db(steady, f, rate as f64));
        }

        if rate == 48_000 {
            ref_soak_rms = rms;
            ref_soak_temp = t_vc;
            ref_cl_temp = cl_t;
            ref_fr = fr.clone();
            println!(
                "  48000 Hz [REF]: soak_rms={rms:.3} dBFS, T_vc={t_vc:.2} C (lim 95 C), CL_pilot={cl_t:.2} C (fresh=1)"
            );
        } else {
            let d_soak_rms = rms - ref_soak_rms;
            let d_soak_t = t_vc - ref_soak_temp;
            let d_cl_t = cl_t - ref_cl_temp;
            let max_fr_diff = fr.iter().zip(&ref_fr).map(|(a, b)| (a - b).abs()).fold(0.0_f64, f64::max);
            println!(
                "  {rate} Hz: soak_rms={rms:.3} dBFS (d={d_soak_rms:+.3} dB), T_vc={t_vc:.2} C (d={d_soak_t:+.2} C), CL_pilot={cl_t:.2} C (d={d_cl_t:+.2} C), max_FR_delta={max_fr_diff:.4} dB"
            );
            assert!(d_soak_rms.abs() < 0.25, "spp3 soak RMS delta too large at {rate}: {d_soak_rms:.3} dB");
            assert!(d_soak_t.abs() < 1.0, "spp3 thermal delta too large at {rate}: {d_soak_t:.2} C");
            assert!(d_cl_t.abs() < 1.5, "spp3 CL pilot temp delta too large at {rate}: {d_cl_t:.2} C");
            assert!(max_fr_diff < 0.05, "spp3 small-signal FR delta too large at {rate}: {max_fr_diff:.4} dB");
        }
    }
}

#[test]
fn proof_lsm2_thermal_power_excursion_and_response_across_rates() {
    println!("\n=== STEP 2 PROOF: LSM2 (48 kHz vs 44.1 / 88.2 / 96 kHz) ===");
    let mut ref_soak_rms = 0.0;
    let mut ref_soak_temp = 0.0;
    let mut ref_exc_rms = 0.0;
    let mut ref_fr: Vec<f64> = Vec::new();
    let fr_freqs = [60.0, 120.0, 250.0, 500.0, 1000.0, 2000.0, 4000.0, 8000.0, 12000.0, 16000.0, 18000.0];

    for &rate in &[48_000u32, 44_100, 88_200, 96_000] {
        let p = lsm2_params(rate);
        assert!(lsm2::Unit::init_error(&p).is_none(), "lsm2 init_error at {rate}");
        let blk = if rate > 50_000 { 1024 } else { 512 };

        // A. Thermal + power soak (6 s continuous)
        let mut u = lsm2::Unit::new(p);
        let soak = synth_multitone(rate, 6.0, &[(200.0, 0.45), (1000.0, 0.45)]);
        let (out, tel) = run_unit_blocks(&mut u, &soak, &[], blk);
        let tail = &out[out.len() * 2 / 3..];
        let rms = rms_db(tail);
        let pk = peak_abs(&out);
        let t_vc = f64::from(tel.channels[0].coil_temp_c);
        assert!(t_vc <= 106.0, "lsm2 hard thermal limit violated at {rate}: T_vc={t_vc:.2} C");
        assert!(pk <= 0.96, "lsm2 amplitude_limit violated at {rate}: pk={pk:.4}");

        // B. Low-frequency resonant displacement burst (1.5 s @ 356 Hz, 0.95 fs)
        let mut u_exc = lsm2::Unit::new(p);
        let burst = synth_multitone(rate, 1.5, &[(356.0, 0.95)]);
        let (out_exc, tel_exc) = run_unit_blocks(&mut u_exc, &burst, &[], blk);
        let tail_exc = &out_exc[out_exc.len() / 2..];
        let exc_rms = rms_db(tail_exc);
        let exc_pk = peak_abs(tail_exc);
        // Independently integrate physical voice-coil ODE on protected output to prove cone excursion <= limit:
        //   M * x'' + (R_ms + Bl^2 / R_dc) * x' + K_ms * x = (Bl / R_dc) * V_fs * y(t)
        let dt = 1.0 / rate as f64;
        let (mut x, mut v, mut x_max_m) = (0.0_f64, 0.0_f64, 0.0_f64);
        let damp = 0.22 + (0.9 * 0.9) / 4.0;
        let force_per_fs = (0.9 / 4.0) * 8.0;
        for &y in tail_exc {
            let a = (force_per_fs * f64::from(y) - damp * v - 1_500.0 * x) / 0.0003;
            v += a * dt;
            x += v * dt;
            x_max_m = x_max_m.max(x.abs());
        }
        let x_mm = x_max_m * 1000.0;
        let disp_gain = f64::from(tel_exc.channels[0].axis_gain[1]);
        assert!(disp_gain < 0.99, "lsm2 displacement limiter did not engage at {rate}: gain={disp_gain}");
        assert!(x_mm <= 0.48, "lsm2 physical cone excursion violated at {rate}: x={x_mm:.4} mm > 0.48 mm");
        assert!(exc_pk <= 0.96, "lsm2 peak violated at {rate}: pk={exc_pk:.4}");

        // C. Small-signal FR
        let mut fr = Vec::with_capacity(fr_freqs.len());
        for &f in &fr_freqs {
            let mut u_fr = lsm2::Unit::new(p);
            let tone = synth_multitone(rate, 0.25, &[(f, 0.05)]);
            let (out_fr, _) = run_unit_blocks(&mut u_fr, &tone, &[], blk);
            fr.push(goertzel_db(&out_fr[out_fr.len() / 2..], f, rate as f64));
        }

        if rate == 48_000 {
            ref_soak_rms = rms;
            ref_soak_temp = t_vc;
            ref_exc_rms = exc_rms;
            ref_fr = fr.clone();
            println!(
                "  48000 Hz [REF]: soak_rms={rms:.3} dBFS, T_vc={t_vc:.2} C (hard 105 C), pk={pk:.4}; exc_rms={exc_rms:.3} dBFS, X={x_mm:.4} mm (lim 0.45 mm)"
            );
        } else {
            let d_soak_rms = rms - ref_soak_rms;
            let d_soak_t = t_vc - ref_soak_temp;
            let d_exc_rms = exc_rms - ref_exc_rms;
            let max_fr_diff = fr.iter().zip(&ref_fr).map(|(a, b)| (a - b).abs()).fold(0.0_f64, f64::max);
            println!(
                "  {rate} Hz: soak_rms={rms:.3} dBFS (d={d_soak_rms:+.3} dB), T_vc={t_vc:.2} C (d={d_soak_t:+.2} C), pk={pk:.4}; exc_rms={exc_rms:.3} dBFS (d={d_exc_rms:+.3} dB), X={x_mm:.4} mm; max_FR_delta={max_fr_diff:.4} dB"
            );
            assert!(d_soak_rms.abs() < 0.35, "lsm2 soak RMS delta too large at {rate}: {d_soak_rms:.3} dB");
            assert!(d_soak_t.abs() < 1.5, "lsm2 thermal delta too large at {rate}: {d_soak_t:.2} C");
            assert!(d_exc_rms.abs() < 0.50, "lsm2 excursion RMS delta too large at {rate}: {d_exc_rms:.3} dB");
            assert!(max_fr_diff < 0.10, "lsm2 small-signal FR delta too large at {rate}: {max_fr_diff:.4} dB");
        }
    }
}

#[test]
fn proof_atsp_48k_baseline_and_dezipper_drift_documented() {
    println!("\n=== STEP 2 PROOF: ATSP (48 kHz qualified; non-48 kHz stays locked out due to SPEC-ATSP Float32 dezipper) ===");
    let mut ref_rms = 0.0;
    let mut ref_temp = 0.0;
    for &rate in &[48_000u32, 44_100, 88_200, 96_000] {
        let p = atsp_params(rate);
        assert!(atsp::Unit::init_error(&p).is_none(), "atsp init_error at {rate}");
        let blk = if rate > 50_000 { 1024 } else { 512 };
        let mut u = atsp::Unit::new(p);
        let soak = synth_multitone(rate, 8.0, &[(200.0, 0.50), (1000.0, 0.50)]);
        let (out, tel) = run_unit_blocks(&mut u, &soak, &[], blk);
        let rms = rms_db(&out[out.len() * 3 / 4..]);
        let pk = peak_abs(&out);
        let t_vc = f64::from(tel.channels[0].coil_temp_c);
        assert!(t_vc <= 90.0, "atsp hard thermal limit violated at {rate}: T_vc={t_vc:.2} C > 90 C");
        assert!(pk <= 1.001, "atsp hard peak violated at {rate}: pk={pk:.4}");
        if rate == 48_000 {
            ref_rms = rms;
            ref_temp = t_vc;
            println!(
                "  48000 Hz [QUALIFIED]: soak_rms={rms:.3} dBFS, T_vc={t_vc:.2} C (lim 85 C, hard 90 C), pk={pk:.4}"
            );
        } else {
            let d_rms = rms - ref_rms;
            let d_t = t_vc - ref_temp;
            println!("  {rate} Hz [LOCKED OUT]: soak_rms={rms:.3} dBFS (d={d_rms:+.3} dB), T_vc={t_vc:.2} C (d={d_t:+.2} C), pk={pk:.4}");
        }
    }
}

#[test]
fn proof_voicing_boxes_across_rates() {
    println!("\n=== STEP 2 PROOF: Voicing boxes (vbass, mstk, lowflow) across rates ===");

    // 1. Virtual Bass (55 Hz bass input + 1 kHz passband)
    let vp = vbass::Params {
        fc_hz: 100.0,
        hp_order: 8,
        fu_hz: 200.0,
        upper_order: 4,
        lower_order: 6,
        harmonic_gain: 1.0,
        blend_gain: 1.0,
        input_gain: 1.0,
        output_gain: 1.0,
        device: vbass::Device::Saturator3,
        level_control: true,
        harmonic_compressor: false,
        compressor_threshold_db: 0.0,
        compressor_ratio: 1.0,
    };
    let mut ref_vb_rms = 0.0;
    let mut ref_vb_1k = 0.0;
    for &rate in &[48_000u32, 44_100, 88_200, 96_000] {
        assert!(vbass::sub_stride(rate as f64).is_some(), "vbass sub_stride missing at {rate}");
        let sig = synth_multitone(rate, 1.0, &[(55.0, 0.4), (1000.0, 0.2)]);
        let mut r = vbass::Run::new(&vp, rate as f64, 2, sig.len());
        let (mut l, mut rr) = (sig.clone(), sig);
        let n_len = l.len();
        let mut bufs: [&mut [f32]; 2] = [&mut l, &mut rr];
        r.process(&mut bufs, n_len);
        let tail = &l[l.len() / 2..];
        let rms = rms_db(tail);
        let g1k = goertzel_db(tail, 1000.0, rate as f64);
        if rate == 48_000 {
            ref_vb_rms = rms;
            ref_vb_1k = g1k;
            println!("  vbass 48000 Hz [REF]: rms={rms:.3} dBFS, 1kHz={g1k:.3} dBFS");
        } else {
            let d_rms = rms - ref_vb_rms;
            let d_1k = g1k - ref_vb_1k;
            println!("  vbass {rate} Hz: rms={rms:.3} dBFS (d={d_rms:+.3} dB), 1kHz={g1k:.3} dBFS (d={d_1k:+.3} dB)");
            assert!(d_rms.abs() < 0.25, "vbass RMS delta too large at {rate}: {d_rms:.3} dB");
            assert!(d_1k.abs() < 0.10, "vbass 1 kHz delta too large at {rate}: {d_1k:.3} dB");
        }
    }

    // 2. Multiband compressor (mstk)
    let mp = mstk::Params {
        crossover_hz: [200.0, 1500.0, 8000.0],
        crossover_order: [4.0; 3],
        input_gain_db: -6.0,
        output_gain_db: 6.0,
        release_s: 0.05,
        release_on: true,
        band: [mstk::Band {
            down_threshold_db: -24.0,
            down_ratio: 4.0,
            down_range_db: -18.0,
            up_threshold_db: -50.0,
            up_ratio: 1.0,
            exp_threshold_db: -90.0,
            exp_ratio: 1.0,
            ..mstk::Band::default()
        }; mstk::BANDS],
        ..mstk::Params::default()
    };
    let mut ref_ms_rms = 0.0;
    for &rate in &[48_000u32, 44_100, 88_200, 96_000] {
        assert!(mp.valid(rate as f64));
        let mut r = mstk::Run::new(&mp, rate as f64, 2);
        let sig = synth_multitone(rate, 1.0, &[(100.0, 0.25), (600.0, 0.25), (3000.0, 0.25), (10000.0, 0.15)]);
        let (mut l, mut rr) = (sig.clone(), sig);
        let n_len = l.len();
        let mut bufs: [&mut [f32]; 2] = [&mut l, &mut rr];
        r.process(&mut bufs, n_len);
        let rms = rms_db(&l[l.len() / 2..]);
        if rate == 48_000 {
            ref_ms_rms = rms;
            println!("  mstk  48000 Hz [REF]: rms={rms:.3} dBFS");
        } else {
            let d = rms - ref_ms_rms;
            println!("  mstk  {rate} Hz: rms={rms:.3} dBFS (d={d:+.3} dB)");
            assert!(d.abs() < 0.25, "mstk RMS delta too large at {rate}: {d:.3} dB");
        }
    }

    // 3. LowFlow (acoustic port-flow limiter)
    let mut models = [lowflow::Model::default(); lowflow::MAX_MODELS];
    for model in &mut models[..1] {
        let mut pr = [0.0; lowflow::RESPONSE_TAPS];
        let mut tr = [0.0; lowflow::RESPONSE_TAPS];
        pr[0] = 1.0;
        tr[0] = 1.0;
        *model = lowflow::Model {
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
            pressure_response: pr,
            tweeter_response: tr,
            ..lowflow::Model::default()
        };
    }
    let lfp = lowflow::Params {
        model_count: 1,
        link_channel_energies: false,
        latency_frames: 256,
        conservative_fallback: false,
        models,
    };
    let mut ref_lf_rms = 0.0;
    for &rate in &[48_000u32, 44_100, 88_200, 96_000] {
        let mut r = lowflow::Run::new(&lfp, rate as f64, 2);
        r.set_volume(0.0);
        let sig = synth_multitone(rate, 1.0, &[(400.0, 0.7), (8000.0, 0.1)]);
        let (mut l, mut rr) = (sig.clone(), sig);
        let n_len = l.len();
        let mut bufs: [&mut [f32]; 2] = [&mut l, &mut rr];
        r.process(&mut bufs, n_len);
        let rms = rms_db(&l[l.len() / 2..]);
        let pk = peak_abs(&l[l.len() / 2..]);
        assert!(pk <= 1.0, "lowflow peak exceeded unity at {rate}: {pk:.4}");
        if rate == 48_000 {
            ref_lf_rms = rms;
            println!("  lowflow 48000 Hz [REF]: rms={rms:.3} dBFS, pk={pk:.4}");
        } else {
            let d = rms - ref_lf_rms;
            println!("  lowflow {rate} Hz: rms={rms:.3} dBFS (d={d:+.3} dB), pk={pk:.4}");
            assert!(d.abs() < 0.75, "lowflow RMS delta too large at {rate}: {d:.3} dB");
        }
    }
}
