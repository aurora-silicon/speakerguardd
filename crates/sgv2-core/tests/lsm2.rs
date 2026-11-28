//! lsm2 against the behaviour specification's equations, on synthetic
//! parameters only (no Mac's tuning appears here).

use sgv2_core::blob::Pod;
use sgv2_core::lsm2::{self, ChannelParams, Params, Unit, BANDS};
use sgv2_core::{dsp, HandOff, Io, ProtectionUnit, Telemetry};

const RATE: u32 = 48_000;
/// 2 * 96 + 64 frames (the synthetic filterbank stage and look-ahead) plus
/// the controller frame the unit buffers.
const LATENCY: usize = 2 * 96 + 64 + 256;

/// Every axis on, as the Neo ships; tests switch off what they isolate.
fn params() -> Params {
    let mut p = Params {
        channels: 2,
        sample_rate: RATE,
        enable_mitigation: 1,
        control_sample_peak: 1,
        control_displacement: 1,
        control_velocity: 1,
        control_power: 1,
        control_temperature: 1,
        link_slow_gains: 1,
        model_only: 1,
        attack_time_ms: 2.0,
        fast_release_time_ms: 150.0,
        slow_release_time_ms: 10_000.0,
        low_band_release_time_ms: 150.0,
        filterbank_latency_ms: 2.0,
        speaker_response_lookahead_ms: 4.0 / 3.0,
        power_time_scale_s: [0.002, 0.2, 2.0, 30.0],
        power_hard_limit_w: [50.0, 20.0, 2.0, 1.5],
        power_soft_limit_pct: [100.0; 4],
        max_power_attenuation_db: 4.0,
        low_rail_idle_power_w: 0.01,
        low_rail_power_ratio: 1.1,
        ..Params::default()
    };
    for (c, ch) in p.ch[..2].iter_mut().enumerate() {
        *ch = ChannelParams {
            source: c as u32,
            volts_full_scale: 6.0,
            parasitic_resistance: 0.2,
            rdc: 4.0,
            bl: 0.8,
            mms_kg: 0.0002,
            rms: 0.2,
            kms: 1500.0,
            disp_rdc: 4.0,
            disp_bl: 0.8,
            disp_mms_kg: 0.00022,
            disp_rms: 0.25,
            disp_kms: 1600.0,
            vel_rdc: 4.0,
            vel_bl: 0.8,
            vel_mms_kg: 0.0002,
            vel_rms: 0.2,
            vel_kms: 1500.0,
            rth_vc: 30.0,
            tau_vc: 2.0,
            rth_mag: 20.0,
            tau_mag: 60.0,
            ambient: 40.0,
            amplitude_limit: 1.0,
            displacement_limit: 0.0005,
            velocity_limit: [0.5, 0.6, 0.9],
            mask_energy_db: [0.0, 10.0, 20.0, 30.0],
            mask_band_hz: [8000.0, 12000.0],
            mask_attack_s: 0.01,
            mask_release_s: 0.1,
            mask_attack_fast_s: 0.005,
            mask_attack_range_db: 70.0,
            max_velocity_attenuation_db: 18.0,
            velocity_ignore_low_band: 1,
            velocity_ignore_high_band: 1,
            temperature_soft_limit: 110.0,
            temperature_hard_limit: 125.0,
            temperature_headroom: 4.0,
            max_temperature_attenuation_db: 10.0,
            band_center_hz: [60.0, 300.0, 650.0, 1600.0, 5000.0],
            ..ChannelParams::default()
        };
    }
    p
}

fn only(axes: [bool; 5]) -> Params {
    let mut p = params();
    let [a, b, c, d, e] = axes.map(u32::from);
    (p.control_sample_peak, p.control_displacement, p.control_velocity, p.control_power, p.control_temperature) =
        (a, b, c, d, e);
    p
}

fn run(u: &mut Unit, x: &[Vec<f32>], slice: usize) -> Vec<Vec<f32>> {
    let n = x[0].len();
    let mut out = vec![vec![0.0f32; n]; x.len()];
    let mut f = 0;
    while f < n {
        let m = slice.min(n - f);
        let ins: Vec<&[f32]> = x.iter().map(|b| &b[f..f + m]).collect();
        let mut outs: Vec<&mut [f32]> = out.iter_mut().map(|b| &mut b[f..f + m]).collect();
        u.process(Io { frames: m, input: &ins, sense: &[], output: &mut outs });
        f += m;
    }
    out
}

fn tel(u: &Unit) -> Telemetry {
    let mut t = Telemetry::new();
    u.telemetry(&mut t);
    t
}

fn sine(freq: f64, amp: f32, secs: f64) -> Vec<f32> {
    let n = (secs * RATE as f64) as usize;
    (0..n).map(|k| amp * (2.0 * std::f64::consts::PI * freq * k as f64 / RATE as f64).sin() as f32).collect()
}

#[test]
fn latency_is_two_filterbank_stages_plus_lookahead_for_any_call_size() {
    for slice in [1usize, 7, 31, 32, 33, 96, 127, 160, 256, 512, 4096] {
        let mut u = Unit::new(params());
        assert_eq!(u.latency_frames() as usize, LATENCY);
        let mut x = vec![0.0f32; 2000];
        x[0] = 0.5;
        let out = run(&mut u, &[x.clone(), x], slice);
        let first = out[0].iter().position(|&v| v != 0.0).unwrap();
        assert_eq!(first, LATENCY, "slice {slice}");
        assert_eq!(out[0][LATENCY], 0.5);
    }
}

#[test]
fn quiet_audio_is_the_input_delayed_bit_for_bit() {
    // spec 6.1: every gain at unity bypasses the bank
    let mut u = Unit::new(params());
    let x = sine(1000.0, 0.01, 2.0);
    let y = sine(70.0, 0.02, 2.0);
    let out = run(&mut u, &[x.clone(), y.clone()], 512);
    for k in LATENCY..x.len() {
        assert_eq!(out[0][k], x[k - LATENCY]);
        assert_eq!(out[1][k], y[k - LATENCY]);
    }
}

#[test]
fn resonator_compensation_runs_ahead_of_the_limiter() {
    // a compensated channel's quiet output is its compensated input, delayed;
    // the other channel is untouched (synthetic model and request)
    let mut p = params();
    p.ch[0].compensation = [1.0, 250.0, 1.0, 2.0, 6.0, 4.0, 0.8, 0.0002, 0.2, 1500.0];
    let [rdc, bl, mass_kg, damping, stiffness] = [4.0f32, 0.8, 0.0002, 0.2, 1500.0].map(f64::from);
    let mut filter = sgv2_core::resonator::Filter::new(sgv2_core::resonator::Params {
        rdc,
        bl,
        mass_kg,
        damping,
        stiffness,
        desired_hz: 250.0,
        desired_q: 1.0,
        max_boost_db: 2.0,
        max_cut_db: 6.0,
        rate: f64::from(RATE),
    })
    .unwrap();
    let x = sine(1000.0, 0.01, 2.0);
    let y = sine(70.0, 0.02, 2.0);
    let mut compensated = x.clone();
    filter.process(&mut compensated).unwrap();
    let mut u = Unit::new(p);
    assert!(!u.is_failsafe());
    let out = run(&mut u, &[x.clone(), y.clone()], 512);
    assert!(compensated.iter().zip(&x).any(|(a, b)| a != b));
    for k in LATENCY..x.len() {
        assert_eq!(out[0][k], compensated[k - LATENCY]);
        assert_eq!(out[1][k], y[k - LATENCY]);
    }
    // reset clears the filter's history with the rest of the unit
    u.reset();
    assert!(run(&mut u, &[x.clone(), y.clone()], 160) == out);
    // a request the filter refuses (a resonance above Nyquist) is the failsafe
    p.ch[0].compensation[1] = 30_000.0;
    assert!(Unit::new(p).is_failsafe());
}

#[test]
fn filterbank_is_complementary_and_symmetric() {
    let c = params().ch[0].band_center_hz;
    for bw in 0..3 {
        let h = lsm2::filterbank(RATE as f64, &c, bw, 160);
        assert!(h.iter().all(|b| b.len() == 319));
        for j in 0..319 {
            let sum: f64 = (0..BANDS).map(|k| h[k][j] as f64).sum();
            let want = if j == 159 { 1.0 } else { 0.0 };
            assert!((sum - want).abs() < 1e-6, "bw {bw} tap {j}: {sum}");
            for b in &h {
                assert!((b[j] - b[318 - j]).abs() < 1e-7, "symmetric");
            }
        }
        // band 0 passes DC, band 4 blocks it
        let dc: Vec<f64> = h.iter().map(|b| b.iter().map(|&v| v as f64).sum()).collect();
        assert!(dc[0] > 0.99 && dc[4].abs() < 1e-6, "{dc:?}");
    }
}

#[test]
fn displacement_candidate_matches_the_transfer_function() {
    let p = only([false, true, false, false, true]);
    let mut u = Unit::new(p);
    let f = 80.0;
    run(&mut u, &[sine(f, 1.0, 1.0), sine(f, 1.0, 1.0)], 256);
    // |X/U| at f from the continuous model, R = Rdc (module TODO(SPEC))
    let c = &p.ch[0];
    let w = 2.0 * std::f64::consts::PI * f;
    let r = c.disp_rdc as f64;
    let (bl, m, rm, k) = (c.disp_bl as f64, c.disp_mms_kg as f64, c.disp_rms as f64, c.disp_kms as f64);
    let re = r * (k - m * w * w);
    let im = (r * rm + bl * bl) * w;
    let xpk = bl / (re * re + im * im).sqrt() * c.volts_full_scale as f64;
    let want = (c.displacement_limit as f64 / xpk).min(1.0);
    let t = tel(&u);
    let got = t.channels[0].axis_gain[1] as f64;
    assert!((got - want).abs() < 2e-3 * want, "{got} {want}");
    // residuals 5 (t-4731): displacement is a signed allocation over the
    // band displacements, so the bands carrying the tone take the cut, at
    // least as deep as the broadband candidate, and no band is raised
    let bg = t.channels[0].band_gain;
    let low = bg.iter().copied().fold(1.0f32, f32::min) as f64;
    assert!(low <= want + 2e-3 && bg.iter().all(|&g| g <= 1.0), "{bg:?} {want}");
}

#[test]
fn velocity_allocates_on_the_signed_band_sum() {
    // residuals 5: the bands carrying a 1 kHz tone are cut so the signed
    // band sum holds the limit; a band with no content keeps unity
    let p = only([false, false, true, false, true]);
    let mut u = Unit::new(p);
    run(&mut u, &[sine(1000.0, 1.0, 0.5), sine(1000.0, 1.0, 0.5)], 512);
    let t = tel(&u).channels[0];
    assert!(t.axis_gain[2] < 0.9, "{:?}", t.axis_gain);
    let low = t.band_gain.iter().copied().fold(1.0f32, f32::min);
    assert!(low <= t.axis_gain[2] + 1e-3, "{:?} {:?}", t.band_gain, t.axis_gain);
    assert_eq!((t.band_gain[0], t.band_gain[4]), (1.0, 1.0), "{:?}", t.band_gain);
}

#[test]
fn power_is_one_gain_on_the_total_budget_without_a_cap() {
    // rig law 7: g = sqrt((B - N idle) / sum(Phat - idle)), B the total
    // budget, Phat the unattenuated average; MaxPowerAttenuation (4 dB
    // here) does not bound it
    let mut p = only([false, false, false, true, false]);
    p.control_temperature = 1;
    p.power_hard_limit_w[2] = 0.3;
    p.ch[0].temperature_soft_limit = 1000.0;
    p.ch[1].temperature_soft_limit = 1000.0;
    p.ch[0].temperature_hard_limit = 1001.0;
    p.ch[1].temperature_hard_limit = 1001.0;
    let loud = sine(1000.0, 1.0, 6.0);
    let quiet = vec![0.0f32; loud.len()];
    // the unattenuated 1 s average, from a unit with the power axis off
    let mut q = p;
    q.control_power = 0;
    let mut r = Unit::new(q);
    run(&mut r, &[loud.clone(), quiet.clone()], 512);
    let mut rec = HandOff::EMPTY;
    assert!(r.save_state(&mut rec));
    let idle = p.low_rail_idle_power_w as f64;
    let demand = (rec.node[0][4] - idle) + (rec.node[1][4] - idle);
    let want = ((0.3 - 2.0 * idle) / demand).sqrt();
    let mut u = Unit::new(p);
    run(&mut u, &[loud, quiet], 512);
    let t = tel(&u);
    let got = t.channels[0].axis_gain[3] as f64;
    assert!(want < 10f64.powf(-4.0 / 20.0), "the case must go past the old cap: {want}");
    assert!((got - want).abs() < 2e-3 * want, "{got} {want}");
    assert!((t.global.power_gain as f64 - got).abs() < 1e-6);
    // the quiet channel takes the same gain
    assert!((t.channels[1].gain - t.channels[0].gain).abs() < 1e-6);
}

#[test]
fn power_averages_are_exponential_from_idle() {
    // spec 6.1: silence, idle 0.018 W; one controller frame is eight 32-frame
    // substeps of each matched one-pole, starting from 0 W. The first silent
    // substep's values are the spec's anchors.
    let mut p = only([false, false, false, true, false]);
    p.low_rail_idle_power_w = 0.018;
    p.power_time_scale_s = [0.001, 0.1, 1.0, 60.0];
    let mut u = Unit::new(p);
    run(&mut u, &[vec![0.0; 256], vec![0.0; 256]], 256);
    let first = [0.0087584909, 0.00011960088, 0.0000119960005, 0.00000019999888];
    let mut rec = HandOff::EMPTY;
    assert!(u.save_state(&mut rec));
    for (j, (&tau, w1)) in p.power_time_scale_s.iter().zip(first).enumerate() {
        let b = (-32.0 / (48_000.0 * tau as f64)).exp();
        assert!(((1.0 - b) * 0.018 - w1).abs() <= 1e-6 * w1, "{j}");
        let want = 0.018 * (1.0 - b.powi(8));
        assert!((rec.node[0][2 + j] - want).abs() <= 1e-6 * want, "{j}: {} {want}", rec.node[0][2 + j]);
    }
}

#[test]
fn temperature_candidate_engages_only_above_the_soft_limit_and_releases_in_silence() {
    // spec 15.5: the axis's own predictor; strictly above the soft limit the
    // candidate regulates toward the hard limit, in silence it releases
    let p = only([false, false, false, false, true]);
    let mut u = Unit::new(p);
    let x = sine(150.0, 0.5, 2.0);
    run(&mut u, &[x.clone(), x], 512);
    let t = tel(&u).channels[0];
    assert!(t.coil_temp_c < 110.0, "{}", t.coil_temp_c);
    assert_eq!(t.axis_gain[4], 1.0);
    let x = sine(150.0, 1.0, 40.0);
    run(&mut u, &[x.clone(), x], 512);
    let hot = tel(&u).channels[0];
    assert!(hot.axis_gain[4] < 1.0 && hot.gain < 1.0, "{hot:?}");
    let z = vec![0.0f32; 48_000 * 20];
    run(&mut u, &[z.clone(), z], 512);
    let cool = tel(&u).channels[0];
    assert!(cool.axis_gain[4] > hot.axis_gain[4], "{} {}", cool.axis_gain[4], hot.axis_gain[4]);
}

#[test]
fn mask_curve_is_piecewise() {
    // synthetic knots and plateaus
    let k = [10.0, 20.0, 30.0, 40.0];
    let v = [0.5, 0.6, 0.9];
    assert_eq!(lsm2::mask_curve(0.0, &k, &v), v[0]);
    assert!((lsm2::mask_curve((k[0] + k[1]) / 2.0, &k, &v) - (v[0] + v[1]) / 2.0).abs() < 1e-12);
    assert_eq!(lsm2::mask_curve(25.0, &k, &v), v[1]);
    assert_eq!(lsm2::mask_curve(100.0, &k, &v), v[2]);
}

#[test]
fn temperature_holds_the_coil_below_the_hard_ceiling() {
    // the slow gain's ceiling: the monitor never passes hard + headroom
    let p = only([false, false, false, false, true]);
    let mut u = Unit::new(p);
    let x = sine(150.0, 1.0, 60.0);
    let mut peak = 0.0f32;
    for chunk in x.chunks(48_000) {
        let c = chunk.to_vec();
        run(&mut u, &[c.clone(), c], 512);
        peak = peak.max(tel(&u).channels[0].coil_temp_c);
    }
    assert!(peak <= 125.0 + 4.0 + 0.05, "{peak}");
    assert!(tel(&u).channels[0].gain < 1.0);
}

#[test]
fn temperature_cuts_no_deeper_than_max_temperature_attenuation() {
    // 25G83 rig: a temperature-only drive whose candidate asks for more than
    // MaxTemperatureAttenuation holds the audio at the cap, and the output
    // ceiling does not cut past it either, so the model may pass the hard
    // limit. A larger cap leaves the same drive regulated by the ceiling.
    let x = sine(150.0, 1.0, 60.0);
    let ceiling = 125.0 + 4.0;
    let mut runs = Vec::new();
    for cap_db in [1.0f32, 40.0] {
        let mut p = only([false, false, false, false, true]);
        for ch in &mut p.ch[..2] {
            ch.max_temperature_attenuation_db = cap_db;
        }
        let mut u = Unit::new(p);
        let (mut low, mut peak) = (1.0f32, 0.0f32);
        for chunk in x.chunks(48_000) {
            let c = chunk.to_vec();
            run(&mut u, &[c.clone(), c], 512);
            let t = tel(&u).channels[0];
            low = low.min(t.gain);
            peak = peak.max(t.coil_temp_c);
        }
        runs.push((cap_db, low, peak));
    }
    // a downward call of the slow follower aims at 0.99 x its request (the
    // 0.99 law), so the gain dips to 0.99 x the cap at most
    let (cap_db, cap_low, cap_peak) = runs[0];
    let floor = 0.99 * 10f32.powf(-cap_db / 20.0);
    assert!(cap_low >= floor * (1.0 - 1e-5), "gain {cap_low} below the {cap_db} dB cap");
    assert!(cap_peak > ceiling + 1.0, "the cap must outrank the ceiling: coil {cap_peak} C");
    let (_, free_low, free_peak) = runs[1];
    assert!(free_low < cap_low, "{free_low} {cap_low}");
    assert!(free_peak <= ceiling + 0.05, "{free_peak}");
}

#[test]
fn refused_configurations_are_the_failsafe() {
    let mut p = params();
    p.model_only = 0;
    assert!(Unit::new(p).is_failsafe());
    let mut p = params();
    p.power_soft_limit_pct[2] = 90.0;
    assert!(Unit::new(p).is_failsafe());
    let mut p = params();
    p.ch[1].band_center_hz[2] = 100.0;
    assert!(Unit::new(p).is_failsafe());
    let mut p = params();
    p.ch[0].pressure_taps = 7;
    assert!(Unit::new(p).is_failsafe());
    let mut p = params();
    p.ch[0].velocity_limit = [f32::NAN; 3];
    assert!(Unit::new(p).is_failsafe());
    assert!(Unit::new(Params::default()).is_failsafe());
}

#[test]
fn power_only_models_are_refused_only_with_the_power_axis() {
    // with ControlPower the unmodeled rails, battery input and soft knee refuse
    let mut p = params();
    p.other_power_features = 0b001;
    assert!(Unit::new(p).is_failsafe());
    let mut p = params();
    p.power_soft_limit_pct[1] = 90.0;
    assert!(Unit::new(p).is_failsafe());
    // without it they change no gain: the audio is that of a unit without them
    let mut base = params();
    base.control_power = 0;
    let mut with = base;
    with.other_power_features = 0b101;
    with.power_soft_limit_pct[1] = 90.0;
    let (mut a, mut b) = (Unit::new(base), Unit::new(with));
    assert!(!a.is_failsafe() && !b.is_failsafe());
    let x = sine(200.0, 1.2, 3.0);
    let y = sine(3000.0, 0.7, 3.0);
    assert!(run(&mut a, &[x.clone(), y.clone()], 256) == run(&mut b, &[x, y], 256));
    // the amplifier power it cannot model is not reported
    assert!(tel(&a).global.modeled_amp_power_w.is_finite());
    assert!(tel(&b).global.modeled_amp_power_w.is_nan() && tel(&b).global.amp_input_power_w.is_nan());
}

#[test]
fn slicing_does_not_change_the_audio() {
    let x = sine(200.0, 1.2, 3.0);
    let y = sine(3000.0, 0.7, 3.0);
    let r = run(&mut Unit::new(params()), &[x.clone(), y.clone()], 256);
    for slice in [1usize, 7, 160, 1000, 4096] {
        assert!(run(&mut Unit::new(params()), &[x.clone(), y.clone()], slice) == r, "slice {slice}");
    }
}

#[test]
fn runtime_budgets_replace_the_preset_limits() {
    let mut p = only([false, false, false, true, false]);
    p.runtime_budget_present = 1;
    p.runtime_budget_w = [50.0, 0.4, 50.0, 50.0];
    let mut u = Unit::new(p);
    let loud = sine(1000.0, 1.0, 3.0);
    run(&mut u, &[loud.clone(), loud], 512);
    let t = tel(&u);
    assert_eq!(t.global.power_hard_limit_w, [50.0, 0.4, 50.0, 50.0]);
    // the 0.4 W runtime 200 ms budget binds (the preset's would not)
    assert!(t.channels[0].axis_gain[3] < 0.5, "{}", t.channels[0].axis_gain[3]);
}

#[test]
fn masking_raises_the_velocity_limit() {
    let p = with_identity_pressure(only([false, false, true, false, true]));
    let quiet: Vec<f32> = sine(1000.0, 0.5, 0.5);
    let masked: Vec<f32> = quiet.iter().zip(sine(10_000.0, 0.3, 0.5)).map(|(a, b)| a + b).collect();
    let mut u = Unit::new(p);
    run(&mut u, &[quiet.clone(), quiet], 512);
    let unmasked = tel(&u).channels[0].velocity_limit_m_s;
    let mut v = Unit::new(p);
    run(&mut v, &[masked.clone(), masked], 512);
    let t = tel(&v).channels[0];
    assert_eq!(unmasked, 0.5);
    assert!(t.velocity_limit_m_s > 0.6 && t.mask_db.is_finite(), "{t:?}");
}

#[test]
fn neon_dot_matches_the_scalar_reference() {
    // the documented bound: 2e-6 of the sum of |products|
    let mut s = 1u32;
    let mut r = || {
        s = s.wrapping_mul(1664525).wrapping_add(1013904223);
        (s >> 8) as f32 / (1u32 << 24) as f32 * 2.0 - 1.0
    };
    for n in [1usize, 15, 16, 17, 239, 319, 1024] {
        let a: Vec<f32> = (0..n).map(|_| r()).collect();
        let b: Vec<f32> = (0..n).map(|_| r()).collect();
        let abs: f64 = a.iter().zip(&b).map(|(x, y)| (x * y).abs() as f64).sum();
        let d = (dsp::dot_f32(&a, &b) - dsp::dot_f32_scalar(&a, &b)).abs() as f64;
        assert!(d <= 2e-6 * abs.max(1e-30), "{n}: {d} of {abs}");
    }
}

#[test]
fn a_bad_hand_off_record_leaves_the_reset_state() {
    let mut u = Unit::new(params());
    let x = sine(150.0, 1.0, 2.0);
    run(&mut u, &[x.clone(), x], 512);
    let mut rec = HandOff::EMPTY;
    assert!(u.save_state(&mut rec));
    rec.node[0][0] = f64::NAN;
    let mut v = Unit::new(params());
    assert!(!v.restore_state(&rec, 0.0));
    let q = sine(1000.0, 0.01, 0.1);
    let o = run(&mut v, &[q.clone(), q.clone()], 512);
    assert_eq!(o[0][LATENCY..], q[..q.len() - LATENCY]);
}

#[test]
fn band_gains_never_raise_any_frequency() {
    // zero-phase, nonnegative, complementary bands: |sum g_k H_k(f)| <= 1
    // on the design grid; the 319-tap truncation ripples between grid
    // points, bounded here at +0.26 dB (measured +0.20 with the rig-law bank)
    let c = params().ch[0].band_center_hz;
    let h = lsm2::filterbank(RATE as f64, &c, 0, 160);
    let gains = [[1.0, 0.3, 0.3, 0.3, 1.0], [0.1, 1.0, 1.0, 1.0, 1.0], [1.0, 1.0, 0.5, 1.0, 0.2]];
    for g in gains {
        for f in (10..24_000).step_by(37) {
            let w = 2.0 * std::f64::consts::PI * f as f64 / RATE as f64;
            let (mut re, mut im) = (0.0, 0.0);
            for k in 0..BANDS {
                for (j, &t) in h[k].iter().enumerate() {
                    let ph = w * (j as f64 - 159.0);
                    re += g[k] * t as f64 * ph.cos();
                    im -= g[k] * t as f64 * ph.sin();
                }
            }
            assert!((re * re + im * im).sqrt() <= 1.03, "{g:?} {f} Hz: {}", (re * re + im * im).sqrt());
        }
    }
}

#[test]
fn controller_cadence_is_a_time() {
    // 25G83 rig: 256 frames at 48 kHz, 512 at 96 kHz (5.333 ms)
    assert_eq!(lsm2::controller_frames(48_000), 256);
    assert_eq!(lsm2::controller_frames(96_000), 512);
    assert_eq!(lsm2::controller_frames(44_100), 256);
    assert_eq!(lsm2::controller_frames(88_200), 512);
}

#[test]
fn peak_reserves_the_pilot_amplitude() {
    // rig law 6: (AmplitudeLimit - pilot) / peak; -36 dB on a 1.0012 sine
    let mut p = only([true, false, false, false, true]);
    for ch in &mut p.ch[..2] {
        ch.pilot_reserve = 10f32.powf(-36.0 / 20.0);
    }
    let mut u = Unit::new(p);
    let x: Vec<f32> = sine(1000.0, 1.0012, 0.2);
    run(&mut u, &[x.clone(), x], 512);
    let g = tel(&u).channels[0].axis_gain[0];
    let pk = sine(1000.0, 1.0012, 0.2).iter().fold(0f32, |m, v| m.max(v.abs()));
    let want = (1.0 - 10f32.powf(-36.0 / 20.0)) / pk;
    assert!((g - want).abs() < 1e-6, "{g} {want}");
}

#[test]
fn filterbank_matches_the_rig_construction_anchors() {
    // rig law 10 on the spec's AID44 left centres: centre tap 0.00625 and
    // -3/-6/-12 dB at about 108/150/204 Hz for band 0 (150 Hz grid)
    let c = [62.23778f32, 292.82724, 649.9541, 1634.0066, 4953.1763];
    let h = lsm2::filterbank(RATE as f64, &c, 0, 160);
    assert!((h[0][159] - 0.00625).abs() < 1e-6, "{}", h[0][159]);
    let mag = |f: f64| {
        let w = 2.0 * std::f64::consts::PI * f / RATE as f64;
        let (re, im) = h[0].iter().enumerate().fold((0.0, 0.0), |(r, i), (j, &t)| {
            let ph = w * (j as f64 - 159.0);
            (r + t as f64 * ph.cos(), i - t as f64 * ph.sin())
        });
        20.0 * (re * re + im * im).sqrt().log10()
    };
    for (f, db) in [(107.98, -3.0), (149.88, -6.0), (203.54, -12.0)] {
        assert!((mag(f) - db).abs() < 0.05, "{f} Hz: {} dB", mag(f));
    }
}

/// A synthetic masker lattice (not the macOS one): 64 single bins, then
/// widening buckets to bin 321.
fn synthetic_lattice() -> [u32; 100] {
    let mut l = [0u32; 100];
    for (i, b) in l.iter_mut().enumerate() {
        *b = if i < 64 { i as u32 + 1 } else { 64 + ((i as u32 - 63) * 257).div_ceil(36) };
    }
    l[99] = 321;
    l
}

fn with_identity_pressure(mut p: Params) -> Params {
    for ch in &mut p.ch[..2] {
        ch.pressure_taps = lsm2::PRESSURE_TAPS as u32;
        ch.pressure_fir = [0.0; lsm2::PRESSURE_TAPS];
        ch.pressure_fir[0] = 1.0;
    }
    p.mask_lattice_len = 100;
    p.mask_lattice = synthetic_lattice();
    p
}

#[test]
fn without_an_extracted_lattice_there_is_no_masking_credit() {
    // the fallback is at least as protective as any lattice: the limit stays
    // at its lowest anchor however loud the mask band is
    let mut p = with_identity_pressure(only([false, false, true, false, true]));
    p.mask_lattice_len = 0;
    let mut u = Unit::new(p);
    let x: Vec<f32> = sine(1000.0, 0.5, 0.5).iter().zip(sine(10_000.0, 0.3, 0.5)).map(|(a, b)| a + b).collect();
    run(&mut u, &[x.clone(), x], 512);
    let t = tel(&u).channels;
    assert_eq!(t[0].velocity_limit_m_s, 0.5);
}

#[test]
fn a_tone_below_the_mask_band_does_not_raise_the_velocity_limit() {
    // residuals 3: only the mask band's spectral median masks; a loud 1 kHz
    // tone leaves the limit at its unmasked anchor, a 10 kHz masker lifts it
    let p = with_identity_pressure(only([false, false, true, false, true]));
    let mut u = Unit::new(p);
    run(&mut u, &[sine(1000.0, 1.0, 0.5), sine(1000.0, 1.0, 0.5)], 512);
    let t = tel(&u).channels;
    assert_eq!(t[0].velocity_limit_m_s, 0.5, "{}", t[0].mask_db);
    let mut u = Unit::new(p);
    let x: Vec<f32> = sine(1000.0, 0.5, 0.5).iter().zip(sine(10_000.0, 0.3, 0.5)).map(|(a, b)| a + b).collect();
    run(&mut u, &[x.clone(), x], 512);
    let t = tel(&u).channels;
    assert!(t[0].velocity_limit_m_s > 0.6, "{} {}", t[0].velocity_limit_m_s, t[0].mask_db);
}

#[test]
fn the_velocity_limit_is_one_for_the_pair() {
    // residuals 3: both channels' curves take the largest level of the pair
    let p = with_identity_pressure(only([false, false, true, false, true]));
    let mut u = Unit::new(p);
    let loud: Vec<f32> = sine(1000.0, 0.5, 0.5).iter().zip(sine(10_000.0, 0.3, 0.5)).map(|(a, b)| a + b).collect();
    run(&mut u, &[loud, sine(1000.0, 0.5, 0.5)], 512);
    let t = tel(&u).channels;
    assert_eq!(t[0].velocity_limit_m_s, t[1].velocity_limit_m_s);
    assert!(t[0].velocity_limit_m_s > 0.6, "{}", t[0].velocity_limit_m_s);
}

#[test]
fn the_power_candidate_is_input_referred() {
    // rig law 4: the velocity axis cutting the audio does not lower the power
    // the power axis sees
    let mut a = only([false, false, false, true, true]);
    a.power_hard_limit_w = [50.0, 0.5, 50.0, 50.0];
    let mut b = a;
    b.control_velocity = 1;
    let x = sine(1000.0, 1.0, 0.5);
    let mut ua = Unit::new(a);
    let mut ub = Unit::new(b);
    run(&mut ua, &[x.clone(), x.clone()], 512);
    run(&mut ub, &[x.clone(), x], 512);
    let (ta, tb) = (tel(&ua).channels[0], tel(&ub).channels[0]);
    assert!(tb.axis_gain[2] < 0.9 && ta.axis_gain[3] < 1.0, "{:?} {:?}", ta.axis_gain, tb.axis_gain);
    assert_eq!(ta.axis_gain[3], tb.axis_gain[3]);
}

#[test]
fn generic_flags_switch_a_model_to_the_family_row_at_run_time() {
    // spec 15.1: the flag selects the embedded family row; the block's own
    // field is kept for when the flag is cleared again
    let mut p = params();
    for ch in &mut p.ch[..2] {
        ch.family = [3.0, 0.5, 0.0001, 0.1, 1000.0];
        ch.explicit = [
            [ch.rdc, ch.bl, ch.mms_kg, ch.rms, ch.kms],
            [ch.disp_rdc, ch.disp_bl, ch.disp_mms_kg, ch.disp_rms, ch.disp_kms],
            [ch.vel_rdc, ch.vel_bl, ch.vel_mms_kg, ch.vel_rms, ch.vel_kms],
        ];
    }
    let vel = |m: u32, ty: u32, k: u32| 3072 + 1024 * (3 * m + ty) + k;
    assert!(p.set(vel(3, 0, 0), 1.0));
    assert_eq!(p.ch[0].vel_rdc, 3.0);
    assert_eq!(p.ch[1].vel_bl, 0.8, "the resonator flag is separate");
    assert!(p.set(vel(3, 0, 1), 6.0), "an own-field write while generic");
    assert_eq!(p.ch[0].vel_rdc, 3.0);
    assert!(p.set(vel(3, 0, 0), 0.0));
    assert_eq!(p.ch[0].vel_rdc, 6.0);
    // the impedance block is accepted and inert
    assert!(p.set(vel(0, 0, 1), 9.0));
    assert_eq!(p.ch[0].family[0], 3.0);
}

#[test]
fn ordinary_blob_decoding_keeps_stream_geometry_and_runtime_budgets() {
    let mut p = params();
    // Valid initial geometry in both the 44.1/48 and 88.2/96 kHz families.
    p.filterbank_latency_ms = 10.0 / 3.0;
    p.speaker_response_lookahead_ms = 2.0 / 3.0;
    let blob = sgv2_core::blob::build(sgv2_core::UnitKind::Lsm2, p.channels, 0, p.sample_rate, p.as_bytes());
    for rate in [0, 44_100, 88_200] {
        let mut expected = p;
        if rate != 0 {
            expected.sample_rate = rate;
        }
        let mut decoded = Unit::from_blob_at_rate(&blob, rate).unwrap();
        assert!(decoded.companion().is_none());
        assert!(decoded.estimator().is_none());
        assert!(decoded.model_generation().is_none());
        let budgets = [50.0, 0.4, 50.0, 50.0];
        decoded.set_runtime_budgets(budgets);
        expected.runtime_budget_present = 1;
        expected.runtime_budget_w = budgets;
        let mut direct = Unit::new(expected);
        assert!(!decoded.is_failsafe(), "rate {rate}: {:?}", Unit::init_error(&expected));
        assert!(!direct.is_failsafe());
        assert_eq!(decoded.latency_frames(), direct.latency_frames());
        let input = vec![sine(1000.0, 0.8, 0.1), sine(200.0, 1.0, 0.1)];
        let want = run(&mut direct, &input, 256);
        let got = run(&mut decoded, &input, 31);
        assert!(want.iter().flatten().any(|&sample| sample != 0.0));
        for (a, b) in got.iter().flatten().zip(want.iter().flatten()) {
            assert_eq!(a.to_bits(), b.to_bits());
        }
    }
}

struct TestMotionModel {
    b: [f64; 3],
    a: [f64; 2],
    x: [f64; 2],
    y: [f64; 2],
}

impl TestMotionModel {
    fn from_mech(r: f64, bl: f64, m: f64, rm: f64, k: f64, n: [f64; 3], rate: f64) -> Self {
        let d = [r * k, r * rm + bl * bl, r * m];
        let kk = 2.0 * rate;
        let k2 = kk * kk;
        let a0 = d[2] * k2 + d[1] * kk + d[0];
        Self {
            b: [
                (n[2] * k2 + n[1] * kk + n[0]) / a0,
                2.0 * (n[0] - n[2] * k2) / a0,
                (n[2] * k2 - n[1] * kk + n[0]) / a0,
            ],
            a: [2.0 * (d[0] - d[2] * k2) / a0, (d[2] * k2 - d[1] * kk + d[0]) / a0],
            x: [0.0; 2],
            y: [0.0; 2],
        }
    }

    fn vel(c: &ChannelParams, rate: f64) -> Self {
        Self::from_mech(
            c.vel_rdc as f64,
            c.vel_bl as f64,
            c.vel_mms_kg as f64,
            c.vel_rms as f64,
            c.vel_kms as f64,
            [0.0, c.vel_bl as f64, 0.0],
            rate,
        )
    }

    fn disp(c: &ChannelParams, rate: f64) -> Self {
        Self::from_mech(
            c.disp_rdc as f64,
            c.disp_bl as f64,
            c.disp_mms_kg as f64,
            c.disp_rms as f64,
            c.disp_kms as f64,
            [c.disp_bl as f64, 0.0, 0.0],
            rate,
        )
    }

    fn step(&mut self, x: f64) -> f64 {
        let y = self.b[0] * x + self.b[1] * self.x[0] + self.b[2] * self.x[1]
            - self.a[0] * self.y[0]
            - self.a[1] * self.y[1];
        self.x = [x, self.x[0]];
        self.y = [y, self.y[0]];
        y
    }
}

type TestVelModel = TestMotionModel;

impl TestVelModel {
    fn new(c: &ChannelParams, rate: f64) -> Self {
        Self::vel(c, rate)
    }
}

#[test]
fn max_velocity_attenuation_bounds_the_retarget_solve_too() {
    // Regression check across upward retarget bursts (1000 / 650 / 300 Hz)
    // checking both the gain floor at 256-frame decision boundaries and the
    // modeled velocity of the protected output:
    // - When MaxVelocityAttenuation can meet `vlim` (18 dB), the floor holds on
    //   both primary and retarget solves (0.99 law leaves the downward follower
    //   1 % below its request) and modeled velocity stays within `vlim`.
    // - When MaxVelocityAttenuation cannot meet `vlim` (3 and 6 dB), the
    //   protective fallback drops below the floor so modeled velocity still
    //   meets `vlim` (< 1 % onset samples).
    for (name, freq) in [("1k", 1000.0), ("650", 650.0), ("300", 300.0)] {
        let mut x = vec![0.0f32; 24_000];
        for amp in [0.3f32, 1.0, 0.2, 1.0] {
            x.extend(sine(freq, amp, 0.6));
            x.extend(vec![0.0; 4800]);
        }
        for db in [3.0f32, 6.0, 18.0] {
            let mut p = only([false, false, true, false, true]);
            for c in &mut p.ch[..2] {
                c.max_velocity_attenuation_db = db;
            }
            let floor = 10f32.powf(-db / 20.0);
            let vfs = p.ch[0].volts_full_scale as f64;
            let mut vin = TestVelModel::new(&p.ch[0], RATE as f64);
            let mut vout = TestVelModel::new(&p.ch[0], RATE as f64);
            let mut u = Unit::new(p);
            let (mut low, mut vlim, mut in_peak, mut out_peak) = (f32::MAX, 0.0f32, 0.0f64, 0.0f64);
            let mut over = 0usize;
            for block in x.chunks(256) {
                let out = run(&mut u, &[block.to_vec(), block.to_vec()], block.len());
                let t = tel(&u).channels[0];
                if t.velocity_limit_m_s.is_finite() {
                    vlim = vlim.max(t.velocity_limit_m_s);
                }
                low = t.band_gain.iter().fold(low, |l, &g| l.min(g * t.gain));
                for (&xi, &yi) in block.iter().zip(&out[0]) {
                    in_peak = in_peak.max(vin.step(vfs * xi as f64).abs());
                    let v = vout.step(vfs * yi as f64).abs();
                    out_peak = out_peak.max(v);
                    if v > t.velocity_limit_m_s as f64 {
                        over += 1;
                    }
                }
            }
            let over_frac = over as f64 / x.len() as f64;
            if in_peak * floor as f64 <= vlim as f64 {
                assert!(
                    over_frac < 0.01 && out_peak <= vlim as f64,
                    "{name} {db} dB: modeled velocity exceeded vlim on {:.2} % of samples (peak {out_peak:.4} vs {vlim:.4})",
                    100.0 * over_frac
                );
            } else {
                assert!(low < floor, "{name} {db} dB: expected protective fallback below floor {floor}, got {low}");
                assert!(
                    over_frac < 0.01,
                    "{name} {db} dB: modeled velocity exceeded vlim on {:.2} % of samples (peak {out_peak:.4} vs {vlim:.4})",
                    100.0 * over_frac
                );
            }
        }
    }
}

#[test]
fn velocity_retry_treats_ignored_bands_as_fixed_and_preserves_sample_peak_limit() {
    // S2: With low/high bands ignored (`vel_active = (1, 4)`), a 60 Hz +
    // 650 Hz sum exceeds `vlim` even though the 60 Hz component alone is
    // below `vlim`. Solving over all bands and discarding band 0's cut leaves
    // the output velocity above `vlim`; the retry over eligible bands treats
    // ignored contributions as fixed and cuts band 2 to hold `vlim`.
    let mut x = vec![0.0f32; 24_000];
    let low = sine(60.0, 0.7, 0.6);
    let mid = sine(650.0, 0.25, 0.6);
    x.extend(low.iter().zip(&mid).map(|(&a, &b)| a + b));
    x.extend(vec![0.0; 4800]);

    let mut p = only([false, false, true, false, true]);
    for c in &mut p.ch[..2] {
        c.max_velocity_attenuation_db = 24.0;
    }
    let mut u = Unit::new(p);
    let vfs = p.ch[0].volts_full_scale as f64;
    let vlim = p.ch[0].velocity_limit[0] as f64;
    let out = run(&mut u, &[x.clone(), x.clone()], 256);
    // Past the initial 2 ms attack ramp after latency, steady modeled velocity stays <= vlim.
    let settle = LATENCY + 256 * 2;
    let mut vout_full = TestVelModel::new(&p.ch[0], RATE as f64);
    let mut steady_peak = 0.0f64;
    for (idx, &y) in out[0].iter().enumerate() {
        let v = vout_full.step(vfs * y as f64).abs();
        if idx >= settle {
            steady_peak = steady_peak.max(v);
        }
    }
    assert!(steady_peak <= vlim * 1.01, "ignored-band retry left steady velocity {steady_peak:.4} above {vlim:.4}");

    // S3: Enable sample-peak limiting (`amplitude_limit = 0.86`) on a
    // third-harmonic cancelling waveform `0.90 sin(w t) + 0.30 sin(3 w t)`
    // (`200 Hz` in ignored band 0, `600 Hz` in active band 1) where peak
    // amplitude is 0.8485 <= 0.86 when both bands pass at unity. Because
    // band 0's modeled velocity exceeds band 1's, `chain(..., all)` only cuts
    // ignored band 0 and leaves active band 1 at unity; the velocity retry
    // over `vel_active` then cuts band 1, removing cancellation and pushing
    // the waveform peak above `0.86` unless the final fast-axis check
    // re-enforces `amplitude_limit`.
    let mut x_cancel = vec![0.0f32; 24_000];
    let f0 = 200.0f64;
    let harm: Vec<f32> = (0..(0.6 * RATE as f64) as usize)
        .map(|k| {
            let w = 2.0 * std::f64::consts::PI * f0 * k as f64 / RATE as f64;
            (0.90 * w.sin() + 0.30 * (3.0 * w).sin()) as f32
        })
        .collect();
    x_cancel.extend(harm);
    x_cancel.extend(vec![0.0; 4800]);

    let mut p_peak = only([true, false, true, false, true]);
    for c in &mut p_peak.ch[..2] {
        c.band_center_hz = [200.0, 600.0, 1200.0, 2400.0, 5000.0];
        c.velocity_limit = [1.25, 1.25, 1.25];
        c.max_velocity_attenuation_db = 24.0;
        c.amplitude_limit = 0.86;
    }
    let mut u_peak = Unit::new(p_peak);
    let out_peak_run = run(&mut u_peak, &[x_cancel.clone(), x_cancel], 256);
    let mut vout_peak = TestVelModel::new(&p_peak.ch[0], RATE as f64);
    let (mut max_amp, mut max_vel) = (0.0f32, 0.0f64);
    for (idx, &y) in out_peak_run[0].iter().enumerate() {
        let v = vout_peak.step(vfs * y as f64).abs();
        if idx >= settle {
            max_amp = max_amp.max(y.abs());
            max_vel = max_vel.max(v);
        }
    }
    assert!(
        max_amp <= p_peak.ch[0].amplitude_limit,
        "cancelling-band retry raised steady sample peak to {max_amp:.4} above {}",
        p_peak.ch[0].amplitude_limit
    );
    assert!(
        max_vel <= p_peak.ch[0].velocity_limit[0] as f64 * 1.01,
        "fast-axis check left steady velocity {max_vel:.4} above {}",
        p_peak.ch[0].velocity_limit[0]
    );
}

#[test]
fn floor_pinned_burst_does_not_block_separate_reducible_velocity_violation() {
    // S4a: A loud 650 Hz pulse pins band 2 at MaxVelocityAttenuation (6 dB) and
    // leaves a 1.2 m/s > 0.5 m/s velocity peak in the 416-sample retained
    // window, while a simultaneous/adjacent 1600 Hz tone in band 3 is still
    // reducible to <= vlim. The pinned sample must not stop the solver from
    // cutting band 3.
    let mut x = vec![0.0f32; 24_000];
    let hi = sine(1600.0, 0.85, 0.4);
    let burst = sine(650.0, 1.0, 0.4);
    // Alternate 256-sample 650 Hz pulses (every 512 samples) over a steady
    // 1600 Hz tone so every controller frame's 416-sample retained window sees
    // the pinned 650 Hz peak alongside the reducible 1600 Hz-only segment.
    for i in 0..hi.len() {
        let pulse = if (i % 512) < 128 { burst[i] } else { 0.0 };
        x.push(hi[i] + pulse);
    }
    x.extend(vec![0.0; 4800]);

    let mut p = only([false, false, true, false, true]);
    for c in &mut p.ch[..2] {
        c.max_velocity_attenuation_db = 6.0;
        c.velocity_limit = [0.5, 0.5, 0.5];
    }
    let mut u = Unit::new(p);
    let vfs = p.ch[0].volts_full_scale as f64;
    let vlim = p.ch[0].velocity_limit[0] as f64;
    let mut vout = TestVelModel::new(&p.ch[0], RATE as f64);
    let mut band3_min = 1.0f32;
    let mut steady_hi_only_peak = 0.0f64;
    let settle_block = 24_000 / 256 + 4;
    for (bi, block) in x.chunks(256).enumerate() {
        let out = run(&mut u, &[block.to_vec(), block.to_vec()], block.len());
        let t = tel(&u).channels[0];
        if bi >= settle_block && bi * 256 < 24_000 + hi.len() {
            band3_min = band3_min.min(t.band_gain[3]);
        }
        for (j, &y) in out[0].iter().enumerate() {
            let v = vout.step(vfs * y as f64).abs();
            let idx = bi * 256 + j;
            if idx >= 24_000 + LATENCY + 512 && idx < 24_000 + LATENCY + hi.len() {
                let src_idx = idx - (24_000 + LATENCY);
                // Measure well inside the 1600 Hz-only half of each 512-sample period.
                if (src_idx % 512) >= 280 {
                    steady_hi_only_peak = steady_hi_only_peak.max(v);
                }
            }
        }
    }
    assert!(band3_min < 0.85, "expected band 3 to be cut despite pinned band 2, got {band3_min}");
    assert!(
        steady_hi_only_peak <= vlim * 1.05,
        "pinned 650 Hz burst left 1600 Hz segment at {steady_hi_only_peak:.4} above {vlim:.4}"
    );
}

#[test]
fn velocity_retry_re_enforces_displacement_limit() {
    // S4b: Two cancelling components (200 Hz in ignored band 0 and 600 Hz in
    // active band 1) stay within displacement_limit when both pass at unity,
    // while velocity exceeds vlim. Velocity retry cuts band 1, removing
    // displacement cancellation and pushing modeled displacement above
    // displacement_limit unless the fast-axis check re-enforces it.
    let mut x = vec![0.0f32; 24_000];
    let f0 = 200.0f64;
    let harm: Vec<f32> = (0..(0.6 * RATE as f64) as usize)
        .map(|k| {
            let w = 2.0 * std::f64::consts::PI * f0 * k as f64 / RATE as f64;
            (0.65 * w.sin() + 0.55 * (3.0 * w).sin()) as f32
        })
        .collect();
    x.extend(harm);
    x.extend(vec![0.0; 4800]);

    let mut p = only([false, true, true, false, true]);
    for c in &mut p.ch[..2] {
        c.band_center_hz = [200.0, 600.0, 1200.0, 2400.0, 5000.0];
        c.displacement_limit = 0.00050;
        c.velocity_limit = [0.85, 0.85, 0.85];
        c.max_velocity_attenuation_db = 24.0;
    }
    let mut u = Unit::new(p);
    let out = run(&mut u, &[x.clone(), x], 256);
    let vfs = p.ch[0].volts_full_scale as f64;
    let settle = 24_000 + LATENCY + 256 * 2;
    let mut dout = TestMotionModel::disp(&p.ch[0], RATE as f64);
    let mut vout = TestVelModel::new(&p.ch[0], RATE as f64);
    let (mut max_disp, mut max_vel) = (0.0f64, 0.0f64);
    for (idx, &y) in out[0].iter().enumerate() {
        let d = dout.step(vfs * y as f64).abs();
        let v = vout.step(vfs * y as f64).abs();
        if idx >= settle {
            max_disp = max_disp.max(d);
            max_vel = max_vel.max(v);
        }
    }
    assert!(
        max_disp <= p.ch[0].displacement_limit as f64 * 1.02,
        "displacement re-enforcement left steady displacement {max_disp:.6} above {}",
        p.ch[0].displacement_limit
    );
    assert!(
        max_vel <= p.ch[0].velocity_limit[0] as f64 * 1.02,
        "velocity check left steady velocity {max_vel:.4} above {}",
        p.ch[0].velocity_limit[0]
    );
}

#[test]
fn fast_axis_fallback_enforces_limits_when_retry_budget_exhausted() {
    // S4c: Exercise (1) multi-axis streaming protection on `Unit` with a
    // feasible velocity floor (`vlim = 1.20`, `6 dB` floor `0.5011872` holds
    // `>= 0.99 * floor` while all three fast axes engage), (1b) the tighter
    // `vlim = 1.05` fixture on the same signal where the `6 dB` floor is
    // infeasible because `200 Hz` is velocity-ignored and holding `vlim = 1.05`
    // requires cutting active band 1 to `~0.364 < 0.5011872`, and (2)
    // `enforce_fast_axes` fallback entry when 16 passes exhaust on coupled
    // cancelling axes, including the `2a - 1.9b` / `-1.996a + 1.9b`
    // floor-preserving case and a truly floor-infeasible case that permits
    // below-floor cuts only after `[floor, req]` is shown infeasible.
    let mut x = vec![0.0f32; 24_000];
    let f0 = 200.0f64;
    let sig: Vec<f32> = (0..(0.6 * RATE as f64) as usize)
        .map(|k| {
            let w = 2.0 * std::f64::consts::PI * f0 * k as f64 / RATE as f64;
            (0.95 * w.sin() + 0.35 * (3.0 * w + 0.4).sin()) as f32
        })
        .collect();
    x.extend(sig);
    x.extend(vec![0.0; 4800]);

    let run_multiaxis = |vlim_val: f32| {
        let mut p = only([true, true, true, false, true]);
        let db = 6.0f32;
        let floor = 10f32.powf(-db / 20.0);
        for c in &mut p.ch[..2] {
            c.band_center_hz = [200.0, 600.0, 1200.0, 2400.0, 5000.0];
            c.amplitude_limit = 0.85;
            c.displacement_limit = 0.00055;
            c.velocity_limit = [vlim_val, vlim_val, vlim_val];
            c.max_velocity_attenuation_db = db;
        }
        let mut u = Unit::new(p);
        let vfs = p.ch[0].volts_full_scale as f64;
        let settle = 24_000 + LATENCY + 256 * 2;
        let mut dout = TestMotionModel::disp(&p.ch[0], RATE as f64);
        let mut vout = TestVelModel::new(&p.ch[0], RATE as f64);
        let (mut max_amp, mut max_disp, mut max_vel) = (0.0f32, 0.0f64, 0.0f64);
        let mut min_active_gain = f32::MAX;
        let mut min_vel_axis_gain = f32::MAX;
        for (bi, block) in x.chunks(256).enumerate() {
            let out = run(&mut u, &[block.to_vec(), block.to_vec()], block.len());
            let t = tel(&u).channels[0];
            for &g in &t.band_gain[1..4] {
                min_active_gain = min_active_gain.min(g * t.gain);
            }
            min_vel_axis_gain = min_vel_axis_gain.min(t.axis_gain[2]);
            for (j, &y) in out[0].iter().enumerate() {
                let idx = bi * 256 + j;
                let d = dout.step(vfs * y as f64).abs();
                let v = vout.step(vfs * y as f64).abs();
                if idx >= settle {
                    max_amp = max_amp.max(y.abs());
                    max_disp = max_disp.max(d);
                    max_vel = max_vel.max(v);
                }
            }
        }
        (p, floor, min_active_gain, min_vel_axis_gain, max_amp, max_disp, max_vel)
    };

    let (p, floor, min_active_gain, min_vel_axis_gain, max_amp, max_disp, max_vel) = run_multiaxis(1.20);
    assert!(min_vel_axis_gain < 1.0, "expected velocity axis to engage at vlim=1.20, got {min_vel_axis_gain}");
    assert!(
        min_active_gain >= 0.99 * floor * (1.0 - 1e-5),
        "active band gain {min_active_gain} dropped below feasible velocity floor {floor}"
    );
    assert!(max_amp <= p.ch[0].amplitude_limit, "steady sample peak {max_amp:.4} exceeded {}", p.ch[0].amplitude_limit);
    assert!(
        max_disp <= p.ch[0].displacement_limit as f64 * 1.02,
        "steady displacement {max_disp:.6} exceeded {}",
        p.ch[0].displacement_limit
    );
    assert!(
        max_vel <= p.ch[0].velocity_limit[0] as f64 * 1.02,
        "steady velocity {max_vel:.4} exceeded {} (min active gain {min_active_gain}, floor {floor})",
        p.ch[0].velocity_limit[0]
    );

    // Restoring the tighter `vlim = 1.05` on the same fixture makes the 6 dB
    // floor (`0.5011872`) infeasible because the velocity-ignored 200 Hz band
    // plus floor-pinned 600 Hz band exceeds `1.05`; `enforce_fast_axes` must
    // drop active band 1 below the floor (`~0.364`) to satisfy `vlim = 1.05`.
    let (p_tight, floor_tight, min_active_tight, _, max_amp_tight, max_disp_tight, max_vel_tight) = run_multiaxis(1.05);
    assert!(
        min_active_tight < floor_tight,
        "expected infeasible 6 dB floor ({floor_tight}) at vlim=1.05 to cut below floor, got {min_active_tight}"
    );
    assert!(max_amp_tight <= p_tight.ch[0].amplitude_limit, "tight peak {max_amp_tight:.4}");
    assert!(max_disp_tight <= p_tight.ch[0].displacement_limit as f64 * 1.02, "tight disp {max_disp_tight:.6}");
    assert!(
        max_vel_tight <= p_tight.ch[0].velocity_limit[0] as f64 * 1.02,
        "tight steady velocity {max_vel_tight:.4} exceeded {}",
        p_tight.ch[0].velocity_limit[0]
    );

    // 1) Coupled displacement (2a - 1.9b) and sample peak (-1.996a + 1.9b) on
    // active velocity bands 1 and 2 with floor 0.5 and limits 0.0012:
    // (0.5, 0.52579) is feasible, so fallback must preserve >= 0.5.
    let mut probe = Unit::new(only([true, true, true, false, true]));
    let (got_coupled, used_coupled) = probe.fast_axis_probe(
        0,
        [0.0, 2.0, -1.9, 0.0, 0.0],
        [0.0; BANDS],
        [0.0, -1.996, 1.9, 0.0, 0.0],
        0.0012,
        0.5,
        0.0012,
        0.5,
    );
    assert!(used_coupled, "expected fallback entry on coupled disp/peak fixture");
    assert_eq!(probe.fast_axis_fallback_count(0), 1);
    assert!((2.0 * got_coupled[1] - 1.9 * got_coupled[2]).abs() <= 0.0012, "{got_coupled:?}");
    assert!((-1.996 * got_coupled[1] + 1.9 * got_coupled[2]).abs() <= 0.0012, "{got_coupled:?}");
    assert!(
        got_coupled[1] >= 0.5 && got_coupled[2] >= 0.5,
        "expected floor-preserving active gains >= 0.5, got {got_coupled:?}"
    );

    // 1b) Thin-sliver feasible region on the same coupled fixture with
    // floor = 0.5999999: (0.5999999, 0.6309473) preserves the floor and stays
    // within the 0.0012 limits.
    let sliver_floor = 0.5999999;
    let (got_sliver, used_sliver) = probe.fast_axis_probe(
        0,
        [0.0, 2.0, -1.9, 0.0, 0.0],
        [0.0; BANDS],
        [0.0, -1.996, 1.9, 0.0, 0.0],
        0.0012,
        0.5,
        0.0012,
        sliver_floor,
    );
    assert!(used_sliver, "expected fallback entry on thin-sliver coupled disp/peak fixture");
    assert_eq!(probe.fast_axis_fallback_count(0), 2);
    assert!((2.0 * got_sliver[1] - 1.9 * got_sliver[2]).abs() <= 0.0012, "{got_sliver:?}");
    assert!((-1.996 * got_sliver[1] + 1.9 * got_sliver[2]).abs() <= 0.0012, "{got_sliver:?}");
    assert!(
        got_sliver[1] >= sliver_floor as f32 && got_sliver[2] >= sliver_floor as f32,
        "expected floor-preserving active gains >= {sliver_floor}, got {got_sliver:?}"
    );

    // 1c) Exact-f64 infeasible / f32-feasible rounding boundary on the same
    // coupled fixture: floor = 0.6 with limits (0.0012013912, 0.0011985302).
    let (got_round, used_round) = probe.fast_axis_probe(
        0,
        [0.0, 2.0, -1.9, 0.0, 0.0],
        [0.0; BANDS],
        [0.0, -1.996, 1.9, 0.0, 0.0],
        0.0012013912,
        0.5,
        0.0011985302,
        0.6,
    );
    assert!(used_round, "expected fallback entry on f32-rounding coupled disp/peak fixture");
    assert_eq!(probe.fast_axis_fallback_count(0), 3);
    assert!((2.0 * got_round[1] - 1.9 * got_round[2]).abs() <= 0.0012013912, "{got_round:?}");
    assert!((-1.996 * got_round[1] + 1.9 * got_round[2]).abs() <= 0.0011985302, "{got_round:?}");
    assert!(
        got_round[1] >= 0.6 && got_round[2] >= 0.6,
        "expected floor-preserving active gains >= 0.6, got {got_round:?}"
    );

    // 1d) Lowering only the peak limit to 0.00119849 at floor = 0.6 makes the
    // relaxed LP feasible in f64 (BoxSearch::Undecided) while [0.6, 1.0]^2 is
    // f32-infeasible; fallback must cut below floor rather than returning an
    // unverified floor_req that violates displacement and sample peak.
    let (got_undecided, used_undecided) = probe.fast_axis_probe(
        0,
        [0.0, 2.0, -1.9, 0.0, 0.0],
        [0.0; BANDS],
        [0.0, -1.996, 1.9, 0.0, 0.0],
        0.0012013912,
        0.5,
        0.00119849,
        0.6,
    );
    assert!(used_undecided, "expected fallback entry when BoxSearch::Undecided");
    assert_eq!(probe.fast_axis_fallback_count(0), 4);
    assert!((2.0 * got_undecided[1] - 1.9 * got_undecided[2]).abs() <= 0.0012013912, "{got_undecided:?}");
    assert!((-1.996 * got_undecided[1] + 1.9 * got_undecided[2]).abs() <= 0.00119849, "{got_undecided:?}");
    assert!(got_undecided[1] > 0.0 && got_undecided[2] > 0.0 && got_undecided[1] < 0.6, "{got_undecided:?}");

    // 2) Coupled displacement (2a - 1.996b) and velocity (-1.996a + 2b) with
    // floor 0.25 on active band 1 and limits 0.002.
    let (got_vel, used_vel) = probe.fast_axis_probe(
        0,
        [2.0, -1.996, 0.0, 0.0, 0.0],
        [-1.996, 2.0, 0.0, 0.0, 0.0],
        [0.0; BANDS],
        0.002,
        0.002,
        1.0,
        0.25,
    );
    assert!(used_vel, "expected fallback entry on coupled disp/vel fixture");
    assert_eq!(probe.fast_axis_fallback_count(0), 5);
    assert!((2.0 * got_vel[0] - 1.996 * got_vel[1]).abs() <= 0.002, "{got_vel:?}");
    assert!((-1.996 * got_vel[0] + 2.0 * got_vel[1]).abs() <= 0.002, "{got_vel:?}");
    assert!(got_vel[1] >= 0.25, "expected active gain >= 0.25, got {got_vel:?}");

    // 3) Truly floor-infeasible coupled fixture (floor 0.7 > 0.6 max feasible `a`
    // for 2a - 1.9b <= 0.0012 and -1.996a + 1.9b <= 0.0012): below-floor cut
    // is permitted and still satisfies both limits.
    let (got_below, used_below) = probe.fast_axis_probe(
        0,
        [0.0, 2.0, -1.9, 0.0, 0.0],
        [0.0; BANDS],
        [0.0, -1.996, 1.9, 0.0, 0.0],
        0.0012,
        0.7,
        0.0012,
        0.7,
    );
    assert!(used_below, "expected fallback entry on below-floor coupled fixture");
    assert!((2.0 * got_below[1] - 1.9 * got_below[2]).abs() <= 0.0012, "{got_below:?}");
    assert!((-1.996 * got_below[1] + 1.9 * got_below[2]).abs() <= 0.0012, "{got_below:?}");
    assert!(got_below[1] < 0.7 && got_below[1] > 0.0, "{got_below:?}");

    // 4) Unfloored velocity solver 1-ULP stall: `2.0 - 1.5 = 0.5` against
    // `vlim = 0.49999997` stalls `velocity_band_gains` at `[1.0; 5]`; fallback
    // must still trigger based on modeled peak and cut to `<= vlim`.
    let vlim_stall = f32::from_bits(0.5f32.to_bits() - 1);
    let mut probe_vel = Unit::new(only([false, false, true, false, true]));
    assert!(!probe_vel.is_failsafe());
    for (i, vel_floor) in [0.5f64, 1.0f64].into_iter().enumerate() {
        let (got_stall, used_stall) = probe_vel.fast_axis_probe(
            0,
            [0.0; BANDS],
            [0.0, 2.0, -1.5, 0.0, 0.0],
            [0.0; BANDS],
            1.0,
            vlim_stall,
            1.0,
            vel_floor,
        );
        assert!(used_stall, "expected fallback entry on unfloored velocity stall (vel_floor={vel_floor})");
        assert_eq!(probe_vel.fast_axis_fallback_count(0), (i + 1) as u64);
        let peak_stall = (2.0f32 * got_stall[1]) - (1.5f32 * got_stall[2]);
        assert!(peak_stall.abs() <= vlim_stall, "vel_floor={vel_floor}: peak {peak_stall:.9} > {vlim_stall:.9}");
    }
}

#[test]
fn modeled_velocity_meets_vlim_when_floor_cannot_meet_the_bound() {
    // Regression test for the synthetic 1000 / 650 / 300 Hz upward-burst case
    // across 3 / 6 / 18 dB velocity floors (velocity + temperature axes): when
    // MaxVelocityAttenuation cannot meet `vlim`, the protected output's
    // modeled velocity must still meet `vlim` (< 1% of samples over `vlim`).
    let mut worst_over_frac = 0.0f64;
    for (name, freq) in [("1k", 1000.0), ("650", 650.0), ("300", 300.0)] {
        let mut x = vec![0.0f32; 24_000];
        for amp in [0.3f32, 1.0, 0.2, 1.0] {
            x.extend(sine(freq, amp, 0.6));
            x.extend(vec![0.0; 4800]);
        }
        for db in [3.0f32, 6.0, 18.0] {
            let mut p = only([false, false, true, false, true]);
            for c in &mut p.ch[..2] {
                c.max_velocity_attenuation_db = db;
            }
            let floor = 10f32.powf(-db / 20.0);
            let vfs = p.ch[0].volts_full_scale as f64;
            let mut vin = TestVelModel::new(&p.ch[0], RATE as f64);
            let mut vout = TestVelModel::new(&p.ch[0], RATE as f64);
            let mut u = Unit::new(p);
            let (mut vlim, mut in_peak) = (0.0f32, 0.0f64);
            let mut outv = Vec::with_capacity(x.len());
            for block in x.chunks(256) {
                let out = run(&mut u, &[block.to_vec(), block.to_vec()], block.len());
                let t = tel(&u).channels[0];
                if t.velocity_limit_m_s.is_finite() {
                    vlim = vlim.max(t.velocity_limit_m_s);
                }
                for (&xi, &yi) in block.iter().zip(&out[0]) {
                    in_peak = in_peak.max(vin.step(vfs * xi as f64).abs());
                    outv.push(vout.step(vfs * yi as f64).abs());
                }
            }
            let lim = vlim as f64;
            let over = outv.iter().filter(|&&v| v > lim).count();
            let over_frac = over as f64 / outv.len() as f64;
            if in_peak * floor as f64 > lim {
                worst_over_frac = worst_over_frac.max(over_frac);
            }
            assert!(
                over_frac < 0.01,
                "{name} Hz {db} dB floor: modeled velocity exceeded vlim ({lim:.4} m/s) on {:.2}% of samples",
                100.0 * over_frac
            );
        }
    }
    assert!(worst_over_frac < 0.01);
}
