//! Adversarial checks on the LV2 shim (lane T): the plugin's own handling of
//! host ports and its engine page. See `sgv2-core/tests/adversarial.rs` for
//! the core properties.

use std::sync::atomic::Ordering;

use sgv2_core::Telemetry;
use sgv2_lv2::page::EnginePage;
use sgv2_lv2::{lv2_descriptor, VARIANTS};

mod common;

/// FINDING 13 (lane B): when any program input or output port is null,
/// `run` returns before touching anything, so every connected output keeps
/// whatever the buffer held: in a real graph that is the previous quantum,
/// repeated at full level, and no protection, telemetry or heartbeat runs
/// for the call. A missing port should mute every connected output.
#[test]
fn a_null_program_port_mutes_the_connected_outputs() {
    let lock = common::lock();
    let _env = common::TestEnv::new(&lock);
    let (_, channels, sense, _) = VARIANTS[0];
    assert_eq!((channels, sense), (2, 0), "variant 0 is the 2-channel, no-sense one");
    let d = lv2_descriptor(0);
    for missing in 0..2 * channels {
        let mut bufs = [[0.9f32; 64]; 4];
        let mut ctl = [0.0f32; 3];
        unsafe {
            let h = ((*d).instantiate)(d, 48_000.0, core::ptr::null(), core::ptr::null());
            assert!(!h.is_null());
            for (p, b) in bufs.iter_mut().enumerate() {
                let ptr = if p == missing { core::ptr::null_mut() } else { b.as_mut_ptr() };
                ((*d).connect_port)(h, p as u32, ptr.cast());
            }
            for k in 0..3 {
                ((*d).connect_port)(h, 4 + k as u32, ctl.as_mut_ptr().add(k).cast());
            }
            ((*d).activate.unwrap())(h);
            ((*d).run)(h, 64);
            ((*d).cleanup)(h);
        }
        for (out, buf) in bufs.iter().enumerate().skip(channels) {
            if out == missing {
                continue;
            }
            let worst = buf.iter().fold(0.0f32, |m, v| m.max(v.abs()));
            assert!(worst <= 0.9 * 0.1, "port {missing} null: output port {out} left at {worst} (stale buffer)");
        }
    }
}

/// FINDING 14 (lane B): the engine page's `min_gain_bits` drops non-finite
/// gains and starts from 1.0, so a channel whose published gain is NaN (a
/// model the unit no longer trusts) reads as unity, "no attenuation", to
/// the supervisor. Absent channels are NaN by design, so the page needs the
/// channel count it was started with to tell the two apart.
#[test]
fn the_engine_page_never_reports_a_nan_gain_as_unity() {
    let path = std::env::temp_dir().join(format!("sgv2-adversarial-page-{}", std::process::id()));
    let path = path.to_str().unwrap().to_string();
    let page = EnginePage::create(&path).unwrap();
    page.start(0, 0, 2, 0);
    let mut t = Telemetry::new();
    t.channels[0].gain = f32::NAN;
    t.channels[1].gain = f32::NAN;
    page.push(&t);
    let g = f32::from_bits(page.header().min_gain_bits.load(Ordering::Relaxed));
    let _ = std::fs::remove_file(&path);
    assert!(g != 1.0, "both active channels NaN, the page reports min gain {g}");
}

/// The page's minimum gain is the most restrictive active channel.
#[test]
fn the_engine_page_reports_the_most_restrictive_gain() {
    let path = std::env::temp_dir().join(format!("sgv2-adversarial-page2-{}", std::process::id()));
    let path = path.to_str().unwrap().to_string();
    let page = EnginePage::create(&path).unwrap();
    page.start(0, 0, 2, 0);
    let mut t = Telemetry::new();
    t.channels[0].gain = 0.7;
    t.channels[1].gain = 0.2;
    page.push(&t);
    let g = f32::from_bits(page.header().min_gain_bits.load(Ordering::Relaxed));
    let _ = std::fs::remove_file(&path);
    assert_eq!(g, 0.2);
}

/// j414s review (J414S): LV2 lets a host connect an output to the same
/// buffer as an input (in place), its own channel's or another's. The stage
/// muted every output for any such call, a dropout under a host that uses
/// in-place buffers. Every input is now copied before any output is written:
/// in place and crossed connections render exactly like distinct buffers.
#[test]
fn in_place_and_crossed_ports_render_like_distinct_buffers() {
    let lock = common::lock();
    let _env = common::TestEnv::new(&lock);
    let (_, channels, sense, _) = VARIANTS[0];
    assert_eq!((channels, sense), (2, 0));
    let d = lv2_descriptor(0);
    let program =
        |c: usize| -> [f32; 64] { core::array::from_fn(|k| (((k * 7 + c * 13) % 23) as f32 / 23.0 - 0.5) * 0.8) };
    // layout: which buffer each output port uses (None = its own buffer)
    let run = |layout: [Option<usize>; 2]| -> [[f32; 64]; 2] {
        let mut ins = [program(0), program(1)];
        let mut own = [[0.0f32; 64]; 2];
        let mut ctl = [0.0f32; 3];
        unsafe {
            let h = ((*d).instantiate)(d, 48_000.0, core::ptr::null(), core::ptr::null());
            assert!(!h.is_null());
            for (c, b) in ins.iter_mut().enumerate() {
                ((*d).connect_port)(h, c as u32, b.as_mut_ptr().cast());
            }
            for c in 0..2 {
                let p = match layout[c] {
                    Some(i) => ins[i].as_mut_ptr(),
                    None => own[c].as_mut_ptr(),
                };
                ((*d).connect_port)(h, (2 + c) as u32, p.cast());
            }
            for k in 0..3 {
                ((*d).connect_port)(h, 4 + k as u32, ctl.as_mut_ptr().add(k).cast());
            }
            ((*d).activate.unwrap())(h);
            ((*d).run)(h, 64);
            ((*d).cleanup)(h);
        }
        core::array::from_fn(|c| match layout[c] {
            Some(i) => ins[i],
            None => own[c],
        })
    };
    let distinct = run([None, None]);
    assert!(distinct.iter().flatten().any(|v| *v != 0.0), "the reference render is not silent");
    assert_eq!(run([Some(0), Some(1)]), distinct, "in place");
    assert_eq!(run([Some(1), Some(0)]), distinct, "crossed");
}

#[test]
fn missing_port_failsafe_handles_crossed_ports_across_chunks() {
    let lock = common::lock();
    let _env = common::TestEnv::new(&lock);
    let (_, channels, sense, _) = VARIANTS[2];
    assert_eq!((channels, sense), (4, 0), "variant 2 is the 4-channel, no-sense one");
    let d = lv2_descriptor(2);
    let n = sgv2_lv2::SCRATCH_FRAMES + 16;
    let mut in0 = vec![0.8f32; n];
    let mut in1 = vec![0.4f32; n];
    let mut in2 = vec![0.2f32; n];
    let mut out1 = vec![9.0f32; n];
    let mut out2 = vec![9.0f32; n];
    let mut out3 = vec![9.0f32; n];
    let mut ctl = [0.0f32; 3];
    unsafe {
        let h = ((*d).instantiate)(d, 48_000.0, core::ptr::null(), core::ptr::null());
        assert!(!h.is_null());
        // Program inputs: ch 3 missing (null) triggers the missing-port fail-safe path.
        ((*d).connect_port)(h, 0, in0.as_mut_ptr().cast());
        ((*d).connect_port)(h, 1, in1.as_mut_ptr().cast());
        ((*d).connect_port)(h, 2, in2.as_mut_ptr().cast());
        ((*d).connect_port)(h, 3, core::ptr::null_mut());
        // Outputs: out0 aliases in1 (crossed in-place), others distinct.
        ((*d).connect_port)(h, 4, in1.as_mut_ptr().cast());
        ((*d).connect_port)(h, 5, out1.as_mut_ptr().cast());
        ((*d).connect_port)(h, 6, out2.as_mut_ptr().cast());
        ((*d).connect_port)(h, 7, out3.as_mut_ptr().cast());
        for k in 0..3 {
            ((*d).connect_port)(h, 8 + k as u32, ctl.as_mut_ptr().add(k).cast());
        }
        ((*d).activate.unwrap())(h);
        ((*d).run)(h, n as u32);
        ((*d).cleanup)(h);
    }
    let g = sgv2_core::FAILSAFE_GAIN;
    for at in [0usize, 15, sgv2_lv2::SCRATCH_FRAMES, n - 1] {
        assert!((in1[at] - 0.8 * g).abs() < 1e-6, "out0[{at}]={} want {}", in1[at], 0.8 * g);
        assert!((out1[at] - 0.4 * g).abs() < 1e-6, "out1[{at}]={} want {}", out1[at], 0.4 * g);
        assert!((out2[at] - 0.2 * g).abs() < 1e-6, "out2[{at}]={} want {}", out2[at], 0.2 * g);
        assert_eq!(out3[at], 0.0, "out3[{at}] (null input) must be muted");
    }
}
