// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! The balance stage through the C ABI, alone and in front of the voicing
//! as the generated graph links them (synthetic parameters only).
#[path = "../../sgv2-core/tests/voicing_fixture/mod.rs"]
mod fixture;
use sgv2_core::blob;
use sgv2_lv2::{balance, voicing};
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::ffi::c_void;

struct Counting;
thread_local! { static ALLOCS: Cell<usize> = const { Cell::new(0) }; }
fn count() {
    let _ = ALLOCS.try_with(|c| c.set(c.get() + 1));
}
fn allocs() -> usize {
    ALLOCS.with(|c| c.get())
}
// SAFETY: every method forwards its arguments to System unchanged; the
// const-initialized thread-local counter never allocates.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        count();
        // SAFETY: forwarded unchanged.
        unsafe { System.alloc(l) }
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        // SAFETY: forwarded unchanged.
        unsafe { System.dealloc(p, l) }
    }
}
#[global_allocator]
static ALLOC: Counting = Counting;

const RATE: f64 = 48_000.0;
/// Frames of the 20 ms ramp.
const RAMP: usize = 960;

struct Balance(*mut c_void);

impl Balance {
    fn new() -> Self {
        // SAFETY: the static descriptor's own constructor and activate.
        unsafe {
            let d = &*balance::descriptor(0);
            let h = (d.instantiate)(d, RATE, std::ptr::null(), std::ptr::null());
            assert!(!h.is_null());
            (d.activate.unwrap())(h);
            Balance(h)
        }
    }

    /// One callback at the slider positions `l` and `r` (`None`: the port's
    /// default), in place. Returns the volume for the voicing.
    fn run(&mut self, x: &mut [Vec<f32>; 2], l: f32, r: Option<f32>) -> f32 {
        let (mut l, mut r, mut volume) = (l, r.unwrap_or(-1.0), f32::NAN);
        let frames = x[0].len();
        // SAFETY: every buffer and control outlives the call.
        unsafe {
            let d = &*balance::descriptor(0);
            for (c, b) in x.iter_mut().enumerate() {
                (d.connect_port)(self.0, c as u32, b.as_mut_ptr().cast());
                (d.connect_port)(self.0, 2 + c as u32, b.as_mut_ptr().cast());
            }
            (d.connect_port)(self.0, 4, (&mut l as *mut f32).cast());
            (d.connect_port)(self.0, 5, (&mut r as *mut f32).cast());
            (d.connect_port)(self.0, 6, (&mut volume as *mut f32).cast());
            let before = allocs();
            (d.run)(self.0, frames as u32);
            assert_eq!(allocs(), before, "allocation in run");
        }
        volume
    }
}

impl Drop for Balance {
    fn drop(&mut self) {
        // SAFETY: the live handle, once.
        unsafe { ((*balance::descriptor(0)).cleanup)(self.0) }
    }
}

fn program(at: usize, n: usize) -> [Vec<f32>; 2] {
    let tone = |w: f64, g: f64| (at..at + n).map(|k| ((k as f64 * w).sin() * g) as f32).collect();
    [tone(0.071, 0.9), tone(0.133, 0.7)]
}

#[test]
fn both_sides_alike_pass_every_sample_unchanged() {
    let mut b = Balance::new();
    let mut at = 0;
    for (n, v) in [(1, 1.0f32), (512, 0.4), (7, 0.4), (1024, 0.013), (512, 0.0), (512, 1.0)] {
        let want = program(at, n);
        for r in [Some(v), None] {
            let mut x = want.clone();
            assert_eq!(b.run(&mut x, v, r), v);
            assert_eq!(x, want, "volume {v}");
        }
        at += n;
    }
}

#[test]
fn the_louder_side_is_the_volume_and_only_the_other_side_is_turned_down() {
    for (l, r) in [(1.0f32, 0.5f32), (0.5, 1.0), (0.4, 0.1), (0.3, 0.29), (0.5, 0.0), (0.0, 0.5)] {
        let mut b = Balance::new();
        let want = program(0, 512);
        let mut x = want.clone();
        let volume = b.run(&mut x, l, Some(r));
        assert_eq!(volume, l.max(r));
        for (c, side) in [l, r].into_iter().enumerate() {
            // a channel's linear volume is its slider position cubed
            let gain = (f64::from(side) / f64::from(volume)).powi(3);
            for (k, (got, x)) in x[c].iter().zip(&want[c]).enumerate() {
                assert!((f64::from(*got) - f64::from(*x) * gain).abs() < 1e-6, "({l}, {r}) side {c} frame {k}");
                assert!(got.abs() <= x.abs(), "a sample was raised");
            }
            if side == volume {
                assert_eq!(x[c], want[c], "the louder side is untouched");
            }
        }
    }
}

#[test]
fn a_moved_balance_ramps_and_a_mute_leaves_it_where_it_is() {
    let ones = || [vec![1.0f32; 512], vec![1.0f32; 512]];
    let mut b = Balance::new();
    b.run(&mut ones(), 0.5, Some(0.5));
    let mut right = vec![1.0f32];
    for _ in 0..3 {
        let mut x = ones();
        assert_eq!(b.run(&mut x, 0.5, Some(0.0)), 0.5);
        assert_eq!(x[0], ones()[0]);
        right.extend(&x[1]);
    }
    assert!(right.windows(2).all(|w| w[0] >= w[1] && w[0] - w[1] <= 1.0 / RAMP as f32 + 1e-6), "a step");
    assert!(right[1] > 0.99 && right[RAMP + 1..].iter().all(|v| *v == 0.0));
    // a mute sets both sides to 0: the voicing fades it, the balance stays
    let mut x = ones();
    assert_eq!(b.run(&mut x, 0.0, Some(0.0)), 0.0);
    assert_eq!((x[0][511], x[1][511]), (1.0, 0.0));
}

#[test]
fn a_sink_that_starts_muted_has_its_balance_from_the_first_sound() {
    let mut b = Balance::new();
    for (l, r) in [(0.0, 0.0), (f32::NAN, 0.5)] {
        b.run(&mut program(0, 512), l, Some(r));
    }
    let want = program(512, 512);
    let mut x = want.clone();
    assert_eq!(b.run(&mut x, 0.5, Some(0.0)), 0.5);
    assert_eq!(x[0], want[0]);
    assert!(x[1].iter().all(|v| *v == 0.0), "the quiet side is heard");
}

#[test]
fn a_volume_that_is_not_a_number_reaches_the_voicing_which_silences() {
    let mut b = Balance::new();
    for (l, r) in [(f32::NAN, 0.5), (0.5, f32::NAN), (0.5, f32::INFINITY)] {
        assert!(b.run(&mut program(0, 64), l, Some(r)).is_nan());
    }
}

#[test]
fn a_missing_port_silences_the_outputs() {
    // SAFETY: every connected buffer outlives the call; run checks for the
    // missing one.
    unsafe {
        let d = &*balance::descriptor(0);
        for missing in 0..7u32 {
            let b = Balance::new();
            let mut audio = [[0.5f32; 19]; 4];
            let (mut volumes, mut volume) = ([0.5f32; 2], 0.5f32);
            for (c, p) in audio.iter_mut().enumerate().filter(|(c, _)| *c as u32 != missing) {
                (d.connect_port)(b.0, c as u32, p.as_mut_ptr().cast());
            }
            for (c, p) in volumes.iter_mut().enumerate().filter(|(c, _)| 4 + *c as u32 != missing) {
                (d.connect_port)(b.0, 4 + c as u32, (p as *mut f32).cast());
            }
            if missing != 6 {
                (d.connect_port)(b.0, 6, (&mut volume as *mut f32).cast());
            }
            (d.run)(b.0, 19);
            assert!(missing == 6 || volume == 0.0);
            for (c, p) in audio.iter().enumerate().skip(2).filter(|(c, _)| *c as u32 != missing) {
                assert!(p.iter().all(|v| *v == 0.0), "port {c} without port {missing}");
            }
        }
    }
}

/// The voicing's lanes for the program at the sliders `l` and `r`: behind
/// the balance stage, or on its own (its volume is then `l`).
fn lanes(l: f32, r: f32, balanced: bool) -> Vec<f32> {
    const LANES: usize = 4;
    let bytes = blob::with_voicing(&fixture::unit("j413", LANES), &fixture::spec(LANES)).unwrap();
    let mut b = Balance::new();
    let mut out = Vec::new();
    // SAFETY: every buffer and control outlives the calls.
    unsafe {
        let d = &*voicing::descriptor(voicing::VARIANTS.iter().position(|v| v.1 == LANES).unwrap());
        let h = voicing::instantiate_offline(Some(&bytes), "j413", RATE, LANES);
        (d.activate.unwrap())(h);
        for q in 0..8 {
            let mut x = program(q * 512, 512);
            let mut volume = if balanced { b.run(&mut x, l, Some(r)) } else { l };
            let mut y = vec![[0.0f32; 512]; LANES];
            for (c, p) in x.iter_mut().enumerate() {
                (d.connect_port)(h, c as u32, p.as_mut_ptr().cast());
            }
            for (c, p) in y.iter_mut().enumerate() {
                (d.connect_port)(h, 2 + c as u32, p.as_mut_ptr().cast());
            }
            (d.connect_port)(h, 2 + LANES as u32, (&mut volume as *mut f32).cast());
            (d.run)(h, 512);
            out.extend(y.iter().flatten());
        }
        (d.cleanup)(h);
    }
    out
}

#[test]
fn the_voicing_renders_the_same_behind_it_and_a_full_balance_still_plays() {
    std::thread::Builder::new()
        .stack_size(16 * 1024 * 1024)
        .spawn(|| {
            for v in [1.0, 0.4] {
                assert_eq!(lanes(v, v, true), lanes(v, v, false), "volume {v}");
            }
            for (l, r) in [(0.4, 0.0), (0.0, 0.4)] {
                assert!(lanes(l, r, true).iter().any(|v| v.abs() > 1e-4), "({l}, {r}) is silent");
            }
        })
        .unwrap()
        .join()
        .unwrap();
}
