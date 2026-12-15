// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! Spatial audio LV2 plugin C ABI tests (synthetic blobs only).

use sgv2_core::blob::machine_field;
use sgv2_core::spatial::{artifact, Engine, Params, CHANNELS, CH_FL, CH_FR, CH_SL};
use sgv2_lv2::{lv2_descriptor, mic, spatial, voicing, Lv2Descriptor, VARIANTS};
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;

struct Counting;
thread_local! { static ALLOCS: Cell<usize> = const { Cell::new(0) }; }
fn count() {
    let _ = ALLOCS.try_with(|c| c.set(c.get() + 1));
}
fn allocs() -> usize {
    ALLOCS.with(|c| c.get())
}
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        count();
        unsafe { System.alloc(l) }
    }
    unsafe fn alloc_zeroed(&self, l: Layout) -> *mut u8 {
        count();
        unsafe { System.alloc_zeroed(l) }
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        count();
        unsafe { System.realloc(p, l, n) }
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        unsafe { System.dealloc(p, l) }
    }
}
#[global_allocator]
static GLOBAL: Counting = Counting;

fn spatial_descriptor(variant: usize) -> &'static Lv2Descriptor {
    let idx = VARIANTS.len() + voicing::VARIANTS.len() + mic::VARIANTS.len() + variant;
    unsafe { &*lv2_descriptor(idx as u32) }
}

fn blob(board: &str) -> Vec<u8> {
    let b = artifact::Binding { machine: machine_field(board).unwrap(), acoustic_id: 1, unit: [0; artifact::UNIT_LEN] };
    artifact::encode(&Params::standard(48_000), &b).unwrap()
}

fn run_channels(
    h: *mut core::ffi::c_void,
    d: &Lv2Descriptor,
    x: &[Vec<f32>],
    block: usize,
    in_place: bool,
) -> (Vec<f32>, Vec<f32>, f32, f32) {
    let nch = x.len();
    let total = x[0].len();
    let mut bufs: Vec<Vec<f32>> = x.to_vec();
    let (mut out_l, mut out_r) = (vec![0.0f32; total], vec![0.0f32; total]);
    let (mut latency, mut health) = (-1.0f32, -1.0f32);
    unsafe {
        (d.activate.unwrap())(h);
        let mut at = 0;
        while at < total {
            let len = block.min(total - at);
            for (c, b) in bufs.iter_mut().enumerate() {
                (d.connect_port)(h, c as u32, b[at..].as_mut_ptr().cast());
            }
            let ol = if in_place { bufs[0][at..].as_mut_ptr() } else { out_l[at..].as_mut_ptr() };
            let or = if in_place { bufs[1][at..].as_mut_ptr() } else { out_r[at..].as_mut_ptr() };
            (d.connect_port)(h, nch as u32, ol.cast());
            (d.connect_port)(h, nch as u32 + 1, or.cast());
            (d.connect_port)(h, nch as u32 + 2, (&mut latency as *mut f32).cast());
            (d.connect_port)(h, nch as u32 + 3, (&mut health as *mut f32).cast());
            let before = allocs();
            (d.run)(h, len as u32);
            assert_eq!(allocs(), before, "spatial LV2 run allocated");
            if in_place {
                out_l[at..at + len].copy_from_slice(&bufs[0][at..at + len]);
                out_r[at..at + len].copy_from_slice(&bufs[1][at..at + len]);
            }
            at += len;
        }
    }
    (out_l, out_r, latency, health)
}

#[test]
fn matches_core_engine_across_block_sizes_and_in_place() {
    let n = 2048;
    let mut x: [Vec<f32>; CHANNELS] = std::array::from_fn(|_| vec![0.0; n]);
    x[CH_FL] = (0..n).map(|i| 0.25 * (i as f32 * 0.05).sin()).collect();
    x[CH_FR] = (0..n).map(|i| -0.2 * (i as f32 * 0.07).sin()).collect();
    x[CH_SL] = (0..n).map(|i| 0.3 * (i as f32 * 0.11).sin()).collect();
    let mut e = Engine::new(Params::standard(48_000)).unwrap();
    let (mut want_l, mut want_r) = (vec![0.0f32; n], vec![0.0f32; n]);
    let ins: [&[f32]; CHANNELS] = std::array::from_fn(|c| x[c].as_slice());
    e.process(&ins, &mut [&mut want_l[..], &mut want_r[..]], n);

    let d12 = spatial_descriptor(0);
    let d8 = spatial_descriptor(1);
    let b = blob("j000");
    for (block, in_place) in [(128usize, false), (77, true), (1024, false)] {
        let h = spatial::instantiate_offline(Some(&b), "j000", 48_000.0);
        let (gl, gr, latency, health) = run_channels(h, d12, &x, block, in_place);
        assert_eq!(health, 0.0);
        assert_eq!(latency, 0.0);
        assert_eq!(gl, want_l);
        assert_eq!(gr, want_r);
        unsafe { (d12.cleanup)(h) };

        let h8 = spatial::instantiate_offline_channels(Some(&b), "j000", 48_000.0, spatial::CHANNELS_8);
        let (gl8, gr8, latency8, health8) = run_channels(h8, d8, &x[..spatial::CHANNELS_8], block, in_place);
        assert_eq!(health8, 0.0);
        assert_eq!(latency8, 0.0);
        assert_eq!(gl8, want_l);
        assert_eq!(gr8, want_r);
        unsafe { (d8.cleanup)(h8) };
    }
}

#[test]
fn stereo_passthrough_on_8ch_variant_is_bit_exact() {
    let n = 1024;
    let mut x: Vec<Vec<f32>> = (0..spatial::CHANNELS_8).map(|_| vec![0.0; n]).collect();
    x[CH_FL] = (0..n).map(|i| 0.4 * (i as f32 * 0.03).sin()).collect();
    x[CH_FR] = (0..n).map(|i| -0.35 * (i as f32 * 0.09).cos()).collect();
    let d8 = spatial_descriptor(1);
    let b = blob("j000");
    let h8 = spatial::instantiate_offline_channels(Some(&b), "j000", 48_000.0, spatial::CHANNELS_8);
    let (gl, gr, latency, health) = run_channels(h8, d8, &x, 256, true);
    assert_eq!(health, 0.0);
    assert_eq!(latency, 0.0);
    assert_eq!(gl, x[CH_FL]);
    assert_eq!(gr, x[CH_FR]);
    unsafe { (d8.cleanup)(h8) };
}

#[test]
fn bad_board_rate_or_blob_produces_silence_and_health_one() {
    let n = 512;
    let mut x: [Vec<f32>; CHANNELS] = std::array::from_fn(|_| vec![0.0; n]);
    x[CH_FL].fill(0.5);
    x[CH_FR].fill(-0.5);
    let d12 = spatial_descriptor(0);
    let d8 = spatial_descriptor(1);
    let b = blob("j000");
    for (bytes, board, rate) in [
        (Some(b.clone()), "j001", 48_000.0),
        (Some(b.clone()), "j000", 44_100.0),
        (None, "j000", 48_000.0),
        (Some(b[..b.len() - 1].to_vec()), "j000", 48_000.0),
    ] {
        let h = spatial::instantiate_offline(bytes.as_deref(), board, rate);
        let (gl, gr, _, health) = run_channels(h, d12, &x, 256, false);
        assert_eq!(health, 1.0);
        assert!(gl.iter().all(|&v| v == 0.0));
        assert!(gr.iter().all(|&v| v == 0.0));
        unsafe { (d12.cleanup)(h) };

        let h8 = spatial::instantiate_offline_channels(bytes.as_deref(), board, rate, spatial::CHANNELS_8);
        let (gl8, gr8, _, health8) = run_channels(h8, d8, &x[..spatial::CHANNELS_8], 256, false);
        assert_eq!(health8, 1.0);
        assert!(gl8.iter().all(|&v| v == 0.0));
        assert!(gr8.iter().all(|&v| v == 0.0));
        unsafe { (d8.cleanup)(h8) };
    }
    assert!(spatial::instantiate_offline_channels(Some(&b), "j000", 48_000.0, 6).is_null());
}

#[test]
fn unloaded_spatial_clamps_short_output_buffers() {
    let mut sp = spatial::Spatial::load(None, "j000", 48_000.0);
    assert!(!sp.ready());
    let zeros = [0.0f32; 64];
    let ins: [&[f32]; CHANNELS] = [&zeros; CHANNELS];
    let mut o0 = [1.0f32; 16];
    let mut o1 = [1.0f32; 8];
    sp.process(&ins, &mut [&mut o0[..], &mut o1[..]], 64);
    assert!(o0.iter().all(|&v| v == 0.0));
    assert!(o1.iter().all(|&v| v == 0.0));
}
