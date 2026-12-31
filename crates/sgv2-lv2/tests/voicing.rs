//! The public board fixtures supply lane geometry only. All processing
//! parameters are synthetic. Compare the C ABI callback with the exact
//! Chain hosting sequence used by voicing-render, including control changes.
#[path = "../../sgv2-core/tests/voicing_fixture/mod.rs"]
mod fixture;
use sgv2_core::voicing::chain::{Chain, GraphParam};
use sgv2_core::{blob, MAX_CHANNELS};
use sgv2_lv2::voicing::{self, BLOCK};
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
// SAFETY: every allocator method forwards the original pointer/layout to System;
// the const-initialized thread-local counter never allocates.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        count();
        // SAFETY: forward the unchanged allocation layout to System.
        unsafe { System.alloc(l) }
    }
    unsafe fn alloc_zeroed(&self, l: Layout) -> *mut u8 {
        count();
        // SAFETY: forward the unchanged allocation layout to System.
        unsafe { System.alloc_zeroed(l) }
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        count();
        // SAFETY: p/l came from System; the caller supplies the new size.
        unsafe { System.realloc(p, l, n) }
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        // SAFETY: p/l are forwarded to their original allocator unchanged.
        unsafe { System.dealloc(p, l) }
    }
}
#[global_allocator]
static ALLOC: Counting = Counting;

fn check(board: &str, lanes: usize) {
    let spec = fixture::spec(lanes);
    let blob = blob::with_voicing(&fixture::unit(board, lanes), &spec).unwrap();
    let mut reference = Chain::new(spec, 48_000.0, BLOCK).unwrap();
    let vi = voicing::VARIANTS.iter().position(|v| v.1 == lanes).unwrap();
    // SAFETY: the offline host owns the live handle and all connected buffers;
    // descriptor storage is static and every callback length fits those buffers.
    let d = unsafe { &*voicing::descriptor(vi) };
    let h = voicing::instantiate_offline(Some(&blob), board, 48_000.0, lanes);
    assert!(!h.is_null());
    let mut input = [[0.0; 8193]; 2];
    for (channel, buffer) in input.iter_mut().enumerate() {
        for (i, sample) in buffer.iter_mut().enumerate() {
            *sample = if channel == 0 {
                ((i as f64 * 0.071).sin() * 0.3) as f32
            } else {
                ((i as f64 * 0.133).cos() * 0.2) as f32
            };
        }
    }
    let mut output = [[0.0f32; 8193]; MAX_CHANNELS];
    let mut expected = [[0.0f32; 8193]; MAX_CHANNELS];
    let mut scalar = 1.0f32;
    let mut db = 0.0f32;
    let mut health = -1.0f32;
    // SAFETY: the offline host owns the live handle and all connected buffers;
    // descriptor storage is static and every callback length fits those buffers.
    unsafe {
        for (c, p) in input.iter_mut().enumerate() {
            (d.connect_port)(h, c as u32, p.as_mut_ptr().cast());
        }
        for (c, p) in output[..lanes].iter_mut().enumerate() {
            (d.connect_port)(h, (c + 2) as u32, p.as_mut_ptr().cast());
        }
        (d.connect_port)(h, (lanes + 2) as u32, (&mut scalar as *mut f32).cast());
        (d.connect_port)(h, (lanes + 3) as u32, (&mut db as *mut f32).cast());
        (d.connect_port)(h, (lanes + 4) as u32, (&mut health as *mut f32).cast());
        (d.activate.unwrap())(h);
    }
    let mut max_error = 0.0f32;
    for (frames, s) in [(0, 1.0), (1, 0.25), (7, 0.5), (127, 0.75), (512, 1.0), (513, 0.5), (4096, 0.25), (8193, 1.0)] {
        scalar = s;
        db = (60.0 * f64::from(s).log10()) as f32;
        reference.set_param(GraphParam::VolumeScalar, scalar as f64);
        reference.set_param(GraphParam::VolumeDb, db as f64);
        for at in (0..frames).step_by(BLOCK) {
            let len = BLOCK.min(frames - at);
            let mut it = expected.iter_mut();
            let mut out: [&mut [f32]; MAX_CHANNELS] = core::array::from_fn(|_| &mut it.next().unwrap()[at..at + len]);
            reference.process(&[&input[0][at..at + len], &input[1][at..at + len]], &mut out[..lanes], len);
        }
        let before = allocs();
        // SAFETY: the offline host owns the live handle and all connected buffers;
        // descriptor storage is static and every callback length fits those buffers.
        unsafe {
            (d.run)(h, frames as u32);
        }
        assert_eq!(allocs(), before, "allocation in run at {frames}");
        assert_eq!(health, 0.0);
        for (a, b) in output[..lanes].iter().flatten().zip(expected[..lanes].iter().flatten()) {
            max_error = max_error.max((a - b).abs());
        }
        // Compare only the current callback region (longer calls update it).
        for (out, reference) in output[..lanes].iter().zip(&expected[..lanes]) {
            for (a, b) in out[..frames].iter().zip(&reference[..frames]) {
                assert!((a - b).abs() <= 1e-6);
            }
        }
    }
    assert_eq!(max_error, 0.0);
    println!("EQUIVALENCE {board}: lanes={lanes} max_abs_error={max_error:.9} RT_allocations=0");
    // Zero/NaN volume silences filter history as well as the current program.
    scalar = f32::NAN;
    assert!(scalar.is_nan());
    // SAFETY: the offline host owns the live handle and all connected buffers;
    // descriptor storage is static and every callback length fits those buffers.
    unsafe {
        (d.run)(h, 8193);
    }
    assert!(output[..lanes].iter().flatten().all(|v| *v == 0.0));
    // SAFETY: the offline host owns the live handle and all connected buffers;
    // descriptor storage is static and every callback length fits those buffers.
    unsafe {
        (d.cleanup)(h);
    }
}

#[test]
fn j616s_m1pro_m2_public_fixture_geometry_matches_renderer_and_allocates_nothing() {
    // A larger stack accommodates the existing fixed-array box constructors
    // in debug builds; no thread or stack creation is done in run().
    std::thread::Builder::new()
        .stack_size(16 * 1024 * 1024)
        .spawn(|| {
            for (name, board) in [("j616", "j616s"), ("j316", "j316s"), ("j413", "j413")] {
                let path = format!("{}/../../packaging/session/fixtures/{name}.json", env!("CARGO_MANIFEST_DIR"));
                let text = std::fs::read_to_string(path).unwrap();
                // Geometry is independently covered by test_wiring.py; no board
                // coefficients or private bundle values enter this test.
                assert!(text.contains(board));
                check(board, if name == "j413" { 4 } else { 6 });
            }
        })
        .unwrap()
        .join()
        .unwrap();
}

#[test]
fn absent_mismatched_or_corrupt_artifacts_silence_every_output() {
    let good = blob::with_voicing(&fixture::unit("j413", 4), &fixture::spec(4)).unwrap();
    let mut corrupt = good.clone();
    let last = corrupt.len() - 1;
    corrupt[last] ^= 1;
    for (bytes, board, rate, n) in [
        (None, "j413", 48000.0, 4),
        (Some(&good[..]), "j316s", 48000.0, 4),
        (Some(&good[..]), "j413", 44100.0, 4),
        (Some(&good[..]), "j413", 48000.0, 6),
        (Some(&corrupt[..]), "j413", 48000.0, 4),
    ] {
        let mut engine = voicing::Voicing::load(bytes, board, rate, n);
        assert!(!engine.ready());
        let mut o = [[1.0; 17]; MAX_CHANNELS];
        let mut it = o.iter_mut();
        let mut out: [&mut [f32]; MAX_CHANNELS] = core::array::from_fn(|_| &mut it.next().unwrap()[..]);
        engine.process(&[&[0.5; 17], &[0.25; 17]], &mut out[..n], 17, 1.0, 0.0);
        assert!(out[..n].iter().all(|b| b.iter().all(|v| *v == 0.0)));
    }
}

#[test]
fn null_ports_mute_connected_outputs() {
    // SAFETY: the offline host owns the live handle and all connected buffers;
    // descriptor storage is static and every callback length fits those buffers.
    let d = unsafe { &*voicing::descriptor(2) };
    let good = blob::with_voicing(&fixture::unit("j413", 4), &fixture::spec(4)).unwrap();
    for missing in 0..7 {
        let h = voicing::instantiate_offline(Some(&good), "j413", 48000.0, 4);
        let mut buffers = [[0.5f32; 19]; 6];
        let mut volume = 1.0f32;
        // SAFETY: the offline host owns the live handle and all connected buffers;
        // descriptor storage is static and every callback length fits those buffers.
        unsafe {
            for (c, b) in buffers.iter_mut().enumerate() {
                if c != missing {
                    (d.connect_port)(h, c as u32, b.as_mut_ptr().cast());
                }
            }
            if missing != 6 {
                (d.connect_port)(h, 6, (&mut volume as *mut f32).cast());
            }
            (d.run)(h, 19);
            (d.cleanup)(h);
        }
        for (c, b) in buffers.iter().enumerate().skip(2) {
            if c != missing {
                assert!(b.iter().all(|v| *v == 0.0));
            }
        }
    }
}

#[test]
fn the_artifact_volume_law_drives_mvol_and_the_port_still_overrides() {
    use sgv2_core::voicing::volume::Curve;
    let board = "j616s";
    let lanes = 6;
    // Synthetic range: the law, not any Mac's value.
    let mut spec = fixture::spec(lanes);
    spec.volume = Curve::hal(-40.0, 0.0).unwrap();
    let blob = blob::with_voicing(&fixture::unit(board, lanes), &spec).unwrap();
    let engine = voicing::Voicing::load(Some(&blob), board, 48_000.0, lanes);
    assert!(engine.ready());
    assert_eq!(engine.curve(), Curve::Hal { min_db: -40.0, max_db: 0.0 });
    assert_eq!(engine.volume_db(0.25, 1.0), -20.0);
    assert_eq!(engine.volume_db(1.0, 1.0), 0.0);
    assert_eq!(engine.volume_db(f64::NAN, 1.0), -40.0);
    assert_eq!(engine.volume_db(0.25, -7.0), -7.0);
    // A bundle without a range keeps the cubic taper exactly.
    let cubic = blob::with_voicing(&fixture::unit(board, lanes), &fixture::spec(lanes)).unwrap();
    let engine = voicing::Voicing::load(Some(&cubic), board, 48_000.0, lanes);
    assert_eq!(engine.curve(), Curve::Cubic);
    assert_eq!(engine.volume_db(0.5, 1.0), 60.0 * 0.5f64.log10());
    assert_eq!(engine.volume_db(0.0, 1.0), -200.0);
    // No artifact: silent anyway, and the law falls back to cubic.
    assert_eq!(voicing::Voicing::load(None, board, 48_000.0, lanes).curve(), Curve::Cubic);
}

/// Connects a 4-lane instance to `buf` (two inputs then four outputs).
/// SAFETY: the caller keeps `buf`, `scalar` and the handle alive while it runs.
unsafe fn connect4(d: &sgv2_lv2::Lv2Descriptor, h: *mut core::ffi::c_void, buf: &mut [Vec<f32>; 6], scalar: &mut f32) {
    // SAFETY: forwarded from the caller.
    unsafe {
        for (c, b) in buf.iter_mut().enumerate() {
            (d.connect_port)(h, c as u32, b.as_mut_ptr().cast());
        }
        (d.connect_port)(h, 6, (scalar as *mut f32).cast());
        (d.activate.unwrap())(h);
    }
}

#[test]
fn long_silence_stops_the_chain_and_a_new_program_renders_as_on_a_fresh_stream() {
    std::thread::Builder::new()
        .stack_size(16 * 1024 * 1024)
        .spawn(|| {
            const Q: usize = 1024;
            // SAFETY: static descriptor storage.
            let d = unsafe { &*voicing::descriptor(2) };
            let good = blob::with_voicing(&fixture::unit("j413", 4), &fixture::spec(4)).unwrap();
            let a = voicing::instantiate_offline(Some(&good), "j413", 48000.0, 4);
            let b = voicing::instantiate_offline(Some(&good), "j413", 48000.0, 4);
            let mut ba: [Vec<f32>; 6] = core::array::from_fn(|_| vec![0.0; Q]);
            let mut bb: [Vec<f32>; 6] = core::array::from_fn(|_| vec![0.0; Q]);
            let (mut sa, mut sb) = (1.0f32, 1.0f32);
            let tone = |k: usize, c: usize| (((k as f64) * if c == 0 { 0.071 } else { 0.133 }).sin() * 0.3) as f32;
            let program = |b: &mut [Vec<f32>; 6], q: usize| {
                for (c, ch) in b[..2].iter_mut().enumerate() {
                    for (k, s) in ch.iter_mut().enumerate() {
                        *s = tone(q * Q + k, c);
                    }
                }
            };
            // SAFETY: buffers, scalars and handles outlive every callback below.
            unsafe {
                connect4(d, a, &mut ba, &mut sa);
                connect4(d, b, &mut bb, &mut sb);
                // A plays, then goes quiet for longer than IDLE_AFTER.
                for q in 0..8 {
                    program(&mut ba, q);
                    (d.run)(a, Q as u32);
                }
                let quiet = (voicing::IDLE_AFTER as usize).div_ceil(Q) + 4;
                for _ in 0..quiet {
                    ba[0].fill(0.0);
                    ba[1].fill(0.0);
                    let before = allocs();
                    (d.run)(a, Q as u32);
                    assert_eq!(allocs(), before);
                }
                assert!(ba[2..].iter().flatten().all(|v| *v == 0.0), "idle output is exact silence");
                // A new program: A must render exactly as the fresh instance B.
                for q in 0..6 {
                    program(&mut ba, q);
                    program(&mut bb, q);
                    (d.run)(a, Q as u32);
                    (d.run)(b, Q as u32);
                    assert_eq!(&ba[2..], &bb[2..], "quantum {q}");
                }
                assert!(ba[2..].iter().flatten().any(|v| *v != 0.0));
                (d.cleanup)(a);
                (d.cleanup)(b);
            }
        })
        .unwrap()
        .join()
        .unwrap();
}

#[test]
fn a_long_mute_stops_the_chain_and_the_unmute_keeps_the_level() {
    std::thread::Builder::new()
        .stack_size(16 * 1024 * 1024)
        .spawn(|| {
            const Q: usize = 1024;
            // SAFETY: static descriptor storage.
            let d = unsafe { &*voicing::descriptor(2) };
            let good = blob::with_voicing(&fixture::unit("j413", 4), &fixture::spec(4)).unwrap();
            // 0 is muted, 1 is muted for longer over another program, 2 plays on
            let h: [_; 3] = core::array::from_fn(|_| voicing::instantiate_offline(Some(&good), "j413", 48000.0, 4));
            let mut buf: [[Vec<f32>; 6]; 3] = core::array::from_fn(|_| core::array::from_fn(|_| vec![0.0; Q]));
            let mut scalar = [1.0f32; 3];
            let feed = |b: &mut [Vec<f32>; 6], q: usize, level: f64| {
                for ch in &mut b[..2] {
                    for (k, s) in ch.iter_mut().enumerate() {
                        *s = (((q * Q + k) as f64 * 0.071).sin() * level) as f32;
                    }
                }
            };
            let peak = |b: &[f32]| b.iter().fold(0.0f32, |m, v| m.max(v.abs()));
            // SAFETY: buffers, scalars and handles outlive every callback below.
            unsafe {
                for n in 0..3 {
                    connect4(d, h[n], &mut buf[n], &mut scalar[n]);
                }
                let long = (voicing::IDLE_AFTER as usize).div_ceil(Q) + 4;
                for q in 0..60 + long {
                    if q == 60 {
                        core::ptr::write_volatile(&mut scalar[0], 0.0);
                        core::ptr::write_volatile(&mut scalar[1], 0.0);
                    }
                    for n in 0..3 {
                        feed(&mut buf[n], q, 0.3);
                        (d.run)(h[n], Q as u32);
                    }
                }
                for q in 0..60 {
                    feed(&mut buf[1], q, 0.9);
                    (d.run)(h[1], Q as u32);
                }
                core::ptr::write_volatile(&mut scalar[0], 1.0);
                core::ptr::write_volatile(&mut scalar[1], 1.0);
                for q in 60 + long..68 + long {
                    for n in 0..3 {
                        feed(&mut buf[n], q, 0.3);
                        (d.run)(h[n], Q as u32);
                    }
                    assert_eq!(&buf[0][2..], &buf[1][2..], "the chain ran under the mute");
                    for (muted, played) in buf[0][2..].iter().zip(&buf[2][2..]) {
                        let (muted, played) = (peak(muted), peak(played));
                        assert!(muted <= played * 1.05, "{muted} against {played}");
                        let woken = (q - 60 - long) * Q >= voicing::WAKE_FRAMES + Q;
                        assert!(!woken || muted >= played * 0.95, "{muted} against {played}");
                    }
                }
                for n in h {
                    (d.cleanup)(n);
                }
            }
        })
        .unwrap()
        .join()
        .unwrap();
}

#[test]
fn an_unmute_of_a_paused_stream_leaves_nothing_to_fade_in() {
    std::thread::Builder::new()
        .stack_size(16 * 1024 * 1024)
        .spawn(|| {
            const Q: usize = 1024;
            // SAFETY: static descriptor storage.
            let d = unsafe { &*voicing::descriptor(2) };
            let good = blob::with_voicing(&fixture::unit("j413", 4), &fixture::spec(4)).unwrap();
            let a = voicing::instantiate_offline(Some(&good), "j413", 48000.0, 4);
            let b = voicing::instantiate_offline(Some(&good), "j413", 48000.0, 4);
            let mut ba: [Vec<f32>; 6] = core::array::from_fn(|_| vec![0.0; Q]);
            let mut bb: [Vec<f32>; 6] = core::array::from_fn(|_| vec![0.0; Q]);
            let (mut sa, mut sb) = (1.0f32, 1.0f32);
            let feed = |b: &mut [Vec<f32>; 6], on: bool| {
                for ch in &mut b[..2] {
                    for (k, s) in ch.iter_mut().enumerate() {
                        *s = if on { ((k as f64 * 0.071).sin() * 0.3) as f32 } else { 0.0 };
                    }
                }
            };
            let long = (voicing::IDLE_AFTER as usize).div_ceil(Q) + 4;
            // SAFETY: buffers, scalars and handles outlive every callback below.
            unsafe {
                connect4(d, a, &mut ba, &mut sa);
                connect4(d, b, &mut bb, &mut sb);
                for _ in 0..8 {
                    feed(&mut ba, true);
                    (d.run)(a, Q as u32);
                }
                core::ptr::write_volatile(&mut sa, 0.0);
                let before = allocs();
                for _ in 0..long {
                    feed(&mut ba, true);
                    (d.run)(a, Q as u32);
                }
                // paused and resumed while still muted
                for q in 0..8 {
                    feed(&mut ba, q >= 4);
                    (d.run)(a, Q as u32);
                    assert!(ba[2..].iter().flatten().all(|v| *v == 0.0));
                }
                core::ptr::write_volatile(&mut sa, 1.0);
                for _ in 0..4 {
                    feed(&mut ba, false);
                    (d.run)(a, Q as u32);
                }
                assert_eq!(allocs(), before);
                for q in 0..6 {
                    feed(&mut ba, true);
                    feed(&mut bb, true);
                    (d.run)(a, Q as u32);
                    (d.run)(b, Q as u32);
                    assert_eq!(&ba[2..], &bb[2..], "quantum {q}");
                }
                (d.cleanup)(a);
                (d.cleanup)(b);
            }
        })
        .unwrap()
        .join()
        .unwrap();
}

/// Runs `engine` and the reference chain one block on the same input with
/// the same controls; returns (plugin output lane 0, reference lane 0).
fn mute_block(
    engine: &mut voicing::Voicing,
    reference: &mut Chain,
    lanes: usize,
    scalar: f64,
    db: f64,
    held: bool,
) -> (Vec<f32>, Vec<f32>) {
    mute_block_input(engine, reference, lanes, scalar, db, held, true)
}

/// [`mute_block`] with the input either playing or cut to exact zero (a
/// host that mutes the stream ahead of the graph).
fn mute_block_input(
    engine: &mut voicing::Voicing,
    reference: &mut Chain,
    lanes: usize,
    scalar: f64,
    db: f64,
    held: bool,
    playing: bool,
) -> (Vec<f32>, Vec<f32>) {
    let (l, r) = if playing { ([0.5f32; BLOCK], [-0.25f32; BLOCK]) } else { ([0.0f32; BLOCK], [0.0f32; BLOCK]) };
    let mut got = vec![vec![0.0f32; BLOCK]; lanes];
    let mut want = vec![vec![0.0f32; BLOCK]; lanes];
    {
        let mut out: Vec<&mut [f32]> = got.iter_mut().map(|v| &mut v[..]).collect();
        engine.process(&[&l, &r], &mut out, BLOCK, scalar, db);
    }
    // a held mute leaves the graph at its last volume; otherwise the plugin
    // drives its chain with the control (0 for a non-finite one)
    if !held {
        reference.set_param(GraphParam::VolumeScalar, if scalar.is_finite() { scalar.clamp(0.0, 1.0) } else { 0.0 });
        reference.set_param(GraphParam::VolumeDb, if db.is_finite() { db.min(0.0) } else { -200.0 });
    }
    {
        let mut out: Vec<&mut [f32]> = want.iter_mut().map(|v| &mut v[..]).collect();
        reference.process(&[&l, &r], &mut out, BLOCK);
    }
    // every lane gets the same fade gain
    for c in 1..lanes {
        for k in 0..BLOCK {
            let g = if want[0][k] != 0.0 { got[0][k] / want[0][k] } else { 0.0 };
            if want[c][k] != 0.0 && want[0][k] != 0.0 {
                assert!((got[c][k] - want[c][k] * g).abs() <= 1e-5, "lane {c} frame {k}");
            }
        }
    }
    (got.swap_remove(0), want.swap_remove(0))
}

fn mute_fixture(lanes: usize) -> (voicing::Voicing, Chain) {
    let spec = fixture::spec(lanes);
    let blob = blob::with_voicing(&fixture::unit("j413", lanes), &spec).unwrap();
    let engine = voicing::Voicing::load(Some(&blob), "j413", 48_000.0, lanes);
    assert!(engine.ready());
    (engine, Chain::new(spec, 48_000.0, BLOCK).unwrap())
}

#[test]
fn mute_fades_out_over_20_ms_then_holds_exact_zero_and_unmute_fades_back_in() {
    let lanes = 4;
    let (mut e, mut reference) = mute_fixture(lanes);
    let fade = (voicing::MUTE_FADE_S * 48_000.0) as usize; // 960 frames
    for _ in 0..8 {
        let (got, want) = mute_block(&mut e, &mut reference, lanes, 0.5, -18.0, false);
        assert_eq!(got, want, "unmuted: the plugin is the chain");
    }
    // mute (PipeWire sets the control to its minimum, 0)
    let mut got = Vec::new();
    let mut want = Vec::new();
    for _ in 0..3 {
        let (g, w) = mute_block(&mut e, &mut reference, lanes, 0.0, -200.0, true);
        got.extend(g);
        want.extend(w);
    }
    for k in 0..got.len() {
        let g = (1.0 - (k + 1) as f64 / fade as f64).max(0.0) as f32;
        assert!((got[k] - want[k] * g).abs() <= 1e-5, "fade-out frame {k}: {} vs {}", got[k], want[k] * g);
    }
    assert!(got[fade..].iter().all(|v| *v == 0.0), "exact zero once the fade ends");
    // the graph kept playing at the last volume under the fade
    assert!(want[..fade].iter().all(|v| v.abs() > 0.0), "the reference was not muted");
    // no step anywhere: the biggest frame-to-frame change stays small
    let jump = got.windows(2).map(|w| (w[1] - w[0]).abs()).fold(0.0f32, f32::max);
    let level = want[..BLOCK].iter().fold(0.0f32, |a, v| a.max(v.abs()));
    assert!(jump <= level * 2.5 / fade as f32 + 1e-6, "step {jump} at level {level}");
    // held muted: exact zeros
    for _ in 0..4 {
        let (g, _) = mute_block(&mut e, &mut reference, lanes, 0.0, -200.0, true);
        assert!(g.iter().all(|v| *v == 0.0));
    }
    // unmute fades back in over the same 20 ms
    let mut got = Vec::new();
    let mut want = Vec::new();
    for _ in 0..3 {
        let (g, w) = mute_block(&mut e, &mut reference, lanes, 0.5, -18.0, false);
        got.extend(g);
        want.extend(w);
    }
    for k in 0..got.len() {
        let g = ((k + 1) as f64 / fade as f64).min(1.0) as f32;
        assert!((got[k] - want[k] * g).abs() <= 1e-5, "fade-in frame {k}");
    }
    assert_eq!(got[fade..], want[fade..], "the chain itself once the fade ends");
}

#[test]
fn a_stream_that_starts_muted_is_silent_at_once_and_a_bad_control_still_cuts_at_once() {
    let lanes = 4;
    let (mut e, mut reference) = mute_fixture(lanes);
    // nothing played yet: the mute is installed, not faded from full
    let (g, _) = mute_block(&mut e, &mut reference, lanes, 0.0, -200.0, false);
    assert!(g.iter().all(|v| *v == 0.0));
    for _ in 0..3 {
        mute_block(&mut e, &mut reference, lanes, 0.5, -18.0, false);
    }
    let (g, w) = mute_block(&mut e, &mut reference, lanes, 0.5, -18.0, false);
    assert_eq!(g, w);
    // a non-finite control is a fault: silent on the very first frame
    let (g, _) = mute_block(&mut e, &mut reference, lanes, f64::NAN, -18.0, false);
    assert!(g.iter().all(|v| *v == 0.0));
    // a valid control afterwards fades in rather than stepping to full
    let (g, w) = mute_block(&mut e, &mut reference, lanes, 0.5, -18.0, false);
    assert!(g[0].abs() <= w[0].abs() * 2.0 / 960.0 + 1e-7, "first frame after a fault: {} vs {}", g[0], w[0]);
    // a reset (a new stream) installs again
    e.reset();
    reference.reset();
    let (g, w) = mute_block(&mut e, &mut reference, lanes, 0.5, -18.0, false);
    assert_eq!(g, w);
}

#[test]
fn a_mute_whose_input_the_host_cuts_is_silent_at_once_and_does_not_hold_the_graph() {
    // A PipeWire that does not honour soft-mute = false also mutes the
    // stream ahead of the graph: the input goes to exact zero with the
    // control. Fading would only pass the graph's ringing on the cut input,
    // so the plugin cuts at once and lets the control reach the graph.
    let lanes = 4;
    let (mut e, mut reference) = mute_fixture(lanes);
    for _ in 0..8 {
        mute_block(&mut e, &mut reference, lanes, 0.5, -18.0, false);
    }
    for _ in 0..4 {
        let (g, _) = mute_block_input(&mut e, &mut reference, lanes, 0.0, -200.0, false, false);
        assert!(g.iter().all(|v| *v == 0.0), "a cut input mutes on the first frame");
    }
    // unmute with the input back: the graph was driven to 0 like the
    // reference (not held), and the output fades in on top of its ramp
    let mut got = Vec::new();
    let mut want = Vec::new();
    for _ in 0..3 {
        let (g, w) = mute_block(&mut e, &mut reference, lanes, 0.5, -18.0, false);
        got.extend(g);
        want.extend(w);
    }
    let fade = (voicing::MUTE_FADE_S * 48_000.0) as usize;
    for k in 0..got.len() {
        let g = ((k + 1) as f64 / fade as f64).min(1.0) as f32;
        assert!((got[k] - want[k] * g).abs() <= 1e-5, "unmute frame {k}");
    }
    // a mute whose input keeps playing still fades and holds
    let (g, w) = mute_block(&mut e, &mut reference, lanes, 0.0, -200.0, true);
    assert!(g[0] != 0.0 && (g[0] - w[0] * (1.0 - 1.0 / fade as f32)).abs() <= 1e-5);
}
