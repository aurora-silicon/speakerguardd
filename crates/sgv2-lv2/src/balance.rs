// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! The speaker sink's left/right balance, in front of the voicing.
//!
//! The voicing takes one volume, but a sink has one per channel. PipeWire's
//! filter-graph writes channel volume `i` to volume control `i % n`, in
//! order, so with the voicing's volume as the only control the last channel
//! (a right one) set both sides: a balance to the left turned the speakers
//! down and, at its end, off, and a balance to the right did nothing.
//!
//! This stage takes a volume per side. The louder side is the voicing's
//! volume, and the other side's program is turned down by the difference,
//! which is what the same balance does on any other PipeWire sink. No sample
//! is ever raised, and with both sides alike every sample passes unchanged.
//!
//! Port order: two audio inputs, two audio outputs, `volume_l` and
//! `volume_r` (slider positions, `scale = cubic`; `volume_r` below 0, its
//! default, is the left's), then the control output `volume` for the
//! voicing's own `volume` port.
use crate::Lv2Descriptor;
use core::ffi::{c_char, c_void};

pub const URI: &str = "https://aurora-silicon.org/lv2/sgv2#balance\0";
/// A side's gain moves over at most this long, like the voicing's own ramps.
pub const RAMP_S: f64 = 0.020;

const PORTS: usize = 7;
const VOLUME_L: usize = 4;
const VOLUME_R: usize = 5;
const VOLUME: usize = 6;

struct Instance {
    ports: [*mut f32; PORTS],
    gain: [f32; 2],
    target: [f32; 2],
    /// Gain change per frame.
    step: f32,
    /// Until the first block with a volume a gain is installed, not ramped to.
    started: bool,
}

/// The voicing's volume and each side's gain for the two slider positions.
/// No gains while the sink is silent: a mute leaves the balance where it is.
/// A position that is not a number is passed on, and the voicing silences.
fn split(l: f32, r: f32) -> (f32, Option<[f32; 2]>) {
    if !l.is_finite() || !r.is_finite() {
        return (f32::NAN, None);
    }
    let l = l.clamp(0.0, 1.0);
    let r = if r < 0.0 { l } else { r.min(1.0) };
    let volume = l.max(r);
    // the slider is the cube root of the channel's linear volume
    let gain = |side: f32| (side / volume) * (side / volume) * (side / volume);
    (volume, (volume > 0.0).then(|| [gain(l), gain(r)]))
}

unsafe extern "C" fn instantiate(
    _: *const Lv2Descriptor,
    rate: f64,
    _: *const c_char,
    _: *const *const c_void,
) -> *mut c_void {
    let step = if rate.is_finite() && rate > 0.0 { (1.0 / (RAMP_S * rate)) as f32 } else { 1.0 };
    Box::into_raw(Box::new(Instance {
        ports: [core::ptr::null_mut(); PORTS],
        gain: [1.0; 2],
        target: [1.0; 2],
        step,
        started: false,
    }))
    .cast()
}

unsafe extern "C" fn connect_port(h: *mut c_void, port: u32, data: *mut c_void) {
    // SAFETY: LV2 passes the live handle returned by instantiate, or null.
    let Some(i) = (unsafe { h.cast::<Instance>().as_mut() }) else { return };
    if let Some(p) = i.ports.get_mut(port as usize) {
        *p = data.cast();
    }
}

unsafe extern "C" fn activate(h: *mut c_void) {
    // SAFETY: LV2 serializes activate/run for this live instance handle.
    if let Some(i) = unsafe { h.cast::<Instance>().as_mut() } {
        i.started = false;
    }
}

unsafe extern "C" fn run(h: *mut c_void, frames: u32) {
    // SAFETY: LV2 passes the live handle returned by instantiate, or null.
    let Some(i) = (unsafe { h.cast::<Instance>().as_mut() }) else { return };
    let frames = frames as usize;
    let complete = i.ports.iter().all(|p| !p.is_null());
    let (volume, gains) = if complete {
        // SAFETY: complete checked both control inputs; each holds one f32.
        unsafe { split(*i.ports[VOLUME_L], *i.ports[VOLUME_R]) }
    } else {
        (0.0, None)
    };
    if !i.ports[VOLUME].is_null() {
        // SAFETY: a connected control output points to one writable f32.
        unsafe { *i.ports[VOLUME] = volume };
    }
    if !complete {
        for &p in &i.ports[2..4] {
            if !p.is_null() {
                // SAFETY: a connected audio port covers the host callback length.
                unsafe { core::slice::from_raw_parts_mut(p, frames) }.fill(0.0);
            }
        }
        return;
    }
    if let Some(g) = gains {
        i.target = g;
        if !i.started && frames > 0 {
            i.gain = g;
            i.started = true;
        }
    }
    for k in 0..frames {
        // Both inputs before either output: LV2 permits in-place ports.
        // SAFETY: complete checked the audio ports; each covers `frames` samples.
        let x = unsafe { [*i.ports[0].add(k), *i.ports[1].add(k)] };
        for (c, x) in x.into_iter().enumerate() {
            let (g, t) = (i.gain[c], i.target[c]);
            i.gain[c] = if g < t { (g + i.step).min(t) } else { (g - i.step).max(t) };
            // SAFETY: as above.
            unsafe { *i.ports[2 + c].add(k) = x * i.gain[c] };
        }
    }
}

unsafe extern "C" fn cleanup(h: *mut c_void) {
    // SAFETY: LV2 returns the unique Box pointer once, after its final run.
    if !h.is_null() {
        drop(unsafe { Box::from_raw(h.cast::<Instance>()) });
    }
}

unsafe extern "C" fn extension_data(_: *const c_char) -> *const c_void {
    core::ptr::null()
}

static DESCRIPTOR: Lv2Descriptor = Lv2Descriptor {
    uri: URI.as_ptr().cast(),
    instantiate,
    connect_port,
    activate: Some(activate),
    run,
    deactivate: None,
    cleanup,
    extension_data,
};

pub fn descriptor(index: usize) -> *const Lv2Descriptor {
    if index == 0 {
        &DESCRIPTOR
    } else {
        core::ptr::null()
    }
}
