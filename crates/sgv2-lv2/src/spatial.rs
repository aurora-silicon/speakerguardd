// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! Built-in speaker spatial audio LV2 plugins (`sgv2_core::spatial`):
//! `spatial-12ch` (12 audio inputs: `FL FR FC LFE RL RR SL SR TFL TFR TRL TRR`)
//! and `spatial-8ch` (8 audio inputs: `FL FR FC LFE RL RR SL SR`, height bed
//! zeroed), 2 audio outputs (`FL FR`), latency control out (`lv2:reportsLatency`),
//! health control out (0: running valid bound blob, 1: missing/invalid blob or
//! unconnected ports -> silence).
//!
//! Reads `$SGV2_SPATIAL_PARAMS`, else `/run/speakerguardd/spatial.bin`.
//! `instantiate` validates board and sample rate; `run` is strictly real-time.

use crate::Lv2Descriptor;
use core::ffi::{c_char, c_void};
use sgv2_core::spatial::{artifact, Engine, CHANNELS};

pub const CHANNELS_8: usize = 8;
pub const VARIANTS: &[(&str, usize)] = &[
    ("https://aurora-silicon.org/lv2/sgv2#spatial-12ch\0", CHANNELS),
    ("https://aurora-silicon.org/lv2/sgv2#spatial-8ch\0", CHANNELS_8),
];
pub const DEFAULT_PATH: &str = "/run/speakerguardd/spatial.bin";
pub const BLOCK: usize = 512;

/// Loaded spatial engine, or none (fail-closed silence).
pub struct Spatial {
    engine: Option<Engine>,
}

impl Spatial {
    pub fn load(bytes: Option<&[u8]>, board: &str, rate: f64) -> Self {
        let engine = (|| {
            let (h, p) = artifact::decode(bytes?).ok()?;
            if h.binding.machine() != Some(board) || f64::from(h.sample_rate) != rate || h.channels as usize != CHANNELS
            {
                return None;
            }
            Engine::new(p)
        })();
        Self { engine }
    }
    pub fn ready(&self) -> bool {
        self.engine.is_some()
    }
    pub fn latency(&self) -> usize {
        self.engine.as_ref().map_or(0, Engine::latency)
    }
    pub fn reset(&mut self) {
        if let Some(e) = &mut self.engine {
            e.reset();
        }
    }
    pub fn process(&mut self, inputs: &[&[f32]; CHANNELS], output: &mut [&mut [f32]; 2], frames: usize) {
        match &mut self.engine {
            Some(e) => e.process(inputs, output, frames),
            None => {
                for o in output.iter_mut() {
                    let n = frames.min(o.len());
                    o[..n].fill(0.0);
                }
            }
        }
    }
}

struct Instance {
    spatial: Spatial,
    in_channels: usize,
    ports: [*mut f32; CHANNELS + 4],
    input: [[f32; BLOCK]; CHANNELS],
    output: [[f32; BLOCK]; 2],
}

fn live_board() -> Option<String> {
    let b = std::fs::read("/proc/device-tree/compatible").ok()?;
    let first = b.split(|&x| x == 0).next()?;
    std::str::from_utf8(first).ok()?.strip_prefix("apple,").map(str::to_owned)
}

unsafe extern "C" fn instantiate(
    d: *const Lv2Descriptor,
    rate: f64,
    _: *const c_char,
    _: *const *const c_void,
) -> *mut c_void {
    let Some(idx) = DESCRIPTORS.iter().position(|x| core::ptr::eq(d, x)) else {
        return core::ptr::null_mut();
    };
    let in_channels = VARIANTS[idx].1;
    let path = std::env::var("SGV2_SPATIAL_PARAMS").unwrap_or_else(|_| DEFAULT_PATH.into());
    let bytes = std::fs::read(path).ok();
    instantiate_offline_channels(bytes.as_deref(), &live_board().unwrap_or_default(), rate, in_channels)
}

/// Offline ABI constructor with explicit board identity (12-channel variant).
pub fn instantiate_offline(bytes: Option<&[u8]>, board: &str, rate: f64) -> *mut c_void {
    instantiate_offline_channels(bytes, board, rate, CHANNELS)
}

/// Offline ABI constructor with explicit board identity and input channel count.
pub fn instantiate_offline_channels(bytes: Option<&[u8]>, board: &str, rate: f64, in_channels: usize) -> *mut c_void {
    if in_channels != CHANNELS && in_channels != CHANNELS_8 {
        return core::ptr::null_mut();
    }
    Box::into_raw(Box::new(Instance {
        spatial: Spatial::load(bytes, board, rate),
        in_channels,
        ports: [core::ptr::null_mut(); CHANNELS + 4],
        input: [[0.0; BLOCK]; CHANNELS],
        output: [[0.0; BLOCK]; 2],
    }))
    .cast()
}

unsafe extern "C" fn connect_port(h: *mut c_void, port: u32, data: *mut c_void) {
    // SAFETY: LV2 passes the live handle returned by instantiate, or null.
    let Some(i) = (unsafe { h.cast::<Instance>().as_mut() }) else { return };
    if let Some(p) = i.ports[..i.in_channels + 4].get_mut(port as usize) {
        *p = data.cast();
    }
}

unsafe extern "C" fn activate(h: *mut c_void) {
    // SAFETY: LV2 serializes activate/run for this live handle.
    if let Some(i) = unsafe { h.cast::<Instance>().as_mut() } {
        i.spatial.reset();
    }
}

unsafe extern "C" fn run(h: *mut c_void, frames: u32) {
    // SAFETY: LV2 passes the live handle returned by instantiate, or null.
    let Some(i) = (unsafe { h.cast::<Instance>().as_mut() }) else { return };
    let n = i.in_channels;
    let frames = frames as usize;
    let complete = i.ports[..n + 2].iter().all(|p| !p.is_null());
    // SAFETY: connected control outputs point to one writable f32.
    unsafe {
        if !i.ports[n + 2].is_null() {
            *i.ports[n + 2] = i.spatial.latency() as f32;
        }
        if !i.ports[n + 3].is_null() {
            *i.ports[n + 3] = if i.spatial.ready() && complete { 0.0 } else { 1.0 };
        }
    }
    if !complete {
        for &p in &i.ports[n..n + 2] {
            if !p.is_null() {
                // SAFETY: connected audio output covers `frames` samples.
                unsafe { core::slice::from_raw_parts_mut(p, frames) }.fill(0.0);
            }
        }
        return;
    }
    for at in (0..frames).step_by(BLOCK) {
        let len = BLOCK.min(frames - at);
        for (c, dst) in i.input[..n].iter_mut().enumerate() {
            // Copy before writing outputs: LV2 permits in-place buffers.
            // SAFETY: connected audio inputs cover `frames` samples.
            let src = unsafe { core::slice::from_raw_parts(i.ports[c].add(at), len) };
            dst[..len].copy_from_slice(src);
        }
        // Channels n..CHANNELS stay zeroed from instantiate.
        let ins: [&[f32]; CHANNELS] = core::array::from_fn(|c| &i.input[c][..len]);
        let (o0, o1) = i.output.split_at_mut(1);
        i.spatial.process(&ins, &mut [&mut o0[0][..len], &mut o1[0][..len]], len);
        for (c, src) in i.output.iter().enumerate() {
            // SAFETY: connected audio outputs cover `frames` samples.
            let dst = unsafe { core::slice::from_raw_parts_mut(i.ports[n + c].add(at), len) };
            dst.copy_from_slice(&src[..len]);
        }
    }
}

unsafe extern "C" fn cleanup(h: *mut c_void) {
    // SAFETY: handle came from Box::into_raw in instantiate.
    if !h.is_null() {
        drop(unsafe { Box::from_raw(h.cast::<Instance>()) });
    }
}

unsafe extern "C" fn extension_data(_: *const c_char) -> *const c_void {
    core::ptr::null()
}

macro_rules! spatial_descriptor {
    ($i:expr) => {
        Lv2Descriptor {
            uri: VARIANTS[$i].0.as_ptr().cast(),
            instantiate,
            connect_port,
            activate: Some(activate),
            run,
            deactivate: None,
            cleanup,
            extension_data,
        }
    };
}

static DESCRIPTORS: [Lv2Descriptor; 2] = [spatial_descriptor!(0), spatial_descriptor!(1)];
const _: () = assert!(DESCRIPTORS.len() == VARIANTS.len());

pub fn descriptor(index: usize) -> *const Lv2Descriptor {
    DESCRIPTORS.get(index).map_or(core::ptr::null(), |d| d as *const _)
}
