// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! Windows Audio Processing Object (sAPO) COM implementation hosting `sgv2-core`.
//!
//! CLSID: `{A9E47C12-5B3E-4F81-9C24-7D6E1B3A4850}`
//!
//! Implements the exact Win32 COM interfaces expected by Windows Audio Engine
//! (`audiodg.exe`):
//!   - `IUnknown`
//!   - `IAudioProcessingObject` (`FD7F2B29-24D0-4b5c-B177-592C39F9CA10`)
//!   - `IAudioProcessingObjectConfiguration` (`0E5ED805-ABA6-49c3-8F9A-2B8C889C4FA8`)
//!   - `IAudioProcessingObjectRT` (`9E1D6A6D-DDBC-4E95-A4C7-AD64BA37846C`)
//!   - `IAudioSystemEffects` (`5FA00F27-ADD6-499a-8A9D-6B98521FA75B`)
//!   - `IAudioSystemEffects2` (`BAFE99D2-7436-44CE-9E0E-4D89AFBFFF56`)
//!   - `IClassFactory` (`00000001-0000-0000-C000-000000000046`)
//!
//! Inside `APOProcess()` (called by `audiodg.exe` on every 10 ms real-time audio
//! quantum): zero heap allocations, zero locks, zero syscalls — calls directly
//! into `WindowsEngine::process_interleaved_f32()` and beats `EnginePage`.

use core::cell::UnsafeCell;
use core::ffi::c_void;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::io::Write;
use std::sync::OnceLock;

use crate::engine::WindowsEngine;
use crate::ioctl::Guid;
use crate::page::{EnginePage, DEFAULT_DATA_DIR, DEFAULT_ENGINE_PAGE_PATH, DEFAULT_PARAMS_PATH};

fn apo_trace_enabled() -> bool {
    static ENABLED: OnceLock<bool> = OnceLock::new();
    *ENABLED.get_or_init(|| std::path::Path::new(&format!(r"{DEFAULT_DATA_DIR}\apo-trace.enable")).exists())
}

fn apo_trace(msg: &str) {
    if !apo_trace_enabled() {
        return;
    }
    let path = format!(r"{DEFAULT_DATA_DIR}\apo-trace.log");
    if let Ok(mut f) = std::fs::OpenOptions::new().create(true).append(true).open(path) {
        let _ = writeln!(f, "[pid={}] {msg}", std::process::id());
    }
}

fn fmt_guid(g: &Guid) -> String {
    format!(
        "{{{:08X}-{:04X}-{:04X}-{:02X}{:02X}-{:02X}{:02X}{:02X}{:02X}{:02X}{:02X}}}",
        g.data1,
        g.data2,
        g.data3,
        g.data4[0],
        g.data4[1],
        g.data4[2],
        g.data4[3],
        g.data4[4],
        g.data4[5],
        g.data4[6],
        g.data4[7]
    )
}

/// `{A9E47C12-5B3E-4F81-9C24-7D6E1B3A4850}` — Aurora Silicon SpeakerGuard v2 APO.
pub const CLSID_AURORA_SGV2_APO: Guid =
    Guid { data1: 0xA9E4_7C12, data2: 0x5B3E, data3: 0x4F81, data4: [0x9C, 0x24, 0x7D, 0x6E, 0x1B, 0x3A, 0x48, 0x50] };
pub const CLSID_AURORA_SGV2_APO_STR: &str = "{A9E47C12-5B3E-4F81-9C24-7D6E1B3A4850}";

pub const IID_IUNKNOWN: Guid =
    Guid { data1: 0x0000_0000, data2: 0x0000, data3: 0x0000, data4: [0xC0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x46] };
pub const IID_ICLASS_FACTORY: Guid =
    Guid { data1: 0x0000_0001, data2: 0x0000, data3: 0x0000, data4: [0xC0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x46] };
pub const IID_IAPO: Guid =
    Guid { data1: 0xFD7F_2B29, data2: 0x24D0, data3: 0x4B5C, data4: [0xB1, 0x77, 0x59, 0x2C, 0x39, 0xF9, 0xCA, 0x10] };
pub const IID_IAPO_CONFIGURATION: Guid =
    Guid { data1: 0x0E5E_D805, data2: 0xABA6, data3: 0x49C3, data4: [0x8F, 0x9A, 0x2B, 0x8C, 0x88, 0x9C, 0x4F, 0xA8] };
pub const IID_IAPO_RT: Guid =
    Guid { data1: 0x9E1D_6A6D, data2: 0xDDBC, data3: 0x4E95, data4: [0xA4, 0xC7, 0xAD, 0x64, 0xBA, 0x37, 0x84, 0x6C] };
pub const IID_IAUDIO_SYSTEM_EFFECTS: Guid =
    Guid { data1: 0x5FA0_0F27, data2: 0xADD6, data3: 0x499A, data4: [0x8A, 0x9D, 0x6B, 0x98, 0x52, 0x1F, 0xA7, 0x5B] };
pub const IID_IAUDIO_SYSTEM_EFFECTS2: Guid =
    Guid { data1: 0xBAFE_99D2, data2: 0x7436, data3: 0x44CE, data4: [0x9E, 0x0E, 0x4D, 0x89, 0xAF, 0xBF, 0xFF, 0x56] };
pub const IID_IAUDIO_MEDIA_TYPE: Guid =
    Guid { data1: 0x4E99_7F73, data2: 0xB71F, data3: 0x4798, data4: [0x87, 0x3B, 0xED, 0x7D, 0xFC, 0xF1, 0x5B, 0x4D] };
pub const AUDIO_EFFECT_TYPE_SPEAKER_PROTECTION: Guid =
    Guid { data1: 0x6F64_ADCC, data2: 0x8211, data3: 0x11E2, data4: [0x8C, 0x70, 0x2C, 0x27, 0xD7, 0xF0, 0x01, 0xFA] };
pub const KSDATAFORMAT_SUBTYPE_IEEE_FLOAT: Guid =
    Guid { data1: 0x0000_0003, data2: 0x0000, data3: 0x0010, data4: [0x80, 0x00, 0x00, 0xAA, 0x00, 0x38, 0x9B, 0x71] };

const WAVE_FORMAT_EXTENSIBLE: u16 = 0xFFFE;
const AUDIOMEDIATYPE_EQUAL_FORMAT_TYPES: u32 = 2;
const AUDIOMEDIATYPE_EQUAL_FORMAT_DATA: u32 = 4;

pub const S_OK: i32 = 0;
pub const S_FALSE: i32 = 1;
pub const E_NOINTERFACE: i32 = 0x8000_4002u32 as i32;
pub const E_POINTER: i32 = 0x8000_4003u32 as i32;
pub const E_OUTOFMEMORY: i32 = 0x8007_000Eu32 as i32;
pub const E_INVALIDARG: i32 = 0x8007_0057u32 as i32;
pub const CLASS_E_NOAGGREGATION: i32 = 0x8004_0110u32 as i32;
pub const CLASS_E_CLASSNOTAVAILABLE: i32 = 0x8004_0111u32 as i32;
pub const APOERR_FORMAT_NOT_SUPPORTED: i32 = 0x887D_0003u32 as i32;
pub const APOERR_NUM_CONNECTIONS_INVALID: i32 = 0x887D_0007u32 as i32;

pub const BUFFER_INVALID: u32 = 0;
pub const BUFFER_VALID: u32 = 1;
pub const BUFFER_SILENT: u32 = 2;

pub const APO_FLAG_INPLACE: u32 = 0x01;
pub const APO_FLAG_SAMPLESPERFRAME_MUST_MATCH: u32 = 0x02;
pub const APO_FLAG_FRAMESPERSECOND_MUST_MATCH: u32 = 0x04;
pub const APO_FLAG_BITSPERSAMPLE_MUST_MATCH: u32 = 0x08;
pub const APO_FLAG_DEFAULT: u32 =
    APO_FLAG_SAMPLESPERFRAME_MUST_MATCH | APO_FLAG_FRAMESPERSECOND_MUST_MATCH | APO_FLAG_BITSPERSAMPLE_MUST_MATCH;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ApoConnectionProperty {
    pub p_buffer: usize,
    pub u32_valid_frame_count: u32,
    pub u32_buffer_flags: u32,
    pub u32_signature: u32,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct ApoConnectionDescriptor {
    pub r#type: u32,
    pub p_buffer: usize,
    pub u32_max_frame_count: u32,
    pub p_format: *mut IAudioMediaType,
    pub u32_signature: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Default)]
pub struct UncompressedAudioFormat {
    pub guid_format_type: Guid,
    pub dw_samples_per_frame: u32,
    pub dw_bytes_per_sample_container: u32,
    pub dw_valid_bits_per_sample: u32,
    pub f_frames_per_second: f32,
    pub dw_channel_mask: u32,
}

#[repr(C)]
pub struct IAudioMediaType {
    pub vtbl: *const IAudioMediaTypeVtbl,
}

#[repr(C)]
pub struct IAudioMediaTypeVtbl {
    pub query_interface: unsafe extern "system" fn(*mut IAudioMediaType, *const Guid, *mut *mut c_void) -> i32,
    pub add_ref: unsafe extern "system" fn(*mut IAudioMediaType) -> u32,
    pub release: unsafe extern "system" fn(*mut IAudioMediaType) -> u32,
    pub is_compressed_format: unsafe extern "system" fn(*mut IAudioMediaType, *mut i32) -> i32,
    pub is_equal: unsafe extern "system" fn(*mut IAudioMediaType, *mut IAudioMediaType, *mut u32) -> i32,
    pub get_audio_format: unsafe extern "system" fn(*mut IAudioMediaType) -> *const c_void,
    pub get_uncompressed_audio_format:
        unsafe extern "system" fn(*mut IAudioMediaType, *mut UncompressedAudioFormat) -> i32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct WaveFormatExtensible {
    w_format_tag: u16,
    n_channels: u16,
    n_samples_per_sec: u32,
    n_avg_bytes_per_sec: u32,
    n_block_align: u16,
    w_bits_per_sample: u16,
    cb_size: u16,
    w_valid_bits_per_sample: u16,
    dw_channel_mask: u32,
    sub_format: Guid,
}

const _: () = assert!(core::mem::size_of::<WaveFormatExtensible>() == 40);

#[repr(C)]
struct FloatAudioMediaType {
    vtbl: *const IAudioMediaTypeVtbl,
    ref_count: AtomicU32,
    uncompressed: UncompressedAudioFormat,
    wave_fmt: WaveFormatExtensible,
}

fn default_channel_mask(channels: u32) -> u32 {
    match channels {
        1 => 0x0000_0004, // SPEAKER_FRONT_CENTER
        2 => 0x0000_0003, // SPEAKER_FRONT_LEFT | SPEAKER_FRONT_RIGHT
        4 => 0x0000_0033, // FL | FR | BL | BR
        6 => 0x0000_003F, // 5.1
        n if n <= 32 => (1u32 << n).wrapping_sub(1),
        _ => 0x0000_0003,
    }
}

impl FloatAudioMediaType {
    fn create_raw(channels: u32, sample_rate: u32, requested_mask: u32) -> *mut IAudioMediaType {
        let ch = channels.clamp(1, sgv2_core::MAX_CHANNELS as u32);
        let rate = sample_rate.max(8_000);
        let mask = if requested_mask != 0 && requested_mask.count_ones() == ch {
            requested_mask
        } else {
            default_channel_mask(ch)
        };
        let block_align = (ch * 4) as u16;
        let obj = Box::new(FloatAudioMediaType {
            vtbl: &AMT_VTBL,
            ref_count: AtomicU32::new(1),
            uncompressed: UncompressedAudioFormat {
                guid_format_type: KSDATAFORMAT_SUBTYPE_IEEE_FLOAT,
                dw_samples_per_frame: ch,
                dw_bytes_per_sample_container: 4,
                dw_valid_bits_per_sample: 32,
                f_frames_per_second: rate as f32,
                dw_channel_mask: mask,
            },
            wave_fmt: WaveFormatExtensible {
                w_format_tag: WAVE_FORMAT_EXTENSIBLE,
                n_channels: ch as u16,
                n_samples_per_sec: rate,
                n_avg_bytes_per_sec: rate.saturating_mul(u32::from(block_align)),
                n_block_align: block_align,
                w_bits_per_sample: 32,
                cb_size: 22,
                w_valid_bits_per_sample: 32,
                dw_channel_mask: mask,
                sub_format: KSDATAFORMAT_SUBTYPE_IEEE_FLOAT,
            },
        });
        Box::into_raw(obj).cast::<IAudioMediaType>()
    }
}

unsafe extern "system" fn amt_qi(this: *mut IAudioMediaType, riid: *const Guid, ppv: *mut *mut c_void) -> i32 {
    if ppv.is_null() || riid.is_null() {
        return E_POINTER;
    }
    // SAFETY: checked non-null.
    let iid = unsafe { *riid };
    if iid == IID_IUNKNOWN || iid == IID_IAUDIO_MEDIA_TYPE {
        // SAFETY: `this` is a live `FloatAudioMediaType`.
        unsafe {
            (*this.cast::<FloatAudioMediaType>()).ref_count.fetch_add(1, Ordering::Relaxed);
            *ppv = this.cast();
        }
        S_OK
    } else {
        // SAFETY: checked non-null.
        unsafe { *ppv = core::ptr::null_mut() };
        E_NOINTERFACE
    }
}
unsafe extern "system" fn amt_add_ref(this: *mut IAudioMediaType) -> u32 {
    // SAFETY: `this` is a live `FloatAudioMediaType`.
    unsafe { (*this.cast::<FloatAudioMediaType>()).ref_count.fetch_add(1, Ordering::Relaxed) + 1 }
}
unsafe extern "system" fn amt_release(this: *mut IAudioMediaType) -> u32 {
    let base = this.cast::<FloatAudioMediaType>();
    // SAFETY: `base` is a live `FloatAudioMediaType`.
    let prev = unsafe { (*base).ref_count.fetch_sub(1, Ordering::Release) };
    if prev == 1 {
        core::sync::atomic::fence(Ordering::Acquire);
        // SAFETY: last reference dropped.
        unsafe { drop(Box::from_raw(base)) };
        return 0;
    }
    prev - 1
}
unsafe extern "system" fn amt_is_compressed(_this: *mut IAudioMediaType, out: *mut i32) -> i32 {
    if out.is_null() {
        return E_POINTER;
    }
    // SAFETY: checked non-null.
    unsafe { *out = 0 };
    S_OK
}
unsafe extern "system" fn amt_is_equal(
    this: *mut IAudioMediaType,
    other: *mut IAudioMediaType,
    out_flags: *mut u32,
) -> i32 {
    if other.is_null() || out_flags.is_null() {
        return E_POINTER;
    }
    let me = unsafe { &(*this.cast::<FloatAudioMediaType>()).uncompressed };
    let mut o = UncompressedAudioFormat::default();
    let hr = unsafe { ((*(*other).vtbl).get_uncompressed_audio_format)(other, &mut o) };
    let mut flags = 0u32;
    if hr == S_OK && o.guid_format_type == me.guid_format_type {
        flags |= AUDIOMEDIATYPE_EQUAL_FORMAT_TYPES;
        if o.dw_samples_per_frame == me.dw_samples_per_frame
            && o.dw_bytes_per_sample_container == me.dw_bytes_per_sample_container
            && o.dw_valid_bits_per_sample == me.dw_valid_bits_per_sample
            && (o.f_frames_per_second - me.f_frames_per_second).abs() < 0.5
            && o.dw_channel_mask == me.dw_channel_mask
        {
            flags |= AUDIOMEDIATYPE_EQUAL_FORMAT_DATA;
        }
    }
    // SAFETY: checked non-null.
    unsafe { *out_flags = flags };
    S_OK
}
unsafe extern "system" fn amt_get_audio_format(this: *mut IAudioMediaType) -> *const c_void {
    // SAFETY: returns pointer to embedded `WaveFormatExtensible` valid for object lifetime.
    unsafe { (&(*this.cast::<FloatAudioMediaType>()).wave_fmt as *const WaveFormatExtensible).cast() }
}
unsafe extern "system" fn amt_get_uncompressed(
    this: *mut IAudioMediaType,
    out: *mut UncompressedAudioFormat,
) -> i32 {
    if out.is_null() {
        return E_POINTER;
    }
    // SAFETY: checked non-null and live object.
    unsafe { *out = (*this.cast::<FloatAudioMediaType>()).uncompressed };
    S_OK
}

static AMT_VTBL: IAudioMediaTypeVtbl = IAudioMediaTypeVtbl {
    query_interface: amt_qi,
    add_ref: amt_add_ref,
    release: amt_release,
    is_compressed_format: amt_is_compressed,
    is_equal: amt_is_equal,
    get_audio_format: amt_get_audio_format,
    get_uncompressed_audio_format: amt_get_uncompressed,
};

#[repr(C)]
pub struct ApoRegProperties {
    pub clsid: Guid,
    pub flags: u32,
    pub sz_friendly_name: [u16; 256],
    pub sz_copyright_info: [u16; 256],
    pub u32_major_version: u32,
    pub u32_minor_version: u32,
    pub u32_min_input_connections: u32,
    pub u32_max_input_connections: u32,
    pub u32_min_output_connections: u32,
    pub u32_max_output_connections: u32,
    pub u32_max_instances: u32,
    pub u32_num_apo_interfaces: u32,
    pub iid_apo_interface_list: [Guid; 5],
}

#[repr(C)]
pub struct IApoVtbl {
    pub query_interface: unsafe extern "system" fn(*mut c_void, *const Guid, *mut *mut c_void) -> i32,
    pub add_ref: unsafe extern "system" fn(*mut c_void) -> u32,
    pub release: unsafe extern "system" fn(*mut c_void) -> u32,
    pub reset: unsafe extern "system" fn(*mut c_void) -> i32,
    pub get_latency: unsafe extern "system" fn(*mut c_void, *mut i64) -> i32,
    pub get_registration_properties: unsafe extern "system" fn(*mut c_void, *mut *mut ApoRegProperties) -> i32,
    pub initialize: unsafe extern "system" fn(*mut c_void, u32, *const u8) -> i32,
    pub is_input_format_supported: unsafe extern "system" fn(
        *mut c_void,
        *mut IAudioMediaType,
        *mut IAudioMediaType,
        *mut *mut IAudioMediaType,
    ) -> i32,
    pub is_output_format_supported: unsafe extern "system" fn(
        *mut c_void,
        *mut IAudioMediaType,
        *mut IAudioMediaType,
        *mut *mut IAudioMediaType,
    ) -> i32,
    pub get_input_channel_count: unsafe extern "system" fn(*mut c_void, *mut u32) -> i32,
}

#[repr(C)]
pub struct IApoConfigVtbl {
    pub query_interface: unsafe extern "system" fn(*mut c_void, *const Guid, *mut *mut c_void) -> i32,
    pub add_ref: unsafe extern "system" fn(*mut c_void) -> u32,
    pub release: unsafe extern "system" fn(*mut c_void) -> u32,
    pub lock_for_process: unsafe extern "system" fn(
        *mut c_void,
        u32,
        *mut *mut ApoConnectionDescriptor,
        u32,
        *mut *mut ApoConnectionDescriptor,
    ) -> i32,
    pub unlock_for_process: unsafe extern "system" fn(*mut c_void) -> i32,
}

#[repr(C)]
pub struct IApoRtVtbl {
    pub query_interface: unsafe extern "system" fn(*mut c_void, *const Guid, *mut *mut c_void) -> i32,
    pub add_ref: unsafe extern "system" fn(*mut c_void) -> u32,
    pub release: unsafe extern "system" fn(*mut c_void) -> u32,
    pub apo_process: unsafe extern "system" fn(
        *mut c_void,
        u32,
        *mut *mut ApoConnectionProperty,
        u32,
        *mut *mut ApoConnectionProperty,
    ),
    pub calc_input_frames: unsafe extern "system" fn(*mut c_void, u32) -> u32,
    pub calc_output_frames: unsafe extern "system" fn(*mut c_void, u32) -> u32,
}

#[repr(C)]
pub struct IAudioSystemEffects2Vtbl {
    pub query_interface: unsafe extern "system" fn(*mut c_void, *const Guid, *mut *mut c_void) -> i32,
    pub add_ref: unsafe extern "system" fn(*mut c_void) -> u32,
    pub release: unsafe extern "system" fn(*mut c_void) -> u32,
    pub get_effects_list: unsafe extern "system" fn(*mut c_void, *mut *mut Guid, *mut u32, *mut c_void) -> i32,
}

#[repr(C)]
pub struct IClassFactoryVtbl {
    pub query_interface: unsafe extern "system" fn(*mut c_void, *const Guid, *mut *mut c_void) -> i32,
    pub add_ref: unsafe extern "system" fn(*mut c_void) -> u32,
    pub release: unsafe extern "system" fn(*mut c_void) -> u32,
    pub create_instance: unsafe extern "system" fn(*mut c_void, *mut c_void, *const Guid, *mut *mut c_void) -> i32,
    pub lock_server: unsafe extern "system" fn(*mut c_void, i32) -> i32,
}

static LIVE_OBJECTS: AtomicU32 = AtomicU32::new(0);
static SERVER_LOCKS: AtomicU32 = AtomicU32::new(0);

#[cfg(target_os = "windows")]
#[link(name = "ole32")]
extern "system" {
    fn CoTaskMemAlloc(cb: usize) -> *mut c_void;
}

#[cfg(not(target_os = "windows"))]
#[allow(non_snake_case)]
unsafe fn CoTaskMemAlloc(cb: usize) -> *mut c_void {
    // Host-test fallback only (freed by test harness, never called by real COM).
    let layout = core::alloc::Layout::from_size_align(cb.max(1), 8).unwrap();
    // SAFETY: valid non-zero layout.
    unsafe { std::alloc::alloc_zeroed(layout).cast() }
}

struct ApoInner {
    engine: WindowsEngine,
    page: Option<EnginePage>,
    channels: u32,
    sample_rate: u32,
    locked: bool,
    rt_traced: AtomicBool,
    params_path: String,
    page_path: String,
}

impl ApoInner {
    fn open_page_traced(page_path: &str) -> Option<EnginePage> {
        match EnginePage::open(page_path) {
            Ok(p) => {
                apo_trace(&format!("EnginePage::open OK ({page_path})"));
                Some(p)
            }
            Err(e_open) => match EnginePage::create(page_path) {
                Ok(p) => {
                    apo_trace(&format!("EnginePage::open failed ({e_open}); create OK ({page_path})"));
                    Some(p)
                }
                Err(e_create) => {
                    apo_trace(&format!("EnginePage open={e_open} create={e_create} ({page_path})"));
                    None
                }
            },
        }
    }

    fn new(params_path: String, page_path: String) -> Self {
        let bytes = std::fs::read(&params_path);
        let bytes_len = bytes.as_ref().map(Vec::len).map_err(|e| e.kind());
        let bytes_opt = bytes.ok();
        let channels = bytes_opt
            .as_deref()
            .and_then(|b| sgv2_core::blob::Header::parse(b).ok())
            .map(|(h, _)| h.channels)
            .unwrap_or(2);
        let rate = bytes_opt
            .as_deref()
            .and_then(|b| sgv2_core::blob::Header::parse(b).ok())
            .map(|(h, _)| h.sample_rate)
            .unwrap_or(48_000);
        let mut engine = WindowsEngine::from_blob_safe_stack(bytes_opt, None, channels as usize, rate);
        let page = Self::open_page_traced(&page_path);
        if let Some(pg) = &page {
            engine.attach_and_restore(pg);
        }
        apo_trace(&format!(
            "ApoInner::new params={params_path} ({bytes_len:?}) ch={channels} rate={rate} crc={:#x} load_err={:?} page={}",
            engine.params_crc(),
            engine.load_error(),
            page.is_some()
        ));
        ApoInner {
            engine,
            page,
            channels,
            sample_rate: rate,
            locked: false,
            rt_traced: AtomicBool::new(false),
            params_path,
            page_path,
        }
    }

    fn reload_if_needed(&mut self, channels: u32, rate: u32) {
        let bytes = std::fs::read(&self.params_path).ok();
        let mut engine = WindowsEngine::from_blob_safe_stack(bytes, None, channels as usize, rate);
        if self.page.is_none() {
            self.page = Self::open_page_traced(&self.page_path);
        }
        if let Some(pg) = &self.page {
            engine.attach_and_restore(pg);
        }
        self.engine = engine;
        self.channels = channels;
        self.sample_rate = rate;
    }
}

#[repr(C)]
struct ComUnknown {
    vtbl: *const IUnknownVtbl,
}

#[repr(C)]
struct IUnknownVtbl {
    query_interface: unsafe extern "system" fn(*mut c_void, *const Guid, *mut *mut c_void) -> i32,
    add_ref: unsafe extern "system" fn(*mut c_void) -> u32,
    release: unsafe extern "system" fn(*mut c_void) -> u32,
}

/// COM object with four interface vtables plus a non-delegating `IUnknown`
/// vtable for COM aggregation (`pUnkOuter != NULL`, used by `audiodg.exe`).
#[repr(C)]
pub struct SpeakerGuardApo {
    vtbl_apo: *const IApoVtbl,
    vtbl_cfg: *const IApoConfigVtbl,
    vtbl_rt: *const IApoRtVtbl,
    vtbl_fx2: *const IAudioSystemEffects2Vtbl,
    vtbl_nd: *const IUnknownVtbl,
    outer: *mut ComUnknown,
    ref_count: AtomicU32,
    inner: UnsafeCell<ApoInner>,
}

const OFF_CFG: usize = core::mem::offset_of!(SpeakerGuardApo, vtbl_cfg);
const OFF_RT: usize = core::mem::offset_of!(SpeakerGuardApo, vtbl_rt);
const OFF_FX2: usize = core::mem::offset_of!(SpeakerGuardApo, vtbl_fx2);
const OFF_ND: usize = core::mem::offset_of!(SpeakerGuardApo, vtbl_nd);

impl SpeakerGuardApo {
    pub fn create_with_paths(params_path: String, page_path: String) -> *mut SpeakerGuardApo {
        Self::create_with_paths_and_outer(params_path, page_path, core::ptr::null_mut())
    }

    fn create_with_paths_and_outer(
        params_path: String,
        page_path: String,
        outer: *mut ComUnknown,
    ) -> *mut SpeakerGuardApo {
        LIVE_OBJECTS.fetch_add(1, Ordering::Relaxed);
        Box::into_raw(Box::new(SpeakerGuardApo {
            vtbl_apo: &APO_VTBL,
            vtbl_cfg: &CFG_VTBL,
            vtbl_rt: &RT_VTBL,
            vtbl_fx2: &FX2_VTBL,
            vtbl_nd: &ND_VTBL,
            outer,
            ref_count: AtomicU32::new(1),
            inner: UnsafeCell::new(ApoInner::new(params_path, page_path)),
        }))
    }

    pub fn create_default() -> *mut SpeakerGuardApo {
        Self::create_default_with_outer(core::ptr::null_mut())
    }

    fn create_default_with_outer(outer: *mut ComUnknown) -> *mut SpeakerGuardApo {
        let params = std::env::var("SGV2_PARAMS").unwrap_or_else(|_| DEFAULT_PARAMS_PATH.into());
        let page = std::env::var("SGV2_ENGINE_PAGE").unwrap_or_else(|_| DEFAULT_ENGINE_PAGE_PATH.into());
        Self::create_with_paths_and_outer(params, page, outer)
    }

    unsafe fn from_iface(this: *mut c_void, offset: usize) -> *mut SpeakerGuardApo {
        // SAFETY: `this` points to the sub-vtable field at `offset` inside `SpeakerGuardApo`.
        unsafe { this.cast::<u8>().sub(offset).cast::<SpeakerGuardApo>() }
    }

    /// Non-delegating QueryInterface: always resolves interfaces implemented
    /// directly by `SpeakerGuardApo`.
    ///
    /// Per COM aggregation rules:
    ///   - `IID_IUnknown` returns the non-delegating `IUnknown` and bumps the
    ///     inner `ref_count` (balanced by `nd_release`).
    ///   - Every other interface delegates `AddRef`/`Release` to `outer` when
    ///     aggregated, so it MUST call `outer->AddRef()` (NOT bump inner
    ///     `ref_count`) so the outer aggregator's balancing `outer->Release()`
    ///     does not prematurely destroy the outer object.
    unsafe fn qi_nondelegating(base: *mut SpeakerGuardApo, riid: *const Guid, ppv: *mut *mut c_void) -> i32 {
        if ppv.is_null() || riid.is_null() {
            return E_POINTER;
        }
        // SAFETY: checked non-null.
        let iid = unsafe { *riid };
        let outer = unsafe { (*base).outer };
        if iid == IID_IUNKNOWN {
            // SAFETY: `base` is a live COM object; non-delegating IUnknown owns inner refcount.
            unsafe {
                (*base).ref_count.fetch_add(1, Ordering::Relaxed);
                *ppv = if !outer.is_null() {
                    base.cast::<u8>().add(OFF_ND).cast::<c_void>()
                } else {
                    base.cast::<c_void>()
                };
            }
            return S_OK;
        }
        let ptr = if iid == IID_IAPO {
            base.cast::<c_void>()
        } else if iid == IID_IAPO_CONFIGURATION {
            // SAFETY: pointer to `vtbl_cfg` field inside `base`.
            unsafe { base.cast::<u8>().add(OFF_CFG).cast::<c_void>() }
        } else if iid == IID_IAPO_RT {
            // SAFETY: pointer to `vtbl_rt` field inside `base`.
            unsafe { base.cast::<u8>().add(OFF_RT).cast::<c_void>() }
        } else if iid == IID_IAUDIO_SYSTEM_EFFECTS || iid == IID_IAUDIO_SYSTEM_EFFECTS2 {
            // SAFETY: pointer to `vtbl_fx2` field inside `base`.
            unsafe { base.cast::<u8>().add(OFF_FX2).cast::<c_void>() }
        } else {
            apo_trace(&format!("QI E_NOINTERFACE {}", fmt_guid(&iid)));
            // SAFETY: out-pointer verified non-null.
            unsafe { *ppv = core::ptr::null_mut() };
            return E_NOINTERFACE;
        };
        apo_trace(&format!("QI OK {} agg={}", fmt_guid(&iid), !outer.is_null()));
        if !outer.is_null() {
            // SAFETY: valid controlling outer IUnknown per COM aggregation rules.
            unsafe { ((*(*outer).vtbl).add_ref)(outer.cast()) };
        } else {
            // SAFETY: `base` is a live standalone COM object.
            unsafe { (*base).ref_count.fetch_add(1, Ordering::Relaxed) };
        }
        // SAFETY: out-pointer verified non-null.
        unsafe { *ppv = ptr };
        S_OK
    }

    unsafe fn add_ref_nondelegating(base: *mut SpeakerGuardApo) -> u32 {
        // SAFETY: `base` is a live COM object.
        unsafe { (*base).ref_count.fetch_add(1, Ordering::Relaxed) + 1 }
    }

    unsafe fn release_nondelegating(base: *mut SpeakerGuardApo) -> u32 {
        // SAFETY: `base` is a live COM object.
        let prev = unsafe { (*base).ref_count.fetch_sub(1, Ordering::Release) };
        if prev == 1 {
            core::sync::atomic::fence(Ordering::Acquire);
            LIVE_OBJECTS.fetch_sub(1, Ordering::Relaxed);
            // SAFETY: last reference released; reclaim heap Box.
            unsafe { drop(Box::from_raw(base)) };
            return 0;
        }
        prev - 1
    }

    /// Delegating QueryInterface (forwards to `outer` when aggregated).
    unsafe fn qi_base(base: *mut SpeakerGuardApo, riid: *const Guid, ppv: *mut *mut c_void) -> i32 {
        // SAFETY: `base` is a live COM object.
        let outer = unsafe { (*base).outer };
        if !outer.is_null() {
            // SAFETY: valid controlling outer IUnknown per COM aggregation rules.
            return unsafe { ((*(*outer).vtbl).query_interface)(outer.cast(), riid, ppv) };
        }
        // SAFETY: standalone object.
        unsafe { Self::qi_nondelegating(base, riid, ppv) }
    }

    unsafe fn add_ref_base(base: *mut SpeakerGuardApo) -> u32 {
        // SAFETY: `base` is a live COM object.
        let outer = unsafe { (*base).outer };
        if !outer.is_null() {
            // SAFETY: valid controlling outer IUnknown.
            return unsafe { ((*(*outer).vtbl).add_ref)(outer.cast()) };
        }
        // SAFETY: standalone object.
        unsafe { Self::add_ref_nondelegating(base) }
    }

    unsafe fn release_base(base: *mut SpeakerGuardApo) -> u32 {
        // SAFETY: `base` is a live COM object.
        let outer = unsafe { (*base).outer };
        if !outer.is_null() {
            // SAFETY: valid controlling outer IUnknown.
            return unsafe { ((*(*outer).vtbl).release)(outer.cast()) };
        }
        // SAFETY: standalone object.
        unsafe { Self::release_nondelegating(base) }
    }
}

unsafe extern "system" fn nd_qi(this: *mut c_void, riid: *const Guid, ppv: *mut *mut c_void) -> i32 {
    // SAFETY: `this` is `vtbl_nd` at `OFF_ND`.
    unsafe { SpeakerGuardApo::qi_nondelegating(SpeakerGuardApo::from_iface(this, OFF_ND), riid, ppv) }
}
unsafe extern "system" fn nd_add_ref(this: *mut c_void) -> u32 {
    // SAFETY: `this` is `vtbl_nd` at `OFF_ND`.
    unsafe { SpeakerGuardApo::add_ref_nondelegating(SpeakerGuardApo::from_iface(this, OFF_ND)) }
}
unsafe extern "system" fn nd_release(this: *mut c_void) -> u32 {
    // SAFETY: `this` is `vtbl_nd` at `OFF_ND`.
    unsafe { SpeakerGuardApo::release_nondelegating(SpeakerGuardApo::from_iface(this, OFF_ND)) }
}

static ND_VTBL: IUnknownVtbl = IUnknownVtbl { query_interface: nd_qi, add_ref: nd_add_ref, release: nd_release };

fn fill_wide(dst: &mut [u16; 256], s: &str) {
    dst.fill(0);
    for (i, ch) in s.encode_utf16().take(255).enumerate() {
        dst[i] = ch;
    }
}

fn format_supported(fmt: &UncompressedAudioFormat, expected_channels: u32, expected_rate: u32) -> bool {
    fmt.guid_format_type == KSDATAFORMAT_SUBTYPE_IEEE_FLOAT
        && fmt.dw_bytes_per_sample_container == 4
        && fmt.dw_valid_bits_per_sample == 32
        && fmt.dw_samples_per_frame == expected_channels
        && (fmt.f_frames_per_second - expected_rate as f32).abs() < 0.5
}

unsafe extern "system" fn apo_qi(this: *mut c_void, riid: *const Guid, ppv: *mut *mut c_void) -> i32 {
    // SAFETY: `this` is the primary vtable pointer (offset 0).
    unsafe { SpeakerGuardApo::qi_base(this.cast(), riid, ppv) }
}
unsafe extern "system" fn apo_add_ref(this: *mut c_void) -> u32 {
    // SAFETY: `this` is offset 0.
    unsafe { SpeakerGuardApo::add_ref_base(this.cast()) }
}
unsafe extern "system" fn apo_release(this: *mut c_void) -> u32 {
    // SAFETY: `this` is offset 0.
    unsafe { SpeakerGuardApo::release_base(this.cast()) }
}
unsafe extern "system" fn apo_reset(this: *mut c_void) -> i32 {
    // SAFETY: COM serializes non-RT Reset with Lock/Unlock.
    let inner = unsafe { &mut *(*this.cast::<SpeakerGuardApo>()).inner.get() };
    inner.engine.reset_audio(inner.page.as_ref());
    S_OK
}
unsafe extern "system" fn apo_get_latency(this: *mut c_void, p_time: *mut i64) -> i32 {
    if p_time.is_null() {
        return E_POINTER;
    }
    // SAFETY: valid object and non-null out pointer.
    let inner = unsafe { &*(*this.cast::<SpeakerGuardApo>()).inner.get() };
    let frames = u64::from(inner.engine.latency_frames());
    let rate = u64::from(inner.sample_rate.max(1));
    let hns = (frames * 10_000_000u64) / rate;
    // SAFETY: non-null out pointer.
    unsafe { *p_time = hns as i64 };
    S_OK
}
unsafe extern "system" fn apo_get_reg_props(_this: *mut c_void, pp: *mut *mut ApoRegProperties) -> i32 {
    if pp.is_null() {
        return E_POINTER;
    }
    // SAFETY: allocate COM task memory freed by caller via CoTaskMemFree.
    let raw = unsafe { CoTaskMemAlloc(core::mem::size_of::<ApoRegProperties>()) }.cast::<ApoRegProperties>();
    if raw.is_null() {
        return E_OUTOFMEMORY;
    }
    // SAFETY: valid newly allocated memory of `size_of::<ApoRegProperties>()`.
    unsafe {
        core::ptr::write_bytes(raw, 0, 1);
        (*raw).clsid = CLSID_AURORA_SGV2_APO;
        (*raw).flags = APO_FLAG_INPLACE | APO_FLAG_DEFAULT;
        fill_wide(&mut (*raw).sz_friendly_name, "Aurora Silicon SpeakerGuard v2 APO");
        fill_wide(&mut (*raw).sz_copyright_info, "Aurora Silicon Contributors (MIT)");
        (*raw).u32_major_version = 1;
        (*raw).u32_minor_version = 0;
        (*raw).u32_min_input_connections = 1;
        (*raw).u32_max_input_connections = 1;
        (*raw).u32_min_output_connections = 1;
        (*raw).u32_max_output_connections = 1;
        (*raw).u32_max_instances = u32::MAX;
        (*raw).u32_num_apo_interfaces = 5;
        (*raw).iid_apo_interface_list = [
            IID_IAPO,
            IID_IAPO_RT,
            IID_IAPO_CONFIGURATION,
            IID_IAUDIO_SYSTEM_EFFECTS,
            IID_IAUDIO_SYSTEM_EFFECTS2,
        ];
        *pp = raw;
    }
    apo_trace("GetRegistrationProperties S_OK");
    S_OK
}
unsafe extern "system" fn apo_initialize(this: *mut c_void, cb: u32, _data: *const u8) -> i32 {
    // SAFETY: COM calls Initialize before LockForProcess.
    let inner = unsafe { &mut *(*this.cast::<SpeakerGuardApo>()).inner.get() };
    inner.reload_if_needed(inner.channels, inner.sample_rate);
    apo_trace(&format!("Initialize cb={cb} S_OK"));
    S_OK
}
unsafe extern "system" fn apo_is_format_supported(
    this: *mut c_void,
    _opposite: *mut IAudioMediaType,
    requested: *mut IAudioMediaType,
    supported: *mut *mut IAudioMediaType,
) -> i32 {
    if supported.is_null() {
        return E_POINTER;
    }
    // SAFETY: read inner geometry and query requested IAudioMediaType.
    let inner = unsafe { &*(*this.cast::<SpeakerGuardApo>()).inner.get() };
    if requested.is_null() {
        let suggested = FloatAudioMediaType::create_raw(inner.channels, inner.sample_rate, 0);
        // SAFETY: out-pointer verified non-null.
        unsafe { *supported = suggested };
        apo_trace("IsFormatSupported requested=null -> S_FALSE (suggest float)");
        return S_FALSE;
    }
    let mut fmt = UncompressedAudioFormat::default();
    // SAFETY: valid COM pointer per contract.
    let hr = unsafe { ((*(*requested).vtbl).get_uncompressed_audio_format)(requested, &mut fmt) };
    if hr != S_OK {
        // SAFETY: out-pointer verified non-null.
        unsafe { *supported = core::ptr::null_mut() };
        apo_trace(&format!("IsFormatSupported get_uncompressed hr={hr:#x} -> NOT_SUPPORTED"));
        return APOERR_FORMAT_NOT_SUPPORTED;
    }
    if format_supported(&fmt, inner.channels, inner.sample_rate) {
        // SAFETY: add reference for returned COM pointer.
        unsafe {
            ((*(*requested).vtbl).add_ref)(requested);
            *supported = requested;
        }
        apo_trace(&format!(
            "IsFormatSupported MATCH ch={} rate={} bits={} -> S_OK",
            fmt.dw_samples_per_frame, fmt.f_frames_per_second, fmt.dw_valid_bits_per_sample
        ));
        S_OK
    } else {
        // Uncompressed format (e.g., 24-in-32 PCM on AppleMcaAudio's hardware pin
        // or a different sample rate): propose our native 32-bit IEEE float format
        // and return S_FALSE so audiodg.exe inserts its built-in format converter.
        let suggested = FloatAudioMediaType::create_raw(inner.channels, inner.sample_rate, fmt.dw_channel_mask);
        // SAFETY: out-pointer verified non-null.
        unsafe { *supported = suggested };
        apo_trace(&format!(
            "IsFormatSupported ch={} rate={} bits={} fmt={} -> S_FALSE (suggest float)",
            fmt.dw_samples_per_frame,
            fmt.f_frames_per_second,
            fmt.dw_valid_bits_per_sample,
            fmt_guid(&fmt.guid_format_type)
        ));
        S_FALSE
    }
}
unsafe extern "system" fn apo_get_input_channels(this: *mut c_void, out: *mut u32) -> i32 {
    if out.is_null() {
        return E_POINTER;
    }
    // SAFETY: valid object and non-null out pointer.
    let inner = unsafe { &*(*this.cast::<SpeakerGuardApo>()).inner.get() };
    unsafe { *out = inner.channels };
    S_OK
}

unsafe extern "system" fn cfg_qi(this: *mut c_void, riid: *const Guid, ppv: *mut *mut c_void) -> i32 {
    // SAFETY: `this` is `vtbl_cfg` field at `OFF_CFG`.
    unsafe { SpeakerGuardApo::qi_base(SpeakerGuardApo::from_iface(this, OFF_CFG), riid, ppv) }
}
unsafe extern "system" fn cfg_add_ref(this: *mut c_void) -> u32 {
    // SAFETY: `this` is at `OFF_CFG`.
    unsafe { SpeakerGuardApo::add_ref_base(SpeakerGuardApo::from_iface(this, OFF_CFG)) }
}
unsafe extern "system" fn cfg_release(this: *mut c_void) -> u32 {
    // SAFETY: `this` is at `OFF_CFG`.
    unsafe { SpeakerGuardApo::release_base(SpeakerGuardApo::from_iface(this, OFF_CFG)) }
}
unsafe extern "system" fn cfg_lock(
    this: *mut c_void,
    num_in: u32,
    pp_in: *mut *mut ApoConnectionDescriptor,
    num_out: u32,
    pp_out: *mut *mut ApoConnectionDescriptor,
) -> i32 {
    if num_in != 1 || num_out != 1 {
        return APOERR_NUM_CONNECTIONS_INVALID;
    }
    if pp_in.is_null() || pp_out.is_null() {
        return E_POINTER;
    }
    // SAFETY: non-null arrays of length 1.
    let (in_desc, out_desc) = unsafe { (*pp_in, *pp_out) };
    if in_desc.is_null() || out_desc.is_null() {
        return E_POINTER;
    }
    // SAFETY: valid APO object at `OFF_CFG`.
    let base = unsafe { SpeakerGuardApo::from_iface(this, OFF_CFG) };
    // SAFETY: COM serializes LockForProcess against APOProcess.
    let inner = unsafe { &mut *(*base).inner.get() };
    // SAFETY: inspect input format descriptor if provided.
    let fmt_ptr = unsafe { (*in_desc).p_format };
    if !fmt_ptr.is_null() {
        let mut fmt = UncompressedAudioFormat::default();
        // SAFETY: valid IAudioMediaType pointer.
        if unsafe { ((*(*fmt_ptr).vtbl).get_uncompressed_audio_format)(fmt_ptr, &mut fmt) } == S_OK
            && !format_supported(&fmt, inner.channels, inner.sample_rate)
        {
            apo_trace(&format!(
                "LockForProcess FORMAT_NOT_SUPPORTED ch={} rate={} bits={}",
                fmt.dw_samples_per_frame, fmt.f_frames_per_second, fmt.dw_valid_bits_per_sample
            ));
            return APOERR_FORMAT_NOT_SUPPORTED;
        }
    }
    inner.reload_if_needed(inner.channels, inner.sample_rate);
    inner.locked = true;
    apo_trace(&format!("LockForProcess S_OK page={}", inner.page.is_some()));
    S_OK
}
unsafe extern "system" fn cfg_unlock(this: *mut c_void) -> i32 {
    // SAFETY: valid APO object at `OFF_CFG`.
    let base = unsafe { SpeakerGuardApo::from_iface(this, OFF_CFG) };
    // SAFETY: COM serializes UnlockForProcess after RT calls stop.
    let inner = unsafe { &mut *(*base).inner.get() };
    inner.locked = false;
    S_OK
}

unsafe extern "system" fn rt_qi(this: *mut c_void, riid: *const Guid, ppv: *mut *mut c_void) -> i32 {
    // SAFETY: `this` is at `OFF_RT`.
    unsafe { SpeakerGuardApo::qi_base(SpeakerGuardApo::from_iface(this, OFF_RT), riid, ppv) }
}
unsafe extern "system" fn rt_add_ref(this: *mut c_void) -> u32 {
    // SAFETY: `this` is at `OFF_RT`.
    unsafe { SpeakerGuardApo::add_ref_base(SpeakerGuardApo::from_iface(this, OFF_RT)) }
}
unsafe extern "system" fn rt_release(this: *mut c_void) -> u32 {
    // SAFETY: `this` is at `OFF_RT`.
    unsafe { SpeakerGuardApo::release_base(SpeakerGuardApo::from_iface(this, OFF_RT)) }
}
unsafe extern "system" fn rt_apo_process(
    this: *mut c_void,
    num_in: u32,
    pp_in: *mut *mut ApoConnectionProperty,
    num_out: u32,
    pp_out: *mut *mut ApoConnectionProperty,
) {
    if num_in == 0 || num_out == 0 || pp_in.is_null() || pp_out.is_null() {
        return;
    }
    // SAFETY: valid object at `OFF_RT`; COM guarantees exclusive RT access while locked.
    let base = unsafe { SpeakerGuardApo::from_iface(this, OFF_RT) };
    let inner = unsafe { &mut *(*base).inner.get() };
    let (in_prop, out_prop) = unsafe { (*pp_in, *pp_out) };
    if in_prop.is_null() || out_prop.is_null() {
        return;
    }
    // SAFETY: valid connection property structs.
    let frames = unsafe { (*in_prop).u32_valid_frame_count } as usize;
    let in_flags = unsafe { (*in_prop).u32_buffer_flags };
    if apo_trace_enabled() && !inner.rt_traced.swap(true, Ordering::Relaxed) {
        apo_trace(&format!(
            "APOProcess FIRST_CALL frames={frames} in_flags={in_flags} page={}",
            inner.page.is_some()
        ));
    }
    let ch = inner.channels as usize;
    let samples = frames.saturating_mul(ch);
    let in_ptr = unsafe { (*in_prop).p_buffer } as *const f32;
    let out_ptr = unsafe { (*out_prop).p_buffer } as *mut f32;

    if out_ptr.is_null() || samples == 0 {
        unsafe {
            (*out_prop).u32_valid_frame_count = frames as u32;
            (*out_prop).u32_buffer_flags = BUFFER_SILENT;
        }
        if let Some(pg) = &inner.page {
            pg.beat(0, inner.engine.last_health());
        }
        return;
    }

    // SAFETY: Windows Audio Engine guarantees `out_ptr` holds `samples` writable f32s.
    let out_slice = unsafe { core::slice::from_raw_parts_mut(out_ptr, samples) };
    if in_flags == BUFFER_SILENT || in_flags == BUFFER_INVALID || in_ptr.is_null() {
        out_slice.fill(0.0);
        // Still advance thermal cooling and heartbeat on silent quanta (zero stack buffers).
        let _ = inner.engine.process_silence_f32(out_slice, frames, inner.page.as_ref());
        unsafe {
            (*out_prop).u32_valid_frame_count = frames as u32;
            (*out_prop).u32_buffer_flags = BUFFER_VALID;
        }
        return;
    }

    // In-place or out-of-place (uses engine's heap-allocated scratch, zero stack buffers).
    if core::ptr::eq(in_ptr, out_ptr) {
        let _ = inner.engine.process_in_place_f32(out_slice, frames, inner.page.as_ref());
    } else {
        // SAFETY: `in_ptr` and `out_ptr` do not alias and hold `samples` f32s.
        let in_slice = unsafe { core::slice::from_raw_parts(in_ptr, samples) };
        let _ = inner.engine.process_interleaved_f32(in_slice, out_slice, frames, inner.page.as_ref());
    }

    unsafe {
        (*out_prop).u32_valid_frame_count = frames as u32;
        (*out_prop).u32_buffer_flags = BUFFER_VALID;
    }
}
unsafe extern "system" fn rt_calc_input_frames(_this: *mut c_void, out_frames: u32) -> u32 {
    out_frames
}
unsafe extern "system" fn rt_calc_output_frames(_this: *mut c_void, in_frames: u32) -> u32 {
    in_frames
}

unsafe extern "system" fn fx2_qi(this: *mut c_void, riid: *const Guid, ppv: *mut *mut c_void) -> i32 {
    // SAFETY: `this` is at `OFF_FX2`.
    unsafe { SpeakerGuardApo::qi_base(SpeakerGuardApo::from_iface(this, OFF_FX2), riid, ppv) }
}
unsafe extern "system" fn fx2_add_ref(this: *mut c_void) -> u32 {
    // SAFETY: `this` is at `OFF_FX2`.
    unsafe { SpeakerGuardApo::add_ref_base(SpeakerGuardApo::from_iface(this, OFF_FX2)) }
}
unsafe extern "system" fn fx2_release(this: *mut c_void) -> u32 {
    // SAFETY: `this` is at `OFF_FX2`.
    unsafe { SpeakerGuardApo::release_base(SpeakerGuardApo::from_iface(this, OFF_FX2)) }
}
unsafe extern "system" fn fx2_get_effects_list(
    _this: *mut c_void,
    pp_effects: *mut *mut Guid,
    pc_effects: *mut u32,
    _event: *mut c_void,
) -> i32 {
    if pp_effects.is_null() || pc_effects.is_null() {
        return E_POINTER;
    }
    // SAFETY: allocate one GUID via CoTaskMemAlloc freed by caller with CoTaskMemFree.
    let buf = unsafe { CoTaskMemAlloc(core::mem::size_of::<Guid>()) }.cast::<Guid>();
    if buf.is_null() {
        unsafe {
            *pp_effects = core::ptr::null_mut();
            *pc_effects = 0;
        }
        return E_OUTOFMEMORY;
    }
    // SAFETY: valid newly allocated GUID buffer and non-null out pointers.
    unsafe {
        *buf = AUDIO_EFFECT_TYPE_SPEAKER_PROTECTION;
        *pp_effects = buf;
        *pc_effects = 1;
    }
    S_OK
}

static APO_VTBL: IApoVtbl = IApoVtbl {
    query_interface: apo_qi,
    add_ref: apo_add_ref,
    release: apo_release,
    reset: apo_reset,
    get_latency: apo_get_latency,
    get_registration_properties: apo_get_reg_props,
    initialize: apo_initialize,
    is_input_format_supported: apo_is_format_supported,
    is_output_format_supported: apo_is_format_supported,
    get_input_channel_count: apo_get_input_channels,
};

static CFG_VTBL: IApoConfigVtbl = IApoConfigVtbl {
    query_interface: cfg_qi,
    add_ref: cfg_add_ref,
    release: cfg_release,
    lock_for_process: cfg_lock,
    unlock_for_process: cfg_unlock,
};

static RT_VTBL: IApoRtVtbl = IApoRtVtbl {
    query_interface: rt_qi,
    add_ref: rt_add_ref,
    release: rt_release,
    apo_process: rt_apo_process,
    calc_input_frames: rt_calc_input_frames,
    calc_output_frames: rt_calc_output_frames,
};

static FX2_VTBL: IAudioSystemEffects2Vtbl = IAudioSystemEffects2Vtbl {
    query_interface: fx2_qi,
    add_ref: fx2_add_ref,
    release: fx2_release,
    get_effects_list: fx2_get_effects_list,
};

#[repr(C)]
struct StaticClassFactory {
    vtbl: *const IClassFactoryVtbl,
}

// SAFETY: immutable static COM class factory singleton.
unsafe impl Sync for StaticClassFactory {}

unsafe extern "system" fn cf_qi(this: *mut c_void, riid: *const Guid, ppv: *mut *mut c_void) -> i32 {
    if ppv.is_null() || riid.is_null() {
        return E_POINTER;
    }
    // SAFETY: checked non-null.
    let iid = unsafe { *riid };
    if iid == IID_IUNKNOWN || iid == IID_ICLASS_FACTORY {
        // SAFETY: static singleton outlives DLL.
        unsafe { *ppv = this };
        S_OK
    } else {
        apo_trace(&format!("CF::QI E_NOINTERFACE {}", fmt_guid(&iid)));
        // SAFETY: out-pointer verified non-null.
        unsafe { *ppv = core::ptr::null_mut() };
        E_NOINTERFACE
    }
}
unsafe extern "system" fn cf_add_ref(_this: *mut c_void) -> u32 {
    2
}
unsafe extern "system" fn cf_release(_this: *mut c_void) -> u32 {
    1
}
unsafe extern "system" fn cf_create_instance(
    _this: *mut c_void,
    outer: *mut c_void,
    riid: *const Guid,
    ppv: *mut *mut c_void,
) -> i32 {
    if ppv.is_null() || riid.is_null() {
        return E_POINTER;
    }
    // SAFETY: checked non-null.
    let iid = unsafe { *riid };
    apo_trace(&format!("CF::CreateInstance outer={:?} riid={}", outer, fmt_guid(&iid)));
    if !outer.is_null() {
        // Per COM aggregation rules, aggregated creation must request IID_IUnknown
        // and receives the inner object's non-delegating IUnknown pointer.
        if iid != IID_IUNKNOWN {
            // SAFETY: out-pointer verified non-null.
            unsafe { *ppv = core::ptr::null_mut() };
            return CLASS_E_NOAGGREGATION;
        }
        let obj = SpeakerGuardApo::create_default_with_outer(outer.cast::<ComUnknown>());
        // SAFETY: return non-delegating IUnknown with initial refcount 1.
        unsafe { *ppv = obj.cast::<u8>().add(OFF_ND).cast::<c_void>() };
        return S_OK;
    }
    let obj = SpeakerGuardApo::create_default();
    // SAFETY: `obj` has refcount 1; `qi_nondelegating` bumps refcount if supported, then we release our creation ref.
    let hr = unsafe { SpeakerGuardApo::qi_nondelegating(obj, riid, ppv) };
    // SAFETY: drop initial refcount 1 (destroys object on QI failure, leaves refcount 1 on success).
    unsafe { SpeakerGuardApo::release_nondelegating(obj) };
    hr
}
unsafe extern "system" fn cf_lock_server(_this: *mut c_void, lock: i32) -> i32 {
    if lock != 0 {
        SERVER_LOCKS.fetch_add(1, Ordering::Relaxed);
    } else {
        SERVER_LOCKS.fetch_sub(1, Ordering::Relaxed);
    }
    S_OK
}

static CF_VTBL: IClassFactoryVtbl = IClassFactoryVtbl {
    query_interface: cf_qi,
    add_ref: cf_add_ref,
    release: cf_release,
    create_instance: cf_create_instance,
    lock_server: cf_lock_server,
};

static CLASS_FACTORY: StaticClassFactory = StaticClassFactory { vtbl: &CF_VTBL };

/// COM entry point backing `DllGetClassObject`.
///
/// # Safety
/// Must be called with valid COM pointers per `DllGetClassObject` ABI.
pub unsafe fn dll_get_class_object(rclsid: *const Guid, riid: *const Guid, ppv: *mut *mut c_void) -> i32 {
    if ppv.is_null() || rclsid.is_null() || riid.is_null() {
        return E_POINTER;
    }
    // SAFETY: checked non-null.
    if unsafe { *rclsid } != CLSID_AURORA_SGV2_APO {
        // SAFETY: checked non-null.
        unsafe { *ppv = core::ptr::null_mut() };
        return CLASS_E_CLASSNOTAVAILABLE;
    }
    // SAFETY: static class factory pointer.
    apo_trace(&format!("DllGetClassObject riid={}", fmt_guid(unsafe { &*riid })));
    unsafe { cf_qi((&CLASS_FACTORY as *const StaticClassFactory).cast_mut().cast(), riid, ppv) }
}

/// COM entry point backing `DllCanUnloadNow`.
pub fn dll_can_unload_now() -> i32 {
    if LIVE_OBJECTS.load(Ordering::Acquire) == 0 && SERVER_LOCKS.load(Ordering::Acquire) == 0 {
        S_OK
    } else {
        S_FALSE
    }
}

/// Self-test helper: exercises the COM APO object with synthetic frames and
/// returns the resulting `Health` bitmask (0 on healthy protection).
pub fn self_test_apo(params_path: &str, page_path: &str, frames: usize) -> u32 {
    let obj = SpeakerGuardApo::create_with_paths(params_path.into(), page_path.into());
    let mut cfg_ptr: *mut c_void = core::ptr::null_mut();
    let mut rt_ptr: *mut c_void = core::ptr::null_mut();
    // SAFETY: valid freshly created COM object.
    let hr_cfg = unsafe { apo_qi(obj.cast(), &IID_IAPO_CONFIGURATION, &mut cfg_ptr) };
    let hr_rt = unsafe { apo_qi(obj.cast(), &IID_IAPO_RT, &mut rt_ptr) };
    if hr_cfg != S_OK || hr_rt != S_OK || cfg_ptr.is_null() || rt_ptr.is_null() {
        // SAFETY: clean up refs.
        unsafe { apo_release(obj.cast()) };
        return sgv2_core::Health::FAILSAFE | sgv2_core::Health::NO_PARAMS;
    }

    let mut desc = ApoConnectionDescriptor {
        r#type: 0,
        p_buffer: 0,
        u32_max_frame_count: frames as u32,
        p_format: core::ptr::null_mut(),
        u32_signature: u32::from_be_bytes(*b"ACDS"),
    };
    let mut desc_ptr = &mut desc as *mut ApoConnectionDescriptor;
    // SAFETY: valid descriptors and COM interface pointer.
    let hr_lock = unsafe { cfg_lock(cfg_ptr, 1, &mut desc_ptr, 1, &mut desc_ptr) };
    let health = if hr_lock == S_OK {
        let mut buf = vec![0.25f32; frames * 2];
        let mut prop = ApoConnectionProperty {
            p_buffer: buf.as_mut_ptr() as usize,
            u32_valid_frame_count: frames as u32,
            u32_buffer_flags: BUFFER_VALID,
            u32_signature: u32::from_be_bytes(*b"ACPS"),
        };
        let mut prop_ptr = &mut prop as *mut ApoConnectionProperty;
        // SAFETY: valid RT interface pointer and buffer.
        unsafe {
            rt_apo_process(rt_ptr, 1, &mut prop_ptr, 1, &mut prop_ptr);
            cfg_unlock(cfg_ptr);
            (*(*obj).inner.get()).engine.last_health().0
        }
    } else {
        sgv2_core::Health::FAILSAFE | sgv2_core::Health::NO_PARAMS
    };

    // SAFETY: release all three acquired COM references.
    unsafe {
        rt_release(rt_ptr);
        cfg_release(cfg_ptr);
        apo_release(obj.cast());
    }
    health
}
