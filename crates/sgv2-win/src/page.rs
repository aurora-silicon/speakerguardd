// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! Windows shared-memory engine page and lock-free thermal hand-off slots.
//!
//! Layout matches `sgv2-lv2::page` (LAYOUT 3):
//!   offset 0     PageHeader (one 4 KiB page; atomic heartbeat + handoff slots)
//!   offset 4096  Ring<Telemetry, RING>
//!
//! On Windows, backed by `CreateFileMappingW` / `MapViewOfFile` (using an
//! explicit file under `C:\ProgramData\AuroraSilicon\speakerguardd\engine.shm`
//! so `LocalSystem` supervisor and `audiodg.exe` APO share one mapping without
//! requiring global-namespace privileges) and `QueryPerformanceCounter` /
//! `QueryUnbiasedInterruptTime` monotonic timestamps.
//! On non-Windows hosts (for `cargo test --workspace`), backed by a heap-allocated
//! page-aligned buffer or file so all engine/supervisor tests run cross-platform.

use core::sync::atomic::{fence, AtomicI32, AtomicU32, AtomicU64, Ordering};
use std::path::Path;

use sgv2_core::ring::Ring;
use sgv2_core::{HandOff, Health, Telemetry, HANDOFF_NODES, MAX_CHANNELS};

pub const MAGIC: u64 = u64::from_le_bytes(*b"SGV2ENG1");
pub const LAYOUT: u32 = 3;
pub const RING: usize = 256;
pub const HEADER_BYTES: usize = 4096;
pub const PAGE_BYTES: usize = HEADER_BYTES + core::mem::size_of::<Ring<Telemetry, RING>>();

pub const AMPS_HELD: u32 = 1;
pub const AMPS_PLAYING: u32 = 2;
pub const AMPS_STALE_NS: u64 = 500_000_000;
pub const SENSE_BIND_STALE_NS: u64 = 500_000_000;
pub const DRIVE_CAP_STALE_NS: u64 = 500_000_000;

pub const DEFAULT_DATA_DIR: &str = r"C:\ProgramData\AuroraSilicon\speakerguardd";
pub const DEFAULT_PARAMS_PATH: &str = r"C:\ProgramData\AuroraSilicon\speakerguardd\params.bin";
pub const DEFAULT_ENGINE_PAGE_PATH: &str = r"C:\ProgramData\AuroraSilicon\speakerguardd\engine.shm";
pub const DEFAULT_THERMAL_PATH: &str = r"C:\ProgramData\AuroraSilicon\speakerguardd\thermal.bin";
pub const DEFAULT_TUNING_DIRS: &[&str] = &[
    r"C:\Windows\System32\drivers\aurora-firmware\apple\audio-tuning",
    r"C:\ProgramData\AuroraSilicon\speakerguardd\tuning",
];
pub const WINDOWS_ESP_ROOTS: &[&str] = &[r"S:\", r"Y:\", r"Z:\", r"E:\", r"F:\", r"V:\"];

const SLOT_HEADER: usize = 4;
const SLOT_WORDS: usize = SLOT_HEADER + MAX_CHANNELS * HANDOFF_NODES + MAX_CHANNELS;

/// Seqlocked atomic thermal hand-off slot, wire-compatible with `sgv2_lv2::handoff::Slot`.
#[repr(C)]
pub struct Slot {
    seq: AtomicU64,
    words: [AtomicU64; SLOT_WORDS],
}

impl Default for Slot {
    fn default() -> Self {
        Self::new()
    }
}

impl Slot {
    pub const fn new() -> Self {
        Slot { seq: AtomicU64::new(0), words: [const { AtomicU64::new(0) }; SLOT_WORDS] }
    }

    /// Real-time safe publish with an explicit monotonic timestamp (`t_ns`).
    pub fn publish_at(&self, s: &HandOff, t_ns: u64) {
        let seq = self.seq.load(Ordering::Relaxed);
        if seq & 1 == 1 {
            return;
        }
        if self.seq.compare_exchange(seq, seq.wrapping_add(1), Ordering::Acquire, Ordering::Relaxed).is_err() {
            return;
        }
        fence(Ordering::Release);
        let w = &self.words;
        w[0].store(s.kind as u64, Ordering::Relaxed);
        w[1].store(s.channels as u64, Ordering::Relaxed);
        w[2].store(s.sample_rate as u64, Ordering::Relaxed);
        w[3].store(t_ns, Ordering::Relaxed);
        let mut idx = SLOT_HEADER;
        for ch in 0..MAX_CHANNELS {
            for n in 0..HANDOFF_NODES {
                w[idx].store(s.node[ch][n].to_bits(), Ordering::Relaxed);
                idx += 1;
            }
        }
        for ch in 0..MAX_CHANNELS {
            w[idx].store(s.gain[ch].to_bits(), Ordering::Relaxed);
            idx += 1;
        }
        self.seq.store(seq.wrapping_add(2), Ordering::Release);
    }

    /// Read the latest consistent record and its publish timestamp (`t_ns`).
    pub fn read(&self) -> Option<(HandOff, u64)> {
        self.read_raw()
    }

    /// Read the latest consistent record and its publish timestamp (`t_ns`).
    pub fn read_raw(&self) -> Option<(HandOff, u64)> {
        for _ in 0..8 {
            let s1 = self.seq.load(Ordering::Acquire);
            if s1 == 0 || s1 & 1 == 1 {
                return None;
            }
            let w = &self.words;
            let mut rec = HandOff::EMPTY;
            rec.kind = w[0].load(Ordering::Relaxed) as u32;
            rec.channels = w[1].load(Ordering::Relaxed) as u32;
            rec.sample_rate = w[2].load(Ordering::Relaxed) as u32;
            let t_ns = w[3].load(Ordering::Relaxed);
            let mut idx = SLOT_HEADER;
            for ch in 0..MAX_CHANNELS {
                for n in 0..HANDOFF_NODES {
                    rec.node[ch][n] = f64::from_bits(w[idx].load(Ordering::Relaxed));
                    idx += 1;
                }
            }
            for ch in 0..MAX_CHANNELS {
                rec.gain[ch] = f64::from_bits(w[idx].load(Ordering::Relaxed));
                idx += 1;
            }
            fence(Ordering::Acquire);
            let s2 = self.seq.load(Ordering::Acquire);
            if s1 == s2 {
                return Some((rec, t_ns));
            }
        }
        None
    }

    /// Latest record and its age in seconds relative to `now_ns`.
    pub fn latest_at(&self, now_ns: u64) -> Option<(HandOff, f64)> {
        let (rec, t_ns) = self.read_raw()?;
        let age_ns = now_ns.saturating_sub(t_ns);
        Some((rec, age_ns as f64 * 1e-9))
    }
}

/// Shared-memory page header. Layout matches `sgv2_lv2::page::PageHeader`.
#[repr(C)]
pub struct PageHeader {
    pub magic: AtomicU64,
    pub layout: AtomicU32,
    pub params_crc: AtomicU32,
    pub latency: AtomicU32,
    pub channels: AtomicU32,
    pub sense: AtomicU32,
    pub pid: AtomicU32,
    pub seq: AtomicU64,
    pub frames: AtomicU64,
    pub mono_ns: AtomicU64,
    pub health: AtomicU32,
    pub sense_delay: AtomicI32,
    pub min_gain_bits: AtomicU32,
    pub saved: Slot,
    pub provided: Slot,
    pub provided_crc: AtomicU32,
    pub amps: AtomicU32,
    pub amps_ns: AtomicU64,
    pub wake_frames: AtomicU32,
    pub wakes: AtomicU32,
    pub wake_overflow: AtomicU64,
    pub sense_bind_crc: AtomicU32,
    pub sense_bind_ns: AtomicU64,
    pub sense_bound: AtomicU32,
    pub drive_cap: AtomicU64,
    pub drive_cap_ns: AtomicU64,
    pub drive_cap_ack: AtomicU64,
}

const _: () = assert!(core::mem::size_of::<PageHeader>() <= HEADER_BYTES);

/// Monotonic nanoseconds since boot (counts across sleep on Windows via QPC).
#[cfg(target_os = "windows")]
pub fn mono_ns() -> u64 {
    use core::sync::atomic::AtomicU64;
    #[link(name = "kernel32")]
    extern "system" {
        fn QueryPerformanceCounter(lpPerformanceCount: *mut i64) -> i32;
        fn QueryPerformanceFrequency(lpFrequency: *mut i64) -> i32;
    }
    static FREQ: AtomicU64 = AtomicU64::new(0);
    let mut freq = FREQ.load(Ordering::Relaxed);
    if freq == 0 {
        let mut f = 0i64;
        // SAFETY: valid out-pointer to stack i64.
        unsafe { QueryPerformanceFrequency(&mut f) };
        freq = (f as u64).max(1);
        FREQ.store(freq, Ordering::Relaxed);
    }
    let mut cnt = 0i64;
    // SAFETY: valid out-pointer to stack i64.
    unsafe { QueryPerformanceCounter(&mut cnt) };
    let ticks = cnt.max(0) as u128;
    ((ticks * 1_000_000_000u128) / freq as u128) as u64
}

#[cfg(not(target_os = "windows"))]
pub fn mono_ns() -> u64 {
    use std::sync::OnceLock;
    use std::time::Instant;
    static EPOCH: OnceLock<Instant> = OnceLock::new();
    let start = EPOCH.get_or_init(Instant::now);
    u64::try_from(start.elapsed().as_nanos()).unwrap_or(u64::MAX)
}

/// Alias matching `sgv2_lv2::handoff::boottime_ns` for shared `thermal` logic.
pub fn boottime_ns() -> u64 {
    mono_ns()
}

fn min_gain(t: &Telemetry, channels: usize) -> f32 {
    if channels == 0 {
        return t.channels.iter().map(|c| c.gain).filter(|g| g.is_finite()).fold(1.0f32, f32::min);
    }
    let mut m = 1.0f32;
    for c in &t.channels[..channels.min(t.channels.len())] {
        if !c.gain.is_finite() {
            return f32::NAN;
        }
        m = m.min(c.gain);
    }
    m
}

/// Shared memory engine page handle.
pub struct EnginePage {
    base: *mut u8,
    len: usize,
    #[cfg(target_os = "windows")]
    file_handle: *mut core::ffi::c_void,
    #[cfg(target_os = "windows")]
    mapping_handle: *mut core::ffi::c_void,
    #[cfg(not(target_os = "windows"))]
    _owned: Option<Box<[u8]>>,
}

// SAFETY: accessed only through atomics and the seqlocked ring.
unsafe impl Send for EnginePage {}
// SAFETY: all interior fields use atomic synchronization.
unsafe impl Sync for EnginePage {}

#[cfg(target_os = "windows")]
mod win_shm {
    use core::ffi::c_void;
    use std::os::windows::ffi::OsStrExt;
    use std::path::Path;

    pub const INVALID_HANDLE_VALUE: *mut c_void = -1isize as *mut c_void;
    const GENERIC_READ: u32 = 0x8000_0000;
    const GENERIC_WRITE: u32 = 0x4000_0000;
    const FILE_SHARE_READ: u32 = 0x0000_0001;
    const FILE_SHARE_WRITE: u32 = 0x0000_0002;
    const FILE_SHARE_DELETE: u32 = 0x0000_0004;
    const OPEN_EXISTING: u32 = 3;
    const OPEN_ALWAYS: u32 = 4;
    const FILE_ATTRIBUTE_NORMAL: u32 = 0x80;
    const PAGE_READWRITE: u32 = 0x04;
    const FILE_MAP_WRITE: u32 = 0x0002;
    const FILE_MAP_READ: u32 = 0x0004;
    const FILE_BEGIN: u32 = 0;
    const SDDL_REVISION_1: u32 = 1;
    const SE_FILE_OBJECT: u32 = 1;
    const DACL_SECURITY_INFORMATION: u32 = 0x0000_0004;
    const LABEL_SECURITY_INFORMATION: u32 = 0x0000_0010;
    const WRITE_DAC: u32 = 0x0004_0000;
    const WRITE_OWNER: u32 = 0x0008_0000;

    #[repr(C)]
    struct SecurityAttributes {
        n_length: u32,
        lp_security_descriptor: *mut c_void,
        b_inherit_handle: i32,
    }

    #[link(name = "advapi32")]
    extern "system" {
        fn ConvertStringSecurityDescriptorToSecurityDescriptorW(
            string_sd: *const u16,
            rev: u32,
            sd: *mut *mut c_void,
            sd_size: *mut u32,
        ) -> i32;
        fn GetSecurityDescriptorDacl(
            sd: *mut c_void,
            dacl_present: *mut i32,
            dacl: *mut *mut c_void,
            dacl_defaulted: *mut i32,
        ) -> i32;
        fn GetSecurityDescriptorSacl(
            sd: *mut c_void,
            sacl_present: *mut i32,
            sacl: *mut *mut c_void,
            sacl_defaulted: *mut i32,
        ) -> i32;
        fn SetSecurityInfo(
            handle: *mut c_void,
            object_type: u32,
            security_info: u32,
            owner: *mut c_void,
            group: *mut c_void,
            dacl: *mut c_void,
            sacl: *mut c_void,
        ) -> u32;
    }

    #[link(name = "kernel32")]
    extern "system" {
        fn LocalFree(hMem: *mut c_void) -> *mut c_void;
        fn CreateFileW(
            lpFileName: *const u16,
            dwDesiredAccess: u32,
            dwShareMode: u32,
            lpSecurityAttributes: *mut c_void,
            dwCreationDisposition: u32,
            dwFlagsAndAttributes: u32,
            hTemplateFile: *mut c_void,
        ) -> *mut c_void;
        fn SetFilePointerEx(
            hFile: *mut c_void,
            liDistanceToMove: i64,
            lpNewFilePointer: *mut i64,
            dwMoveMethod: u32,
        ) -> i32;
        fn SetEndOfFile(hFile: *mut c_void) -> i32;
        fn GetFileSizeEx(hFile: *mut c_void, lpFileSize: *mut i64) -> i32;
        fn CreateFileMappingW(
            hFile: *mut c_void,
            lpAttributes: *mut c_void,
            flProtect: u32,
            dwMaximumSizeHigh: u32,
            dwMaximumSizeLow: u32,
            lpName: *const u16,
        ) -> *mut c_void;
        fn MapViewOfFile(
            hFileMappingObject: *mut c_void,
            dwDesiredAccess: u32,
            dwFileOffsetHigh: u32,
            dwFileOffsetLow: u32,
            dwNumberOfBytesToMap: usize,
        ) -> *mut c_void;
        fn UnmapViewOfFile(lpBaseAddress: *const c_void) -> i32;
        fn VirtualLock(lpAddress: *mut c_void, dwSize: usize) -> i32;
        fn CloseHandle(hObject: *mut c_void) -> i32;
    }

    fn wide(p: &Path) -> Vec<u16> {
        p.as_os_str().encode_wide().chain(core::iter::once(0)).collect()
    }

    pub fn map_file(path: &Path, len: usize, create: bool) -> std::io::Result<(*mut u8, *mut c_void, *mut c_void)> {
        if create {
            if let Some(parent) = path.parent() {
                std::fs::create_dir_all(parent)?;
            }
        }
        let wpath = wide(path);
        let disp = if create { OPEN_ALWAYS } else { OPEN_EXISTING };
        // Grant SYSTEM + Administrators full control, and LOCAL SERVICE (audiodg.exe)
        // + ALL APPLICATION PACKAGES read/write so the sAPO can map engine.shm directly.
        let mut sd_ptr: *mut c_void = core::ptr::null_mut();
        let mut sa = SecurityAttributes {
            n_length: core::mem::size_of::<SecurityAttributes>() as u32,
            lp_security_descriptor: core::ptr::null_mut(),
            b_inherit_handle: 0,
        };
        if create {
            let sddl: Vec<u16> =
                "D:(A;;GA;;;SY)(A;;GA;;;BA)(A;;GRGW;;;LS)(A;;GRGW;;;RC)(A;;GRGW;;;AC)S:(ML;;NW;;;LW)\0"
                    .encode_utf16()
                    .collect();
            // SAFETY: valid NUL-terminated SDDL string and out pointer.
            if unsafe {
                ConvertStringSecurityDescriptorToSecurityDescriptorW(
                    sddl.as_ptr(),
                    SDDL_REVISION_1,
                    &mut sd_ptr,
                    core::ptr::null_mut(),
                )
            } != 0
            {
                sa.lp_security_descriptor = sd_ptr;
            }
        }
        let sa_ptr = if !sa.lp_security_descriptor.is_null() {
            (&mut sa as *mut SecurityAttributes).cast::<c_void>()
        } else {
            core::ptr::null_mut()
        };
        let desired = if create {
            GENERIC_READ | GENERIC_WRITE | WRITE_DAC | WRITE_OWNER
        } else {
            GENERIC_READ | GENERIC_WRITE
        };
        // SAFETY: valid NUL-terminated UTF-16 path and Win32 flags.
        let mut fh = unsafe {
            CreateFileW(
                wpath.as_ptr(),
                desired,
                FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                sa_ptr,
                disp,
                FILE_ATTRIBUTE_NORMAL,
                core::ptr::null_mut(),
            )
        };
        if (fh == INVALID_HANDLE_VALUE || fh.is_null()) && create {
            // Fallback without WRITE_DAC/WRITE_OWNER if called from an unprivileged context (e.g. APO).
            // SAFETY: valid NUL-terminated UTF-16 path and Win32 flags.
            fh = unsafe {
                CreateFileW(
                    wpath.as_ptr(),
                    GENERIC_READ | GENERIC_WRITE,
                    FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                    core::ptr::null_mut(),
                    disp,
                    FILE_ATTRIBUTE_NORMAL,
                    core::ptr::null_mut(),
                )
            };
        } else if !sd_ptr.is_null() {
            // Also apply the DACL and Low Mandatory Label onto a pre-existing engine.shm
            // so `audiodg.exe` (LOCAL SERVICE / restricted / Low-IL) always has RW.
            let mut present = 0i32;
            let mut defaulted = 0i32;
            let mut dacl = core::ptr::null_mut();
            // SAFETY: `sd_ptr` was returned by ConvertStringSecurityDescriptorToSecurityDescriptorW.
            if unsafe { GetSecurityDescriptorDacl(sd_ptr, &mut present, &mut dacl, &mut defaulted) } != 0
                && present != 0
            {
                // SAFETY: applying DACL to opened file handle.
                unsafe {
                    SetSecurityInfo(
                        fh,
                        SE_FILE_OBJECT,
                        DACL_SECURITY_INFORMATION,
                        core::ptr::null_mut(),
                        core::ptr::null_mut(),
                        dacl,
                        core::ptr::null_mut(),
                    )
                };
            }
            let mut sacl_present = 0i32;
            let mut sacl_defaulted = 0i32;
            let mut sacl = core::ptr::null_mut();
            // SAFETY: `sd_ptr` holds the S:(ML;;NW;;;LW) mandatory label SACL.
            if unsafe { GetSecurityDescriptorSacl(sd_ptr, &mut sacl_present, &mut sacl, &mut sacl_defaulted) } != 0
                && sacl_present != 0
            {
                // SAFETY: applying Low Mandatory Label to opened file handle.
                unsafe {
                    SetSecurityInfo(
                        fh,
                        SE_FILE_OBJECT,
                        LABEL_SECURITY_INFORMATION,
                        core::ptr::null_mut(),
                        core::ptr::null_mut(),
                        core::ptr::null_mut(),
                        sacl,
                    )
                };
            }
        }
        if !sd_ptr.is_null() {
            // SAFETY: freeing security descriptor allocated by Advapi32.
            unsafe { LocalFree(sd_ptr) };
        }
        if fh == INVALID_HANDLE_VALUE || fh.is_null() {
            return Err(std::io::Error::last_os_error());
        }
        if create {
            let mut cur_size = 0i64;
            // SAFETY: valid file handle and out-pointer.
            let ok = unsafe { GetFileSizeEx(fh, &mut cur_size) };
            if ok == 0 || (cur_size as usize) < len {
                // SAFETY: resize file to PAGE_BYTES.
                let moved = unsafe { SetFilePointerEx(fh, len as i64, core::ptr::null_mut(), FILE_BEGIN) };
                let ended = if moved != 0 { unsafe { SetEndOfFile(fh) } } else { 0 };
                if ended == 0 {
                    let err = std::io::Error::last_os_error();
                    // SAFETY: closing just-opened handle on error.
                    unsafe { CloseHandle(fh) };
                    return Err(err);
                }
            }
        } else {
            let mut cur_size = 0i64;
            // SAFETY: valid file handle.
            let ok = unsafe { GetFileSizeEx(fh, &mut cur_size) };
            if ok == 0 || (cur_size as usize) < len {
                // SAFETY: closing just-opened handle on error.
                unsafe { CloseHandle(fh) };
                return Err(std::io::Error::other("engine page too small"));
            }
        }
        let hi = ((len as u64) >> 32) as u32;
        let lo = (len as u64 & 0xFFFF_FFFF) as u32;
        // SAFETY: creating shared anonymous file mapping backed by `fh`.
        let mh = unsafe { CreateFileMappingW(fh, core::ptr::null_mut(), PAGE_READWRITE, hi, lo, core::ptr::null()) };
        if mh.is_null() {
            let err = std::io::Error::last_os_error();
            // SAFETY: closing handle on error.
            unsafe { CloseHandle(fh) };
            return Err(err);
        }
        // SAFETY: mapping the entire section read/write (no WRITE_DAC/OWNER required).
        let view = unsafe { MapViewOfFile(mh, FILE_MAP_READ | FILE_MAP_WRITE, 0, 0, len) };
        if view.is_null() {
            let err = std::io::Error::last_os_error();
            // SAFETY: closing handles on error.
            unsafe {
                CloseHandle(mh);
                CloseHandle(fh);
            }
            return Err(err);
        }
        // Best-effort lock pages into working set so RT thread never faults.
        // SAFETY: view is valid for `len` bytes.
        unsafe { VirtualLock(view, len) };
        Ok((view.cast::<u8>(), fh, mh))
    }

    pub unsafe fn unmap(base: *mut u8, fh: *mut c_void, mh: *mut c_void) {
        if !base.is_null() {
            // SAFETY: caller guarantees `base` came from `MapViewOfFile`.
            unsafe { UnmapViewOfFile(base.cast()) };
        }
        if !mh.is_null() {
            // SAFETY: caller guarantees valid mapping handle.
            unsafe { CloseHandle(mh) };
        }
        if !fh.is_null() && fh != INVALID_HANDLE_VALUE {
            // SAFETY: caller guarantees valid file handle.
            unsafe { CloseHandle(fh) };
        }
    }
}

impl EnginePage {
    /// Open an existing shared-memory engine page file (APO side).
    pub fn open(path: impl AsRef<Path>) -> std::io::Result<Self> {
        #[cfg(target_os = "windows")]
        {
            let (base, fh, mh) = win_shm::map_file(path.as_ref(), PAGE_BYTES, false)?;
            Ok(EnginePage { base, len: PAGE_BYTES, file_handle: fh, mapping_handle: mh })
        }
        #[cfg(not(target_os = "windows"))]
        {
            let _ = path;
            Ok(Self::new_in_memory())
        }
    }

    /// Create (or open, zero-initialising only if not already live) the
    /// shared-memory engine page (supervisor side).
    pub fn create(path: impl AsRef<Path>) -> std::io::Result<Self> {
        #[cfg(target_os = "windows")]
        {
            let (base, fh, mh) = win_shm::map_file(path.as_ref(), PAGE_BYTES, true)?;
            // Preserve an already-valid header if `audiodg.exe` opened the page
            // before a supervisor restart.
            let page = EnginePage { base, len: PAGE_BYTES, file_handle: fh, mapping_handle: mh };
            let h = page.header();
            if h.magic.load(Ordering::Acquire) != MAGIC || h.layout.load(Ordering::Relaxed) != LAYOUT {
                // SAFETY: mapped view is `PAGE_BYTES` writable bytes.
                unsafe { core::ptr::write_bytes(base, 0, PAGE_BYTES) };
            }
            Ok(page)
        }
        #[cfg(not(target_os = "windows"))]
        {
            let p = path.as_ref();
            if let Some(parent) = p.parent() {
                let _ = std::fs::create_dir_all(parent);
            }
            std::fs::write(p, vec![0u8; PAGE_BYTES])?;
            Ok(Self::new_in_memory())
        }
    }

    /// Pure in-memory engine page (used by host tests on any OS).
    #[cfg(not(target_os = "windows"))]
    pub fn new_in_memory() -> Self {
        let mut buf = vec![0u8; PAGE_BYTES + 4096].into_boxed_slice();
        let raw = buf.as_mut_ptr() as usize;
        let aligned = (raw + 4095) & !4095;
        EnginePage { base: aligned as *mut u8, len: PAGE_BYTES, _owned: Some(buf) }
    }

    pub fn header(&self) -> &PageHeader {
        // SAFETY: base is page-aligned, >= HEADER_BYTES, and PageHeader is all atomics.
        unsafe { &*self.base.cast::<PageHeader>() }
    }

    pub fn ring(&self) -> &Ring<Telemetry, RING> {
        // SAFETY: ring follows HEADER_BYTES and has size <= len - HEADER_BYTES.
        unsafe { &*self.base.add(HEADER_BYTES).cast::<Ring<Telemetry, RING>>() }
    }

    pub fn start(&self, params_crc: u32, latency: u32, channels: u32, sense: u32) {
        let h = self.header();
        h.layout.store(LAYOUT, Ordering::Relaxed);
        h.params_crc.store(params_crc, Ordering::Relaxed);
        h.latency.store(latency, Ordering::Relaxed);
        h.channels.store(channels, Ordering::Relaxed);
        h.sense.store(sense, Ordering::Relaxed);
        h.pid.store(std::process::id(), Ordering::Relaxed);
        h.magic.store(MAGIC, Ordering::Release);
    }

    #[inline]
    pub fn beat(&self, frames: u64, health: Health) {
        let h = self.header();
        h.frames.fetch_add(frames, Ordering::Relaxed);
        h.health.store(health.0, Ordering::Relaxed);
        h.mono_ns.store(mono_ns(), Ordering::Relaxed);
        h.seq.fetch_add(1, Ordering::Release);
    }

    #[inline]
    pub fn push(&self, t: &Telemetry) {
        self.ring().push(t);
        let g = min_gain(t, self.header().channels.load(Ordering::Relaxed) as usize);
        self.header().min_gain_bits.store(g.to_bits(), Ordering::Relaxed);
    }

    #[inline]
    pub fn publish_saved(&self, h: &HandOff) {
        self.header().saved.publish_at(h, boottime_ns());
    }

    pub fn provided_for(&self, params_crc: u32) -> Option<(HandOff, f64)> {
        let h = self.header();
        let crc = h.provided_crc.load(Ordering::Acquire);
        if params_crc == 0 || crc != params_crc {
            return None;
        }
        h.provided.latest_at(boottime_ns())
    }

    pub fn provide(&self, rec: &HandOff, t_boottime_ns: u64, params_crc: u32) {
        let h = self.header();
        h.provided.publish_at(rec, t_boottime_ns);
        h.provided_crc.store(params_crc, Ordering::Release);
    }

    pub fn set_amps(&self, playing: bool) {
        let h = self.header();
        h.amps.store(if playing { AMPS_PLAYING } else { AMPS_HELD }, Ordering::Relaxed);
        h.amps_ns.store(mono_ns(), Ordering::Release);
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
}

impl Drop for EnginePage {
    fn drop(&mut self) {
        #[cfg(target_os = "windows")]
        // SAFETY: handles were created by `win_shm::map_file`.
        unsafe {
            win_shm::unmap(self.base, self.file_handle, self.mapping_handle);
        }
    }
}
