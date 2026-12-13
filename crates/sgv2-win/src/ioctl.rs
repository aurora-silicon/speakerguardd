// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! Wire-exact Windows IOCTL ABI for `AppleMcaAudio.sys` (`Glass`) and Win32
//! device client (`SetupDi` + `CreateFileW` + `DeviceIoControl`).
//!
//! Every `#[repr(C)]` struct and `CTL_CODE` constant mirrors
//! `Glass/drivers/AppleMcaAudio/AppleMcaIoctl.h` byte-for-byte.

use sgv2_core::{atsp, blob, UnitKind};

pub const NTASI_MCA_DEVICE_TYPE: u32 = 0x8A11;

pub const fn ctl_code(device_type: u32, function: u32, method: u32, access: u32) -> u32 {
    (device_type << 16) | (access << 14) | (function << 2) | method
}

pub const METHOD_BUFFERED: u32 = 0;
pub const FILE_READ_ACCESS: u32 = 1;
pub const FILE_WRITE_ACCESS: u32 = 2;

pub const IOCTL_NTASI_MCA_GET_TELEMETRY: u32 = ctl_code(NTASI_MCA_DEVICE_TYPE, 0x800, METHOD_BUFFERED, FILE_READ_ACCESS);
pub const IOCTL_NTASI_MCA_GET_SAFETY_POSTURE: u32 =
    ctl_code(NTASI_MCA_DEVICE_TYPE, 0x802, METHOD_BUFFERED, FILE_READ_ACCESS);
pub const IOCTL_NTASI_MCA_GET_CAPTURE_STATE: u32 =
    ctl_code(NTASI_MCA_DEVICE_TYPE, 0x803, METHOD_BUFFERED, FILE_READ_ACCESS);
pub const IOCTL_NTASI_MCA_ARM_RENDER_SNAPSHOT: u32 =
    ctl_code(NTASI_MCA_DEVICE_TYPE, 0x804, METHOD_BUFFERED, FILE_READ_ACCESS);
pub const IOCTL_NTASI_MCA_GET_RENDER_SNAPSHOT: u32 =
    ctl_code(NTASI_MCA_DEVICE_TYPE, 0x805, METHOD_BUFFERED, FILE_READ_ACCESS);

pub const IOCTL_NTASI_MCA_SGV2_GET_INFO: u32 = ctl_code(NTASI_MCA_DEVICE_TYPE, 0x810, METHOD_BUFFERED, FILE_READ_ACCESS);
pub const IOCTL_NTASI_MCA_SGV2_PROVISION_ATSP: u32 =
    ctl_code(NTASI_MCA_DEVICE_TYPE, 0x811, METHOD_BUFFERED, FILE_WRITE_ACCESS);
pub const IOCTL_NTASI_MCA_SGV2_ACQUIRE: u32 = ctl_code(NTASI_MCA_DEVICE_TYPE, 0x812, METHOD_BUFFERED, FILE_WRITE_ACCESS);
pub const IOCTL_NTASI_MCA_SGV2_SET_CROSSOVER: u32 =
    ctl_code(NTASI_MCA_DEVICE_TYPE, 0x813, METHOD_BUFFERED, FILE_WRITE_ACCESS);
pub const IOCTL_NTASI_MCA_SGV2_RENEW_LEASE: u32 =
    ctl_code(NTASI_MCA_DEVICE_TYPE, 0x814, METHOD_BUFFERED, FILE_WRITE_ACCESS);
pub const IOCTL_NTASI_MCA_SGV2_RELEASE_LEASE: u32 =
    ctl_code(NTASI_MCA_DEVICE_TYPE, 0x815, METHOD_BUFFERED, FILE_WRITE_ACCESS);
pub const IOCTL_NTASI_MCA_SGV2_PROVISION_PROFILE: u32 =
    ctl_code(NTASI_MCA_DEVICE_TYPE, 0x816, METHOD_BUFFERED, FILE_WRITE_ACCESS);

pub const NTASI_MCA_SGV2_UNIT_ATSP: u32 = 1;
pub const NTASI_MCA_SGV2_UNIT_SPP3: u32 = 2;
pub const NTASI_MCA_SGV2_UNIT_LSM2: u32 = 3;

pub const NTASI_MCA_SGV2_VERSION: u32 = 1;
pub const NTASI_MCA_SGV2_MAX_AMPS: usize = 6;
pub const NTASI_MCA_SGV2_BOARD_LEN: usize = 8;
pub const NTASI_MCA_SGV2_UNIT_ID_LEN: usize = 32;

pub const NTASI_MCA_SGV2_AMP_UNKNOWN: u32 = 0;
pub const NTASI_MCA_SGV2_AMP_SN012776: u32 = 1;
pub const NTASI_MCA_SGV2_AMP_TAS2770: u32 = 2;

pub const NTASI_MCA_SGV2_LEASE_FLAG_AUDIBLE: u32 = 1 << 0;
pub const NTASI_MCA_SGV2_DVC_MUTED_CDB: i32 = i32::MIN;

/// `{6c1f37e0-2c9a-4b3e-9d1a-51a4e0c6a501}` — `GUID_DEVINTERFACE_APPLE_MCA_AUDIO`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Guid {
    pub data1: u32,
    pub data2: u16,
    pub data3: u16,
    pub data4: [u8; 8],
}

pub const GUID_DEVINTERFACE_APPLE_MCA_AUDIO: Guid =
    Guid { data1: 0x6c1f_37e0, data2: 0x2c9a, data3: 0x4b3e, data4: [0x9d, 0x1a, 0x51, 0xa4, 0xe0, 0xc6, 0xa5, 0x01] };

/// `{5b7e0a92-1c48-4f3d-9a6f-2b8d5c0e7f21}` — `GUID_DEVINTERFACE_APPLE_AOP_AUDIO`.
pub const GUID_DEVINTERFACE_APPLE_AOP_AUDIO: Guid =
    Guid { data1: 0x5b7e_0a92, data2: 0x1c48, data3: 0x4f3d, data4: [0x9a, 0x6f, 0x2b, 0x8d, 0x5c, 0x0e, 0x7f, 0x21] };

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NtasiMcaSgv2AmpStatus {
    pub index: u32,
    pub probed: u32,
    pub gain_raw: u32,
    pub gain_centi_db: i32,
    pub gain_step_centi_db: i32,
    pub dvc_raw: u32,
    pub dvc_centi_db: i32,
    pub dvc_ceiling_centi_db: i32,
    pub dvc_step_centi_db: i32,
    pub latched_fault_bits: u32,
    pub temp_raw: u32,
    pub group_off: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NtasiMcaSgv2Info {
    pub version: u32,
    pub size: u32,
    pub board: [u8; NTASI_MCA_SGV2_BOARD_LEN],
    pub unit_id_sha256: [u8; NTASI_MCA_SGV2_UNIT_ID_LEN],
    pub board_valid: u32,
    pub unit_id_valid: u32,
    pub speaker_id: u32,
    pub speaker_id_valid: u32,
    pub amp_family: u32,
    pub amp_count: u32,
    pub amp_probe_mask: u32,
    pub channels: u32,
    pub sample_rate: u32,
    pub hardware_ready: u32,
    pub amps_initialised: u32,
    pub amps_output_active: u32,
    pub render_port_connected: u32,
    pub render_permitted: u32,
    pub speaker_audible_opt_in: u32,
    pub stream_demand: u32,
    pub owner_connected: u32,
    pub lease_active: u32,
    pub lease_audible: u32,
    pub lease_lapsed: u32,
    pub lease_remaining_ms: u32,
    pub crossover_declared: u32,
    pub atsp_provisioned: u32,
    pub hard_fault_latched: u32,
    pub provisioned_crc: u32,
    pub granted_ceiling_cdb: i32,
    pub dvc_floor_raw: u32,
    pub dvc_locked_raw: u32,
    pub amp_gain_ceiling_raw: u32,
    pub reserved0: u32,
    pub renew_count: u64,
    pub release_count: u64,
    pub lapse_count: u64,
    pub render_frames_written: u64,
    pub render_auth_denied: u32,
    pub render_underruns: u32,
    pub amps: [NtasiMcaSgv2AmpStatus; NTASI_MCA_SGV2_MAX_AMPS],
}

impl Default for NtasiMcaSgv2Info {
    fn default() -> Self {
        // SAFETY: all-zeros is a valid representation of all primitive fields.
        unsafe { core::mem::zeroed() }
    }
}

impl NtasiMcaSgv2Info {
    pub fn board_str(&self) -> Option<&str> {
        if self.board_valid == 0 {
            return None;
        }
        let end = self.board.iter().position(|&b| b == 0).unwrap_or(self.board.len());
        if end == 0 {
            return None;
        }
        core::str::from_utf8(&self.board[..end]).ok()
    }

    pub fn unit_id_hex(&self) -> Option<String> {
        if self.unit_id_valid == 0 {
            return None;
        }
        const HEX: &[u8; 16] = b"0123456789abcdef";
        let mut s = String::with_capacity(64);
        for &b in &self.unit_id_sha256 {
            s.push(HEX[(b >> 4) as usize] as char);
            s.push(HEX[(b & 0xF) as usize] as char);
        }
        Some(s)
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NtasiMcaSgv2AtspSlot {
    pub vfs_mv: i32,
    pub rdc_mohm: i32,
    pub rth_vc_mdeg_per_w: i32,
    pub tau_vc_ms: i32,
    pub rth_mg_mdeg_per_w: i32,
    pub tau_mg_ms: i32,
    pub ambient_mdeg: i32,
    pub temp_limit_mdeg: i32,
    pub hard_headroom_mdeg: i32,
    pub attack_ms: i32,
    pub release_ms: i32,
    pub reserved: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NtasiMcaSgv2AtspProvision {
    pub version: u32,
    pub size: u32,
    pub board: [u8; NTASI_MCA_SGV2_BOARD_LEN],
    pub params_crc: u32,
    pub channels: u32,
    pub sample_rate: u32,
    pub gain_link_all: u32,
    pub slots: [NtasiMcaSgv2AtspSlot; 2],
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NtasiMcaSgv2ProfileProvision {
    pub version: u32,
    pub size: u32,
    pub board: [u8; NTASI_MCA_SGV2_BOARD_LEN],
    pub params_crc: u32,
    pub unit_kind: u32,
    pub channels: u32,
    pub sample_rate: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NtasiMcaSgv2CrossoverReq {
    pub version: u32,
    pub size: u32,
    pub declared: u32,
    pub reserved: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NtasiMcaSgv2LeaseReq {
    pub version: u32,
    pub size: u32,
    pub lease_ms: u32,
    pub flags: u32,
    pub params_crc: u32,
    pub ceiling_centi_db: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NtasiMcaSgv2LeaseResp {
    pub version: u32,
    pub size: u32,
    pub lease_active: u32,
    pub lease_audible: u32,
    pub lease_remaining_ms: u32,
    pub active_ceiling_centi_db: i32,
}

// Pin exact ABI sizes against Glass/drivers/AppleMcaAudio/AppleMcaIoctl.h.
const _: () = assert!(core::mem::size_of::<NtasiMcaSgv2AmpStatus>() == 48);
const _: () = assert!(core::mem::size_of::<NtasiMcaSgv2Info>() == 496);
const _: () = assert!(core::mem::size_of::<NtasiMcaSgv2AtspSlot>() == 48);
const _: () = assert!(core::mem::size_of::<NtasiMcaSgv2AtspProvision>() == 128);
const _: () = assert!(core::mem::size_of::<NtasiMcaSgv2ProfileProvision>() == 32);
const _: () = assert!(core::mem::size_of::<NtasiMcaSgv2CrossoverReq>() == 16);
const _: () = assert!(core::mem::size_of::<NtasiMcaSgv2LeaseReq>() == 24);
const _: () = assert!(core::mem::size_of::<NtasiMcaSgv2LeaseResp>() == 24);
const _: () = assert!(IOCTL_NTASI_MCA_SGV2_GET_INFO == 0x8A11_6040);
const _: () = assert!(IOCTL_NTASI_MCA_SGV2_PROVISION_ATSP == 0x8A11_A044);
const _: () = assert!(IOCTL_NTASI_MCA_SGV2_ACQUIRE == 0x8A11_A048);
const _: () = assert!(IOCTL_NTASI_MCA_SGV2_SET_CROSSOVER == 0x8A11_A04C);
const _: () = assert!(IOCTL_NTASI_MCA_SGV2_RENEW_LEASE == 0x8A11_A050);
const _: () = assert!(IOCTL_NTASI_MCA_SGV2_RELEASE_LEASE == 0x8A11_A054);
const _: () = assert!(IOCTL_NTASI_MCA_SGV2_PROVISION_PROFILE == 0x8A11_A058);

/// Translate any verified `SGV2PRM\0` blob (`atsp`, `spp3`, or `lsm2`) into a
/// kernel `NTASI_MCA_SGV2_PROFILE_PROVISION` binding record.
pub fn build_profile_provision_from_blob(bytes: &[u8]) -> Result<NtasiMcaSgv2ProfileProvision, String> {
    let (hdr, _) = blob::Header::parse(bytes).map_err(|e| format!("invalid SGV2PRM blob: {e:?}"))?;
    let unit_kind = if hdr.unit == UnitKind::Atsp as u32 {
        NTASI_MCA_SGV2_UNIT_ATSP
    } else if hdr.unit == UnitKind::Spp3 as u32 {
        NTASI_MCA_SGV2_UNIT_SPP3
    } else if hdr.unit == UnitKind::Lsm2 as u32 {
        NTASI_MCA_SGV2_UNIT_LSM2
    } else {
        return Err(format!("unsupported SGV2PRM unit {:#010x}", hdr.unit));
    };
    if hdr.channels == 0 || hdr.channels as usize > NTASI_MCA_SGV2_MAX_AMPS {
        return Err(format!("unsupported channel count {}", hdr.channels));
    }
    let engine_crc = blob::engine_crc(bytes).map_err(|e| format!("engine crc: {e:?}"))?;
    if engine_crc == 0 {
        return Err("zero engine CRC in SGV2PRM blob".into());
    }
    Ok(NtasiMcaSgv2ProfileProvision {
        version: NTASI_MCA_SGV2_VERSION,
        size: core::mem::size_of::<NtasiMcaSgv2ProfileProvision>() as u32,
        board: hdr.machine,
        params_crc: engine_crc,
        unit_kind,
        channels: hdr.channels,
        sample_rate: hdr.sample_rate,
    })
}

/// Translate a verified compiled `atsp` `SGV2PRM\0` blob into the kernel
/// `NTASI_MCA_SGV2_ATSP_PROVISION` record (preserving per-channel L/R slots).
pub fn build_atsp_provision_from_blob(bytes: &[u8]) -> Result<NtasiMcaSgv2AtspProvision, String> {
    let (hdr, _) = blob::Header::parse(bytes).map_err(|e| format!("invalid SGV2PRM blob: {e:?}"))?;
    if hdr.unit != UnitKind::Atsp as u32 {
        return Err(format!("blob unit {:#010x} is not atsp", hdr.unit));
    }
    if hdr.channels == 0 || hdr.channels > 2 {
        return Err(format!("atsp kernel provision supports 1..2 channels, got {}", hdr.channels));
    }
    let engine_crc = blob::engine_crc(bytes).map_err(|e| format!("engine crc: {e:?}"))?;
    let p = atsp::Params::from_blob(bytes).map_err(|e| format!("atsp params: {e:?}"))?;
    if let Some(e) = atsp::Unit::init_error(&p) {
        return Err(format!("atsp init error: {e:?}"));
    }

    let mut out = NtasiMcaSgv2AtspProvision {
        version: NTASI_MCA_SGV2_VERSION,
        size: core::mem::size_of::<NtasiMcaSgv2AtspProvision>() as u32,
        board: hdr.machine,
        params_crc: engine_crc,
        channels: hdr.channels,
        sample_rate: hdr.sample_rate,
        gain_link_all: p.gain_link_all,
        slots: [NtasiMcaSgv2AtspSlot::default(); 2],
    };

    for ch in 0..(hdr.channels as usize) {
        // SPEC-ATSP routing: first slot among A/B/C whose 16-bit mask claims bit `ch`,
        // falling back to slot A (index 0) if no mask claims it.
        let slot_idx =
            p.slot.iter().position(|s| (s.channel_mask & (1u32 << ch)) != 0).unwrap_or(0);
        let s = &p.slot[slot_idx];
        let to_milli = |v: f32, name: &str| -> Result<i32, String> {
            if !v.is_finite() {
                return Err(format!("non-finite {name} on channel {ch}"));
            }
            let m = (f64::from(v) * 1000.0).round();
            if m < f64::from(i32::MIN) || m > f64::from(i32::MAX) {
                return Err(format!("out-of-range {name}={v} on channel {ch}"));
            }
            Ok(m as i32)
        };
        let to_ms = |v: f32, name: &str| -> Result<i32, String> {
            if !v.is_finite() {
                return Err(format!("non-finite {name} on channel {ch}"));
            }
            let m = f64::from(v).round();
            if m < 1.0 || m > f64::from(i32::MAX) {
                return Err(format!("out-of-range {name}={v} on channel {ch}"));
            }
            Ok(m as i32)
        };
        out.slots[ch] = NtasiMcaSgv2AtspSlot {
            vfs_mv: to_milli(s.amplifier_sensitivity, "amplifier_sensitivity")?,
            rdc_mohm: to_milli(s.rdc, "rdc")?,
            rth_vc_mdeg_per_w: to_milli(s.rth_vc, "rth_vc")?,
            tau_vc_ms: to_milli(s.tau_vc, "tau_vc")?,
            rth_mg_mdeg_per_w: to_milli(s.rth_mg, "rth_mg")?,
            tau_mg_ms: to_milli(s.tau_mg, "tau_mg")?,
            ambient_mdeg: to_milli(s.ambient, "ambient")?,
            temp_limit_mdeg: to_milli(s.temperature_limit, "temperature_limit")?,
            hard_headroom_mdeg: to_milli(s.hard_limit_headroom, "hard_limit_headroom")?,
            attack_ms: to_ms(s.attack_ms, "attack_ms")?,
            release_ms: to_ms(s.release_ms, "release_ms")?,
            reserved: 0,
        };
    }

    Ok(out)
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DeviceError {
    NoDevice,
    Denied,
    Busy,
    NotOwner,
    Lapsed,
    AmpIo,
    NotProvisioned,
    Os(u32, String),
}

/// Abstract IOCTL interface to `AppleMcaAudio.sys` / `AppleAopAudio.sys`, mocked in tests.
pub trait Sgv2Device {
    fn get_info(&mut self) -> Result<NtasiMcaSgv2Info, DeviceError>;
    fn acquire(&mut self) -> Result<(), DeviceError>;
    fn provision_atsp(&mut self, prov: &NtasiMcaSgv2AtspProvision) -> Result<(), DeviceError>;
    fn provision_profile(&mut self, prov: &NtasiMcaSgv2ProfileProvision) -> Result<(), DeviceError>;
    fn set_crossover(&mut self, declared: bool) -> Result<(), DeviceError>;
    fn renew_lease(&mut self, req: &NtasiMcaSgv2LeaseReq) -> Result<NtasiMcaSgv2LeaseResp, DeviceError>;
    fn release_lease(&mut self) -> Result<(), DeviceError>;
}

#[cfg(target_os = "windows")]
pub mod win32 {
    use super::*;
    use core::ffi::c_void;

    const INVALID_HANDLE_VALUE: *mut c_void = -1isize as *mut c_void;
    const DIGCF_PRESENT: u32 = 0x0000_0002;
    const DIGCF_DEVICEINTERFACE: u32 = 0x0000_0010;
    const GENERIC_READ: u32 = 0x8000_0000;
    const GENERIC_WRITE: u32 = 0x4000_0000;
    const FILE_SHARE_READ: u32 = 0x0000_0001;
    const FILE_SHARE_WRITE: u32 = 0x0000_0002;
    const OPEN_EXISTING: u32 = 3;

    // Win32 error codes mapped from NTSTATUS returns in AppleMcaAudio.sys
    const ERROR_ACCESS_DENIED: u32 = 5;
    const ERROR_NOT_READY: u32 = 21;
    const ERROR_SHARING_VIOLATION: u32 = 32;
    const ERROR_SEM_TIMEOUT: u32 = 121;
    const ERROR_IO_DEVICE: u32 = 1117;
    const ERROR_NO_MORE_ITEMS: u32 = 259;

    #[repr(C)]
    struct SpDeviceInterfaceData {
        cb_size: u32,
        interface_class_guid: Guid,
        flags: u32,
        reserved: usize,
    }

    #[link(name = "setupapi")]
    extern "system" {
        fn SetupDiGetClassDevsW(
            class_guid: *const Guid,
            enumerator: *const u16,
            hwnd_parent: *mut c_void,
            flags: u32,
        ) -> *mut c_void;
        fn SetupDiEnumDeviceInterfaces(
            device_info_set: *mut c_void,
            device_info_data: *mut c_void,
            interface_class_guid: *const Guid,
            member_index: u32,
            device_interface_data: *mut SpDeviceInterfaceData,
        ) -> i32;
        fn SetupDiGetDeviceInterfaceDetailW(
            device_info_set: *mut c_void,
            device_interface_data: *mut SpDeviceInterfaceData,
            device_interface_detail_data: *mut u8,
            device_interface_detail_data_size: u32,
            required_size: *mut u32,
            device_info_data: *mut c_void,
        ) -> i32;
        fn SetupDiDestroyDeviceInfoList(device_info_set: *mut c_void) -> i32;
    }

    #[link(name = "kernel32")]
    extern "system" {
        fn CreateFileW(
            lpFileName: *const u16,
            dwDesiredAccess: u32,
            dwShareMode: u32,
            lpSecurityAttributes: *mut c_void,
            dwCreationDisposition: u32,
            dwFlagsAndAttributes: u32,
            hTemplateFile: *mut c_void,
        ) -> *mut c_void;
        fn DeviceIoControl(
            hDevice: *mut c_void,
            dwIoControlCode: u32,
            lpInBuffer: *const c_void,
            nInBufferSize: u32,
            lpOutBuffer: *mut c_void,
            nOutBufferSize: u32,
            lpBytesReturned: *mut u32,
            lpOverlapped: *mut c_void,
        ) -> i32;
        fn CloseHandle(hObject: *mut c_void) -> i32;
        fn GetLastError() -> u32;
    }

    fn map_err(code: u32, op: &str) -> DeviceError {
        match code {
            ERROR_SHARING_VIOLATION => DeviceError::Busy,
            ERROR_ACCESS_DENIED => DeviceError::NotOwner,
            ERROR_SEM_TIMEOUT => DeviceError::Lapsed,
            ERROR_IO_DEVICE => DeviceError::AmpIo,
            ERROR_NOT_READY => DeviceError::NotProvisioned,
            _ => DeviceError::Os(code, format!("{op}: Win32 error {code}")),
        }
    }

    /// Live Win32 device handle to `AppleMcaAudio.sys` (`GUID_DEVINTERFACE_APPLE_MCA_AUDIO`)
    /// or `AppleAopAudio.sys` (`GUID_DEVINTERFACE_APPLE_AOP_AUDIO`).
    pub struct AppleMcaDevice {
        handle: *mut c_void,
        path: String,
    }

    // SAFETY: Win32 file handle used by one supervisor thread at a time.
    unsafe impl Send for AppleMcaDevice {}

    impl AppleMcaDevice {
        fn open_guid(guid: &Guid, write: bool) -> Result<Self, DeviceError> {
            // SAFETY: Win32 SetupDi enumeration for the target device interface GUID.
            let set = unsafe {
                SetupDiGetClassDevsW(
                    guid,
                    core::ptr::null(),
                    core::ptr::null_mut(),
                    DIGCF_PRESENT | DIGCF_DEVICEINTERFACE,
                )
            };
            if set == INVALID_HANDLE_VALUE || set.is_null() {
                return Err(DeviceError::NoDevice);
            }

            let mut last_err = DeviceError::NoDevice;
            let mut idx = 0u32;
            loop {
                let mut ifdata = SpDeviceInterfaceData {
                    cb_size: core::mem::size_of::<SpDeviceInterfaceData>() as u32,
                    interface_class_guid: *guid,
                    flags: 0,
                    reserved: 0,
                };
                // SAFETY: valid device info set and interface data struct.
                let enum_ok = unsafe {
                    SetupDiEnumDeviceInterfaces(set, core::ptr::null_mut(), guid, idx, &mut ifdata)
                };
                if enum_ok == 0 {
                    // SAFETY: valid error query.
                    let err = unsafe { GetLastError() };
                    if err != ERROR_NO_MORE_ITEMS {
                        last_err = DeviceError::Os(err, format!("SetupDiEnumDeviceInterfaces: {err}"));
                    }
                    break;
                }
                idx += 1;

                let mut buf = [0u8; 2048];
                // SP_DEVICE_INTERFACE_DETAIL_DATA_W.cbSize is 8 on 64-bit Windows.
                let cb_detail: u32 = 8;
                buf[..4].copy_from_slice(&cb_detail.to_le_bytes());
                let mut req: u32 = 0;
                // SAFETY: buf is 2048 bytes, cbSize written at offset 0.
                let det_ok = unsafe {
                    SetupDiGetDeviceInterfaceDetailW(
                        set,
                        &mut ifdata,
                        buf.as_mut_ptr(),
                        buf.len() as u32,
                        &mut req,
                        core::ptr::null_mut(),
                    )
                };
                if det_ok == 0 {
                    let err = unsafe { GetLastError() };
                    last_err = DeviceError::Os(err, format!("SetupDiGetDeviceInterfaceDetailW: {err}"));
                    continue;
                }

                let path_ptr = unsafe { buf.as_ptr().add(4).cast::<u16>() };
                let mut wlen = 0usize;
                while wlen < (buf.len() - 4) / 2 {
                    // SAFETY: reading UTF-16 path within `buf`.
                    if unsafe { *path_ptr.add(wlen) } == 0 {
                        break;
                    }
                    wlen += 1;
                }
                // SAFETY: `wlen` UTF-16 code units inside `buf`.
                let wslice = unsafe { core::slice::from_raw_parts(path_ptr, wlen) };
                let path = String::from_utf16_lossy(wslice);

                let access = if write { GENERIC_READ | GENERIC_WRITE } else { GENERIC_READ };
                // SAFETY: opening enumerated device interface path.
                let handle = unsafe {
                    CreateFileW(
                        path_ptr,
                        access,
                        FILE_SHARE_READ | FILE_SHARE_WRITE,
                        core::ptr::null_mut(),
                        OPEN_EXISTING,
                        0,
                        core::ptr::null_mut(),
                    )
                };
                if handle == INVALID_HANDLE_VALUE || handle.is_null() {
                    let err = unsafe { GetLastError() };
                    last_err = if err == ERROR_ACCESS_DENIED {
                        DeviceError::Denied
                    } else {
                        DeviceError::Os(err, format!("CreateFileW({path}): {err}"))
                    };
                    continue;
                }

                let mut dev = AppleMcaDevice { handle, path };
                // Verify this instance actually implements the SGV2 interlock (skips capture-only AOP devices).
                match dev.get_info() {
                    Ok(info) if info.version == NTASI_MCA_SGV2_VERSION => {
                        // SAFETY: done with SetupDi list.
                        unsafe { SetupDiDestroyDeviceInfoList(set) };
                        return Ok(dev);
                    }
                    Ok(_) => {
                        last_err = DeviceError::NoDevice;
                    }
                    Err(e) => {
                        last_err = e;
                    }
                }
            }

            // SAFETY: done with SetupDi list.
            unsafe { SetupDiDestroyDeviceInfoList(set) };
            Err(last_err)
        }

        pub fn open(write: bool) -> Result<Self, DeviceError> {
            match Self::open_guid(&GUID_DEVINTERFACE_APPLE_MCA_AUDIO, write) {
                Ok(dev) => Ok(dev),
                Err(mca_err) => match Self::open_guid(&GUID_DEVINTERFACE_APPLE_AOP_AUDIO, write) {
                    Ok(dev) => Ok(dev),
                    Err(DeviceError::NoDevice) => Err(mca_err),
                    Err(aop_err) => Err(aop_err),
                },
            }
        }

        pub fn path(&self) -> &str {
            &self.path
        }

        fn ioctl<In, Out>(&mut self, code: u32, input: Option<&In>, output: Option<&mut Out>, op: &str) -> Result<u32, DeviceError> {
            let (in_ptr, in_len) = match input {
                Some(v) => ((v as *const In).cast::<c_void>(), core::mem::size_of::<In>() as u32),
                None => (core::ptr::null(), 0),
            };
            let (out_ptr, out_len) = match output {
                Some(v) => ((v as *mut Out).cast::<c_void>(), core::mem::size_of::<Out>() as u32),
                None => (core::ptr::null_mut(), 0),
            };
            let mut returned: u32 = 0;
            // SAFETY: valid device handle and properly sized repr(C) buffers.
            let ok = unsafe {
                DeviceIoControl(self.handle, code, in_ptr, in_len, out_ptr, out_len, &mut returned, core::ptr::null_mut())
            };
            if ok == 0 {
                let err = unsafe { GetLastError() };
                return Err(map_err(err, op));
            }
            Ok(returned)
        }
    }

    impl Drop for AppleMcaDevice {
        fn drop(&mut self) {
            if !self.handle.is_null() && self.handle != INVALID_HANDLE_VALUE {
                // SAFETY: closing handle opened by `CreateFileW` (triggers EvtFileClose in AppleMcaAudio).
                unsafe { CloseHandle(self.handle) };
            }
        }
    }

    impl Sgv2Device for AppleMcaDevice {
        fn get_info(&mut self) -> Result<NtasiMcaSgv2Info, DeviceError> {
            let mut info = NtasiMcaSgv2Info::default();
            self.ioctl::<(), NtasiMcaSgv2Info>(IOCTL_NTASI_MCA_SGV2_GET_INFO, None, Some(&mut info), "SGV2_GET_INFO")?;
            Ok(info)
        }

        fn acquire(&mut self) -> Result<(), DeviceError> {
            self.ioctl::<(), ()>(IOCTL_NTASI_MCA_SGV2_ACQUIRE, None, None, "SGV2_ACQUIRE")?;
            Ok(())
        }

        fn provision_atsp(&mut self, prov: &NtasiMcaSgv2AtspProvision) -> Result<(), DeviceError> {
            self.ioctl::<NtasiMcaSgv2AtspProvision, ()>(
                IOCTL_NTASI_MCA_SGV2_PROVISION_ATSP,
                Some(prov),
                None,
                "SGV2_PROVISION_ATSP",
            )?;
            Ok(())
        }

        fn provision_profile(&mut self, prov: &NtasiMcaSgv2ProfileProvision) -> Result<(), DeviceError> {
            self.ioctl::<NtasiMcaSgv2ProfileProvision, ()>(
                IOCTL_NTASI_MCA_SGV2_PROVISION_PROFILE,
                Some(prov),
                None,
                "SGV2_PROVISION_PROFILE",
            )?;
            Ok(())
        }

        fn set_crossover(&mut self, declared: bool) -> Result<(), DeviceError> {
            let req = NtasiMcaSgv2CrossoverReq {
                version: NTASI_MCA_SGV2_VERSION,
                size: core::mem::size_of::<NtasiMcaSgv2CrossoverReq>() as u32,
                declared: u32::from(declared),
                reserved: 0,
            };
            self.ioctl::<NtasiMcaSgv2CrossoverReq, ()>(
                IOCTL_NTASI_MCA_SGV2_SET_CROSSOVER,
                Some(&req),
                None,
                "SGV2_SET_CROSSOVER",
            )?;
            Ok(())
        }

        fn renew_lease(&mut self, req: &NtasiMcaSgv2LeaseReq) -> Result<NtasiMcaSgv2LeaseResp, DeviceError> {
            let mut resp = NtasiMcaSgv2LeaseResp::default();
            self.ioctl(IOCTL_NTASI_MCA_SGV2_RENEW_LEASE, Some(req), Some(&mut resp), "SGV2_RENEW_LEASE")?;
            Ok(resp)
        }

        fn release_lease(&mut self) -> Result<(), DeviceError> {
            self.ioctl::<(), ()>(IOCTL_NTASI_MCA_SGV2_RELEASE_LEASE, None, None, "SGV2_RELEASE_LEASE")?;
            Ok(())
        }
    }
}
