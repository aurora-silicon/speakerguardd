// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! Windows supervisor CLI, Windows Service (`AuroraSpeakerGuard`), tuning
//! provisioning, APO COM/MMDevice registration, and real-time kernel interlock
//! loop for `AppleMcaAudio.sys`.

use core::ffi::c_void;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::fs;
use std::os::windows::ffi::OsStrExt;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use aurora_speaker_tuning::bundle::Bundle;
use aurora_speaker_tuning::compile::{self, PreStageMode, Provenance};
use aurora_speaker_tuning::machine::Machine as TuningMachine;
use aurora_speaker_tuning::tuning::{Options as TuningOptions, Tuning};
use aurora_speaker_tuning::Diagnostics;

use sgv2_core::blob::Header as BlobHeader;
use sgv2_core::UnitKind;
use sgv2_supervisor::kernel::{Kernel, KernelError};
use sgv2_supervisor::lease::Observation;
use sgv2_supervisor::machine::{blob_full_scales, Machine};
use sgv2_supervisor::supervise::{Event, Expect, Fatal, Supervisor};
use sgv2_supervisor::thermal::{self, Persisted};
use sgv2_supervisor::win_kernel::{amp_family, WindowsKernel, WINDOWS_LEASE_MS, WINDOWS_ROUTE};
use sgv2_win::apo::CLSID_AURORA_SGV2_APO_STR;
use sgv2_win::ioctl::win32::AppleMcaDevice;
use sgv2_win::ioctl::{
    build_atsp_provision_from_blob, build_profile_provision_from_blob, DeviceError, NtasiMcaSgv2Info, Sgv2Device,
};
use sgv2_win::page::{
    boottime_ns, mono_ns, EnginePage, DEFAULT_DATA_DIR, DEFAULT_ENGINE_PAGE_PATH, DEFAULT_PARAMS_PATH,
    DEFAULT_THERMAL_PATH, DEFAULT_TUNING_DIRS, LAYOUT, MAGIC, WINDOWS_ESP_ROOTS,
};

const EX_USAGE: i32 = 2;
const EX_UNAVAILABLE: i32 = 69;
const EX_CONFIG: i32 = 78;

const SERVICE_NAME: &str = "AuroraSpeakerGuard";
const TICK_MS: u64 = 20;
const HEARTBEAT_MAX_NS: u64 = 200_000_000;
const THERMAL_PERSIST_INTERVAL_NS: u64 = 1_000_000_000;

static STOP_REQUESTED: AtomicBool = AtomicBool::new(false);

// ==================================================================== Win32 FFI

const HKEY_LOCAL_MACHINE: usize = 0x8000_0002;
const KEY_READ: u32 = 0x0002_0019;
const KEY_WRITE: u32 = 0x0002_0006;
const KEY_ALL_ACCESS: u32 = 0x000F_003F;
const REG_SZ: u32 = 1;
const REG_DWORD: u32 = 4;
const REG_MULTI_SZ: u32 = 7;
const ERROR_SUCCESS: i32 = 0;
const ERROR_ACCESS_DENIED: i32 = 5;
const ERROR_NO_MORE_ITEMS: i32 = 259;

const TOKEN_QUERY: u32 = 0x0008;
const TOKEN_ADJUST_PRIVILEGES: u32 = 0x0020;
const SE_PRIVILEGE_ENABLED: u32 = 0x0002;
const SE_REGISTRY_KEY: u32 = 4;
const OWNER_SECURITY_INFORMATION: u32 = 0x0000_0001;
const DACL_SECURITY_INFORMATION: u32 = 0x0000_0004;
const GRANT_ACCESS: u32 = 1;
const TRUSTEE_IS_SID: u32 = 0;
const TRUSTEE_IS_WELL_KNOWN_GROUP: u32 = 5;

const SERVICE_WIN32_OWN_PROCESS: u32 = 0x0000_0010;
const SERVICE_START_PENDING: u32 = 0x0000_0002;
const SERVICE_STOP_PENDING: u32 = 0x0000_0003;
const SERVICE_RUNNING: u32 = 0x0000_0004;
const SERVICE_STOPPED: u32 = 0x0000_0001;
const SERVICE_ACCEPT_STOP: u32 = 0x0000_0001;
const SERVICE_ACCEPT_SHUTDOWN: u32 = 0x0000_0004;
const SERVICE_CONTROL_STOP: u32 = 0x0000_0001;
const SERVICE_CONTROL_INTERROGATE: u32 = 0x0000_0004;
const SERVICE_CONTROL_SHUTDOWN: u32 = 0x0000_0005;

#[repr(C)]
struct FileTime {
    low: u32,
    high: u32,
}

#[repr(C)]
struct ServiceTableEntryW {
    service_name: *const u16,
    service_proc: Option<unsafe extern "system" fn(u32, *mut *mut u16)>,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct ServiceStatus {
    service_type: u32,
    current_state: u32,
    controls_accepted: u32,
    win32_exit_code: u32,
    service_specific_exit_code: u32,
    check_point: u32,
    wait_hint: u32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct Luid {
    low_part: u32,
    high_part: i32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct LuidAndAttributes {
    luid: Luid,
    attributes: u32,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct TokenPrivileges {
    privilege_count: u32,
    privileges: [LuidAndAttributes; 1],
}

#[repr(C)]
#[derive(Clone, Copy)]
struct TrusteeW {
    p_multiple_trustee: *mut c_void,
    multiple_trustee_operation: u32,
    trustee_form: u32,
    trustee_type: u32,
    ptstr_name: *mut u16,
}

#[repr(C)]
#[derive(Clone, Copy)]
struct ExplicitAccessW {
    grf_access_permissions: u32,
    grf_access_mode: u32,
    grf_inheritance: u32,
    trustee: TrusteeW,
}

#[link(name = "kernel32")]
extern "system" {
    fn GetTickCount64() -> u64;
    fn GetSystemTimeAsFileTime(lpSystemTimeAsFileTime: *mut FileTime);
    fn GetCurrentProcess() -> *mut c_void;
    fn CloseHandle(hObject: *mut c_void) -> i32;
    fn LocalFree(hMem: *mut c_void) -> *mut c_void;
    fn SetConsoleCtrlHandler(
        handler_routine: Option<unsafe extern "system" fn(u32) -> i32>,
        add: i32,
    ) -> i32;
}

#[link(name = "advapi32")]
extern "system" {
    fn OpenProcessToken(process_handle: *mut c_void, desired_access: u32, token_handle: *mut *mut c_void) -> i32;
    fn LookupPrivilegeValueW(system_name: *const u16, name: *const u16, luid: *mut Luid) -> i32;
    fn AdjustTokenPrivileges(
        token_handle: *mut c_void,
        disable_all: i32,
        new_state: *const TokenPrivileges,
        buffer_length: u32,
        previous_state: *mut c_void,
        return_length: *mut u32,
    ) -> i32;
    fn ConvertStringSidToSidW(string_sid: *const u16, sid: *mut *mut c_void) -> i32;
    fn GetNamedSecurityInfoW(
        object_name: *const u16,
        object_type: u32,
        security_info: u32,
        sid_owner: *mut *mut c_void,
        sid_group: *mut *mut c_void,
        dacl: *mut *mut c_void,
        sacl: *mut *mut c_void,
        security_descriptor: *mut *mut c_void,
    ) -> u32;
    fn SetNamedSecurityInfoW(
        object_name: *mut u16,
        object_type: u32,
        security_info: u32,
        sid_owner: *mut c_void,
        sid_group: *mut c_void,
        dacl: *mut c_void,
        sacl: *mut c_void,
    ) -> u32;
    fn SetEntriesInAclW(
        count_of_explicit_entries: u32,
        list_of_explicit_entries: *const ExplicitAccessW,
        old_acl: *mut c_void,
        new_acl: *mut *mut c_void,
    ) -> u32;
    fn RegCreateKeyExW(
        hkey: usize,
        subkey: *const u16,
        reserved: u32,
        class: *const u16,
        options: u32,
        sam: u32,
        security: *mut c_void,
        result: *mut usize,
        disposition: *mut u32,
    ) -> i32;
    fn RegOpenKeyExW(hkey: usize, subkey: *const u16, options: u32, sam: u32, result: *mut usize) -> i32;
    fn RegSetValueExW(
        hkey: usize,
        value_name: *const u16,
        reserved: u32,
        kind: u32,
        data: *const u8,
        cb_data: u32,
    ) -> i32;
    fn RegQueryValueExW(
        hkey: usize,
        value_name: *const u16,
        reserved: *mut u32,
        kind: *mut u32,
        data: *mut u8,
        cb_data: *mut u32,
    ) -> i32;
    fn RegEnumKeyExW(
        hkey: usize,
        index: u32,
        name: *mut u16,
        cch_name: *mut u32,
        reserved: *mut u32,
        class: *mut u16,
        cch_class: *mut u32,
        last_write: *mut FileTime,
    ) -> i32;
    fn RegDeleteTreeW(hkey: usize, subkey: *const u16) -> i32;
    fn RegDeleteValueW(hkey: usize, value_name: *const u16) -> i32;
    fn RegCloseKey(hkey: usize) -> i32;

    fn StartServiceCtrlDispatcherW(table: *const ServiceTableEntryW) -> i32;
    fn RegisterServiceCtrlHandlerExW(
        service_name: *const u16,
        handler_proc: unsafe extern "system" fn(u32, u32, *mut c_void, *mut c_void) -> u32,
        context: *mut c_void,
    ) -> usize;
    fn SetServiceStatus(status_handle: usize, status: *const ServiceStatus) -> i32;
}

unsafe extern "system" fn ctrl_handler(_ctrl_type: u32) -> i32 {
    STOP_REQUESTED.store(true, Ordering::SeqCst);
    1
}

fn to_wide(s: &str) -> Vec<u16> {
    std::ffi::OsStr::new(s).encode_wide().chain(core::iter::once(0)).collect()
}

fn to_multi_wide(items: &[&str]) -> Vec<u16> {
    let mut out = Vec::new();
    for s in items {
        out.extend(std::ffi::OsStr::new(s).encode_wide());
        out.push(0);
    }
    out.push(0);
    out
}

/// Deterministic 16-byte boot identifier derived from the current Windows boot
/// wall-clock epoch (quantized to 60 s so jitter across calls stays identical
/// during one boot, and changes on reboot).
fn windows_boot_id() -> [u8; 16] {
    let mut ft = FileTime { low: 0, high: 0 };
    // SAFETY: valid out-pointer.
    unsafe { GetSystemTimeAsFileTime(&mut ft) };
    let now_100ns = (u64::from(ft.high) << 32) | u64::from(ft.low);
    // SAFETY: no preconditions.
    let up_ms = unsafe { GetTickCount64() };
    let boot_100ns = now_100ns.saturating_sub(up_ms.saturating_mul(10_000));
    let boot_minute = boot_100ns / 600_000_000u64;
    let mut out = [0u8; 16];
    out[..8].copy_from_slice(b"WINBOOT1");
    out[8..16].copy_from_slice(&boot_minute.to_le_bytes());
    out
}

// ==================================================================== CLI Args

#[derive(Clone)]
struct RunOpts {
    params_path: PathBuf,
    tuning_path: Option<PathBuf>,
    page_path: PathBuf,
    thermal_path: PathBuf,
    muted: bool,
    require_apo: bool,
    allow_unsealed: bool,
    voicing_pre: bool,
    prestage: PreStageMode,
    lease_ms: u32,
    duration_ms: Option<u64>,
    status_file: Option<PathBuf>,
}

impl Default for RunOpts {
    fn default() -> Self {
        Self {
            params_path: PathBuf::from(DEFAULT_PARAMS_PATH),
            tuning_path: None,
            page_path: PathBuf::from(DEFAULT_ENGINE_PAGE_PATH),
            thermal_path: PathBuf::from(DEFAULT_THERMAL_PATH),
            muted: false,
            require_apo: false,
            allow_unsealed: false,
            voicing_pre: false,
            prestage: PreStageMode::Identity,
            lease_ms: WINDOWS_LEASE_MS,
            duration_ms: None,
            status_file: None,
        }
    }
}

fn usage() -> i32 {
    eprintln!(
        "speakerguardd (Windows)\n\
         usage:\n  \
           speakerguardd status [--json] [--page PATH]\n  \
           speakerguardd provision [--tuning PATH] [--out PATH] [--voicing-pre] [--prestage identity|tuning] [--allow-unsealed]\n  \
           speakerguardd run [--params PATH] [--tuning PATH] [--page PATH] [--thermal PATH] [--muted] [--require-apo] [--voicing-pre] [--allow-unsealed] [--lease-ms N] [--duration-ms N] [--status-file PATH]\n  \
           speakerguardd service [same options as run]\n  \
           speakerguardd register-apo [--dll PATH] [--allow-test-signed]\n  \
           speakerguardd unregister-apo"
    );
    EX_USAGE
}

fn parse_run_opts(args: &[String]) -> Result<RunOpts, String> {
    let mut o = RunOpts::default();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--params" => {
                i += 1;
                o.params_path = PathBuf::from(args.get(i).ok_or("--params requires a path")?);
            }
            "--tuning" => {
                i += 1;
                o.tuning_path = Some(PathBuf::from(args.get(i).ok_or("--tuning requires a path")?));
            }
            "--page" => {
                i += 1;
                o.page_path = PathBuf::from(args.get(i).ok_or("--page requires a path")?);
            }
            "--thermal" => {
                i += 1;
                o.thermal_path = PathBuf::from(args.get(i).ok_or("--thermal requires a path")?);
            }
            "--status-file" => {
                i += 1;
                o.status_file = Some(PathBuf::from(args.get(i).ok_or("--status-file requires a path")?));
            }
            "--muted" => o.muted = true,
            "--require-apo" => o.require_apo = true,
            "--allow-unsealed" | "--development" => o.allow_unsealed = true,
            "--voicing-pre" => o.voicing_pre = true,
            "--prestage" => {
                i += 1;
                o.prestage = match args.get(i).map(String::as_str) {
                    Some("identity") => PreStageMode::Identity,
                    Some("tuning") => PreStageMode::Tuning,
                    _ => return Err("--prestage must be 'identity' or 'tuning'".into()),
                };
            }
            "--lease-ms" => {
                i += 1;
                o.lease_ms = args
                    .get(i)
                    .ok_or("--lease-ms requires an integer")?
                    .parse::<u32>()
                    .map_err(|_| "--lease-ms must be an integer")?
                    .clamp(10, 500);
            }
            "--duration-ms" => {
                i += 1;
                o.duration_ms = Some(
                    args.get(i)
                        .ok_or("--duration-ms requires an integer")?
                        .parse::<u64>()
                        .map_err(|_| "--duration-ms must be an integer")?,
                );
            }
            other => return Err(format!("unknown option: {other}")),
        }
        i += 1;
    }
    Ok(o)
}

pub fn run() -> i32 {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(cmd) = args.first().map(String::as_str) else {
        return usage();
    };
    match cmd {
        "status" => cmd_status(&args[1..]),
        "provision" => cmd_provision(&args[1..]),
        "run" => match parse_run_opts(&args[1..]) {
            Ok(o) => {
                // SAFETY: valid console control handler function.
                unsafe { SetConsoleCtrlHandler(Some(ctrl_handler), 1) };
                run_supervisor(&o)
            }
            Err(e) => {
                eprintln!("speakerguardd: {e}");
                EX_USAGE
            }
        },
        "service" => cmd_service(&args[1..]),
        "register-apo" => cmd_register_apo(&args[1..]),
        "unregister-apo" => cmd_unregister_apo(),
        "-h" | "--help" | "help" => {
            usage();
            0
        }
        _ => usage(),
    }
}

// ============================================================ Bundle discovery

fn discover_windows_bundle(explicit: Option<&Path>) -> Result<(Bundle, PathBuf), String> {
    if let Some(p) = explicit {
        let b = Bundle::open(p).map_err(|e| format!("open tuning bundle {}: {e}", p.display()))?;
        return Ok((b, p.to_path_buf()));
    }
    for dir in DEFAULT_TUNING_DIRS {
        let p = Path::new(dir);
        if p.exists() {
            if let Ok(b) = Bundle::open(p) {
                return Ok((b, p.to_path_buf()));
            }
        }
    }
    for root in WINDOWS_ESP_ROOTS {
        for rel in [
            r"aurora\audio-tuning",
            r"asahi\audio-tuning",
            r"aurora\all_firmware.tar.gz",
            r"asahi\all_firmware.tar.gz",
        ] {
            let p = Path::new(root).join(rel);
            if p.exists() {
                if let Ok(b) = Bundle::open(&p) {
                    return Ok((b, p));
                }
            }
        }
    }
    Err(format!(
        "no verified tuning bundle found (checked {:?} and ESP roots; pass --tuning PATH)",
        DEFAULT_TUNING_DIRS
    ))
}

fn compile_for_hardware(
    info: &NtasiMcaSgv2Info,
    tuning_path: Option<&Path>,
    voicing_pre: bool,
    prestage: PreStageMode,
    allow_unsealed: bool,
) -> Result<(Vec<u8>, compile::Compiled, PathBuf), String> {
    let board = info
        .board_str()
        .ok_or_else(|| "AppleMcaAudio did not report a valid ADT board identity".to_owned())?
        .to_owned();
    let unit_id = info.unit_id_hex();
    let device_tree_speaker_id = (info.speaker_id_valid != 0).then_some(info.speaker_id);

    let (bundle, src_path) = discover_windows_bundle(tuning_path)?;
    let mut diags = Diagnostics::default();
    let opts = TuningOptions { speaker_id: None, device_tree_speaker_id, buzzkill_matrix: None };
    let tuning = Tuning::load(&bundle, &opts, &mut diags)
        .map_err(|e| format!("parse tuning {}: {e}", src_path.display()))?;

    let tm = match unit_id.as_deref() {
        Some(uid) => TuningMachine::with_unit(&board, uid),
        None => TuningMachine::new(&board),
    }
    .map_err(|e| format!("machine binding {board}: {e}"))?;
    let provenance = if allow_unsealed { Provenance::AllowUnverified } else { Provenance::Verified };

    let compiled = if voicing_pre {
        match compile::compile_voicing_with(&tuning, &tm, provenance, &mut diags) {
            Ok(c) => c,
            Err(e) => {
                eprintln!("speakerguardd: full voicing compile unavailable ({e}); falling back to protection pre-stage");
                compile::compile_opts(&tuning, &tm, provenance, prestage, &mut diags)
                    .map_err(|e2| format!("compile tuning for {board}: {e2}"))?
            }
        }
    } else {
        compile::compile_opts(&tuning, &tm, provenance, prestage, &mut diags)
            .map_err(|e| format!("compile tuning for {board}: {e}"))?
    };

    let bytes = compiled.blob.clone();
    Ok((bytes, compiled, src_path))
}

fn write_atomic(path: &Path, data: &[u8]) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent).map_err(|e| format!("mkdir {}: {e}", parent.display()))?;
    }
    let tmp = path.with_extension("tmp");
    fs::write(&tmp, data).map_err(|e| format!("write {}: {e}", tmp.display()))?;
    if path.exists() {
        let _ = fs::remove_file(path);
    }
    fs::rename(&tmp, path).map_err(|e| format!("rename {} -> {}: {e}", tmp.display(), path.display()))
}

// ============================================================== status command

fn json_escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c => out.push(c),
        }
    }
    out
}

fn format_status_json(info: &NtasiMcaSgv2Info, page: Option<&EnginePage>) -> String {
    let board = info.board_str().unwrap_or("");
    let uid = info.unit_id_hex().unwrap_or_default();
    let mut amps_json = String::from("[");
    let n = (info.amp_count as usize).min(info.amps.len());
    for i in 0..n {
        if i > 0 {
            amps_json.push(',');
        }
        let a = &info.amps[i];
        amps_json.push_str(&format!(
            "{{\"index\":{},\"probed\":{},\"gain_raw\":{},\"gain_centi_db\":{},\"gain_step_centi_db\":{},\
             \"dvc_raw\":{},\"dvc_centi_db\":{},\"dvc_ceiling_centi_db\":{},\"dvc_step_centi_db\":{},\
             \"latched_fault_bits\":{},\"temp_raw\":{},\"group_off\":{}}}",
            a.index,
            a.probed,
            a.gain_raw,
            a.gain_centi_db,
            a.gain_step_centi_db,
            a.dvc_raw,
            a.dvc_centi_db,
            a.dvc_ceiling_centi_db,
            a.dvc_step_centi_db,
            a.latched_fault_bits,
            a.temp_raw,
            a.group_off
        ));
    }
    amps_json.push(']');

    let page_json = if let Some(p) = page {
        let h = p.header();
        let valid = h.magic.load(Ordering::Acquire) == MAGIC && h.layout.load(Ordering::Relaxed) == LAYOUT;
        format!(
            "{{\"valid\":{},\"pid\":{},\"params_crc\":{},\"seq\":{},\"frames\":{},\"health\":{},\"mono_ns\":{}}}",
            valid,
            h.pid.load(Ordering::Relaxed),
            h.params_crc.load(Ordering::Relaxed),
            h.seq.load(Ordering::Acquire),
            h.frames.load(Ordering::Relaxed),
            h.health.load(Ordering::Relaxed),
            h.mono_ns.load(Ordering::Relaxed),
        )
    } else {
        "null".to_owned()
    };

    format!(
        "{{\"board\":\"{}\",\"board_valid\":{},\"unit_id\":\"{}\",\"unit_id_valid\":{},\
         \"speaker_id\":{},\"speaker_id_valid\":{},\"amp_family\":{},\"amp_count\":{},\"amp_probe_mask\":{},\
         \"channels\":{},\"sample_rate\":{},\"hardware_ready\":{},\"amps_initialised\":{},\
         \"amps_output_active\":{},\"render_port_connected\":{},\"render_permitted\":{},\
         \"speaker_audible_opt_in\":{},\"stream_demand\":{},\"owner_connected\":{},\
         \"lease_active\":{},\"lease_audible\":{},\"lease_lapsed\":{},\"lease_remaining_ms\":{},\
         \"crossover_declared\":{},\"atsp_provisioned\":{},\"hard_fault_latched\":{},\
         \"provisioned_crc\":{},\"dvc_floor_raw\":{},\"dvc_locked_raw\":{},\"amp_gain_ceiling_raw\":{},\
         \"renew_count\":{},\"release_count\":{},\"lapse_count\":{},\
         \"render_frames_written\":{},\"render_auth_denied\":{},\"render_underruns\":{},\
         \"amps\":{},\"engine_page\":{}}}",
        json_escape(board),
        info.board_valid,
        json_escape(&uid),
        info.unit_id_valid,
        info.speaker_id,
        info.speaker_id_valid,
        info.amp_family,
        info.amp_count,
        info.amp_probe_mask,
        info.channels,
        info.sample_rate,
        info.hardware_ready,
        info.amps_initialised,
        info.amps_output_active,
        info.render_port_connected,
        info.render_permitted,
        info.speaker_audible_opt_in,
        info.stream_demand,
        info.owner_connected,
        info.lease_active,
        info.lease_audible,
        info.lease_lapsed,
        info.lease_remaining_ms,
        info.crossover_declared,
        info.atsp_provisioned,
        info.hard_fault_latched,
        info.provisioned_crc,
        info.dvc_floor_raw,
        info.dvc_locked_raw,
        info.amp_gain_ceiling_raw,
        info.renew_count,
        info.release_count,
        info.lapse_count,
        info.render_frames_written,
        info.render_auth_denied,
        info.render_underruns,
        amps_json,
        page_json,
    )
}

fn cmd_status(args: &[String]) -> i32 {
    let mut json = false;
    let mut page_path = PathBuf::from(DEFAULT_ENGINE_PAGE_PATH);
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--json" => json = true,
            "--page" => {
                i += 1;
                let Some(p) = args.get(i) else { return usage() };
                page_path = PathBuf::from(p);
            }
            _ => return usage(),
        }
        i += 1;
    }

    let mut dev = match AppleMcaDevice::open(false) {
        Ok(d) => d,
        Err(e) => {
            eprintln!("speakerguardd status: open AppleMcaAudio failed: {e:?}");
            return EX_UNAVAILABLE;
        }
    };
    let info = match dev.get_info() {
        Ok(i) => i,
        Err(e) => {
            eprintln!("speakerguardd status: SGV2_GET_INFO failed: {e:?}");
            return EX_UNAVAILABLE;
        }
    };
    let page = EnginePage::open(&page_path).ok();

    if json {
        println!("{}", format_status_json(&info, page.as_ref()));
    } else {
        println!("device: {}", dev.path());
        println!(
            "board: {} (valid={}) unit_id_valid={} speaker_id={} (valid={})",
            info.board_str().unwrap_or("<unknown>"),
            info.board_valid,
            info.unit_id_valid,
            info.speaker_id,
            info.speaker_id_valid
        );
        println!(
            "hardware: ready={} amps_init={} probe_mask={:#x} ({} amps) family={} ch={} rate={}",
            info.hardware_ready,
            info.amps_initialised,
            info.amp_probe_mask,
            info.amp_count,
            info.amp_family,
            info.channels,
            info.sample_rate
        );
        println!(
            "interlock: owner={} lease_active={} lease_audible={} rem={}ms atsp_prov={} hard_fault={} audible_opt_in={}",
            info.owner_connected,
            info.lease_active,
            info.lease_audible,
            info.lease_remaining_ms,
            info.atsp_provisioned,
            info.hard_fault_latched,
            info.speaker_audible_opt_in
        );
        println!(
            "output: amps_active={} port_connected={} render_frames={} auth_denied={} underruns={}",
            info.amps_output_active,
            info.render_port_connected,
            info.render_frames_written,
            info.render_auth_denied,
            info.render_underruns
        );
        for idx in 0..(info.amp_count as usize).min(info.amps.len()) {
            let a = &info.amps[idx];
            println!(
                "  amp[{idx}]: probed={} gain_raw={} ({} cdB) dvc_raw={:#04x} ({} cdB) fault={:#04x} temp={}",
                a.probed, a.gain_raw, a.gain_centi_db, a.dvc_raw, a.dvc_centi_db, a.latched_fault_bits, a.temp_raw
            );
        }
        if let Some(p) = &page {
            let h = p.header();
            println!(
                "engine_page: valid={} pid={} crc={:#010x} seq={} frames={} health={:#x}",
                h.magic.load(Ordering::Acquire) == MAGIC && h.layout.load(Ordering::Relaxed) == LAYOUT,
                h.pid.load(Ordering::Relaxed),
                h.params_crc.load(Ordering::Relaxed),
                h.seq.load(Ordering::Acquire),
                h.frames.load(Ordering::Relaxed),
                h.health.load(Ordering::Relaxed)
            );
        }
    }
    0
}

// =========================================================== provision command

fn cmd_provision(args: &[String]) -> i32 {
    let mut tuning_path: Option<PathBuf> = None;
    let mut out_path = PathBuf::from(DEFAULT_PARAMS_PATH);
    let mut voicing_pre = false;
    let mut prestage = PreStageMode::Identity;
    let mut allow_unsealed = false;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--tuning" => {
                i += 1;
                let Some(p) = args.get(i) else { return usage() };
                tuning_path = Some(PathBuf::from(p));
            }
            "--out" | "-o" => {
                i += 1;
                let Some(p) = args.get(i) else { return usage() };
                out_path = PathBuf::from(p);
            }
            "--voicing-pre" => voicing_pre = true,
            "--allow-unsealed" | "--development" => allow_unsealed = true,
            "--prestage" => {
                i += 1;
                prestage = match args.get(i).map(String::as_str) {
                    Some("identity") => PreStageMode::Identity,
                    Some("tuning") => PreStageMode::Tuning,
                    _ => return usage(),
                };
            }
            _ => return usage(),
        }
        i += 1;
    }

    let mut dev = match AppleMcaDevice::open(true) {
        Ok(d) => d,
        Err(e) => {
            eprintln!("speakerguardd provision: open AppleMcaAudio failed: {e:?}");
            return EX_UNAVAILABLE;
        }
    };
    let info = match dev.get_info() {
        Ok(i) => i,
        Err(e) => {
            eprintln!("speakerguardd provision: SGV2_GET_INFO failed: {e:?}");
            return EX_UNAVAILABLE;
        }
    };
    let (blob, compiled, src) =
        match compile_for_hardware(&info, tuning_path.as_deref(), voicing_pre, prestage, allow_unsealed) {
            Ok(v) => v,
            Err(e) => {
                eprintln!("speakerguardd provision: {e}");
                return EX_CONFIG;
            }
        };
    if let Err(e) = write_atomic(&out_path, &blob) {
        eprintln!("speakerguardd provision: {e}");
        return EX_CONFIG;
    }

    if compiled.unit == aurora_speaker_tuning::UnitKind::Atsp {
        let prov = match build_atsp_provision_from_blob(&blob) {
            Ok(p) => p,
            Err(e) => {
                eprintln!("speakerguardd provision: build ATSP provision failed: {e}");
                return EX_CONFIG;
            }
        };
        if let Err(e) = dev.acquire() {
            eprintln!("speakerguardd provision: SGV2_ACQUIRE failed: {e:?}");
            return EX_UNAVAILABLE;
        }
        if let Err(e) = dev.provision_atsp(&prov) {
            eprintln!("speakerguardd provision: SGV2_PROVISION_ATSP failed: {e:?}");
            return EX_CONFIG;
        }
        let _ = dev.release_lease();
    } else {
        let prov = match build_profile_provision_from_blob(&blob) {
            Ok(p) => p,
            Err(e) => {
                eprintln!("speakerguardd provision: build profile provision failed: {e}");
                return EX_CONFIG;
            }
        };
        if let Err(e) = dev.acquire() {
            eprintln!("speakerguardd provision: SGV2_ACQUIRE failed: {e:?}");
            return EX_UNAVAILABLE;
        }
        if let Err(e) = dev.provision_profile(&prov) {
            eprintln!("speakerguardd provision: SGV2_PROVISION_PROFILE failed: {e:?}");
            return EX_CONFIG;
        }
        let _ = dev.release_lease();
    }

    println!(
        "provisioned board={} unit={:?} ch={} rate={} full_scale={}mV blob={} ({} bytes) source={}",
        compiled.board,
        compiled.unit,
        compiled.channels,
        compiled.sample_rate,
        compiled.full_scale_mv,
        out_path.display(),
        blob.len(),
        src.display()
    );
    0
}

// ============================================================ Supervisor loop

fn open_device_with_retry() -> Result<AppleMcaDevice, DeviceError> {
    let mut backoff_ms = 50u64;
    for attempt in 0..40 {
        if STOP_REQUESTED.load(Ordering::SeqCst) {
            return Err(DeviceError::NoDevice);
        }
        match AppleMcaDevice::open(true) {
            Ok(d) => return Ok(d),
            Err(e @ (DeviceError::NoDevice | DeviceError::Busy | DeviceError::Denied)) if attempt < 39 => {
                eprintln!("speakerguardd: waiting for AppleMcaAudio ({e:?}), retrying in {backoff_ms} ms");
                std::thread::sleep(Duration::from_millis(backoff_ms));
                backoff_ms = (backoff_ms * 2).min(1000);
            }
            Err(e) => return Err(e),
        }
    }
    Err(DeviceError::NoDevice)
}

fn run_supervisor(opts: &RunOpts) -> i32 {
    if let Err(e) = fs::create_dir_all(DEFAULT_DATA_DIR) {
        eprintln!("speakerguardd: mkdir {DEFAULT_DATA_DIR}: {e}");
    }

    let mut dev = match open_device_with_retry() {
        Ok(d) => d,
        Err(e) => {
            eprintln!("speakerguardd: cannot open AppleMcaAudio: {e:?}");
            return EX_UNAVAILABLE;
        }
    };

    let info = match dev.get_info() {
        Ok(i) => i,
        Err(e) => {
            eprintln!("speakerguardd: SGV2_GET_INFO failed: {e:?}");
            return EX_UNAVAILABLE;
        }
    };

    let Some(board_str) = info.board_str().map(str::to_owned) else {
        eprintln!("speakerguardd: AppleMcaAudio reported no valid ADT board");
        return EX_CONFIG;
    };
    let Some(amp_kind) = amp_family(info.amp_family) else {
        eprintln!("speakerguardd: unknown amp family {}", info.amp_family);
        return EX_CONFIG;
    };

    // Load or compile `params.bin`.
    let blob = if opts.params_path.exists() && opts.tuning_path.is_none() {
        match fs::read(&opts.params_path) {
            Ok(b) => b,
            Err(e) => {
                eprintln!("speakerguardd: read {}: {e}", opts.params_path.display());
                return EX_CONFIG;
            }
        }
    } else {
        match compile_for_hardware(
            &info,
            opts.tuning_path.as_deref(),
            opts.voicing_pre,
            opts.prestage,
            opts.allow_unsealed,
        ) {
            Ok((b, _, src)) => {
                if let Err(e) = write_atomic(&opts.params_path, &b) {
                    eprintln!("speakerguardd: write params failed: {e}");
                    return EX_CONFIG;
                }
                eprintln!(
                    "speakerguardd: compiled {} ({} bytes) from {}",
                    opts.params_path.display(),
                    b.len(),
                    src.display()
                );
                b
            }
            Err(e) => {
                eprintln!("speakerguardd: {e}");
                return EX_CONFIG;
            }
        }
    };

    let (hdr, _) = match BlobHeader::parse(&blob) {
        Ok(v) => v,
        Err(e) => {
            eprintln!("speakerguardd: invalid params blob {}: {e:?}", opts.params_path.display());
            return EX_CONFIG;
        }
    };
    let Some(blob_board) = hdr.machine() else {
        eprintln!("speakerguardd: params blob has no board binding");
        return EX_CONFIG;
    };
    if blob_board != board_str {
        eprintln!("speakerguardd: blob board '{blob_board}' does not match live board '{board_str}'");
        return EX_CONFIG;
    }
    let full_scales = match blob_full_scales(&blob) {
        Ok(v) => v,
        Err(e) => {
            eprintln!("speakerguardd: blob full scale error: {e}");
            return EX_CONFIG;
        }
    };
    let engine_crc = match sgv2_core::blob::engine_crc(&blob) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("speakerguardd: engine CRC error: {e:?}");
            return EX_CONFIG;
        }
    };

    // Acquire exclusive kernel ownership.
    if let Err(e) = dev.acquire() {
        eprintln!("speakerguardd: SGV2_ACQUIRE failed: {e:?}");
        return EX_UNAVAILABLE;
    }

    // Provision kernel protection profile from the verified blob.
    // ATSP boards (e.g. J313) receive full thermal parameters for in-kernel
    // AppleAtspCore; LSM2/SPP3 boards (e.g. J813) register their verified
    // profile binding and MUST run with live sgv2_apo.dll DSP protection.
    if hdr.unit == UnitKind::Atsp as u32 {
        let prov = match build_atsp_provision_from_blob(&blob) {
            Ok(p) => p,
            Err(e) => {
                eprintln!("speakerguardd: build ATSP provision failed: {e}");
                return EX_CONFIG;
            }
        };
        if let Err(e) = dev.provision_atsp(&prov) {
            eprintln!("speakerguardd: SGV2_PROVISION_ATSP failed: {e:?}");
            return EX_CONFIG;
        }
    } else {
        let prov = match build_profile_provision_from_blob(&blob) {
            Ok(p) => p,
            Err(e) => {
                eprintln!("speakerguardd: build profile provision failed: {e}");
                return EX_CONFIG;
            }
        };
        if let Err(e) = dev.provision_profile(&prov) {
            eprintln!("speakerguardd: SGV2_PROVISION_PROFILE failed: {e:?}");
            return EX_CONFIG;
        }
    }
    let effective_require_apo = opts.require_apo || hdr.unit != UnitKind::Atsp as u32;

    let from_tuning = sgv2_core::blob::prestage(&blob, f64::from(hdr.sample_rate))
        .map(|p| p.from_tuning())
        .unwrap_or(false);
    let _ = dev.set_crossover(from_tuning);

    // Prepare EnginePage and restore persisted thermal hand-off if valid for this boot.
    let page = match EnginePage::create(&opts.page_path) {
        Ok(p) => p,
        Err(e) => {
            eprintln!("speakerguardd: create engine page {}: {e}", opts.page_path.display());
            return EX_CONFIG;
        }
    };
    let boot_id = windows_boot_id();
    if let Ok(raw) = fs::read(&opts.thermal_path) {
        if let Some(persisted) = Persisted::decode(&raw) {
            match persisted.refusal(&boot_id, &hdr.machine, &hdr, boottime_ns()) {
                None => {
                    page.provide(&persisted.record, persisted.stamp_boottime_ns, engine_crc);
                    eprintln!("speakerguardd: restored persisted thermal state from {}", opts.thermal_path.display());
                }
                Some(why) => {
                    eprintln!("speakerguardd: ignored persisted thermal state ({why})");
                }
            }
        }
    }

    let machine = Machine {
        board: Box::leak(board_str.clone().into_boxed_str()),
        card_id: "AppleMcaAudio",
        amps: info.amp_count as usize,
        amp: amp_kind,
    };
    let mut kernel = WindowsKernel::new(dev, engine_crc, opts.muted).with_lease_ms(opts.lease_ms);
    let mut supervisor = Supervisor::new(Expect::new(&machine, full_scales, WINDOWS_ROUTE));

    eprintln!(
        "speakerguardd: running on board={board_str} amps={} muted={} require_apo={} lease={}ms crc={:#010x}",
        info.amp_count, opts.muted, effective_require_apo, opts.lease_ms, engine_crc
    );

    let start = Instant::now();
    let mut last_thermal_write_ns = 0u64;
    let mut last_event_str = String::from("starting");
    let mut exit_code = 0i32;

    while !STOP_REQUESTED.load(Ordering::SeqCst) {
        if let Some(dur) = opts.duration_ms {
            if start.elapsed() >= Duration::from_millis(dur) {
                break;
            }
        }
        let tick_start = Instant::now();
        let now = mono_ns();

        // Inspect APO EnginePage heartbeat + health + thermal handoff.
        let h = page.header();
        let page_valid = h.magic.load(Ordering::Acquire) == MAGIC && h.layout.load(Ordering::Relaxed) == LAYOUT;
        let page_seq = h.seq.load(Ordering::Acquire);
        let page_crc = h.params_crc.load(Ordering::Relaxed);
        let page_health = h.health.load(Ordering::Relaxed);
        let page_mono = h.mono_ns.load(Ordering::Relaxed);

        let apo_active = page_valid && page_seq > 0;
        let apo_crc_ok = !apo_active || page_crc == engine_crc;
        let apo_health_ok = !apo_active || (page_health & thermal::UNTRUSTED) == 0;
        let apo_fresh = apo_active && now.saturating_sub(page_mono) <= HEARTBEAT_MAX_NS;

        if apo_active && apo_crc_ok && apo_health_ok {
            if let Some((rec, stamp)) = h.saved.read() {
                if thermal::trusted(&rec, &hdr, page_crc, page_health) {
                    page.provide(&rec, stamp, engine_crc);
                    let bt = boottime_ns();
                    if bt.saturating_sub(last_thermal_write_ns) >= THERMAL_PERSIST_INTERVAL_NS {
                        let p = Persisted {
                            boot_id,
                            board: hdr.machine,
                            params_crc: hdr.payload_crc,
                            stamp_boottime_ns: stamp,
                            record: rec,
                        };
                        let _ = write_atomic(&opts.thermal_path, &p.encode());
                        last_thermal_write_ns = bt;
                    }
                }
            }
        }

        let stream_demand = kernel.last_info().is_some_and(|i| i.stream_demand != 0);
        let heartbeat_ok = if effective_require_apo && stream_demand { apo_fresh } else { true };
        let plugin_ok = apo_crc_ok && apo_health_ok;

        let obs = Observation {
            heartbeat_fresh: heartbeat_ok,
            plugin_ok,
            links_ok: true,
            carrier_ok: true,
            pcm_owner_ok: true,
            pcm_state_ok: true,
            route_ok: false,
            amps_ok: false,
            demand: true,
        };

        match supervisor.tick(obs, &mut kernel) {
            Ok(Event::Granted) => {
                last_event_str = "granted".into();
                eprintln!("speakerguardd: lease GRANTED (muted={})", opts.muted);
                page.set_amps(!opts.muted);
            }
            Ok(Event::Renewed) => {
                last_event_str = "renewed".into();
                page.set_amps(!opts.muted);
            }
            Ok(Event::Released { why }) => {
                last_event_str = format!("released:{why:?}");
                eprintln!("speakerguardd: lease RELEASED ({why:?}) problem={:?}", supervisor.problem());
                page.set_amps(false);
            }
            Ok(Event::Idle) => {
                last_event_str = "idle".into();
                page.set_amps(false);
            }
            Ok(Event::StayedReleased) => {
                if last_event_str != "stayed_released" {
                    if let Some(p) = supervisor.problem() {
                        eprintln!("speakerguardd: not granting ({p})");
                    }
                    last_event_str = "stayed_released".into();
                }
                page.set_amps(false);
            }
            Ok(Event::Lapsed) => {
                last_event_str = "lapsed".into();
                eprintln!("speakerguardd: lease LAPSED; re-earning grant");
                page.set_amps(false);
            }
            Ok(Event::HardFault(why)) => {
                last_event_str = format!("hard_fault:{why}");
                eprintln!("speakerguardd: HARD FAULT LATCHED: {why}");
                page.set_amps(false);
            }
            Err(Fatal::Kernel(e)) => {
                eprintln!("speakerguardd: fatal kernel error: {e:?}");
                exit_code = if matches!(e, KernelError::NoDevice | KernelError::NotOwner) {
                    EX_UNAVAILABLE
                } else {
                    1
                };
                break;
            }
        }

        if let Some(status_path) = &opts.status_file {
            if let Some(cur) = kernel.last_info() {
                let _ = write_atomic(status_path, format_status_json(cur, Some(&page)).as_bytes());
            }
        }

        let elapsed = tick_start.elapsed();
        if elapsed < Duration::from_millis(TICK_MS) {
            std::thread::sleep(Duration::from_millis(TICK_MS) - elapsed);
        }
    }

    let _ = kernel.release();
    eprintln!("speakerguardd: stopped cleanly (lease released)");
    exit_code
}

// =========================================================== Windows Service

static SERVICE_STATUS_HANDLE: AtomicU32 = AtomicU32::new(0);
static SERVICE_STATUS_HANDLE_HI: AtomicU32 = AtomicU32::new(0);
static SERVICE_ARGS: std::sync::OnceLock<RunOpts> = std::sync::OnceLock::new();

fn store_scm_handle(h: usize) {
    SERVICE_STATUS_HANDLE.store((h & 0xFFFF_FFFF) as u32, Ordering::SeqCst);
    SERVICE_STATUS_HANDLE_HI.store(((h as u64) >> 32) as u32, Ordering::SeqCst);
}

fn load_scm_handle() -> usize {
    let lo = u64::from(SERVICE_STATUS_HANDLE.load(Ordering::SeqCst));
    let hi = u64::from(SERVICE_STATUS_HANDLE_HI.load(Ordering::SeqCst));
    ((hi << 32) | lo) as usize
}

fn report_scm_state(state: u32, exit_code: u32) {
    let h = load_scm_handle();
    if h == 0 {
        return;
    }
    let st = ServiceStatus {
        service_type: SERVICE_WIN32_OWN_PROCESS,
        current_state: state,
        controls_accepted: if state == SERVICE_RUNNING {
            SERVICE_ACCEPT_STOP | SERVICE_ACCEPT_SHUTDOWN
        } else {
            0
        },
        win32_exit_code: exit_code,
        service_specific_exit_code: 0,
        check_point: 0,
        wait_hint: if state == SERVICE_START_PENDING || state == SERVICE_STOP_PENDING { 5000 } else { 0 },
    };
    // SAFETY: valid SCM status handle and live ServiceStatus struct.
    unsafe { SetServiceStatus(h, &st) };
}

unsafe extern "system" fn service_ctrl_handler(
    control: u32,
    _event_type: u32,
    _event_data: *mut c_void,
    _context: *mut c_void,
) -> u32 {
    match control {
        SERVICE_CONTROL_STOP | SERVICE_CONTROL_SHUTDOWN => {
            report_scm_state(SERVICE_STOP_PENDING, 0);
            STOP_REQUESTED.store(true, Ordering::SeqCst);
            0
        }
        SERVICE_CONTROL_INTERROGATE => 0,
        _ => 120, // ERROR_CALL_NOT_IMPLEMENTED
    }
}

unsafe extern "system" fn service_main(_argc: u32, _argv: *mut *mut u16) {
    let wname = to_wide(SERVICE_NAME);
    // SAFETY: valid service name and control handler callback.
    let h = unsafe { RegisterServiceCtrlHandlerExW(wname.as_ptr(), service_ctrl_handler, core::ptr::null_mut()) };
    if h == 0 {
        return;
    }
    store_scm_handle(h);
    report_scm_state(SERVICE_START_PENDING, 0);
    report_scm_state(SERVICE_RUNNING, 0);
    let opts = SERVICE_ARGS.get().cloned().unwrap_or_default();
    let rc = run_supervisor(&opts);
    report_scm_state(SERVICE_STOPPED, rc.max(0) as u32);
}

fn cmd_service(args: &[String]) -> i32 {
    let opts = match parse_run_opts(args) {
        Ok(o) => o,
        Err(e) => {
            eprintln!("speakerguardd service: {e}");
            return EX_USAGE;
        }
    };
    let _ = SERVICE_ARGS.set(opts);
    let wname = to_wide(SERVICE_NAME);
    let table = [
        ServiceTableEntryW { service_name: wname.as_ptr(), service_proc: Some(service_main) },
        ServiceTableEntryW { service_name: core::ptr::null(), service_proc: None },
    ];
    // SAFETY: valid NULL-terminated SERVICE_TABLE_ENTRYW array.
    let ok = unsafe { StartServiceCtrlDispatcherW(table.as_ptr()) };
    if ok == 0 {
        eprintln!("speakerguardd service: StartServiceCtrlDispatcherW failed (run via SCM, or use `speakerguardd run`)");
        return 1;
    }
    0
}

// ====================================================== APO COM + EFX registry

const APO_CLSID_SUBKEY: &str = r"SOFTWARE\Classes\CLSID\{A9E47C12-5B3E-4F81-9C24-7D6E1B3A4850}";
const APO_REG_SUBKEY: &str =
    r"SOFTWARE\Classes\AudioEngine\AudioProcessingObjects\{A9E47C12-5B3E-4F81-9C24-7D6E1B3A4850}";
const AUDIO_SYSTEM_SUBKEY: &str = r"SOFTWARE\Microsoft\Windows\CurrentVersion\Audio";
const MMDEVICES_RENDER_KEY: &str = r"SOFTWARE\Microsoft\Windows\CurrentVersion\MMDevices\Audio\Render";
const DEVICE_CLASSES_AUDIO_KEYS: &[&str] = &[
    r"SYSTEM\CurrentControlSet\Control\DeviceClasses\{6994ad04-93ef-11d0-a3cc-00a0c9223196}",
    r"SYSTEM\CurrentControlSet\Control\DeviceClasses\{65e8773e-8f56-11d0-a3b9-00a0c9223196}",
    r"SYSTEM\CurrentControlSet\Control\DeviceClasses\{dda54a40-1e4c-11d1-a050-405705c10000}",
];

// Standard Microsoft sAPO endpoint property keys
const PKEY_FX_ASSOCIATION: &str = "{D04E05A6-594B-4fb6-A80D-01AF5EED7D1D},0";
const PKEY_FX_ENDPOINT_EFFECT_CLSID: &str = "{D04E05A6-594B-4fb6-A80D-01AF5EED7D1D},7";
const PKEY_EFX_PROCESSING_MODES_STREAMING: &str = "{D3993A3F-99C2-4402-B5EC-A92A0367664B},7";
const PKEY_AUDIOENDPOINT_DISABLE_SYSFX: &str = "{1DA5D803-D492-4EDD-8C23-E0C0FFEE7F0E},5";
const PKEY_DEVICE_FRIENDLY_NAME: &str = "{A45C254E-DF1C-4EFD-8020-67D146A850E0},2";
const PKEY_DEVICE_FULL_NAME: &str = "{A45C254E-DF1C-4EFD-8020-67D146A850E0},14";
const PKEY_DEVICE_DESC: &str = "{B3F8FA53-0004-438E-9003-51A46E139BFC},6";
const PKEY_DEVICE_IFACE_NAME: &str = "{026E516E-B814-414B-83CD-856D6FEF4822},2";
const PKEY_ENDPOINT_DEVINST: &str = "{233164C8-1B2C-4C7D-BC68-B671687A2567},1";

const AUDIO_MODE_DEFAULT: &str = "{C18E2F7E-933D-4965-B7D1-1EEF228D2AF3}";
const KSNODETYPE_ANY: &str = "{00000000-0000-0000-0000-000000000000}";
const IID_IAPO_STR: &str = "{FD7F2B29-24D0-4B5C-B177-592C39F9CA10}";
const IID_IAPO_RT_STR: &str = "{9E1D6A6D-DDBC-4E95-A4C7-AD64BA37846C}";
const IID_IAPO_CFG_STR: &str = "{0E5ED805-ABA6-49C3-8F9A-2B8C889C4FA8}";
const IID_IAUDIO_SYSFX_STR: &str = "{5FA00F27-ADD6-499A-8A9D-6B98521FA75B}";
const IID_IAUDIO_SYSFX2_STR: &str = "{BAFE99D2-7436-44CE-9E0E-4D89AFBFFF56}";

fn enable_privilege(name: &str) -> bool {
    let mut token = core::ptr::null_mut();
    // SAFETY: current process pseudo-handle and valid out pointer.
    if unsafe { OpenProcessToken(GetCurrentProcess(), TOKEN_ADJUST_PRIVILEGES | TOKEN_QUERY, &mut token) } == 0 {
        return false;
    }
    let wname = to_wide(name);
    let mut luid = Luid { low_part: 0, high_part: 0 };
    // SAFETY: valid privilege name and out pointer.
    let ok = unsafe { LookupPrivilegeValueW(core::ptr::null(), wname.as_ptr(), &mut luid) } != 0;
    let adjusted = if ok {
        let tp = TokenPrivileges {
            privilege_count: 1,
            privileges: [LuidAndAttributes { luid, attributes: SE_PRIVILEGE_ENABLED }],
        };
        // SAFETY: valid token handle and initialized TokenPrivileges struct.
        unsafe { AdjustTokenPrivileges(token, 0, &tp, 0, core::ptr::null_mut(), core::ptr::null_mut()) != 0 }
    } else {
        false
    };
    // SAFETY: closing opened token handle.
    unsafe { CloseHandle(token) };
    adjusted
}

/// Grants `Administrators` and `SYSTEM` write access to a TrustedInstaller-owned
/// HKLM registry key (such as `MMDevices\Audio\Render\<guid>\FxProperties`) while
/// preserving its existing DACL entries (including `LOCAL SERVICE` for `audiodg`).
fn grant_hklm_key_write(subkey: &str) -> bool {
    let _ = enable_privilege("SeTakeOwnershipPrivilege");
    let _ = enable_privilege("SeRestorePrivilege");
    let _ = enable_privilege("SeSecurityPrivilege");

    let mut obj_name = to_wide(&format!(r"MACHINE\{subkey}"));
    let w_admin = to_wide("S-1-5-32-544"); // BUILTIN\Administrators
    let w_system = to_wide("S-1-5-18"); // NT AUTHORITY\SYSTEM
    let mut sid_admin = core::ptr::null_mut();
    let mut sid_system = core::ptr::null_mut();
    // SAFETY: valid SDDL SID strings and out pointers.
    if unsafe { ConvertStringSidToSidW(w_admin.as_ptr(), &mut sid_admin) } == 0
        || unsafe { ConvertStringSidToSidW(w_system.as_ptr(), &mut sid_system) } == 0
    {
        if !sid_admin.is_null() {
            unsafe { LocalFree(sid_admin) };
        }
        if !sid_system.is_null() {
            unsafe { LocalFree(sid_system) };
        }
        return false;
    }

    // Step 1: set owner to Administrators so DACL updates succeed.
    // SAFETY: valid NUL-terminated object name and SID pointer.
    let rc_own = unsafe {
        SetNamedSecurityInfoW(
            obj_name.as_mut_ptr(),
            SE_REGISTRY_KEY,
            OWNER_SECURITY_INFORMATION,
            sid_admin,
            core::ptr::null_mut(),
            core::ptr::null_mut(),
            core::ptr::null_mut(),
        )
    };

    let mut ok = false;
    if rc_own == 0 {
        let mut old_dacl = core::ptr::null_mut();
        let mut sd = core::ptr::null_mut();
        // SAFETY: valid object name and out pointers.
        let rc_get = unsafe {
            GetNamedSecurityInfoW(
                obj_name.as_ptr(),
                SE_REGISTRY_KEY,
                DACL_SECURITY_INFORMATION,
                core::ptr::null_mut(),
                core::ptr::null_mut(),
                &mut old_dacl,
                core::ptr::null_mut(),
                &mut sd,
            )
        };
        if rc_get == 0 {
            let entries = [
                ExplicitAccessW {
                    grf_access_permissions: KEY_ALL_ACCESS,
                    grf_access_mode: GRANT_ACCESS,
                    grf_inheritance: 0,
                    trustee: TrusteeW {
                        p_multiple_trustee: core::ptr::null_mut(),
                        multiple_trustee_operation: 0,
                        trustee_form: TRUSTEE_IS_SID,
                        trustee_type: TRUSTEE_IS_WELL_KNOWN_GROUP,
                        ptstr_name: sid_admin.cast(),
                    },
                },
                ExplicitAccessW {
                    grf_access_permissions: KEY_ALL_ACCESS,
                    grf_access_mode: GRANT_ACCESS,
                    grf_inheritance: 0,
                    trustee: TrusteeW {
                        p_multiple_trustee: core::ptr::null_mut(),
                        multiple_trustee_operation: 0,
                        trustee_form: TRUSTEE_IS_SID,
                        trustee_type: TRUSTEE_IS_WELL_KNOWN_GROUP,
                        ptstr_name: sid_system.cast(),
                    },
                },
            ];
            let mut new_dacl = core::ptr::null_mut();
            // SAFETY: valid explicit access array and existing DACL pointer.
            let rc_acl = unsafe { SetEntriesInAclW(2, entries.as_ptr(), old_dacl, &mut new_dacl) };
            if rc_acl == 0 && !new_dacl.is_null() {
                // SAFETY: applying merged DACL to registry key.
                let rc_set = unsafe {
                    SetNamedSecurityInfoW(
                        obj_name.as_mut_ptr(),
                        SE_REGISTRY_KEY,
                        DACL_SECURITY_INFORMATION,
                        core::ptr::null_mut(),
                        core::ptr::null_mut(),
                        new_dacl,
                        core::ptr::null_mut(),
                    )
                };
                ok = rc_set == 0;
                // SAFETY: LocalFree on ACL allocated by SetEntriesInAclW.
                unsafe { LocalFree(new_dacl) };
            }
            if !sd.is_null() {
                // SAFETY: LocalFree on security descriptor from GetNamedSecurityInfoW.
                unsafe { LocalFree(sd) };
            }
        }
    }

    // SAFETY: LocalFree on SIDs allocated by ConvertStringSidToSidW.
    unsafe {
        LocalFree(sid_admin);
        LocalFree(sid_system);
    }
    ok
}

fn reg_create(root: usize, subkey: &str) -> Result<usize, i32> {
    let w = to_wide(subkey);
    let mut hk = 0usize;
    // SAFETY: valid HKLM root and NUL-terminated subkey.
    let rc = unsafe {
        RegCreateKeyExW(
            root,
            w.as_ptr(),
            0,
            core::ptr::null(),
            0,
            KEY_READ | KEY_WRITE,
            core::ptr::null_mut(),
            &mut hk,
            core::ptr::null_mut(),
        )
    };
    if rc == ERROR_SUCCESS { Ok(hk) } else { Err(rc) }
}

fn reg_open(root: usize, subkey: &str, sam: u32) -> Result<usize, i32> {
    let w = to_wide(subkey);
    let mut hk = 0usize;
    // SAFETY: valid root and NUL-terminated subkey.
    let rc = unsafe { RegOpenKeyExW(root, w.as_ptr(), 0, sam, &mut hk) };
    if rc == ERROR_SUCCESS { Ok(hk) } else { Err(rc) }
}

fn reg_set_sz(hk: usize, name: Option<&str>, value: &str) -> Result<(), i32> {
    let wname = name.map(to_wide);
    let wval = to_wide(value);
    let name_ptr = wname.as_ref().map_or(core::ptr::null(), |v| v.as_ptr());
    // SAFETY: valid registry handle and NUL-terminated UTF-16 value.
    let rc = unsafe { RegSetValueExW(hk, name_ptr, 0, REG_SZ, wval.as_ptr().cast(), (wval.len() * 2) as u32) };
    if rc == ERROR_SUCCESS { Ok(()) } else { Err(rc) }
}

fn reg_set_multi_sz(hk: usize, name: &str, values: &[&str]) -> Result<(), i32> {
    let wname = to_wide(name);
    let wval = to_multi_wide(values);
    // SAFETY: valid registry handle and double-NUL-terminated REG_MULTI_SZ value.
    let rc = unsafe { RegSetValueExW(hk, wname.as_ptr(), 0, REG_MULTI_SZ, wval.as_ptr().cast(), (wval.len() * 2) as u32) };
    if rc == ERROR_SUCCESS { Ok(()) } else { Err(rc) }
}

fn reg_set_dword(hk: usize, name: &str, value: u32) -> Result<(), i32> {
    let wname = to_wide(name);
    let bytes = value.to_le_bytes();
    // SAFETY: valid registry handle and 4-byte DWORD value.
    let rc = unsafe { RegSetValueExW(hk, wname.as_ptr(), 0, REG_DWORD, bytes.as_ptr(), 4) };
    if rc == ERROR_SUCCESS { Ok(()) } else { Err(rc) }
}

fn reg_query_sz(hk: usize, name: &str) -> Option<String> {
    let wname = to_wide(name);
    let mut kind = 0u32;
    let mut buf = [0u16; 512];
    let mut cb = (buf.len() * 2) as u32;
    // SAFETY: valid registry handle and output buffer.
    let rc = unsafe { RegQueryValueExW(hk, wname.as_ptr(), core::ptr::null_mut(), &mut kind, buf.as_mut_ptr().cast(), &mut cb) };
    if rc != ERROR_SUCCESS || kind != REG_SZ {
        return None;
    }
    let words = (cb as usize / 2).min(buf.len());
    let end = buf[..words].iter().position(|&c| c == 0).unwrap_or(words);
    Some(String::from_utf16_lossy(&buf[..end]))
}

fn attach_or_detach_device_classes(attach: bool) -> usize {
    let mut updated = 0usize;
    for class_root in DEVICE_CLASSES_AUDIO_KEYS {
        let Ok(root_key) = reg_open(HKEY_LOCAL_MACHINE, class_root, KEY_READ) else {
            continue;
        };
        let mut idx = 0u32;
        loop {
            let mut name_buf = [0u16; 512];
            let mut cch = name_buf.len() as u32;
            // SAFETY: valid key handle and UTF-16 output buffer.
            let rc = unsafe {
                RegEnumKeyExW(
                    root_key,
                    idx,
                    name_buf.as_mut_ptr(),
                    &mut cch,
                    core::ptr::null_mut(),
                    core::ptr::null_mut(),
                    core::ptr::null_mut(),
                    core::ptr::null_mut(),
                )
            };
            if rc == ERROR_NO_MORE_ITEMS || rc != ERROR_SUCCESS {
                break;
            }
            idx += 1;
            let iface_name = String::from_utf16_lossy(&name_buf[..(cch as usize).min(name_buf.len())]);
            let iface_lower = iface_name.to_ascii_lowercase();
            let is_mca = iface_lower.contains("ntas0080");
            let is_aop = iface_lower.contains("aura8157") || iface_lower.contains("ntas0081");
            if !is_mca && !is_aop {
                continue;
            }
            // Enumerate reference-string subkeys (e.g. `#Apple Internal Speakers`, `#...`).
            let iface_path = format!(r"{class_root}\{iface_name}");
            let Ok(iface_key) = reg_open(HKEY_LOCAL_MACHINE, &iface_path, KEY_READ) else {
                continue;
            };
            let mut ridx = 0u32;
            loop {
                let mut rbuf = [0u16; 256];
                let mut rcch = rbuf.len() as u32;
                // SAFETY: valid key handle and UTF-16 output buffer.
                let rrc = unsafe {
                    RegEnumKeyExW(
                        iface_key,
                        ridx,
                        rbuf.as_mut_ptr(),
                        &mut rcch,
                        core::ptr::null_mut(),
                        core::ptr::null_mut(),
                        core::ptr::null_mut(),
                        core::ptr::null_mut(),
                    )
                };
                if rrc == ERROR_NO_MORE_ITEMS || rrc != ERROR_SUCCESS {
                    break;
                }
                ridx += 1;
                let ref_name = String::from_utf16_lossy(&rbuf[..(rcch as usize).min(rbuf.len())]);
                if !ref_name.starts_with('#') {
                    continue;
                }
                let ref_lower = ref_name.to_ascii_lowercase();
                if is_aop && !ref_lower.contains("speaker") {
                    continue;
                }
                if ref_lower.contains("headphone") || ref_lower.contains("microphone") {
                    continue;
                }
                let fx0_path = format!(r"{iface_path}\{ref_name}\Device Parameters\FX\0");
                if attach {
                    if let Ok(fk) = reg_create(HKEY_LOCAL_MACHINE, &fx0_path) {
                        let _ = reg_set_sz(fk, Some(PKEY_FX_ASSOCIATION), KSNODETYPE_ANY);
                        let _ = reg_set_sz(fk, Some(PKEY_FX_ENDPOINT_EFFECT_CLSID), CLSID_AURORA_SGV2_APO_STR);
                        let _ = reg_set_multi_sz(fk, PKEY_EFX_PROCESSING_MODES_STREAMING, &[AUDIO_MODE_DEFAULT]);
                        // SAFETY: closing created registry handle.
                        unsafe { RegCloseKey(fk) };
                        updated += 1;
                    }
                } else {
                    let w = to_wide(&fx0_path);
                    // SAFETY: valid HKLM handle and NUL-terminated subkey path.
                    let del_rc = unsafe { RegDeleteTreeW(HKEY_LOCAL_MACHINE, w.as_ptr()) };
                    if del_rc == ERROR_SUCCESS {
                        updated += 1;
                    }
                }
            }
            // SAFETY: closing opened registry handle.
            unsafe { RegCloseKey(iface_key) };
        }
        // SAFETY: closing opened registry handle.
        unsafe { RegCloseKey(root_key) };
    }
    updated
}

fn attach_or_detach_mmdevices(attach: bool) -> usize {
    let Ok(render_key) = reg_open(HKEY_LOCAL_MACHINE, MMDEVICES_RENDER_KEY, KEY_READ) else {
        return 0;
    };
    let mut updated = 0usize;
    let mut idx = 0u32;
    loop {
        let mut name_buf = [0u16; 256];
        let mut cch = name_buf.len() as u32;
        // SAFETY: valid key handle and UTF-16 buffer.
        let rc = unsafe {
            RegEnumKeyExW(
                render_key,
                idx,
                name_buf.as_mut_ptr(),
                &mut cch,
                core::ptr::null_mut(),
                core::ptr::null_mut(),
                core::ptr::null_mut(),
                core::ptr::null_mut(),
            )
        };
        if rc == ERROR_NO_MORE_ITEMS || rc != ERROR_SUCCESS {
            break;
        }
        idx += 1;
        let ep_id = String::from_utf16_lossy(&name_buf[..(cch as usize).min(name_buf.len())]);
        let props_path = format!(r"{MMDEVICES_RENDER_KEY}\{ep_id}\Properties");
        let is_apple_speakers = reg_open(HKEY_LOCAL_MACHINE, &props_path, KEY_READ)
            .map(|pk| {
                let fn_name = reg_query_sz(pk, PKEY_DEVICE_FRIENDLY_NAME).unwrap_or_default().to_ascii_lowercase();
                let full_name = reg_query_sz(pk, PKEY_DEVICE_FULL_NAME).unwrap_or_default().to_ascii_lowercase();
                let desc = reg_query_sz(pk, PKEY_DEVICE_DESC).unwrap_or_default().to_ascii_lowercase();
                let iface = reg_query_sz(pk, PKEY_DEVICE_IFACE_NAME).unwrap_or_default().to_ascii_lowercase();
                let devinst = reg_query_sz(pk, PKEY_ENDPOINT_DEVINST).unwrap_or_default().to_ascii_lowercase();
                // SAFETY: closing opened registry handle.
                unsafe { RegCloseKey(pk) };
                // Check endpoint-specific fields only (`fn_name` and `devinst`), never the parent
                // adapter name/description (`desc`, `iface`, `full_name`), which on multi-circuit
                // AppleAopAudio mentions microphones and headphone jack for every endpoint.
                let endpoint_id_fields = [&fn_name, &devinst];
                let is_non_speaker = endpoint_id_fields
                    .iter()
                    .any(|s| s.contains("headphone") || s.contains("microphone"));
                let is_aop_speaker = (devinst.contains("aura8157") || devinst.contains("ntas0081"))
                    && endpoint_id_fields.iter().any(|s| s.contains("speaker"));
                let is_mca_or_named_speaker = [&fn_name, &full_name, &desc, &iface, &devinst]
                    .iter()
                    .any(|s| {
                        s.contains("apple internal speakers")
                            || s.contains("apple mca")
                            || s.contains("ntas0080")
                            || s.contains("apple speaker")
                    });
                !is_non_speaker && (is_aop_speaker || is_mca_or_named_speaker)
            })
            .unwrap_or(false);
        if !is_apple_speakers {
            continue;
        }
        let fx_path = format!(r"{MMDEVICES_RENDER_KEY}\{ep_id}\FxProperties");
        if attach {
            let open_res = match reg_create(HKEY_LOCAL_MACHINE, &fx_path) {
                Err(ERROR_ACCESS_DENIED) => {
                    let _ = grant_hklm_key_write(&format!(r"{MMDEVICES_RENDER_KEY}\{ep_id}"));
                    let _ = grant_hklm_key_write(&fx_path);
                    reg_create(HKEY_LOCAL_MACHINE, &fx_path)
                }
                other => other,
            };
            match open_res {
                Ok(fk) => {
                    let _ = reg_set_sz(fk, Some(PKEY_FX_ASSOCIATION), KSNODETYPE_ANY);
                    let _ = reg_set_sz(fk, Some(PKEY_FX_ENDPOINT_EFFECT_CLSID), CLSID_AURORA_SGV2_APO_STR);
                    let _ = reg_set_multi_sz(fk, PKEY_EFX_PROCESSING_MODES_STREAMING, &[AUDIO_MODE_DEFAULT]);
                    let _ = reg_set_dword(fk, PKEY_AUDIOENDPOINT_DISABLE_SYSFX, 0);
                    // SAFETY: closing created registry handle.
                    unsafe { RegCloseKey(fk) };
                    updated += 1;
                }
                Err(rc) => {
                    eprintln!("register-apo: matched endpoint {ep_id} but failed to open FxProperties (win32 error {rc})");
                }
            }
        } else {
            let open_res = match reg_open(HKEY_LOCAL_MACHINE, &fx_path, KEY_WRITE) {
                Err(ERROR_ACCESS_DENIED) => {
                    let _ = grant_hklm_key_write(&fx_path);
                    reg_open(HKEY_LOCAL_MACHINE, &fx_path, KEY_WRITE)
                }
                other => other,
            };
            if let Ok(fk) = open_res {
                for val in [PKEY_FX_ASSOCIATION, PKEY_FX_ENDPOINT_EFFECT_CLSID, PKEY_EFX_PROCESSING_MODES_STREAMING] {
                    let w = to_wide(val);
                    // SAFETY: valid registry handle and NUL-terminated value name.
                    unsafe { RegDeleteValueW(fk, w.as_ptr()) };
                }
                // SAFETY: closing opened registry handle.
                unsafe { RegCloseKey(fk) };
                updated += 1;
            }
        }
    }
    // SAFETY: closing opened registry handle.
    unsafe { RegCloseKey(render_key) };
    updated
}

fn cmd_register_apo(args: &[String]) -> i32 {
    let mut dll_path: Option<PathBuf> = None;
    let mut allow_test_signed = false;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--dll" => {
                i += 1;
                let Some(p) = args.get(i) else { return usage() };
                dll_path = Some(PathBuf::from(p));
            }
            "--allow-test-signed" => allow_test_signed = true,
            _ => return usage(),
        }
        i += 1;
    }
    let dll = dll_path.unwrap_or_else(|| {
        std::env::current_exe()
            .ok()
            .and_then(|p| p.parent().map(|d| d.join("sgv2_apo.dll")))
            .unwrap_or_else(|| PathBuf::from(r"C:\Program Files\AuroraSilicon\speakerguardd\sgv2_apo.dll"))
    });
    let dll_str = dll.to_string_lossy().into_owned();

    let clsid_key = match reg_create(HKEY_LOCAL_MACHINE, APO_CLSID_SUBKEY) {
        Ok(k) => k,
        Err(rc) => {
            eprintln!("register-apo: cannot create CLSID key (win32 error {rc}; run elevated)");
            return 1;
        }
    };
    let _ = reg_set_sz(clsid_key, None, "Aurora Silicon SpeakerGuard v2 APO");
    // SAFETY: closing created registry key.
    unsafe { RegCloseKey(clsid_key) };

    let inproc_path = format!(r"{APO_CLSID_SUBKEY}\InprocServer32");
    if let Ok(ik) = reg_create(HKEY_LOCAL_MACHINE, &inproc_path) {
        let _ = reg_set_sz(ik, None, &dll_str);
        let _ = reg_set_sz(ik, Some("ThreadingModel"), "Both");
        // SAFETY: closing created registry key.
        unsafe { RegCloseKey(ik) };
    }

    if let Ok(ak) = reg_create(HKEY_LOCAL_MACHINE, APO_REG_SUBKEY) {
        let _ = reg_set_sz(ak, Some("FriendlyName"), "Aurora Silicon SpeakerGuard v2 APO");
        let _ = reg_set_sz(ak, Some("Copyright"), "Copyright (c) 2026 The Aurora Silicon Contributors");
        let _ = reg_set_dword(ak, "MajorVersion", 1);
        let _ = reg_set_dword(ak, "MinorVersion", 0);
        // APO_FLAG_INPLACE | APO_FLAG_DEFAULT
        let _ = reg_set_dword(ak, "Flags", 0x0000_000F);
        let _ = reg_set_dword(ak, "MinInputConnections", 1);
        let _ = reg_set_dword(ak, "MaxInputConnections", 1);
        let _ = reg_set_dword(ak, "MinOutputConnections", 1);
        let _ = reg_set_dword(ak, "MaxOutputConnections", 1);
        let _ = reg_set_dword(ak, "MaxInstances", u32::MAX);
        let _ = reg_set_dword(ak, "NumAPOInterfaces", 5);
        let _ = reg_set_sz(ak, Some("APOInterface0"), IID_IAPO_STR);
        let _ = reg_set_sz(ak, Some("APOInterface1"), IID_IAPO_RT_STR);
        let _ = reg_set_sz(ak, Some("APOInterface2"), IID_IAPO_CFG_STR);
        let _ = reg_set_sz(ak, Some("APOInterface3"), IID_IAUDIO_SYSFX_STR);
        let _ = reg_set_sz(ak, Some("APOInterface4"), IID_IAUDIO_SYSFX2_STR);
        // SAFETY: closing created registry key.
        unsafe { RegCloseKey(ak) };
    }

    if allow_test_signed {
        if let Ok(ak) = reg_create(HKEY_LOCAL_MACHINE, AUDIO_SYSTEM_SUBKEY) {
            let _ = reg_set_dword(ak, "DisableProtectedAudioDG", 1);
            // SAFETY: closing created registry key.
            unsafe { RegCloseKey(ak) };
        }
    }

    let iface_attached = attach_or_detach_device_classes(true);
    let ep_attached = attach_or_detach_mmdevices(true);
    println!(
        "registered {CLSID_AURORA_SGV2_APO_STR} -> {dll_str} (attached to {iface_attached} audio device interface(s), {ep_attached} MMDevice endpoint(s), allow_test_signed={allow_test_signed})"
    );
    0
}

fn cmd_unregister_apo() -> i32 {
    let iface_detached = attach_or_detach_device_classes(false);
    let ep_detached = attach_or_detach_mmdevices(false);
    for path in [APO_REG_SUBKEY, APO_CLSID_SUBKEY] {
        let w = to_wide(path);
        // SAFETY: valid HKLM handle and NUL-terminated subkey.
        unsafe { RegDeleteTreeW(HKEY_LOCAL_MACHINE, w.as_ptr()) };
    }
    println!(
        "unregistered {CLSID_AURORA_SGV2_APO_STR} (detached from {iface_detached} audio device interface(s), {ep_detached} MMDevice endpoint(s))"
    );
    0
}
