// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! Windows COM DLL entry points for `sgv2_apo.dll`.

use core::ffi::{c_char, c_void, CStr};
use sgv2_win::apo;
use sgv2_win::ioctl::Guid;

/// Standard COM DLL class object factory export.
///
/// # Safety
/// Called by COM (`CoGetClassObject` / `audiodg.exe`) with valid COM pointers.
#[no_mangle]
pub unsafe extern "system" fn DllGetClassObject(
    rclsid: *const Guid,
    riid: *const Guid,
    ppv: *mut *mut c_void,
) -> i32 {
    // SAFETY: forwarded to `sgv2_win::apo::dll_get_class_object`.
    unsafe { apo::dll_get_class_object(rclsid, riid, ppv) }
}

/// Standard COM DLL unload check export.
#[no_mangle]
pub extern "system" fn DllCanUnloadNow() -> i32 {
    apo::dll_can_unload_now()
}

/// Self-test export callable from diagnostics/E2E harnesses on Windows.
/// Returns the `sgv2_core::Health` bitmask (0 on healthy protection).
///
/// # Safety
/// `params_path` and `page_path` must be valid NUL-terminated UTF-8 strings.
#[no_mangle]
pub unsafe extern "C" fn sgv2_apo_self_test(
    params_path: *const c_char,
    page_path: *const c_char,
    frames: u32,
) -> u32 {
    if params_path.is_null() || page_path.is_null() || frames == 0 {
        return 0xFFFF_FFFF;
    }
    // SAFETY: validated non-null NUL-terminated C strings.
    let (Ok(p), Ok(g)) = (unsafe { CStr::from_ptr(params_path) }.to_str(), unsafe { CStr::from_ptr(page_path) }.to_str())
    else {
        return 0xFFFF_FFFF;
    };
    apo::self_test_apo(p, g, frames as usize)
}
