// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! Bound spatial audio parameter blob (`SGV2SPT\0`, version 1).
//! Layout (little-endian): magic[8], version u32, flags u32 (0), sample_rate u32,
//! channels u32 (12), machine[8], acoustic_id u32, unit[32], payload_len u32 (480),
//! payload (12 * 5 f64), CRC-32 u32.

use super::{ChannelSpec, Params, CHANNELS};
use crate::blob::{crc32, BlobError, MACHINE_LEN};
use alloc::vec::Vec;

pub const MAGIC: [u8; 8] = *b"SGV2SPT\0";
pub const VERSION: u32 = 1;
pub const HEADER_LEN: usize = 72;
pub const UNIT_LEN: usize = 32;
pub const PAYLOAD_LEN: usize = CHANNELS * 5 * 8;
pub const TOTAL_LEN: usize = HEADER_LEN + PAYLOAD_LEN + 4;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Binding {
    pub machine: [u8; MACHINE_LEN],
    pub acoustic_id: u32,
    pub unit: [u8; UNIT_LEN],
}

impl Binding {
    pub fn machine(&self) -> Option<&str> {
        let end = self.machine.iter().position(|&b| b == 0).unwrap_or(MACHINE_LEN);
        if end == 0 || self.machine[end..].iter().any(|&b| b != 0) {
            return None;
        }
        core::str::from_utf8(&self.machine[..end]).ok()
    }
    pub fn unit_bound(&self) -> bool {
        self.unit.iter().any(|&b| b != 0)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    pub version: u32,
    pub flags: u32,
    pub sample_rate: u32,
    pub channels: u32,
    pub binding: Binding,
    pub payload_len: u32,
}

type Result<T> = core::result::Result<T, BlobError>;

fn get_u32(src: &[u8], at: usize) -> Result<u32> {
    let b: [u8; 4] = src.get(at..at + 4).ok_or(BlobError::Short)?.try_into().map_err(|_| BlobError::Short)?;
    Ok(u32::from_le_bytes(b))
}

fn get_f64(src: &[u8], at: usize) -> Result<f64> {
    let b: [u8; 8] = src.get(at..at + 8).ok_or(BlobError::Short)?.try_into().map_err(|_| BlobError::Short)?;
    let v = f64::from_le_bytes(b);
    v.is_finite().then_some(v).ok_or(BlobError::Unstable)
}

pub fn encode(params: &Params, binding: &Binding) -> Option<Vec<u8>> {
    if !params.valid() || binding.machine().is_none() {
        return None;
    }
    let mut out = Vec::with_capacity(TOTAL_LEN);
    out.extend_from_slice(&MAGIC);
    for w in [VERSION, 0, params.sample_rate, CHANNELS as u32] {
        out.extend_from_slice(&w.to_le_bytes());
    }
    out.extend_from_slice(&binding.machine);
    out.extend_from_slice(&binding.acoustic_id.to_le_bytes());
    out.extend_from_slice(&binding.unit);
    out.extend_from_slice(&(PAYLOAD_LEN as u32).to_le_bytes());
    for c in &params.channels {
        for v in [c.azimuth_deg, c.elevation_deg, c.distance, c.gain, c.delay_s] {
            out.extend_from_slice(&v.to_le_bytes());
        }
    }
    out.extend_from_slice(&crc32(&out).to_le_bytes());
    Some(out)
}

pub fn decode(bytes: &[u8]) -> Result<(Header, Params)> {
    if bytes.len() < HEADER_LEN + 4 {
        return Err(BlobError::Short);
    }
    if bytes[..8] != MAGIC {
        return Err(BlobError::Magic);
    }
    let (version, flags) = (get_u32(bytes, 8)?, get_u32(bytes, 12)?);
    if version != VERSION || flags != 0 {
        return Err(BlobError::Version);
    }
    let (sample_rate, channels) = (get_u32(bytes, 16)?, get_u32(bytes, 20)?);
    if channels as usize != CHANNELS {
        return Err(BlobError::Length);
    }
    let mut machine = [0u8; MACHINE_LEN];
    machine.copy_from_slice(&bytes[24..32]);
    let acoustic_id = get_u32(bytes, 32)?;
    let mut unit = [0u8; UNIT_LEN];
    unit.copy_from_slice(&bytes[36..68]);
    let payload_len = get_u32(bytes, 68)?;
    if payload_len as usize != PAYLOAD_LEN || bytes.len() != TOTAL_LEN {
        return Err(BlobError::Length);
    }
    if crc32(&bytes[..TOTAL_LEN - 4]) != get_u32(bytes, TOTAL_LEN - 4)? {
        return Err(BlobError::Crc);
    }
    let binding = Binding { machine, acoustic_id, unit };
    if binding.machine().is_none() {
        return Err(BlobError::Length);
    }
    let mut specs = [ChannelSpec::new(0.0, 0.0, 1.0, 1.0, 0.0); CHANNELS];
    for (i, slot) in specs.iter_mut().enumerate() {
        let at = HEADER_LEN + i * 40;
        *slot = ChannelSpec::new(
            get_f64(bytes, at)?,
            get_f64(bytes, at + 8)?,
            get_f64(bytes, at + 16)?,
            get_f64(bytes, at + 24)?,
            get_f64(bytes, at + 32)?,
        );
    }
    let params = Params { sample_rate, channels: specs };
    if !params.valid() {
        return Err(BlobError::Unstable);
    }
    Ok((Header { version, flags, sample_rate, channels, binding, payload_len }, params))
}
