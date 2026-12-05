// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! Built-in speaker spatial playback compiler.
//!
//! Reads the Mac's own verified tuning bundle (sourced from the pinned macOS
//! restore image) to discover whether the Mac advertises built-in speaker
//! spatial playback (`<AID>/ADM/config.plist`) and, when present, extracts
//! the per-channel virtual speaker geometry from its referenced spatial mixer
//! preset (`aumx/3dem/appl`) into a bound `SGV2SPT\0` artifact.
//!
//! No Apple tuning values or presets are embedded in this crate; synthetic
//! fixtures cover the parser and compiler in tests.

use crate::bundle::Bundle;
use crate::error::{Diagnostics, Error, Result};
use crate::machine::{Machine, Unit};
use crate::manifest::admitted;
use crate::plist::{self, Dict, Value};
use serde::Serialize;
use sgv2_core::spatial::artifact::{self, Binding};
use sgv2_core::spatial::{
    ChannelSpec, Params, CH_FC, CH_FL, CH_FR, CH_LFE, CH_RL, CH_RR, CH_SL, CH_SR, CH_TFL, CH_TFR, CH_TRL, CH_TRR,
};

const TYPE_AUMX: i64 = u32::from_be_bytes(*b"aumx") as i64;
const SUBTYPE_3DEM: i64 = u32::from_be_bytes(*b"3dem") as i64;
const MFR_APPL: i64 = u32::from_be_bytes(*b"appl") as i64;
/// CoreAudio `kAudioChannelLayoutTag_Stereo` (2-channel speaker feed).
const LAYOUT_STEREO: i64 = 0x0065_0002;
/// CoreAudio `kSpatialMixerOutputType_BuiltInSpeakers`.
const OUTPUT_BUILTIN_SPEAKERS: i64 = 2;

fn bad(msg: impl Into<String>) -> Error {
    Error::format("spatial", msg.into())
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "kebab-case")]
pub enum Status {
    Pass,
    Absent,
    Refused,
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Report {
    pub status: Status,
    pub aid: String,
    pub preset: Option<String>,
    pub sample_rate: u32,
    pub overridden_channels: usize,
    pub ignored_labels: Vec<i64>,
    pub detail: String,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Compiled {
    pub params: Option<Params>,
    pub report: Report,
}

fn dict<'a>(d: &'a Dict, k: &str) -> Option<&'a Dict> {
    match d.get(k) {
        Some(Value::Dict(v)) => Some(v),
        _ => None,
    }
}

fn str_val<'a>(d: &'a Dict, k: &str) -> Option<&'a str> {
    match d.get(k) {
        Some(Value::String(s)) => Some(s.as_str()),
        _ => None,
    }
}

fn int_val(d: &Dict, k: &str) -> Option<i64> {
    match d.get(k) {
        Some(Value::Integer(i)) => i64::try_from(*i).ok(),
        _ => None,
    }
}

fn num_val(d: &Dict, k: &str) -> Option<f64> {
    d.get(k).and_then(Value::as_number).filter(|v| v.is_finite())
}

/// Maps public CoreAudio `AudioChannelLabel` constants to our 7.1.4 bed indices.
fn label_to_slot(label: i64) -> Option<usize> {
    match label {
        1 => Some(CH_FL),
        2 => Some(CH_FR),
        3 => Some(CH_FC),
        4 => Some(CH_LFE),
        5 => Some(CH_SL),
        6 => Some(CH_SR),
        13 => Some(CH_TFL),
        15 => Some(CH_TFR),
        33 => Some(CH_RL),
        34 => Some(CH_RR),
        52 => Some(CH_TRL),
        54 => Some(CH_TRR),
        _ => None,
    }
}

fn find_preset_path(b: &Bundle) -> Result<Option<String>> {
    let adm_path = format!("{}/ADM/config.plist", b.manifest.aid);
    let Some(raw) = b.files.get(&adm_path) else {
        return Ok(None);
    };
    let (Value::Dict(root), _) = plist::parse(raw).map_err(|e| bad(format!("{adm_path}: {e}")))? else {
        return Err(bad(format!("{adm_path}: root is not a dictionary")));
    };
    let Some(sp) = dict(&root, "spatial playback") else {
        return Ok(None);
    };
    let cfgs = dict(sp, "DSPConfigurations").ok_or_else(|| bad(format!("{adm_path}: missing DSPConfigurations")))?;
    let base = str_val(cfgs, "FilePathBase").ok_or_else(|| bad(format!("{adm_path}: missing FilePathBase")))?;
    let Some(mc) = dict(cfgs, "Multi Channel - Built-in Speaker") else {
        return Ok(None);
    };
    let Some(Value::Array(overrides)) = mc.get("AUPresetOverrides") else {
        return Err(bad(format!("{adm_path}: missing AUPresetOverrides")));
    };
    let file = overrides
        .iter()
        .filter_map(|v| match v {
            Value::Dict(d) => Some(d),
            _ => None,
        })
        .find(|d| str_val(d, "BoxName") == Some("Spatializer"))
        .or_else(|| {
            overrides.first().and_then(|v| match v {
                Value::Dict(d) => Some(d),
                _ => None,
            })
        })
        .and_then(|d| str_val(d, "FileName"))
        .ok_or_else(|| bad(format!("{adm_path}: no Spatializer preset file name")))?;
    let rel = format!("{}/{}", base.trim_end_matches('/'), file.trim_start_matches('/'));
    if !admitted(&rel) {
        return Err(bad(format!("{adm_path}: inadmissible preset path {rel:?}")));
    }
    Ok(Some(rel))
}

fn first_dict<'a>(d: &'a Dict, k: &str) -> Option<&'a Dict> {
    match d.get(k) {
        Some(Value::Array(arr)) => arr.first().and_then(|v| match v {
            Value::Dict(x) => Some(x),
            _ => None,
        }),
        _ => None,
    }
}

/// Read and validate the Mac's spatial playback configuration from `b`.
pub fn compile(b: &Bundle, sample_rate: u32) -> Result<Compiled> {
    let aid = b.manifest.aid.clone();
    let Some(preset_path) = find_preset_path(b)? else {
        return Ok(Compiled {
            params: None,
            report: Report {
                status: Status::Absent,
                aid,
                preset: None,
                sample_rate,
                overridden_channels: 0,
                ignored_labels: Vec::new(),
                detail: "bundle does not advertise built-in speaker spatial playback".into(),
            },
        });
    };
    let raw = b.files.get(&preset_path).ok_or_else(|| bad(format!("missing spatial preset {preset_path}")))?;
    let (Value::Dict(root), _) = plist::parse(raw).map_err(|e| bad(format!("{preset_path}: {e}")))? else {
        return Err(bad(format!("{preset_path}: root is not a dictionary")));
    };
    if int_val(&root, "type") != Some(TYPE_AUMX)
        || int_val(&root, "subtype") != Some(SUBTYPE_3DEM)
        || int_val(&root, "manufacturer") != Some(MFR_APPL)
    {
        return Err(bad(format!("{preset_path}: expected aumx/3dem/appl preset")));
    }
    let out_layout = first_dict(&root, "OutputProperties").and_then(|d| int_val(d, "3220"));
    if out_layout != Some(LAYOUT_STEREO) {
        return Err(bad(format!("{preset_path}: output layout {out_layout:?} is not stereo")));
    }
    let out_type = first_dict(&root, "GlobalProperties").and_then(|d| int_val(d, "3100"));
    if out_type != Some(OUTPUT_BUILTIN_SPEAKERS) {
        return Err(bad(format!("{preset_path}: output type {out_type:?} is not built-in speakers")));
    }
    let Some(Value::Array(entries)) = root.get("AUSMChannelOverrides") else {
        return Err(bad(format!("{preset_path}: missing AUSMChannelOverrides")));
    };

    let mut params = Params::standard(sample_rate);
    let mut overridden = 0usize;
    let mut ignored = Vec::new();
    for entry in entries {
        let Value::Dict(d) = entry else {
            return Err(bad(format!("{preset_path}: channel override is not a dictionary")));
        };
        let label = int_val(d, "ChannelLabel").ok_or_else(|| bad(format!("{preset_path}: missing ChannelLabel")))?;
        let Some(slot) = label_to_slot(label) else {
            ignored.push(label);
            continue;
        };
        let spec = ChannelSpec::new(
            num_val(d, "Azimuth").ok_or_else(|| bad(format!("{preset_path}: label {label} missing Azimuth")))?,
            num_val(d, "Elevation").ok_or_else(|| bad(format!("{preset_path}: label {label} missing Elevation")))?,
            num_val(d, "Distance").ok_or_else(|| bad(format!("{preset_path}: label {label} missing Distance")))?,
            num_val(d, "Gain").ok_or_else(|| bad(format!("{preset_path}: label {label} missing Gain")))?,
            num_val(d, "Delay").ok_or_else(|| bad(format!("{preset_path}: label {label} missing Delay")))?,
        );
        if !spec.valid() {
            return Err(bad(format!("{preset_path}: label {label} has out-of-range geometry")));
        }
        params.channels[slot] = spec;
        overridden += 1;
    }
    if overridden == 0 || !params.valid() {
        return Err(bad(format!("{preset_path}: no usable spatial channel overrides")));
    }
    Ok(Compiled {
        params: Some(params),
        report: Report {
            status: Status::Pass,
            aid,
            preset: Some(preset_path),
            sample_rate,
            overridden_channels: overridden,
            ignored_labels: ignored,
            detail: format!("compiled {overridden} virtual speaker override(s)"),
        },
    })
}

/// Bind a spatial blob to `m` with the same provenance and identity rules as `compile`.
pub fn bind(b: &Bundle, m: &Machine, allow_unverified: bool, diags: &mut Diagnostics) -> Result<Binding> {
    if !b.verified {
        if !allow_unverified {
            return Err(bad("the bundle is not verified against a manifest"));
        }
        diags.warn("compile-unverified", "spatial-compile", "compiling an unverified bundle (development only)");
    }
    if let Some(a) = m.acoustic_id {
        if a != b.manifest.acoustic_id {
            return Err(bad(format!("the bundle is {}, this Mac is AID{a}", b.manifest.aid)));
        }
    }
    if let Some(board) = &b.manifest.board {
        if *board != m.board {
            return Err(bad(format!(
                "the tuning bundle was collected on a {board}, this Mac is a {}; {}",
                m.board,
                crate::compile::RECOLLECT
            )));
        }
    }
    let unit = match (&b.manifest.unit_id, &m.unit) {
        (Some(u), Unit::Known(l)) if u == l => hex32(u),
        (Some(_), Unit::Known(_)) => {
            return Err(bad(format!(
                "the tuning bundle was collected on another Mac (its unit ID is not this Mac's); {}",
                crate::compile::RECOLLECT
            )))
        }
        _ => [0u8; artifact::UNIT_LEN],
    };
    let machine = sgv2_core::blob::machine_field(&m.board)
        .ok_or_else(|| bad(format!("board {:?} does not fit the header", m.board)))?;
    Ok(Binding { machine, acoustic_id: b.manifest.acoustic_id, unit })
}

fn hex32(s: &str) -> [u8; artifact::UNIT_LEN] {
    let mut out = [0u8; artifact::UNIT_LEN];
    if s.len() == 2 * artifact::UNIT_LEN {
        for (i, o) in out.iter_mut().enumerate() {
            *o = u8::from_str_radix(&s[2 * i..2 * i + 2], 16).unwrap_or(0);
        }
    }
    out
}

/// Compile and encode a bound `SGV2SPT\0` blob, or report `Status::Absent`.
pub fn compile_blob(
    b: &Bundle,
    m: &Machine,
    sample_rate: u32,
    allow_unverified: bool,
    diags: &mut Diagnostics,
) -> Result<(Option<Vec<u8>>, Report)> {
    let c = compile(b, sample_rate)?;
    let Some(p) = c.params else {
        return Ok((None, c.report));
    };
    let binding = bind(b, m, allow_unverified, diags)?;
    let blob = artifact::encode(&p, &binding).ok_or_else(|| bad("failed to encode spatial artifact"))?;
    Ok((Some(blob), c.report))
}
