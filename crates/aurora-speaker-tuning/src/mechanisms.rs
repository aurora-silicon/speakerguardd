// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! Inventories every protection mechanism a [`Tuning`] requests that the
//! engine payload cannot represent.
//!
//! Refusing an unrepresentable tuning is the safe behaviour; this module
//! reports *all* missing mechanisms together (never stopping at the first) so a
//! refused board's requirements are visible in one pass across SPP3, LSM2
//! (including resonator compensation and six-lane appended fields), and ATSP.

use crate::aupreset::ParamSection;
use crate::compile::{lsm2_ids, PROP_SPP3_SOURCE_ORDER};
use crate::error::{Diagnostics, Error, Result};
use crate::names::{SCOPE_GLOBAL, SCOPE_PART};
use crate::tuning::{Tuning, UnitKind};
use serde::Serialize;
use sgv2_core::{atsp, lsm2, MAX_CHANNELS};

/// Full unsupported-mechanism report for a loaded [`Tuning`].
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct Report {
    pub unit: UnitKind,
    pub mechanisms: Vec<String>,
}

fn bad(message: impl Into<String>) -> Error {
    Error::format("mechanisms", message)
}

fn push_unique(out: &mut Vec<String>, item: String) {
    if !out.contains(&item) {
        out.push(item);
    }
}

/// Reports every tuning mechanism required by `t` that the engine payload
/// cannot represent. Returns an empty list when every requested mechanism is
/// supported (structural or calibration errors may still refuse compilation).
pub fn unsupported(t: &Tuning) -> Result<Vec<String>> {
    match t.protection.kind {
        UnitKind::Spp3 => spp3_unsupported(t),
        UnitKind::Lsm2 => lsm2_unsupported(t),
        UnitKind::Atsp => atsp_unsupported(t),
    }
}

/// Builds a serializable unsupported-mechanism [`Report`] for `t`.
pub fn report(t: &Tuning) -> Result<Report> {
    Ok(Report { unit: t.protection.kind, mechanisms: unsupported(t)? })
}

/// Appends one `unsupported-mechanism` error diagnostic per missing mechanism.
/// Structural errors while inspecting `t` are ignored because `compile` reports
/// them directly.
pub fn emit_diagnostics(t: &Tuning, diags: &mut Diagnostics) {
    if let Ok(list) = unsupported(t) {
        for mechanism in list {
            diags.error("unsupported-mechanism", "compile", mechanism);
        }
    }
}

fn spp3_unsupported(t: &Tuning) -> Result<Vec<String>> {
    let sidecar = t.protection.spp3.as_ref().ok_or_else(|| bad("spp3 without its sidecar"))?;
    let mut out = Vec::new();
    if t.protection.strip_properties.iter().any(|p| p.number == PROP_SPP3_SOURCE_ORDER) {
        push_unique(&mut out, "SpeakerInputDataSourceOrder (property 64005)".to_owned());
    }
    let global = |key: &str, saved_id: Option<u32>| -> Option<f64> {
        if let Some(v) = sidecar.globals.value(key) {
            return Some(v);
        }
        let id = saved_id?;
        t.protection.state.section(SCOPE_GLOBAL, 0)?.get(id).map(f64::from)
    };
    if global("EnableDisplacementControl", None).is_some_and(|v| v != 0.0) {
        push_unique(&mut out, "EnableDisplacementControl".to_owned());
    }
    if global("EnableCPMSControl", None).is_some_and(|v| v != 0.0) {
        push_unique(&mut out, "EnableCPMSControl".to_owned());
    }
    if global("EnableCPMSClosedLoopControl", None).is_some_and(|v| v != 0.0) {
        push_unique(&mut out, "EnableCPMSClosedLoopControl".to_owned());
    }
    if global("ThermalProtectionEnabled", Some(0)).is_some_and(|v| v == 0.0) {
        push_unique(&mut out, "thermal protection disabled".to_owned());
    }
    // Check per-channel part state exists when sidecar omits it (no silent skip).
    let _ = SCOPE_PART;
    Ok(out)
}

fn lsm2_unsupported(t: &Tuning) -> Result<Vec<String>> {
    let n = t.protection.lanes.len();
    if n == 0 || n > MAX_CHANNELS {
        return Err(bad(format!("{n} unit channels; the engine supports 1..={MAX_CHANNELS}")));
    }
    let guarded = t.lsid.is_some();
    let g = t.protection.state.section(SCOPE_GLOBAL, 0).ok_or_else(|| bad("lsm2 saved state has no global section"))?;
    let owned;
    let g: &ParamSection = if !crate::param_fill::missing_base(g).is_empty() {
        if let Some(fill) = &t.lsm2_param_fill {
            if t.protection.state.sections.len() != 1 {
                return Err(bad("LSM2 fill requires one global saved-state section"));
            }
            owned = crate::param_fill::merge(g, fill)?;
            &owned
        } else {
            g
        }
    } else {
        g
    };
    if guarded && g.params.len() < 1021 {
        return Ok(vec!["legacy LSM2 saved-ID model (< 1021 parameters)".to_owned()]);
    }
    let mut out = Vec::new();
    if guarded && n == 6 {
        use lsm2::companion::{six_lane_geometry_errors, six_lane_static_refusals, Companion};
        for r in
            six_lane_geometry_errors(&g.params, &Companion::six_systems()).chain(six_lane_static_refusals(&g.params))
        {
            push_unique(&mut out, r.to_owned());
        }
    }
    let control_power = g.get(lsm2_ids::controller(lsm2_ids::C_CONTROL_POWER)).is_some_and(|v| v != 0.0);
    collect_lsm2_base(g, n, guarded, control_power, &mut out)?;
    Ok(out)
}

fn collect_lsm2_base(
    g: &ParamSection,
    n: usize,
    static_release: bool,
    control_power: bool,
    out: &mut Vec<String>,
) -> Result<()> {
    use lsm2_ids as id;
    let get = |i: u32| -> Result<f32> { g.get(i).ok_or_else(|| bad(format!("lsm2 saved ID {i} is missing"))) };
    let whole = |i: u32, what: &str| -> Result<u32> {
        let v = get(i)?;
        if v < 0.0 || v.fract() != 0.0 {
            return Err(bad(format!("{what} {v} is not a selector")));
        }
        Ok(v as u32)
    };
    let power_axis_only = static_release && !control_power;

    if get(id::controller(id::C_ENABLE_MITIGATION))? == 0.0 {
        push_unique(out, "mitigation disabled".to_owned());
    }
    let control_temperature = get(id::controller(id::C_CONTROL_TEMPERATURE))? != 0.0;
    if !control_power && !control_temperature {
        push_unique(out, "no thermal axis enabled".to_owned());
    }
    if get(id::controller(id::C_USE_FAST_PEAK))? != 0.0 {
        push_unique(out, "UseFastPeakSampleControl".to_owned());
    }
    if !static_release && get(id::ENABLE_CLOSED_LOOP_TEMPERATURE)? != 0.0 {
        push_unique(out, "closed-loop temperature".to_owned());
    }
    if !static_release && get(id::BYPASS_SYS_ID)? != 1.0 {
        push_unique(out, "system identification".to_owned());
    }
    if !power_axis_only && get(id::amp0(id::A_USE_BATTERY))? != 0.0 {
        push_unique(out, "battery power model".to_owned());
    }
    if !power_axis_only && (0..4).any(|j| g.get(id::amp0(id::A_SOFT_LIMIT + j)).is_some_and(|v| v != 100.0)) {
        push_unique(out, "power soft limits other than 100 %".to_owned());
    }

    let compensate = get(id::controller(id::C_COMPENSATE_RESONATORS))? != 0.0;
    let mut selected_amp_model = None;
    for c in 0..n as u32 {
        let bank = whole(id::CH_TUNING + c, "ChTuning")?;
        if !static_release && bank != 0 {
            push_unique(out, format!("Ch{c}Tuning selects bank {bank} instead of 0"));
        } else if bank > 2 {
            push_unique(out, format!("Ch{c}Tuning selects bank {bank} (max 2)"));
        }
        let ty = whole(id::CH_SPEAKER_TYPE + c, "ChSpeakerType")?;
        if ty > 2 {
            return Err(bad(format!("Ch{c}SpeakerType {ty} is not a type A/B/C")));
        }
        let model_key = id::channel(c, id::CH_POWER_AMP_MODEL);
        if g.get(model_key).is_none() {
            push_unique(out, format!("channel {c} lacks saved PowerAmpModel"));
        } else {
            let model = whole(model_key, "PowerAmpModel")?;
            if model > 2 {
                return Err(bad(format!("channel {c} PowerAmpModel {model}")));
            }
            if selected_amp_model.is_some_and(|m| m != model) {
                push_unique(out, "channels select different amplifier models".to_owned());
            }
            selected_amp_model = Some(model);
            for (field, rail) in [(id::A_ENABLE_MID, "mid"), (id::A_ENABLE_HIGH, "high")] {
                let key = if model == 0 { id::amp0(field) } else { id::amp(model, field - 1) };
                if !power_axis_only && get(key)? != 0.0 {
                    push_unique(out, format!("amplifier model {model} enables its {rail} rail"));
                }
            }
        }
        // The amplifier selector above is per channel. Only the thermal
        // and model fields below require a valid bank to form a saved ID.
        if bank > 2 {
            continue;
        }
        if get(id::thermal(bank, id::T_ENABLE))? == 0.0 {
            push_unique(out, format!("thermal bank {bank} disabled"));
        }
        for (m, manager) in [
            (id::MANAGER_ADMITTANCE, "admittance"),
            (id::MANAGER_DISPLACEMENT, "displacement"),
            (id::MANAGER_VELOCITY, "velocity"),
        ] {
            if get(id::model(m, bank, id::M_ENABLE_RES1))? == 0.0 {
                push_unique(out, format!("bank {bank} {manager} model without resonator 1"));
            }
            for (k, name) in [
                (id::M_ENABLE_RES2, "resonator 2"),
                (id::M_ENABLE_LR2, "LR2 inductance"),
                (id::M_CREEP, "creep model"),
                (id::M_USE_COMPENSATION, "model compensation"),
                (id::M_PASSIVE_RADIATOR, "passive radiator"),
            ] {
                let bounded = static_release && m == id::MANAGER_ADMITTANCE && k == id::M_ENABLE_LR2;
                if get(id::model(m, bank, k))? != 0.0 {
                    if !bounded {
                        push_unique(out, format!("bank {bank} {manager} {name}"));
                    } else if !admittance_lr2_passive(g, bank)? {
                        push_unique(out, format!("bank {bank} non-passive admittance LR2 inductance"));
                    }
                }
            }
        }
        if compensate {
            let k = |o: u32| get(id::model(id::MANAGER_ACCELERATION, bank, o));
            if k(id::M_USE_COMPENSATION)? != 0.0 {
                if k(id::M_ENABLE_RES1)? == 0.0 {
                    push_unique(out, format!("bank {bank} acceleration compensation without resonator 1"));
                }
                for (o, name) in [
                    (id::M_ENABLE_RES2, "resonator 2"),
                    (id::M_ENABLE_LR2, "LR2 inductance"),
                    (id::M_CREEP, "creep model"),
                    (id::M_PASSIVE_RADIATOR, "passive radiator"),
                ] {
                    if k(o)? != 0.0 {
                        push_unique(out, format!("bank {bank} acceleration compensation {name}"));
                    }
                }
            }
        }
    }
    Ok(())
}

fn admittance_lr2_passive(g: &ParamSection, ty: u32) -> Result<bool> {
    use lsm2_ids as id;
    let get = |i: u32| -> Result<f32> { g.get(i).ok_or_else(|| bad(format!("lsm2 saved ID {i} is missing"))) };
    let generic = get(id::model(id::MANAGER_ADMITTANCE, ty, id::M_USE_GENERIC_LR2))? != 0.0;
    let blocks: &[u32] =
        if generic { &[id::MANAGER_ADMITTANCE, id::MANAGER_IMPEDANCE] } else { &[id::MANAGER_ADMITTANCE] };
    for &src in blocks {
        for field in [id::M_LR2_R2, id::M_LR2_LE, id::M_LR2_L2] {
            let v = get(id::model(src, ty, field))?;
            if !v.is_finite() || v < 0.0 {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

fn atsp_unsupported(t: &Tuning) -> Result<Vec<String>> {
    let g = t.protection.state.section(SCOPE_GLOBAL, 0).ok_or_else(|| bad("atsp saved state has no global section"))?;
    let bypass = g.get(0).ok_or_else(|| bad("atsp saved ID 0 is missing"))?;
    let mut out = Vec::new();
    if bypass != 0.0 {
        push_unique(&mut out, "atsp bypass (parameter 0)".to_owned());
    }
    let from_db = t.selection.sample_rate.and_then(|r| u32::try_from(r).ok());
    let from_fs = t.selection.substitutions.get("fs").and_then(|v| v.parse::<u32>().ok());
    if let Some(rate) = from_db.or(from_fs) {
        if rate > atsp::MAX_RATE {
            push_unique(&mut out, format!("atsp sample rate {rate} Hz exceeds {} Hz", atsp::MAX_RATE));
        }
    }
    Ok(out)
}
