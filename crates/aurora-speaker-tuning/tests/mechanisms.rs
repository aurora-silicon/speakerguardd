// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! Mechanism-coverage diagnostics (`aurora_speaker_tuning::mechanisms`),
//! ensuring every unrepresented mechanism a refused tuning requires is
//! reported together across SPP3, LSM2 (including resonator compensation and
//! six-lane extensions), and ATSP.

mod common;

use aurora_speaker_tuning::aupreset::{ParamSection, ParamState};
use aurora_speaker_tuning::bundle::Bundle;
use aurora_speaker_tuning::compile::lsm2_ids as id;
use aurora_speaker_tuning::mechanisms;
use aurora_speaker_tuning::plist::Value;
use aurora_speaker_tuning::tuning::{Options, Tuning, UnitKind};
use aurora_speaker_tuning::Diagnostics;
use common::*;
use std::collections::BTreeMap;

fn load(files: &BTreeMap<String, Vec<u8>>, name: &str) -> Tuning {
    let dir = scratch(name);
    write_dir(&dir, files, &manifest_json(files, "25G83"));
    let b = Bundle::open(&dir).unwrap();
    let mut d = Diagnostics::default();
    let t = Tuning::load(&b, &Options::default(), &mut d).unwrap();
    assert!(!d.has_errors(), "{:?}", d.items);
    t
}

fn sidecar_name() -> String {
    format!("{}-aufx-spp3-appl.plist", AID.to_lowercase())
}

fn lsm2_files(tweak: impl Fn(&mut BTreeMap<u32, f32>)) -> BTreeMap<String, Vec<u8>> {
    let mut m: BTreeMap<u32, f32> = BTreeMap::new();
    lsm2_model(&mut m);
    tweak(&mut m);
    let state = ParamState { sections: vec![ParamSection { scope: 0, element: 0, params: m.into_iter().collect() }] };
    let mut f = spp3_files(4);
    f.insert(format!("{AID}/DSP/Graphs/builtin_speaker_out.dspg"), graph_text("lsm2").into_bytes());
    f.insert(format!("{AID}/DSP/Strips/builtin_speaker_out_general.austrip"), strip_with_state("lsm2", &state));
    f
}

#[test]
fn lsm2_reports_acceleration_compensation_with_other_mechanisms() {
    let t = load(
        &lsm2_files(|m| {
            m.insert(id::controller(id::C_USE_FAST_PEAK), 1.0);
            m.insert(id::model(id::MANAGER_DISPLACEMENT, 0, id::M_ENABLE_LR2), 1.0);
            m.insert(id::controller(id::C_COMPENSATE_RESONATORS), 1.0);
            for o in 0..30 {
                m.insert(id::model(id::MANAGER_ACCELERATION, 0, o), 0.0);
            }
            m.insert(id::model(id::MANAGER_ACCELERATION, 0, id::M_USE_COMPENSATION), 1.0);
            m.insert(id::model(id::MANAGER_ACCELERATION, 0, id::M_ENABLE_RES1), 1.0);
            m.insert(id::model(id::MANAGER_ACCELERATION, 0, id::M_ENABLE_RES2), 1.0);
            m.insert(id::model(id::MANAGER_ACCELERATION, 0, id::M_CREEP), 1.0);
        }),
        "m-lsm2-multi",
    );
    let r = mechanisms::report(&t).unwrap();
    assert_eq!(r.unit, UnitKind::Lsm2);
    for want in [
        "UseFastPeakSampleControl",
        "bank 0 displacement LR2 inductance",
        "bank 0 acceleration compensation resonator 2",
        "bank 0 acceleration compensation creep model",
    ] {
        assert!(r.mechanisms.iter().any(|s| s == want), "missing {want:?} in {:?}", r.mechanisms);
    }
    let mut diags = Diagnostics::default();
    mechanisms::emit_diagnostics(&t, &mut diags);
    assert_eq!(diags.items.len(), r.mechanisms.len());
    assert!(diags.items.iter().all(|d| d.code == "unsupported-mechanism"));

    // Negative control: a representable LSM2 tuning reports zero mechanisms.
    let clean = load(&lsm2_files(|_| {}), "m-lsm2-clean");
    assert!(mechanisms::unsupported(&clean).unwrap().is_empty());
}

#[test]
fn spp3_reports_all_unsupported_mechanisms_together() {
    let mut f = spp3_files(4);
    let mut v = sidecar_value(4);
    if let Value::Dict(d) = &mut v {
        *d.get_mut("EnableDisplacementControl").unwrap() = Value::Bool(true);
        *d.get_mut("EnableCPMSControl").unwrap() = Value::Bool(true);
        *d.get_mut("EnableCPMSClosedLoopControl").unwrap() = Value::Bool(true);
    }
    f.insert(format!("{AID}/DSP/Strips/{}", sidecar_name()), aurora_speaker_tuning::plist::binary::write(&v));
    let t = load(&f, "m-spp3-multi");
    let r = mechanisms::report(&t).unwrap();
    assert_eq!(r.unit, UnitKind::Spp3);
    assert_eq!(
        r.mechanisms,
        vec![
            "EnableDisplacementControl".to_owned(),
            "EnableCPMSControl".to_owned(),
            "EnableCPMSClosedLoopControl".to_owned(),
        ]
    );
    let mut diags = Diagnostics::default();
    mechanisms::emit_diagnostics(&t, &mut diags);
    assert_eq!(diags.items.len(), 3);

    // Negative control: a representable SPP3 tuning reports zero mechanisms.
    let clean = load(&spp3_files(4), "m-spp3-clean");
    assert!(mechanisms::unsupported(&clean).unwrap().is_empty());
}

#[test]
fn atsp_reports_bypass_and_clean_tuning_is_empty() {
    let make = |bypass: f32, name: &str| {
        let mut params: Vec<(u32, f32)> = vec![(0, bypass), (40, 1.0)];
        for s in 0..3u32 {
            let b = 1 + 13 * s;
            let mask = if s == 0 { 15.0 } else { 0.0 };
            let vals = [11.89, 8.5, 35.0, 2.0, 45.0, 70.0, 40.0, 125.0, 700.0, 18000.0, 9.0, 1.0, mask];
            for (k, v) in vals.iter().enumerate() {
                params.push((b + k as u32, *v));
            }
        }
        let mut f = spp3_files(4);
        f.insert(format!("{AID}/DSP/Graphs/builtin_speaker_out.dspg"), graph_text("atsp").into_bytes());
        let st = ParamState { sections: vec![ParamSection { scope: 0, element: 0, params }] };
        f.insert(format!("{AID}/DSP/Strips/builtin_speaker_out_general.austrip"), strip_with_state("atsp", &st));
        load(&f, name)
    };
    assert!(mechanisms::unsupported(&make(0.0, "m-atsp-clean")).unwrap().is_empty());
    assert_eq!(mechanisms::unsupported(&make(1.0, "m-atsp-bypass")).unwrap(), vec!["atsp bypass (parameter 0)"]);
}

#[test]
fn cli_mechanisms_and_compile_refusal_report_all_missing_mechanisms() {
    let mut f = spp3_files(4);
    let mut v = sidecar_value(4);
    if let Value::Dict(d) = &mut v {
        *d.get_mut("EnableDisplacementControl").unwrap() = Value::Bool(true);
        *d.get_mut("EnableCPMSControl").unwrap() = Value::Bool(true);
        *d.get_mut("EnableCPMSClosedLoopControl").unwrap() = Value::Bool(true);
    }
    f.insert(format!("{AID}/DSP/Strips/{}", sidecar_name()), aurora_speaker_tuning::plist::binary::write(&v));
    let dir = scratch("m-cli-spp3");
    write_dir(&dir, &f, &manifest_json(&f, "25G83"));

    let bin = env!("CARGO_BIN_EXE_aurora-speaker-tuning");
    let out = std::process::Command::new(bin).args(["mechanisms", "--json"]).arg(&dir).output().unwrap();
    assert_eq!(out.status.code(), Some(1), "stderr={}", String::from_utf8_lossy(&out.stderr));
    let parsed: serde_json::Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(
        parsed["mechanisms"],
        serde_json::json!(["EnableDisplacementControl", "EnableCPMSControl", "EnableCPMSClosedLoopControl"])
    );

    let blob_out = dir.join("out.bin");
    let comp = std::process::Command::new(bin)
        .args(["compile", "--board", "j413", "--unit-id", &test_unit()])
        .arg(&dir)
        .arg("-o")
        .arg(&blob_out)
        .output()
        .unwrap();
    assert_eq!(comp.status.code(), Some(1));
    assert!(!blob_out.exists());
    let stderr = String::from_utf8_lossy(&comp.stderr);
    for want in ["EnableDisplacementControl", "EnableCPMSControl", "EnableCPMSClosedLoopControl"] {
        assert!(stderr.contains(want), "compile stderr missing {want}: {stderr}");
    }

    // Negative control: clean bundle exits 0 with empty mechanism list.
    let clean_dir = scratch("m-cli-clean");
    let clean_files = spp3_files(4);
    write_dir(&clean_dir, &clean_files, &manifest_json(&clean_files, "25G83"));
    let ok = std::process::Command::new(bin).args(["mechanisms", "--json"]).arg(&clean_dir).output().unwrap();
    assert_eq!(ok.status.code(), Some(0), "stderr={}", String::from_utf8_lossy(&ok.stderr));
    let clean_json: serde_json::Value = serde_json::from_slice(&ok.stdout).unwrap();
    assert_eq!(clean_json["mechanisms"], serde_json::json!([]));
}

#[test]
fn cli_lsm2_mitigation_disabled_reports_mechanism_and_refuses_compile() {
    let files = lsm2_files(|m| {
        m.insert(id::controller(id::C_ENABLE_MITIGATION), 0.0);
    });
    let dir = scratch("m-cli-lsm2-no-mitigation");
    write_dir(&dir, &files, &manifest_json(&files, "25G83"));

    let bin = env!("CARGO_BIN_EXE_aurora-speaker-tuning");
    let out = std::process::Command::new(bin).args(["mechanisms", "--json"]).arg(&dir).output().unwrap();
    assert_eq!(out.status.code(), Some(1), "stderr={}", String::from_utf8_lossy(&out.stderr));
    let parsed: serde_json::Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(parsed["mechanisms"], serde_json::json!(["mitigation disabled"]));

    let blob_out = dir.join("out.bin");
    let comp = std::process::Command::new(bin)
        .args(["compile", "--board", "j413", "--unit-id", &test_unit()])
        .arg(&dir)
        .arg("-o")
        .arg(&blob_out)
        .output()
        .unwrap();
    assert_eq!(comp.status.code(), Some(1));
    assert!(!blob_out.exists());
    let stderr = String::from_utf8_lossy(&comp.stderr);
    assert!(stderr.contains("mitigation disabled"), "compile stderr missing mitigation disabled: {stderr}");

    // Also report missing thermal axes when both power and temperature control are off.
    let no_thermal = load(
        &lsm2_files(|m| {
            m.insert(id::controller(id::C_CONTROL_POWER), 0.0);
            m.insert(id::controller(id::C_CONTROL_TEMPERATURE), 0.0);
        }),
        "m-lsm2-no-thermal",
    );
    assert_eq!(mechanisms::unsupported(&no_thermal).unwrap(), vec!["no thermal axis enabled"]);

    // Report a channel's selected thermal bank being disabled (matching compile_lsm2).
    let disabled_thermal = load(
        &lsm2_files(|m| {
            m.insert(id::thermal(0, id::T_ENABLE), 0.0);
        }),
        "m-lsm2-thermal-type-off",
    );
    assert_eq!(mechanisms::unsupported(&disabled_thermal).unwrap(), vec!["thermal bank 0 disabled"]);
}

#[test]
fn cli_lsm2_out_of_range_bank_keeps_independent_refusals() {
    let files = lsm2_files(|m| {
        m.insert(id::controller(id::C_USE_FAST_PEAK), 1.0);
        m.insert(id::CH_TUNING, 3.0);
        m.remove(&id::channel(0, id::CH_POWER_AMP_MODEL));
        // The other channels still use bank 0.
        m.insert(id::thermal(0, id::T_ENABLE), 0.0);
    });
    let dir = scratch("m-cli-lsm2-bank");
    write_dir(&dir, &files, &manifest_json(&files, "25G83"));
    let bin = env!("CARGO_BIN_EXE_aurora-speaker-tuning");
    let out = std::process::Command::new(bin).args(["mechanisms", "--json"]).arg(&dir).output().unwrap();
    assert_eq!(out.status.code(), Some(1));
    let parsed: serde_json::Value = serde_json::from_slice(&out.stdout).unwrap();
    let expected = [
        "UseFastPeakSampleControl",
        "Ch0Tuning selects bank 3 instead of 0",
        "channel 0 lacks saved PowerAmpModel",
        "thermal bank 0 disabled",
    ];
    assert_eq!(parsed["mechanisms"], serde_json::json!(expected));

    let blob = dir.join("out.bin");
    let comp = std::process::Command::new(bin)
        .args(["compile", "--board", "j413", "--unit-id", &test_unit()])
        .arg(&dir)
        .arg("-o")
        .arg(&blob)
        .output()
        .unwrap();
    assert_eq!(comp.status.code(), Some(1));
    assert!(!blob.exists());
    let stderr = String::from_utf8_lossy(&comp.stderr);
    for want in expected {
        assert!(stderr.contains(want), "missing {want}: {stderr}");
    }
}

#[test]
fn cli_lsm2_malformed_selector_returns_json_diagnostics() {
    let files = lsm2_files(|m| {
        m.insert(id::CH_TUNING, 0.5);
    });
    let dir = scratch("m-cli-lsm2-selector");
    write_dir(&dir, &files, &manifest_json(&files, "25G83"));
    let out = std::process::Command::new(env!("CARGO_BIN_EXE_aurora-speaker-tuning"))
        .args(["mechanisms", "--json"])
        .arg(&dir)
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(1));
    let parsed: serde_json::Value = serde_json::from_slice(&out.stdout).unwrap();
    assert!(parsed["items"].as_array().unwrap().iter().any(|d| {
        d["code"] == "mechanisms" && d["message"].as_str().unwrap().contains("ChTuning 0.5 is not a selector")
    }));
}

#[test]
fn lsm2_guarded_reports_non_passive_admittance_lr2() {
    let companion = aurora_speaker_tuning::lsid::Companion {
        box_name: "lsid".to_owned(),
        state: ParamState { sections: vec![ParamSection { scope: 0, element: 0, params: Vec::new() }] },
        preset: None,
        topology: None,
        source_port: "in".to_owned(),
        source_lanes: vec![0, 1, 2, 3],
        delay_frames: vec![0, 0, 0, 0],
        adaptation_enabled: false,
    };
    let make = |r2: f32, name: &str| {
        let files = lsm2_files(|m| {
            for base_id in sgv2_core::lsm2::companion::base_ids() {
                m.entry(base_id).or_insert(0.0);
            }
            m.insert(id::model(id::MANAGER_ADMITTANCE, 0, id::M_ENABLE_LR2), 1.0);
            m.insert(id::model(id::MANAGER_ADMITTANCE, 0, id::M_USE_GENERIC_LR2), 0.0);
            m.insert(id::model(id::MANAGER_ADMITTANCE, 0, id::M_LR2_R2), r2);
            m.insert(id::model(id::MANAGER_ADMITTANCE, 0, id::M_LR2_LE), 1e-4);
            m.insert(id::model(id::MANAGER_ADMITTANCE, 0, id::M_LR2_L2), 1e-4);
        });
        let mut t = load(&files, name);
        t.lsid = Some(companion.clone());
        t
    };

    let neg = make(-1.0, "m-lsm2-lr2-neg");
    assert_eq!(mechanisms::unsupported(&neg).unwrap(), vec!["bank 0 non-passive admittance LR2 inductance"]);

    // Negative control: passive non-negative LR2 under guarded static release is bounded, not refused.
    let passive = make(1.0, "m-lsm2-lr2-passive");
    assert!(mechanisms::unsupported(&passive).unwrap().is_empty());

    // Thermal and model checks follow ChTuning rather than ChSpeakerType.
    let files_bank = lsm2_files(|m| {
        for base_id in sgv2_core::lsm2::companion::base_ids() {
            m.entry(base_id).or_insert(0.0);
        }
        m.insert(id::CH_TUNING + 2, 2.0);
        m.insert(id::CH_SPEAKER_TYPE + 2, 1.0);
        m.insert(id::thermal(2, id::T_ENABLE), 0.0);
        m.insert(id::model(id::MANAGER_DISPLACEMENT, 2, id::M_ENABLE_RES2), 1.0);
    });
    let mut t_bank = load(&files_bank, "m-lsm2-bank-vs-type");
    t_bank.lsid = Some(companion.clone());
    let rep = mechanisms::unsupported(&t_bank).unwrap();
    assert!(rep.contains(&"thermal bank 2 disabled".to_owned()), "{rep:?}");
    assert!(rep.contains(&"bank 2 displacement resonator 2".to_owned()), "{rep:?}");
    assert!(!rep.iter().any(|s| s.contains("bank 1")), "{rep:?}");

    let files = lsm2_files(|m| {
        for base_id in sgv2_core::lsm2::companion::base_ids() {
            m.entry(base_id).or_insert(0.0);
        }
        m.insert(id::CH_TUNING, 3.0);
    });
    let mut invalid = load(&files, "m-lsm2-guarded-bank");
    invalid.lsid = Some(companion);
    assert_eq!(mechanisms::unsupported(&invalid).unwrap(), vec!["Ch0Tuning selects bank 3 (max 2)"]);
}

#[test]
fn atsp_reports_unsupported_sample_rate() {
    let mut params: Vec<(u32, f32)> = vec![(0, 0.0), (40, 1.0)];
    for s in 0..3u32 {
        let b = 1 + 13 * s;
        let mask = if s == 0 { 15.0 } else { 0.0 };
        let vals = [11.89, 8.5, 35.0, 2.0, 45.0, 70.0, 40.0, 125.0, 700.0, 18000.0, 9.0, 1.0, mask];
        for (k, v) in vals.iter().enumerate() {
            params.push((b + k as u32, *v));
        }
    }
    let mut f = spp3_files(4);
    f.insert(format!("{AID}/DSP/Graphs/builtin_speaker_out.dspg"), graph_text("atsp").into_bytes());
    let st = ParamState { sections: vec![ParamSection { scope: 0, element: 0, params }] };
    f.insert(format!("{AID}/DSP/Strips/builtin_speaker_out_general.austrip"), strip_with_state("atsp", &st));
    let mut t = load(&f, "m-atsp-rate");
    t.selection.sample_rate = Some(768_000);
    assert_eq!(mechanisms::unsupported(&t).unwrap(), vec!["atsp sample rate 768000 Hz exceeds 384000 Hz"]);
    t.selection.sample_rate = Some(384_000);
    assert!(mechanisms::unsupported(&t).unwrap().is_empty());
}
