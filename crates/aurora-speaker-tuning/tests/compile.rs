// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! The blob compiler, on synthetic bundles: every payload field traced to
//! its tuning source, decoded back with the engine's own decoder.

mod common;

use aurora_speaker_tuning::aupreset::{ParamSection, ParamState};
use aurora_speaker_tuning::bundle::Bundle;
use aurora_speaker_tuning::compile::{self as comp, lsm2_ids as id, Provenance};
use aurora_speaker_tuning::fourcc::FourCc;
use aurora_speaker_tuning::machine::Machine;
use aurora_speaker_tuning::plist::Value;
use aurora_speaker_tuning::spts::{self, SizeForm};
use aurora_speaker_tuning::tuning::{Options, Tuning, UnitKind};
use aurora_speaker_tuning::Diagnostics;
use common::*;
use std::collections::BTreeMap;

/// The synthetic bundles have four channels: a four-amp board, the unit
/// they were collected on.
fn j413() -> Machine {
    Machine::with_unit("j413", &test_unit()).unwrap()
}

fn compile(t: &Tuning, d: &mut Diagnostics) -> aurora_speaker_tuning::Result<comp::Compiled> {
    comp::compile(t, &j413(), d)
}

fn tuning(files: &BTreeMap<String, Vec<u8>>, name: &str) -> Tuning {
    tuning_allowing(files, name, &[])
}

fn tuning_allowing(files: &BTreeMap<String, Vec<u8>>, name: &str, _expected: &[&str]) -> Tuning {
    let dir = scratch(name);
    write_dir(&dir, files, &manifest_json(files, "25G83"));
    let b = Bundle::open(&dir).unwrap();
    let mut d = Diagnostics::default();
    let t = Tuning::load(&b, &Options::default(), &mut d).unwrap();
    assert!(!d.has_errors(), "{:?}", d.items);
    t
}

/// Loads a bundle that may carry errors (the compiler must refuse it).
fn tuning_any(files: &BTreeMap<String, Vec<u8>>, name: &str) -> Tuning {
    let dir = scratch(name);
    write_dir(&dir, files, &manifest_json(files, "25G83"));
    let b = Bundle::open(&dir).unwrap();
    Tuning::load(&b, &Options::default(), &mut Diagnostics::default()).unwrap()
}

fn sidecar_name() -> String {
    format!("{}-aufx-spp3-appl.plist", AID.to_lowercase())
}

fn propstrip_path() -> String {
    format!("{AID}/DSP/Strips/builtin_speaker_out_general.propstrip")
}

#[test]
fn compiler_refuses_rates_the_plugin_cannot_use() {
    let mut t = tuning(&spp3_files(4), "c-rates");
    // Proved speaker rates compile cleanly.
    for rate in [44_100, 48_000, 88_200, 96_000] {
        t.selection.sample_rate = Some(rate);
        t.selection.substitutions.insert("fs".into(), rate.to_string());
        let c = compile(&t, &mut Diagnostics::default()).unwrap_or_else(|e| panic!("rejected {rate} Hz: {e}"));
        assert_eq!(c.sample_rate, rate as u32);
    }
    // Unproved rates remain refused fail-closed.
    for rate in [0, 32_000, 176_400, 192_000] {
        t.selection.sample_rate = Some(rate);
        t.selection.substitutions.insert("fs".into(), rate.to_string());
        let Err(err) = compile(&t, &mut Diagnostics::default()) else { panic!("accepted {rate} Hz") };
        assert!(err.to_string().contains("sample rate"), "{rate}: {err}");
    }
}

#[test]
fn one_rate_is_enough_but_neither_can_hide_a_bad_one() {
    let mut t = tuning(&spp3_files(4), "c-rate-sources");
    let expected = compile(&t, &mut Diagnostics::default()).unwrap().blob;
    t.selection.sample_rate = None;
    assert_eq!(compile(&t, &mut Diagnostics::default()).unwrap().blob, expected);
    t.selection.substitutions.remove("fs");
    assert!(compile(&t, &mut Diagnostics::default()).is_err());
    t.selection.sample_rate = Some(48_000);
    assert_eq!(compile(&t, &mut Diagnostics::default()).unwrap().blob, expected);
    for (db, fs) in [(-1, "48000"), (i128::MAX, "48000"), (48_000, "48000.5"), (48_000, "44100"), (48_000, "")] {
        t.selection.sample_rate = Some(db);
        t.selection.substitutions.insert("fs".into(), fs.into());
        let Err(err) = compile(&t, &mut Diagnostics::default()) else { panic!("accepted {db}/{fs}") };
        assert!(err.to_string().contains("sample rate"), "{db}/{fs}: {err}");
    }
}

#[test]
fn spp3_fields_come_from_the_sidecar_and_state() {
    let t = tuning(&spp3_files(4), "c-spp3");
    let mut d = Diagnostics::default();
    let c = compile(&t, &mut d).unwrap();
    assert!(!d.has_errors(), "{:?}", d.items);
    assert_eq!((c.unit, c.channels, c.sense_channels, c.sample_rate), (UnitKind::Spp3, 4, 8, 48000));
    // The header names the board and the machine's operating point.
    let (h, _) = sgv2_core::blob::Header::parse(&c.blob).unwrap();
    assert_eq!((h.machine(), h.full_scale_mv), (Some("j413"), 11890));
    assert_eq!((c.board.as_str(), c.full_scale_mv), ("j413", 11890));
    let p = sgv2_core::spp3::Params::from_blob(&c.blob).unwrap();
    assert_eq!(p.block_frames, 256);
    assert_eq!(p.thermal_ambient_temp, 41.0);
    assert_eq!(p.thermal_gain_attack_time_s, 3.5);
    assert_eq!(p.thermal_lookahead_delay_ms, 1.5);
    assert_eq!(p.thermal_protection_enabled, 1);
    // The fixture strip sets 64007 = 2: the cold start.
    assert_eq!(p.thermal_state_override, 2);
    for (ch, x) in p.ch[..4].iter().enumerate() {
        assert_eq!(x.source, ch as u32);
        assert_eq!(x.group, (ch / 2) as u32);
        assert_eq!((x.sense_i, x.sense_v), (2 * ch as u32 + 1, 2 * ch as u32));
        assert_eq!((x.t_sett_vc, x.t_sett_mg, x.tau_tvc, x.tau_tmg), (17.0, 19.0, 2.5, 90.0));
        assert_eq!((x.reb_ref, x.rshunt, x.ag), (3.3, 0.05, 11.89));
        assert_eq!((x.temperature_limit, x.hard_temp_limit_headroom), (121.0, 7.0));
        assert_eq!((x.imon_scale, x.vmon_scale), (2.0, 10.0));
        assert_eq!(x.cl_thermal_feedback_enabled, 1);

        // Record ch carries raw R 3000+ch (x0.001 ohm) and raw T 3100 (x0.01 C).
        assert_eq!(x.cal_present, 1);
        assert_eq!((x.cal_r, x.cal_t), ((3000 + ch) as f32 * 0.001, 3100.0 * 0.01));
        assert_eq!((x.temp_sense_window_time_s, x.tlim_adj_cap, x.a_t_20c), (0.2, 40.0, 0.0039));
    }
}

#[test]
fn spp3_calibration_needs_a_valid_record_per_channel() {
    // A bad checksum: every channel open loop.
    let mut f = spp3_files(4);
    let spts = f.get_mut("speaker-thiele-small.bin").unwrap();
    let n = spts.len();
    spts[n - 1] ^= 1;
    let t = tuning_allowing(&f, "c-cal-bad", &["spts-checksum"]);
    let p = sgv2_core::spp3::Params::from_blob(&compile(&t, &mut Diagnostics::default()).unwrap().blob).unwrap();
    assert!(p.ch[..4].iter().all(|c| c.cal_present == 0));
    // Records bind by position, so a valid file with fewer (or more) records
    // than channels is refused: there is no way to tell which is whose.
    for k in [1usize, 3, 5] {
        let mut f = spp3_files(4);
        let recs: Vec<_> = (0..k).map(|i| (fcc(&format!("spA{i}")), 3500, 3000)).collect();
        f.insert("speaker-thiele-small.bin".into(), spts::encode(&recs, 0));
        let t = tuning_allowing(&f, &format!("c-cal-count-{k}"), &["spts-count"]);
        assert!(compile(&t, &mut Diagnostics::default()).is_err(), "{k} records");
    }
}

#[test]
fn spp3_start_state_follows_64007_per_aid() {
    // The raw 64007 value reaches the engine; unset (AID8/9/14/15) is 0 and
    // is never synthesised as 2.  The engine computes the hot fallback.
    for (state, want) in [(Some(2), 2u32), (None, 0), (Some(0), 0), (Some(1), 1), (Some(7), 7)] {
        let mut f = spp3_files(4);
        f.insert(propstrip_path(), propstrip_with(&sidecar_name(), state));
        let t = tuning(&f, &format!("c-start-{state:?}"));
        let c = compile(&t, &mut Diagnostics::default()).unwrap();
        let p = sgv2_core::spp3::Params::from_blob(&c.blob).unwrap();
        assert_eq!(p.thermal_state_override, want, "{state:?}");
    }
}

fn fcc(s: &str) -> FourCc {
    FourCc::from_str_exact(s).unwrap()
}

/// Compiles `spp3_files(4)` with `recs` as the record file in `form`.
fn compile_records(form: SizeForm, recs: &[(FourCc, u16, u16)], name: &str) -> sgv2_core::spp3::Params {
    let mut f = spp3_files(4);
    f.insert("speaker-thiele-small.bin".into(), spts::encode_as(form, recs));
    let t = tuning(&f, name);
    sgv2_core::spp3::Params::from_blob(&compile(&t, &mut Diagnostics::default()).unwrap().blob).unwrap()
}

#[test]
fn spp3_records_bind_by_position_not_by_id() {
    // Shaped like the M2: four records spA0 spA1 spA4 spA5 in the
    // total-length header.  All four channels take their record in stored
    // order; nothing is left for absent spA2/spA3.
    let raw = |i: usize| (3000 + 100 * i as u16, 3000 + i as u16);
    let sparse: Vec<_> =
        ["spA0", "spA1", "spA4", "spA5"].iter().enumerate().map(|(i, s)| (fcc(s), raw(i).0, raw(i).1)).collect();
    let p = compile_records(SizeForm::TotalLength, &sparse, "c-pos-sparse");
    for (c, x) in p.ch[..4].iter().enumerate() {
        assert_eq!(x.cal_present, 1, "channel {c}");
        assert_eq!((x.cal_r, x.cal_t), (f32::from(raw(c).0) * 0.001, f32::from(raw(c).1) * 0.01), "channel {c}");
        // The sense pair follows the channel, never the record's ID.
        assert_eq!((x.sense_i, x.sense_v), (2 * c as u32 + 1, 2 * c as u32), "channel {c}");
    }
    // The stride header with the same records binds the same.
    assert_eq!(compile_records(SizeForm::RecordStride, &sparse, "c-pos-stride").ch, p.ch);
    // Reversed IDs with the same values: the same binding (no sort by ID).
    let mut rev = sparse.clone();
    let ids: Vec<FourCc> = rev.iter().rev().map(|r| r.0).collect();
    for (r, id) in rev.iter_mut().zip(ids) {
        r.0 = id;
    }
    assert_eq!(compile_records(SizeForm::TotalLength, &rev, "c-pos-rev").ch, p.ch);
    // IDs outside spA0..spA3, or not spA at all: still positional.
    let odd: Vec<_> = sparse.iter().enumerate().map(|(i, r)| (FourCc(0x1000 + i as u32), r.1, r.2)).collect();
    assert_eq!(compile_records(SizeForm::RecordStride, &odd, "c-pos-odd").ch, p.ch);
}

#[test]
fn spp3_telemetry_order_is_refused() {
    // 64005 orders the telemetry streams; its encoding is not specified, so
    // any strip that sets it is refused, never applied to calibration.
    for (name, key, v) in [
        ("spa", "Array", Value::Array(["spA3", "spA2", "spA1", "spA0"].iter().map(|x| s(x)).collect())),
        ("spvi", "Array", Value::Array(["spV0", "spI0", "spV1", "spI1"].iter().map(|x| s(x)).collect())),
        ("scalar", "UInt32", i(3)),
    ] {
        let mut f = spp3_files(4);
        f.insert(
            propstrip_path(),
            propstrip_extra(&sidecar_name(), Some(2), vec![dict(vec![("Number", i(64005)), (key, v)])]),
        );
        let t = tuning(&f, &format!("c-order-{name}"));
        assert!(compile(&t, &mut Diagnostics::default()).is_err(), "{name}");
    }
}

#[test]
fn compile_refuses_what_the_engine_must_not_run() {
    // A channel-count mismatch (SPEC-SPP3: a hard 20 dB fail-safe) loads
    // with an error finding; the library refuses to compile it.
    let mut f = spp3_files(4);
    f.insert(
        format!("{AID}/DSP/Strips/{}", sidecar_name()),
        aurora_speaker_tuning::plist::binary::write(&sidecar_value(2)),
    );
    let t = tuning_any(&f, "c-refuse-count");
    assert!(!t.refusals.is_empty());
    let e = compile(&t, &mut Diagnostics::default()).unwrap_err().to_string();
    assert!(e.contains("must not run"), "{e}");
    // A bypassed protection unit.
    let mut t = tuning(&spp3_files(4), "c-refuse-bypass");
    t.refusals.push(aurora_speaker_tuning::Diagnostic {
        severity: aurora_speaker_tuning::Severity::Error,
        code: "protection-bypassed",
        context: "strip".into(),
        message: "the strip bypasses Prot".into(),
    });
    assert!(compile(&t, &mut Diagnostics::default()).is_err());
    // An unverified bundle, unless development is asked for.
    let mut t = tuning(&spp3_files(4), "c-refuse-unverified");
    t.verified = false;
    assert!(compile(&t, &mut Diagnostics::default()).is_err());
    assert!(comp::compile_with(&t, &j413(), Provenance::AllowUnverified, &mut Diagnostics::default()).is_ok());
}

#[test]
fn compile_binds_to_the_machine() {
    let t = tuning(&spp3_files(4), "c-machine");
    // No table of boards: any board that fits the header compiles, and the
    // header names it (the amp count is the running Mac's to check).
    for b in ["t4", "t999x"] {
        let c = comp::compile(&t, &Machine::new(b).unwrap(), &mut Diagnostics::default()).unwrap();
        assert_eq!(c.board, b);
        assert_eq!(sgv2_core::blob::Header::parse(&c.blob).unwrap().0.machine(), Some(b));
    }
    // The board is all that differs.
    let a = comp::compile(&t, &Machine::new("t4").unwrap(), &mut Diagnostics::default()).unwrap();
    let b = comp::compile(&t, &Machine::new("t999x").unwrap(), &mut Diagnostics::default()).unwrap();
    assert_eq!(a.blob.len(), b.blob.len());
    assert!(a.blob[sgv2_core::blob::HEADER_LEN..] == b.blob[sgv2_core::blob::HEADER_LEN..]);
    assert!(Machine::new("t4-too-long-board").is_err());
    // A known acoustic-id must match the bundle's.
    let mut m = j413();
    m.acoustic_id = Some(ACOUSTIC_ID + 1);
    assert!(comp::compile(&t, &m, &mut Diagnostics::default()).is_err());
    m.acoustic_id = Some(ACOUSTIC_ID);
    assert!(comp::compile(&t, &m, &mut Diagnostics::default()).is_ok());
}

/// A synthetic lsm2 saved state: one active type-A model, two channels.
fn lsm2_state(tweak: impl Fn(&mut BTreeMap<u32, f32>)) -> ParamState {
    let mut m: BTreeMap<u32, f32> = BTreeMap::new();
    lsm2_model(&mut m);
    tweak(&mut m);
    ParamState { sections: vec![ParamSection { scope: 0, element: 0, params: m.into_iter().collect() }] }
}

fn lsm2_files(tweak: impl Fn(&mut BTreeMap<u32, f32>)) -> BTreeMap<String, Vec<u8>> {
    let mut f = spp3_files(4);
    f.insert(format!("{AID}/DSP/Graphs/builtin_speaker_out.dspg"), graph_text("lsm2").into_bytes());
    f.insert(
        format!("{AID}/DSP/Strips/builtin_speaker_out_general.austrip"),
        strip_with_state("lsm2", &lsm2_state(tweak)),
    );
    f
}

#[test]
fn lsm2_fields_follow_the_id_rule() {
    let t = tuning(&lsm2_files(|_| {}), "c-lsm2");
    let c = compile(&t, &mut Diagnostics::default()).unwrap();
    // The operating point is the tuning's VoltsFullScale (peak).
    assert_eq!(c.full_scale_mv, 11890);
    let p = sgv2_core::lsm2::Params::from_blob(&c.blob).unwrap();
    assert_eq!((p.channels, p.sample_rate, p.model_only), (4, 48000, 1));
    assert_eq!((p.attack_time_ms, p.fast_release_time_ms, p.slow_release_time_ms), (4.0, 150.0, 15000.0));
    // SPEC-LSM2 AID44 values: 2 x 160 + 32 = 352 frames.
    assert_eq!((p.filterbank_latency_ms, p.speaker_response_lookahead_ms), (10.0 / 3.0, 2.0 / 3.0));
    assert_eq!(p.latency_frames(), 352);
    assert_eq!(p.power_hard_limit_w, [50.0, 8.0, 3.0, 2.0]);
    assert_eq!((p.low_rail_idle_power_w, p.low_rail_power_ratio, p.other_power_features), (0.02, 1.2, 0));
    let x = &p.ch[1];
    assert_eq!((x.source, x.volts_full_scale, x.parasitic_resistance), (1, 11.89, 0.2));
    // Admittance is manager 1, displacement manager 2 (distinct synthetic Rdc/Kms).
    assert_eq!((x.rdc, x.kms, x.disp_kms), (6.0, 1510.0, 1520.0));
    assert!((x.mms_kg - 0.0003).abs() < 1e-9);
    assert_eq!((x.rth_vc, x.tau_mag, x.ambient), (30.0, 80.0, 45.0));
    assert_eq!((x.temperature_soft_limit, x.temperature_hard_limit, x.temperature_headroom), (115.0, 130.0, 4.0));
    // velocity manager (3) and the masking/filterbank fields
    assert_eq!((x.vel_rdc, x.vel_kms, x.disp_rdc), (8.0, 1530.0, 7.0));
    assert_eq!((x.velocity_limit, x.mask_band_hz), ([0.5, 0.6, 0.9], [8000.0, 12000.0]));
    assert!((x.mask_attack_fast_s - 0.005).abs() < 1e-9);
    assert_eq!(x.band_center_hz, [60.0, 300.0, 650.0, 1600.0, 5000.0]);
    assert!((x.pilot_reserve - 0.01).abs() < 1e-7);
    // no property 6632 in the synthetic bundle: no masking path
    assert_eq!(x.pressure_taps, 0);
}

#[test]
fn lsm2_masker_lattice_comes_from_the_bundle() {
    // Provisioned: the validated table reaches the engine unchanged.
    let ends = synthetic_lattice_ends();
    let mut files = lsm2_files(|_| {});
    files.insert(LATTICE.into(), lattice_bytes(&ends));
    let t = tuning(&files, "c-lsm2-lattice");
    let c = compile(&t, &mut Diagnostics::default()).unwrap();
    let p = sgv2_core::lsm2::Params::from_blob(&c.blob).unwrap();
    assert_eq!(p.mask_lattice_len, 100);
    assert_eq!(p.mask_lattice.iter().map(|&v| v as u64).collect::<Vec<_>>(), ends);
    // Absent (a bundle collected before the installer read it): no
    // lattice, so no masking credit, and the load warned.
    let dir = scratch("c-lsm2-no-lattice");
    let files = lsm2_files(|_| {});
    write_dir(&dir, &files, &manifest_json(&files, "25G83"));
    let mut d = Diagnostics::default();
    let t = Tuning::load(&Bundle::open(&dir).unwrap(), &Options::default(), &mut d).unwrap();
    assert!(d.items.iter().any(|x| x.code == "mask-lattice-absent"));
    let c = compile(&t, &mut Diagnostics::default()).unwrap();
    let p = sgv2_core::lsm2::Params::from_blob(&c.blob).unwrap();
    assert_eq!((p.mask_lattice_len, p.mask_lattice), (0, [0; 100]));
    // A listed table that fails the rule is refused before any blob.
    let mut bad = ends.clone();
    bad[99] = 320;
    let mut files = lsm2_files(|_| {});
    files.insert(LATTICE.into(), lattice_bytes(&bad));
    let t = tuning_any(&files, "c-lsm2-bad-lattice");
    assert!(compile(&t, &mut Diagnostics::default()).is_err());
}

#[test]
fn buzzkill_matrix_comes_from_the_bundle() {
    // Provisioned: the validated matrix reaches the tuning unchanged.
    let m = synthetic_buzzkill();
    let mut files = lsm2_files(|_| {});
    files.insert(BUZZKILL.into(), buzzkill_bytes(&m));
    let t = tuning(&files, "c-buzzkill");
    assert_eq!(t.buzzkill, Some(m));
    // Absent: none, and no error (only a Buzz box would need it).
    let t = tuning(&lsm2_files(|_| {}), "c-no-buzzkill");
    assert_eq!(t.buzzkill, None);
    // A listed matrix that fails the structural rule is an error.
    let mut bad = m;
    bad[1][0] = 0.5;
    let mut files = lsm2_files(|_| {});
    files.insert(BUZZKILL.into(), buzzkill_bytes(&bad));
    let dir = scratch("c-bad-buzzkill");
    write_dir(&dir, &files, &manifest_json(&files, "25G83"));
    let mut d = Diagnostics::default();
    let t = Tuning::load(&Bundle::open(&dir).unwrap(), &Options::default(), &mut d).unwrap();
    assert!(d.items.iter().any(|x| x.code == "buzzkill-matrix-invalid"));
    assert_eq!(t.buzzkill, None);
}

#[test]
fn lsm2_channels_keep_their_own_full_scale_within_one_operating_point() {
    // As on the J700 (7.30/7.33 V, 0.036 dB): the header takes channel 0's,
    // the payload keeps each channel's own.
    let t = tuning(
        &lsm2_files(|m| {
            m.insert(id::channel(1, id::CH_VOLTS_FS), 11.89 * 7.33 / 7.30);
        }),
        "c-lsm2-vfs-close",
    );
    let c = compile(&t, &mut Diagnostics::default()).unwrap();
    assert_eq!(c.full_scale_mv, 11890);
    let p = sgv2_core::lsm2::Params::from_blob(&c.blob).unwrap();
    assert!((p.ch[1].volts_full_scale - 11.89 * 7.33 / 7.30).abs() < 1e-5);
    // Past the supervisor's 0.25 dB: refused.
    let t = tuning(
        &lsm2_files(|m| {
            m.insert(id::channel(3, id::CH_VOLTS_FS), 11.89 * 1.04);
        }),
        "c-lsm2-vfs-far",
    );
    assert!(compile(&t, &mut Diagnostics::default()).is_err());
}

#[test]
fn spp3_operating_point_is_the_peak_ag() {
    // The operating point is the tuning's own ag; the supervisor checks it
    // against the amps' gain on the running card.
    let mut f = spp3_files(4);
    let mut v = sidecar_value(4);
    if let Value::Dict(d) = &mut v {
        if let Some(Value::Dict(chs)) = d.get_mut("ChannelSpecificParams") {
            for c in 0..4 {
                if let Some(Value::Dict(ch)) = chs.get_mut(&format!("Channel{c}")) {
                    if let Some(Value::Dict(od)) = ch.get_mut("OL_disp") {
                        *od.get_mut("ag").unwrap() = Value::Real(9.5);
                    }
                }
            }
        }
    }
    f.insert(format!("{AID}/DSP/Strips/{}", sidecar_name()), aurora_speaker_tuning::plist::binary::write(&v));
    let t = tuning(&f, "c-spp3-ag");
    let mut d = Diagnostics::default();
    let c = compile(&t, &mut d).unwrap();
    assert_eq!(c.full_scale_mv, 9500);
}

#[test]
fn lsm2_refuses_what_the_payload_cannot_carry() {
    for (name, k, v) in [
        ("res2", id::model(id::MANAGER_ADMITTANCE, 0, id::M_ENABLE_RES2), 1.0),
        ("lr2", id::model(id::MANAGER_DISPLACEMENT, 0, id::M_ENABLE_LR2), 1.0),
        ("fastpeak", id::controller(id::C_USE_FAST_PEAK), 1.0),
        ("tuning", id::CH_TUNING + 1, 1.0),
        ("type", id::CH_SPEAKER_TYPE, 3.0),
        // Channels at different operating points.
        ("vfs", id::channel(2, id::CH_VOLTS_FS), 6.0),
    ] {
        let t = tuning(
            &lsm2_files(|m| {
                m.insert(k, v);
            }),
            &format!("c-lsm2-{name}"),
        );
        assert!(compile(&t, &mut Diagnostics::default()).is_err(), "{name}");
    }
}

/// CompensateResonators: the type's acceleration-manager block that sets
/// UseCompensation gives the channel its resonator compensation, its model
/// resolved against the block's generic flags; a model the single-resonator
/// transfer cannot represent is refused.
#[test]
fn lsm2_carries_the_resonator_compensation() {
    let request = |m: &mut BTreeMap<u32, f32>, on: f32, used: f32, generic: f32| {
        m.insert(id::controller(id::C_COMPENSATE_RESONATORS), on);
        for ty in 0..3 {
            let k = |o| id::model(id::MANAGER_ACCELERATION, ty, o);
            for o in 0..30 {
                m.insert(k(o), 0.0);
            }
            for (o, v) in [
                (id::M_USE_COMPENSATION, used),
                (id::M_USE_GENERIC_RDC, generic),
                (id::M_USE_GENERIC_RES1, generic),
                (id::M_ENABLE_RES1, 1.0),
                (id::M_RDC, 5.0),
                (id::M_BL, 0.9),
                (id::M_MMS_G, 0.3),
                (id::M_RMS, 0.25),
                (id::M_KMS, 1200.0),
                (id::M_DESIRED_RESONATOR_HZ, 250.0),
                (id::M_DESIRED_RESONATOR_Q, 1.0),
                (id::M_MAX_DC_BOOST_DB, 2.0),
                (id::M_MAX_RESONANCE_CUT_DB, 6.0),
            ] {
                m.insert(k(o), v);
            }
        }
    };
    let request_only = [250.0, 1.0, 2.0, 6.0];
    let own = [5.0, 0.9, 0.3e-3, 0.25, 1200.0];
    for (name, on, used, generic) in
        [("own", 1.0, 1.0, 0.0), ("generic", 1.0, 1.0, 1.0), ("unused", 1.0, 0.0, 0.0), ("off", 0.0, 1.0, 0.0)]
    {
        let t = tuning(&lsm2_files(|m| request(m, on, used, generic)), &format!("c-lsm2-comp-{name}"));
        let c = compile(&t, &mut Diagnostics::default()).unwrap_or_else(|e| panic!("{name}: {e}"));
        let p = sgv2_core::lsm2::Params::from_blob(&c.blob).unwrap();
        for ch in &p.ch[..p.channels as usize] {
            let mut want = [0.0f32; 10];
            if on != 0.0 && used != 0.0 {
                want[0] = 1.0;
                want[1..5].copy_from_slice(&request_only);
                want[5..].copy_from_slice(if generic != 0.0 { &ch.family } else { &own });
            }
            assert_eq!(ch.compensation, want, "{name}");
        }
    }
    for (name, o, v) in [
        ("res1", id::M_ENABLE_RES1, 0.0),
        ("res2", id::M_ENABLE_RES2, 1.0),
        ("lr2", id::M_ENABLE_LR2, 1.0),
        ("creep", id::M_CREEP, 1.0),
        ("radiator", id::M_PASSIVE_RADIATOR, 1.0),
    ] {
        let t = tuning(
            &lsm2_files(|m| {
                request(m, 1.0, 1.0, 0.0);
                m.insert(id::model(id::MANAGER_ACCELERATION, 0, o), v);
            }),
            &format!("c-lsm2-comp-refuse-{name}"),
        );
        assert!(compile(&t, &mut Diagnostics::default()).is_err(), "{name}");
    }
}

#[test]
fn atsp_slots_from_the_id_map() {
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
    let t = tuning(&f, "c-atsp");
    let c = compile(&t, &mut Diagnostics::default()).unwrap();
    let p = sgv2_core::atsp::Params::from_blob(&c.blob).unwrap();
    assert_eq!((p.channels, p.block_frames, p.bypass, p.gain_link_all), (4, 256, 0, 1));
    let s = &p.slot[0];
    assert_eq!((s.channel_mask, s.amplifier_sensitivity, s.rdc, s.rth_vc, s.tau_mg), (15, 11.89, 8.5, 35.0, 70.0));
    assert_eq!((s.temperature_limit, s.attack_ms, s.release_ms, s.hard_limit_headroom), (125.0, 700.0, 18000.0, 9.0));
    assert_eq!(p.slot[1].channel_mask, 0);
}

/// atsp parameter 0 bypasses the unit (a bit-exact copy, no protection):
/// refused like spp3's disabled thermal protection.
#[test]
fn a_bypassed_atsp_preset_is_refused() {
    let mut params: Vec<(u32, f32)> = vec![(0, 1.0), (40, 0.0)];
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
    let t = tuning(&f, "c-atsp-bypass");
    let e = compile(&t, &mut Diagnostics::default()).unwrap_err();
    assert!(format!("{e}").contains("bypasses atsp"), "{e}");
}

/// Plan B (2026-11-07): the shipped compile runs the unit pass-through, an
/// identity pre-stage with no crossover declared, for spp3 as for atsp; the
/// tuning's own pre-stage only when asked for (rigs, the full macOS chain).
#[test]
fn the_shipped_prestage_is_pass_through() {
    let t = tuning(&spp3_files(4), "c-prestage-pass-through");
    let mut d = Diagnostics::default();
    let c = compile(&t, &mut d).unwrap();
    let pre = sgv2_core::blob::prestage(&c.blob, c.sample_rate as f64).unwrap();
    assert!(!pre.from_tuning(), "no crossover declared");
    assert_eq!(pre.box_count, 0, "identity: nothing ahead of the unit");
    assert_eq!(pre, sgv2_core::prestage::Params::identity(c.channels as usize));
    assert!(d.items.iter().any(|x| x.code == "prestage-protection-only"), "the compile says so");
    // The same as asking for it, and the unit itself is the same either way
    let explicit = comp::compile_opts(
        &t,
        &j413(),
        Provenance::Verified,
        comp::PreStageMode::Identity,
        &mut Diagnostics::default(),
    )
    .unwrap();
    assert_eq!(c.blob, explicit.blob);
    // The tuning's pre-stage only on request, exactly what derive gives
    let derived = aurora_speaker_tuning::prestage::derive(
        &t,
        c.sample_rate as f64,
        c.channels as usize,
        &mut Diagnostics::default(),
    );
    let tuned =
        comp::compile_opts(&t, &j413(), Provenance::Verified, comp::PreStageMode::Tuning, &mut Diagnostics::default());
    match (derived, tuned) {
        (Ok(want), Ok(got)) => {
            let p = sgv2_core::blob::prestage(&got.blob, got.sample_rate as f64).unwrap();
            assert_eq!(p.from_tuning(), want.from_tuning());
            assert_eq!(p.box_count, want.box_count);
        }
        (Err(_), Err(_)) => {}
        (a, b) => panic!("derive {:?} vs compile {:?}", a.is_ok(), b.is_ok()),
    }
}

/// Capture schema with generated names/values; no live macOS data.
fn fill_field(saved: &ParamState, full: &ParamState, change: impl Fn(&mut serde_json::Value)) -> Vec<u8> {
    let carried: std::collections::BTreeSet<_> = saved.global().unwrap().params.iter().map(|p| p.0).collect();
    let published: Vec<_> = full
        .global()
        .unwrap()
        .params
        .iter()
        .rev()
        .map(|&(id, v)| serde_json::json!({"id": id, "name": format!("generated {id}"), "bits": v.to_bits()}))
        .collect();
    // As the collector does: fill_ids are base IDs only, whatever else the
    // unit publishes.
    let base: std::collections::BTreeSet<_> = sgv2_core::lsm2::companion::base_ids().into_iter().collect();
    let missing: Vec<_> = full
        .global()
        .unwrap()
        .params
        .iter()
        .map(|p| p.0)
        .filter(|id| !carried.contains(id) && base.contains(id))
        .collect();
    let mut value = serde_json::json!({"version": aurora_speaker_tuning::param_fill::VERSION,
        "format": aurora_speaker_tuning::param_fill::FORMAT,
        "aid": AID, "macos_build": "25G83", "unit_id": test_unit(),
        "configuration_sha256": aurora_speaker_tuning::param_fill::configuration_digest(&files_with_state(saved), AID),
        "presets": [{
            "strip": format!("{AID}/DSP/Strips/builtin_speaker_out_general.austrip"),
            "preset_sha256": aurora_speaker_tuning::manifest::sha256_hex(&saved.encode()),
            "unit_version": 17, "component_sha256": "c".repeat(64),
            "published": published, "fill_ids": missing}]});
    change(&mut value);
    serde_json::to_vec(&value).unwrap()
}

fn full_and_short() -> (ParamState, ParamState) {
    let full = lsm2_state(|m| {
        for id in sgv2_core::lsm2::companion::base_ids() {
            m.entry(id).or_insert(0.0);
        }
    });
    assert_eq!(full.global().unwrap().params.len(), 1021);
    let mut short = full.clone();
    // 58 deliberately arbitrary missing IDs: no model's real omit list.
    short.sections[0].params.drain(..58);
    (full, short)
}

fn files_with_state(state: &ParamState) -> BTreeMap<String, Vec<u8>> {
    let mut files = lsm2_files(|_| {});
    files.insert(format!("{AID}/DSP/Strips/builtin_speaker_out_general.austrip"), strip_with_state("lsm2", state));
    files
}

#[test]
fn owner_fill_completes_short_state_without_changing_carried_records() {
    let (full, short) = full_and_short();
    let expected = compile(&tuning(&files_with_state(&full), "fill-full"), &mut Diagnostics::default()).unwrap();
    let mut files = files_with_state(&short);
    files.insert(aurora_speaker_tuning::param_fill::NAME.into(), fill_field(&short, &full, |_| {}));
    let t = tuning(&files, "fill-short");
    assert_eq!(t.protection.state, short, "saved state remains untouched");
    let actual = compile(&t, &mut Diagnostics::default()).unwrap();
    assert_eq!(actual.blob, expected.blob);
    let mut guarded = t.clone();
    guarded.lsid = Some(synthetic_legacy_companion());
    let compiled = compile(&guarded, &mut Diagnostics::default()).unwrap();
    let unit = sgv2_core::lsm2::Unit::from_blob(&compiled.blob).unwrap();
    assert_eq!(unit.companion().unwrap().lsm2_records.len(), 1021);
    // A filled four-lane companion is the static class: released.
    assert_eq!(unit.companion().unwrap().gates, 0);
    assert!(unit.companion().unwrap().is_static());
    assert_eq!(unit.params().ch[0].displacement_limit, 0.0005);
    assert!(!unit.is_failsafe());
    let mut extra_section = t.clone();
    extra_section.protection.state.sections.push(ParamSection { scope: 1, element: 0, params: vec![(0, 1.0)] });
    assert!(compile(&extra_section, &mut Diagnostics::default()).is_err());
    let mut stale = files.clone();
    let propstrip = format!("{AID}/DSP/Strips/builtin_speaker_out_general.propstrip");
    // Preserve a valid plist while changing bytes outside the saved state.
    stale.insert(propstrip, aurora_speaker_tuning::plist::binary::write(&dict(vec![("Boxes", Value::Array(vec![]))])));
    let dir = scratch("fill-stale-configuration");
    write_dir(&dir, &stale, &manifest_json(&stale, "25G83"));
    let bundle = Bundle::open(&dir).unwrap();
    assert!(Tuning::load(&bundle, &Options::default(), &mut Diagnostics::default()).is_err());
    assert!(comp::compile(&t, &Machine::new("j413").unwrap(), &mut Diagnostics::default()).is_err());
    // A full preset may carry private readback for a dry run; its payload
    // remains bit-identical, including saved record order.
    let mut files = files_with_state(&full);
    files.insert(aurora_speaker_tuning::param_fill::NAME.into(), fill_field(&full, &full, |_| {}));
    let actual = compile(&tuning(&files, "fill-full-dry"), &mut Diagnostics::default()).unwrap();
    assert_eq!(actual.blob, expected.blob);
}

#[test]
fn incomplete_extra_mismatched_and_wrongly_bound_fields_refuse_on_load() {
    let (full, short) = full_and_short();
    for case in 0..10 {
        let data = fill_field(&short, &full, |v| match case {
            8 => {
                v["presets"][0]["component_sha256"] = serde_json::json!("not a digest");
            }
            9 => {
                v["version"] = serde_json::json!(1);
            }
            0 => {
                v["presets"][0]["fill_ids"].as_array_mut().unwrap().pop();
            }
            1 => {
                v["presets"][0]["fill_ids"]
                    .as_array_mut()
                    .unwrap()
                    .push(serde_json::json!(short.global().unwrap().params[0].0));
            }
            2 => {
                v["presets"][0]["fill_ids"][0] = serde_json::json!(u32::MAX);
            }
            3 => {
                v["aid"] = serde_json::json!("AID902");
            }
            4 => {
                v["macos_build"] = serde_json::json!("00A001");
            }
            5 => {
                v["unit_id"] = serde_json::json!(other_unit());
            }
            6 => {
                v["presets"][0]["preset_sha256"] = serde_json::json!("0".repeat(64));
            }
            _ => {
                v["presets"][0]["strip"] = serde_json::json!("another.austrip");
            }
        });
        let mut files = files_with_state(&short);
        files.insert(aurora_speaker_tuning::param_fill::NAME.into(), data);
        let dir = scratch(&format!("fill-bad-{case}"));
        write_dir(&dir, &files, &manifest_json(&files, "25G83"));
        // The manifest may be self-consistent but the capture must still
        // bind to the actual selected bundle, strip and saved state.
        let rejected = match Bundle::open(&dir) {
            Err(_) => true,
            Ok(b) => Tuning::load(&b, &Options::default(), &mut Diagnostics::default()).is_err(),
        };
        assert!(rejected, "case {case}");
    }
}

#[test]
fn absent_fill_keeps_the_guarded_model_only_mute() {
    // The opaque path still requires its original two controller flags
    // and full-scale volts; omit other arbitrary records instead.
    let short = lsm2_state(|m| {
        for id in sgv2_core::lsm2::companion::base_ids() {
            m.entry(id).or_insert(0.0);
        }
        let removable: Vec<_> = (3072..3130).filter(|id| m.contains_key(id)).collect();
        for id in removable {
            m.remove(&id);
        }
        for id in (4096..4154).take(21) {
            m.remove(&id);
        }
    });
    let mut t = tuning(&files_with_state(&short), "fill-absent");
    t.lsid = Some(synthetic_legacy_companion());
    let mut d = Diagnostics::default();
    let compiled = compile(&t, &mut d).unwrap();
    assert!(d.items.iter().any(|item| item.code == "lsm2-legacy-opaque"));
    use sgv2_core::{Io, ProtectionUnit};
    let mut unit = sgv2_core::lsm2::Unit::from_blob(&compiled.blob).unwrap();
    assert_eq!(unit.params().model_only, 1);
    let mut storage = [[1.0; 32]; 4];
    let mut output: Vec<_> = storage.iter_mut().map(|s| s.as_mut_slice()).collect();
    unit.process(Io { input: &[&[0.25; 32][..]; 4], output: &mut output, sense: &[], frames: 32 });
    assert!(storage.iter().flatten().all(|&v| v == 0.0));
}

/// A short preset without FilterbankLatency, filled with a published value
/// the unit does not run (speakerguardd#182): the blob is the full preset's,
/// whose stage the total Latency gives.
fn short_without_filterbank_latency(published_ms: f32) -> BTreeMap<String, Vec<u8>> {
    let (full, _) = full_and_short();
    let fb = id::controller(id::C_FILTERBANK_LATENCY);
    let omitted: std::collections::BTreeSet<_> =
        full.global().unwrap().params.iter().map(|p| p.0).filter(|&i| i != fb).take(57).chain([fb]).collect();
    assert_eq!(omitted.len(), 58);
    let mut short = full.clone();
    short.sections[0].params.retain(|p| !omitted.contains(&p.0));
    let bytes = fill_field(&short, &full, |v| {
        for r in v["presets"][0]["published"].as_array_mut().unwrap() {
            if r["id"] == fb {
                r["bits"] = serde_json::json!(published_ms.to_bits());
            }
            if r["id"] == id::channel(0, id::CH_VOLTS_FS) {
                r["bits"] = serde_json::json!(0.125f32.to_bits()); // must not override saved full scale
            }
        }
    });
    let mut files = files_with_state(&short);
    files.insert(aurora_speaker_tuning::param_fill::NAME.into(), bytes);
    files
}

#[test]
fn published_filterbank_latency_does_not_set_the_stage_or_override_saved_values() {
    let expected =
        compile(&tuning(&files_with_state(&full_and_short().0), "fill-latency-full"), &mut Diagnostics::default())
            .unwrap();
    // Below the controller cadence (the issue's 2 ms) and above the stage run.
    for published in [2.0f32, 5.0] {
        let mut d = Diagnostics::default();
        let actual = compile(&tuning(&short_without_filterbank_latency(published), "fill-latency"), &mut d).unwrap();
        assert_eq!(actual.blob, expected.blob, "published {published} ms");
        assert!(d.items.iter().any(|x| x.code == "lsm2-filterbank-latency-derived"));
        let p = sgv2_core::lsm2::Params::from_blob(&actual.blob).unwrap();
        assert_eq!((p.filterbank_latency_ms, p.filterbank_frames(), p.latency_frames()), (10.0 / 3.0, 160, 352));
    }
    use sgv2_core::ProtectionUnit;
    let unit = sgv2_core::lsm2::Unit::from_blob(&expected.blob).unwrap();
    let p = unit.params();
    let bank = sgv2_core::lsm2::filterbank(
        p.sample_rate as f64,
        &p.ch[0].band_center_hz,
        p.ch[0].bandwidth,
        p.filterbank_frames(),
    );
    let stage = bank[0].len().div_ceil(2);
    assert_eq!(
        unit.latency_frames() as usize,
        2 * stage + p.lookahead_frames() + sgv2_core::lsm2::controller_frames(p.sample_rate)
    );
}

#[test]
fn the_total_latency_sets_the_filterbank_stage() {
    let derived = |latency: f32, filterbank: f32| {
        let t = tuning(
            &lsm2_files(|m| {
                m.insert(id::controller(id::C_LATENCY), latency);
                m.insert(id::controller(id::C_FILTERBANK_LATENCY), filterbank);
            }),
            "c-lsm2-latency",
        );
        let mut d = Diagnostics::default();
        let c = compile(&t, &mut d);
        let noted = d.items.iter().any(|x| x.code == "lsm2-filterbank-latency-derived");
        c.map(|c| (sgv2_core::lsm2::Params::from_blob(&c.blob).unwrap().latency_frames(), noted))
    };
    // A full preset whose records agree compiles unchanged and quietly.
    assert_eq!(derived(22.0 / 3.0, 10.0 / 3.0).unwrap(), (352, false));
    // The stage follows Latency, whatever FilterbankLatency says.
    assert_eq!(derived(9.0, 10.0 / 3.0).unwrap(), (416, true));
    assert_eq!(derived(8.0, 2.0).unwrap(), (384, true));
    // A total below the controller cadence is still refused, not padded.
    assert!(derived(5.0, 10.0 / 3.0).is_err());
    // No usable total: refused, never replaced by the FilterbankLatency record
    // (the loader already refuses a non-finite one).
    assert!(derived(12345.0, 10.0 / 3.0).is_err());
}

fn synthetic_legacy_companion() -> aurora_speaker_tuning::lsid::Companion {
    aurora_speaker_tuning::lsid::Companion {
        box_name: "SyntheticEstimator".into(),
        state: ParamState { sections: vec![ParamSection { scope: 0, element: 0, params: vec![(0, 1.0)] }] },
        preset: None,
        topology: None,
        source_port: "sense".into(),
        source_lanes: (0..8).collect(),
        delay_frames: vec![0; 8],
        adaptation_enabled: false,
    }
}

/// J713-shaped short preset: generated values, counts and IDs only.
const APPEND_ID: u32 = sgv2_core::lsm2::companion::extension::PILOT_TUNING_RESERVED;

fn with_saved(state: &ParamState, id: u32) -> ParamState {
    let mut out = state.clone();
    out.sections[0].params.push((id, 0.25));
    out
}

fn load_fill(short: &ParamState, data: Vec<u8>, name: &str) -> aurora_speaker_tuning::Result<Tuning> {
    let mut files = files_with_state(short);
    files.insert(aurora_speaker_tuning::param_fill::NAME.into(), data);
    let dir = scratch(name);
    write_dir(&dir, &files, &manifest_json(&files, "25G83"));
    let bundle = Bundle::open(&dir)?;
    Tuning::load(&bundle, &Options::default(), &mut Diagnostics::default())
}

#[test]
fn short_preset_with_a_published_append_id_compiles_the_base_model() {
    let (full, short) = full_and_short();
    let short = with_saved(&short, APPEND_ID);
    assert_eq!(short.global().unwrap().params.len(), 1021 - 58 + 1);
    // The unit publishes the append ID plus more IDs than the preset saves.
    let mut published = with_saved(&full, APPEND_ID);
    for id in sgv2_core::lsm2::companion::extension_ids().into_iter().filter(|&i| i != APPEND_ID).take(20) {
        published.sections[0].params.push((id, f32::from_bits(0x7fc0_0000))); // unused, may be NaN
    }
    let data = fill_field(&short, &published, |v| {
        v["presets"][0]["unit_version"] = serde_json::json!(0); // unit reports no version
        v["presets"][0]["published"][0]["name"] = serde_json::json!("");
    });
    let t = load_fill(&short, data, "fill-append-id").unwrap();
    assert_eq!(t.protection.state, short, "saved state remains untouched");
    let mut d = Diagnostics::default();
    let actual = compile(&t, &mut d).unwrap();
    assert!(d.items.iter().any(|i| i.code == "lsm2-append-ids-not-compiled"));
    let expected = compile(&tuning(&files_with_state(&full), "fill-append-full"), &mut Diagnostics::default()).unwrap();
    assert_eq!(actual.blob, expected.blob);
    // Guarded: the append ID stays out of the companion's 1,021-ID model,
    // which is then the released static class.
    let mut guarded = t.clone();
    guarded.lsid = Some(synthetic_legacy_companion());
    let compiled = compile(&guarded, &mut Diagnostics::default()).unwrap();
    let unit = sgv2_core::lsm2::Unit::from_blob(&compiled.blob).unwrap();
    assert_eq!(unit.companion().unwrap().lsm2_records.len(), 1021);
    assert_eq!(unit.companion().unwrap().gates, 0);
    assert!(!unit.is_failsafe());
}

#[test]
fn unpublished_append_id_and_unknown_saved_id_are_refused() {
    let (full, short) = full_and_short();
    // Append ID saved but not published by the unit.
    let saved = with_saved(&short, APPEND_ID);
    assert!(load_fill(&saved, fill_field(&saved, &full, |_| {}), "fill-append-unpublished").is_err());
    // An ID in no schema, even when the unit publishes it.
    let unknown = APPEND_ID + 1;
    assert!(!sgv2_core::lsm2::companion::schema_ids().contains(&unknown));
    let saved = with_saved(&short, unknown);
    let published = with_saved(&full, unknown);
    assert!(load_fill(&saved, fill_field(&saved, &published, |_| {}), "fill-unknown-id").is_err());
    // A missing fill value that is not finite.
    let data = fill_field(&short, &full, |v| {
        let first = v["presets"][0]["fill_ids"][0].clone();
        for r in v["presets"][0]["published"].as_array_mut().unwrap() {
            if r["id"] == first {
                r["bits"] = serde_json::json!(0x7f80_0000u32);
            }
        }
    });
    assert!(load_fill(&short, data, "fill-nonfinite").is_err());
}

/// The lsm2 bundle with property 6632: one `ChannelData` record per entry
/// of `marks`, its `PressureResponse` a synthetic impulse of that height.
fn flow_files(state: &ParamState, marks: &[f32]) -> BTreeMap<String, Vec<u8>> {
    use aurora_speaker_tuning::plist::binary;
    let mut files = files_with_state(state);
    let records = marks
        .iter()
        .map(|&m| {
            let mut taps = vec![0u8; 4 * sgv2_core::lsm2::PRESSURE_TAPS];
            taps[..4].copy_from_slice(&m.to_le_bytes());
            dict(vec![("PressureResponse", Value::Data(taps))])
        })
        .collect();
    let flow = "synthetic-flow.plist";
    files
        .insert(format!("{AID}/DSP/Strips/{flow}"), binary::write(&dict(vec![("ChannelData", Value::Array(records))])));
    let property =
        dict(vec![("Number", i(6632)), ("Path", s(&format!("/System/Library/Audio/Tunings/{AID}/DSP/Strips/{flow}")))]);
    files.insert(propstrip_path(), propstrip_extra(&sidecar_name(), Some(2), vec![property]));
    files
}

#[test]
fn lsm2_pressure_records_follow_the_lane_sides() {
    let (full, _) = full_and_short();
    let first_taps = |blob: &[u8]| -> Vec<f32> {
        let (p, _) = sgv2_core::lsm2::companion::decode_blob(blob).unwrap();
        p.ch[..4].iter().map(|c| if c.pressure_taps == 0 { 0.0 } else { c.pressure_fir[0] }).collect()
    };
    // Without a companion: one record per lane.
    let t = tuning(&flow_files(&full, &[1.0, 2.0, 3.0, 4.0]), "c-lsm2-flow-per-lane");
    assert_eq!(first_taps(&compile(&t, &mut Diagnostics::default()).unwrap().blob), [1.0, 2.0, 3.0, 4.0]);
    // With a companion and one record per side: the synthetic graph feeds
    // lanes 0 and 2 from source channel 0, lanes 1 and 3 from channel 1.
    let mut guarded = tuning(&flow_files(&full, &[1.0, 2.0]), "c-lsm2-flow-per-side");
    guarded.lsid = Some(synthetic_legacy_companion());
    let c = compile(&guarded, &mut Diagnostics::default()).unwrap();
    assert_eq!(first_taps(&c.blob), [1.0, 2.0, 1.0, 2.0]);
    // A complete four-lane companion is the released static class.
    let unit = sgv2_core::lsm2::Unit::from_blob(&c.blob).unwrap();
    assert_eq!(unit.companion().unwrap().gates, 0);
    assert!(!unit.is_failsafe());
    // Any other record count with a companion: no masking path, as before.
    for marks in [&[1.0][..], &[1.0, 2.0, 3.0], &[1.0, 2.0, 3.0, 4.0]] {
        let mut guarded = tuning(&flow_files(&full, marks), &format!("c-lsm2-flow-{}", marks.len()));
        guarded.lsid = Some(synthetic_legacy_companion());
        let c = compile(&guarded, &mut Diagnostics::default()).unwrap();
        assert_eq!(first_taps(&c.blob), [0.0; 4], "{} records", marks.len());
    }
}

// ---------------------------------------------------------------- static LSID release

fn static_case(name: &str, tweak: impl Fn(&mut BTreeMap<u32, f32>)) -> (Tuning, Tuning) {
    let state = lsm2_state(|m| {
        for id in sgv2_core::lsm2::companion::base_ids() {
            m.entry(id).or_insert(0.0);
        }
        tweak(m);
    });
    let plain = tuning(&files_with_state(&state), name);
    let mut guarded = plain.clone();
    guarded.lsid = Some(synthetic_legacy_companion());
    (plain, guarded)
}

fn released(t: &Tuning) -> (sgv2_core::lsm2::Unit, Diagnostics) {
    let mut d = Diagnostics::default();
    let c = compile(t, &mut d).unwrap();
    let unit = sgv2_core::lsm2::Unit::from_blob(&c.blob).unwrap();
    assert_eq!(unit.companion().unwrap().gates, 0);
    assert!(!unit.is_failsafe());
    assert!(d.items.iter().any(|i| i.code == "lsid-static-release"));
    assert!(!d.items.iter().any(|i| i.code == "lsm2-release-gated"));
    (unit, d)
}

fn refusal(t: &Tuning) -> String {
    match compile(t, &mut Diagnostics::default()) {
        Ok(_) => panic!("compiled"),
        Err(e) => e.to_string(),
    }
}

#[test]
fn static_lsid_companion_plays_on_its_model() {
    use sgv2_core::{Io, ProtectionUnit};
    let (_, guarded) = static_case("c-lsid-static", |_| {});
    let (mut unit, _) = released(&guarded);
    assert_eq!(unit.params().model_only, 1);
    assert!(unit.estimator().is_none(), "the companion's estimator is never built");
    let latency = unit.params().latency_frames();
    let frames = latency + 4096;
    let input: Vec<f32> = (0..frames).map(|i| 0.1 * (i as f32 * 0.05).sin()).collect();
    let mut storage = vec![vec![0.0f32; frames]; 4];
    let mut output: Vec<_> = storage.iter_mut().map(|s| s.as_mut_slice()).collect();
    let h = unit.process(Io { input: &[&input[..]; 4], output: &mut output, sense: &[], frames });
    assert!(!h.is_failsafe(), "{h:?}");
    let first: Vec<_> = storage.iter().map(|lane| lane.iter().position(|&v| v != 0.0)).collect();
    assert!(first.iter().all(|p| p.is_some()), "every lane plays: first nonzero {first:?}, latency {latency}");
    // A six-lane companion, or an incomplete model, stays gated (tests/lsid.rs
    // and absent_fill_keeps_the_guarded_model_only_mute cover those blobs).
}

#[test]
fn static_lsid_leaves_estimation_to_the_unrun_companion() {
    let (plain, guarded) = static_case("c-lsid-owned", |m| {
        m.insert(id::ENABLE_CLOSED_LOOP_TEMPERATURE, 1.0);
        m.insert(id::BYPASS_SYS_ID, 0.0);
    });
    released(&guarded);
    let why = refusal(&plain);
    assert!(why.contains("closed-loop temperature") && why.contains("system identification"), "{why}");
}

#[test]
fn static_lsid_accepts_power_only_models_only_with_the_power_axis_off() {
    let soft = |control_power: f32| {
        move |m: &mut BTreeMap<u32, f32>| {
            m.insert(id::controller(id::C_CONTROL_POWER), control_power);
            m.insert(id::amp0(id::A_SOFT_LIMIT), 50.0);
            m.insert(id::amp0(id::A_ENABLE_MID), 1.0);
        }
    };
    let (plain, guarded) = static_case("c-lsid-power-off", soft(0.0));
    released(&guarded);
    assert!(refusal(&plain).contains("power soft limits"));
    let (_, guarded) = static_case("c-lsid-power-on", soft(1.0));
    let why = refusal(&guarded);
    assert!(why.contains("power soft limits") && why.contains("mid rail"), "{why}");
}

#[test]
fn static_lsid_lanes_may_use_their_tuning_bank() {
    let (plain, guarded) = static_case("c-lsid-bank", |m| {
        for c in 2..4 {
            m.insert(id::CH_TUNING + c, 1.0);
        }
        // bank 1's pilot amplitude, which the peak axis then reserves
        m.insert(id::PILOT[1] + id::P_AMPLITUDE_DB, -40.0);
    });
    released(&guarded);
    assert!(refusal(&plain).contains("Ch2Tuning selects bank 1"));
}

#[test]
fn static_lsid_lanes_resolve_thermal_and_models_from_tuning_bank() {
    use sgv2_core::{Io, ProtectionUnit};
    // Assign ChTuning and ChSpeakerType differently per lane:
    //   lane 0: ChTuning = 0, ChSpeakerType = 1
    //   lane 1: ChTuning = 1, ChSpeakerType = 0
    //   lane 2: ChTuning = 2, ChSpeakerType = 1
    //   lane 3: ChTuning = 1, ChSpeakerType = 1
    // Synthetic parameters per bank (0, 1, 2):
    let bank_thermal = [
        (25.0f32, 3.0f32, 40.0f32, 100.0f32, 42.0f32),
        (35.0f32, 4.0f32, 50.0f32, 120.0f32, 44.0f32),
        (80.0f32, 0.5f32, 60.0f32, 80.0f32, 46.0f32),
    ];
    let bank_model = [
        (4.0f32, 1.5f32, 1.0f32, 1.2f32, 8000.0f32),
        (6.0f32, 1.8f32, 1.4f32, 1.6f32, 9500.0f32),
        (3.5f32, 0.6f32, 0.2f32, 0.3f32, 5000.0f32),
    ];
    let bank_lr2 = [(0.2f32, 60e-6f32, 35e-6f32), (0.3f32, 80e-6f32, 45e-6f32), (1e-5f32, 1e-6f32, 0.2f32)];
    let tunings = [0u32, 1, 2, 1];
    let spk_types = [1u32, 0, 1, 1];

    let (_, guarded) = static_case("c-lsid-bank-resolve", |m| {
        m.insert(id::PILOT[1] + id::P_AMPLITUDE_DB, -40.0);
        m.insert(id::PILOT[2] + id::P_AMPLITUDE_DB, -40.0);
        for c in 0..4 {
            m.insert(id::CH_TUNING + c as u32, tunings[c] as f32);
            m.insert(id::CH_SPEAKER_TYPE + c as u32, spk_types[c] as f32);
        }
        for b in 0..3 {
            let tb = b as u32;
            let (rv, tv, rm, tm, amb) = bank_thermal[b];
            m.insert(id::thermal(tb, id::T_RTH_VC), rv);
            m.insert(id::thermal(tb, id::T_TAU_VC), tv);
            m.insert(id::thermal(tb, id::T_RTH_MG), rm);
            m.insert(id::thermal(tb, id::T_TAU_MG), tm);
            m.insert(id::thermal(tb, id::T_AMBIENT), amb);
            let (rdc, bl, mms_g, rms, kms) = bank_model[b];
            for mgr in [id::MANAGER_IMPEDANCE, id::MANAGER_ADMITTANCE, id::MANAGER_DISPLACEMENT, id::MANAGER_VELOCITY] {
                m.insert(id::model(mgr, tb, id::M_USE_GENERIC_RDC), 0.0);
                m.insert(id::model(mgr, tb, id::M_USE_GENERIC_RES1), 0.0);
                m.insert(id::model(mgr, tb, id::M_RDC), rdc);
                m.insert(id::model(mgr, tb, id::M_BL), bl);
                m.insert(id::model(mgr, tb, id::M_MMS_G), mms_g);
                m.insert(id::model(mgr, tb, id::M_RMS), rms);
                m.insert(id::model(mgr, tb, id::M_KMS), kms);
            }
            let (r2, le, l2) = bank_lr2[b];
            m.insert(id::model(id::MANAGER_ADMITTANCE, tb, id::M_ENABLE_LR2), if b == 2 { 1.0 } else { 0.0 });
            m.insert(id::model(id::MANAGER_ADMITTANCE, tb, id::M_USE_GENERIC_LR2), 0.0);
            m.insert(id::model(id::MANAGER_ADMITTANCE, tb, id::M_LR2_R2), r2);
            m.insert(id::model(id::MANAGER_ADMITTANCE, tb, id::M_LR2_LE), le);
            m.insert(id::model(id::MANAGER_ADMITTANCE, tb, id::M_LR2_L2), l2);
        }
    });

    let (mut unit, _) = released(&guarded);
    let params = *unit.params();
    for (c, &bank) in tunings.iter().enumerate() {
        let b = bank as usize;
        let cp = params.ch[c];
        let (rv, tv, rm, tm, amb) = bank_thermal[b];
        let (rdc, bl, mms_g, rms, kms) = bank_model[b];
        assert_eq!(cp.rth_vc, rv, "ch{c} rth_vc");
        assert_eq!(cp.tau_vc, tv, "ch{c} tau_vc");
        assert_eq!(cp.rth_mag, rm, "ch{c} rth_mag");
        assert_eq!(cp.tau_mag, tm, "ch{c} tau_mag");
        assert_eq!(cp.ambient, amb, "ch{c} ambient");
        assert_eq!(cp.rdc, rdc, "ch{c} rdc");
        assert_eq!(cp.bl, bl, "ch{c} bl");
        assert_eq!(cp.mms_kg, mms_g * 1e-3, "ch{c} mms_kg");
        assert_eq!(cp.rms, rms, "ch{c} rms");
        assert_eq!(cp.kms, kms, "ch{c} kms");
        if b == 2 {
            // Bank 2's extreme L2/R2 pole rounds to the unit circle in f32 at
            // 192 kHz, so it falls back to the conservative scalar bound.
            assert_eq!(cp.lr2, [0.0; 3], "bank 2 LR2 fallback");
            assert!(cp.admittance_bound > 1.0, "bank 2 LR2 bound should exceed 1.0");
        } else {
            assert_eq!(cp.lr2, [0.0; 3], "bank {b} LR2 off");
            assert_eq!(cp.admittance_bound, 1.0, "bank {b} LR2 bound");
        }
    }

    // Drive a short loud synthetic 60 Hz burst: lane 2 (bank 2: high Rth_vc, short tau_vc)
    // heats and requests temperature limiting promptly, unlike bank 1.
    let frames = 4800usize;
    let input: Vec<f32> = (0..frames).map(|i| (2.0 * std::f32::consts::PI * 60.0 * i as f32 / 48000.0).sin()).collect();
    let mut storage = vec![vec![0.0f32; frames]; 4];
    let mut output: Vec<_> = storage.iter_mut().map(|s| s.as_mut_slice()).collect();
    let h = unit.process(Io { input: &[&input[..]; 4], output: &mut output, sense: &[], frames });
    assert!(!h.is_failsafe(), "{h:?}");
    let mut telem = sgv2_core::Telemetry::new();
    unit.telemetry(&mut telem);
    assert!(
        telem.channels[2].axis_gain[4] < 0.9,
        "lane 2 bank-2 temp axis should bite: {:?}",
        telem.channels[2].axis_gain
    );
    assert_eq!(telem.channels[1].axis_gain[4], 1.0, "lane 1 bank-1 should stay unattenuated");
}

#[test]
fn static_lsid_admittance_inductance_never_lowers_the_modeled_power() {
    let branch = |r2: f32, le: f32, l2: f32| {
        move |m: &mut BTreeMap<u32, f32>| {
            for ty in 0..3 {
                // a damped first resonator, as on real microspeakers: the
                // motional part stays small beside Rdc
                m.insert(id::model(id::MANAGER_ADMITTANCE, ty, id::M_RMS), 1.0);
                m.insert(id::model(id::MANAGER_ADMITTANCE, ty, id::M_BL), 0.5);
                for (k, v) in [(id::M_ENABLE_LR2, 1.0), (id::M_LR2_R2, r2), (id::M_LR2_LE, le), (id::M_LR2_L2, l2)] {
                    m.insert(id::model(id::MANAGER_ADMITTANCE, ty, k), v);
                }
            }
        }
    };
    // A passive resistive-inductive branch is modeled directly by the two-stage
    // current filter, with admittance_bound = 1.0.
    let (plain, guarded) = static_case("c-lsid-lr2", branch(0.2, 60e-6, 35e-6));
    let (unit, d) = released(&guarded);
    assert!(d.items.iter().any(|i| i.code == "lsm2-lr2-modeled"));
    assert!(unit.params().ch[..4].iter().all(|c| c.lr2 == [0.2, 60e-6, 35e-6] && c.admittance_bound == 1.0));
    assert!(refusal(&plain).contains("LR2 inductance"));
    // A large L2 behind a tiny R2 has a 20,000 s pole that rounds onto the
    // unit circle in binary32 at 192 kHz, so it cleanly falls back to the
    // conservative scalar bound (admittance_bound > 1.0).
    let (_, guarded) = static_case("c-lsid-lr2-up", branch(1e-5, 1e-6, 0.2));
    let (unit, d) = released(&guarded);
    assert!(d.items.iter().any(|i| i.code == "lsm2-lr2-bounded"));
    let c = unit.params().ch[0];
    assert_eq!(c.lr2, [0.0; 3]);
    assert!(c.admittance_bound > 1.0, "{}", c.admittance_bound);
    // Differing generic blocks also fall back to the conservative scalar bound.
    let (_, guarded_diff) = static_case("c-lsid-lr2-diff", |m| {
        for ty in 0..3 {
            m.insert(id::model(id::MANAGER_ADMITTANCE, ty, id::M_RMS), 1.0);
            m.insert(id::model(id::MANAGER_ADMITTANCE, ty, id::M_BL), 0.5);
            m.insert(id::model(id::MANAGER_ADMITTANCE, ty, id::M_ENABLE_LR2), 1.0);
            m.insert(id::model(id::MANAGER_ADMITTANCE, ty, id::M_USE_GENERIC_LR2), 1.0);
            m.insert(id::model(id::MANAGER_ADMITTANCE, ty, id::M_LR2_R2), 0.2);
            m.insert(id::model(id::MANAGER_ADMITTANCE, ty, id::M_LR2_LE), 60e-6);
            m.insert(id::model(id::MANAGER_ADMITTANCE, ty, id::M_LR2_L2), 35e-6);
            m.insert(id::model(id::MANAGER_IMPEDANCE, ty, id::M_LR2_R2), 1e-5);
            m.insert(id::model(id::MANAGER_IMPEDANCE, ty, id::M_LR2_LE), 1e-6);
            m.insert(id::model(id::MANAGER_IMPEDANCE, ty, id::M_LR2_L2), 0.2);
        }
    });
    let (unit_diff, d_diff) = released(&guarded_diff);
    assert!(d_diff.items.iter().any(|i| i.code == "lsm2-lr2-bounded"));
    let c = unit_diff.params().ch[0];
    assert_eq!(c.lr2, [0.0; 3]);
    assert!(c.admittance_bound > 1.0, "{}", c.admittance_bound);
    // the fallback bound holds against the full model on a dense grid
    let (rdc, bl, m, rms, k) = (c.rdc as f64, c.bl as f64, c.mms_kg as f64, c.rms as f64, c.kms as f64);
    let (r2, le, l2) = (1e-5f32 as f64, 1e-6f32 as f64, 0.2f32 as f64);
    for j in 0..20_000 {
        let f = 10f64.powf(4.38 * j as f64 / 19_999.0);
        let w = 2.0 * std::f64::consts::PI * f;
        let s = num_complex_free::C(0.0, w);
        let base = num_complex_free::C(rdc, 0.0)
            + num_complex_free::C(bl * bl, 0.0)
                / (num_complex_free::C(rms, 0.0) + s * m + num_complex_free::C(k, 0.0) / s);
        let full = base + s * le + (s * (r2 * l2)) / (s * l2 + r2);
        let (yb, yf) = (base.recip().0, full.recip().0);
        assert!(yf <= yb * c.admittance_bound as f64 * (1.0 + 1e-9), "f {f}: {yf} > {} x {yb}", c.admittance_bound);
    }
    // A negative field is never bounded.
    let (_, guarded) = static_case("c-lsid-lr2-neg", branch(-0.1, 60e-6, 35e-6));
    assert!(refusal(&guarded).contains("admittance inductance is not a passive"));
    // Other managers' inductance is not modelled at all: refused.
    let (_, guarded) = static_case("c-lsid-lr2-disp", |m| {
        m.insert(id::model(id::MANAGER_DISPLACEMENT, 0, id::M_ENABLE_LR2), 1.0);
    });
    assert!(refusal(&guarded).contains("displacement LR2 inductance"));
}

/// Just enough complex arithmetic for the admittance checks.
mod num_complex_free {
    #[derive(Clone, Copy)]
    pub struct C(pub f64, pub f64);
    impl std::ops::Add for C {
        type Output = C;
        fn add(self, o: C) -> C {
            C(self.0 + o.0, self.1 + o.1)
        }
    }
    impl std::ops::Add<f64> for C {
        type Output = C;
        fn add(self, o: f64) -> C {
            C(self.0 + o, self.1)
        }
    }
    impl std::ops::Mul<f64> for C {
        type Output = C;
        fn mul(self, o: f64) -> C {
            C(self.0 * o, self.1 * o)
        }
    }
    impl std::ops::Div for C {
        type Output = C;
        fn div(self, o: C) -> C {
            let n = o.0 * o.0 + o.1 * o.1;
            C((self.0 * o.0 + self.1 * o.1) / n, (self.1 * o.0 - self.0 * o.1) / n)
        }
    }
    impl C {
        pub fn recip(self) -> C {
            C(1.0, 0.0) / self
        }
    }
}
