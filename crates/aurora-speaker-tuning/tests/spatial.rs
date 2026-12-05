// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! Synthetic tests for the built-in speaker spatial playback compiler.
//! No Apple tuning data or values appear here.

use aurora_speaker_tuning::bundle::Bundle;
use aurora_speaker_tuning::machine::Machine;
use aurora_speaker_tuning::manifest::{Manifest, Source};
use aurora_speaker_tuning::spatial::{compile, compile_blob, Status};
use aurora_speaker_tuning::Diagnostics;
use sgv2_core::spatial::{artifact, CH_FL, CH_FR, CH_LFE, CH_SL, CH_TFL};
use std::collections::BTreeMap;
use std::path::PathBuf;

fn synthetic_bundle(aid: u32, board: Option<&str>, files: BTreeMap<String, Vec<u8>>) -> Bundle {
    let manifest = Manifest {
        source: Source::Installer,
        acoustic_id: aid,
        aid: format!("AID{aid}"),
        macos_build: Some("SYNTH1".into()),
        machine_model: None,
        board: board.map(str::to_owned),
        unit_id: None,
        speaker_id: None,
        dsp_database: None,
        speaker_thiele_small: None,
        files: Vec::new(),
        shared: Vec::new(),
        mask_lattice: None,
        param_fill: None,
        param_fill_unit_versions: Vec::new(),
        buzzkill_quadrature: None,
    };
    Bundle { manifest, files, source: PathBuf::from("<synthetic>"), verified: true, unlisted: Vec::new() }
}

fn adm_xml(aid: u32, filename: &str) -> Vec<u8> {
    format!(
        r#"<?xml version="1.0" encoding="UTF-8"?>
<plist version="1.0"><dict>
  <key>spatial playback</key><dict>
    <key>DSPConfigurations</key><dict>
      <key>FilePathBase</key><string>AID{aid}/AU</string>
      <key>Multi Channel - Built-in Speaker</key><dict>
        <key>AUPresetOverrides</key><array>
          <dict><key>BoxName</key><string>Spatializer</string><key>FileName</key><string>{filename}</string></dict>
        </array>
      </dict>
    </dict>
  </dict>
</dict></plist>"#
    )
    .into_bytes()
}

fn preset_xml(out_layout: i64, out_type: i64) -> Vec<u8> {
    let aumx = u32::from_be_bytes(*b"aumx");
    let dem = u32::from_be_bytes(*b"3dem");
    let appl = u32::from_be_bytes(*b"appl");
    format!(
        r#"<?xml version="1.0" encoding="UTF-8"?>
<plist version="1.0"><dict>
  <key>type</key><integer>{aumx}</integer>
  <key>subtype</key><integer>{dem}</integer>
  <key>manufacturer</key><integer>{appl}</integer>
  <key>GlobalProperties</key><array><dict><key>3100</key><integer>{out_type}</integer></dict></array>
  <key>OutputProperties</key><array><dict><key>3220</key><integer>{out_layout}</integer></dict></array>
  <key>AUSMChannelOverrides</key><array>
    <dict><key>ChannelLabel</key><integer>1</integer><key>Azimuth</key><real>-40.0</real><key>Elevation</key><real>0.0</real><key>Distance</key><real>1.0</real><key>Gain</key><real>1.0</real><key>Delay</key><real>0.0</real></dict>
    <dict><key>ChannelLabel</key><integer>2</integer><key>Azimuth</key><real>40.0</real><key>Elevation</key><real>0.0</real><key>Distance</key><real>1.0</real><key>Gain</key><real>1.0</real><key>Delay</key><real>0.0</real></dict>
    <dict><key>ChannelLabel</key><integer>4</integer><key>Azimuth</key><real>0.0</real><key>Elevation</key><real>0.0</real><key>Distance</key><real>0.0</real><key>Gain</key><real>0.9</real><key>Delay</key><real>0.0</real></dict>
    <dict><key>ChannelLabel</key><integer>5</integer><key>Azimuth</key><real>-80.0</real><key>Elevation</key><real>5.0</real><key>Distance</key><real>0.8</real><key>Gain</key><real>0.75</real><key>Delay</key><real>0.001</real></dict>
    <dict><key>ChannelLabel</key><integer>999</integer><key>Azimuth</key><real>0.0</real><key>Elevation</key><real>0.0</real><key>Distance</key><real>0.0</real><key>Gain</key><real>1.0</real><key>Delay</key><real>0.0</real></dict>
  </array>
</dict></plist>"#
    )
    .into_bytes()
}

#[test]
fn absent_adm_reports_absent() {
    let b = synthetic_bundle(1, Some("j000"), BTreeMap::new());
    let c = compile(&b, 48_000).unwrap();
    assert_eq!(c.report.status, Status::Absent);
    assert!(c.params.is_none());
}

#[test]
fn compiles_and_binds_synthetic_spatial_preset() {
    let mut files = BTreeMap::new();
    files.insert("AID1/ADM/config.plist".into(), adm_xml(1, "synth-3dem.aupreset"));
    files.insert("AID1/AU/synth-3dem.aupreset".into(), preset_xml(0x0065_0002, 2));
    let b = synthetic_bundle(1, Some("j000"), files);
    let m = Machine::new("j000").unwrap();
    let mut diags = Diagnostics::default();
    let (blob, rep) = compile_blob(&b, &m, 48_000, false, &mut diags).unwrap();
    assert_eq!(rep.status, Status::Pass);
    assert_eq!(rep.overridden_channels, 4);
    assert_eq!(rep.ignored_labels, vec![999]);
    let (h, p) = artifact::decode(&blob.unwrap()).unwrap();
    assert_eq!(h.binding.machine(), Some("j000"));
    assert_eq!(h.binding.acoustic_id, 1);
    assert_eq!(p.channels[CH_FL].azimuth_deg, -40.0);
    assert_eq!(p.channels[CH_FR].azimuth_deg, 40.0);
    assert_eq!(p.channels[CH_LFE].distance, 0.0);
    assert_eq!(p.channels[CH_SL].azimuth_deg, -80.0);
    assert_eq!(p.channels[CH_SL].delay_s, 0.001);
    // Unoverridden height slot falls back cleanly to standard ITU-R BS.2051 angle.
    assert_eq!(p.channels[CH_TFL].elevation_deg, 35.0);
}

#[test]
fn refuses_wrong_board_or_non_speaker_preset() {
    let mut files = BTreeMap::new();
    files.insert("AID1/ADM/config.plist".into(), adm_xml(1, "synth-3dem.aupreset"));
    files.insert("AID1/AU/synth-3dem.aupreset".into(), preset_xml(0x0065_0002, 2));
    let b = synthetic_bundle(1, Some("j000"), files);
    let wrong = Machine::new("j001").unwrap();
    assert!(compile_blob(&b, &wrong, 48_000, false, &mut Diagnostics::default()).is_err());

    let mut bad_files = BTreeMap::new();
    bad_files.insert("AID1/ADM/config.plist".into(), adm_xml(1, "synth-3dem.aupreset"));
    bad_files.insert("AID1/AU/synth-3dem.aupreset".into(), preset_xml(0x0065_0002, 1));
    let bad = synthetic_bundle(1, Some("j000"), bad_files);
    assert!(compile(&bad, 48_000).is_err());
}
