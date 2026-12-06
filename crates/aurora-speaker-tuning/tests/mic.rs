// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! The microphone chain compiler on synthetic bundles. Every value here is
//! made up: the structure mirrors a tuning bundle's microphone files, the
//! numbers describe no real Mac.

mod common;

use aurora_speaker_tuning::aupreset::{ParamSection, ParamState};
use aurora_speaker_tuning::bundle::Bundle;
use aurora_speaker_tuning::machine::Machine;
use aurora_speaker_tuning::mic::{self, Status};
use aurora_speaker_tuning::plist::{binary, Value};
use aurora_speaker_tuning::Diagnostics;
use common::{dict, fcc, i, r, s, ACOUSTIC_ID, AID};
use sgv2_core::mic::{artifact, Engine, Stage};
use std::collections::BTreeMap;

const HOP: usize = 240;
const BINS: usize = HOP + 1;

fn state(params: &[(u32, f32)]) -> ParamState {
    ParamState { sections: vec![ParamSection { scope: 0, element: 0, params: params.to_vec() }] }
}

fn unit_effect(name: &str, sub: &str, st: &ParamState, bypass: bool, builtin: Option<&str>) -> Value {
    let mut p = vec![
        ("data", Value::Data(st.encode())),
        ("manufacturer", i(fcc("appl"))),
        ("subtype", i(fcc(sub))),
        ("type", i(fcc("aufx"))),
        ("version", i(0)),
    ];
    if let Some(c) = builtin {
        p.push(("classname", s(c)));
    }
    dict(vec![
        ("aupreset", dict(p)),
        ("bypass", i(bypass as i128)),
        ("displayname", s(name)),
        ("unit", dict(vec![("manufacturer", i(fcc("appl"))), ("subtype", i(fcc(sub))), ("type", i(fcc("aufx")))])),
    ])
}

/// A filter box state: every global and slot present (zeros), one peak.
fn tone_state(gain_db: f32, f0: f32, q: f32) -> ParamState {
    let mut full: BTreeMap<u32, f32> = (0..14 + 10 * 50).map(|id| (id, 0.0)).collect();
    full.insert(5, 10.0);
    full.insert(12, 1.0);
    for (k, v) in [(0u32, 3.0f32), (1, 1.0), (2, gain_db), (3, f0), (4, q), (5, 2.0), (7, 1.0)] {
        full.insert(14 + k, v);
    }
    ParamState { sections: vec![ParamSection { scope: 0, element: 0, params: full.into_iter().collect() }] }
}

fn be(v: &[f32]) -> Value {
    Value::Data(v.iter().flat_map(|x| x.to_be_bytes()).collect())
}

/// A beam file: one beam, `mics` microphones, real weights `w[m]` on
/// every bin.
fn beam_file(mics: usize, w: &[f32]) -> Vec<u8> {
    beam_file_of(mics, w, 1)
}

/// The same file declaring `beams` beams (only beam 0 is written).
fn beam_file_of(mics: usize, w: &[f32], beams: i128) -> Vec<u8> {
    let mut re = Vec::new();
    let mut im = Vec::new();
    for (m, wm) in w.iter().enumerate().take(mics) {
        re.push((format!("Mic{m}"), be(&vec![*wm; BINS])));
        im.push((format!("Mic{m}"), be(&vec![0.0; BINS])));
    }
    let as_dict = |v: Vec<(String, Value)>| {
        let mut d = aurora_speaker_tuning::plist::Dict::new();
        for (k, x) in v {
            d.insert_unique(k, x);
        }
        Value::Dict(d)
    };
    let beam0 = dict(vec![
        ("Azimuth", r(0.0)),
        ("Description", s("Beam0")),
        ("Distance", r(1.0)),
        ("EQSelection", be(&vec![1.0; BINS])),
        ("Elevation", r(90.0)),
        ("ImagCoefficients", as_dict(im)),
        ("NonZeroMics", be(&vec![1.0; mics])),
        ("RealCoefficients", as_dict(re)),
    ]);
    binary::write(&dict(vec![
        ("Beam0", beam0),
        ("SampleRate", i(48_000)),
        ("nBeams", i(beams)),
        ("nCoefficients", i(BINS as i128)),
        ("nMicsUsed", i(mics as i128)),
    ]))
}

/// A suppressor profile file: `mics` profiles of `BINS` powers.
fn sens_file(mics: usize, power: f32, block: f64) -> Vec<u8> {
    let mut kv = vec![("BlockSize", r(block)), ("NumberOfChannels", i(mics as i128)), ("SampleRate", r(48_000.0))];
    let names: Vec<String> = (0..mics).map(|m| format!("NoiseProfile{m}")).collect();
    for n in &names {
        kv.push((n.as_str(), be(&vec![power; block as usize + 1])));
    }
    binary::write(&dict(kv))
}

/// A suppressor preset: every global parameter, made-up values.
fn sens_state(mode: f32) -> ParamState {
    state(&[
        (0, 0.0),
        (1, mode),
        (2, 0.0),
        (3, 8.0),
        (4, 4.0),
        (5, 0.0),
        (6, -10.0),
        (7, 1.2),
        (8, 0.0),
        (9, 1.0),
        (10, 0.3),
        (11, 8.0),
        (12, 4.0),
        (13, 0.0),
    ])
}

/// A beamformer preset in the fixed-beam mode (made-up blend controls).
fn beam_state(fixed: bool) -> ParamState {
    let sel = if fixed { 1.0 } else { 0.0 };
    state(&[
        (0, 0.0),
        (1, 1.0 - sel),
        (2, sel),
        (3, 0.0),
        (4, 0.0),
        (5, 0.0),
        (21, 0.0),
        (22, 0.0),
        (23, 0.0),
        (31, -10.0),
        (32, 900.0),
        (37, 150.0),
        (42, 0.0),
    ])
}

fn graph(extra_box: Option<&str>) -> String {
    let (decl, path) = match extra_box {
        Some(kind) => {
            (format!("box Odd {kind} 1 1\n"), "wire S Odd ([fs] 1 [blockSize])\nwire Odd Eq ([fs] 1 [blockSize])\n")
        }
        None => (String::new(), "wire S Eq ([fs] 1 [blockSize])\n"),
    };
    format!(
        r#"graphName "test_mic"
; synthetic microphone graph
[def blockSize {HOP}]
[def numChansIn 2]
in in
out out
box Pre gain 1 1
box Vol dbgn 1 1
box A fft 1 1
box S fft 1 1
box Rb reblocker 1 1
box Dc (aufx dccb appl) 1 1
box Beam (aufx bmfd appl) 2 4
box D1 dead 1 0
box D2 dead 1 0
box D3 dead 1 0
box Ns (aufx ocns appl) 1 1
box Sens (aufx sens appl) 1 1
box Eq (aufx tmst appl) 1 1
{decl}wire in Dc ([fs] [numChansIn])
wire Dc Rb ([fs] [numChansIn])
wire Rb Sens ([fs] [numChansIn] [blockSize])
wire Sens Pre ([fs] [numChansIn] [blockSize])
wire Pre A ([fs] [numChansIn] [blockSize])
wire A (Beam 0) (freq [fs] [numChansIn] [blockSize])
wire A (Beam 1) (freq [fs] [numChansIn] [blockSize])
wire (Beam 0) Ns (freq [fs] 1 [blockSize])
wire (Beam 1) D1 (freq [fs] 1 [blockSize])
wire (Beam 2) D2 (freq [fs] 1 [blockSize])
wire (Beam 3) D3 (freq [fs] 1 [blockSize])
wire Ns S (freq [fs] 1 [blockSize])
{path}wire Eq Vol ([fs] 1 [blockSize])
wire Vol out ([fs] 1 [blockSize])
param mvol 0
wireGraphParam mvol (Vol 0)
"#
    )
}

fn database() -> Vec<u8> {
    let hw = |g: &str| {
        Value::Array(vec![dict(vec![(
            "Hardware",
            Value::Array(vec![
                dict(vec![
                    ("Path", s(&format!("{AID}/DSP/Graphs/{g}.dspg"))),
                    ("Substitutions", dict(vec![("fs", s("48000"))])),
                    ("Type", s("DSPGraph")),
                ]),
                dict(vec![("Path", s(&format!("{AID}/DSP/Strips/{g}.austrip"))), ("Type", s("AUStrip"))]),
                dict(vec![("Path", s(&format!("{AID}/DSP/Strips/{g}.propstrip"))), ("Type", s("PropertyStrip"))]),
            ]),
        )])])
    };
    let conf = |kind: i128, g: &str| {
        dict(vec![
            (
                "DSPDeviceProperties",
                Value::Array(vec![dict(vec![("Selector", s("cdes")), ("Value", dict(vec![("kind", i(kind))]))])]),
            ),
            ("Input", hw(g)),
        ])
    };
    binary::write(&dict(vec![(
        AID,
        dict(vec![(
            "Built-in Microphone",
            dict(vec![
                ("48k - General", conf(0, "mic_general")),
                ("48k - Movie", conf(0, "mic_general")),
                ("48k - Voice", conf(1, "mic_voice")),
            ]),
        )]),
    )]))
}

struct Fixture {
    graph: String,
    effects: Vec<Value>,
    beam: Vec<u8>,
    sens: Vec<u8>,
    /// Extra property strip boxes and files.
    props: Vec<(String, i128, String)>,
    files: Vec<(String, Vec<u8>)>,
}

impl Fixture {
    fn new() -> Fixture {
        Fixture {
            graph: graph(None),
            effects: vec![
                unit_effect("Dc", "dccb", &state(&[(0, 25.0), (1, 0.0), (2, 0.0)]), false, None),
                unit_effect("Sens", "sens", &sens_state(6.0), false, None),
                unit_effect("Pre", "gain", &state(&[(0, 2.0), (1, 0.0)]), false, Some("gain")),
                unit_effect("Beam", "bmfd", &beam_state(true), false, None),
                unit_effect("Ns", "ocns", &state(&[(0, -6.0)]), true, None),
                unit_effect("Eq", "tmst", &tone_state(-3.0, 1000.0, 1.0), false, None),
                unit_effect("Vol", "dbgn", &state(&[(0, 0.0), (1, 0.0)]), false, Some("dbgain")),
            ],
            beam: beam_file(2, &[0.5, 0.5]),
            // no noise: the suppressor passes everything
            sens: sens_file(2, 0.0, HOP as f64),
            props: Vec::new(),
            files: Vec::new(),
        }
    }

    fn files(&self) -> BTreeMap<String, Vec<u8>> {
        let mut f = BTreeMap::new();
        f.insert("DeviceDSPDatabase.plist".to_string(), database());
        f.insert(format!("{AID}/DSP/Graphs/mic_general.dspg"), self.graph.clone().into_bytes());
        f.insert(
            format!("{AID}/DSP/Strips/mic_general.austrip"),
            binary::write(&dict(vec![(
                "strips",
                Value::Array(vec![dict(vec![("effects", Value::Array(self.effects.clone()))])]),
            )])),
        );
        let prop = |name: &str, number: i128, file: &str| {
            dict(vec![
                ("Name", s(name)),
                (
                    "Properties",
                    Value::Array(vec![dict(vec![
                        ("Element", i(0)),
                        ("Number", i(number)),
                        ("Path", s(&format!("/System/Library/Audio/Tunings/{AID}/DSP/Strips/{file}"))),
                        ("Scope", i(0)),
                    ])]),
                ),
            ])
        };
        f.insert(
            format!("{AID}/DSP/Strips/mic_general.propstrip"),
            binary::write(&dict(vec![(
                "Boxes",
                Value::Array(
                    [prop("Beam", 4630, "mic_beam.plist"), prop("Sens", 1000, "mic_sens.plist")]
                        .into_iter()
                        .chain(self.props.iter().map(|(b, n, f)| prop(b, *n, f)))
                        .collect(),
                ),
            )])),
        );
        f.insert(format!("{AID}/DSP/Strips/mic_beam.plist"), self.beam.clone());
        f.insert(format!("{AID}/DSP/Strips/mic_sens.plist"), self.sens.clone());
        for (n, d) in &self.files {
            f.insert(format!("{AID}/DSP/Strips/{n}"), d.clone());
        }
        f
    }

    /// Read in place (unverified), as a development tree.
    fn tree(&self, name: &str) -> Bundle {
        let root = common::scratch(name);
        for (p, d) in self.files() {
            let full = root.join(&p);
            std::fs::create_dir_all(full.parent().unwrap()).unwrap();
            std::fs::write(full, d).unwrap();
        }
        Bundle::from_tunings_root(&root, ACOUSTIC_ID).unwrap()
    }

    /// An installer bundle collected on `board` / `unit`.
    fn installed(&self, name: &str, board: &str, unit: &str) -> Bundle {
        let dir = common::scratch(name);
        let mut files = self.files();
        files.insert(format!("Config/{AID}.plist"), binary::write(&common::device_config(-40.0)));
        let m = common::manifest_json_ident(&files, "27A000", None, Some(board), Some(unit));
        common::write_dir(&dir, &files, &m);
        Bundle::from_dir(&dir).unwrap()
    }
}

fn partial() -> mic::Options {
    mic::Options { allow_partial: true, ..Default::default() }
}

/// `beam_state(true)` without the controls in `drop`.
fn beam_state_without(drop: &[u32]) -> ParamState {
    let mut st = beam_state(true);
    st.sections[0].params.retain(|(id, _)| !drop.contains(id));
    st
}

#[test]
fn an_older_beam_preset_without_the_later_controls_is_the_fixed_beam() {
    let base =
        mic::compile(&Fixture::new().tree("mic-beam-later"), &mic::Options::default(), &mut Diagnostics::default())
            .unwrap();
    assert!(!base.refused(), "{:?}", base.report.refusals);
    let mut f = Fixture::new();
    f.effects[3] = unit_effect("Beam", "bmfd", &beam_state_without(&[42, 43]), false, None);
    let c = mic::compile(&f.tree("mic-beam-older"), &mic::Options::default(), &mut Diagnostics::default()).unwrap();
    assert!(!c.refused(), "{:?}", c.report.refusals);
    assert_eq!(c.params.unwrap(), base.params.unwrap());
}

#[test]
fn automatic_selection_without_the_later_controls_refuses() {
    // the defaults are characterised for the fixed-beam state only
    for drop in [42u32, 43] {
        let mut st = auto_beam_state(&[]);
        st.sections[0].params.retain(|(id, _)| *id != drop);
        let mut f = Fixture::new();
        f.effects[3] = unit_effect("Beam", "bmfd", &st, false, None);
        let c =
            mic::compile(&f.tree(&format!("mic-beam-auto-no{drop}")), &partial(), &mut Diagnostics::default()).unwrap();
        assert!(
            c.refused() && c.report.refusals.iter().any(|r| r.contains(&format!("control {drop} missing"))),
            "{drop}: {:?}",
            c.report.refusals
        );
    }
}

#[test]
fn a_beam_preset_missing_another_control_refuses() {
    let mut f = Fixture::new();
    f.effects[3] = unit_effect("Beam", "bmfd", &beam_state_without(&[21]), false, None);
    let c = mic::compile(&f.tree("mic-beam-missing"), &partial(), &mut Diagnostics::default()).unwrap();
    assert!(
        c.refused() && c.report.refusals.iter().any(|r| r.contains("control 21 missing")),
        "{:?}",
        c.report.refusals
    );
}

/// [`beam_file`] at `bins` bins (the trackpad block needs block 480).
fn beam_file_n(mics: usize, w: &[f32], bins: usize) -> Vec<u8> {
    let mut re = Vec::new();
    let mut im = Vec::new();
    for (m, wm) in w.iter().enumerate().take(mics) {
        re.push((format!("Mic{m}"), be(&vec![*wm; bins])));
        im.push((format!("Mic{m}"), be(&vec![0.0; bins])));
    }
    let as_dict = |v: Vec<(String, Value)>| {
        let mut d = aurora_speaker_tuning::plist::Dict::new();
        for (k, x) in v {
            d.insert_unique(k, x);
        }
        Value::Dict(d)
    };
    let beam0 = dict(vec![
        ("Azimuth", r(0.0)),
        ("Description", s("Beam0")),
        ("Distance", r(1.0)),
        ("EQSelection", be(&vec![1.0; bins])),
        ("Elevation", r(90.0)),
        ("ImagCoefficients", as_dict(im)),
        ("NonZeroMics", be(&vec![1.0; mics])),
        ("RealCoefficients", as_dict(re)),
    ]);
    binary::write(&dict(vec![
        ("Beam0", beam0),
        ("SampleRate", i(48_000)),
        ("nBeams", i(1)),
        ("nCoefficients", i(bins as i128)),
        ("nMicsUsed", i(mics as i128)),
    ]))
}

/// The base graph with the suppressor and pre-gain moved after the analysis
/// (`freq_sens`) and/or a trackpad block after the synthesis (`trackpad`).
fn neo_graph(freq_sens: bool, trackpad: bool) -> String {
    // the trackpad block is characterised at block 480 only
    let mut g = graph(None).replace(&format!("[def blockSize {HOP}]"), "[def blockSize 480]");
    if freq_sens {
        let time = "wire Rb Sens ([fs] [numChansIn] [blockSize])\nwire Sens Pre ([fs] [numChansIn] [blockSize])\n\
                    wire Pre A ([fs] [numChansIn] [blockSize])\nwire A (Beam 0) (freq [fs] [numChansIn] [blockSize])\n\
                    wire A (Beam 1) (freq [fs] [numChansIn] [blockSize])\n";
        assert!(g.contains(time));
        g = g.replace(
            time,
            "wire Rb A ([fs] [numChansIn] [blockSize])\nwire A Sens (freq [fs] [numChansIn] [blockSize])\n\
             wire Sens Pre (freq [fs] [numChansIn] [blockSize])\nwire Pre (Beam 0) (freq [fs] [numChansIn] [blockSize])\n\
             wire Pre (Beam 1) (freq [fs] [numChansIn] [blockSize])\n",
        );
    }
    if trackpad {
        let path = "wire S Eq ([fs] 1 [blockSize])\n";
        assert!(g.contains(path));
        g = g.replace(
            path,
            "box Tp (aufx nnet appl) 1 1\nbox Td delay 1 1\nbox Tn adif 2 1\nbox Ta dbgn 1 1\nbox Tm asum 2 1\n\
             wire S Tp ([fs] 1 [blockSize])\nwire S Td ([fs] 1 [blockSize])\nwire Td (Tn 0) ([fs] 1 [blockSize])\n\
             wire Tp (Tn 1) ([fs] 1 [blockSize])\nwire Tn Ta ([fs] 1 [blockSize])\nwire Tp (Tm 0) ([fs] 1 [blockSize])\n\
             wire Ta (Tm 1) ([fs] 1 [blockSize])\nwire Tm Eq ([fs] 1 [blockSize])\nwireParam (Tp 14 0 0) (Td 0 0 0)\n",
        );
    }
    g
}

fn neo_fixture(freq_sens: bool, trackpad: bool, unit_bypassed: bool) -> Fixture {
    let mut f = Fixture::new();
    f.graph = neo_graph(freq_sens, trackpad);
    f.sens = sens_file(2, 0.0, 480.0);
    f.beam = beam_file_n(2, &[0.5, 0.5], 481);
    if trackpad {
        f.effects.push(unit_effect("Tp", "nnet", &state(&[(0, 0.0)]), unit_bypassed, None));
    }
    f
}

/// The compiled parameters of `f`, which must compile whole.
fn neo_params(f: &Fixture, name: &str) -> sgv2_core::mic::Params {
    let c = mic::compile(&f.tree(name), &mic::Options::default(), &mut Diagnostics::default()).unwrap();
    assert!(!c.refused(), "{name}: {:?}", c.report.refusals);
    let p = c.params.unwrap();
    assert_eq!(p.latency(), c.report.latency_frames);
    p
}

/// `p` with every suppressor moved onto the analysis spectra.
fn freq_placed(mut p: sgv2_core::mic::Params) -> sgv2_core::mic::Params {
    for st in &mut p.pre {
        if let Stage::Sens(s) = st {
            *st = Stage::SensFreq(s.clone());
        }
    }
    p
}

#[test]
fn a_frequency_placed_suppressor_with_a_bypassed_trackpad_block_runs_on_the_spectra_then_a_delay() {
    let base = neo_params(&neo_fixture(false, false, true), "mic-neo-base");
    let c = mic::compile(
        &neo_fixture(true, true, true).tree("mic-neo"),
        &mic::Options::default(),
        &mut Diagnostics::default(),
    )
    .unwrap();
    assert!(!c.refused(), "{:?}", c.report.refusals);
    let st: Vec<(&str, &Status)> = c.report.stages.iter().map(|s| (s.name.as_str(), &s.status)).collect();
    for n in ["Tp", "Td", "Tn", "Ta", "Tm"] {
        assert!(st.contains(&(n, &Status::Exact)), "{st:?}");
    }
    // the time-domain graph's stages with the suppressor on the spectra and
    // the trackpad block's delay after the synthesis: the same latency as
    // the time-domain graph without the block (the unit's timing)
    let mut want = freq_placed(base.clone());
    want.post.insert(0, Stage::Delay { frames: 480 });
    let p = c.params.unwrap();
    assert_eq!(p, want);
    assert_eq!(p.latency(), base.latency());
}

#[test]
fn a_trackpad_block_alone_is_one_block_of_delay() {
    let base = neo_params(&neo_fixture(false, false, true), "mic-neo-tp-alone-base");
    let p = neo_params(&neo_fixture(false, true, true), "mic-neo-tp-alone");
    let mut want = base.clone();
    want.post.insert(0, Stage::Delay { frames: 480 });
    assert_eq!(p, want);
    assert_eq!(p.latency(), base.latency() + 480);
}

#[test]
fn a_frequency_placed_suppressor_without_a_trackpad_block_adds_no_latency() {
    let base = neo_params(&neo_fixture(false, false, true), "mic-neo-sens-alone-base");
    let c = mic::compile(
        &neo_fixture(true, false, true).tree("mic-neo-sens-alone"),
        &mic::Options::default(),
        &mut Diagnostics::default(),
    )
    .unwrap();
    assert!(!c.refused(), "{:?}", c.report.refusals);
    assert!(!c.report.notes.iter().any(|n| n.contains("one block later")), "{:?}", c.report.notes);
    assert_eq!(c.params.unwrap(), freq_placed(base));
    // the serialized latency is the transform's alone, as with the suppressor
    // switched off in the strip (the unit's timing)
    let unit = common::test_unit();
    let m = Machine::with_unit("j999", &unit).unwrap();
    let latency = |f: &Fixture, name: &str| {
        let (blob, report) = mic::compile_blob(
            &f.installed(name, "j999", &unit),
            &m,
            &mic::Options::default(),
            false,
            &mut Diagnostics::default(),
        )
        .unwrap();
        let (h, p) = artifact::decode(&blob.expect("a blob")).unwrap();
        assert_eq!(h.latency as usize, report.latency_frames);
        assert_eq!(p.latency(), report.latency_frames);
        h.latency as usize
    };
    let live = latency(&neo_fixture(true, false, true), "mic-neo-sens-alone-blob");
    let mut off = neo_fixture(true, false, true);
    off.effects[1] = unit_effect("Sens", "sens", &sens_state(6.0), true, None);
    let bypassed = latency(&off, "mic-neo-sens-off-blob");
    assert_eq!(live, bypassed);
    assert_eq!(live, 959);
}

/// Compile `f` with the graph text changed by `edit` and expect a refusal mentioning `why`.
fn neo_mutation_refuses(name: &str, edit: impl Fn(&str) -> String, why: &str) {
    let mut f = neo_fixture(true, true, true);
    let g = edit(&f.graph);
    assert_ne!(g, f.graph, "{name}: the edit changed nothing");
    f.graph = g;
    // fails closed either way: a refusal, or an error before the walk
    match mic::compile(&f.tree(name), &mic::Options::default(), &mut Diagnostics::default()) {
        Ok(c) => {
            assert!(c.refused() && c.report.refusals.iter().any(|r| r.contains(why)), "{name}: {:?}", c.report.refusals)
        }
        Err(e) => assert!(e.to_string().contains(why), "{name}: {e}"),
    }
}

#[test]
fn a_trackpad_block_with_another_latency_parameter_refuses() {
    neo_mutation_refuses(
        "mic-neo-tp-param",
        |g| g.replace("wireParam (Tp 14 0 0) (Td 0 0 0)", "wireParam (Tp 13 0 0) (Td 0 0 0)"),
        "parameter link from Tp",
    );
}

#[test]
fn a_trackpad_block_with_swapped_difference_ports_refuses() {
    neo_mutation_refuses(
        "mic-neo-tp-port",
        |g| {
            g.replace("wire Td (Tn 0)", "wire Td (Tn X)")
                .replace("wire Tp (Tn 1)", "wire Tp (Tn 0)")
                .replace("wire Td (Tn X)", "wire Td (Tn 1)")
        },
        "differ",
    );
}

#[test]
fn a_trackpad_block_with_another_writer_into_the_delay_refuses() {
    neo_mutation_refuses(
        "mic-neo-tp-writer",
        |g| g.replace("wireGraphParam mvol (Vol 0)\n", "wireGraphParam mvol (Vol 0)\nwireGraphParam mvol (Td 0)\n"),
        "writes into the block",
    );
}

#[test]
fn a_frequency_placed_suppressor_in_processing_bypass_refuses() {
    let mut f = neo_fixture(true, false, true);
    let mut st = sens_state(6.0);
    st.sections[0].params[0] = (0, 1.0);
    f.effects[1] = unit_effect("Sens", "sens", &st, false, None);
    let c = mic::compile(&f.tree("mic-neo-sens-id0"), &mic::Options::default(), &mut Diagnostics::default()).unwrap();
    assert!(
        c.refused() && c.report.refusals.iter().any(|r| r.contains("processing bypass")),
        "{:?}",
        c.report.refusals
    );
}

#[test]
fn two_frequency_placed_suppressors_run_in_series_on_the_spectra() {
    let mut f = neo_fixture(true, true, true);
    f.graph = f
        .graph
        .replace("box Sens (aufx sens appl) 1 1\n", "box Sens (aufx sens appl) 1 1\nbox Sens2 (aufx sens appl) 1 1\n")
        .replace(
            "wire Sens Pre (freq [fs] [numChansIn] [blockSize])",
            "wire Sens Sens2 (freq [fs] [numChansIn] [blockSize])\nwire Sens2 Pre (freq [fs] [numChansIn] [blockSize])",
        );
    f.effects.push(unit_effect("Sens2", "sens", &sens_state(6.0), false, None));
    f.props.push(("Sens2".into(), 1000, "mic_sens.plist".into()));
    let one = neo_params(&neo_fixture(true, true, true), "mic-neo-one-sens");
    let p = neo_params(&f, "mic-neo-two-sens");
    let kinds: Vec<_> = p.pre.iter().map(core::mem::discriminant).collect();
    let sf = one.pre.iter().position(|s| matches!(s, Stage::SensFreq(_))).unwrap();
    assert!(matches!(p.pre[sf], Stage::SensFreq(_)) && matches!(p.pre[sf + 1], Stage::SensFreq(_)), "{kinds:?}");
    assert_eq!(p.latency(), one.latency());
}

#[test]
fn a_trackpad_block_with_a_live_neural_unit_refuses() {
    let c = mic::compile(
        &neo_fixture(true, true, false).tree("mic-neo-tp-live"),
        &mic::Options::default(),
        &mut Diagnostics::default(),
    )
    .unwrap();
    assert!(
        c.refused() && c.report.refusals.iter().any(|r| r.contains("only a bypassed neural unit")),
        "{:?}",
        c.report.refusals
    );
}

#[test]
fn compiles_the_synthetic_chain_with_every_stage_reported() {
    let b = Fixture::new().tree("mic-compile");
    let mut d = Diagnostics::default();
    // every stage is carried: the default compile takes it
    let c = mic::compile(&b, &mic::Options::default(), &mut d).unwrap();
    assert!(c.report.refusals.is_empty(), "{:?}", c.report.refusals);
    let st: Vec<(&str, &Status)> = c.report.stages.iter().map(|s| (s.name.as_str(), &s.status)).collect();
    assert_eq!(
        st,
        vec![
            ("Dc", &Status::Approximate),
            ("Rb", &Status::Structural),
            ("Sens", &Status::Approximate),
            ("Pre", &Status::Exact),
            ("A", &Status::Exact),
            ("Beam", &Status::Exact),
            ("Ns", &Status::Bypassed),
            ("S", &Status::Exact),
            ("Eq", &Status::Exact),
            ("Vol", &Status::Exact),
        ]
    );
    assert_eq!(c.report.configuration.as_deref(), Some("48k - General"));
    assert!(!c.report.partial);
    assert!(!c.refused());
    let p = c.params.unwrap();
    assert_eq!((p.mics, p.stft.hop, p.stft.size, p.beam.bins), (2, HOP, 2 * HOP, BINS));
    assert!(!p.partial);
    assert_eq!(p.stft.window, sgv2_core::mic::Window::Quadrant);
    // the suppressor: the global parameters, a hop of latency
    let Stage::Sens(sp) = &p.pre[1] else { panic!("{:?}", p.pre[1]) };
    assert_eq!((sp.mics, sp.hop, sp.min_len, sp.aggressive), (2, HOP, 4, false));
    assert_eq!((sp.signal_ms, sp.gain_ms, sp.floor_db, sp.multiplier), (8.0, 4.0, -10.0, 1.2f32 as f64));
    assert_eq!(c.report.latency_frames, 2 * HOP - 1 + HOP);
    // the gain builtin's parameter 0 is a linear factor: 2.0 = +6.02 dB
    match p.pre[2] {
        Stage::Gain { db } => assert!((db - 20.0 * 2f64.log10()).abs() < 1e-9),
        ref o => panic!("{o:?}"),
    }
    // every approximate stage on the report carries what it still depends on
    assert!(c.report.stages.iter().find(|s| s.name == "Sens").unwrap().todo.iter().any(|t| t.contains("artifact")));
    assert!(c.report.stages.iter().filter(|s| s.status == Status::Exact).all(|s| s.todo.is_empty()));
}

#[test]
fn the_compiled_chain_renders_the_stated_laws() {
    let b = Fixture::new().tree("mic-render");
    let p = mic::compile(&b, &mic::Options::default(), &mut Diagnostics::default()).unwrap().params.unwrap();
    let mut e = Engine::new(p).unwrap();
    // the same 1 kHz tone on both microphones: the beam averages them,
    // the gain doubles, the peak cuts 3 dB at its centre, the DC blocker
    // passes it
    let n = 48_000;
    let x: Vec<f32> =
        (0..n).map(|k| 0.1 * (2.0 * std::f64::consts::PI * 1000.0 * k as f64 / 48_000.0).sin() as f32).collect();
    let mut y = vec![0.0f32; n];
    for at in (0..n).step_by(128) {
        e.process(&[&x[at..at + 128], &x[at..at + 128]], &mut y[at..at + 128], 128);
    }
    // amplitude from the rms over whole periods (48 frames each)
    let tail = &y[24_000..24_000 + 48 * 400];
    let amp = (tail.iter().map(|v| f64::from(*v).powi(2)).sum::<f64>() / tail.len() as f64).sqrt() * 2f64.sqrt();
    let fs = 48_000.0;
    let eq = sgv2_core::voicing::tone::peak(-3.0, 1000.0, 1.0, fs).magnitude(1000.0, fs);
    let dc = sgv2_core::voicing::tone::butterworth(true, 2, 25.0, fs).sections[0].magnitude(1000.0, fs);
    let want = 0.1 * 2.0 * eq * dc;
    assert!((amp / want - 1.0).abs() < 1e-3, "amplitude {amp} want {want}");
    assert!((eq - 10f64.powf(-3.0 / 20.0)).abs() < 0.01);
}

#[test]
fn default_compile_refuses_uncharacterised_stages() {
    // the noise suppressor not bypassed: uncharacterised
    let mut f = Fixture::new();
    f.effects[4] = unit_effect("Ns", "ocns", &state(&[(0, -6.0)]), false, None);
    let b = f.tree("mic-refuse-default");
    let c = mic::compile(&b, &mic::Options::default(), &mut Diagnostics::default()).unwrap();
    assert!(c.refused());
    assert!(c.report.refusals.iter().any(|r| r.contains("Ns")));
    // a partial compile carries it as identity and flags the chain
    let c = mic::compile(&b, &partial(), &mut Diagnostics::default()).unwrap();
    assert!(!c.refused(), "{:?}", c.report.refusals);
    assert!(c.report.partial && c.params.unwrap().partial);
    let (blob, _) = mic::compile_blob(
        &b,
        &Machine::new("j999").unwrap(),
        &mic::Options::default(),
        true,
        &mut Diagnostics::default(),
    )
    .unwrap();
    assert!(blob.is_none());
}

#[test]
fn an_unknown_box_refuses_even_a_partial_compile() {
    let mut f = Fixture::new();
    f.graph = graph(Some("(aufx zzzz appl)"));
    let b = f.tree("mic-refuse-unknown");
    let c = mic::compile(&b, &partial(), &mut Diagnostics::default()).unwrap();
    assert!(c.refused());
    assert!(c.report.stages.iter().any(|s| s.name == "Odd" && s.status == Status::Refused));
}

#[test]
fn a_bypassed_unknown_box_is_honoured() {
    let mut f = Fixture::new();
    f.graph = graph(Some("(aufx zzzz appl)"));
    f.effects.push(unit_effect("Odd", "zzzz", &state(&[(0, 1.0)]), true, None));
    let b = f.tree("mic-bypassed");
    let c = mic::compile(&b, &partial(), &mut Diagnostics::default()).unwrap();
    assert!(!c.refused(), "{:?}", c.report.refusals);
    assert!(c.report.stages.iter().any(|s| s.name == "Odd" && s.status == Status::Bypassed));
}

#[test]
fn a_beam_file_for_other_microphones_refuses() {
    let mut f = Fixture::new();
    f.beam = beam_file(3, &[0.3, 0.3, 0.3]);
    let b = f.tree("mic-beam-mismatch");
    let c = mic::compile(&b, &partial(), &mut Diagnostics::default()).unwrap();
    assert!(c.refused());
    assert!(c.report.refusals.iter().any(|r| r.contains("microphones")));
}

#[test]
fn the_blob_is_bound_to_the_board_and_unit() {
    let f = Fixture::new();
    let unit = common::test_unit();
    let b = f.installed("mic-bind", "j999", &unit);
    let m = Machine::with_unit("j999", &unit).unwrap();
    let (blob, report) = mic::compile_blob(&b, &m, &partial(), false, &mut Diagnostics::default()).unwrap();
    let blob = blob.expect("a blob");
    let (h, p) = artifact::decode(&blob).unwrap();
    assert_eq!(h.binding.machine(), Some("j999"));
    assert_eq!(h.binding.acoustic_id, ACOUSTIC_ID);
    assert!(h.binding.unit_bound());
    assert_eq!(h.flags & artifact::FLAG_PARTIAL, 0);
    assert_eq!(h.version, artifact::VERSION);
    assert_eq!(h.latency as usize, report.latency_frames);
    assert_eq!(p.mics, 2);
    // another board, another unit: no blob
    assert!(
        mic::compile_blob(&b, &Machine::new("j998").unwrap(), &partial(), false, &mut Diagnostics::default()).is_err()
    );
    let other = Machine::with_unit("j999", &common::other_unit()).unwrap();
    assert!(mic::compile_blob(&b, &other, &partial(), false, &mut Diagnostics::default()).is_err());
    // an unknown unit compiles, unbound
    let (blob, _) =
        mic::compile_blob(&b, &Machine::new("j999").unwrap(), &partial(), false, &mut Diagnostics::default()).unwrap();
    assert!(!artifact::decode(&blob.unwrap()).unwrap().0.binding.unit_bound());
    // an unverified tree only in development
    let t = f.tree("mic-bind-tree");
    assert!(mic::compile_blob(&t, &m, &partial(), false, &mut Diagnostics::default()).is_err());
}

#[test]
fn nested_graphs_flatten_with_their_parameter_logic() {
    // three channels: a filter box on all, then channel 2 replaced by the
    // sum of channel 2 and a gain-scaled copy of channel 0; the gain comes
    // from parameter logic driven by the parent's parameter
    let text = r#"graphName Nest
[def n 3]
box Eq (aufx tmst appl) 1 1
box Sp split 1 3
box Jn join 3 1
box Up dbgn 1 1
box Mix asum 2 1
box Neg parameter_logical_not 0 0
box Scale parameter_multiply 0 0
in in
out out
wire in Eq ([sampleRate] [n] [blockSize])
wire Eq Sp ([sampleRate] [n] [blockSize])
wire (Sp 0) (Jn 0) ([sampleRate] 1 [blockSize])
wire (Sp 0) Up ([sampleRate] 1 [blockSize])
wire (Sp 1) (Jn 1) ([sampleRate] 1 [blockSize])
wire (Sp 2) (Mix 0) ([sampleRate] 1 [blockSize])
wire Up (Mix 1) ([sampleRate] 1 [blockSize])
wire Mix (Jn 2) ([sampleRate] 1 [blockSize])
wire Jn out ([sampleRate] [n] [blockSize])
param flag 0 in
param step -12 in
wireGraphParam flag (Neg 0 input 0)
wireGraphParam step (Scale 0 input 1)
wireParam (Neg 0 output 0) (Scale 0 input 0) true
wireParam (Scale 0 output 0) (Up 0) true
"#;
    let (text, _) = mic::prepare_graph(text);
    let g = aurora_speaker_tuning::dspg::parse(&text, &BTreeMap::new(), "nest").unwrap();
    assert_eq!(g.name.as_deref(), Some("Nest"));
    let strip_v = dict(vec![(
        "strips",
        Value::Array(vec![dict(vec![(
            "effects",
            Value::Array(vec![
                unit_effect("Eq", "tmst", &tone_state(-6.0, 2000.0, 2.0), false, None),
                unit_effect("Up", "dbgn", &state(&[(0, 0.0), (1, 0.0)]), false, Some("dbgain")),
            ]),
        )])]),
    )]);
    let strip = aurora_speaker_tuning::strip::AuStrip::parse(&binary::write(&strip_v), "nest strip").unwrap();
    let mut notes = Vec::new();
    let mut dropped = Vec::new();
    let parent: BTreeMap<String, f64> = [("flag".to_string(), 0.0)].into();
    let nest = mic::Nest {
        graph: &g,
        strip: &strip,
        props: None,
        parent_params: &parent,
        width: 3,
        fs: 48_000.0,
        dev_drop_tone_types: 0,
    };
    let spec = mic::nested(&nest, &mut notes, &mut dropped).unwrap();
    use sgv2_core::voicing::chain::{Chain, Kind, Source};
    assert_eq!(spec.program_channels, 3);
    assert_eq!(spec.nodes.len(), 3, "{:?}", spec.nodes.iter().map(|n| &n.kind).collect::<Vec<_>>());
    assert!(matches!(spec.nodes[0].kind, Kind::Tone(_)));
    // not(0) * -12 = -12 dB on the copy of channel 0
    let Kind::Tone(t) = &spec.nodes[1].kind else { panic!() };
    assert!((t.channels[0].gain - 10f64.powf(-12.0 / 20.0)).abs() < 1e-12);
    assert_eq!(spec.nodes[1].inputs, vec![Source::Node(0, 0)]);
    assert!(matches!(spec.nodes[2].kind, Kind::Sum(1)));
    assert_eq!(spec.outputs, vec![Source::Node(0, 0), Source::Node(0, 1), Source::Node(2, 0)]);
    // and it runs
    let mut c = Chain::new(spec, 48_000.0, 64).unwrap();
    let x = [vec![1.0f32; 64], vec![0.0; 64], vec![0.0; 64]];
    let mut y = [vec![0.0f32; 64], vec![0.0; 64], vec![0.0; 64]];
    let ins: Vec<&[f32]> = x.iter().map(|v| v.as_slice()).collect();
    let mut outs: Vec<&mut [f32]> = y.iter_mut().map(|v| v.as_mut_slice()).collect();
    c.process(&ins, &mut outs, 64);
    assert!(y[1].iter().all(|v| *v == 0.0));
    assert!((y[2][63] / y[0][63] - 10f32.powf(-12.0 / 20.0)).abs() < 1e-4);
}

/// The synthetic graph in the older dialect: `set` settings, quoted node
/// names and parenthesised endpoints.
fn older_dialect(g: &str) -> String {
    let names: Vec<String> = g
        .lines()
        .filter_map(|l| {
            let t: Vec<&str> = l.split_whitespace().collect();
            matches!(t.first(), Some(&("box" | "in" | "out"))).then(|| t[1].to_string())
        })
        .collect();
    let mut out = String::new();
    for line in g.lines() {
        let kw = line.split_whitespace().next().unwrap_or("");
        if matches!(kw, "box" | "in" | "out" | "wire") {
            let toks: Vec<String> = line
                .split_whitespace()
                .map(|t| {
                    let core = t.trim_matches(|c| c == '(' || c == ')');
                    if names.iter().any(|n| n == core) && t != kw {
                        t.replace(core, &format!("\"{core}\""))
                    } else {
                        t.to_string()
                    }
                })
                .collect();
            out.push_str(&toks.join(" "));
        } else {
            out.push_str(line);
        }
        out.push('\n');
        if kw == "graphName" {
            out.push_str("set sliceDuration 1024 48000\nset performADryRun 0\n");
        }
    }
    out
}

#[test]
fn an_older_dialect_graph_compiles_to_the_same_engine() {
    let base = Fixture::new();
    let mut old = Fixture::new();
    old.graph = older_dialect(&base.graph);
    assert!(old.graph.contains("box \"Beam\" (aufx bmfd appl) 2 4"), "{}", old.graph);
    assert!(old.graph.contains("wire (\"Beam\" 0) \"Ns\""), "{}", old.graph);
    let a = mic::compile(&base.tree("mic-dialect-new"), &mic::Options::default(), &mut Diagnostics::default()).unwrap();
    let b = mic::compile(&old.tree("mic-dialect-old"), &mic::Options::default(), &mut Diagnostics::default()).unwrap();
    assert!(!b.refused(), "{:?}", b.report.refusals);
    assert_eq!(b.params.unwrap(), a.params.unwrap());
}

#[test]
fn older_dialect_settings_are_comments_and_only_identifiers_are_unquoted() {
    let text = "graphName old\nset sliceDuration 1024 48000\nin \"in\"\nout \"out\"\nbox \"N\" (aufx dspg appl) 1 1\nbox \"odd name\" gain 1 1\nwire ( \"in\" 0 ) ( \"N\" 0 ) ( 48000 1 1 )\n";
    let (prepared, _) = mic::prepare_graph(text);
    let lines: Vec<&str> = prepared.lines().collect();
    assert_eq!(lines.len(), 7, "line numbers hold");
    assert_eq!(lines[1], "; set sliceDuration 1024 48000");
    assert_eq!(lines[2], "in in");
    assert_eq!(lines[4], "box N (aufx dspg appl) 1 1");
    assert_eq!(lines[5], "box \"odd name\" gain 1 1");
    assert_eq!(lines[6], "wire ( in 0 ) ( N 0 ) ( 48000 1 1 )");
}

#[test]
fn named_parameter_links_and_unquoted_names_are_prepared_for_the_reader() {
    let text = "graphName plain\nin in\nout out\nbox N (aufx dspg appl) 1 1\nwire in N (48000 1)\nwire N out (48000 1)\nparam gmco 0 in\nwireGraphParam gmco (N gmco) ; by name\n";
    let (prepared, links) = mic::prepare_graph(text);
    assert_eq!(links, vec![mic::NamedLink { param: "gmco".into(), node: "N".into(), code: "gmco".into() }]);
    let g = aurora_speaker_tuning::dspg::parse(&prepared, &BTreeMap::new(), "t").unwrap();
    assert_eq!(g.name.as_deref(), Some("plain"));
    assert!(g.param_links.is_empty());
    // numeric links are left to the reader
    let (prepared, links) = mic::prepare_graph(&text.replace("(N gmco)", "(N 3)"));
    assert!(links.is_empty());
    assert_eq!(aurora_speaker_tuning::dspg::parse(&prepared, &BTreeMap::new(), "t").unwrap().param_links.len(), 1);
}

#[test]
fn notch_slots_are_carried_ahead_of_the_filter_box() {
    let mut f = Fixture::new();
    let mut st = tone_state(-3.0, 1000.0, 1.0);
    // slot 1: a running notch at 9 kHz, quality 4, on channel 0
    let g = &mut st.sections[0].params;
    for (k, v) in [(0u32, 3.0f32), (1, 6.0), (2, 0.0), (3, 9000.0), (4, 4.0), (5, 2.0), (7, 1.0)] {
        let id = 24 + k;
        g.retain(|(i, _)| *i != id);
        g.push((id, v));
    }
    f.effects[5] = unit_effect("Eq", "tmst", &st, false, None);
    let b = f.tree("mic-notch");
    let c = mic::compile(&b, &partial(), &mut Diagnostics::default()).unwrap();
    assert!(!c.refused(), "{:?}", c.report.refusals);
    let p = c.params.unwrap();
    let Stage::Graph(spec) = &p.post[0] else { panic!("{:?}", p.post) };
    use sgv2_core::voicing::chain::Kind;
    assert_eq!(spec.nodes.len(), 2);
    let Kind::Tone(n) = &spec.nodes[0].kind else { panic!() };
    assert_eq!(n.channels[0].sections(), &[mic::notch(9000.0, 4.0, 48_000.0)]);
    let s0 = mic::notch(9000.0, 4.0, 48_000.0);
    assert!(s0.magnitude(9000.0, 48_000.0) < 1e-9 && (s0.magnitude(100.0, 48_000.0) - 1.0).abs() < 1e-4);
    // a notch with a gain is not characterised
    let g = &mut st.sections[0].params;
    g.retain(|(i, _)| *i != 26);
    g.push((26, 2.0));
    f.effects[5] = unit_effect("Eq", "tmst", &st, false, None);
    let c = mic::compile(&f.tree("mic-notch-gain"), &partial(), &mut Diagnostics::default()).unwrap();
    assert!(c.refused());
}

#[test]
fn suppressor_modes_and_profiles_that_do_not_fit_refuse() {
    // another processing mode
    let mut f = Fixture::new();
    f.effects[1] = unit_effect("Sens", "sens", &sens_state(3.0), false, None);
    let c = mic::compile(&f.tree("mic-sens-mode"), &partial(), &mut Diagnostics::default()).unwrap();
    assert!(c.refused());
    assert!(c.report.refusals.iter().any(|r| r.contains("processing mode")), "{:?}", c.report.refusals);
    // a profile for another block size or microphone count
    for (name, file) in [("mic-sens-block", sens_file(2, 0.0, 480.0)), ("mic-sens-mics", sens_file(3, 0.0, HOP as f64))]
    {
        let mut f = Fixture::new();
        f.sens = file;
        let c = mic::compile(&f.tree(name), &partial(), &mut Diagnostics::default()).unwrap();
        assert!(c.refused(), "{name}");
        assert!(c.report.stages.iter().any(|s| s.name == "Sens" && s.status == Status::Refused));
    }
}

#[test]
fn a_beamformer_outside_the_fixed_beam_mode_refuses() {
    let mut f = Fixture::new();
    f.effects[3] = unit_effect("Beam", "bmfd", &beam_state(false), false, None);
    let c = mic::compile(&f.tree("mic-beam-mode"), &partial(), &mut Diagnostics::default()).unwrap();
    assert!(c.refused());
    assert!(c.report.refusals.iter().any(|r| r.contains("fixed-beam mode")), "{:?}", c.report.refusals);
}

/// A beamformer preset selecting automatically over beam 0 alone, with
/// `change` on top (made-up blend controls).
fn auto_beam_state(change: &[(u32, f32)]) -> ParamState {
    let mut v = vec![
        (0, 0.0),
        (1, 2.0),
        (2, 0.0),
        (3, 1.0),
        (4, 0.0),
        (5, 0.0),
        (21, 0.0),
        (22, 0.0),
        (23, 0.0),
        (31, -10.0),
        (32, 900.0),
        (37, 150.0),
        (42, 0.0),
        (43, 1.0),
    ];
    for (id, x) in change {
        v.iter_mut().find(|(i, _)| i == id).unwrap().1 = *x;
    }
    state(&v)
}

#[test]
fn automatic_selection_over_one_beam_is_the_fixed_beam() {
    let fixed =
        mic::compile(&Fixture::new().tree("mic-beam-fixed"), &mic::Options::default(), &mut Diagnostics::default())
            .unwrap();
    let mut f = Fixture::new();
    f.effects[3] = unit_effect("Beam", "bmfd", &auto_beam_state(&[]), false, None);
    let auto = mic::compile(&f.tree("mic-beam-auto"), &mic::Options::default(), &mut Diagnostics::default()).unwrap();
    assert!(!auto.refused(), "{:?}", auto.report.refusals);
    let stage = auto.report.stages.iter().find(|s| s.name == "Beam").unwrap();
    assert_eq!(stage.status, Status::Exact);
    assert!(stage.detail.contains("automatic selection over its one beam"), "{}", stage.detail);
    // the same engine program as the fixed-beam mode of the same file
    assert!(auto.params.is_some());
    assert_eq!(auto.params, fixed.params);
}

#[test]
fn automatic_selection_outside_the_one_beam_state_refuses() {
    // a real candidate range, another algorithm or mode, the metric's EQ
    // and normalisations, the switch crossfade, switching not permitted
    for change in [
        [(5, 1.0)],
        [(4, 1.0)],
        [(3, 0.0)],
        [(3, 2.0)],
        [(1, 1.0)],
        [(1, 3.0)],
        [(2, 1.0)],
        [(21, 1.0)],
        [(22, 1.0)],
        [(23, 1.0)],
        [(42, 1.0)],
        [(43, 0.0)],
    ] {
        let mut f = Fixture::new();
        f.effects[3] = unit_effect("Beam", "bmfd", &auto_beam_state(&change), false, None);
        let c = mic::compile(&f.tree("mic-beam-auto-odd"), &partial(), &mut Diagnostics::default()).unwrap();
        assert!(c.refused(), "{change:?}");
        let stage = c.report.stages.iter().find(|s| s.name == "Beam").unwrap();
        assert_eq!(stage.status, Status::Refused, "{change:?}");
    }
}

#[test]
fn automatic_selection_over_several_beams_refuses() {
    let mut f = Fixture::new();
    f.effects[3] = unit_effect("Beam", "bmfd", &auto_beam_state(&[]), false, None);
    f.beam = beam_file_of(2, &[0.5, 0.5], 2);
    let c = mic::compile(&f.tree("mic-beam-auto-two"), &partial(), &mut Diagnostics::default()).unwrap();
    assert!(c.refused());
    assert!(c.report.refusals.iter().any(|r| r.contains("2 beams")), "{:?}", c.report.refusals);
}

/// The fixture's graph with a second beamformer (a delay-and-sum on the
/// analysis) and a low-frequency blend unit after the main beam.
fn blend_graph() -> String {
    graph(None)
        .replace(
            "box Beam (aufx bmfd appl) 2 4\n",
            "box Beam (aufx bmfd appl) 2 4\nbox Das (aufx bmfd appl) 1 1\nbox Lw ( aufx lwbo appl ) 3 1\n",
        )
        .replace(
            "wire (Beam 0) Ns (freq [fs] 1 [blockSize])\n",
            "wire A Das (freq [fs] [numChansIn] [blockSize])\nwire (Beam 0) (Lw 0) (freq [fs] 1 [blockSize])\n\
             wire Das (Lw 1) (freq [fs] 1 [blockSize])\nwire Das (Lw 2) (freq [fs] 1 [blockSize])\n\
             wire Lw Ns (freq [fs] 1 [blockSize])\n",
        )
}

fn lwbo_state(reference: f32) -> ParamState {
    state(&[
        (0, reference),
        (1, 3000.0),
        (2, 0.0),
        (3, 0.0),
        (5, -90.0),
        (6, 0.0),
        (7, -110.0),
        (8, 0.0),
        (9, 0.0),
        (10, 0.0),
        (11, 0.0),
        (12, 0.0),
        (13, 0.0),
        (14, -180.0),
        (15, 0.0),
        (16, 0.0),
        (17, 0.0),
    ])
}

#[test]
fn a_low_frequency_blend_after_two_beamformers_compiles_and_runs() {
    let mut f = Fixture::new();
    f.graph = blend_graph();
    f.effects.push(unit_effect("Das", "bmfd", &beam_state(true), false, None));
    f.effects.push(unit_effect("Lw", "lwbo", &lwbo_state(1.0), false, None));
    f.props.push(("Das".into(), 4630, "mic_das.plist".into()));
    // the reference: microphone 0 alone; the main beam: twice the mean
    f.files.push(("mic_das.plist".into(), beam_file(2, &[1.0, 0.0])));
    f.beam = beam_file(2, &[1.0, 1.0]);
    let b = f.tree("mic-lwbo");
    // measured against the unit: a default compile carries it, whole
    let opts = mic::Options::default();
    let c = mic::compile(&b, &opts, &mut Diagnostics::default()).unwrap();
    assert!(!c.refused(), "{:?}", c.report.refusals);
    assert!(!c.report.partial);
    let st: Vec<(&str, &Status)> = c.report.stages.iter().map(|s| (s.name.as_str(), &s.status)).collect();
    assert!(st.contains(&("Das", &Status::Exact)) && st.contains(&("Lw", &Status::Approximate)), "{st:?}");
    let p = c.params.unwrap();
    assert_eq!(p.refs.len(), 1);
    assert!(matches!(p.freq[0], sgv2_core::mic::FreqStage::LowBand { compare: 0, blend: 0, .. }));
    // it encodes, decodes and runs: under 3 kHz the beam (2 x) is limited
    // to the reference (1 x); far over it, it passes
    let unit = common::test_unit();
    let blob = mic::compile_blob(
        &f.installed("mic-lwbo-blob", "j999", &unit),
        &Machine::with_unit("j999", &unit).unwrap(),
        &opts,
        false,
        &mut Diagnostics::default(),
    )
    .unwrap()
    .0
    .expect("a blob");
    let (_, q) = artifact::decode(&blob).unwrap();
    assert_eq!(q, p);
    let amp = |hz: f64| {
        let mut e = Engine::new(q.clone()).unwrap();
        let n = 24_000;
        let x: Vec<f32> =
            (0..n).map(|k| 0.1 * (2.0 * std::f64::consts::PI * hz * k as f64 / 48_000.0).sin() as f32).collect();
        let mut y = vec![0.0f32; n];
        for at in (0..n).step_by(240) {
            e.process(&[&x[at..at + 240], &x[at..at + 240]], &mut y[at..at + 240], 240);
        }
        let tail = &y[12_000..];
        (tail.iter().map(|v| f64::from(*v).powi(2)).sum::<f64>() / tail.len() as f64).sqrt() * 2f64.sqrt()
    };
    let fs = 48_000.0;
    let eq = |hz: f64| sgv2_core::voicing::tone::peak(-3.0, 1000.0, 1.0, fs).magnitude(hz, fs);
    let gain = 2.0; // the Pre gain box
    let low = amp(500.0) / (0.1 * gain * eq(500.0));
    let high = amp(8000.0) / (0.1 * gain * eq(8000.0));
    assert!((low - 1.0).abs() < 0.02, "500 Hz: {low}");
    assert!((high - 2.0).abs() < 0.04, "8 kHz: {high}");
    // another reference channel is not characterised
    let mut f2 = Fixture::new();
    f2.graph = blend_graph();
    f2.effects.push(unit_effect("Das", "bmfd", &beam_state(true), false, None));
    f2.effects.push(unit_effect("Lw", "lwbo", &lwbo_state(2.0), false, None));
    f2.props.push(("Das".into(), 4630, "mic_das.plist".into()));
    f2.files.push(("mic_das.plist".into(), beam_file(2, &[1.0, 0.0])));
    let c = mic::compile(&f2.tree("mic-lwbo-ref"), &partial(), &mut Diagnostics::default()).unwrap();
    assert!(c.refused());
}

#[test]
fn the_phase_companion_is_a_butterworth_allpass() {
    let fs = 48_000.0;
    // order-6 slot -> Butterworth-3 all-pass: one first- and one second-order section
    let ap = mic::butterworth_allpass(3, 3000.0, fs);
    assert_eq!(ap.len(), 2);
    for hz in [20.0, 300.0, 3000.0, 9000.0, 20_000.0] {
        let m: f64 = ap.iter().map(|s| s.magnitude(hz, fs)).product();
        assert!((m - 1.0).abs() < 1e-9, "{hz} Hz: {m}");
    }
    // order 2 (Butterworth-1 all-pass is first order); Butterworth-2 = the
    // textbook second-order all-pass at Q = 1/sqrt(2)
    let b2 = mic::butterworth_allpass(2, 1000.0, fs);
    assert_eq!(b2.len(), 1);
    let w0 = 2.0 * std::f64::consts::PI * 1000.0 / fs;
    let alpha = w0.sin() / (2.0 * std::f64::consts::FRAC_1_SQRT_2);
    let a0 = 1.0 + alpha;
    let s = b2[0];
    assert!((s.a1 - (-2.0 * w0.cos() / a0)).abs() < 1e-9 && (s.a2 - (1.0 - alpha) / a0).abs() < 1e-9, "{s:?}");
    assert!((s.b0 - s.a2).abs() < 1e-12 && (s.b1 - s.a1).abs() < 1e-12 && (s.b2 - 1.0).abs() < 1e-12);
}

#[test]
fn per_microphone_trims_between_a_split_and_a_join_are_carried() {
    let tone = |e: &mut Engine| {
        let n = 48_000;
        let x: Vec<f32> =
            (0..n).map(|k| 0.1 * (2.0 * std::f64::consts::PI * 1000.0 * k as f64 / 48_000.0).sin() as f32).collect();
        let mut y = vec![0.0f32; n];
        for at in (0..n).step_by(128) {
            e.process(&[&x[at..at + 128], &x[at..at + 128]], &mut y[at..at + 128], 128);
        }
        let tail = &y[24_000..24_000 + 48 * 400];
        (tail.iter().map(|v| f64::from(*v).powi(2)).sum::<f64>() / tail.len() as f64).sqrt()
    };
    let base = Fixture::new().tree("mic-trim-base");
    let p0 = mic::compile(&base, &mic::Options::default(), &mut Diagnostics::default()).unwrap().params.unwrap();
    let r0 = tone(&mut Engine::new(p0).unwrap());

    let mut f = Fixture::new();
    f.graph = graph(None)
        .replace(
            "wire Rb Sens ([fs] [numChansIn] [blockSize])\n",
            "wire Rb Sp ([fs] [numChansIn] [blockSize])\n\
             wire (Sp 0) T0 ([fs] 1 [blockSize])\n\
             wire (Sp 1) T1 ([fs] 1 [blockSize])\n\
             wire T0 (Jn 0) ([fs] 1 [blockSize])\n\
             wire T1 (Jn 1) ([fs] 1 [blockSize])\n\
             wire Jn Sens ([fs] [numChansIn] [blockSize])\n",
        )
        .replace(
            "box Eq (aufx tmst appl) 1 1\n",
            "box Eq (aufx tmst appl) 1 1\nbox Sp split 1 2\nbox Jn join 2 1\nbox T0 dbgn 1 1\nbox T1 dbgn 1 1\n",
        );
    let six = 20.0 * 2f64.log10();
    f.effects.push(unit_effect("T0", "dbgn", &state(&[(0, six as f32), (1, 0.0)]), false, Some("dbgain")));
    f.effects.push(unit_effect("T1", "dbgn", &state(&[(0, six as f32), (1, 0.0)]), false, Some("dbgain")));
    let b = f.tree("mic-trim");
    let c = mic::compile(&b, &mic::Options::default(), &mut Diagnostics::default()).unwrap();
    assert!(!c.refused(), "{:?}", c.report.refusals);
    assert!(c.report.stages.iter().any(|s| s.name == "Sp" && s.status == Status::Exact), "{:?}", c.report.stages);
    let r1 = tone(&mut Engine::new(c.params.unwrap()).unwrap());
    assert!((r1 / r0 - 2.0).abs() < 2e-3, "trimmed {r1} vs base {r0}");
}

#[test]
fn an_outer_graph_default_driving_a_trim_inside_a_split_region_is_carried() {
    let tone = |e: &mut Engine| {
        let n = 48_000;
        let x: Vec<f32> =
            (0..n).map(|k| 0.1 * (2.0 * std::f64::consts::PI * 1000.0 * k as f64 / 48_000.0).sin() as f32).collect();
        let mut y = vec![0.0f32; n];
        for at in (0..n).step_by(128) {
            e.process(&[&x[at..at + 128], &x[at..at + 128]], &mut y[at..at + 128], 128);
        }
        let tail = &y[24_000..24_000 + 48 * 400];
        (tail.iter().map(|v| f64::from(*v).powi(2)).sum::<f64>() / tail.len() as f64).sqrt()
    };
    let base = Fixture::new().tree("mic-param-base");
    let p0 = mic::compile(&base, &mic::Options::default(), &mut Diagnostics::default()).unwrap().params.unwrap();
    let r0 = tone(&mut Engine::new(p0).unwrap());

    // the trims' saved state is 0 dB; the graph parameter's default (+6.02 dB)
    // drives both through the outer graph's links
    let six = 20.0 * 2f64.log10();
    let mut f = Fixture::new();
    f.graph = graph(None)
        .replace(
            "wire Rb Sens ([fs] [numChansIn] [blockSize])\n",
            "wire Rb Sp ([fs] [numChansIn] [blockSize])\n\
             wire (Sp 0) T0 ([fs] 1 [blockSize])\n\
             wire (Sp 1) T1 ([fs] 1 [blockSize])\n\
             wire T0 (Jn 0) ([fs] 1 [blockSize])\n\
             wire T1 (Jn 1) ([fs] 1 [blockSize])\n\
             wire Jn Sens ([fs] [numChansIn] [blockSize])\n",
        )
        .replace(
            "box Eq (aufx tmst appl) 1 1\n",
            "box Eq (aufx tmst appl) 1 1\nbox Sp split 1 2\nbox Jn join 2 1\nbox T0 dbgn 1 1\nbox T1 dbgn 1 1\n",
        )
        .replace(
            "param mvol 0\n",
            &format!("param mvol 0\nparam tdb {six}\nwireGraphParam tdb (T0 0)\nwireGraphParam tdb (T1 0)\n"),
        );
    f.effects.push(unit_effect("T0", "dbgn", &state(&[(0, 0.0), (1, 0.0)]), false, Some("dbgain")));
    f.effects.push(unit_effect("T1", "dbgn", &state(&[(0, 0.0), (1, 0.0)]), false, Some("dbgain")));
    let b = f.tree("mic-param-trim");
    let c = mic::compile(&b, &mic::Options::default(), &mut Diagnostics::default()).unwrap();
    assert!(!c.refused(), "{:?}", c.report.refusals);
    let r1 = tone(&mut Engine::new(c.params.unwrap()).unwrap());
    assert!((r1 / r0 - 2.0).abs() < 2e-3, "parameter-driven trim {r1} vs base {r0}");
}
