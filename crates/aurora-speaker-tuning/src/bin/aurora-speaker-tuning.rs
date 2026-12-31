// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! `aurora-speaker-tuning`: inspect and validate this Mac's speaker tuning.
//!
//! ```text
//! aurora-speaker-tuning dump     [--json] [--speaker-id N] [SOURCE]
//! aurora-speaker-tuning validate [--json] [--speaker-id N] [SOURCE]
//! aurora-speaker-tuning mechanisms [--json] [--speaker-id N] [SOURCE]
//!       (list every protection mechanism the engine payload cannot represent: exit 0 none, 1 refused)
//! aurora-speaker-tuning compile  [--speaker-id N] [--board B [--unit-id U | --unit-id-file F]] [--development] [--voicing-pre] [--prestage identity|tuning] [SOURCE | --bundle PATH] -o BLOB
//! aurora-speaker-tuning mic-compile [--board B [--unit-id U | --unit-id-file F]] [--development] [--allow-partial] [--report JSON] [SOURCE | --bundle PATH] -o BLOB
//!       (the built-in microphone chain, `mic`: exit 0 written, 1 refused)
//! aurora-speaker-tuning identify [--json] [SOURCE]   (the bundle's identity, for provisioning)
//! aurora-speaker-tuning blob     BLOB [BLOB]     (decode; with two, diff field by field)
//! aurora-speaker-tuning units    [--json]
//! aurora-speaker-tuning plist    FILE            (any plist as XML)
//! aurora-speaker-tuning voicing-check [--json] [--key-only] [--attestations FILE] [--speaker-id N] [SOURCE]
//!       (the voicing chain's offline self-check, `voicing::parity`: exit 0
//!        pass, 1 refused, 3 internal error)
//!
//! SOURCE: PATH (directory, .tar, .tar.gz)
//!       | --tunings-root DIR --aid N   (development: read macOS Tunings in place)
//!       | nothing                      (vendor firmware, then the ESP archive)
//! ```
//!
//! `show` and `verify` are accepted for `dump` and `validate`.  `validate`
//! exits 0 when there are no errors, 1 when there are, 2 on usage errors.
//!
//! The speaker ID is `--speaker-id`, else the manifest's, else the device
//! tree's `/chosen/aurora,speaker-id` (or `asahi,speaker-id`).  `compile`
//! binds the blob to a board: `--board` (compiling for another Mac), else
//! this Mac's device tree; the device tree's speaker ID is read only without
//! `--board`.  `compile`
//! refuses an unverified source (`--tunings-root`) unless `--development`.
//! The unit is this Mac's device tree's (`serial-number`), or with
//! `--board` the `--unit-id` given (the bundle's own, to compile offline
//! for the Mac it came from), else unknown: then per-unit calibration is
//! not used (open loop).  `--unit-id-file F` reads the ID from the file `F`
//! instead (its first line, surrounding white space ignored), so the unit
//! ID (the domain-separated hash of the serial number, which binds a blob
//! to its Mac) never sits on the command line where any local user could
//! read it in `/proc/<pid>/cmdline`.  See `compile` for the binding rules.
//! `--prestage` picks what runs ahead of the unit: `identity` (the default,
//! pass-through: the voicing graph feeds the unit) or `tuning` (the Mac's
//! own filtering, derived from the tuning; rigs and the full macOS chain).
//!
//! `identify` loads and verifies the bundle (nothing is parsed beyond the
//! manifest) and prints where it was found and its digest
//! ([`Bundle::digest`]), its AID, macOS build and speaker ID, and the
//! reader's version: what a compiled blob is bound to.

use aurora_speaker_tuning::bundle::Bundle;
use aurora_speaker_tuning::compile::{self, Provenance};
use aurora_speaker_tuning::machine::{self, Machine};
use aurora_speaker_tuning::mechanisms;
use aurora_speaker_tuning::reference;
use aurora_speaker_tuning::tuning::{Options, Tuning};
use aurora_speaker_tuning::{plist, units, Diagnostics, Severity};
use std::path::PathBuf;
use std::process::exit;

struct Args {
    cmd: String,
    json: bool,
    speaker_id: Option<i128>,
    tunings_root: Option<PathBuf>,
    aid: Option<u32>,
    path: Option<PathBuf>,
    path2: Option<PathBuf>,
    out: Option<PathBuf>,
    board: Option<String>,
    unit_id: Option<String>,
    development: bool,
    voicing_pre: bool,
    prestage: compile::PreStageMode,
    attestations: Option<PathBuf>,
    key_only: bool,
    buzzkill_matrix: Option<PathBuf>,
    allow_partial: bool,
    report: Option<PathBuf>,
    rate: u32,
}

fn usage() -> ! {
    eprintln!(
        "usage: aurora-speaker-tuning {{dump|validate|mechanisms}} [--json] [--speaker-id N] [PATH | --tunings-root DIR --aid N]\n       \
         aurora-speaker-tuning compile [--speaker-id N] [--board B [--unit-id U | --unit-id-file F]] [--development] [--voicing-pre] [--prestage identity|tuning] [--bundle PATH | --tunings-root DIR --aid N] -o BLOB\n       \
         aurora-speaker-tuning mic-compile [--board B [--unit-id U | --unit-id-file F]] [--development] [--allow-partial] [--report JSON] [--bundle PATH | --tunings-root DIR --aid N] -o BLOB\n       \
         aurora-speaker-tuning spatial-compile [--board B [--unit-id U | --unit-id-file F]] [--development] [--rate HZ] [--report JSON] [--bundle PATH | --tunings-root DIR --aid N] -o BLOB\n       \
         aurora-speaker-tuning plan [--speaker-id N] [PATH | --tunings-root DIR --aid N]\n       \
         aurora-speaker-tuning identify [--json] [PATH | --tunings-root DIR --aid N]\n       \
         aurora-speaker-tuning blob BLOB [BLOB]\n       \
         aurora-speaker-tuning voicing-check [--json] [--key-only] [--attestations FILE] [--speaker-id N] [PATH | --tunings-root DIR --aid N]\n       \
         aurora-speaker-tuning units [--json]\n       \
         (with --tunings-root, --buzzkill-matrix FILE supplies the BuzzKill matrix a raw tree lacks; a bundle carries its own)\n       aurora-speaker-tuning plist FILE"
    );
    exit(2)
}

fn parse_args() -> Args {
    let mut it = std::env::args().skip(1);
    let cmd = match it.next().as_deref() {
        Some("dump" | "show") => "dump",
        Some("validate" | "verify") => "validate",
        Some("mechanisms") => "mechanisms",
        Some("units") => "units",
        Some("plist") => "plist",
        Some("compile") => "compile",
        Some("mic-compile") => "mic-compile",
        Some("spatial-compile") => "spatial-compile",
        Some("blob") => "blob",
        Some("identify") => "identify",
        Some("plan") => "plan",
        Some("voicing-check") => "voicing-check",
        _ => usage(),
    }
    .to_string();
    let mut a = Args {
        cmd,
        json: false,
        speaker_id: None,
        tunings_root: None,
        aid: None,
        path: None,
        path2: None,
        out: None,
        board: None,
        unit_id: None,
        development: false,
        voicing_pre: false,
        prestage: compile::PreStageMode::default(),
        attestations: None,
        key_only: false,
        buzzkill_matrix: None,
        allow_partial: false,
        report: None,
        rate: 48_000,
    };
    while let Some(x) = it.next() {
        match x.as_str() {
            "--json" => a.json = true,
            "--speaker-id" => a.speaker_id = Some(it.next().and_then(|v| v.parse().ok()).unwrap_or_else(|| usage())),
            "--tunings-root" => a.tunings_root = Some(it.next().map(PathBuf::from).unwrap_or_else(|| usage())),
            "--buzzkill-matrix" => a.buzzkill_matrix = Some(it.next().map(PathBuf::from).unwrap_or_else(|| usage())),
            "--aid" => {
                a.aid =
                    Some(it.next().and_then(|v| v.trim_start_matches("AID").parse().ok()).unwrap_or_else(|| usage()))
            }
            "--bundle" => a.path = Some(it.next().map(PathBuf::from).unwrap_or_else(|| usage())),
            "--board" => a.board = Some(it.next().unwrap_or_else(|| usage())),
            "--unit-id" if a.unit_id.is_none() => a.unit_id = Some(it.next().unwrap_or_else(|| usage())),
            "--unit-id-file" if a.unit_id.is_none() => {
                let f = it.next().unwrap_or_else(|| usage());
                let text = std::fs::read_to_string(&f).unwrap_or_else(|e| {
                    eprintln!("--unit-id-file {f}: {e}");
                    exit(2)
                });
                let id = text.lines().next().unwrap_or("").trim().to_owned();
                if !machine::valid_unit_id(&id) {
                    eprintln!("--unit-id-file {f}: its first line is not a unit ID (64 lowercase hex digits)");
                    exit(2)
                }
                a.unit_id = Some(id);
            }
            "--development" => a.development = true,
            "--allow-partial" => a.allow_partial = true,
            "--report" => a.report = Some(it.next().map(PathBuf::from).unwrap_or_else(|| usage())),
            "--rate" => a.rate = it.next().and_then(|v| v.parse().ok()).unwrap_or_else(|| usage()),
            "--attestations" => a.attestations = Some(it.next().map(PathBuf::from).unwrap_or_else(|| usage())),
            "--key-only" => a.key_only = true,
            "--voicing-pre" => a.voicing_pre = true,
            "--prestage" => {
                a.prestage = match it.next().as_deref() {
                    Some("identity") => compile::PreStageMode::Identity,
                    Some("tuning") => compile::PreStageMode::Tuning,
                    _ => usage(),
                };
            }
            "-o" | "--out" | "--output" => a.out = Some(it.next().map(PathBuf::from).unwrap_or_else(|| usage())),
            p if !p.starts_with('-') && a.path.is_none() => a.path = Some(PathBuf::from(p)),
            p if !p.starts_with('-') && a.path2.is_none() => a.path2 = Some(PathBuf::from(p)),
            _ => usage(),
        }
    }
    // A unit ID names the Mac an offline compile is for; it never stands
    // in for the running Mac's device tree.
    if (a.voicing_pre || a.prestage != compile::PreStageMode::default()) && a.cmd != "compile" {
        usage();
    }
    if a.allow_partial && a.cmd != "mic-compile" {
        usage();
    }
    if a.report.is_some() && !matches!(a.cmd.as_str(), "mic-compile" | "spatial-compile") {
        usage();
    }
    if a.unit_id.is_some()
        && (a.board.is_none() || !matches!(a.cmd.as_str(), "compile" | "mic-compile" | "spatial-compile"))
    {
        usage();
    }
    a
}

/// Writes `data` to a temporary file beside `out`, then renames it into
/// place, so a reader never sees a partial blob.
fn write_atomic(out: &std::path::Path, data: &[u8]) -> std::io::Result<()> {
    use std::io::Write;
    let name = out.file_name().ok_or_else(|| std::io::Error::other("no file name"))?;
    let tmp = out.with_file_name(format!(".{}.tmp{}", name.to_string_lossy(), std::process::id()));
    let r = (|| {
        let mut f = std::fs::File::create(&tmp)?;
        f.write_all(data)?;
        f.sync_all()?;
        std::fs::rename(&tmp, out)
    })();
    if r.is_err() {
        let _ = std::fs::remove_file(&tmp);
    }
    r
}

/// The reader warns about every macOS build but the reference one before it
/// has looked at the files. When the speaker files turn out to be the
/// reference build's ([`reference::law_build`]), the tuning is a validated
/// one: a note, not a warning. Done here and not in the reader, whose source
/// the parity attestations are bound to (`build.rs`).
fn settle_build_warning(macos_build: Option<&str>, law_build: Option<&str>, d: &mut Diagnostics) {
    let Some(b) = macos_build.filter(|_| law_build == Some(reference::BUILD)) else { return };
    for x in d.items.iter_mut().filter(|x| x.code == "macos-build-unvalidated") {
        x.severity = Severity::Info;
        x.code = "macos-build-reference-files";
        x.message =
            format!("macOS {b}: the speaker files are byte-identical to {}'s, the validated build", reference::BUILD);
    }
}

fn print_diags(d: &Diagnostics) {
    for x in &d.items {
        eprintln!("{x}");
    }
    eprintln!(
        "{} error(s), {} warning(s), {} note(s)",
        d.count(Severity::Error),
        d.count(Severity::Warning),
        d.count(Severity::Info)
    );
}

fn fmt_f(v: f64) -> String {
    format!("{v}")
}

fn human(t: &Tuning) {
    let p = &t.protection;
    println!("{} (acoustic-id {}), macOS {}", t.aid, t.acoustic_id, t.macos_build.as_deref().unwrap_or("unknown"));
    println!(
        "selection: {} | graph {} | strip {} | propstrip {}",
        t.selection.configuration.as_deref().unwrap_or("(file-name convention)"),
        t.selection.graph,
        t.selection.strip,
        t.selection.propstrip.as_deref().unwrap_or("-")
    );
    if !t.selection.substitutions.is_empty() {
        println!("substitutions: {:?}", t.selection.substitutions);
    }
    println!("\nprocessing chain ({} boxes):", t.chain.len());
    for (i, s) in t.chain.iter().enumerate() {
        let mark = if i == p.position { "  <== protection" } else { "" };
        let params = s.state.as_ref().map_or(String::new(), |st| {
            st.sections
                .iter()
                .map(|x| format!("({},{})x{}", x.scope, x.element, x.params.len()))
                .collect::<Vec<_>>()
                .join(" ")
        });
        println!(
            "  {i:2} {:<20} {:<16} ch={:<4} {}{}{}",
            s.name,
            s.kind,
            s.channels.map_or("?".into(), |c| c.to_string()),
            s.preset_name.as_deref().map(|n| format!("preset={n} ")).unwrap_or_default(),
            params,
            mark
        );
    }
    println!("\nprotection: {:?} box {} ({}), block {:?}", p.kind, p.box_name, p.unit, p.block_size);
    println!("input lanes (unit channel <- origin, join slots):");
    for (k, l) in p.lanes.iter().enumerate() {
        let hops: Vec<String> = l.hops.iter().map(|h| format!("{}[{}]->{}", h.join, h.input, h.channel)).collect();
        let name = p
            .spp3
            .as_ref()
            .and_then(|s| s.channels.get(k))
            .and_then(|c| c.speaker_name.clone())
            .map(|n| format!("  sidecar label {n:?}"))
            .unwrap_or_default();
        println!("  {k}: {}:{} ch{} via {}{}", l.origin.node, l.origin.port, l.origin.channel, hops.join(" "), name);
    }
    if let Some(tm) = &p.telemetry {
        println!(
            "telemetry: port {:?}, {} ch{}, path {}",
            tm.port,
            tm.channels.map_or("?".into(), |c| c.to_string()),
            if tm.interleaved { " interleaved" } else { "" },
            tm.path.join(" -> ")
        );
    }
    for l in &p.params {
        println!("graph param {} -> unit param {:?} {:?}", l.name, l.id, l.rest);
    }
    for l in &p.properties {
        println!("graph property {} -> unit property {:?} {:?}", l.name, l.id, l.rest);
    }
    for sp in &p.strip_properties {
        println!("strip property {} = {:?}", sp.number, sp.value);
    }
    for f in &p.property_files {
        println!("property {} file {}: keys {:?}", f.number, f.path, f.keys);
    }
    if let Some(s) = &p.spp3 {
        let g = &s.globals;
        println!("\nspp3 sidecar v{}: {} channels, groups {:?}", s.version, s.num_channels, s.groups());
        println!(
            "  ambient {} degC, attack {} s, release {} s, look-ahead {} ms, safe Tlim {}/{}/{} s, displacement {}, CPMS {}/{}",
            g.thermal_ambient_temp,
            g.thermal_gain_attack_time_s,
            g.thermal_gain_release_time_s,
            g.thermal_lookahead_delay_ms,
            g.thermal_safe_tlim,
            g.thermal_safe_tlim_offset,
            g.thermal_safe_tlim_time_min,
            g.enable_displacement_control,
            g.enable_cpms_control,
            g.enable_cpms_closed_loop_control
        );
        for c in &s.channels {
            let t = &c.ol_thermal;
            println!(
                "  ch{} {:<6} grp {:?}: Rvc/Rmg {}/{} K/W, tau {}/{} s, limit {}+{} degC, Reb {} Rshunt {} ohm, ag {} V/FS, FF {}{}",
                c.index,
                c.speaker_name.as_deref().unwrap_or("-"),
                c.speaker_group,
                fmt_f(t.t_sett_vc),
                fmt_f(t.t_sett_mg),
                fmt_f(t.tau_tvc),
                fmt_f(t.tau_tmg),
                fmt_f(t.temperature_limit),
                fmt_f(t.hard_temp_limit_headroom),
                fmt_f(t.reb_ref),
                fmt_f(t.rshunt),
                fmt_f(c.ol_disp.ag),
                fmt_f(t.thermal_ff_speedup_factor),
                c.cl.as_ref().map_or(" | no CL".to_string(), |l| format!(
                    " | CL method {} V/I {}/{} Reb {}..{} Tcal {}..{} alpha {}/{} pilot {} Hz",
                    l.thermal_measurement_method,
                    l.vmon_scale,
                    l.imon_scale,
                    l.reb_range_min,
                    l.reb_range_max,
                    l.cal_temp_range_min,
                    l.cal_temp_range_max,
                    l.a_t_20c,
                    l.a_t_35c,
                    l.pilot_freq
                ))
            );
        }
    } else if p.kind == aurora_speaker_tuning::tuning::UnitKind::Atsp {
        println!("\nsaved state of {} (atsp, spec 2 names):", p.box_name);
        for s in &p.state.sections {
            for (i, v) in &s.params {
                let name = aurora_speaker_tuning::names::atsp(s.scope, *i).map_or("unnamed", |n| n.name);
                println!("  scope {} element {} ID {i:>2} {name} = {v}", s.scope, s.element);
            }
        }
    } else {
        println!("\nsaved state of {} (raw IDs; TODO(SPEC) names):", p.box_name);
        for s in &p.state.sections {
            let vals: Vec<String> = s.params.iter().map(|(i, v)| format!("{i}={v}")).collect();
            println!("  scope {} element {} ({} params): {}", s.scope, s.element, s.params.len(), vals.join(" "));
        }
    }
    if let Some(sp) = &t.spts {
        println!(
            "\nSpTS v{} ({:?} header): {} records (checksum 0x{:04x} {}); record i calibrates unit channel i",
            sp.version,
            sp.form,
            sp.records.len(),
            sp.checksum_stored,
            if sp.checksum_valid { "valid" } else { "INVALID" }
        );
        for r in &sp.records {
            println!("  {} R_cal {:.4} ohm  T_cal {:.3} degC", r.data_source, r.r_cal_ohm, r.t_cal_c);
        }
    }
}

/// Decodes a blob with the engine's own decoder, one field per line.
fn decode_blob(p: &std::path::Path) -> String {
    use sgv2_core::blob::Header;
    let bytes = std::fs::read(p).unwrap_or_else(|e| {
        eprintln!("{}: {e}", p.display());
        exit(1)
    });
    let (h, _) = Header::parse(&bytes).unwrap_or_else(|e| {
        eprintln!("{}: {e:?}", p.display());
        exit(1)
    });
    let unit = h.unit;
    let body: Result<String, String> = if unit == sgv2_core::UnitKind::Spp3 as u32 {
        sgv2_core::spp3::Params::from_blob(&bytes)
            .map(|x| trim(format!("{x:#?}"), x.channels))
            .map_err(|e| format!("{e:?}"))
    } else if unit == sgv2_core::UnitKind::Lsm2 as u32 {
        sgv2_core::lsm2::companion::decode_blob(&bytes)
            .map(|(x, companion)| format!("{}\ncompanion: {companion:#?}", trim(format!("{x:#?}"), x.channels)))
            .map_err(|e| format!("{e:?}"))
    } else {
        sgv2_core::atsp::Params::from_blob(&bytes).map(|x| format!("{x:#?}")).map_err(|e| format!("{e:?}"))
    };
    match body {
        Ok(b) => format!("header: {h:?}\nboard: {:?}, full scale {} mV\n{b}", h.machine(), h.full_scale_mv),
        Err(e) => {
            eprintln!("{}: the engine rejects it: {e}", p.display());
            exit(1)
        }
    }
}

/// Drops the unused channel slots after the first `n` from a Debug dump.
fn trim(s: String, n: u32) -> String {
    let mut out = Vec::new();
    let mut depth_ch = None::<usize>;
    let mut idx = 0u32;
    for line in s.lines() {
        if line.trim_start().starts_with("ch: [") {
            depth_ch = Some(line.len() - line.trim_start().len());
            out.push(line.to_string());
            continue;
        }
        if let Some(d) = depth_ch {
            let ind = line.len() - line.trim_start().len();
            if ind == d && line.trim_start().starts_with(']') {
                depth_ch = None;
                out.push(line.to_string());
                continue;
            }
            if ind == d + 4 && line.trim_start().starts_with("ChannelParams") {
                idx += 1;
            }
            if idx > n {
                continue;
            }
        }
        out.push(line.to_string());
    }
    out.join("\n")
}

/// `identify`: the bundle's source and identity, or why there is none.
fn identify(bundle: aurora_speaker_tuning::Result<Bundle>, json: bool) {
    let b = match bundle {
        Ok(b) => b,
        Err(e) => {
            if json {
                println!("{}", serde_json::json!({ "error": e.to_string() }));
            } else {
                eprintln!("{e}");
            }
            exit(1)
        }
    };
    let m = &b.manifest;
    let v = serde_json::json!({
        "source": b.source.display().to_string(),
        "verified": b.verified,
        "kind": m.source,
        "acoustic_id": m.acoustic_id,
        "aid": m.aid,
        "macos_build": m.macos_build,
        "speaker_id": m.speaker_id,
        "board": m.board,
        "unit_bound": m.unit_id.is_some(),
        "unit_id": m.unit_id,
        "files": m.records().count().max(b.files.len()),
        "digest": b.digest(),
        "reader": env!("CARGO_PKG_VERSION"),
    });
    if json {
        println!("{}", serde_json::to_string_pretty(&v).unwrap());
    } else {
        for (k, x) in v.as_object().unwrap() {
            println!("{k}={}", x.as_str().map_or_else(|| x.to_string(), str::to_owned));
        }
    }
}

/// The BuzzKill matrix for a raw tuning tree, which has no installer
/// record: only from an explicit `--buzzkill-matrix FILE`. A bundle is
/// compiled from its own record alone.
fn buzzkill_override(a: &Args) -> Option<aurora_speaker_tuning::buzzmatrix::Matrix> {
    let path = a.buzzkill_matrix.as_ref()?;
    if a.tunings_root.is_none() {
        eprintln!("--buzzkill-matrix is for raw tuning trees (--tunings-root); a bundle carries its own matrix");
        exit(2)
    }
    aurora_speaker_tuning::buzzmatrix::read(path).map(Some).unwrap_or_else(|e| {
        eprintln!("{e}");
        exit(1)
    })
}

fn main() {
    let a = parse_args();
    match a.cmd.as_str() {
        "units" => {
            let t = units::table();
            if a.json {
                println!("{}", serde_json::to_string_pretty(&t).unwrap());
            } else {
                for r in t {
                    println!("{:<36} {:<28} {:<16} {}", r.source, r.field, r.unit, r.meaning);
                }
            }
            return;
        }
        "plist" => {
            let p = a.path.unwrap_or_else(|| usage());
            let bytes = std::fs::read(&p).unwrap_or_else(|e| {
                eprintln!("{}: {e}", p.display());
                exit(1)
            });
            match plist::parse(&bytes) {
                Ok((v, _)) => print!("{}", plist::xml::write(&v)),
                Err(e) => {
                    eprintln!("{}: {e}", p.display());
                    exit(1)
                }
            }
            return;
        }
        "blob" => {
            let p = a.path.clone().unwrap_or_else(|| usage());
            let one = decode_blob(&p);
            match &a.path2 {
                None => println!("{one}"),
                Some(q) => {
                    let two = decode_blob(q);
                    let (l1, l2): (Vec<&str>, Vec<&str>) = (one.lines().collect(), two.lines().collect());
                    let mut diffs = 0;
                    for k in 0..l1.len().max(l2.len()) {
                        let (x, y) = (l1.get(k).copied().unwrap_or(""), l2.get(k).copied().unwrap_or(""));
                        if x != y {
                            diffs += 1;
                            println!("- {}\n+ {}", x.trim(), y.trim());
                        }
                    }
                    println!("{} field line(s) differ", diffs);
                    if diffs > 0 {
                        exit(1);
                    }
                }
            }
            return;
        }
        _ => {}
    }
    let bundle = match (&a.tunings_root, a.aid, &a.path) {
        (Some(root), Some(aid), None) => Bundle::from_tunings_root(root, aid),
        (None, None, Some(p)) => Bundle::open(p),
        (None, None, None) => default_bundle(),
        _ => usage(),
    };
    if a.cmd == "identify" {
        identify(bundle, a.json);
        return;
    }
    if a.cmd == "voicing-check" {
        voicing_check(bundle, &a);
    }
    if a.cmd == "mic-compile" {
        mic_compile(bundle, &a);
    }
    if a.cmd == "spatial-compile" {
        spatial_compile(bundle, &a);
    }
    let mut diags = Diagnostics::default();
    let dt = std::path::Path::new(machine::DEVICE_TREE);
    let live = a.board.is_none() && dt.is_dir();
    let device_tree_speaker_id = if live {
        machine::speaker_id(dt).unwrap_or_else(|e| {
            eprintln!("{e}");
            exit(1)
        })
    } else {
        None
    };
    let opts = Options { speaker_id: a.speaker_id, device_tree_speaker_id, buzzkill_matrix: buzzkill_override(&a) };
    let result = bundle.and_then(|b| Tuning::load(&b, &opts, &mut diags));
    if let Ok(t) = &result {
        settle_build_warning(t.macos_build.as_deref(), t.law_build.as_deref(), &mut diags);
    }
    match result {
        Ok(t) => {
            if a.cmd == "compile" {
                let out = a.out.clone().unwrap_or_else(|| usage());
                let m = match (&a.board, &a.unit_id) {
                    (Some(b), Some(u)) => Machine::with_unit(b, u),
                    (Some(b), None) => Machine::new(b),
                    (None, _) => Machine::from_device_tree(dt),
                };
                let provenance = if a.development { Provenance::AllowUnverified } else { Provenance::Verified };
                let target_rate = Some(a.rate);
                match m.and_then(|m| {
                    if a.voicing_pre {
                        compile::compile_voicing_at_rate(&t, &m, provenance, target_rate, &mut diags)
                    } else {
                        compile::compile_opts_at_rate(&t, &m, provenance, a.prestage, target_rate, &mut diags)
                    }
                }) {
                    Ok(c) => {
                        if let Err(e) = write_atomic(&out, &c.blob) {
                            eprintln!("{}: {e}", out.display());
                            exit(1);
                        }
                        eprintln!(
                            "wrote {} ({} bytes): {:?}, {} channels, {} sense, {} Hz, board {}, full scale {} mV, {}",
                            out.display(),
                            c.blob.len(),
                            c.unit,
                            c.channels,
                            c.sense_channels,
                            c.sample_rate,
                            c.board,
                            c.full_scale_mv,
                            if c.calibration { "unit calibration in use" } else { "no unit calibration" }
                        );
                    }
                    Err(e) => {
                        mechanisms::emit_diagnostics(&t, &mut diags);
                        diags.from_error("compile", &e);
                    }
                }
            } else if a.cmd == "mechanisms" {
                match mechanisms::report(&t) {
                    Ok(r) => {
                        if a.json {
                            println!("{}", serde_json::to_string_pretty(&r).unwrap());
                        } else if r.mechanisms.is_empty() {
                            println!("supported ({:?}): all requested protection mechanisms are representable", r.unit);
                        } else {
                            for m in &r.mechanisms {
                                println!("unsupported ({:?}): {m}", r.unit);
                            }
                        }
                        if !r.mechanisms.is_empty() {
                            exit(1);
                        }
                    }
                    Err(e) => {
                        diags.from_error("mechanisms", &e);
                        if a.json {
                            println!("{}", serde_json::to_string_pretty(&diags).unwrap());
                        }
                    }
                }
            } else if a.cmd == "plan" {
                match aurora_speaker_tuning::voicing::topology::plan(&t) {
                    Ok(p) => println!("{}", serde_json::to_string_pretty(&p).unwrap()),
                    Err(e) => diags.from_error("plan", &e),
                }
            } else if a.cmd == "dump" {
                if a.json {
                    println!(
                        "{}",
                        serde_json::to_string_pretty(&serde_json::json!({"tuning": t, "diagnostics": diags})).unwrap()
                    );
                } else {
                    human(&t);
                }
            } else if a.json {
                println!("{}", serde_json::to_string_pretty(&diags).unwrap());
            }
            if !a.json || a.cmd == "validate" {
                print_diags(&diags);
            }
            if diags.has_errors() {
                exit(1);
            }
        }
        Err(e) => {
            diags.from_error("load", &e);
            if a.json {
                println!("{}", serde_json::to_string_pretty(&diags).unwrap());
            }
            print_diags(&diags);
            exit(1);
        }
    }
}

/// `voicing-check`: the voicing chain's offline self-check
/// ([`aurora_speaker_tuning::voicing::parity`]). One JSON object on stdout
/// with `--json`, else one line per step; exit 0 pass, 1 refused, 3 error.
fn voicing_check(bundle: aurora_speaker_tuning::Result<Bundle>, a: &Args) -> ! {
    use aurora_speaker_tuning::voicing::parity;
    let mut diags = Diagnostics::default();
    let dt = std::path::Path::new(machine::DEVICE_TREE);
    let device_tree_speaker_id = if a.tunings_root.is_none() && dt.is_dir() {
        machine::speaker_id(dt).unwrap_or_else(|e| {
            eprintln!("{e}");
            exit(3)
        })
    } else {
        None
    };
    let opts = Options { speaker_id: a.speaker_id, device_tree_speaker_id, buzzkill_matrix: buzzkill_override(a) };
    let mut t = match bundle.and_then(|b| Tuning::load(&b, &opts, &mut diags)) {
        Ok(t) => t,
        Err(e) => {
            eprintln!("voicing-check: load: {e}");
            exit(3)
        }
    };
    // a raw macOS Tunings folder states no build; the gate names the one
    // whose units it rendered with (production bundles carry it)
    if a.tunings_root.is_some() && t.macos_build.is_none() {
        t.macos_build = std::env::var("SGV2_MACOS_BUILD").ok();
        if t.law_build.is_none() {
            t.law_build = t.macos_build.clone();
        }
    }
    if a.key_only {
        match parity::key(&t) {
            Ok(k) => {
                println!(
                    "{}",
                    serde_json::json!({"key": k, "law": parity::LAW, "aid": t.acoustic_id, "speaker_id": t.speaker_id})
                );
                exit(0)
            }
            Err(e) => {
                eprintln!("voicing-check: key: {e}");
                exit(3)
            }
        }
    }
    let attest = match &a.attestations {
        None => None,
        Some(p) => match std::fs::read(p) {
            Ok(b) => Some(b),
            Err(e) => {
                eprintln!("voicing-check: {}: {e}", p.display());
                None
            }
        },
    };
    if !t.refusals.is_empty() {
        eprintln!("voicing-check: the tuning has {} refusal(s)", t.refusals.len());
    }
    let (key, mut checks) = parity::run(&t, attest.as_deref(), &mut diags);
    if !t.refusals.is_empty() {
        checks.insert(
            0,
            parity::Check {
                name: "tuning".into(),
                result: "refused",
                detail: t.refusals.iter().map(|d| d.message.clone()).collect::<Vec<_>>().join("; "),
            },
        );
    }
    let pass = checks.iter().all(|c| c.result != "refused");
    if a.json {
        println!(
            "{}",
            serde_json::to_string_pretty(&serde_json::json!({
                "result": if pass { "pass" } else { "refused" },
                "key": key,
                "law": parity::LAW,
                "aid": t.acoustic_id,
                "speaker_id": t.speaker_id,
                "steps": checks,
            }))
            .unwrap()
        );
    } else {
        for c in &checks {
            println!("{:8} {:16} {}", c.result, c.name, c.detail);
        }
    }
    exit(if pass { 0 } else { 1 })
}

/// `mic-compile`: the built-in microphone chain ([`aurora_speaker_tuning::mic`]).
/// Writes the blob (and the report, when asked) and exits 0, or exits 1
/// with the refusals and no blob.
fn mic_compile(bundle: aurora_speaker_tuning::Result<Bundle>, a: &Args) -> ! {
    use aurora_speaker_tuning::mic;
    let out = a.out.clone().unwrap_or_else(|| usage());
    let mut diags = Diagnostics::default();
    let dt = std::path::Path::new(machine::DEVICE_TREE);
    let m = match (&a.board, &a.unit_id) {
        (Some(b), Some(u)) => Machine::with_unit(b, u),
        (Some(b), None) => Machine::new(b),
        (None, _) => Machine::from_device_tree(dt),
    };
    let opts = mic::Options { allow_partial: a.allow_partial, ..Default::default() };
    let res = bundle.and_then(|b| m.and_then(|m| mic::compile_blob(&b, &m, &opts, a.development, &mut diags)));
    let (blob, report) = match res {
        Ok(x) => x,
        Err(e) => {
            diags.from_error("mic-compile", &e);
            print_diags(&diags);
            exit(1)
        }
    };
    if let Some(p) = &a.report {
        if let Err(e) = write_atomic(p, serde_json::to_string_pretty(&report).unwrap().as_bytes()) {
            eprintln!("{}: {e}", p.display());
            exit(1);
        }
    }
    for s in &report.stages {
        eprintln!("{:<28} {:<16} {:<5} {:?}: {}", s.name, s.kind, s.domain, s.status, s.detail);
    }
    print_diags(&diags);
    match blob {
        Some(b) => {
            if let Err(e) = write_atomic(&out, &b) {
                eprintln!("{}: {e}", out.display());
                exit(1);
            }
            eprintln!(
                "wrote {} ({} bytes): {} microphones, {} Hz, latency {} frames{}",
                out.display(),
                b.len(),
                report.mics,
                report.sample_rate,
                report.latency_frames,
                if report.partial { ", PARTIAL (uncharacterised stages carried as identity)" } else { "" }
            );
            exit(0)
        }
        None => {
            for r in &report.refusals {
                eprintln!("refused: {r}");
            }
            exit(1)
        }
    }
}

/// `spatial-compile`: built-in speaker spatial playback configuration
/// ([`aurora_speaker_tuning::spatial`]). Exits 0 when written, 4 when the
/// bundle does not advertise spatial playback (e.g. mono desktops), 1 on error.
fn spatial_compile(bundle: aurora_speaker_tuning::Result<Bundle>, a: &Args) -> ! {
    use aurora_speaker_tuning::spatial;
    let out = a.out.clone().unwrap_or_else(|| usage());
    let mut diags = Diagnostics::default();
    let dt = std::path::Path::new(machine::DEVICE_TREE);
    let m = match (&a.board, &a.unit_id) {
        (Some(b), Some(u)) => Machine::with_unit(b, u),
        (Some(b), None) => Machine::new(b),
        (None, _) => Machine::from_device_tree(dt),
    };
    let res = bundle.and_then(|b| m.and_then(|m| spatial::compile_blob(&b, &m, a.rate, a.development, &mut diags)));
    let (blob, report) = match res {
        Ok(x) => x,
        Err(e) => {
            diags.from_error("spatial-compile", &e);
            print_diags(&diags);
            exit(1)
        }
    };
    if let Some(p) = &a.report {
        if let Err(e) = write_atomic(p, serde_json::to_string_pretty(&report).unwrap().as_bytes()) {
            eprintln!("{}: {e}", p.display());
            exit(1);
        }
    }
    print_diags(&diags);
    match blob {
        Some(b) => {
            if let Err(e) = write_atomic(&out, &b) {
                eprintln!("{}: {e}", out.display());
                exit(1);
            }
            eprintln!(
                "wrote {} ({} bytes): {}, {} Hz, {} channel override(s)",
                out.display(),
                b.len(),
                report.aid,
                report.sample_rate,
                report.overridden_channels
            );
            exit(0)
        }
        None => {
            eprintln!("spatial-compile: {}: {}", report.aid, report.detail);
            exit(4)
        }
    }
}

/// The runtime tree the vendor-firmware unit unpacks from the ESP at boot.
/// Arch (and any distro that does not copy vendor firmware into
/// /lib/firmware) has the installer's bundle only here; the upgrader
/// already searches it (aurora_speaker_upgrade/unit.py INSTALLER_BUNDLES).
const RUNTIME_VENDOR_DIR: &str = "/run/aurora-firmware/vendorfw/apple/audio-tuning";

/// The default search, in the upgrader's order: /lib/firmware, then the
/// runtime vendor firmware tree, then the ESP archive (Bundle::discover).
fn default_bundle() -> aurora_speaker_tuning::Result<Bundle> {
    let lib = std::path::Path::new(aurora_speaker_tuning::VENDOR_DIR);
    let run = std::path::Path::new(RUNTIME_VENDOR_DIR);
    let name = aurora_speaker_tuning::manifest::NAME;
    if !lib.join(name).exists() && run.join(name).exists() {
        return Bundle::from_dir(run);
    }
    Bundle::discover()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn after(macos: Option<&str>, law: Option<&str>) -> Vec<(Severity, &'static str)> {
        let mut d = Diagnostics::default();
        aurora_speaker_tuning::versions::check(macos, &mut d);
        d.warn("other", "x", "stays");
        settle_build_warning(macos, law, &mut d);
        d.items.iter().map(|x| (x.severity, x.code)).collect()
    }

    #[test]
    fn a_new_build_with_the_reference_speaker_files_is_no_warning() {
        let other = (Severity::Warning, "other");
        assert_eq!(after(Some("26B123"), Some("25G83")), [(Severity::Info, "macos-build-reference-files"), other]);
        // its own files: still a warning
        assert_eq!(after(Some("26B123"), Some("26B123")), [(Severity::Warning, "macos-build-unvalidated"), other]);
        assert_eq!(after(Some("25G83"), Some("25G83")), [other]);
        // no build recorded: that stays a warning, whatever the files are
        assert_eq!(after(None, Some("25G83")), [(Severity::Warning, "macos-build-unknown"), other]);
    }
}
