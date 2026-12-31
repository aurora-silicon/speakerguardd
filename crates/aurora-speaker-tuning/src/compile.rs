// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! Compiles a [`Tuning`] into the protection core's parameter blob
//! (`sgv2_core::blob`): the fixed header and the unit's `#[repr(C)]`
//! payload.  The plugin loads the result in `instantiate()`; it never parses
//! Apple's files.
//!
//! Every payload field comes from the Mac's own tuning through a stated
//! source, and the compiled blob is decoded again with the core's own
//! `Params::from_blob` before it is returned, so a blob the engine would
//! reject is never written.
//!
//! **Refusal.** [`compile`] returns `Err`, and no blob, for any tuning a
//! protection engine must not run: a finding of error severity from
//! [`Tuning::load`] (a bypassed unit, a channel-count mismatch, a unit
//! mismatch, ...), an unverified bundle, a machine the bundle does not
//! match, channels that are not one operating point, or parameters the
//! engine itself would answer with the fail-safe.  Callers cannot get an
//! unsafe blob by ignoring diagnostics.  The compiler has no table of
//! boards: the amp count and gain are the running Mac's, checked by the
//! self-check and the supervisor (see [`crate::machine`]).
//!
//! **Unit binding.** A bundle carries the board and the unit it was
//! collected on ([`crate::manifest::Manifest::board`],
//! [`crate::manifest::Manifest::unit_id`]); the machine carries the running
//! Mac's ([`Machine::from_device_tree`]).  Per [`preflight`]:
//!
//! | bundle | this Mac | result |
//! |---|---|---|
//! | another board | any | refused |
//! | another unit | a known unit | refused |
//! | the same unit | the same unit | SpTS used (closed loop) |
//! | no unit (collected before the installer recorded it) | any | open loop, warning |
//! | a unit | no or a malformed `serial-number` | open loop, warning |
//!
//! Open loop is the most protective case: the closed loop can only raise
//! the limit above the base (`clamp(T_OL - T_CL, 0, cap)`), so without
//! trusted calibration every channel holds the base limit.  A refusal
//! leaves no blob: no grant, the speakers stay at the kernel's floor.  The
//! remedy for both is to collect the tuning again on this Mac's macOS.
//! The manifest is integrity metadata, not a signature: the binding stops a
//! bundle from the wrong Mac, not a forged one.
//!
//! **Header.** The blob names the board and the amps' operating point
//! (`sgv2_core::blob::build_for`, header bytes 36 to 48), which the
//! supervisor checks against the running card; see [`crate::machine`].
//!
//! * **spp3** goes through the core's `TuningLookup`: sidecar keys first (the
//!   unit applies the sidecar after its saved state), then the saved-state
//!   IDs the specification names (`ThermalProtectionEnabled` = global 0,
//!   `PilotToneEnabled` = part 21, `CLThermalFeedbackEnabled` = part 22), and
//!   for a key the sidecar lacks, its one-to-one saved ID.
//!
//!   Unit channel `c` reads the sense pair at ports `(2c+1, 2c)` of the
//!   `[V0, I0, V1, I1, ...]` telemetry bus, and the factory calibration
//!   from SpTS record `c`, by position (Daybreak t-4672): the record's
//!   data-source ID (`spA<n>`) is provenance, never an index, so sparse
//!   IDs such as the M2's `spA0 spA1 spA4 spA5` bind all four channels.  A
//!   record file whose checksum holds must have one record per channel, or
//!   the compile is refused.  `SpeakerInputDataSourceOrder` (property
//!   64005) permutes only the telemetry streams; its encoding is not
//!   specified, so a strip that sets it is refused rather than guessed
//!   (no shipped strip does).
//!
//!   The start state is the engine's, from the global `ThermalStateOverride`:
//!   the raw 64007 value the AID's strip sets, unset = 0 (SPEC-SPP3 section
//!   10).  2 is the cold state; any other value the hot fallback.
//!   AID8/9/14/15 leave it unset.
//! * **lsm2** reads the saved state by the specification's numeric-ID rule
//!   (section 9.7), with the model blocks at `3072 + 1024 * (3 * manager +
//!   type)`, the order the shipped presets use.  Model features the payload
//!   cannot carry are refused, never dropped.
//! * **atsp** reads the 41 global IDs of the specification's map; a graph
//!   that fixes no block for the unit gives `block_frames = 0` (host block).
//!
//! Every unit's channel `c` is fed by plugin port `c` (`source = c`): the
//! graph generator delivers the unit's input bus in the unit's own order,
//! which [`crate::tuning::Protection::lanes`] records.

use crate::error::{Diagnostics, Error, Result};
use crate::machine::Machine;
use crate::names::{SCOPE_GLOBAL, SCOPE_PART};
use crate::strip::PropValue;
use crate::tuning::{Tuning, UnitKind};
use sgv2_core::blob::{build_for, machine_field, Pod, MACHINE_LEN};
use sgv2_core::{atsp, lsm2, spp3, MAX_CHANNELS, QUALIFIED_SPEAKER_RATE};

/// `Thermal State Override` (spp3 property 64007) value of the cold start
/// state the specification defines (zero rises over ambient).
pub const SPP3_COLD_START: u32 = 2;
pub const PROP_SPP3_THERMAL_STATE_OVERRIDE: u32 = 64007;
/// `SpeakerInputDataSourceOrder` (spp3 property 64005): the order of the
/// telemetry streams, not of the calibration records.
pub const PROP_SPP3_SOURCE_ORDER: u32 = 64005;

/// How a compile may treat the bundle's provenance.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Provenance {
    /// Only a bundle verified against its manifest (the default).
    #[default]
    Verified,
    /// Development: a folder read in place is accepted, with a warning.
    AllowUnverified,
}

/// What the blob header carries, checked before any payload is built.
struct Bound {
    machine: [u8; MACHINE_LEN],
    board: String,
    /// The bundle's per-unit calibration (SpTS) belongs to this Mac.
    calibration_trusted: bool,
}

/// What the compile tells someone fixing a refusal or a warning.
pub const RECOLLECT: &str = "collect the speaker tuning again on this Mac's macOS \
(the installer's firmware step, or tools/speaker-tuning/collect-macos.sh then install-linux.sh)";

/// Whether the bundle's per-unit calibration is this Mac's.  `Err` for a
/// bundle collected on another unit; see the module documentation.
fn unit_binding(t: &Tuning, m: &Machine, diags: &mut Diagnostics) -> Result<bool> {
    use crate::machine::Unit;
    let has_cal = t.spts.is_some();
    match (&t.unit_id, &m.unit) {
        (Some(b), Unit::Known(l)) if b == l => Ok(true),
        (Some(_), Unit::Known(_)) => Err(bad(format!(
            "the tuning bundle was collected on another Mac (its unit ID is not this Mac's): \
             its calibration is another unit's, so it must not run here; {RECOLLECT}"
        ))),
        (Some(_), unit) => {
            if has_cal {
                let why = if *unit == Unit::Malformed {
                    "its device-tree serial-number is malformed"
                } else {
                    "it has no device-tree serial-number (or --board was given without --unit-id)"
                };
                diags.warn(
                    "unit-unverifiable",
                    "compile",
                    format!(
                        "this Mac's unit is unknown ({why}), so the bundle's unit cannot be checked: \
                         the per-unit calibration (SpTS) is not used and every channel runs open loop at its base limit"
                    ),
                );
            }
            Ok(false)
        }
        (None, _) => {
            if has_cal {
                diags.warn(
                    "unit-unbound",
                    "compile",
                    format!(
                        "the tuning bundle does not name the Mac it was collected on (collected before the \
                         installer recorded it): its per-unit calibration (SpTS) is not trusted and every \
                         channel runs open loop at its base limit; {RECOLLECT}"
                    ),
                );
            }
            Ok(false)
        }
    }
}

fn preflight(t: &Tuning, m: &Machine, provenance: Provenance, diags: &mut Diagnostics) -> Result<Bound> {
    if !t.refusals.is_empty() {
        let list: Vec<String> = t.refusals.iter().take(8).map(|d| format!("{}: {}", d.code, d.message)).collect();
        return Err(bad(format!(
            "the tuning has {} error(s), so it must not run: {}",
            t.refusals.len(),
            list.join("; ")
        )));
    }
    if !t.verified {
        match provenance {
            Provenance::Verified => return Err(bad("the bundle is not verified against a manifest")),
            Provenance::AllowUnverified => {
                diags.warn("compile-unverified", "compile", "compiling an unverified bundle (development only)")
            }
        }
    }
    if let Some(a) = m.acoustic_id {
        if a != t.acoustic_id {
            return Err(bad(format!("the bundle is {}, this Mac is AID{a}", t.aid)));
        }
    }
    match &t.board {
        Some(b) if *b != m.board => {
            return Err(bad(format!("the tuning bundle was collected on a {b}, this Mac is a {}; {RECOLLECT}", m.board)))
        }
        Some(_) => {}
        None => diags.info(
            "board-unbound",
            "compile",
            "the tuning bundle does not name the board it was collected on (collected before the installer recorded it)",
        ),
    }
    let calibration_trusted = unit_binding(t, m, diags)?;
    if t.lsm2_param_fill.as_ref().is_some_and(|fill| !fill.is_empty())
        && !matches!(&m.unit,
        crate::machine::Unit::Known(unit) if Some(unit) == t.unit_id.as_ref())
    {
        return Err(bad("lsm2 fill requires a matching live unit identity"));
    }
    let machine = machine_field(&m.board).ok_or_else(|| bad(format!("board {:?} does not fit the header", m.board)))?;
    Ok(Bound { machine, board: m.board.clone(), calibration_trusted })
}

/// Hundredths of a dB between two voltages.
fn centi_db(a_mv: f64, b_mv: f64) -> f64 {
    2000.0 * (a_mv / b_mv).log10()
}

/// The supervisor's operating-point tolerance: half a 0.5 dB gain step.
pub const OPERATING_POINT_TOLERANCE_DB: f64 = 0.25;

/// The header's operating point from the tuning's per-channel full-scale
/// peak voltages, volts (spp3 `ag`, lsm2 `VoltsFullScale`, atsp `Amplifier
/// sensitivity`; Daybreak t-4662: all peak volts at a normalized sample of
/// 1).  The header holds one value: the first channel's.  The payload keeps
/// every channel's own value; they must all lie within one operating point
/// of the header's (two channels 0.036 dB apart do), or the amps cannot
/// share the gain the supervisor checks against the card.
fn operating_point(what: &str, volts: &[f32]) -> Result<u32> {
    let first = *volts.first().ok_or_else(|| bad(format!("no {what}")))?;
    if !volts.iter().all(|v| v.is_finite() && *v > 0.0) {
        return Err(bad(format!("{what} {volts:?} is not a positive voltage on every channel")));
    }
    let mv = (f64::from(first) * 1000.0).round();
    for (c, v) in volts.iter().enumerate() {
        let off = centi_db(f64::from(*v) * 1000.0, mv) / 100.0;
        if off.abs() > OPERATING_POINT_TOLERANCE_DB {
            return Err(bad(format!(
                "channel {c} {what} {v} V is {off:+.3} dB from channel 0's: not one operating point"
            )));
        }
    }
    Ok(mv as u32)
}

fn bad(message: impl Into<String>) -> Error {
    Error::format("compile", message)
}

fn sample_rate(t: &Tuning) -> Result<u32> {
    // One source suffices, but a malformed value must not look absent.
    let from_db = t
        .selection
        .sample_rate
        .map(|r| u32::try_from(r).map_err(|_| bad("invalid database sample rate")))
        .transpose()?;
    let from_fs = t
        .selection
        .substitutions
        .get("fs")
        .map(|v| v.parse::<u32>().map_err(|_| bad("invalid graph sample rate")))
        .transpose()?;
    let rate = match (from_db, from_fs) {
        (Some(a), Some(b)) if a != b => return Err(bad(format!("database sample rate {a} disagrees with fs {b}"))),
        (Some(a), _) | (None, Some(a)) => a,
        (None, None) => return Err(bad("the sample rate is unknown (no DSP database in the bundle)")),
    };
    if !sgv2_core::is_proved_speaker_rate(rate) {
        return Err(bad(format!("sample rate {rate} Hz is not qualified for speaker protection")));
    }
    Ok(rate)
}

fn resolve_rate(t: &Tuning, target_rate: Option<u32>) -> Result<(u32, u32)> {
    let source = sample_rate(t)?;
    let target = target_rate.unwrap_or(source);
    if !sgv2_core::is_proved_speaker_rate(target) {
        return Err(bad(format!("target sample rate {target} Hz has no simulation proof and stays locked out")));
    }
    Ok((source, target))
}

/// Resample a finite impulse response captured at `src_rate` to `dst_rate`
/// via Hann-windowed sinc interpolation, scaling by `src_rate / dst_rate` so
/// the continuous-time transfer magnitude `|H(f)|` is preserved.
fn resample_fir(src: &[f32; lsm2::PRESSURE_TAPS], src_rate: u32, dst_rate: u32) -> [f32; lsm2::PRESSURE_TAPS] {
    if src_rate == dst_rate {
        return *src;
    }
    let ratio = f64::from(src_rate) / f64::from(dst_rate);
    let cutoff = ratio.min(1.0);
    let half_win = 16usize;
    let mut out = [0.0f32; lsm2::PRESSURE_TAPS];
    for (n, slot) in out.iter_mut().enumerate() {
        let center = n as f64 * ratio;
        let lo = (center.floor() as isize - half_win as isize).max(0) as usize;
        let hi = (center.floor() as isize + half_win as isize).min((lsm2::PRESSURE_TAPS - 1) as isize) as usize;
        let mut acc = 0.0;
        for (k, &s) in src.iter().enumerate().take(hi + 1).skip(lo) {
            let x = center - k as f64;
            if x.abs() >= half_win as f64 {
                continue;
            }
            let sinc = if x.abs() < 1e-12 {
                cutoff
            } else {
                let px = std::f64::consts::PI * x;
                (cutoff * px).sin() / px
            };
            let win = 0.5 * (1.0 + (std::f64::consts::PI * x / half_win as f64).cos());
            acc += f64::from(s) * sinc * win;
        }
        *slot = (acc * ratio) as f32;
    }
    out
}

fn channels(t: &Tuning) -> Result<usize> {
    let n = t.protection.lanes.len();
    if n == 0 || n > MAX_CHANNELS {
        return Err(bad(format!("{n} unit channels; the engine supports 1..={MAX_CHANNELS}")));
    }
    Ok(n)
}

/// The compiled blob, ready to publish.
#[derive(Debug)]
pub struct Compiled {
    pub unit: UnitKind,
    pub channels: u32,
    pub sense_channels: u32,
    pub sample_rate: u32,
    /// Header fields: the board and the operating point.
    pub board: String,
    pub full_scale_mv: u32,
    /// The bundle's per-unit calibration is this Mac's and was compiled in
    /// (spp3 closed loop); `false` for open loop and for units without one.
    pub calibration: bool,
    pub blob: Vec<u8>,
}

/// Compiles a verified tuning for machine `m`.  `Err` for anything the
/// engine must not run (see the module documentation).
pub fn compile(t: &Tuning, m: &Machine, diags: &mut Diagnostics) -> Result<Compiled> {
    compile_with(t, m, Provenance::Verified, diags)
}

/// What runs ahead of the protection unit, inside the engine.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PreStageMode {
    /// Pass-through (identity): the unit protects exactly what the voicing
    /// graph sends it, which is what reaches the amps, and no crossover is
    /// declared to the kernel (the tweeters' amp high-pass stays at its safe
    /// corner). The shipped default for every unit (Plan B, 2026-11-07): the
    /// tuning's pre-stage stacked on the distribution's voicing graph applied
    /// the Mac's filtering twice and held every volume-dependent slot at its
    /// strongest cut (-16..-18 dB on the J700 at full volume), which is
    /// neither macOS parity nor a safety need. Protection, its limits and
    /// its models are unchanged.
    #[default]
    Identity,
    /// The Mac's own filtering ahead of the unit, derived from the tuning
    /// (crate::prestage), with the crossover declared to the kernel. For
    /// the differential rigs and the full macOS chain (the voicing graph
    /// must then not filter a second time).
    Tuning,
}

pub fn compile_with(t: &Tuning, m: &Machine, provenance: Provenance, diags: &mut Diagnostics) -> Result<Compiled> {
    compile_opts(t, m, provenance, PreStageMode::default(), diags)
}

pub fn compile_opts(
    t: &Tuning,
    m: &Machine,
    provenance: Provenance,
    prestage: PreStageMode,
    diags: &mut Diagnostics,
) -> Result<Compiled> {
    compile_opts_at_rate(t, m, provenance, prestage, None, diags)
}

pub fn compile_opts_at_rate(
    t: &Tuning,
    m: &Machine,
    provenance: Provenance,
    prestage: PreStageMode,
    target_rate: Option<u32>,
    diags: &mut Diagnostics,
) -> Result<Compiled> {
    let b = preflight(t, m, provenance, diags)?;
    let mut c = match t.protection.kind {
        UnitKind::Spp3 => compile_spp3(t, &b, target_rate, diags),
        UnitKind::Lsm2 => compile_lsm2(t, &b, target_rate, diags),
        UnitKind::Atsp => compile_atsp(t, &b, target_rate),
    }?;
    // Derive the interim crossover/compressor only on explicit request.
    // The default protects the actual feed from the external voicing graph;
    // deriving unused filters would still apply obsolete admission rules.
    let pre = if prestage == PreStageMode::Identity || t.protection.kind == UnitKind::Atsp {
        diags.info(
            if t.protection.kind == UnitKind::Atsp {
                "prestage-atsp-protection-only"
            } else {
                "prestage-protection-only"
            },
            "pre-stage",
            "protection-only: identity pre-stage; the external voicing graph feeds the unit",
        );
        sgv2_core::prestage::Params::identity(c.channels as usize)
    } else {
        match crate::prestage::derive(t, c.sample_rate as f64, c.channels as usize, diags) {
            Ok(pre) => pre,
            Err(e) if muted_companion(&c) => {
                diags.warn(
                    "lsid-voicing-release-gated",
                    "compile",
                    format!("pre-stage unqualified ({e}); mandatory muted companion bundle carries identity pre-stage"),
                );
                sgv2_core::prestage::Params::identity(c.channels as usize)
            }
            Err(e) => return Err(e),
        }
    };
    c.blob = sgv2_core::blob::with_prestage(&c.blob, &pre)
        .map_err(|e| bad(format!("the pre-stage does not fit the blob: {e:?}")))?;
    sgv2_core::blob::prestage(&c.blob, c.sample_rate as f64)
        .map_err(|e| bad(format!("the engine rejects the compiled pre-stage: {e:?}")))?;
    Ok(c)
}

/// Compile the same full chain as voicing-render, bound with the ordinary
/// protection payload in one blob. The protect pre-stage becomes identity:
/// applying the interim crossover/dynamics again would double the voicing.
/// Board, unit and provenance refusal rules are shared with normal compile.
pub fn compile_voicing_with(
    t: &Tuning,
    m: &Machine,
    provenance: Provenance,
    diags: &mut Diagnostics,
) -> Result<Compiled> {
    compile_voicing_at_rate(t, m, provenance, None, diags)
}

pub fn compile_voicing_at_rate(
    t: &Tuning,
    m: &Machine,
    provenance: Provenance,
    target_rate: Option<u32>,
    diags: &mut Diagnostics,
) -> Result<Compiled> {
    let b = preflight(t, m, provenance, diags)?;
    let mut c = match t.protection.kind {
        UnitKind::Spp3 => compile_spp3(t, &b, target_rate, diags),
        UnitKind::Lsm2 => compile_lsm2(t, &b, target_rate, diags),
        UnitKind::Atsp => compile_atsp(t, &b, target_rate),
    }?;
    let chain = match crate::voicing::chain::compile(t, c.sample_rate as f64, diags) {
        Ok(chain) => chain,
        Err(e) if muted_companion(&c) => {
            diags.warn("lsid-voicing-release-gated", "compile", format!("voicing unqualified ({e}); mandatory muted companion bundle has identity pre-stage and no voicing artifact"));
            return Ok(c);
        }
        Err(e) => return Err(e),
    };
    if !chain.stubs.is_empty() || !chain.unwired.is_empty() {
        let why: Vec<String> = chain
            .stubs
            .iter()
            .map(|(node, subtype)| match chain.gaps.iter().find(|(n, _)| n == node) {
                Some((_, gap)) => format!("{node} ({subtype}): {gap}"),
                None => format!("{node} ({subtype}): no box module"),
            })
            .chain(chain.unwired.iter().map(|u| format!("graph parameter {u} is not carried")))
            .collect();
        if !muted_companion(&c) {
            return Err(bad(format!(
                "the voicing chain has unimplemented boxes or graph parameters: {}",
                why.join("; ")
            )));
        }
        diags.warn("lsid-voicing-release-gated", "compile", format!("mandatory muted companion bundle has identity pre-stage and no voicing artifact: unqualified boxes {:?}, graph parameters {:?}", chain.stubs, chain.unwired));
        return Ok(c);
    }
    for (node, gap) in &chain.gaps {
        diags.warn("voicing-gap", node, gap);
    }
    let mut pre = sgv2_core::prestage::Params::identity(c.channels as usize);
    pre.flags = sgv2_core::prestage::FLAG_FROM_TUNING | sgv2_core::prestage::FLAG_EXTERNAL_VOICING;
    match sgv2_core::blob::with_prestage(&c.blob, &pre)
        .and_then(|blob| sgv2_core::blob::with_voicing(&blob, &chain.spec))
    {
        Ok(blob) => c.blob = blob,
        Err(e) if muted_companion(&c) => {
            diags.warn("lsid-voicing-release-gated", "compile", format!("voicing artifact refused ({e:?}); mandatory muted companion bundle has identity pre-stage and no voicing artifact"));
        }
        Err(e) => return Err(bad(format!("the engine rejects the compiled voicing: {e:?}"))),
    }
    Ok(c)
}

/// A voicing refusal may fall back only after proving that the *compiled*
/// governor carries the mandatory mute gate. A mutable input Tuning alone is
/// not proof, and a non-LSM2 unit can never take this path.
fn muted_companion(c: &Compiled) -> bool {
    c.unit == UnitKind::Lsm2
        && lsm2::companion::decode_blob(&c.blob)
            .ok()
            .and_then(|(_, companion)| companion)
            .is_some_and(|companion| companion.gates & lsm2::companion::UNQUALIFIED_VOICING != 0)
}

// ------------------------------------------------------------------ spp3

struct Spp3Lookup<'a> {
    t: &'a Tuning,
    sidecar: &'a crate::spp3::Sidecar,
    rate: u32,
    thermal_state_override: u32,
    /// [`Bound::calibration_trusted`]: without it no record is used.
    calibration_trusted: bool,
}

/// Refuses a strip that sets `SpeakerInputDataSourceOrder` (64005).  The
/// property orders the telemetry streams (`spV<n>`, `spI<n>`), and without
/// it unit channel `c` reads voltage at bus channel `2c` and current at
/// `2c + 1`.  Its encoding is not specified and no shipped strip sets it,
/// so it is refused rather than guessed.  It never reorders calibration.
/// TODO(SPEC): the property's encoding.
pub fn check_telemetry_order(t: &Tuning) -> Result<()> {
    match t.protection.strip_properties.iter().find(|p| p.number == PROP_SPP3_SOURCE_ORDER) {
        None => Ok(()),
        Some(p) => Err(bad(format!(
            "the strip sets SpeakerInputDataSourceOrder (64005) to {:?}; its telemetry order is not specified",
            p.value
        ))),
    }
}

impl Spp3Lookup<'_> {
    /// The factory calibration record of unit channel `ch`: SpTS record
    /// `ch`, by position.  `None` (open loop) without a valid record file
    /// or when the bundle's unit is not this Mac's; a valid file has one
    /// record per channel (checked before lookup).
    fn calibration(&self, ch: usize) -> Option<&crate::spts::Record> {
        if !self.calibration_trusted {
            return None;
        }
        self.t.spts.as_ref().filter(|s| s.checksum_valid)?.records.get(ch)
    }
}

impl spp3::TuningLookup for Spp3Lookup<'_> {
    fn channels(&self) -> usize {
        self.sidecar.num_channels
    }
    fn sample_rate(&self) -> Option<u32> {
        Some(self.rate)
    }
    fn block_frames(&self) -> Option<u32> {
        self.t.protection.block_size.filter(|b| *b > 0.0 && b.fract() == 0.0).map(|b| b as u32)
    }
    fn global(&self, key: &str) -> Option<f64> {
        if let Some(v) = self.sidecar.globals.value(key) {
            return Some(v);
        }
        let id = match key {
            "ThermalProtectionEnabled" => 0,
            "ThermalStateOverride" => return Some(f64::from(self.thermal_state_override)),
            _ => return None,
        };
        self.t.protection.state.section(SCOPE_GLOBAL, 0)?.get(id).map(f64::from)
    }
    fn channel(&self, ch: usize, key: &str) -> Option<f64> {
        let c = self.sidecar.channels.get(ch)?;
        match key {
            "SpeakerGroup" => return c.speaker_group.map(|g| g as f64),
            "IgnoreTelemetry" => return c.ignore_telemetry.map(|b| b as u8 as f64),
            "sgv2.CalPresent" => return Some(self.calibration(ch).is_some() as u8 as f64),
            "sgv2.CalR" => return self.calibration(ch).map(|r| r.r_cal_ohm),
            "sgv2.CalT" => return self.calibration(ch).map(|r| r.t_cal_c),
            _ => {}
        }
        let saved = |id: u32| self.t.protection.state.section(SCOPE_PART, ch as u32)?.get(id).map(f64::from);
        // Saved-state-only per-channel values, by the specification's names.
        let saved_only = match key {
            "PilotToneEnabled" => Some(21),
            "CLThermalFeedbackEnabled" => Some(22),
            _ => None,
        };
        if let Some(id) = saved_only {
            return saved(id);
        }
        // The sidecar applies after the saved state, so it wins; a key the
        // sidecar lacks falls back to its one-to-one saved ID.
        c.ol_thermal
            .value(key)
            .or_else(|| c.ol_disp.value(key))
            .or_else(|| c.cl.as_ref().and_then(|l| l.value(key)))
            .or_else(|| {
                let n = crate::names::SPP3_PART
                    .iter()
                    .find(|n| n.sidecar.and_then(|s| s.split_once('.')).is_some_and(|(_, k)| k == key))?;
                saved(n.id)
            })
    }
    fn source(&self, ch: usize) -> Option<u32> {
        Some(ch as u32)
    }
    fn sense(&self, ch: usize) -> Option<(u32, u32)> {
        let c = ch as u32;
        Some((2 * c + 1, 2 * c))
    }
}

/// `Thermal State Override` (64007) as the AID's property strip sets it:
/// the raw value, unset = 0 (SPEC-SPP3 section 10).  The engine applies
/// it: 2 is the cold start, every other value the hot fallback it computes
/// from the tuning.  Never synthesised: AID8/9/14/15 leave it unset.
pub fn thermal_state_override(t: &Tuning) -> Result<u32> {
    match t.protection.strip_properties.iter().find(|p| p.number == PROP_SPP3_THERMAL_STATE_OVERRIDE).map(|p| &p.value)
    {
        None => Ok(0),
        Some(PropValue::UInt32(v)) => Ok(*v),
        Some(v) => Err(bad(format!("Thermal State Override is {v:?}, not a UInt32"))),
    }
}

fn compile_spp3(t: &Tuning, b: &Bound, target_rate: Option<u32>, diags: &mut Diagnostics) -> Result<Compiled> {
    let sidecar = t.protection.spp3.as_ref().ok_or_else(|| bad("spp3 without its sidecar"))?;
    let n = channels(t)?;
    if sidecar.num_channels != n {
        return Err(bad(format!("sidecar has {} channels, the graph feeds {n}", sidecar.num_channels)));
    }
    let (_source_rate, rate) = resolve_rate(t, target_rate)?;
    let tso = thermal_state_override(t)?;
    check_telemetry_order(t)?;
    // Records bind by position, so a valid file must have exactly one per
    // channel: any other count means the records and the channels disagree,
    // and a guessed binding would seed one speaker's closed loop with
    // another's calibration.
    // (Only for calibration this Mac may use: another unit's is never read.)
    if let Some(s) = t.spts.as_ref().filter(|s| b.calibration_trusted && s.checksum_valid) {
        if s.records.len() != n {
            let ids: Vec<String> = s.records.iter().map(|r| r.data_source.to_string()).collect();
            return Err(bad(format!("SpTS has {} records ({}) for {n} unit channels", s.records.len(), ids.join(" "))));
        }
    }
    let lk = Spp3Lookup { t, sidecar, rate, thermal_state_override: tso, calibration_trusted: b.calibration_trusted };
    let p = spp3::Params::from_lookup(&lk).map_err(|e| bad(format!("spp3 parameters: {e:?}")))?;
    let calibration = (0..n).all(|c| lk.calibration(c).is_some());
    let start = if tso == SPP3_COLD_START { "cold" } else { "hot fallback" };
    diags.info("compile-start-state", "compile", format!("Thermal State Override {tso}: the {start} start state"));
    let sense = match &t.protection.telemetry {
        Some(tm) => tm.channels.unwrap_or(0),
        None => 0,
    };
    if sense != 0 && sense as usize != 2 * n {
        return Err(bad(format!("telemetry bus has {sense} channels for {n} unit channels")));
    }
    if sense == 0 {
        diags.warn("compile-no-sense", "compile", "the graph has no telemetry bus: closed loop cannot run");
    }
    // `ag` is the amp's peak volts at digital full scale (SPEC-SPP3 section
    // 4; Daybreak t-4662).
    let ag: Vec<f32> = p.ch[..n].iter().map(|c| c.ag).collect();
    let full_scale_mv = operating_point("ag", &ag)?;
    let blob =
        build_for(sgv2_core::UnitKind::Spp3, p.channels, sense, p.sample_rate, b.machine, full_scale_mv, p.as_bytes());
    spp3::Params::from_blob(&blob).map_err(|e| bad(format!("the engine rejects the compiled blob: {e:?}")))?;
    if let Some(e) = spp3::Unit::init_error(&p) {
        return Err(bad(format!("the engine would run the fail-safe: {e:?}")));
    }
    Ok(Compiled {
        unit: UnitKind::Spp3,
        channels: p.channels,
        sense_channels: sense,
        sample_rate: p.sample_rate,
        board: b.board.clone(),
        full_scale_mv,
        calibration,
        blob,
    })
}

// ------------------------------------------------------------------ lsm2

/// Saved-state IDs (specification section 9.7): the unit's own map.
pub use sgv2_core::lsm2::ids as lsm2_ids;

fn compile_lsm2(t: &Tuning, b: &Bound, target_rate: Option<u32>, diags: &mut Diagnostics) -> Result<Compiled> {
    use lsm2_ids as id;
    let n = channels(t)?;
    let (source_rate, rate) = resolve_rate(t, target_rate)?;
    let guarded = t.lsid.is_some();
    let g = t.protection.state.section(SCOPE_GLOBAL, 0).ok_or_else(|| bad("lsm2 saved state has no global section"))?;
    if !crate::param_fill::missing_base(g).is_empty() {
        if let Some(fill) = &t.lsm2_param_fill {
            if t.protection.state.sections.len() != 1 {
                return Err(bad("LSM2 fill requires one global saved-state section"));
            }
            let merged = crate::param_fill::merge(g, fill)?;
            let appended = g.params.len() + fill.len() - merged.params.len();
            if appended != 0 {
                diags.warn(
                    "lsm2-append-ids-not-compiled",
                    "compile",
                    format!(
                        "{appended} saved append-map ID(s) published by the unit are kept out of the 1,021-ID model"
                    ),
                );
            }
            let mut completed = t.clone();
            completed.protection.state.sections = vec![merged];
            completed.lsm2_param_fill = None;
            return compile_lsm2(&completed, b, target_rate, diags);
        }
    }
    if guarded || g.params.len() >= 1021 {
        if t.protection.state.sections.len() != 1 {
            return Err(bad("LSM2 requires one global saved-state section"));
        }
        lsm2::companion::validate_records(&g.params, n == 6 || g.params.len() > 1021)
            .map_err(|e| bad(format!("LSM2 saved-ID schema: {e:?}")))?;
    }
    let get = |i: u32| -> Result<f32> { g.get(i).ok_or_else(|| bad(format!("lsm2 saved ID {i} is missing"))) };
    if guarded && g.params.len() < 1021 {
        // The clean contract does not define the older model's missing or
        // renumbered fields. Keep all records behind the mandatory mute gate;
        // do not fabricate latency, coefficients or limits to fill a modern ABI.
        let mut p = lsm2::Params {
            channels: n as u32,
            sample_rate: rate,
            model_only: 1,
            enable_mitigation: u32::from(get(id::controller(id::C_ENABLE_MITIGATION))? != 0.0),
            control_power: u32::from(get(id::controller(id::C_CONTROL_POWER))? != 0.0),
            control_temperature: u32::from(get(id::controller(id::C_CONTROL_TEMPERATURE))? != 0.0),
            ..Default::default()
        };
        for (c, ch) in p.ch[..n].iter_mut().enumerate() {
            ch.source = c as u32;
            ch.volts_full_scale = get(id::channel(c as u32, id::CH_VOLTS_FS))?;
        }
        diags.warn(
            "lsm2-legacy-opaque",
            "compile",
            "legacy model fields preserved without supplying missing modern parameters; mandatory muted output",
        );
        return finish_lsm2(t, b, diags, p, false);
    }
    // A companion that is not the six-lane schema has no estimator topology,
    // so the unit never runs its estimator; beside the complete model checked
    // above it is released on that static model, which is the unit's own mode
    // when it holds no valid estimate (lsm2::companion::Companion::is_static).
    // A six-lane companion is released the same way, its topology dropped so
    // that no estimator is built, when none of its appended fields asks for a
    // mechanism the static model leaves out; otherwise it stays muted.
    // Every mechanism of that model must then be representable, exactly as
    // without a companion; only the two the companion owns (system
    // identification and closed-loop temperature) are left to it, unrun.
    let six_lane_refusals =
        if guarded && n == 6 { lsm2::companion::six_lane_static_refusals(&g.params) } else { Vec::new() };
    if !six_lane_refusals.is_empty() {
        diags.warn(
            "lsid-six-lane-unqualified",
            "compile",
            format!(
                "the six-lane model enables {}: no law for it, so the companion stays muted",
                six_lane_refusals.join(", ")
            ),
        );
    }
    let static_release = guarded && six_lane_refusals.is_empty();
    let control_power = get(id::controller(id::C_CONTROL_POWER))? != 0.0;

    let flag = |i: u32| -> Result<u32> { Ok((get(i)? != 0.0) as u32) };
    let whole = |i: u32, what: &str| -> Result<u32> {
        let v = get(i)?;
        if v < 0.0 || v.fract() != 0.0 {
            return Err(bad(format!("{what} {v} is not a selector")));
        }
        Ok(v as u32)
    };
    let refuse = |what: &str| bad(format!("{what}: the engine's payload cannot represent it (TODO(lane B))"));
    if !guarded || static_release {
        // Report the independent missing mechanisms together. Returning only
        // the first one made a new board appear to need just a prefilter when
        // its own tuning also requested an estimator and a different current
        // model. Nothing here substitutes model-only operation or drops a flag.
        //
        // For a released companion: the mid/high rail, battery and soft-knee
        // amplifier models act only on the power axis, so with ControlPower
        // off they change no gain (the engine's own rule, lsm2::Unit::new);
        // ChTuning selects the channel's thermal, electro-mechanical model, and
        // pilot bank (0..=2), whereas ChSpeakerType is the speaker family
        // selector; the admittance model's inductive branch is checked below.
        let power_axis_only = static_release && !control_power;
        let mut unsupported = Vec::new();
        if get(id::controller(id::C_USE_FAST_PEAK))? != 0.0 {
            unsupported.push("UseFastPeakSampleControl".to_owned());
        }
        if !static_release && get(id::ENABLE_CLOSED_LOOP_TEMPERATURE)? != 0.0 {
            unsupported.push("closed-loop temperature".to_owned());
        }
        if !static_release && get(id::BYPASS_SYS_ID)? != 1.0 {
            unsupported.push("system identification".to_owned());
        }
        if !power_axis_only && get(id::amp0(id::A_USE_BATTERY))? != 0.0 {
            unsupported.push("battery power model".to_owned());
        }
        if !power_axis_only && (0..4).any(|j| g.get(id::amp0(id::A_SOFT_LIMIT + j)).is_some_and(|v| v != 100.0)) {
            unsupported.push("power soft limits other than 100 %".to_owned());
        }
        let mut selected_amp_model = None;
        for c in 0..n as u32 {
            let bank = whole(id::CH_TUNING + c, "ChTuning")?;
            if bank > 2 {
                return Err(bad(format!("Ch{c}Tuning {bank} is not a bank 0..=2")));
            }
            if bank != 0 && !(static_release && bank <= 2) {
                unsupported.push(format!("Ch{c}Tuning selects bank {bank} instead of 0"));
            }
            let ty = whole(id::CH_SPEAKER_TYPE + c, "ChSpeakerType")?;
            if ty > 2 {
                return Err(bad(format!("Ch{c}SpeakerType {ty} is not a type A/B/C")));
            }
            let model_key = id::channel(c, id::CH_POWER_AMP_MODEL);
            if g.get(model_key).is_none() {
                unsupported.push(format!("channel {c} lacks saved PowerAmpModel"));
            } else {
                let model = whole(model_key, "PowerAmpModel")?;
                if model > 2 {
                    return Err(bad(format!("channel {c} PowerAmpModel {model}")));
                }
                if selected_amp_model.is_some_and(|m| m != model) {
                    let feature = "channels select different amplifier models".to_owned();
                    if !unsupported.contains(&feature) {
                        unsupported.push(feature);
                    }
                }
                selected_amp_model = Some(model);
                for (field, rail) in [(id::A_ENABLE_MID, "mid"), (id::A_ENABLE_HIGH, "high")] {
                    let key = if model == 0 { id::amp0(field) } else { id::amp(model, field - 1) };
                    if !power_axis_only && get(key)? != 0.0 {
                        let feature = format!("amplifier model {model} enables its {rail} rail");
                        if !unsupported.contains(&feature) {
                            unsupported.push(feature);
                        }
                    }
                }
            }
            for (m, manager) in [
                (id::MANAGER_ADMITTANCE, "admittance"),
                (id::MANAGER_DISPLACEMENT, "displacement"),
                (id::MANAGER_VELOCITY, "velocity"),
            ] {
                if get(id::model(m, bank, id::M_ENABLE_RES1))? == 0.0 {
                    let feature = format!("bank {bank} {manager} model without resonator 1");
                    if !unsupported.contains(&feature) {
                        unsupported.push(feature);
                    }
                }
                for (k, name) in [
                    (id::M_ENABLE_RES2, "resonator 2"),
                    (id::M_ENABLE_LR2, "LR2 inductance"),
                    (id::M_CREEP, "creep model"),
                    (id::M_USE_COMPENSATION, "model compensation"),
                    (id::M_PASSIVE_RADIATOR, "passive radiator"),
                ] {
                    let bounded = static_release && m == id::MANAGER_ADMITTANCE && k == id::M_ENABLE_LR2;
                    if !bounded && get(id::model(m, bank, k))? != 0.0 {
                        let feature = format!("bank {bank} {manager} {name}");
                        if !unsupported.contains(&feature) {
                            unsupported.push(feature);
                        }
                    }
                }
            }
        }
        if !unsupported.is_empty() {
            return Err(bad(format!("unsupported or incomplete LSM2 configuration: {}", unsupported.join("; "))));
        }
    }
    let model_only =
        (guarded || (get(id::BYPASS_SYS_ID)? == 1.0 && get(id::ENABLE_CLOSED_LOOP_TEMPERATURE)? == 0.0)) as u32;

    // The FIR bank's stage is the one the unit builds from its total Latency
    // and look-ahead, never its FilterbankLatency record: the unit runs the
    // same stage whatever that record says (a short preset leaves it out and
    // the unit publishes a value it does not run), so the derived stage is
    // used even where the published one would pass the cadence check. See
    // `lsm2::effective_filterbank_latency_ms` for the evidence.
    let speaker_response_lookahead_ms = get(id::controller(id::C_LOOKAHEAD))?;
    let filterbank_latency_ms =
        lsm2::effective_filterbank_latency_ms(get(id::controller(id::C_LATENCY))?, speaker_response_lookahead_ms, rate)
            .ok_or_else(|| bad("lsm2 Latency and look-ahead give no filterbank stage"))?;
    if g.get(id::controller(id::C_FILTERBANK_LATENCY)) != Some(filterbank_latency_ms) {
        diags.info(
            "lsm2-filterbank-latency-derived",
            "compile",
            "FilterbankLatency is not the stage the unit runs: compiled the stage its total Latency and look-ahead give",
        );
    }
    let mut p = lsm2::Params {
        channels: n as u32,
        sample_rate: rate,
        enable_mitigation: flag(id::controller(id::C_ENABLE_MITIGATION))?,
        control_sample_peak: flag(id::controller(id::C_CONTROL_SAMPLE_PEAK))?,
        control_displacement: flag(id::controller(id::C_CONTROL_DISPLACEMENT))?,
        control_velocity: flag(id::controller(id::C_CONTROL_VELOCITY))?,
        control_power: flag(id::controller(id::C_CONTROL_POWER))?,
        control_temperature: flag(id::controller(id::C_CONTROL_TEMPERATURE))?,
        link_slow_gains: flag(id::controller(id::C_LINK_SLOW))?,
        unlink_temperature_gains: flag(id::controller(id::C_UNLINK_TEMPERATURE))?,
        model_only,
        attack_time_ms: get(id::controller(id::C_ATTACK))?,
        fast_release_time_ms: get(id::controller(id::C_FAST_RELEASE))?,
        slow_release_time_ms: get(id::controller(id::C_SLOW_RELEASE))?,
        low_band_release_time_ms: get(id::controller(id::C_LOW_BAND_RELEASE))?,
        filterbank_latency_ms,
        speaker_response_lookahead_ms,
        power_time_scale_s: [0.0; 4],
        power_hard_limit_w: [0.0; 4],
        power_soft_limit_pct: [0.0; 4],
        // spec 6.1: a legacy payload without the field maps it to 1
        power_budgets_scale: g.get(id::controller(id::C_POWER_BUDGETS_SCALE)).unwrap_or(1.0),
        // the six-lane schema's appended controller field 27; absent from
        // the base schema, where the temperature candidate has no floor
        temperature_rate_factor: g
            .get(id::controller(lsm2::companion::extension::CONTROLLER_TEMPERATURE_RATE_FACTOR))
            .unwrap_or(0.0),
        max_power_attenuation_db: get(id::amp0(id::A_MAX_ATTENUATION))?,
        low_rail_idle_power_w: 0.0,
        low_rail_power_ratio: 0.0,
        other_power_features: 0,
        // The masker's bucket lattice is not in the tuning: the installer
        // extracts it from the Mac's own macOS into the bundle, and
        // Tuning::load has checked it (crate::lattice). A bundle without
        // one (warned at load) gives no masking credit: the velocity limit
        // stays at VelocityLimit0.
        mask_lattice_len: if t.mask_lattice.is_some() { crate::lattice::ENTRIES as u32 } else { 0 },
        mask_lattice: t.mask_lattice.unwrap_or([0; crate::lattice::ENTRIES]),
        // Platform runtime budgets (property 64008): the supervisor fills
        // them; the bundle has none.
        runtime_budget_present: 0,
        runtime_budget_w: [0.0; 4],
        ch: [lsm2::ChannelParams::default(); MAX_CHANNELS],
    };
    for j in 0..4u32 {
        p.power_time_scale_s[j as usize] = get(id::amp0(id::A_TIME_SCALE + j))?;
        p.power_hard_limit_w[j as usize] = get(id::amp0(id::A_HARD_LIMIT + j))?;
        p.power_soft_limit_pct[j as usize] = get(id::amp0(id::A_SOFT_LIMIT + j))?;
    }
    let mut amp_model = None;
    let pressure = pressure_records(guarded, pressure_record_count(t), &lane_sides(t, n));
    for c in 0..n as u32 {
        let bank = whole(id::CH_TUNING + c, "ChTuning")?;
        if bank > if guarded { 2 } else { 0 } {
            return Err(refuse(&format!("Ch{c}Tuning selects a bank other than 0 (TODO(SPEC) banks)")));
        }
        let ty = whole(id::CH_SPEAKER_TYPE + c, "ChSpeakerType")?;
        if ty > 2 {
            return Err(bad(format!("Ch{c}SpeakerType {ty} is not a type A/B/C")));
        }
        if get(id::thermal(bank, id::T_ENABLE))? == 0.0 {
            return Err(bad(format!("channel {c}'s thermal bank {bank} is disabled")));
        }
        for m in [id::MANAGER_ADMITTANCE, id::MANAGER_DISPLACEMENT, id::MANAGER_VELOCITY] {
            let f = |k: u32| get(id::model(m, bank, k));
            if !guarded && f(id::M_ENABLE_RES1)? == 0.0 {
                return Err(refuse(&format!("channel {c} model without resonator 1")));
            }
            for (k, what) in [
                (id::M_ENABLE_RES2, "resonator 2"),
                (id::M_ENABLE_LR2, "LR2 inductance"),
                (id::M_CREEP, "creep model"),
                (id::M_USE_COMPENSATION, "compensation"),
                (id::M_PASSIVE_RADIATOR, "passive radiator"),
            ] {
                if !guarded && f(k)? != 0.0 {
                    return Err(refuse(&format!("channel {c} model enables {what}")));
                }
            }
        }
        // Spec 15.1: a manager whose UseGenericModelParametersRdc or
        // ...Resonator1 flag is set takes that part from the family row
        // embedded in the preset, its first mechanical row (the bank's
        // impedance block); later writes of the manager's own fields do not
        // move it (rig law 1).
        let row = |m: u32, t: u32| -> Result<[f32; 5]> {
            let f = |k: u32| get(id::model(m, t, k));
            Ok([f(id::M_RDC)?, f(id::M_BL)?, f(id::M_MMS_G)? * 1e-3, f(id::M_RMS)?, f(id::M_KMS)?])
        };
        let family = row(id::MANAGER_IMPEDANCE, bank)?;
        let mut model_generic = 0u32;
        let mut explicit = [[0.0f32; 5]; 3];
        use sgv2_core::lsm2::generic as gen;
        for (mi, (m, rdc_bit, res_bit)) in [
            (id::MANAGER_ADMITTANCE, gen::ADM_RDC, gen::ADM_RES1),
            (id::MANAGER_DISPLACEMENT, gen::DISP_RDC, gen::DISP_RES1),
            (id::MANAGER_VELOCITY, gen::VEL_RDC, gen::VEL_RES1),
        ]
        .into_iter()
        .enumerate()
        {
            explicit[mi] = row(m, bank)?;
            if get(id::model(m, bank, id::M_USE_GENERIC_RDC))? != 0.0 {
                model_generic |= rdc_bit;
            }
            if get(id::model(m, bank, id::M_USE_GENERIC_RES1))? != 0.0 {
                model_generic |= res_bit;
            }
        }
        let th = |k: u32| get(id::thermal(bank, k));
        let ch = |k: u32| get(id::channel(c, k));
        let model = whole(id::channel(c, id::CH_POWER_AMP_MODEL), "PowerAmpModel")?;
        if model > 2 {
            return Err(bad(format!("channel {c} PowerAmpModel {model}")));
        }
        if !guarded && amp_model.is_some_and(|m| m != model) {
            return Err(refuse("channels select different amplifier models"));
        }
        amp_model = Some(model);
        let arr = |k0: u32, out: &mut [f32]| -> Result<()> {
            for (j, o) in out.iter_mut().enumerate() {
                *o = ch(k0 + j as u32)?;
            }
            Ok(())
        };
        let mut x = lsm2::ChannelParams {
            source: c,
            volts_full_scale: ch(id::CH_VOLTS_FS)?,
            parasitic_resistance: ch(id::CH_PARASITIC)?,
            model_generic,
            family,
            explicit,
            rth_vc: th(id::T_RTH_VC)?,
            tau_vc: th(id::T_TAU_VC)?,
            rth_mag: th(id::T_RTH_MG)?,
            tau_mag: th(id::T_TAU_MG)?,
            ambient: th(id::T_AMBIENT)?,
            amplitude_limit: ch(id::CH_AMPLITUDE_LIMIT)?,
            displacement_limit: ch(id::CH_DISPLACEMENT_LIMIT)?,
            mask_band_hz: [ch(id::CH_MASK_BAND_MIN)?, ch(id::CH_MASK_BAND_MAX)?],
            mask_attack_s: ch(id::CH_MASK_ATTACK)?,
            mask_release_s: ch(id::CH_MASK_RELEASE)?,
            mask_attack_fast_s: ch(id::CH_MASK_ATTACK_FAST_MS)? * 1e-3,
            mask_attack_range_db: ch(id::CH_MASK_ATTACK_RANGE)?,
            max_velocity_attenuation_db: ch(id::CH_MAX_VELOCITY_ATTEN)?,
            velocity_ignore_low_band: flag(id::channel(c, id::CH_VELOCITY_IGNORE_LOW))?,
            velocity_ignore_high_band: flag(id::channel(c, id::CH_VELOCITY_IGNORE_HIGH))?,
            temperature_soft_limit: ch(id::CH_TEMP_SOFT)?,
            temperature_hard_limit: ch(id::CH_TEMP_HARD)?,
            temperature_headroom: ch(id::CH_TEMP_HEADROOM)?,
            max_temperature_attenuation_db: ch(id::CH_MAX_TEMP_ATTEN)?,
            bandwidth: whole(id::channel(c, id::CH_BANDWIDTH), "Bandwidth")?,
            ..lsm2::ChannelParams::default()
        };
        // CompensateResonators: the type's acceleration-manager block that sets
        // UseCompensation runs the resonator compensation ahead of the limiter.
        // Its model resolves against the block's generic flags like the other
        // managers' (spec 15.1); a block whose model the single-resonator
        // transfer cannot represent is refused.
        if get(id::controller(id::C_COMPENSATE_RESONATORS))? != 0.0 {
            let m = id::MANAGER_ACCELERATION;
            let k = |o: u32| get(id::model(m, bank, o));
            if k(id::M_USE_COMPENSATION)? != 0.0 {
                if k(id::M_ENABLE_RES1)? == 0.0 {
                    return Err(refuse(&format!("channel {c} compensation without resonator 1")));
                }
                for (o, what) in [
                    (id::M_ENABLE_RES2, "resonator 2"),
                    (id::M_ENABLE_LR2, "LR2 inductance"),
                    (id::M_CREEP, "creep model"),
                    (id::M_PASSIVE_RADIATOR, "passive radiator"),
                ] {
                    if k(o)? != 0.0 {
                        return Err(refuse(&format!("channel {c} compensation with {what}")));
                    }
                }
                let own = row(m, bank)?;
                let rdc = if k(id::M_USE_GENERIC_RDC)? != 0.0 { family[0] } else { own[0] };
                let res1 = if k(id::M_USE_GENERIC_RES1)? != 0.0 { family } else { own };
                x.compensation = [
                    1.0,
                    k(id::M_DESIRED_RESONATOR_HZ)?,
                    k(id::M_DESIRED_RESONATOR_Q)?,
                    k(id::M_MAX_DC_BOOST_DB)?,
                    k(id::M_MAX_RESONANCE_CUT_DB)?,
                    rdc,
                    res1[1],
                    res1[2],
                    res1[3],
                    res1[4],
                ];
            }
        }
        // rig law 6: the peak axis reserves the bank's pilot amplitude
        // (PilotToneAmplitude_dB, offset 2 of the bank's pilot block)
        let pilot_db = get(id::PILOT[bank.min(2) as usize] + id::P_AMPLITUDE_DB)?;
        x.pilot_reserve = libm_pow10(f64::from(pilot_db) / 20.0) as f32;
        x.resolve_models();
        if static_release && get(id::model(id::MANAGER_ADMITTANCE, bank, id::M_ENABLE_LR2))? != 0.0 {
            // A generic flag selects the bank's impedance block's branch as
            // well as the admittance block's. When all selected blocks agree
            // and the passive LR2 branch yields a strictly stable, passive
            // discrete admittance cascade across all supported stream rates,
            // model the LR2 branch directly in the current filter. Otherwise
            // fall back to scaling the single-biquad current model by the
            // conservative worst-case bound (lr2_admittance_bound).
            let generic = get(id::model(id::MANAGER_ADMITTANCE, bank, id::M_USE_GENERIC_LR2))? != 0.0;
            let blocks: &[u32] =
                if generic { &[id::MANAGER_ADMITTANCE, id::MANAGER_IMPEDANCE] } else { &[id::MANAGER_ADMITTANCE] };
            let mut bound = 1.0f32;
            let mut branches = Vec::with_capacity(blocks.len());
            for &src in blocks {
                let branch = [
                    get(id::model(src, bank, id::M_LR2_R2))?,
                    get(id::model(src, bank, id::M_LR2_LE))?,
                    get(id::model(src, bank, id::M_LR2_L2))?,
                ];
                let Some(k) = lr2_admittance_bound(&x, branch) else {
                    return Err(bad(format!(
                        "channel {c}'s admittance inductance is not a passive resistive-inductive branch, \
                         which the current model cannot bound"
                    )));
                };
                bound = bound.max(k);
                branches.push(branch);
            }
            const RATES: [f64; 6] = [44_100.0, 48_000.0, 88_200.0, 96_000.0, 176_400.0, 192_000.0];
            let first = branches[0];
            let active = first[1] > 0.0 || (first[0] > 0.0 && first[2] > 0.0);
            let same = branches.iter().all(|&b| b == first);
            let modeled = active
                && same
                && RATES.iter().all(|&rate| {
                    lsm2::lr2_current_sections(
                        f64::from(x.rdc),
                        f64::from(x.bl),
                        f64::from(x.mms_kg),
                        f64::from(x.rms),
                        f64::from(x.kms),
                        [f64::from(first[0]), f64::from(first[1]), f64::from(first[2])],
                        rate,
                    )
                    .is_some()
                });
            if modeled {
                x.lr2 = first;
                x.admittance_bound = 1.0;
                diags.info(
                    "lsm2-lr2-modeled",
                    "compile",
                    format!("channel {c}: modeling the passive LR2 admittance inductance branch directly"),
                );
            } else {
                x.lr2 = [0.0; 3];
                x.admittance_bound = bound;
                if bound == 1.0 {
                    diags.info(
                        "lsm2-lr2-bounded",
                        "compile",
                        format!(
                            "channel {c}: the current model leaves out the admittance inductance, which only lowers the power it models"
                        ),
                    );
                } else {
                    diags.info(
                        "lsm2-lr2-bounded",
                        "compile",
                        format!(
                            "channel {c}: the current model leaves out the admittance inductance, which would raise the power \
                             by up to a factor {bound}: the current model is scaled by it, so the modeled power stays at or above"
                        ),
                    );
                }
            }
        }
        arr(id::CH_VELOCITY_LIMIT0, &mut x.velocity_limit)?;
        arr(id::CH_MASK_ENERGY0, &mut x.mask_energy_db)?;
        arr(id::CH_BAND_CENTER0, &mut x.band_center_hz)?;
        if let Some(fir) = pressure[c as usize].and_then(|r| pressure_response(t, r, diags)) {
            x.pressure_taps = lsm2::PRESSURE_TAPS as u32;
            x.pressure_fir = resample_fir(&fir, source_rate, rate);
        }
        p.ch[c as usize] = x;
    }
    let model = amp_model.unwrap_or(0);
    let (idle, ratio, mid, high) = if model == 0 {
        (id::amp0(id::A_LOW_IDLE), id::amp0(id::A_LOW_RATIO), id::amp0(id::A_ENABLE_MID), id::amp0(id::A_ENABLE_HIGH))
    } else {
        // Models 1 and 2 have the same fields one slot earlier.
        let m = |k: u32| id::amp(model, k - 1);
        (m(id::A_LOW_IDLE), m(id::A_LOW_RATIO), m(id::A_ENABLE_MID), m(id::A_ENABLE_HIGH))
    };
    if !guarded && (get(mid)? != 0.0 || get(high)? != 0.0) {
        return Err(refuse("the amplifier model enables a mid or high rail"));
    }
    p.low_rail_idle_power_w = get(idle)?;
    p.low_rail_power_ratio = get(ratio)?;
    p.other_power_features = (get(mid)? != 0.0) as u32
        | ((get(high)? != 0.0) as u32) << 1
        | ((get(id::amp0(id::A_USE_BATTERY))? != 0.0) as u32) << 2;
    finish_lsm2(t, b, diags, p, static_release)
}

/// The admittance bound for a current model that leaves out its inductive
/// branch: the smallest binary32 factor `k >= 1` with `k Re Y` of the model
/// without the branch at or above `Re Y` with it at every frequency up to
/// Nyquist at the highest stream rate the unit runs at
/// ([`lsm2::MAX_STREAM_RATE`], whatever the tuning's own rate); `None` for a
/// branch that is not passive (a negative or
/// non-finite field). The power path integrates `u * i` with `i` from the
/// admittance model, so for any signal scaling the current model by `k`
/// keeps the modeled electrical power at or above the full model's. `k` is
/// exactly 1 where leaving the branch out already only lowers `Re Y`. The
/// branch is `Z = j w Le + (R2 * j w L2) / (R2 + j w L2)` in series with
/// `Rdc` and the first resonator's motional impedance
/// `Bl^2 / (Rms + j w Mms + Kms / (j w))`.
fn lr2_admittance_bound(c: &lsm2::ChannelParams, [r2, le, l2]: [f32; 3]) -> Option<f32> {
    let (r2, le, l2) = (f64::from(r2), f64::from(le), f64::from(l2));
    if ![r2, le, l2].iter().all(|v| v.is_finite() && *v >= 0.0) {
        return None;
    }
    let (rdc, bl, m, rms, k) =
        (f64::from(c.rdc), f64::from(c.bl), f64::from(c.mms_kg), f64::from(c.rms), f64::from(c.kms));
    let div = |(a, b): (f64, f64), (c, d): (f64, f64)| {
        let n = c * c + d * d;
        ((a * c + b * d) / n, (b * c - a * d) / n)
    };
    // Re Y with the branch over Re Y without it, at log10 frequency x
    let ratio = |x: f64| {
        let w = 2.0 * core::f64::consts::PI * 10f64.powf(x);
        let motional = div((bl * bl, 0.0), (rms, w * m - k / w));
        let base = (rdc + motional.0, motional.1);
        let parallel = if r2 == 0.0 || l2 == 0.0 { (0.0, 0.0) } else { div((0.0, r2 * w * l2), (r2, w * l2)) };
        let full = (base.0 + parallel.0, base.1 + w * le + parallel.1);
        div((1.0, 0.0), full).0 / div((1.0, 0.0), base).0
    };
    const POINTS: usize = 4096;
    let (lo, hi) = (0.0f64, (f64::from(lsm2::MAX_STREAM_RATE) / 2.0).log10());
    let x = |j: usize| lo + (hi - lo) * j as f64 / (POINTS - 1) as f64;
    let (mut best, mut at) = (f64::NEG_INFINITY, 0);
    for j in 0..POINTS {
        let r = ratio(x(j));
        if !r.is_finite() {
            return None;
        }
        if r > best {
            (best, at) = (r, j);
        }
    }
    // the grid's largest point, refined between its neighbours (the ratio
    // is smooth and has one maximum there)
    let (mut a, mut b) = (x(at.saturating_sub(1)), x((at + 1).min(POINTS - 1)));
    for _ in 0..100 {
        let (m1, m2) = (a + (b - a) / 3.0, b - (b - a) / 3.0);
        if ratio(m1) < ratio(m2) {
            a = m1;
        } else {
            b = m2;
        }
    }
    let best = best.max(ratio(0.5 * (a + b)));
    if best <= 1.0 + 1e-9 {
        return Some(1.0);
    }
    let mut bound = best as f32;
    if f64::from(bound) < best {
        bound = f32::from_bits(bound.to_bits() + 1);
    }
    Some(bound)
}

fn finish_lsm2(t: &Tuning, b: &Bound, diags: &mut Diagnostics, p: lsm2::Params, release: bool) -> Result<Compiled> {
    let n = p.channels as usize;
    let guarded = t.lsid.is_some();
    let g = t.protection.state.global().ok_or_else(|| bad("LSM2 global state missing"))?;
    // VoltsFullScale is peak volts (KERNEL.md 2.3).
    let vfs: Vec<f32> = p.ch[..n].iter().map(|c| c.volts_full_scale).collect();
    let full_scale_mv = operating_point("VoltsFullScale", &vfs)?;
    let mut payload = p.as_bytes().to_vec();
    if let Some(lsid) = &t.lsid {
        use lsm2::companion::{Companion, LEGACY_ESTIMATOR, UNQUALIFIED_FLOW, UNQUALIFIED_MODEL, UNQUALIFIED_VOICING};
        let flow = t.protection.property_files.iter().find(|f| f.number == 6632);
        if n == 6 {
            let records = flow
                .and_then(|f| f.value.as_dict())
                .and_then(|d| d.get("ChannelData"))
                .and_then(|v| v.as_array())
                .ok_or_else(|| bad("six-channel flow dictionary missing"))?;
            if records.len() != 2 || records.iter().any(|r| r.as_dict().is_none()) {
                return Err(bad("six-channel flow requires two side/role records"));
            }
        }
        let property_64004 = t
            .protection
            .strip_properties
            .iter()
            .find(|p| p.number == 64004)
            .and_then(|p| if let PropValue::UInt32(v) = p.value { Some(v) } else { None })
            .unwrap_or(0);
        let companion = Companion {
            gates: if release {
                0
            } else {
                UNQUALIFIED_VOICING
                    | if n == 6 { UNQUALIFIED_FLOW | UNQUALIFIED_MODEL } else { LEGACY_ESTIMATOR | UNQUALIFIED_MODEL }
            },
            channels: n as u32,
            lsm2_records: g.params.clone(),
            lsid_records: lsid.state.global().ok_or_else(|| bad("LSID global state missing"))?.params.clone(),
            // a released companion's estimator is never built: no topology
            topology: if release { None } else { lsid.topology },
            flow: flow.map(|f| crate::plist::binary::write(&f.value)).unwrap_or_default(),
            property_64004,
            flow_roles: if n == 6 { Companion::six_flow_roles() } else { [[0; 2]; 6] },
            systems: if n == 6 { Companion::six_systems() } else { [0; MAX_CHANNELS] },
        };
        if let Some(why) = companion.geometry_error() {
            return Err(bad(why));
        }
        if release && !companion.is_static() {
            return Err(bad("the released LSID companion is not the static class"));
        }
        payload.extend_from_slice(&companion.encode().map_err(|e| bad(format!("LSID companion bundle: {e:?}")))?);
        if release {
            diags.warn(
                "lsid-static-release",
                "compile",
                "the LSID estimator is not run: the single LSM2 unit protects on its complete static model, the unit's own mode without a valid estimate (open-loop temperature, no measured power)",
            );
        } else {
            diags.warn("lsm2-release-gated", "compile", "unqualified companion/model/flow laws: output MUTED by the single governing LSM2 unit; static saved model retained, adaptation disabled");
        }
    }
    let sense_channels = if guarded { 2 * p.channels } else { 0 };
    let blob = build_for(
        sgv2_core::UnitKind::Lsm2,
        p.channels,
        sense_channels,
        p.sample_rate,
        b.machine,
        full_scale_mv,
        &payload,
    );
    lsm2::Unit::from_blob(&blob).map_err(|e| bad(format!("the engine rejects the compiled blob: {e:?}")))?;
    if !guarded {
        if let Some(e) = lsm2::Unit::init_error(&p) {
            return Err(bad(format!("the engine would run the fail-safe: {e:?}")));
        }
    }
    Ok(Compiled {
        unit: UnitKind::Lsm2,
        channels: p.channels,
        sense_channels,
        sample_rate: p.sample_rate,
        board: b.board.clone(),
        full_scale_mv,
        calibration: false,
        blob,
    })
}

fn libm_pow10(x: f64) -> f64 {
    10f64.powf(x)
}

/// The number of `ChannelData` records in property 6632, 0 without one.
fn pressure_record_count(t: &Tuning) -> usize {
    t.protection
        .property_files
        .iter()
        .find(|f| f.number == 6632)
        .and_then(|f| f.value.as_dict())
        .and_then(|d| d.get("ChannelData"))
        .and_then(|v| v.as_array())
        .map_or(0, |a| a.len())
}

/// The source channel feeding each of the unit's `n` lanes, when every
/// lane starts at the same graph input port; `None` otherwise.
fn lane_sides(t: &Tuning, n: usize) -> Vec<Option<u32>> {
    let lanes = &t.protection.lanes;
    let one_source = lanes.len() == n
        && lanes.iter().all(|l| (&l.origin.node, l.origin.port) == (&lanes[0].origin.node, lanes[0].origin.port));
    (0..n).map(|c| one_source.then(|| lanes[c].origin.channel)).collect()
}

/// Which `ChannelData` record of property 6632 each lane takes its
/// `PressureResponse` from, chosen by the tuning's structure (never by
/// board):
/// - without an LSID companion, one record per lane: lane `c` takes
///   record `c`;
/// - with a companion and two records, when one two-channel source feeds
///   the lanes and each source channel feeds exactly two of them (a
///   woofer and a tweeter per side, four lanes): the records are per side,
///   so a lane takes the record of the source channel that feeds it. Each
///   record also carries its side's tweeter fields. The native unit's
///   output matches with a record on every lane, not with records on the
///   woofer lanes only (speakerguardd#185);
/// - any other tuning with a companion (six lanes, other record counts,
///   other sources): no record, so no masking path, as before. Nothing
///   has been measured for those layouts.
fn pressure_records(guarded: bool, records: usize, sides: &[Option<u32>]) -> Vec<Option<usize>> {
    if !guarded {
        return (0..sides.len()).map(Some).collect();
    }
    let per_side = |s: u32| sides.iter().filter(|&&x| x == Some(s)).count();
    if records == 2 && sides.iter().all(|s| matches!(s, Some(0 | 1))) && per_side(0) == 2 && per_side(1) == 2 {
        return sides.iter().map(|s| s.map(|s| s as usize)).collect();
    }
    vec![None; sides.len()]
}

/// Property 6632's `ChannelData[c].PressureResponse` (spec 9.8): 1,024
/// little-endian Float32 FIR taps. `None` (with a warning) when the strip
/// sets no 6632 or the entry is missing or malformed: the unit then runs
/// without the masking path, which the spec calls nonfatal but not
/// graph-conformant.
fn pressure_response(t: &Tuning, c: usize, diags: &mut Diagnostics) -> Option<[f32; lsm2::PRESSURE_TAPS]> {
    let Some(f) = t.protection.property_files.iter().find(|f| f.number == 6632) else {
        diags.warn(
            "lsm2-6632-absent",
            "compile",
            "the strip sets no property 6632: no pressure response, no masking path (not graph-conformant)",
        );
        return None;
    };
    let data = f
        .value
        .as_dict()
        .and_then(|d| d.get("ChannelData"))
        .and_then(|v| v.as_array())
        .and_then(|a| a.get(c))
        .and_then(|e| e.as_dict())
        .and_then(|e| e.get("PressureResponse"))
        .and_then(|v| v.as_data());
    match data {
        Some(b) if b.len() == 4 * lsm2::PRESSURE_TAPS => {
            let mut fir = [0.0f32; lsm2::PRESSURE_TAPS];
            for (o, w) in fir.iter_mut().zip(b.chunks_exact(4)) {
                *o = f32::from_le_bytes([w[0], w[1], w[2], w[3]]);
            }
            if fir.iter().all(|v| v.is_finite()) {
                return Some(fir);
            }
            diags.warn(
                "lsm2-6632-pressure",
                &f.path,
                format!("ChannelData[{c}].PressureResponse has a non-finite tap"),
            );
            None
        }
        _ => {
            diags.warn(
                "lsm2-6632-pressure",
                &f.path,
                format!("ChannelData[{c}].PressureResponse is missing or not {} taps", lsm2::PRESSURE_TAPS),
            );
            None
        }
    }
}

// ------------------------------------------------------------------ atsp

fn compile_atsp(t: &Tuning, b: &Bound, target_rate: Option<u32>) -> Result<Compiled> {
    let n = channels(t)?;
    let (_source_rate, rate) = resolve_rate(t, target_rate)?;
    if rate != QUALIFIED_SPEAKER_RATE {
        return Err(bad(format!(
            "atsp stays locked to {QUALIFIED_SPEAKER_RATE} Hz (hardware is 48 kHz only and SPEC-ATSP Float32 dezipper is qualified at 48 kHz)"
        )));
    }
    // A graph without a reblocker runs the unit on the host's block: 0.
    let block = match t.protection.block_size {
        None => 0,
        Some(b) if b > 0.0 && b.fract() == 0.0 => b as u32,
        Some(b) => return Err(bad(format!("atsp block size {b}"))),
    };
    let g = t.protection.state.section(SCOPE_GLOBAL, 0).ok_or_else(|| bad("atsp saved state has no global section"))?;
    let get = |i: u32| -> Result<f32> { g.get(i).ok_or_else(|| bad(format!("atsp saved ID {i} is missing"))) };
    let mut p = atsp::Params {
        channels: n as u32,
        sample_rate: rate,
        block_frames: block,
        bypass: (get(0)? != 0.0) as u32,
        gain_link_all: (get(40)? != 0.0) as u32,
        slot: [atsp::Slot::default(); 3],
    };
    // Parameter 0 bypasses the unit: its output is a bit-exact copy with no
    // protection at all.  A protection engine must not run so, as spp3
    // refuses `ThermalProtectionEnabled = 0` and lsm2 `EnableMitigation =
    // 0`; no shipped preset sets it.
    if p.bypass != 0 {
        return Err(bad("the preset bypasses atsp (parameter 0 is set): no protection, so it must not run"));
    }
    for s in 0..3u32 {
        let b = 1 + 13 * s;
        let mask = get(b + 12)?;
        if mask < 0.0 || mask.fract() != 0.0 || mask > 65535.0 {
            return Err(bad(format!("slot {s} channel assignment {mask} is not a 16-bit mask")));
        }
        p.slot[s as usize] = atsp::Slot {
            channel_mask: mask as u32,
            gain_link: (get(b + 11)? != 0.0) as u32,
            amplifier_sensitivity: get(b)?,
            rdc: get(b + 1)?,
            rth_vc: get(b + 2)?,
            tau_vc: get(b + 3)?,
            rth_mg: get(b + 4)?,
            tau_mg: get(b + 5)?,
            ambient: get(b + 6)?,
            temperature_limit: get(b + 7)?,
            attack_ms: get(b + 8)?,
            release_ms: get(b + 9)?,
            hard_limit_headroom: get(b + 10)?,
        };
    }
    // `Amplifier sensitivity [V/Fs]` of each slot that drives a channel.
    let sens: Vec<f32> = p.slot.iter().filter(|s| s.channel_mask != 0).map(|s| s.amplifier_sensitivity).collect();
    let full_scale_mv = operating_point("Amplifier sensitivity", &sens)?;
    let blob =
        build_for(sgv2_core::UnitKind::Atsp, p.channels, 0, p.sample_rate, b.machine, full_scale_mv, p.as_bytes());
    atsp::Params::from_blob(&blob).map_err(|e| bad(format!("the engine rejects the compiled blob: {e:?}")))?;
    if let Some(e) = atsp::Unit::init_error(&p) {
        return Err(bad(format!("the engine would run the fail-safe: {e:?}")));
    }
    Ok(Compiled {
        unit: UnitKind::Atsp,
        channels: p.channels,
        sense_channels: 0,
        sample_rate: p.sample_rate,
        board: b.board.clone(),
        full_scale_mv,
        calibration: false,
        blob,
    })
}

#[cfg(test)]
mod pressure_record_tests {
    use super::pressure_records;

    #[test]
    fn unguarded_lanes_take_their_own_record() {
        assert_eq!(
            pressure_records(false, 4, &[Some(0), Some(1), Some(0), Some(1)]),
            [Some(0), Some(1), Some(2), Some(3)]
        );
        // the record count and the routing do not matter without a companion
        assert_eq!(pressure_records(false, 0, &[None, None]), [Some(0), Some(1)]);
    }

    #[test]
    fn guarded_four_lanes_take_their_side_record() {
        // woofer L, woofer R, tweeter L, tweeter R (J713/J813 routing)
        assert_eq!(
            pressure_records(true, 2, &[Some(0), Some(1), Some(0), Some(1)]),
            [Some(0), Some(1), Some(0), Some(1)]
        );
        // the side comes from the routing, not the lane index
        assert_eq!(
            pressure_records(true, 2, &[Some(0), Some(0), Some(1), Some(1)]),
            [Some(0), Some(0), Some(1), Some(1)]
        );
    }

    #[test]
    fn other_guarded_layouts_get_no_record() {
        let six = [Some(0), Some(1), Some(0), Some(1), Some(0), Some(1)];
        assert_eq!(pressure_records(true, 2, &six), [None; 6]);
        let four = [Some(0), Some(1), Some(0), Some(1)];
        for records in [0, 1, 3, 4] {
            assert_eq!(pressure_records(true, records, &four), [None; 4], "{records} records");
        }
        for sides in [
            [Some(0), Some(1), None, Some(1)],
            [Some(0), Some(0), Some(0), Some(1)],
            [Some(0), Some(1), Some(2), Some(3)],
        ] {
            assert_eq!(pressure_records(true, 2, &sides), [None; 4], "{sides:?}");
        }
        assert_eq!(pressure_records(true, 2, &[Some(0), Some(1)]), [None; 2]);
    }
}
