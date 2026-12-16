// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! The microphone blob: a versioned, CRC-checked encoding of [`Params`],
//! bound to the Mac it was compiled for. No native layout, pointers or
//! runtime state are serialized. Integers are u32 and floats IEEE f64,
//! little endian. Changing the layout requires a version bump. Decoding
//! allocates and belongs outside the real-time callback.
//!
//! ```text
//! 0   magic "SGV2MIC\0"          28  machine (8 bytes, ASCII, NUL-padded)
//! 8   version                    36  acoustic id
//! 12  flags (bit 0: partial)     40  unit (32 bytes: the unit hash, or zero)
//! 16  sample rate                72  payload length
//! 20  microphones                76  payload
//! 24  latency, frames            ..  CRC-32 of everything before it
//! ```
//!
//! `machine` is the board the speaker blob names (`crate::blob::machine_field`),
//! `unit` the raw SHA-256 the speaker bundle's `unit_id` spells in hex
//! (zero when the bundle names no unit). The payload holds the pre stages,
//! the transform, the beam, the reference beams, the frequency stages and
//! the post stages. A [`Stage::Graph`] is the
//! subset of a voicing chain Spec the microphone compiler emits: filter
//! nodes at a fixed state (sections, gain, level-dependent slots; no
//! volume automation) and sum nodes, with no graph links or relays.
//!
//! Stage tags: 1 gain, 2 DC blocker, 3 graph, 4 identity, 5 suppressor,
//! 6 frequency-placed suppressor (the fields of 5), 7 delay (frames). Tags
//! 6 and 7 came later within version 2: a decoder that predates them
//! refuses a blob holding one (an unknown stage), and decodes every other
//! blob as before, since no older stage's encoding changed.

use super::blend::BlendLaw;
use super::sens::Sens;
use super::{Beam, FreqStage, Params, Stage, Stft, Window, MAX_MICS, MAX_STAGES};
use crate::blob::{crc32, BlobError, MACHINE_LEN};
use crate::prestage::{Channel, DynamicAt, DynamicFilter, DynamicKind, Section, MAX_DYNAMIC_FILTERS, MAX_SECTIONS};
use crate::voicing::chain::{Kind, NodeSpec, Source, Spec, Tone, MAX_NODES};
use crate::MAX_CHANNELS;
use alloc::vec::Vec;

pub const MAGIC: [u8; 8] = *b"SGV2MIC\0";
/// 2: the suppressor stage, the quadrant window, reference beams and
/// frequency stages.
pub const VERSION: u32 = 2;
pub const HEADER_LEN: usize = 76;
pub const MAX_BYTES: usize = 4 * 1024 * 1024;
pub const FLAG_PARTIAL: u32 = 1;
/// The suppressor order that older blobs carried; written into the reserved
/// word so that older decoders still accept new blobs.
const LEGACY_SENS_ORDER: usize = 48;
pub const UNIT_LEN: usize = 32;

/// What the blob is bound to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Binding {
    pub machine: [u8; MACHINE_LEN],
    pub acoustic_id: u32,
    pub unit: [u8; UNIT_LEN],
}

impl Binding {
    /// The board, if the field holds one (NUL-padded UTF-8 with no trailing garbage).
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
    pub mics: u32,
    pub latency: u32,
    pub binding: Binding,
    pub payload_len: u32,
}

type Result<T> = core::result::Result<T, BlobError>;

struct Reader<'a>(&'a [u8]);

impl<'a> Reader<'a> {
    fn bytes(&mut self, n: usize) -> Result<&'a [u8]> {
        if self.0.len() < n {
            return Err(BlobError::Short);
        }
        let (a, b) = self.0.split_at(n);
        self.0 = b;
        Ok(a)
    }
    fn u32(&mut self) -> Result<u32> {
        let b = self.bytes(4)?;
        Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }
    fn count(&mut self, max: usize) -> Result<usize> {
        let n = self.u32()? as usize;
        if n > max {
            return Err(BlobError::Length);
        }
        Ok(n)
    }
    fn f64(&mut self) -> Result<f64> {
        let b = self.bytes(8)?;
        let v = f64::from_le_bytes(b.try_into().map_err(|_| BlobError::Short)?);
        if v.is_finite() {
            Ok(v)
        } else {
            Err(BlobError::Unstable)
        }
    }
    fn bool(&mut self) -> Result<bool> {
        match self.u32()? {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(BlobError::Length),
        }
    }
}

fn put_u32(o: &mut Vec<u8>, v: u32) {
    o.extend_from_slice(&v.to_le_bytes());
}

fn put_f64(o: &mut Vec<u8>, v: f64) {
    o.extend_from_slice(&v.to_le_bytes());
}

fn put_source(o: &mut Vec<u8>, src: &Source) {
    match *src {
        Source::Program(c) => {
            put_u32(o, 0);
            put_u32(o, c as u32);
        }
        Source::Node(n, c) => {
            put_u32(o, 1);
            put_u32(o, n as u32);
            put_u32(o, c as u32);
        }
    }
}

fn get_source(r: &mut Reader<'_>) -> Result<Source> {
    Ok(match r.u32()? {
        0 => Source::Program(r.count(MAX_CHANNELS)?),
        1 => Source::Node(r.count(MAX_NODES)?, r.count(MAX_CHANNELS)?),
        _ => return Err(BlobError::Length),
    })
}

/// Whether a chain is in the encodable subset (see the module notes).
pub fn graph_encodable(spec: &Spec) -> bool {
    spec.links.is_empty()
        && spec.relays.is_empty()
        && spec.nodes.iter().all(|n| match &n.kind {
            Kind::Tone(t) => t.automation.is_empty() && t.dynamic_automation.is_empty(),
            Kind::Sum(_) => true,
            _ => false,
        })
}

fn put_spec(o: &mut Vec<u8>, spec: &Spec) {
    put_u32(o, spec.program_channels as u32);
    put_u32(o, spec.nodes.len() as u32);
    for n in &spec.nodes {
        put_u32(o, n.inputs.len() as u32);
        for src in &n.inputs {
            put_source(o, src);
        }
        match &n.kind {
            Kind::Sum(w) => {
                put_u32(o, 1);
                put_u32(o, *w as u32);
            }
            Kind::Tone(t) => {
                put_u32(o, 2);
                for c in &t.channels {
                    put_u32(o, c.count as u32);
                    for sec in c.sections() {
                        for v in [sec.b0, sec.b1, sec.b2, sec.a1, sec.a2] {
                            put_f64(o, v);
                        }
                    }
                    put_f64(o, c.gain);
                }
                put_u32(o, t.dynamic.len() as u32);
                for d in &t.dynamic {
                    put_u32(o, d.before_box as u32);
                    for v in d.split {
                        put_u32(o, v as u32);
                    }
                    put_u32(o, d.active_mask);
                    put_u32(o, d.sidechain_mask);
                    let p = &d.params;
                    put_u32(o, p.kind as u32);
                    for v in [p.range_db, p.frequency_hz, p.quality, p.ratio, p.threshold_db, p.attack_ms, p.release_ms]
                    {
                        put_f64(o, v);
                    }
                    put_u32(o, p.smooth as u32);
                }
            }
            // never written: `encode` checks `graph_encodable` first
            _ => put_u32(o, 0),
        }
    }
    put_u32(o, spec.outputs.len() as u32);
    for src in &spec.outputs {
        put_source(o, src);
    }
}

fn get_spec(r: &mut Reader<'_>, fs: f64) -> Result<Spec> {
    let program_channels = r.count(MAX_CHANNELS)?;
    let count = r.count(MAX_NODES)?;
    let mut nodes = Vec::with_capacity(count);
    for _ in 0..count {
        let width = r.count(MAX_CHANNELS)?;
        let inputs = (0..width).map(|_| get_source(r)).collect::<Result<Vec<_>>>()?;
        let kind = match r.u32()? {
            1 => Kind::Sum(r.count(MAX_CHANNELS)?),
            2 => {
                let mut channels = Vec::with_capacity(width);
                for _ in 0..width {
                    let mut c = Channel::IDENTITY;
                    c.count = r.count(MAX_SECTIONS)?;
                    for sec in c.sections.iter_mut().take(c.count) {
                        *sec = Section { b0: r.f64()?, b1: r.f64()?, b2: r.f64()?, a1: r.f64()?, a2: r.f64()? };
                    }
                    c.gain = r.f64()?;
                    channels.push(c);
                }
                let nd = r.count(MAX_DYNAMIC_FILTERS)?;
                let mut dynamic = Vec::with_capacity(nd);
                for _ in 0..nd {
                    let mut d = DynamicAt { before_box: r.count(MAX_NODES)?, ..Default::default() };
                    for v in d.split.iter_mut() {
                        *v = r.count(MAX_SECTIONS)?;
                    }
                    d.active_mask = r.u32()?;
                    d.sidechain_mask = r.u32()?;
                    let kind = match r.u32()? {
                        15 => DynamicKind::Notch,
                        17 => DynamicKind::LowShelf,
                        18 => DynamicKind::HighShelf,
                        _ => return Err(BlobError::Length),
                    };
                    d.params = DynamicFilter {
                        kind,
                        range_db: r.f64()?,
                        frequency_hz: r.f64()?,
                        quality: r.f64()?,
                        ratio: r.f64()?,
                        threshold_db: r.f64()?,
                        attack_ms: r.f64()?,
                        release_ms: r.f64()?,
                        smooth: r.bool()?,
                    };
                    if !d.params.valid(fs) {
                        return Err(BlobError::Unstable);
                    }
                    dynamic.push(d);
                }
                Kind::Tone(Tone { channels, automation: Vec::new(), dynamic, dynamic_automation: Vec::new() })
            }
            _ => return Err(BlobError::Length),
        };
        nodes.push(NodeSpec { kind, inputs });
    }
    let n_out = r.count(MAX_CHANNELS)?;
    let outputs = (0..n_out).map(|_| get_source(r)).collect::<Result<Vec<_>>>()?;
    let spec =
        Spec { program_channels, nodes, outputs, links: Vec::new(), relays: Vec::new(), volume: Default::default() };
    spec.check().map_err(|_| BlobError::Unstable)?;
    Ok(spec)
}

fn put_stages(o: &mut Vec<u8>, stages: &[Stage]) {
    put_u32(o, stages.len() as u32);
    for st in stages {
        match st {
            Stage::Gain { db } => {
                put_u32(o, 1);
                put_f64(o, *db);
            }
            Stage::DcBlock { cutoff_hz, ramp_ms, gain_db } => {
                put_u32(o, 2);
                put_f64(o, *cutoff_hz);
                put_f64(o, *ramp_ms);
                put_f64(o, *gain_db);
            }
            Stage::Graph(spec) => {
                put_u32(o, 3);
                put_spec(o, spec);
            }
            Stage::Identity(code) => {
                put_u32(o, 4);
                o.extend_from_slice(code);
            }
            Stage::Sens(s) => {
                put_u32(o, 5);
                put_sens(o, s);
            }
            // Added within version 2 as new tags (older decoders refuse a
            // blob holding one, as any unknown stage; every older stage
            // keeps its encoding, so older blobs decode unchanged).
            Stage::SensFreq(s) => {
                put_u32(o, 6);
                put_sens(o, s);
            }
            Stage::Delay { frames } => {
                put_u32(o, 7);
                put_u32(o, *frames as u32);
            }
        }
    }
}

/// A suppressor's fields, as stage 5 has always carried them.
fn put_sens(o: &mut Vec<u8>, s: &Sens) {
    put_u32(o, s.mics as u32);
    put_u32(o, s.hop as u32);
    put_u32(o, s.bypass as u32);
    // Reserved: held the suppressor's AR order, which the stage no
    // longer uses. It still carries a value that older decoders
    // accept (1 to 128 and below twice the hop), so blobs load in
    // both directions across an upgrade or a downgrade.
    put_u32(o, LEGACY_SENS_ORDER.min((2 * s.hop).saturating_sub(1)).max(1) as u32);
    for v in [s.signal_ms, s.gain_ms, s.output_db, s.floor_db, s.multiplier] {
        put_f64(o, v);
    }
    put_u32(o, s.artifact as u32);
    put_f64(o, s.threshold);
    put_f64(o, s.scale);
    put_u32(o, s.min_len as u32);
    put_u32(o, s.aggressive as u32);
    for v in &s.profile {
        put_f64(o, *v);
    }
}

fn get_stages(r: &mut Reader<'_>, fs: f64) -> Result<Vec<Stage>> {
    let n = r.count(MAX_STAGES)?;
    let mut out = Vec::with_capacity(n);
    for _ in 0..n {
        out.push(match r.u32()? {
            1 => Stage::Gain { db: r.f64()? },
            2 => Stage::DcBlock { cutoff_hz: r.f64()?, ramp_ms: r.f64()?, gain_db: r.f64()? },
            3 => Stage::Graph(get_spec(r, fs)?),
            4 => {
                let b = r.bytes(4)?;
                Stage::Identity([b[0], b[1], b[2], b[3]])
            }
            5 => Stage::Sens(get_sens(r)?),
            6 => Stage::SensFreq(get_sens(r)?),
            7 => Stage::Delay { frames: r.count(super::MAX_DELAY)? },
            _ => return Err(BlobError::Length),
        });
    }
    Ok(out)
}

fn get_sens(r: &mut Reader<'_>) -> Result<Sens> {
    let mics = r.count(MAX_MICS)?;
    let hop = r.count(super::MAX_HOP)?;
    let bypass = r.bool()?;
    // Reserved (was the AR order; any value is ignored).
    r.u32()?;
    let (signal_ms, gain_ms, output_db, floor_db, multiplier) = (r.f64()?, r.f64()?, r.f64()?, r.f64()?, r.f64()?);
    let artifact = r.bool()?;
    let (threshold, scale) = (r.f64()?, r.f64()?);
    let min_len = r.count(super::MAX_HOP)?;
    let aggressive = r.bool()?;
    let mut profile = Vec::with_capacity(mics * (hop + 1));
    for _ in 0..mics * (hop + 1) {
        profile.push(r.f64()?);
    }
    Ok(Sens {
        mics,
        hop,
        bypass,
        signal_ms,
        gain_ms,
        output_db,
        floor_db,
        multiplier,
        artifact,
        threshold,
        scale,
        min_len,
        aggressive,
        profile,
    })
}

const LAW_REALS: usize = 16;

fn law_reals(l: &BlendLaw) -> [f64; LAW_REALS] {
    [
        l.cutoff_hz,
        l.detect_db,
        l.max_boost_db,
        l.scale_floor_db,
        l.scale_smooth_s,
        l.threshold_db,
        l.xover_max_hz,
        l.attack_s,
        l.release_s,
        l.hold_s,
        l.xover_smooth_s,
        l.xover_min_hz,
        l.abs_floor_db,
        l.wind_attack_s,
        l.wind_release_s,
        l.slope,
    ]
}

fn put_beam(o: &mut Vec<u8>, b: &Beam) {
    put_u32(o, b.mics as u32);
    put_u32(o, b.bins as u32);
    for w in &b.weights {
        put_f64(o, w[0]);
        put_f64(o, w[1]);
    }
    put_u32(o, b.eq.is_some() as u32);
    if let Some(eq) = &b.eq {
        for v in eq {
            put_f64(o, *v);
        }
    }
}

fn get_beam(r: &mut Reader<'_>, mics_want: usize, bins_want: usize) -> Result<Beam> {
    let mics = r.count(MAX_MICS)?;
    let bins = r.count(super::MAX_HOP + 1)?;
    if mics != mics_want || bins != bins_want {
        return Err(BlobError::Channels);
    }
    let mut weights = Vec::with_capacity(mics * bins);
    for _ in 0..mics * bins {
        weights.push([r.f64()?, r.f64()?]);
    }
    let eq = if r.bool()? { Some((0..bins).map(|_| r.f64()).collect::<Result<Vec<_>>>()?) } else { None };
    Ok(Beam { mics, bins, weights, eq })
}

fn put_payload(o: &mut Vec<u8>, p: &Params) {
    put_stages(o, &p.pre);
    let s = &p.stft;
    put_u32(o, s.hop as u32);
    put_u32(o, s.size as u32);
    put_u32(o, s.window as u32);
    put_u32(o, s.half_offset as u32);
    put_u32(o, s.frame_phase as u32);
    put_beam(o, &p.beam);
    put_u32(o, p.refs.len() as u32);
    for b in &p.refs {
        put_beam(o, b);
    }
    put_u32(o, p.freq.len() as u32);
    for f in &p.freq {
        let FreqStage::LowBand { compare, blend, law } = f;
        put_u32(o, 1);
        put_u32(o, *compare as u32);
        put_u32(o, *blend as u32);
        put_u32(o, law.boost_limit as u32);
        for v in law_reals(law) {
            put_f64(o, v);
        }
    }
    put_stages(o, &p.post);
}

fn get_payload(r: &mut Reader<'_>, h: &Header) -> Result<Params> {
    let fs = h.sample_rate as f64;
    let pre = get_stages(r, fs)?;
    let hop = r.count(super::MAX_HOP)?;
    let size = r.count(2 * super::MAX_HOP)?;
    let window = Window::from_u32(r.u32()?).ok_or(BlobError::Length)?;
    let half_offset = r.bool()?;
    let frame_phase = r.count(super::MAX_HOP)?;
    let (mics, bins) = (h.mics as usize, size / 2 + 1);
    let beam = get_beam(r, mics, bins)?;
    let nrefs = r.count(MAX_MICS)?;
    let refs = (0..nrefs).map(|_| get_beam(r, mics, bins)).collect::<Result<Vec<_>>>()?;
    let nfreq = r.count(MAX_STAGES)?;
    let mut freq = Vec::with_capacity(nfreq);
    for _ in 0..nfreq {
        if r.u32()? != 1 {
            return Err(BlobError::Length);
        }
        let compare = r.count(MAX_MICS)?;
        let blend = r.count(MAX_MICS)?;
        let boost_limit = r.bool()?;
        let mut v = [0.0; LAW_REALS];
        for x in v.iter_mut() {
            *x = r.f64()?;
        }
        let law = BlendLaw {
            boost_limit,
            cutoff_hz: v[0],
            detect_db: v[1],
            max_boost_db: v[2],
            scale_floor_db: v[3],
            scale_smooth_s: v[4],
            threshold_db: v[5],
            xover_max_hz: v[6],
            attack_s: v[7],
            release_s: v[8],
            hold_s: v[9],
            xover_smooth_s: v[10],
            xover_min_hz: v[11],
            abs_floor_db: v[12],
            wind_attack_s: v[13],
            wind_release_s: v[14],
            slope: v[15],
        };
        freq.push(FreqStage::LowBand { compare, blend, law });
    }
    let post = get_stages(r, fs)?;
    Ok(Params {
        sample_rate: h.sample_rate,
        mics,
        pre,
        stft: Stft { hop, size, window, half_offset, frame_phase },
        beam,
        refs,
        freq,
        post,
        partial: h.flags & FLAG_PARTIAL != 0,
    })
}

/// A checked, bound blob. Refuses parameters the engine would refuse.
pub fn encode(p: &Params, binding: &Binding) -> Result<Vec<u8>> {
    if binding.machine().is_none() {
        return Err(BlobError::Length);
    }
    let graphs = p.pre.iter().chain(&p.post).filter_map(|st| if let Stage::Graph(g) = st { Some(g) } else { None });
    if !p.valid() || !graphs.into_iter().all(graph_encodable) {
        return Err(BlobError::Unstable);
    }
    let mut payload = Vec::new();
    put_payload(&mut payload, p);
    let mut out = Vec::with_capacity(HEADER_LEN + payload.len() + 4);
    out.extend_from_slice(&MAGIC);
    put_u32(&mut out, VERSION);
    put_u32(&mut out, if p.partial { FLAG_PARTIAL } else { 0 });
    put_u32(&mut out, p.sample_rate);
    put_u32(&mut out, p.mics as u32);
    put_u32(&mut out, p.latency() as u32);
    out.extend_from_slice(&binding.machine);
    put_u32(&mut out, binding.acoustic_id);
    out.extend_from_slice(&binding.unit);
    put_u32(&mut out, payload.len() as u32);
    out.extend_from_slice(&payload);
    if out.len() > MAX_BYTES - 4 {
        return Err(BlobError::Length);
    }
    let crc = crc32(&out);
    put_u32(&mut out, crc);
    // exercise exactly the deployed decoder before handing it out
    decode(&out)?;
    Ok(out)
}

/// The header alone, after the CRC check.
pub fn header(bytes: &[u8]) -> Result<Header> {
    if bytes.len() < HEADER_LEN + 4 {
        return Err(BlobError::Short);
    }
    if bytes.len() > MAX_BYTES {
        return Err(BlobError::Length);
    }
    let (data, crc) = bytes.split_at(bytes.len() - 4);
    if crc32(data) != u32::from_le_bytes([crc[0], crc[1], crc[2], crc[3]]) {
        return Err(BlobError::Crc);
    }
    let mut r = Reader(data);
    if r.bytes(8)? != MAGIC {
        return Err(BlobError::Magic);
    }
    let version = r.u32()?;
    if version != VERSION {
        return Err(BlobError::Version);
    }
    let flags = r.u32()?;
    let sample_rate = r.u32()?;
    let mics = r.u32()?;
    let latency = r.u32()?;
    let machine: [u8; MACHINE_LEN] = r.bytes(MACHINE_LEN)?.try_into().map_err(|_| BlobError::Short)?;
    let acoustic_id = r.u32()?;
    let unit: [u8; UNIT_LEN] = r.bytes(UNIT_LEN)?.try_into().map_err(|_| BlobError::Short)?;
    let payload_len = r.u32()?;
    if flags & !FLAG_PARTIAL != 0 || sample_rate == 0 || mics == 0 || mics as usize > MAX_MICS {
        return Err(BlobError::Channels);
    }
    if r.0.len() != payload_len as usize {
        return Err(BlobError::Length);
    }
    let binding = Binding { machine, acoustic_id, unit };
    if binding.machine().is_none() {
        return Err(BlobError::Length);
    }
    Ok(Header { version, flags, sample_rate, mics, latency, binding, payload_len })
}

/// The whole blob: header, CRC, payload, and the parameters' validity.
pub fn decode(bytes: &[u8]) -> Result<(Header, Params)> {
    let h = header(bytes)?;
    let mut r = Reader(&bytes[HEADER_LEN..bytes.len() - 4]);
    let p = get_payload(&mut r, &h)?;
    if !r.0.is_empty() {
        return Err(BlobError::Length);
    }
    if !p.valid() || p.latency() != h.latency as usize {
        return Err(BlobError::Unstable);
    }
    Ok((h, p))
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec;

    fn params() -> Params {
        let mut p = super::super::tests::unit_params(3, 480);
        p.pre.push(Stage::DcBlock { cutoff_hz: 40.0, ramp_ms: 20.0, gain_db: 0.0 });
        p.pre.push(Stage::Identity(*b"sens"));
        p.pre.push(Stage::Gain { db: 12.0 });
        p.partial = true;
        let mut ch = Channel::IDENTITY;
        ch.count = 1;
        ch.sections[0] = crate::voicing::tone::peak(-3.0, 1000.0, 1.0, 48_000.0);
        assert!(ch.sections[0] != Section::IDENTITY);
        let spec = Spec {
            program_channels: 1,
            nodes: vec![NodeSpec {
                kind: Kind::Tone(Tone {
                    channels: vec![ch],
                    automation: vec![],
                    dynamic: vec![],
                    dynamic_automation: vec![],
                }),
                inputs: vec![Source::Program(0)],
            }],
            outputs: vec![Source::Node(0, 0)],
            links: vec![],
            relays: vec![],
            volume: Default::default(),
        };
        p.post.push(Stage::Graph(spec));
        // a nested graph: a filter node with a level-dependent notch on all
        // three channels, then channel 2 replaced by a sum of 0 and 2
        let dynamic = DynamicAt {
            active_mask: 7,
            sidechain_mask: 7,
            params: DynamicFilter {
                kind: DynamicKind::Notch,
                range_db: -6.0,
                frequency_hz: 5000.0,
                quality: 2.0,
                ratio: 2.0,
                threshold_db: -30.0,
                attack_ms: 10.0,
                release_ms: 100.0,
                smooth: false,
            },
            ..Default::default()
        };
        let nest = Spec {
            program_channels: 3,
            nodes: vec![
                NodeSpec {
                    kind: Kind::Tone(Tone {
                        channels: vec![Channel::IDENTITY; 3],
                        automation: vec![],
                        dynamic: vec![dynamic],
                        dynamic_automation: vec![],
                    }),
                    inputs: vec![Source::Program(0), Source::Program(1), Source::Program(2)],
                },
                NodeSpec { kind: Kind::Sum(1), inputs: vec![Source::Node(0, 0), Source::Node(0, 2)] },
            ],
            outputs: vec![Source::Node(0, 0), Source::Node(0, 1), Source::Node(1, 0)],
            links: vec![],
            relays: vec![],
            volume: Default::default(),
        };
        p.pre.insert(0, Stage::Graph(nest));
        p.beam.eq = Some(vec![0.5; 481]);
        p.pre.push(Stage::Sens(super::super::sens::tests::params(3, 480)));
        let mut r = p.beam.clone();
        r.eq = None;
        p.refs.push(r);
        p.freq.push(FreqStage::LowBand {
            compare: 0,
            blend: 0,
            law: BlendLaw {
                boost_limit: true,
                cutoff_hz: 3500.0,
                detect_db: 1.0,
                max_boost_db: 2.0,
                scale_floor_db: -80.0,
                scale_smooth_s: 0.02,
                threshold_db: -15.0,
                xover_max_hz: 1100.0,
                attack_s: 0.2,
                release_s: 0.8,
                hold_s: 1.2,
                xover_smooth_s: 0.3,
                xover_min_hz: 300.0,
                abs_floor_db: -85.0,
                wind_attack_s: 0.15,
                wind_release_s: 0.35,
                slope: 0.6,
            },
        });
        p
    }

    fn binding() -> Binding {
        Binding { machine: crate::blob::machine_field("j000").unwrap(), acoustic_id: 99, unit: [7; UNIT_LEN] }
    }

    #[test]
    fn round_trips_and_binds() {
        let p = params();
        let b = encode(&p, &binding()).unwrap();
        let (h, q) = decode(&b).unwrap();
        assert_eq!(q, p);
        assert_eq!(h.binding, binding());
        assert_eq!(h.binding.machine(), Some("j000"));
        assert!(h.binding.unit_bound());
        assert_eq!(h.flags, FLAG_PARTIAL);
        assert_eq!(h.latency, 959 + 480);
        assert!(super::super::Engine::new(q).is_some());
    }

    #[test]
    fn the_frequency_placed_suppressor_and_the_delay_round_trip_as_their_own_tags() {
        let mut p = params();
        let sp = super::super::sens::tests::params(3, 480);
        p.pre.push(Stage::SensFreq(sp.clone()));
        p.pre.push(Stage::Gain { db: -2.0 });
        p.post.insert(0, Stage::Delay { frames: 480 });
        let b = encode(&p, &binding()).unwrap();
        let (h, q) = decode(&b).unwrap();
        assert_eq!(q, p);
        assert_eq!(h.latency, 959 + 480 + 480);
        assert!(super::super::Engine::new(q).is_some());
        // tag 6 carries exactly stage 5's fields
        let mut a = Vec::new();
        put_stages(&mut a, &[Stage::Sens(sp.clone())]);
        let mut f = Vec::new();
        put_stages(&mut f, &[Stage::SensFreq(sp)]);
        assert_eq!((a[4..8].to_vec(), f[4..8].to_vec()), (5u32.to_le_bytes().to_vec(), 6u32.to_le_bytes().to_vec()));
        assert_eq!(a[8..], f[8..]);
        // tag 7: the frame count
        let mut d = Vec::new();
        put_stages(&mut d, &[Stage::Delay { frames: 480 }]);
        assert_eq!(d, [1u32, 7, 480].iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<_>>());
        // an unknown tag, or a delay over the bound, is refused
        let mut r = Reader(&[1u32, 8].iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<_>>());
        assert_eq!(get_stages(&mut r, 48_000.0), Err(BlobError::Length));
        let big = (super::super::MAX_DELAY + 1) as u32;
        let bytes: Vec<u8> = [1u32, 7, big].iter().flat_map(|v| v.to_le_bytes()).collect();
        assert_eq!(get_stages(&mut Reader(&bytes), 48_000.0), Err(BlobError::Length));
    }

    #[test]
    fn every_corruption_is_refused() {
        let b = encode(&params(), &binding()).unwrap();
        for i in (0..b.len()).step_by(37) {
            let mut c = b.clone();
            c[i] ^= 0x10;
            assert!(decode(&c).is_err(), "byte {i}");
        }
        assert!(decode(&b[..b.len() - 1]).is_err());
        assert_eq!(decode(&[]), Err(BlobError::Short));
    }

    #[test]
    fn invalid_params_are_not_encoded() {
        let mut p = params();
        p.partial = false;
        assert_eq!(encode(&p, &binding()), Err(BlobError::Unstable));
    }

    #[test]
    fn binding_requires_strict_nul_padded_machine_field() {
        let p = params();
        for bad_machine in [[0u8; MACHINE_LEN], *b"j000\0BAD", [0xffu8; MACHINE_LEN]] {
            let b = Binding { machine: bad_machine, acoustic_id: 99, unit: [7; UNIT_LEN] };
            assert_eq!(b.machine(), None, "machine {bad_machine:?}");
            assert_eq!(encode(&p, &b), Err(BlobError::Length), "encode {bad_machine:?}");
        }
        // A valid blob patched with trailing non-NUL bytes and re-CRCed must be refused.
        let mut raw = encode(&p, &binding()).unwrap();
        raw[28..36].copy_from_slice(b"j000\0BAD");
        let len = raw.len();
        let crc = crc32(&raw[..len - 4]);
        raw[len - 4..].copy_from_slice(&crc.to_le_bytes());
        assert_eq!(header(&raw), Err(BlobError::Length));
        assert_eq!(decode(&raw), Err(BlobError::Length));
    }
}
