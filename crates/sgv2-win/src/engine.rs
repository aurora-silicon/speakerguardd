// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! Host-agnostic real-time Windows DSP engine wrapping `sgv2-core`.
//!
//! Runs the full macOS speaker protection pipeline in-process (inside Windows'
//! `audiodg.exe` via `sgv2_apo.dll`, or in an offline/E2E verifier):
//!   1. Optional `voicing::Chain` (stereo -> lanes: Norm, VirtBass, Tone, XTC,
//!      VarEQ, BuzzKill, Multiband Comp `mstk`, crossover) when the blob carries
//!      `FLAG_EXTERNAL_VOICING`.
//!   2. Else `prestage::PreStage` (tuning-derived pre-stage or identity).
//!   3. `ProtectionUnit` (`atsp`, `spp3`, or `lsm2`) with thermal `HandOff`
//!      restoration across stream restarts and `audiodg.exe` restarts.
//!   4. Lock-free heartbeat, `Telemetry`, and `HandOff` publication into the
//!      Windows `EnginePage`.
//!
//! Fail-closed: any missing, corrupt, wrong-board, wrong-rate, or
//! geometry-mismatched blob instantiates `FailSafe` (-20 dB) and publishes
//! `Health::NO_PARAMS | Health::FAILSAFE`, so the supervisor refuses to grant.

use sgv2_core::prestage::PreStage;
use sgv2_core::voicing::chain::{Chain, GraphParam};
use sgv2_core::{
    atsp, blob, lsm2, spp3, FailSafe, HandOff, Health, Io, ProtectionUnit, Telemetry, UnitKind, MAX_CHANNELS,
};

use crate::page::EnginePage;

/// Maximum frames processed per internal scratch chunk (matches `sgv2-lv2::voicing::BLOCK`).
pub const BLOCK: usize = 512;

pub enum LoadedUnit {
    Atsp(Box<atsp::Unit>),
    Spp3(Box<spp3::Unit>),
    Lsm2(Box<lsm2::Unit>),
    FailSafe(FailSafe),
}

impl LoadedUnit {
    pub fn as_dyn(&mut self) -> &mut dyn ProtectionUnit {
        match self {
            LoadedUnit::Atsp(u) => u.as_mut(),
            LoadedUnit::Spp3(u) => u.as_mut(),
            LoadedUnit::Lsm2(u) => u.as_mut(),
            LoadedUnit::FailSafe(u) => u,
        }
    }

    pub fn unit(&self) -> &dyn ProtectionUnit {
        match self {
            LoadedUnit::Atsp(u) => u.as_ref(),
            LoadedUnit::Spp3(u) => u.as_ref(),
            LoadedUnit::Lsm2(u) => u.as_ref(),
            LoadedUnit::FailSafe(u) => u,
        }
    }

    pub fn is_failsafe(&self) -> bool {
        matches!(self, LoadedUnit::FailSafe(_))
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LoadError {
    Missing,
    Blob,
    BoardMismatch,
    Geometry,
    Rate,
    PreStage,
    Voicing,
    Refused,
    UnsupportedUnit,
}

/// Heap-allocated real-time scratch buffers (zero stack footprint in `from_blob` and `APOProcess`).
struct Scratch {
    in_buf: [[f32; BLOCK]; MAX_CHANNELS],
    mid_buf: [[f32; BLOCK]; MAX_CHANNELS],
    out_buf: [[f32; BLOCK]; MAX_CHANNELS],
    empty_sense: [f32; BLOCK],
    interleaved_tmp: [f32; BLOCK * MAX_CHANNELS],
    /// Fixed-size framing FIFO for `voicing::Chain` so non-power-of-two Windows
    /// audio engine quanta (e.g. 480 frames = 10 ms at 48 kHz) always feed exact
    /// `BLOCK`-frame (512) blocks into `Lowflow` (`SPECTRAL_HOP = 128`) and
    /// `Norm` (`CALL = 512`) without triggering partial-hop resets.
    /// Invariant while voicing is active: `voicing_in_len + voicing_out_len == BLOCK`.
    voicing_in: [[f32; BLOCK * 2]; 2],
    voicing_out: [[f32; BLOCK * 2]; MAX_CHANNELS],
    voicing_blk: [[f32; BLOCK]; MAX_CHANNELS],
    voicing_in_len: usize,
    voicing_out_len: usize,
}

impl Scratch {
    fn new_boxed() -> Box<Self> {
        let layout = std::alloc::Layout::new::<Self>();
        // SAFETY: `Scratch` contains only `f32` arrays and `usize` fields, so all-zero bytes are valid.
        let ptr = unsafe { std::alloc::alloc_zeroed(layout) }.cast::<Self>();
        if ptr.is_null() {
            std::alloc::handle_alloc_error(layout);
        }
        // SAFETY: allocated with `Global` allocator and valid zero-initialized layout.
        unsafe { Box::from_raw(ptr) }
    }
}

/// Real-time Windows speaker protection + voicing engine.
///
/// All large DSP state (`unit`, `prestage`, `voicing`, `scratch`) is heap-boxed
/// so `WindowsEngine` fits in a few hundred bytes on the stack — critical inside
/// `audiodg.exe`'s 256 KiB COM worker thread stacks.
pub struct WindowsEngine {
    unit: LoadedUnit,
    prestage: Option<Box<PreStage>>,
    prestage_from_tuning: bool,
    voicing: Option<Box<Chain>>,
    channels: usize,
    sample_rate: u32,
    params_crc: u32,
    load_error: Option<LoadError>,
    last_health: Health,
    telemetry: Box<Telemetry>,
    handoff: Box<HandOff>,
    scratch: Box<Scratch>,
}

impl WindowsEngine {
    /// Load a compiled `SGV2PRM\0` blob. If `expected_board` is `Some(b)`, the
    /// blob's header board must match `b` exactly. Never panics; fails closed
    /// to `FailSafe` on any error.
    #[inline(never)]
    pub fn from_blob(
        bytes: Option<&[u8]>,
        expected_board: Option<&str>,
        channels: usize,
        sample_rate: u32,
    ) -> Self {
        let ch = channels.clamp(1, MAX_CHANNELS);
        let mut engine = WindowsEngine {
            unit: LoadedUnit::FailSafe(FailSafe::new(UnitKind::Atsp, Health::NO_PARAMS)),
            prestage: None,
            prestage_from_tuning: false,
            voicing: None,
            channels: ch,
            sample_rate,
            params_crc: 0,
            load_error: Some(LoadError::Missing),
            last_health: Health(Health::FAILSAFE | Health::NO_PARAMS),
            telemetry: Box::new(Telemetry::new()),
            handoff: Box::new(HandOff::EMPTY),
            scratch: Scratch::new_boxed(),
        };

        let Some(raw) = bytes else {
            return engine;
        };
        let Ok((hdr, _payload)) = blob::Header::parse(raw) else {
            engine.load_error = Some(LoadError::Blob);
            return engine;
        };
        let Ok(engine_crc) = blob::engine_crc(raw) else {
            engine.load_error = Some(LoadError::Blob);
            return engine;
        };
        if let Some(board) = expected_board {
            if hdr.machine() != Some(board) {
                engine.load_error = Some(LoadError::BoardMismatch);
                return engine;
            }
        }
        if hdr.channels as usize != channels {
            engine.load_error = Some(LoadError::Geometry);
            return engine;
        }
        if hdr.sample_rate != sample_rate {
            engine.load_error = Some(LoadError::Rate);
            return engine;
        }

        let Some((prestage, prestage_from_tuning)) = Self::build_prestage(raw, sample_rate) else {
            engine.load_error = Some(LoadError::PreStage);
            return engine;
        };

        let voicing = match Self::build_voicing(raw, sample_rate) {
            Ok(v) => v,
            Err(()) => {
                engine.load_error = Some(LoadError::Voicing);
                return engine;
            }
        };

        let unit = match Self::build_unit(raw, &hdr) {
            Ok(u) => u,
            Err(err) => {
                engine.load_error = Some(err);
                return engine;
            }
        };

        engine.unit = unit;
        engine.prestage = Some(prestage);
        engine.prestage_from_tuning = prestage_from_tuning;
        engine.voicing = voicing;
        engine.reset_voicing_fifo();
        engine.params_crc = engine_crc;
        engine.load_error = None;
        engine.last_health = Health::OK;
        engine
    }

    fn reset_voicing_fifo(&mut self) {
        self.scratch.voicing_in_len = 0;
        if self.voicing.is_some() && self.channels >= 2 {
            for buf in &mut self.scratch.voicing_in {
                buf.fill(0.0);
            }
            for buf in &mut self.scratch.voicing_out {
                buf.fill(0.0);
            }
            self.scratch.voicing_out_len = BLOCK;
        } else {
            self.scratch.voicing_out_len = 0;
        }
    }

    /// Build a `WindowsEngine` on a dedicated 2 MiB worker stack so `sgv2-core`'s
    /// by-value `PreStage`/`Chain` constructors never overflow `audiodg.exe`'s
    /// COM/RPC worker thread stacks. Non-RT setup path only.
    pub fn from_blob_safe_stack(
        bytes: Option<Vec<u8>>,
        expected_board: Option<String>,
        channels: usize,
        sample_rate: u32,
    ) -> Self {
        let handle = std::thread::Builder::new()
            .name("sgv2-init".into())
            .stack_size(2 * 1024 * 1024)
            .spawn(move || Self::from_blob(bytes.as_deref(), expected_board.as_deref(), channels, sample_rate));
        match handle {
            Ok(h) => h.join().unwrap_or_else(|_| Self::from_blob(None, None, channels, sample_rate)),
            Err(_) => Self::from_blob(None, None, channels, sample_rate),
        }
    }

    #[inline(never)]
    fn build_prestage(raw: &[u8], sample_rate: u32) -> Option<(Box<PreStage>, bool)> {
        let pre_params = blob::prestage(raw, f64::from(sample_rate)).ok()?;
        let from_tuning = pre_params.from_tuning();
        Some((Box::new(PreStage::new(pre_params)), from_tuning))
    }

    #[inline(never)]
    fn build_voicing(raw: &[u8], sample_rate: u32) -> Result<Option<Box<Chain>>, ()> {
        match blob::voicing(raw) {
            Ok(Some(spec)) => {
                let mut chain = Box::new(Chain::new(spec, f64::from(sample_rate), BLOCK).ok_or(())?);
                // Full-scale unity into voicing when OS volume controls the signal ahead of APO.
                chain.set_param(GraphParam::VolumeScalar, 1.0);
                chain.set_param(GraphParam::VolumeDb, 0.0);
                Ok(Some(chain))
            }
            Ok(None) => Ok(None),
            Err(_) => Err(()),
        }
    }

    #[inline(never)]
    fn build_unit(raw: &[u8], hdr: &blob::Header) -> Result<LoadedUnit, LoadError> {
        if hdr.unit == UnitKind::Atsp as u32 {
            match atsp::Params::from_blob(raw) {
                Ok(p) if atsp::Unit::init_error(&p).is_none() => Ok(LoadedUnit::Atsp(Box::new(atsp::Unit::new(p)))),
                Ok(_) => Err(LoadError::Refused),
                Err(_) => Err(LoadError::Blob),
            }
        } else if hdr.unit == UnitKind::Spp3 as u32 {
            match spp3::Params::from_blob(raw) {
                Ok(p) if spp3::Unit::init_error(&p).is_none() => {
                    Ok(LoadedUnit::Spp3(Box::new(spp3::Unit::for_machine(p, hdr.machine()))))
                }
                Ok(_) => Err(LoadError::Refused),
                Err(_) => Err(LoadError::Blob),
            }
        } else if hdr.unit == UnitKind::Lsm2 as u32 {
            match lsm2::Unit::from_blob(raw) {
                Ok(u) if u.companion().is_some() || !u.is_failsafe() => Ok(LoadedUnit::Lsm2(Box::new(u))),
                Ok(_) => Err(LoadError::Refused),
                Err(_) => Err(LoadError::Blob),
            }
        } else {
            Err(LoadError::UnsupportedUnit)
        }
    }

    pub fn load_error(&self) -> Option<LoadError> {
        self.load_error
    }

    pub fn params_crc(&self) -> u32 {
        self.params_crc
    }

    pub fn channels(&self) -> usize {
        self.channels
    }

    pub fn sample_rate(&self) -> u32 {
        self.sample_rate
    }

    pub fn has_voicing(&self) -> bool {
        self.voicing.is_some()
    }

    pub fn is_failsafe(&self) -> bool {
        self.unit.is_failsafe()
    }

    pub fn latency_frames(&self) -> u32 {
        let fifo = if self.voicing.is_some() && self.channels >= 2 { BLOCK as u32 } else { 0 };
        self.unit.unit().latency_frames().saturating_add(fifo)
    }

    pub fn last_health(&self) -> Health {
        self.last_health
    }

    pub fn last_telemetry(&self) -> &Telemetry {
        &self.telemetry
    }

    /// Real-time safe in-place processing of interleaved `f32` audio without stack buffers.
    pub fn process_in_place_f32(&mut self, buf: &mut [f32], frames: usize, page: Option<&EnginePage>) -> Health {
        let ch = self.channels;
        if ch == 0 || frames == 0 {
            if let Some(pg) = page {
                pg.beat(0, self.last_health);
            }
            return self.last_health;
        }
        let needed = frames.saturating_mul(ch);
        if buf.len() < needed {
            return Health(Health::FAILSAFE | Health::CHANNEL_MISMATCH);
        }
        let mut health_or = Health(0);
        let mut done = 0usize;
        while done < frames {
            let n = (frames - done).min(BLOCK);
            let s = n * ch;
            let off = done * ch;
            self.scratch.interleaved_tmp[..s].copy_from_slice(&buf[off..off + s]);
            let h = self.process_chunk_from_tmp(&mut buf[off..off + s], n, page);
            health_or.0 |= h.0;
            done += n;
        }
        health_or
    }

    /// Real-time safe processing of a silent buffer (advances cooling & heartbeat with zero stack buffers).
    pub fn process_silence_f32(&mut self, output: &mut [f32], frames: usize, page: Option<&EnginePage>) -> Health {
        let ch = self.channels;
        if ch == 0 || frames == 0 {
            if let Some(pg) = page {
                pg.beat(0, self.last_health);
            }
            return self.last_health;
        }
        let needed = frames.saturating_mul(ch);
        if output.len() < needed {
            return Health(Health::FAILSAFE | Health::CHANNEL_MISMATCH);
        }
        let mut health_or = Health(0);
        let mut done = 0usize;
        while done < frames {
            let n = (frames - done).min(BLOCK);
            let s = n * ch;
            let off = done * ch;
            self.scratch.interleaved_tmp[..s].fill(0.0);
            let h = self.process_chunk_from_tmp(&mut output[off..off + s], n, page);
            health_or.0 |= h.0;
            done += n;
        }
        health_or
    }

    fn process_chunk_from_tmp(&mut self, output: &mut [f32], n: usize, page: Option<&EnginePage>) -> Health {
        let ch = self.channels;
        for f in 0..n {
            let base = f * ch;
            for c in 0..ch {
                self.scratch.in_buf[c][f] = self.scratch.interleaved_tmp[base + c];
            }
        }
        self.process_deinterleaved_chunk(output, n, page)
    }

    fn process_deinterleaved_chunk(&mut self, output: &mut [f32], n: usize, page: Option<&EnginePage>) -> Health {
        let ch = self.channels;
        let use_mid = if let Some(chain) = &mut self.voicing {
            if ch >= 2 {
                let in_len = self.scratch.voicing_in_len;
                self.scratch.voicing_in[0][in_len..in_len + n].copy_from_slice(&self.scratch.in_buf[0][..n]);
                self.scratch.voicing_in[1][in_len..in_len + n].copy_from_slice(&self.scratch.in_buf[1][..n]);
                let mut total_in = in_len + n;
                if total_in >= BLOCK {
                    {
                        let s_in: [&[f32]; 2] =
                            [&self.scratch.voicing_in[0][..BLOCK], &self.scratch.voicing_in[1][..BLOCK]];
                        let mut blk_slices: [&mut [f32]; MAX_CHANNELS] = {
                            let [b0, b1, b2, b3, b4, b5, b6, b7] = &mut self.scratch.voicing_blk;
                            [
                                &mut b0[..BLOCK],
                                &mut b1[..BLOCK],
                                &mut b2[..BLOCK],
                                &mut b3[..BLOCK],
                                &mut b4[..BLOCK],
                                &mut b5[..BLOCK],
                                &mut b6[..BLOCK],
                                &mut b7[..BLOCK],
                            ]
                        };
                        chain.process(&s_in, &mut blk_slices[..ch], BLOCK);
                    }
                    let rem = total_in - BLOCK;
                    if rem > 0 {
                        self.scratch.voicing_in[0].copy_within(BLOCK..total_in, 0);
                        self.scratch.voicing_in[1].copy_within(BLOCK..total_in, 0);
                    }
                    total_in = rem;
                    let out_len = self.scratch.voicing_out_len;
                    for c in 0..ch {
                        self.scratch.voicing_out[c][out_len..out_len + BLOCK]
                            .copy_from_slice(&self.scratch.voicing_blk[c][..BLOCK]);
                    }
                    self.scratch.voicing_out_len = out_len + BLOCK;
                }
                self.scratch.voicing_in_len = total_in;

                let out_len = self.scratch.voicing_out_len;
                let rem_out = out_len - n;
                for c in 0..ch {
                    self.scratch.mid_buf[c][..n].copy_from_slice(&self.scratch.voicing_out[c][..n]);
                    if rem_out > 0 {
                        self.scratch.voicing_out[c].copy_within(n..out_len, 0);
                    }
                }
                self.scratch.voicing_out_len = rem_out;
                true
            } else {
                false
            }
        } else if let Some(pre) = &mut self.prestage {
            // On 4-channel quad (J813 LW/RW/LT/RT) and 6-channel (J815
            // LW1/RW1/LT/RT/LW2/RW2) speaker arrays, Windows audiodg.exe
            // delivers stereo app mixes on FL/FR with the extra lanes zeroed.
            // Mirror L/R into the extra pairs before per-lane crossover
            // filtering so tweeters and secondary woofers receive their
            // filtered band rather than silence.
            if (ch == 4 || ch == 6) && self.prestage_from_tuning {
                let extra_silent = (2..ch).all(|c| self.scratch.in_buf[c][..n].iter().all(|&v| v == 0.0));
                if extra_silent {
                    let [b0, b1, b2, b3, b4, b5, ..] = &mut self.scratch.in_buf;
                    b2[..n].copy_from_slice(&b0[..n]);
                    b3[..n].copy_from_slice(&b1[..n]);
                    if ch == 6 {
                        b4[..n].copy_from_slice(&b0[..n]);
                        b5[..n].copy_from_slice(&b1[..n]);
                    }
                }
            }
            let mut in_slices: [&mut [f32]; MAX_CHANNELS] = {
                let [b0, b1, b2, b3, b4, b5, b6, b7] = &mut self.scratch.in_buf;
                [
                    &mut b0[..n],
                    &mut b1[..n],
                    &mut b2[..n],
                    &mut b3[..n],
                    &mut b4[..n],
                    &mut b5[..n],
                    &mut b6[..n],
                    &mut b7[..n],
                ]
            };
            pre.process_block(&mut in_slices[..ch], n);
            false
        } else {
            false
        };

        let src = if use_mid { &self.scratch.mid_buf } else { &self.scratch.in_buf };
        let in_refs: [&[f32]; MAX_CHANNELS] = [
            &src[0][..n],
            &src[1][..n],
            &src[2][..n],
            &src[3][..n],
            &src[4][..n],
            &src[5][..n],
            &src[6][..n],
            &src[7][..n],
        ];
        let mut out_refs: [&mut [f32]; MAX_CHANNELS] = {
            let [b0, b1, b2, b3, b4, b5, b6, b7] = &mut self.scratch.out_buf;
            [
                &mut b0[..n],
                &mut b1[..n],
                &mut b2[..n],
                &mut b3[..n],
                &mut b4[..n],
                &mut b5[..n],
                &mut b6[..n],
                &mut b7[..n],
            ]
        };
        let h = self.unit.as_dyn().process(Io {
            frames: n,
            input: &in_refs[..ch],
            sense: &[],
            output: &mut out_refs[..ch],
        });

        for f in 0..n {
            let base = f * ch;
            for c in 0..ch {
                let v = self.scratch.out_buf[c][f];
                output[base + c] = if v.is_finite() { v } else { 0.0 };
            }
        }

        self.last_health = h;
        self.unit.unit().telemetry(&mut self.telemetry);
        let saved_ok = self.unit.unit().save_state(&mut self.handoff);
        if let Some(pg) = page {
            pg.push(&self.telemetry);
            if saved_ok {
                pg.publish_saved(&self.handoff);
            }
            pg.beat(n as u64, h);
        }
        let _ = &self.scratch.empty_sense;
        h
    }

    /// Announce engine geometry on `page` and restore any supervisor-provided
    /// thermal hand-off state matching this blob CRC. Not RT.
    pub fn attach_and_restore(&mut self, page: &EnginePage) -> bool {
        page.start(self.params_crc, self.latency_frames(), self.channels as u32, 0);
        if self.params_crc == 0 || self.unit.is_failsafe() {
            return false;
        }
        if let Some((rec, age_s)) = page.provided_for(self.params_crc) {
            self.unit.as_dyn().reset();
            if let Some(p) = &mut self.prestage {
                p.reset();
            }
            if let Some(v) = &mut self.voicing {
                v.reset();
            }
            self.reset_voicing_fifo();
            return self.unit.as_dyn().restore_state(&rec, age_s);
        }
        false
    }

    /// Reset audio histories; preserves/restores thermal state via `page` if attached.
    pub fn reset_audio(&mut self, page: Option<&EnginePage>) {
        if let Some(p) = &mut self.prestage {
            p.reset();
        }
        if let Some(v) = &mut self.voicing {
            v.reset();
        }
        self.reset_voicing_fifo();
        if let Some(pg) = page {
            if self.params_crc != 0 && !self.unit.is_failsafe() {
                if let Some((rec, age_s)) = pg.provided_for(self.params_crc) {
                    self.unit.as_dyn().reset();
                    let _ = self.unit.as_dyn().restore_state(&rec, age_s);
                    return;
                }
            }
        }
        self.unit.as_dyn().host_reset();
    }

    /// Real-time safe processing of interleaved `f32` audio (`frames * channels` samples).
    /// `input` and `output` may alias (in-place processing).
    pub fn process_interleaved_f32(
        &mut self,
        input: &[f32],
        output: &mut [f32],
        frames: usize,
        page: Option<&EnginePage>,
    ) -> Health {
        let ch = self.channels;
        if ch == 0 || frames == 0 {
            if let Some(pg) = page {
                pg.beat(0, self.last_health);
            }
            return self.last_health;
        }
        let needed = frames.saturating_mul(ch);
        if input.len() < needed || output.len() < needed {
            return Health(Health::FAILSAFE | Health::CHANNEL_MISMATCH);
        }

        let mut health_or = Health(0);
        let mut done = 0usize;
        while done < frames {
            let n = (frames - done).min(BLOCK);
            for f in 0..n {
                let base = (done + f) * ch;
                for c in 0..ch {
                    self.scratch.in_buf[c][f] = input[base + c];
                }
            }
            let h = self.process_deinterleaved_chunk(&mut output[done * ch..(done + n) * ch], n, page);
            health_or.0 |= h.0;
            done += n;
        }
        health_or
    }
}
