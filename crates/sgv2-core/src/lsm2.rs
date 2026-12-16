//! `lsm2`: signal-only loudspeaker model and five-axis constraint
//! controller (MacBook Neo, MacBook Air M4/M5), from the behaviour
//! specification (SPEC-LSM2 v1.1 with the section 15 binary closure of
//! 2026-11-05, as corrected by SPEC-LSM2-RESIDUALS) and the 25G83
//! differential-rig laws. This is the model-only
//! configuration the Neo ships (static model, system ID bypassed, no
//! closed-loop temperature); a tuning that asks for the DSP estimator or
//! closed-loop temperature is refused.
//!
//! The unit is frame-synchronous, as the reference is: every controller
//! frame `j` (`N = 256` frames at 48 kHz, 5.333 ms) takes the frame's whole
//! input, decides, and produces output frame `j`. The reference does this
//! inside the host's render call, so its output depends on the host slice
//! (25G83 rig: slices of 512, 1024 and 4096 frames are bit-identical; 1, 7
//! and 160 differ). This unit buffers one controller frame instead, so its
//! output never depends on how the host slices the stream, and equals the
//! reference rendered at its production slicing, delayed by exactly one
//! controller frame. The reported latency is therefore
//! `2 * FilterbankLatency + SpeakerResponseLookAhead + N` (352 + 256 = 608
//! frames at 48 kHz), and PipeWire compensates it.
//!
//! Per channel, with `FB = FilterbankLatency` (160 frames), `OD = FB +
//! SpeakerResponseLookAhead` (192) and `W = N + OD` (448):
//!
//! ```text
//! x ─┬─ analysis bank (319 centred taps, delay FB) ─ a[k] ─┬─ delay OD ─ Σ g[k]·a[k] ─ y
//!    │                                                     ├─ x/v models per band ─ frame peaks ─ candidates
//!    │                                                     └─ Σ a[k] (before any gain) ─ u·i ─ power, temperature axes
//!    ├─ velocity model ─ Hann window ─ DFT ─ pressure weighting ─ median bucket power ─ level ─ limit
//!    └─ current model ─ u·i ─ input thermal model ─ temperature candidate
//! y ─ u = Vfs·y ─ current model ─ u·i ─ four averages, output thermal model (the monitor)
//! ```
//!
//! - **Models** (rig laws 1 and 4, spec 15.1 and 15.2). Displacement and
//!   velocity are the plain bilinear versions of `X/U = Bl / (R (Mms s^2 +
//!   Rms s + Kms) + Bl^2 s)` and `V = s X`, each block with its own `RdcOhms`
//!   (`ParasiticResistance` enters no model). A block whose
//!   `UseGenericModelParameters*` flag is set takes the tuning's embedded
//!   family row (the compiler resolves it). The current model is a Float32
//!   biquad whose zeros are the exponentially mapped mechanical roots and
//!   whose denominator is the minimum-phase quadratic matching the analog
//!   section's magnitude at 0, Fs/6 and Fs/3, with `1/Rdc` on the numerator
//!   (residuals section 1; the extra pole damping is an output of this
//!   construction, not a fitted loss).
//! - **Filterbank** (rig law 10): the raised-cosine crossfade bank on the
//!   design grid of `M = 2 FB` points, each centre snapped to a bin, the
//!   `M/2` tap dropped (319 taps), generated in f64 and rounded once to f32.
//!   Band 4 is the delayed input minus the other four, so the bank sums to
//!   the delay exactly and unity gains give the input back bit for bit.
//! - **Window** (25G83 rig, exact on the frame logs): frame `j` evaluates
//!   the bank-stage stream over the `W = 448` frames that end with the
//!   frame, i.e. the output region of the frame (`N` frames) plus the `OD`
//!   frames of look-ahead behind it, in 32-frame substeps.
//! - **Candidates** (logged diagnostics, linear in [0, 1], a disabled axis
//!   giving 1): sample peak `min(1, (AmplitudeLimit - pilot) / max|x|)`,
//!   displacement and velocity on the full-band models. The applied fast
//!   requests come from the band chain below.
//!   - The velocity limit follows the four-anchor curve (residuals 4,
//!     extrapolated past the last anchor) of the mask level: each channel's
//!     modeled input velocity over the retained window, energy-normalised
//!     Hann, real DFT, pressure-response weighting, the median bucket power
//!     of the mask band, a spectral-shape penalty, the level tracker and the
//!     three-state follower (residuals 3); the largest level of the pair.
//!   - Power (rig law 7): one gain for all systems,
//!     `min_j min(1, sqrt((B_j - N idle) / sum (Phat_j - idle)))`, `Phat_j` each system's largest
//!     average over the window of the bank-stage program before any gain
//!     (input-referred, rig law 4).
//!   - Temperature (residuals 2): the input thermal model, unattenuated, on
//!     the input's own current model; its peak over the selected span of the
//!     temperature buffer, an exponential knee from the soft toward the hard
//!     limit, and the room partitioned between the coil and body rises,
//!     moving toward the DC split as the output body heats.
//! - **Band gains** (residuals 5): the displacement, velocity and sample-peak
//!   chain of signed worst-sample allocations, a post-retarget second chain
//!   when a lane rises, and one decision-local follower per band (a
//!   raised-cosine attack to 0.99 x the request then hold, or a recovery on
//!   the 99 % response table realigned each decision).
//! - **Slow gain** (power, temperature, linked across channels; residuals
//!   2.4): the output-temperature ceiling solves the absolute ordinary
//!   request on the fast-gained retained frame and look-ahead as
//!   `B + g L + g^2 Q`. Runtime look-ahead writes move the retained
//!   start inside the fixed initial latency allocation, and every
//!   ceiling substep uses the native Float32 vector-sum tree. The retained
//!   current response contributes to the linear term for one filterbank
//!   stage; the zero-state quadratic response spans the complete window. The
//!   idle follower releases toward that solved request, and a result below
//!   its provisional endpoint makes a second follower call toward 0.99 x the
//!   request. The audio applies the slow trajectory after summing the
//!   fast-gained bands.
//! - **Monitor** (rig laws 3, 4, 11): on the protected output, `u = Vfs y`;
//!   the Float32 substep mean of `u i` drives the two thermal branches
//!   (residuals 2.1: `theta += alpha (R_eff P - theta)`), and `Pamp = idle + ratio max(mean(u i), 0) (Rdc + Rpar) /
//!   Rdc` the four exponential averages the meters report. Coil telemetry
//!   adds the ambient captured at initialisation; control and magnet
//!   telemetry use the live ambient parameter.
//!
//! Full scale: the output is held to digital full scale, a non-finite input
//! sample is 0 to the audio and the models and the most restrictive to the
//! peak axis. A model state that goes non-finite latches the 20 dB
//! fail-safe (`Health::MODEL_FAULT`) until reset. `EnableMitigation = 0` and
//! a tuning with neither thermal axis are refused.
//!
//! Hand-off: `save_state`/`restore_state` carry the monitor's and the
//! temperature predictor's coil and magnet rises, the four power averages
//! and the slow gain to the next stream, cooled for the gap.
//!
//! Fast axes (residuals 5, Daybreak t-4731): one sequential chain of
//! signed worst-sample allocations per decision on five band buffers:
//! displacement (fresh band models over the retained window, with the
//! protected-output model's state carry), velocity (fresh band models, from
//! 1 ms; the ignore switches mask only the committed cut), then sample peak
//! (the raw bank bands). One band follower per band takes the final request;
//! the audio applies `slow * sum(band * signal)`.
//!
//! Velocity fixed term (t-4751, t-4763): the zero-input carry of a
//! persistent Float32 full-band velocity model that advances on the
//! protected output. Displacement uses the corresponding protected-output
//! displacement carry (t-4800); the retained full-band displacement peak
//! supplies its old/new two-level bound. Motion carries share one Float32
//! biquad with the measured fused order.
//!
//! Known residuals against 25G83 (rig report):
//! - 96 kHz: the steady velocity margin on the fb8-sr96 law cases is
//!   shallower than the reference's (Daybreak t-4769);
//! - 48 kHz mid-band law cases and two programs sit within 0.02 x of the
//!   reference's velocity peak, some above it (Daybreak follow-up);
//! - the masker lattice is an input extracted from the Mac's macOS; without
//!   it there is no masking credit;
//! - host slices: at q1, q7 and q160 this unit is slice-independent by
//!   design.

// The DSP loops index several parallel per-band and per-channel arrays at
// once; an index reads better there than zipped iterators.
#![allow(clippy::needless_range_loop)]

use alloc::vec;
use alloc::vec::Vec;

mod laws;
pub use laws::{
    arbitrate_producer_segment, current_coefficients, lr2_current_sections, mask_lattice_resized,
    minimum_phase_triplet, modeled_velocity_peak, next_real_fft_len, release_lambda, temperature_candidate,
    transform_len, velocity_band_gains, velocity_band_gains_limit_window, velocity_band_gains_window, velocity_limit,
    BandGain, CurrentSections, Fft, Masker, RealFft, ThermalBranch,
};

use crate::blob::{BlobError, Pod};
use crate::{
    dsp, gap_or_zero, ChannelState, HandOff, Health, Io, ProtectionUnit, Telemetry, UnitKind, FAILSAFE_GAIN,
    MAX_CHANNELS,
};

/// Controller frame in frames at 48 kHz (spec 10: 256). The cadence is a
/// time, 5.333 ms: 512 frames at 96 kHz, see [`controller_frames`].
pub const CONTROLLER_FRAMES: usize = 256;
/// Power/thermal substep in frames at 48 kHz (spec 6.1: 32, eight per
/// controller frame).
pub const SUBSTEP_FRAMES: usize = 32;
/// Substeps per controller frame.
pub const SUBSTEPS: usize = CONTROLLER_FRAMES / SUBSTEP_FRAMES;

/// The native rate-family multiplier: one at 32/44.1/48 kHz, two at
/// 88.2/96 kHz and four at 176.4/192 kHz. Geometry is quantised by this
/// multiplier; it is not a continuously scaled time.
fn rate_family(rate: u32) -> usize {
    (libm::round(rate as f64 / 48_000.0) as usize).max(1)
}

/// The controller frame at `rate`: 256 frames in the 44.1/48 kHz family and
/// 512 in the 88.2/96 kHz family. The native controller caps there at the
/// 176.4/192 kHz family (four 128-frame substeps); 32 kHz uses 192 frames.
pub fn controller_frames(rate: u32) -> usize {
    if rate == 32_000 {
        192
    } else {
        (CONTROLLER_FRAMES * rate_family(rate)).min(2 * CONTROLLER_FRAMES)
    }
}

/// A millisecond geometry field converted to frames and rounded to the
/// native rate family's eight-frame vector cadence.
fn vector_frames(ms: f32, rate: u32) -> usize {
    let f = ms as f64 * 1e-3 * rate as f64;
    let vector = SUBSTEPS * rate_family(rate);
    // A zero look-ahead is native (t-4892 rate captures; t-4870 runtime
    // writes): no one-vector minimum.
    libm::round(f / vector as f64) as usize * vector
}
/// A `FilterbankLatency` in milliseconds as one filterbank stage in frames,
/// on the rate family's two-vector grid.
fn filterbank_stage_frames(ms: f32, rate: u32) -> usize {
    let f = ms as f64 * 1e-3 * rate as f64;
    let vector = 2 * SUBSTEPS * rate_family(rate);
    if rate == 32_000 {
        libm::floor(f / vector as f64) as usize * vector
    } else {
        libm::round(f / vector as f64) as usize * vector
    }
}

/// The `FilterbankLatency` the reference unit runs at, from the tuning's
/// total `Latency` (controller ID 0) and its speaker-response look-ahead, at
/// `rate`; `None` when they give no stage.
///
/// The reference builds its two filterbank stages from the total latency,
/// not from its own `FilterbankLatency` parameter. Rendered offline on
/// macOS 25G83, its output and delay stay bit-identical for every
/// `FilterbankLatency` tried (1 to 5 ms, saved in the preset or written
/// before initialisation), on a short and on a full preset, while the delay
/// follows `Latency`: the total rounded to whole frames, less the
/// look-ahead, halved and floored to the two-vector grid. A short preset
/// leaves the field out and the unit then publishes 2 ms while it runs a
/// 160-frame stage (2 x 160 + 32 = 352 frames at 48 kHz). This reproduces
/// the measured delays at 32, 44.1, 48, 88.2 and 96 kHz and for total
/// latencies from 4 to 9 ms with the look-ahead the tunings carry. A
/// look-ahead off the stage grid (not a multiple of two vectors) leaves the
/// reference's total where it was; this engine's total is then shorter by
/// the remainder, which its controller-cadence check still bounds.
pub fn effective_filterbank_latency_ms(latency_ms: f32, lookahead_ms: f32, rate: u32) -> Option<f32> {
    let ok = |v: f32| v.is_finite() && v >= 0.0;
    if !(ok(latency_ms) && ok(lookahead_ms)) || rate == 0 {
        return None;
    }
    let total = libm::round(latency_ms as f64 * 1e-3 * rate as f64);
    if total > (1u64 << 20) as f64 {
        return None;
    }
    let vector = 2 * SUBSTEPS * rate_family(rate);
    let stage = (total as usize).checked_sub(vector_frames(lookahead_ms, rate))? / 2 / vector * vector;
    // The nearest millisecond value, nudged up past any float shortfall so
    // `filterbank_stage_frames` gives back exactly this stage.
    let mut ms = (stage as f64 * 1e3 / rate as f64) as f32;
    for _ in 0..8 {
        if filterbank_stage_frames(ms, rate) >= stage {
            break;
        }
        ms = f32::from_bits(ms.to_bits() + 1);
    }
    (filterbank_stage_frames(ms, rate) == stage).then_some(ms)
}
/// Filterbank bands.
pub const BANDS: usize = 5;
/// Taps of the property-6632 pressure response.
pub const PRESSURE_TAPS: usize = 1024;

/// The highest stream rate the unit runs at: the 176.4/192 kHz family, where
/// the native controller caps ([`controller_frames`]).
pub const MAX_STREAM_RATE: u32 = 192_000;
const EPS: f64 = f32::MIN_POSITIVE as f64;
/// The 0.99 downward target of every gain law (rig laws 5, 8; spec 15.4).
const CUT: f32 = 0.99;

/// Native realizes the ordinary sample-peak request window one bank sample
/// before the retained audio/model window; the span stays unchanged.
fn realize_peak_window(dst: &mut [f32], previous: f32, bank: &[f32]) {
    debug_assert_eq!(dst.len(), bank.len());
    if let Some((first, rest)) = dst.split_first_mut() {
        *first = previous;
        let n = rest.len();
        rest.copy_from_slice(&bank[..n]);
    }
}

/// The declared maximum of the `VelocityLimit*` parameters, m/s: the
/// velocity curve's last anchor (residuals section 4), not a runtime cap.
const VELOCITY_PARAM_MAX: f32 = 2.0;

/// Bits of [`ChannelParams::model_generic`]: the manager's
/// `UseGenericModelParametersRdc` and `...Resonator1` flags. A generic field
/// takes the tuning's embedded family row (resolved by the compiler) and
/// does not follow later writes of the block's own field (rig law 1).
pub mod companion;

pub mod generic {
    pub const ADM_RDC: u32 = 1 << 0;
    pub const ADM_RES1: u32 = 1 << 1;
    pub const DISP_RDC: u32 = 1 << 2;
    pub const DISP_RES1: u32 = 1 << 3;
    pub const VEL_RDC: u32 = 1 << 4;
    pub const VEL_RES1: u32 = 1 << 5;
}

#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChannelParams {
    /// Host program port feeding this channel.
    pub source: u32,
    pub volts_full_scale: f32,
    pub parasitic_resistance: f32,
    /// Admittance (current) model of the channel's speaker type.
    pub rdc: f32,
    pub bl: f32,
    pub mms_kg: f32,
    pub rms: f32,
    pub kms: f32,
    /// Displacement model.
    pub disp_rdc: f32,
    pub disp_bl: f32,
    pub disp_mms_kg: f32,
    pub disp_rms: f32,
    pub disp_kms: f32,
    /// Velocity model.
    pub vel_rdc: f32,
    pub vel_bl: f32,
    pub vel_mms_kg: f32,
    pub vel_rms: f32,
    pub vel_kms: f32,
    /// Thermal type block.
    pub rth_vc: f32,
    pub tau_vc: f32,
    pub rth_mag: f32,
    pub tau_mag: f32,
    pub ambient: f32,
    /// Limits.
    pub amplitude_limit: f32,
    pub displacement_limit: f32,
    /// Velocity plateaus `VelocityLimit0..2`, m/s.
    pub velocity_limit: [f32; 3],
    /// Mask energy knots `MaskEnergy0..3`, dB.
    pub mask_energy_db: [f32; 4],
    /// `MaskBandMin`, `MaskBandMax`, Hz.
    pub mask_band_hz: [f32; 2],
    /// `MaskAttack`, `MaskRelease`, s.
    pub mask_attack_s: f32,
    pub mask_release_s: f32,
    /// `MaskAttackFast`, s, and `MaskAttackRange`, dB.
    pub mask_attack_fast_s: f32,
    pub mask_attack_range_db: f32,
    pub max_velocity_attenuation_db: f32,
    pub velocity_ignore_low_band: u32,
    pub velocity_ignore_high_band: u32,
    pub temperature_soft_limit: f32,
    pub temperature_hard_limit: f32,
    pub temperature_headroom: f32,
    pub max_temperature_attenuation_db: f32,
    /// `BandCenter0..4`, Hz.
    pub band_center_hz: [f32; BANDS],
    /// `Bandwidth` enum 0/1/2.
    pub bandwidth: u32,
    /// The sample-peak reserve: the linear `PilotToneAmplitude_dB` of the
    /// channel's tuning bank, kept free even with the pilot off (rig law 6).
    pub pilot_reserve: f32,
    /// [`generic`] flags of the three models.
    pub model_generic: u32,
    /// The tuning's embedded family row (spec 15.1): Rdc, Bl, Mms (kg),
    /// Rms, Kms. A field whose generic flag is set takes its value from here.
    pub family: [f32; 5],
    /// Each model block's own fields, admittance, displacement, velocity, in
    /// the same order; the model fields above are these resolved against the
    /// flags (see [`ChannelParams::resolve_models`]).
    pub explicit: [[f32; 5]; 3],
    /// Number of pressure-response taps (0 without property 6632, else
    /// [`PRESSURE_TAPS`]).
    pub pressure_taps: u32,
    pub pressure_fir: [f32; PRESSURE_TAPS],
    /// Resonator compensation ahead of the limiter ([`crate::resonator`]),
    /// from the type's acceleration-manager block when CompensateResonators
    /// is on and that block sets UseCompensation: enabled (0 or 1),
    /// DesiredResonatorFrequency (Hz), DesiredResonatorQuality, MaxDCBoost
    /// and MaxResonanceCut (dB), then that block's model resolved against
    /// its generic flags like the other managers': Rdc, Bl, Mms (kg), Rms,
    /// Kms.
    pub compensation: [f32; 10],
    /// The power-path admittance bound, >= 1: the current models' numerator
    /// is multiplied by it. 1 runs the current model as it stands. Above 1,
    /// the tuning's admittance model enables an inductive (LR2) branch that
    /// the current model leaves out and whose omission would lower the
    /// modeled power somewhere below Nyquist; the compiler sets the smallest
    /// factor with which `Re Y` of the model without the branch is at or
    /// above `Re Y` with it at every frequency, from the channel's own
    /// resolved model, so the modeled electrical power (and with it every
    /// thermal and power estimate) stays at or above the full model's.
    /// Optional passive LR2 inductive branch `[R2 (ohms), Le (H), L2 (H)]` in
    /// series with `Rdc` and the first mechanical resonator:
    /// `Z_lr2(s) = s Le + (R2 s L2) / (R2 + s L2)`. All zeros (or `Le == 0`
    /// with either `R2 == 0` or `L2 == 0`) leaves the branch off and runs the
    /// single-biquad current model bit-identically.
    pub lr2: [f32; 3],
    pub admittance_bound: f32,
}

impl ChannelParams {
    /// Set the three models' fields from their blocks' own values and the
    /// family row, by the generic flags (spec 15.1, rig law 1).
    pub fn resolve_models(&mut self) {
        let flags = [
            (generic::ADM_RDC, generic::ADM_RES1),
            (generic::DISP_RDC, generic::DISP_RES1),
            (generic::VEL_RDC, generic::VEL_RES1),
        ];
        let mut r = [[0.0f32; 5]; 3];
        for (m, &(rdc_bit, res_bit)) in flags.iter().enumerate() {
            for k in 0..5 {
                let bit = if k == 0 { rdc_bit } else { res_bit };
                r[m][k] = if self.model_generic & bit != 0 { self.family[k] } else { self.explicit[m][k] };
            }
        }
        [self.rdc, self.bl, self.mms_kg, self.rms, self.kms] = r[0];
        [self.disp_rdc, self.disp_bl, self.disp_mms_kg, self.disp_rms, self.disp_kms] = r[1];
        [self.vel_rdc, self.vel_bl, self.vel_mms_kg, self.vel_rms, self.vel_kms] = r[2];
    }
}

impl Default for ChannelParams {
    fn default() -> Self {
        ChannelParams {
            source: 0,
            volts_full_scale: 0.0,
            parasitic_resistance: 0.0,
            rdc: 0.0,
            bl: 0.0,
            mms_kg: 0.0,
            rms: 0.0,
            kms: 0.0,
            disp_rdc: 0.0,
            disp_bl: 0.0,
            disp_mms_kg: 0.0,
            disp_rms: 0.0,
            disp_kms: 0.0,
            vel_rdc: 0.0,
            vel_bl: 0.0,
            vel_mms_kg: 0.0,
            vel_rms: 0.0,
            vel_kms: 0.0,
            rth_vc: 0.0,
            tau_vc: 0.0,
            rth_mag: 0.0,
            tau_mag: 0.0,
            ambient: 0.0,
            amplitude_limit: 0.0,
            displacement_limit: 0.0,
            velocity_limit: [0.0; 3],
            mask_energy_db: [0.0; 4],
            mask_band_hz: [0.0; 2],
            mask_attack_s: 0.0,
            mask_release_s: 0.0,
            mask_attack_fast_s: 0.0,
            mask_attack_range_db: 0.0,
            max_velocity_attenuation_db: 0.0,
            velocity_ignore_low_band: 0,
            velocity_ignore_high_band: 0,
            temperature_soft_limit: 0.0,
            temperature_hard_limit: 0.0,
            temperature_headroom: 0.0,
            max_temperature_attenuation_db: 0.0,
            band_center_hz: [0.0; BANDS],
            bandwidth: 0,
            pilot_reserve: 0.0,
            model_generic: 0,
            family: [0.0; 5],
            explicit: [[0.0; 5]; 3],
            pressure_taps: 0,
            pressure_fir: [0.0; PRESSURE_TAPS],
            compensation: [0.0; 10],
            lr2: [0.0; 3],
            admittance_bound: 1.0,
        }
    }
}

/// The low-band release value the unit declares as its default (its
/// declared range is -1 to 20000 ms): band 0 releases with the fast
/// release time.
pub const LOW_BAND_RELEASE_FOLLOWS_FAST: f32 = -1.0;

#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Params {
    pub channels: u32,
    pub sample_rate: u32,
    pub enable_mitigation: u32,
    pub control_sample_peak: u32,
    pub control_displacement: u32,
    pub control_velocity: u32,
    pub control_power: u32,
    pub control_temperature: u32,
    pub link_slow_gains: u32,
    pub unlink_temperature_gains: u32,
    /// Model-only operation: `BypassSysId = 1` and
    /// `EnableClosedLoopTemperature = 0`.
    pub model_only: u32,
    pub attack_time_ms: f32,
    pub fast_release_time_ms: f32,
    pub slow_release_time_ms: f32,
    /// Band 0's release. The unit declares -1 as its default
    /// ([`LOW_BAND_RELEASE_FOLLOWS_FAST`]): band 0 then releases with
    /// `fast_release_time_ms` (see [`Params::low_band_release_ms`]).
    pub low_band_release_time_ms: f32,
    pub filterbank_latency_ms: f32,
    pub speaker_response_lookahead_ms: f32,
    pub power_time_scale_s: [f32; 4],
    pub power_hard_limit_w: [f32; 4],
    pub power_soft_limit_pct: [f32; 4],
    pub power_budgets_scale: f32,
    /// `TemperatureResponseRateFactor` (the six-lane schema's controller
    /// field 27; 0 in the base schema): an additive floor on the
    /// temperature candidate's allocation weight ([`laws::temperature_candidate`]).
    pub temperature_rate_factor: f32,
    pub max_power_attenuation_db: f32,
    pub low_rail_idle_power_w: f32,
    pub low_rail_power_ratio: f32,
    /// Nonzero when mid/high rails or battery input are in use.
    pub other_power_features: u32,
    /// Runtime CPMS budgets (property 64008, set by the platform after
    /// initialisation): when present they replace the four power hard
    /// limits, a key the platform does not send being 50 W (spec 6.1, 8).
    pub runtime_budget_present: u32,
    pub runtime_budget_w: [f32; 4],
    /// The masker's bucket lattice for the 640-point transform (residuals
    /// 3): 100 exclusive end bins, extracted from the Mac's own macOS at
    /// provisioning. `mask_lattice_len` is 100 when present, else 0; without
    /// it the masker gives no masking credit (the velocity limit stays at
    /// `VelocityLimit0`).
    pub mask_lattice_len: u32,
    pub mask_lattice: [u32; laws::MASK_BUCKETS],
    pub ch: [ChannelParams; MAX_CHANNELS],
}

// SAFETY: repr(C) of u32/f32 fields and arrays of them, no padding.
unsafe impl Pod for Params {}
// SAFETY: as above.
unsafe impl Pod for ChannelParams {}

const CH_WORDS: usize = 88 + PRESSURE_TAPS;
const _: () = assert!(core::mem::size_of::<ChannelParams>() == CH_WORDS * 4);
const _: () = assert!(core::mem::size_of::<Params>() == (41 + laws::MASK_BUCKETS + MAX_CHANNELS * CH_WORDS) * 4);

impl Default for Params {
    fn default() -> Self {
        Params {
            channels: 0,
            sample_rate: 0,
            enable_mitigation: 0,
            control_sample_peak: 0,
            control_displacement: 0,
            control_velocity: 0,
            control_power: 0,
            control_temperature: 0,
            link_slow_gains: 0,
            unlink_temperature_gains: 0,
            model_only: 0,
            attack_time_ms: 0.0,
            fast_release_time_ms: 0.0,
            slow_release_time_ms: 0.0,
            low_band_release_time_ms: 0.0,
            filterbank_latency_ms: 0.0,
            speaker_response_lookahead_ms: 0.0,
            power_time_scale_s: [0.0; 4],
            power_hard_limit_w: [0.0; 4],
            power_soft_limit_pct: [0.0; 4],
            power_budgets_scale: 1.0,
            temperature_rate_factor: 0.0,
            max_power_attenuation_db: 0.0,
            low_rail_idle_power_w: 0.0,
            low_rail_power_ratio: 0.0,
            other_power_features: 0,
            runtime_budget_present: 0,
            runtime_budget_w: [0.0; 4],
            mask_lattice_len: 0,
            mask_lattice: [0; laws::MASK_BUCKETS],
            ch: [ChannelParams::default(); MAX_CHANNELS],
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InitError {
    Blob(BlobError),
    Invalid(&'static str),
    Unsupported(&'static str),
}

/// The unit's AU parameter IDs (specification section 9.7): all global
/// scope, the per-type and per-channel fields encoded in the ID block.
pub mod ids {
    pub const ENABLE_CLOSED_LOOP_TEMPERATURE: u32 = 1;
    pub const BYPASS_SYS_ID: u32 = 2048 + 3;
    pub const CH_TUNING: u32 = 2048 + 4;
    pub const CH_SPEAKER_TYPE: u32 = 21504;
    /// Model managers within a type: impedance, admittance, displacement,
    /// velocity, acceleration.
    pub const MANAGER_IMPEDANCE: u32 = 0;
    pub const MANAGER_ADMITTANCE: u32 = 1;
    pub const MANAGER_DISPLACEMENT: u32 = 2;
    pub const MANAGER_VELOCITY: u32 = 3;
    pub const MANAGER_ACCELERATION: u32 = 4;
    pub fn model(manager: u32, ty: u32, k: u32) -> u32 {
        3072 + 1024 * (3 * manager + ty) + k
    }
    pub fn thermal(ty: u32, k: u32) -> u32 {
        18432 + 1024 * ty + k
    }
    /// Pilot blocks of tuning banks 0, 1, 2.
    pub const PILOT: [u32; 3] = [1024, 22528, 23552];
    pub const P_AMPLITUDE_DB: u32 = 2;
    pub fn controller(k: u32) -> u32 {
        1048576 + k
    }
    pub fn amp0(k: u32) -> u32 {
        1049600 + k
    }
    /// Amplifier models 1 and 2 (no `IgnoreCPMS` slot: offset 0 is the
    /// low-rail idle power).
    pub fn amp(model: u32, k: u32) -> u32 {
        1050624 + 1024 * (model - 1) + k
    }
    pub fn channel(c: u32, k: u32) -> u32 {
        1058816 + 1024 * c + k
    }
    // Model-block field offsets.
    pub const M_USE_GENERIC_RDC: u32 = 0;
    pub const M_RDC: u32 = 1;
    pub const M_ENABLE_RES1: u32 = 2;
    pub const M_USE_GENERIC_RES1: u32 = 3;
    pub const M_BL: u32 = 4;
    pub const M_MMS_G: u32 = 5;
    pub const M_RMS: u32 = 6;
    pub const M_KMS: u32 = 7;
    pub const M_ENABLE_RES2: u32 = 8;
    pub const M_ENABLE_LR2: u32 = 13;
    /// The inductive branch's generic flag and its three fields: the series
    /// resistance R2 of the R2 || L2 branch, the voice-coil inductance Le and
    /// L2. TODO(SPEC): the field names are not specified; this order is the
    /// one whose impedance fits our own V/I sense measurements of the
    /// speakers (docs/LSID.md, "The inductive branch").
    pub const M_USE_GENERIC_LR2: u32 = 14;
    pub const M_LR2_R2: u32 = 15;
    pub const M_LR2_LE: u32 = 16;
    pub const M_LR2_L2: u32 = 17;
    pub const M_CREEP: u32 = 18;
    pub const M_USE_COMPENSATION: u32 = 24;
    pub const M_DESIRED_RESONATOR_HZ: u32 = 25;
    pub const M_DESIRED_RESONATOR_Q: u32 = 26;
    pub const M_MAX_DC_BOOST_DB: u32 = 27;
    pub const M_MAX_RESONANCE_CUT_DB: u32 = 28;
    pub const M_PASSIVE_RADIATOR: u32 = 29;
    // Thermal-block offsets.
    pub const T_RTH_VC: u32 = 3;
    pub const T_TAU_VC: u32 = 4;
    pub const T_RTH_MG: u32 = 5;
    pub const T_TAU_MG: u32 = 6;
    pub const T_AMBIENT: u32 = 7;
    pub const T_ENABLE: u32 = 15;
    // Controller-general offsets.
    /// The unit's total algorithmic latency in milliseconds; it sets the
    /// filterbank geometry ([`super::effective_filterbank_latency_ms`]).
    pub const C_LATENCY: u32 = 0;
    pub const C_FAST_RELEASE: u32 = 1;
    pub const C_SLOW_RELEASE: u32 = 2;
    pub const C_ENABLE_MITIGATION: u32 = 3;
    pub const C_CONTROL_SAMPLE_PEAK: u32 = 4;
    pub const C_CONTROL_DISPLACEMENT: u32 = 5;
    pub const C_CONTROL_VELOCITY: u32 = 6;
    pub const C_CONTROL_POWER: u32 = 7;
    pub const C_CONTROL_TEMPERATURE: u32 = 8;
    pub const C_LINK_SLOW: u32 = 10;
    pub const C_COMPENSATE_RESONATORS: u32 = 11;
    pub const C_USE_FAST_PEAK: u32 = 14;
    pub const C_LOOKAHEAD: u32 = 16;
    pub const C_ATTACK: u32 = 17;
    pub const C_LOW_BAND_RELEASE: u32 = 18;
    pub const C_UNLINK_TEMPERATURE: u32 = 19;
    pub const C_POWER_BUDGETS_SCALE: u32 = 20;
    pub const C_FILTERBANK_LATENCY: u32 = 21;
    // Amplifier model 0 offsets (1..12 are the model fields).
    pub const A_LOW_IDLE: u32 = 1;
    pub const A_LOW_RATIO: u32 = 2;
    pub const A_ENABLE_MID: u32 = 3;
    pub const A_ENABLE_HIGH: u32 = 8;
    pub const A_TIME_SCALE: u32 = 13;
    pub const A_HARD_LIMIT: u32 = 17;
    pub const A_SOFT_LIMIT: u32 = 21;
    pub const A_MAX_ATTENUATION: u32 = 25;
    pub const A_USE_BATTERY: u32 = 26;
    // Channel-block offsets.
    pub const CH_VOLTS_FS: u32 = 0;
    pub const CH_PARASITIC: u32 = 1;
    pub const CH_DISPLACEMENT_LIMIT: u32 = 2;
    pub const CH_TEMP_HARD: u32 = 3;
    pub const CH_TEMP_SOFT: u32 = 4;
    pub const CH_MASK_BAND_MIN: u32 = 5;
    pub const CH_MASK_BAND_MAX: u32 = 6;
    pub const CH_MASK_ATTACK: u32 = 7;
    pub const CH_MASK_RELEASE: u32 = 8;
    pub const CH_VELOCITY_LIMIT0: u32 = 9;
    pub const CH_MASK_ENERGY0: u32 = 12;
    pub const CH_AMPLITUDE_LIMIT: u32 = 16;
    pub const CH_BAND_CENTER0: u32 = 17;
    pub const CH_MAX_VELOCITY_ATTEN: u32 = 22;
    pub const CH_VELOCITY_IGNORE_LOW: u32 = 23;
    pub const CH_VELOCITY_IGNORE_HIGH: u32 = 24;
    pub const CH_MAX_TEMP_ATTEN: u32 = 25;
    pub const CH_TEMP_HEADROOM: u32 = 26;
    pub const CH_MASK_ATTACK_FAST_MS: u32 = 27;
    pub const CH_MASK_ATTACK_RANGE: u32 = 28;
    pub const CH_BANDWIDTH: u32 = 29;
    pub const CH_POWER_AMP_MODEL: u32 = 32;
}

impl Params {
    /// A runtime look-ahead write: finite and non-negative. Its window
    /// position is checked by the unit against the fixed geometry.
    fn validate_runtime_lookahead(&self) -> Result<(), InitError> {
        let v = self.speaker_response_lookahead_ms;
        if v.is_finite() && v >= 0.0 {
            Ok(())
        } else {
            Err(InitError::Invalid("latency"))
        }
    }

    /// The release band 0 runs with: `low_band_release_time_ms`, or the
    /// fast release when it holds the unit's own default, -1. Measured on
    /// macOS 27.2 (26B8125): a preset with -1 renders bit-identically to the
    /// same preset with the low-band release set to its fast release, and
    /// differently from every other value tried.
    pub fn low_band_release_ms(&self) -> f32 {
        if self.low_band_release_time_ms == LOW_BAND_RELEASE_FOLLOWS_FAST {
            self.fast_release_time_ms
        } else {
            self.low_band_release_time_ms
        }
    }

    /// Structural checks only: the model trusts the tuning's values.
    pub fn validate(&self) -> Result<(), InitError> {
        let n = self.channels as usize;
        if n == 0 || n > MAX_CHANNELS || self.sample_rate == 0 {
            return Err(InitError::Invalid("geometry"));
        }
        let pos = |v: f32| v.is_finite() && v > 0.0;
        let nonneg = |v: f32| v.is_finite() && v >= 0.0;
        if !(pos(self.attack_time_ms)
            && pos(self.fast_release_time_ms)
            && pos(self.slow_release_time_ms)
            && pos(self.low_band_release_ms()))
        {
            return Err(InitError::Invalid("controller times"));
        }
        if !(nonneg(self.filterbank_latency_ms) && nonneg(self.speaker_response_lookahead_ms)) {
            return Err(InitError::Invalid("latency"));
        }
        if !self.temperature_rate_factor.is_finite() {
            return Err(InitError::Invalid("temperature rate factor"));
        }
        // The bound only ever raises the modeled current.
        if self.ch[..n].iter().any(|c| !(c.admittance_bound.is_finite() && c.admittance_bound >= 1.0)) {
            return Err(InitError::Invalid("admittance bound"));
        }
        for c in &self.ch[..n] {
            if !c.lr2.iter().all(|v| v.is_finite() && *v >= 0.0) {
                return Err(InitError::Invalid("admittance lr2"));
            }
        }
        // The bank needs a centre tap and at least one on each side, and its
        // look-ahead region must fit in one controller frame.
        let ctl = controller_frames(self.sample_rate);
        if self.filterbank_frames() < 2 || self.latency_frames() > 16384 {
            return Err(InitError::Invalid("latency"));
        }
        if self.output_offset_frames() >= ctl {
            return Err(InitError::Invalid("look-ahead region against the controller cadence"));
        }
        // review of #31, finding 8: the controller decides once per frame
        // over the samples still in the delay line, so a latency shorter
        // than one controller frame lets a transient leave undecided
        if self.latency_frames() < ctl {
            return Err(InitError::Invalid("latency below the controller cadence"));
        }
        for j in 0..4 {
            if !(pos(self.power_time_scale_s[j])
                && pos(self.power_hard_limit_w[j])
                && self.power_soft_limit_pct[j].is_finite())
            {
                return Err(InitError::Invalid("power budgets"));
            }
        }
        if self.runtime_budget_present != 0 && !self.runtime_budget_w.iter().all(|&v| pos(v)) {
            return Err(InitError::Invalid("runtime power budgets"));
        }
        if !(pos(self.power_budgets_scale)
            && nonneg(self.max_power_attenuation_db)
            && nonneg(self.low_rail_idle_power_w)
            && pos(self.low_rail_power_ratio))
        {
            return Err(InitError::Invalid("amplifier model"));
        }
        let mut seen = 0u32;
        for c in &self.ch[..n] {
            if c.source as usize >= n || seen & (1 << c.source) != 0 {
                return Err(InitError::Invalid("channel source"));
            }
            seen |= 1 << c.source;
            let mech = [
                c.rdc,
                c.bl,
                c.mms_kg,
                c.rms,
                c.kms,
                c.disp_rdc,
                c.disp_bl,
                c.disp_mms_kg,
                c.disp_rms,
                c.disp_kms,
                c.vel_rdc,
                c.vel_bl,
                c.vel_mms_kg,
                c.vel_rms,
                c.vel_kms,
            ];
            if !(pos(c.volts_full_scale) && nonneg(c.parasitic_resistance) && mech.iter().all(|&v| pos(v))) {
                return Err(InitError::Invalid("loudspeaker model"));
            }
            if (c.lr2[1] > 0.0 || (c.lr2[0] > 0.0 && c.lr2[2] > 0.0))
                && lr2_current_sections(
                    c.rdc as f64,
                    c.bl as f64,
                    c.mms_kg as f64,
                    c.rms as f64,
                    c.kms as f64,
                    [c.lr2[0] as f64, c.lr2[1] as f64, c.lr2[2] as f64],
                    self.sample_rate as f64,
                )
                .is_none()
            {
                return Err(InitError::Invalid("admittance lr2"));
            }
            if !(pos(c.rth_vc) && pos(c.tau_vc) && pos(c.rth_mag) && pos(c.tau_mag) && c.ambient.is_finite()) {
                return Err(InitError::Invalid("thermal model"));
            }
            if !(nonneg(c.pilot_reserve) && c.pilot_reserve < c.amplitude_limit) {
                return Err(InitError::Invalid("pilot reserve"));
            }
            if !(pos(c.amplitude_limit) && pos(c.displacement_limit) && c.velocity_limit.iter().all(|&v| pos(v))) {
                return Err(InitError::Invalid("limits"));
            }
            if !(c.mask_energy_db.iter().all(|v| v.is_finite())
                && c.mask_energy_db.windows(2).all(|w| w[0] <= w[1])
                && c.velocity_limit.windows(2).all(|w| w[0] <= w[1]))
            {
                return Err(InitError::Invalid("velocity mask curve"));
            }
            let nyq = self.sample_rate as f32 / 2.0;
            if !(pos(c.mask_band_hz[0])
                && c.mask_band_hz[0] < c.mask_band_hz[1]
                && c.mask_band_hz[1] < nyq
                && pos(c.mask_attack_s)
                && pos(c.mask_release_s)
                && pos(c.mask_attack_fast_s)
                && nonneg(c.mask_attack_range_db))
            {
                return Err(InitError::Invalid("velocity mask detector"));
            }
            if !(c.band_center_hz.iter().all(|&f| pos(f) && f < nyq)
                && c.band_center_hz.windows(2).all(|w| w[0] < w[1])
                && c.bandwidth <= 2)
            {
                return Err(InitError::Invalid("filterbank"));
            }
            if !(c.pressure_taps == 0 || c.pressure_taps as usize == PRESSURE_TAPS)
                || !c.pressure_fir.iter().all(|v| v.is_finite())
            {
                return Err(InitError::Invalid("pressure response"));
            }
            if !(c.temperature_soft_limit.is_finite()
                && c.temperature_hard_limit.is_finite()
                && c.temperature_headroom.is_finite()
                && nonneg(c.max_temperature_attenuation_db)
                && nonneg(c.max_velocity_attenuation_db))
            {
                return Err(InitError::Invalid("temperature limits"));
            }
        }
        Ok(())
    }

    /// One filterbank stage in frames.
    pub fn filterbank_frames(&self) -> usize {
        filterbank_stage_frames(self.filterbank_latency_ms, self.sample_rate)
    }

    /// The speaker-response look-ahead in frames.
    pub fn lookahead_frames(&self) -> usize {
        vector_frames(self.speaker_response_lookahead_ms, self.sample_rate)
    }

    /// Frames between the bank stage and the output: one more filterbank
    /// stage plus the look-ahead (192 at 48 kHz).
    pub fn output_offset_frames(&self) -> usize {
        self.filterbank_frames() + self.lookahead_frames()
    }

    /// The reference unit's algorithmic latency in frames: two filterbank
    /// stages plus the speaker response look-ahead (352 at 48 kHz).
    pub fn latency_frames(&self) -> usize {
        2 * self.filterbank_frames() + self.lookahead_frames()
    }

    /// This unit's latency: the reference's plus the one controller frame
    /// it buffers to be independent of the host slicing (608 at 48 kHz).
    pub fn unit_latency_frames(&self) -> usize {
        self.latency_frames() + controller_frames(self.sample_rate)
    }

    /// The protection a unit built from parameters must carry: mitigation on
    /// and at least one thermal axis (safety review of #31, finding 7). The
    /// reference runs any configuration (with mitigation off it only delays
    /// the program), and so does the unit's `set_parameter` for the
    /// differential rig.
    pub fn check_protects(&self) -> Result<(), InitError> {
        if self.enable_mitigation == 0 {
            return Err(InitError::Invalid("mitigation disabled"));
        }
        if self.control_power == 0 && self.control_temperature == 0 {
            return Err(InitError::Invalid("no thermal axis enabled"));
        }
        Ok(())
    }

    /// Decode and check a complete blob.
    pub fn from_blob(bytes: &[u8]) -> Result<Self, InitError> {
        let (h, payload) = crate::blob::Header::parse(bytes).map_err(InitError::Blob)?;
        if h.unit != UnitKind::Lsm2 as u32 {
            return Err(InitError::Invalid("unit kind"));
        }
        let p = Params::from_bytes(payload).map_err(InitError::Blob)?;
        if p.channels != h.channels || p.sample_rate != h.sample_rate {
            return Err(InitError::Invalid("header and payload disagree"));
        }
        p.validate()?;
        p.check_protects()?;
        Ok(p)
    }

    /// Set one AU parameter by its ID (section 9.7), as the host does after
    /// initialisation. False for an ID the payload does not carry, a value
    /// that is not a selector where one is needed, or a field the unit
    /// fixes at initialisation (`FilterbankLatency`: rig law 10). Fields a
    /// generic flag resolves keep the family row (rig law 1).
    pub fn set(&mut self, id: u32, v: f32) -> bool {
        use ids as d;
        let flag = |v: f32| (v != 0.0) as u32;
        let n = self.channels;
        if (d::controller(0)..=d::controller(22)).contains(&id) {
            let k = id - d::controller(0);
            match k {
                d::C_FAST_RELEASE => self.fast_release_time_ms = v,
                d::C_SLOW_RELEASE => self.slow_release_time_ms = v,
                d::C_ENABLE_MITIGATION => self.enable_mitigation = flag(v),
                d::C_CONTROL_SAMPLE_PEAK => self.control_sample_peak = flag(v),
                d::C_CONTROL_DISPLACEMENT => self.control_displacement = flag(v),
                d::C_CONTROL_VELOCITY => self.control_velocity = flag(v),
                d::C_CONTROL_POWER => self.control_power = flag(v),
                d::C_CONTROL_TEMPERATURE => self.control_temperature = flag(v),
                d::C_LINK_SLOW => self.link_slow_gains = flag(v),
                d::C_LOOKAHEAD => self.speaker_response_lookahead_ms = v,
                d::C_ATTACK => self.attack_time_ms = v,
                d::C_LOW_BAND_RELEASE => self.low_band_release_time_ms = v,
                d::C_UNLINK_TEMPERATURE => self.unlink_temperature_gains = flag(v),
                d::C_POWER_BUDGETS_SCALE => self.power_budgets_scale = v,
                // fixed at initialisation: a later write has no effect (rig law 10)
                d::C_FILTERBANK_LATENCY => {}
                _ => return false,
            }
            return true;
        }
        if (d::amp0(0)..=d::amp0(36)).contains(&id) {
            let k = id - d::amp0(0);
            match k {
                d::A_LOW_IDLE => self.low_rail_idle_power_w = v,
                d::A_LOW_RATIO => self.low_rail_power_ratio = v,
                k if (d::A_TIME_SCALE..d::A_TIME_SCALE + 4).contains(&k) => {
                    self.power_time_scale_s[(k - d::A_TIME_SCALE) as usize] = v
                }
                k if (d::A_HARD_LIMIT..d::A_HARD_LIMIT + 4).contains(&k) => {
                    self.power_hard_limit_w[(k - d::A_HARD_LIMIT) as usize] = v
                }
                k if (d::A_SOFT_LIMIT..d::A_SOFT_LIMIT + 4).contains(&k) => {
                    self.power_soft_limit_pct[(k - d::A_SOFT_LIMIT) as usize] = v
                }
                d::A_MAX_ATTENUATION => self.max_power_attenuation_db = v,
                _ => return false,
            }
            return true;
        }
        // Type-A pilot amplitude: the peak reserve of channels on bank 0.
        if id == d::PILOT[0] + d::P_AMPLITUDE_DB {
            for c in &mut self.ch[..n as usize] {
                c.pilot_reserve = libm::pow(10.0, v as f64 / 20.0) as f32;
            }
            return true;
        }
        // the rest of the pilot block: the reserve holds with the pilot off
        // or on (rig law 6), and this unit generates no pilot
        if (d::PILOT[0]..d::PILOT[0] + 8).contains(&id) {
            return true;
        }
        // Type-A thermal and model blocks (both channels select type A on
        // every lsm2 tuning the compiler accepts with one type).
        if (d::thermal(0, 0)..d::thermal(0, 16)).contains(&id) {
            let k = id - d::thermal(0, 0);
            for c in &mut self.ch[..n as usize] {
                match k {
                    d::T_RTH_VC => c.rth_vc = v,
                    d::T_TAU_VC => c.tau_vc = v,
                    d::T_RTH_MG => c.rth_mag = v,
                    d::T_TAU_MG => c.tau_mag = v,
                    d::T_AMBIENT => c.ambient = v,
                    _ => return false,
                }
            }
            return true;
        }
        // Type-A model blocks. The impedance block and the fields no model
        // uses (inductance, second resonator, creep, compensation, passive
        // radiator) are accepted and inert (rig law 2; the family row does
        // not follow the impedance block, rig law 1).
        if (d::model(d::MANAGER_IMPEDANCE, 0, 0)..d::model(d::MANAGER_IMPEDANCE, 0, 37)).contains(&id) {
            return true;
        }
        for (mi, m, rdc_bit, res_bit) in [
            (0usize, d::MANAGER_ADMITTANCE, generic::ADM_RDC, generic::ADM_RES1),
            (1, d::MANAGER_DISPLACEMENT, generic::DISP_RDC, generic::DISP_RES1),
            (2, d::MANAGER_VELOCITY, generic::VEL_RDC, generic::VEL_RES1),
        ] {
            if !(d::model(m, 0, 0)..d::model(m, 0, 37)).contains(&id) {
                continue;
            }
            let k = id - d::model(m, 0, 0);
            for c in &mut self.ch[..n as usize] {
                match k {
                    d::M_USE_GENERIC_RDC => c.model_generic = (c.model_generic & !rdc_bit) | (flag(v) * rdc_bit),
                    d::M_USE_GENERIC_RES1 => c.model_generic = (c.model_generic & !res_bit) | (flag(v) * res_bit),
                    d::M_RDC => c.explicit[mi][0] = v,
                    d::M_BL => c.explicit[mi][1] = v,
                    d::M_MMS_G => c.explicit[mi][2] = v * 1e-3,
                    d::M_RMS => c.explicit[mi][3] = v,
                    d::M_KMS => c.explicit[mi][4] = v,
                    _ => {}
                }
                c.resolve_models();
            }
            return true;
        }
        for c in 0..n {
            if !(d::channel(c, 0)..d::channel(c, 33)).contains(&id) {
                continue;
            }
            let k = id - d::channel(c, 0);
            let x = &mut self.ch[c as usize];
            match k {
                d::CH_VOLTS_FS => x.volts_full_scale = v,
                d::CH_PARASITIC => x.parasitic_resistance = v,
                d::CH_DISPLACEMENT_LIMIT => x.displacement_limit = v,
                d::CH_TEMP_HARD => x.temperature_hard_limit = v,
                d::CH_TEMP_SOFT => x.temperature_soft_limit = v,
                d::CH_MASK_BAND_MIN => x.mask_band_hz[0] = v,
                d::CH_MASK_BAND_MAX => x.mask_band_hz[1] = v,
                d::CH_MASK_ATTACK => x.mask_attack_s = v,
                d::CH_MASK_RELEASE => x.mask_release_s = v,
                k if (d::CH_VELOCITY_LIMIT0..d::CH_VELOCITY_LIMIT0 + 3).contains(&k) => {
                    x.velocity_limit[(k - d::CH_VELOCITY_LIMIT0) as usize] = v
                }
                k if (d::CH_MASK_ENERGY0..d::CH_MASK_ENERGY0 + 4).contains(&k) => {
                    x.mask_energy_db[(k - d::CH_MASK_ENERGY0) as usize] = v
                }
                d::CH_AMPLITUDE_LIMIT => x.amplitude_limit = v,
                k if (d::CH_BAND_CENTER0..d::CH_BAND_CENTER0 + 5).contains(&k) => {
                    x.band_center_hz[(k - d::CH_BAND_CENTER0) as usize] = v
                }
                d::CH_MAX_VELOCITY_ATTEN => x.max_velocity_attenuation_db = v,
                d::CH_VELOCITY_IGNORE_LOW => x.velocity_ignore_low_band = flag(v),
                d::CH_VELOCITY_IGNORE_HIGH => x.velocity_ignore_high_band = flag(v),
                d::CH_MAX_TEMP_ATTEN => x.max_temperature_attenuation_db = v,
                d::CH_TEMP_HEADROOM => x.temperature_headroom = v,
                d::CH_MASK_ATTACK_FAST_MS => x.mask_attack_fast_s = v * 1e-3,
                d::CH_MASK_ATTACK_RANGE => x.mask_attack_range_db = v,
                d::CH_BANDWIDTH if v >= 0.0 && libm::floorf(v) == v && v <= 2.0 => x.bandwidth = v as u32,
                _ => return false,
            }
            return true;
        }
        false
    }
}

/// The exponential one-pole coefficient of spec 6.1 for an update every
/// `delta_s` seconds: `exp(-delta/tau)`.
pub fn pole(delta_s: f64, tau_s: f64) -> f64 {
    libm::exp(-delta_s / tau_s)
}

/// The 99 %-settling step of a follower updated every `delta_s` seconds
/// toward its target over `time_s` (rig law 8): `1 - exp(ln(0.01) delta /
/// time)`.
pub fn settle_step(delta_s: f64, time_s: f64) -> f64 {
    1.0 - libm::exp(libm::log(0.01) * delta_s / time_s)
}

/// Accelerate's Float32 `vDSP_sve` reduction tree. The native controller
/// forms every thermal substep mean with this reduction, rather than a
/// left-to-right scalar sum. `next` supplies one or more parallel vectors so
/// the ceiling's linear and quadratic products keep the same sample order.
fn vdsp_sve<const K: usize>(n: usize, mut next: impl FnMut() -> [f32; K]) -> [f32; K] {
    let chunks = n / 4;
    // These are exactly the contiguous-input paths used by the supported
    // 44.1--96 kHz substeps (at most 64 frames). Larger unusual rates keep
    // the same first sixteen vector accumulators, then consume more vectors
    // into the folded result.
    let grouped = if chunks >= 16 {
        16
    } else if chunks >= 8 {
        8
    } else if chunks >= 4 {
        4
    } else if chunks >= 2 {
        2
    } else {
        chunks
    };
    let mut a = [[[0.0f32; 4]; 4]; K];
    for v in 0..grouped {
        for l in 0..4 {
            let x = next();
            for k in 0..K {
                a[k][v & 3][l] += x[k];
            }
        }
    }
    let mut sum = [0.0f32; K];
    let mut lanes = [[0.0f32; 4]; K];
    for k in 0..K {
        lanes[k] = match grouped {
            0 => [0.0; 4],
            1 => a[k][0],
            2 | 3 => core::array::from_fn(|l| a[k][0][l] + a[k][1][l]),
            _ => core::array::from_fn(|l| (a[k][0][l] + a[k][2][l]) + (a[k][1][l] + a[k][3][l])),
        };
    }
    for _ in grouped..chunks {
        for l in 0..4 {
            let x = next();
            for k in 0..K {
                lanes[k][l] += x[k];
            }
        }
    }
    let tail = n & 3;
    if tail >= 2 {
        let x0 = next();
        let x1 = next();
        for k in 0..K {
            lanes[k][0] += x0[k];
            lanes[k][1] += x1[k];
        }
    }
    if tail & 1 != 0 {
        let x = next();
        for k in 0..K {
            lanes[k][0] += x[k];
        }
    }
    for k in 0..K {
        sum[k] = (lanes[k][0] + lanes[k][1]) + (lanes[k][2] + lanes[k][3]);
    }
    sum
}

/// The thermal substep power total of a contiguous block (the monitor and
/// input temperature models): the same `vDSP_sve` tree as the ceiling.
fn vdsp_sve_slice(x: &[f32]) -> f32 {
    let mut i = 0;
    vdsp_sve(x.len(), || {
        let v = x[i];
        i += 1;
        [v]
    })[0]
}

fn db_to_lin(db: f64) -> f64 {
    libm::pow(10.0, -db / 20.0)
}

/// The five centred FIR bands of the complementary filterbank (rig law 10)
/// for a filterbank stage of `stage` frames: `2*stage - 1` taps, the centre
/// at `stage - 1`, designed on a grid of `2*stage` points; generated in f64
/// and rounded once to f32. `h[k][j]` multiplies `x[n - j]`; the bands sum
/// to a delay of `stage - 1` in f64.
pub fn filterbank(rate: f64, centers: &[f32; BANDS], bandwidth: u32, stage: usize) -> [Vec<f32>; BANDS] {
    // Bandwidth 1 is bit-identical to 0 on 25G83 (rig law 10). Bandwidth 2
    // only switches the velocity attenuation off (handled by the unit).
    let _ = bandwidth;
    let half = stage - 1;
    let grid = 2 * stage;
    // rig law 10: each centre snapped to a bin of the design grid
    let df = rate / grid as f64;
    let bin: [f64; BANDS] = core::array::from_fn(|k| libm::round(centers[k] as f64 / df));
    // zero-phase magnitudes on the design grid, bins 0..=grid/2: the
    // cumulative low pass k is 1 up to centre bin k, 0 from centre bin k+1,
    // a cos^2 crossfade between
    let bins = grid / 2 + 1;
    let mut mag: [Vec<f64>; BANDS] = core::array::from_fn(|_| vec![0.0; bins]);
    for b in 0..bins {
        let bf = b as f64;
        let mut prev = 0.0;
        for (k, m) in mag.iter_mut().enumerate() {
            let cum = if k == BANDS - 1 || bf <= bin[k] {
                1.0
            } else if bf >= bin[k + 1] {
                0.0
            } else {
                let c = libm::cos(core::f64::consts::FRAC_PI_2 * (bf - bin[k]) / (bin[k + 1] - bin[k]));
                c * c
            };
            m[b] = cum - prev;
            prev = cum;
        }
    }
    let n = grid as f64;
    core::array::from_fn(|k| {
        (0..2 * half + 1)
            .map(|j| {
                // tap j is time t = j - half of the zero-phase response
                let t = j as f64 - half as f64;
                let mut acc = mag[k][0] + mag[k][bins - 1] * libm::cos(core::f64::consts::PI * t);
                for (b, &m) in mag[k].iter().enumerate().take(bins - 1).skip(1) {
                    acc += 2.0 * m * libm::cos(2.0 * core::f64::consts::PI * b as f64 * t / n);
                }
                (acc / n) as f32
            })
            .collect()
    })
}

/// Direct-form-I biquad in f64 (the motion states are small and stiff).
#[derive(Clone, Copy, Default)]
struct Biquad {
    b: [f64; 3],
    a: [f64; 2],
    x: [f64; 2],
    y: [f64; 2],
}

impl Biquad {
    /// Bilinear transform of `(n[2] s^2 + n[1] s + n[0]) / (d[2] s^2 + d[1] s + d[0])`.
    fn bilinear(n: [f64; 3], d: [f64; 3], rate: f64) -> Self {
        let k = 2.0 * rate;
        let k2 = k * k;
        let b0 = n[2] * k2 + n[1] * k + n[0];
        let b1 = 2.0 * (n[0] - n[2] * k2);
        let b2 = n[2] * k2 - n[1] * k + n[0];
        let a0 = d[2] * k2 + d[1] * k + d[0];
        let a1 = 2.0 * (d[0] - d[2] * k2);
        let a2 = d[2] * k2 - d[1] * k + d[0];
        Biquad { b: [b0 / a0, b1 / a0, b2 / a0], a: [a1 / a0, a2 / a0], x: [0.0; 2], y: [0.0; 2] }
    }
    #[inline]
    fn step(&mut self, x: f64) -> f64 {
        let y = self.b[0] * x + self.b[1] * self.x[0] + self.b[2] * self.x[1]
            - self.a[0] * self.y[0]
            - self.a[1] * self.y[1];
        self.x = [x, self.x[0]];
        self.y = [y, self.y[0]];
        y
    }
    fn clear(&mut self) {
        self.x = [0.0; 2];
        self.y = [0.0; 2];
    }

    /// Runs this zero-state prototype across 4 independent bands simultaneously
    /// in two `float64x2_t` registers on aarch64 (0 ULP exact vs `step`).
    #[cfg(target_arch = "aarch64")]
    #[inline]
    fn run_zero_state_4bands(proto: &Biquad, vfs: f64, ab: &[Vec<f32>; BANDS], out: &mut [Vec<f32>; BANDS]) {
        use core::arch::aarch64::*;
        let len = out[0].len();
        // SAFETY: NEON is mandatory on aarch64; all 4 band buffers have length `len`.
        unsafe {
            let b0 = vdupq_n_f64(proto.b[0]);
            let b1 = vdupq_n_f64(proto.b[1]);
            let b2 = vdupq_n_f64(proto.b[2]);
            let a0 = vdupq_n_f64(proto.a[0]);
            let a1 = vdupq_n_f64(proto.a[1]);
            let vvfs = vdupq_n_f64(vfs);
            let mut x0_a = vdupq_n_f64(0.0);
            let mut x1_a = vdupq_n_f64(0.0);
            let mut y0_a = vdupq_n_f64(0.0);
            let mut y1_a = vdupq_n_f64(0.0);
            let mut x0_b = vdupq_n_f64(0.0);
            let mut x1_b = vdupq_n_f64(0.0);
            let mut y0_b = vdupq_n_f64(0.0);
            let mut y1_b = vdupq_n_f64(0.0);
            let (p_ab0, p_ab1, p_ab2, p_ab3) = (ab[0].as_ptr(), ab[1].as_ptr(), ab[2].as_ptr(), ab[3].as_ptr());
            let (p_o0, p_o1, p_o2, p_o3) =
                (out[0].as_mut_ptr(), out[1].as_mut_ptr(), out[2].as_mut_ptr(), out[3].as_mut_ptr());
            let mut tmp_a = [0.0f32; 2];
            let mut tmp_b = [0.0f32; 2];
            for i in 0..len {
                let xa = vmulq_f64(vvfs, vld1q_f64([*p_ab0.add(i) as f64, *p_ab1.add(i) as f64].as_ptr()));
                let xb = vmulq_f64(vvfs, vld1q_f64([*p_ab2.add(i) as f64, *p_ab3.add(i) as f64].as_ptr()));
                let ya = vsubq_f64(
                    vsubq_f64(
                        vaddq_f64(vaddq_f64(vmulq_f64(b0, xa), vmulq_f64(b1, x0_a)), vmulq_f64(b2, x1_a)),
                        vmulq_f64(a0, y0_a),
                    ),
                    vmulq_f64(a1, y1_a),
                );
                let yb = vsubq_f64(
                    vsubq_f64(
                        vaddq_f64(vaddq_f64(vmulq_f64(b0, xb), vmulq_f64(b1, x0_b)), vmulq_f64(b2, x1_b)),
                        vmulq_f64(a0, y0_b),
                    ),
                    vmulq_f64(a1, y1_b),
                );
                x1_a = x0_a;
                x0_a = xa;
                y1_a = y0_a;
                y0_a = ya;
                x1_b = x0_b;
                x0_b = xb;
                y1_b = y0_b;
                y0_b = yb;
                vst1_f32(tmp_a.as_mut_ptr(), vcvt_f32_f64(ya));
                vst1_f32(tmp_b.as_mut_ptr(), vcvt_f32_f64(yb));
                *p_o0.add(i) = tmp_a[0];
                *p_o1.add(i) = tmp_a[1];
                *p_o2.add(i) = tmp_b[0];
                *p_o3.add(i) = tmp_b[1];
            }
        }
    }
}

/// A Float32 direct-form-I biquad: the persistent motion models whose
/// zero-input carry the fast allocations take (t-4751).
#[derive(Clone, Copy, Default)]
struct Biquad32 {
    b: [f32; 3],
    a: [f32; 2],
    x: [f32; 2],
    y: [f32; 2],
}

impl Biquad32 {
    fn from(q: &Biquad) -> Self {
        Biquad32 { b: q.b.map(|v| v as f32), a: q.a.map(|v| v as f32), x: [0.0; 2], y: [0.0; 2] }
    }
    #[inline]
    fn step(&mut self, x: f32) -> f32 {
        // the measured fused contraction order (t-4763)
        let mut acc = self.b[2] * self.x[1];
        acc = libm::fmaf(-self.a[1], self.y[1], acc);
        acc = libm::fmaf(self.b[1], self.x[0], acc);
        acc = libm::fmaf(-self.a[0], self.y[0], acc);
        let y = libm::fmaf(self.b[0], x, acc);
        self.x = [x, self.x[0]];
        self.y = [y, self.y[0]];
        y
    }
    /// The zero-input response from the current state into `out[..n]`,
    /// zeros after; the state is unchanged.
    fn carry(&self, out: &mut [f32], n: usize) {
        let mut m = *self;
        for (i, o) in out.iter_mut().enumerate() {
            *o = if i < n { m.step(0.0) } else { 0.0 };
        }
    }
    fn clear(&mut self) {
        self.x = [0.0; 2];
        self.y = [0.0; 2];
    }

    /// Runs this zero-state Float32 prototype across 4 independent bands in one
    /// `float32x4_t` NEON register (0 ULP exact vs `step`).
    #[cfg(target_arch = "aarch64")]
    #[inline]
    fn run_zero_state_4bands(proto: &Biquad32, vfs: f32, ab: &[Vec<f32>; BANDS], out: &mut [Vec<f32>; BANDS]) {
        use core::arch::aarch64::*;
        let len = out[0].len();
        // SAFETY: NEON is mandatory on aarch64; all 4 band buffers have length `len`.
        unsafe {
            let b0 = vdupq_n_f32(proto.b[0]);
            let b1 = vdupq_n_f32(proto.b[1]);
            let b2 = vdupq_n_f32(proto.b[2]);
            let na0 = vdupq_n_f32(-proto.a[0]);
            let na1 = vdupq_n_f32(-proto.a[1]);
            let vvfs = vdupq_n_f32(vfs);
            let mut x0 = vdupq_n_f32(0.0);
            let mut x1 = vdupq_n_f32(0.0);
            let mut y0 = vdupq_n_f32(0.0);
            let mut y1 = vdupq_n_f32(0.0);
            let (p_ab0, p_ab1, p_ab2, p_ab3) = (ab[0].as_ptr(), ab[1].as_ptr(), ab[2].as_ptr(), ab[3].as_ptr());
            let (p_o0, p_o1, p_o2, p_o3) =
                (out[0].as_mut_ptr(), out[1].as_mut_ptr(), out[2].as_mut_ptr(), out[3].as_mut_ptr());
            let mut tmp = [0.0f32; 4];
            for i in 0..len {
                let x =
                    vmulq_f32(vvfs, vld1q_f32([*p_ab0.add(i), *p_ab1.add(i), *p_ab2.add(i), *p_ab3.add(i)].as_ptr()));
                let mut acc = vmulq_f32(b2, x1);
                acc = vfmaq_f32(acc, na1, y1);
                acc = vfmaq_f32(acc, b1, x0);
                acc = vfmaq_f32(acc, na0, y0);
                let y = vfmaq_f32(acc, b0, x);
                x1 = x0;
                x0 = x;
                y1 = y0;
                y0 = y;
                vst1q_f32(tmp.as_mut_ptr(), y);
                *p_o0.add(i) = tmp[0];
                *p_o1.add(i) = tmp[1];
                *p_o2.add(i) = tmp[2];
                *p_o3.add(i) = tmp[3];
            }
        }
    }
}

/// The protected-model peak stream's one-second moving mean. The decoded
/// object is a sample-rate-sized Float32 ring with a rolling sum and a
/// separately retained partial-traversal sum/count. At the ring boundary
/// the rolling sum is rebuilt from that partial sum instead of accumulating
/// an indefinitely long add/sub chain.
struct ProtectedPeak {
    ring: Vec<f32>,
    pos: usize,
    sum: f32,
    partial_sum: f32,
    partial_len: usize,
    samples: usize,
    scale: f32,
}

impl ProtectedPeak {
    fn new(rate: usize) -> Self {
        Self {
            ring: vec![0.0; rate],
            pos: 0,
            sum: 0.0,
            partial_sum: 0.0,
            partial_len: 0,
            samples: 0,
            scale: 1.0 / rate as f32,
        }
    }

    fn clear(&mut self) {
        self.ring.iter_mut().for_each(|v| *v = 0.0);
        self.pos = 0;
        self.sum = 0.0;
        self.partial_sum = 0.0;
        self.partial_len = 0;
        self.samples = 0;
    }

    /// Advance one controller frame. This reconstruction holds the frame's
    /// protected-model peak, so the chunk sum is the Float32 product below.
    fn update(&mut self, peak: f32, mut count: usize) -> f32 {
        let window = self.ring.len();
        self.samples = self.samples.saturating_add(count);
        while count != 0 {
            let take = count.min(window - self.partial_len);
            let new_sum = peak * take as f32;
            if self.partial_len + take == window {
                self.sum = self.partial_sum + new_sum;
                self.partial_sum = 0.0;
                self.partial_len = 0;
            } else {
                let old_sum = self.ring[self.pos..self.pos + take].iter().copied().sum::<f32>();
                self.sum += new_sum - old_sum;
                self.partial_sum += new_sum;
                self.partial_len += take;
            }
            self.ring[self.pos..self.pos + take].fill(peak);
            self.pos += take;
            if self.pos == window {
                self.pos = 0;
            }
            count -= take;
        }
        self.sum * self.scale
    }

    fn ready(&self) -> bool {
        self.samples >= self.ring.len()
    }
}

/// The current models' biquad sections for a channel: the tuning's current
/// model (single biquad without LR2, or two-stage cascade with LR2), its
/// first-stage numerator scaled by the channel's admittance bound. A bound of
/// exactly 1 with LR2 off leaves every coefficient bit-identical.
fn bounded_current_coefficients(c: &ChannelParams, rate: f64) -> CurrentSections {
    let ((b, a), s2) = lr2_current_sections(
        c.rdc as f64,
        c.bl as f64,
        c.mms_kg as f64,
        c.rms as f64,
        c.kms as f64,
        [c.lr2[0] as f64, c.lr2[1] as f64, c.lr2[2] as f64],
        rate,
    )
    .unwrap_or_else(|| {
        (current_coefficients(c.rdc as f64, c.bl as f64, c.mms_kg as f64, c.rms as f64, c.kms as f64, rate), None)
    });
    if c.admittance_bound == 1.0 {
        return ((b, a), s2);
    }
    ((b.map(|v| v * c.admittance_bound), a), s2)
}

#[derive(Clone, Copy, Default)]
struct CurrentStage {
    b: [f32; 3],
    a: [f32; 2],
    u: [f32; 2],
    i: [f32; 2],
}

impl CurrentStage {
    fn new((b, a): ([f32; 3], [f32; 2])) -> Self {
        CurrentStage { b, a, u: [0.0; 2], i: [0.0; 2] }
    }
    #[allow(dead_code)]
    #[inline]
    fn step(&mut self, u: f32) -> f32 {
        let b = self.b.map(|v| v as f64);
        let a = self.a.map(|v| v as f64);
        let i = (b[0] * u as f64 + b[1] * self.u[0] as f64 + b[2] * self.u[1] as f64
            - a[0] * self.i[0] as f64
            - a[1] * self.i[1] as f64) as f32;
        self.u = [u, self.u[0]];
        self.i = [i, self.i[0]];
        i
    }
    fn clear(&mut self) {
        self.u = [0.0; 2];
        self.i = [0.0; 2];
    }
    fn is_finite(&self) -> bool {
        self.i[0].is_finite() && self.i[1].is_finite()
    }
}

/// The input power-path current model: binary32 state and output, with an
/// optional second biquad stage for the LR2 inductive branch.
#[derive(Clone, Copy, Default)]
struct Current {
    s1: CurrentStage,
    s2: Option<CurrentStage>,
}

impl Current {
    fn new((c1, c2): CurrentSections) -> Self {
        Current { s1: CurrentStage::new(c1), s2: c2.map(CurrentStage::new) }
    }
    #[inline]
    fn step(&mut self, u: f32) -> f32 {
        let y = self.s1.step(u);
        match &mut self.s2 {
            Some(s2) => s2.step(y),
            None => y,
        }
    }
    fn clear(&mut self) {
        self.s1.clear();
        if let Some(s2) = &mut self.s2 {
            s2.clear();
        }
    }
    fn is_finite(&self) -> bool {
        self.s1.is_finite() && self.s2.as_ref().is_none_or(CurrentStage::is_finite)
    }
}

/// Largest native power/thermal substep (64 frames at 88.2/96/176.4/192 kHz).
const MAX_SUBSTEP_FRAMES: usize = 2 * SUBSTEP_FRAMES;

/// One biquad stage of the output-monitor current model in the optimized vDSP
/// bulk form.
///
/// The multichannel API documents a direct-form-II filter but its optimized
/// single-channel path does not iterate that recurrence one sample at a time.
/// It precalculates the first eight input and state responses in binary64,
/// rounds the table to binary32, evaluates two groups of four outputs, and
/// updates the two transposed states once per eight samples.  This portable
/// expression preserves that arithmetic order without depending on
/// Accelerate or an architecture-specific vector ISA.
#[derive(Clone, Copy)]
struct MonitorCurrentStage {
    b: [f32; 3],
    a: [f32; 2],
    table: [f32; 56],
    z: [f32; 2],
}

impl Default for MonitorCurrentStage {
    fn default() -> Self {
        Self { b: [0.0; 3], a: [0.0; 2], table: [0.0; 56], z: [0.0; 2] }
    }
}

impl MonitorCurrentStage {
    fn new((b, a): ([f32; 3], [f32; 2])) -> Self {
        MonitorCurrentStage { b, a, table: Self::bulk_table(b, a), z: [0.0; 2] }
    }

    fn bulk_table(b: [f32; 3], a: [f32; 2]) -> [f32; 56] {
        let (b0, b1, b2) = (f64::from(b[0]), f64::from(b[1]), f64::from(b[2]));
        let (a1, a2) = (f64::from(a[0]), f64::from(a[1]));
        let mut h = [0.0f64; 8];
        let mut p = [0.0f64; 8];
        let mut q = [0.0f64; 8];
        h[0] = b0;
        h[1] = b1 - a1 * h[0];
        h[2] = (b2 - a1 * h[1]) - a2 * h[0];
        p[0] = 1.0;
        p[1] = -a1;
        q[1] = 1.0;
        for i in 2..8 {
            if i >= 3 {
                h[i] = -a1 * h[i - 1] - a2 * h[i - 2];
            }
            p[i] = -a1 * p[i - 1] - a2 * p[i - 2];
            q[i] = -a1 * q[i - 1] - a2 * q[i - 2];
        }

        let mut t = [0.0f32; 56];
        for row in 0..4 {
            for column in 0..4 {
                if row >= column {
                    t[4 * column + row] = h[row - column] as f32;
                }
            }
        }
        for i in 0..4 {
            t[16 + i] = p[i] as f32;
            t[20 + i] = q[i] as f32;
        }
        t[24..32].copy_from_slice(&[b[2], 0.0, b[1], b[2], a[1], 0.0, a[0], a[1]]);
        for i in 0..4 {
            t[32 + i] = h[4 + i] as f32;
            t[36 + i] = h[3 + i] as f32;
            t[40 + i] = h[2 + i] as f32;
            t[44 + i] = h[1 + i] as f32;
            t[48 + i] = p[4 + i] as f32;
            t[52 + i] = q[4 + i] as f32;
        }
        t
    }

    fn process(&mut self, input: &[f32], output: &mut [f32]) {
        debug_assert_eq!(input.len(), output.len());
        let bulk = input.len() / 8 * 8;
        #[cfg(target_arch = "aarch64")]
        // SAFETY: NEON is mandatory on aarch64; `base + 8 <= bulk <= input.len() == output.len()`
        // and `self.table.len() == 56`.
        unsafe {
            use core::arch::aarch64::*;
            let pt = self.table.as_ptr();
            let t0 = vld1q_f32(pt);
            let t4 = vld1q_f32(pt.add(4));
            let t8 = vld1q_f32(pt.add(8));
            let t12 = vld1q_f32(pt.add(12));
            let t16 = vld1q_f32(pt.add(16));
            let t20 = vld1q_f32(pt.add(20));
            let t32 = vld1q_f32(pt.add(32));
            let t36 = vld1q_f32(pt.add(36));
            let t40 = vld1q_f32(pt.add(40));
            let t44 = vld1q_f32(pt.add(44));
            let t48 = vld1q_f32(pt.add(48));
            let t52 = vld1q_f32(pt.add(52));
            let s24 = vld1_f32(pt.add(24));
            let s26 = vld1_f32(pt.add(26));
            let ns28 = vneg_f32(vld1_f32(pt.add(28)));
            let ns30 = vneg_f32(vld1_f32(pt.add(30)));
            let mut z0 = self.z[0];
            let mut z1 = self.z[1];
            for base in (0..bulk).step_by(8) {
                let x = &input[base..base + 8];
                let py = output.as_mut_ptr().add(base);
                let mut low = vmulq_n_f32(t0, x[0]);
                low = vfmaq_n_f32(low, t4, x[1]);
                low = vfmaq_n_f32(low, t8, x[2]);
                low = vfmaq_n_f32(low, t12, x[3]);
                low = vfmaq_n_f32(low, t16, z0);
                low = vfmaq_n_f32(low, t20, z1);
                vst1q_f32(py, low);

                let mut upper = vmulq_n_f32(t32, x[0]);
                upper = vfmaq_n_f32(upper, t36, x[1]);
                upper = vfmaq_n_f32(upper, t40, x[2]);
                upper = vfmaq_n_f32(upper, t44, x[3]);
                upper = vfmaq_n_f32(upper, t48, z0);
                let mut lower = vmulq_n_f32(t0, x[4]);
                lower = vfmaq_n_f32(lower, t52, z1);
                lower = vfmaq_n_f32(lower, t4, x[5]);
                lower = vfmaq_n_f32(lower, t8, x[6]);
                lower = vfmaq_n_f32(lower, t12, x[7]);
                let hi = vaddq_f32(upper, lower);
                vst1q_f32(py.add(4), hi);

                let y6 = vgetq_lane_f32::<2>(hi);
                let y7 = vgetq_lane_f32::<3>(hi);
                let mut st = vmul_n_f32(s24, x[6]);
                st = vfma_n_f32(st, s26, x[7]);
                st = vfma_n_f32(st, ns28, y6);
                st = vfma_n_f32(st, ns30, y7);
                z0 = vget_lane_f32::<0>(st);
                z1 = vget_lane_f32::<1>(st);
            }
            self.z = [z0, z1];
        }
        #[cfg(not(target_arch = "aarch64"))]
        for base in (0..bulk).step_by(8) {
            let x = &input[base..base + 8];
            let y = &mut output[base..base + 8];
            for lane in 0..4 {
                let mut low = self.table[lane] * x[0];
                low = libm::fmaf(self.table[4 + lane], x[1], low);
                low = libm::fmaf(self.table[8 + lane], x[2], low);
                low = libm::fmaf(self.table[12 + lane], x[3], low);
                low = libm::fmaf(self.table[16 + lane], self.z[0], low);
                y[lane] = libm::fmaf(self.table[20 + lane], self.z[1], low);

                let mut upper = self.table[32 + lane] * x[0];
                upper = libm::fmaf(self.table[36 + lane], x[1], upper);
                upper = libm::fmaf(self.table[40 + lane], x[2], upper);
                upper = libm::fmaf(self.table[44 + lane], x[3], upper);
                upper = libm::fmaf(self.table[48 + lane], self.z[0], upper);
                let mut lower = self.table[lane] * x[4];
                lower = libm::fmaf(self.table[52 + lane], self.z[1], lower);
                lower = libm::fmaf(self.table[4 + lane], x[5], lower);
                lower = libm::fmaf(self.table[8 + lane], x[6], lower);
                lower = libm::fmaf(self.table[12 + lane], x[7], lower);
                y[4 + lane] = upper + lower;
            }
            let mut next = [0.0f32; 2];
            for lane in 0..2 {
                let mut state = self.table[24 + lane] * x[6];
                state = libm::fmaf(self.table[26 + lane], x[7], state);
                state = libm::fmaf(-self.table[28 + lane], y[6], state);
                next[lane] = libm::fmaf(-self.table[30 + lane], y[7], state);
            }
            self.z = next;
        }
        for i in bulk..input.len() {
            let x = input[i];
            let y = libm::fmaf(self.b[0], x, self.z[0]);
            let z1 = libm::fmaf(-self.a[0], y, libm::fmaf(self.b[1], x, self.z[1]));
            let z2 = libm::fmaf(self.b[2], x, -self.a[1] * y);
            output[i] = y;
            self.z = [z1, z2];
        }
    }

    fn clear(&mut self) {
        self.z = [0.0; 2];
    }
    fn is_finite(&self) -> bool {
        self.z[0].is_finite() && self.z[1].is_finite()
    }
}

/// Output-monitor current model (one stage, or two stages when LR2 is active).
#[derive(Clone, Copy, Default)]
struct MonitorCurrent {
    s1: MonitorCurrentStage,
    s2: Option<MonitorCurrentStage>,
}

impl MonitorCurrent {
    fn new((c1, c2): CurrentSections) -> Self {
        MonitorCurrent { s1: MonitorCurrentStage::new(c1), s2: c2.map(MonitorCurrentStage::new) }
    }

    #[cfg(test)]
    fn bulk_table(b: [f32; 3], a: [f32; 2]) -> [f32; 56] {
        MonitorCurrentStage::bulk_table(b, a)
    }

    fn process(&mut self, input: &[f32], output: &mut [f32]) {
        debug_assert_eq!(input.len(), output.len());
        match &mut self.s2 {
            None => self.s1.process(input, output),
            Some(s2) => {
                let mut mid = [0.0f32; MAX_SUBSTEP_FRAMES];
                for (inp, out) in input.chunks(MAX_SUBSTEP_FRAMES).zip(output.chunks_mut(MAX_SUBSTEP_FRAMES)) {
                    let n = inp.len();
                    self.s1.process(inp, &mut mid[..n]);
                    s2.process(&mid[..n], out);
                }
            }
        }
    }

    /// Replace voltages with their binary32 `u*i` products and return the
    /// corresponding unrounded binary64 sum used by the amplifier monitor.
    fn power_products_in_place(&mut self, voltage: &mut [f32]) -> f64 {
        debug_assert!(voltage.len() <= MAX_SUBSTEP_FRAMES);
        let mut current = [0.0f32; MAX_SUBSTEP_FRAMES];
        self.process(voltage, &mut current[..voltage.len()]);
        let mut sum = 0.0;
        for i in 0..voltage.len() {
            let product = f64::from(voltage[i]) * f64::from(current[i]);
            sum += product;
            voltage[i] = product as f32;
        }
        sum
    }

    fn clear(&mut self) {
        self.s1.clear();
        if let Some(s2) = &mut self.s2 {
            s2.clear();
        }
    }
    fn is_finite(&self) -> bool {
        self.s1.is_finite() && self.s2.as_ref().is_none_or(MonitorCurrentStage::is_finite)
    }
}

/// FIR dot product `sum taps[j] * x[n - j]` over a window whose newest
/// sample is last. Sequential f32 accumulation: the scalar reference.
#[inline]
pub fn fir_scalar(taps: &[f32], window: &[f32]) -> f32 {
    let n = taps.len();
    let mut acc = 0.0f32;
    for j in 0..n {
        acc += taps[j] * window[n - 1 - j];
    }
    acc
}

/// The same dot product with the taps stored reversed, so both run
/// forward (vectorised on aarch64, see [`crate::dsp::dot_f32`]).
#[inline]
pub fn fir_reversed(rev_taps: &[f32], window: &[f32]) -> f32 {
    crate::dsp::dot_f32(rev_taps, window)
}

/// The applied slow gain (residuals 2.4): a downward decision targets 0.99
/// x the request along the first half of a periodic raised cosine of `len`
/// samples from the gain already reached, then holds; restartable. An idle
/// follower realigns its exponential recovery toward the solved request on
/// every decision.
#[derive(Clone, Copy)]
struct SlowGain {
    g: f32,
    start: f32,
    target: f32,
    release: f32,
    n: u32,
    len: u32,
    attack: bool,
}

impl SlowGain {
    fn unity(len: u32) -> Self {
        SlowGain { g: 1.0, start: 1.0, target: 1.0, release: 0.0, n: 0, len, attack: false }
    }
    /// A held gain, used at reset and hand-off.
    fn set(&mut self, g: f32) {
        self.g = g;
        self.start = g;
        self.target = g;
        self.release = 0.0;
        self.n = 0;
        self.attack = false;
    }
    fn released_toward(mut self, request: f32) -> Self {
        if !self.attack || self.n >= self.len {
            self.start = self.g;
            self.target = request.clamp(self.g, 1.0);
            self.release = 0.0;
            self.n = 0;
            self.attack = false;
        }
        self
    }
    #[inline]
    fn sample(&mut self, release_lambda: f64) -> f32 {
        if self.attack {
            if self.n < self.len {
                self.n += 1;
                // The arm64 implementation builds its raised-cosine table as
                // Float32 from a binary64 sincos: angle is (pi / len) * n and
                // the stored ordinate is Float32(1 + cos(angle)).  A fresh
                // segment normalizes the start ordinate by Float32(1 / 2),
                // then vDSP applies the segment with a fused multiply-add.
                let angle = (core::f64::consts::PI / self.len as f64) * self.n as f64;
                let ordinate = (1.0 + libm::cos(angle)) as f32;
                let scale = (self.start - self.target) * 0.5;
                self.g = libm::fmaf(scale, ordinate, self.target);
            } else {
                self.g = self.target;
            }
        } else if self.start != self.target {
            self.n += 1;
            // Native builds the release curve recursively in binary32, then
            // applies it with a second FMA.  Re-evaluating the closed-form
            // exponential at each sample is not bit-equivalent.
            let alpha = (release_lambda as f32).min(1.0);
            self.release = libm::fmaf(1.0 - alpha, self.release, alpha);
            self.g = libm::fmaf(self.target - self.start, self.release, self.start);
        }
        self.g
    }
    fn finite(&self) -> bool {
        self.g.is_finite() && self.start.is_finite() && self.target.is_finite() && self.release.is_finite()
    }
}

/// Substeps in the decision window: the frame's eight plus the look-ahead
/// region's (six at 48 kHz). Bounded by one controller frame of look-ahead.
const RING: usize = 2 * SUBSTEPS;
/// The input temperature model's point ring (at least the retained history
/// plus one frame's points).
const TRING: usize = 4 * SUBSTEPS;
/// The ceiling's longest horizon in controller frames (an attack of up to
/// about 80 ms at 48 kHz).
const CEIL_FRAMES: usize = 16;

struct Chan {
    src: usize,
    vfs: f32,
    /// Input history: the bank's 2 FB - 1 previous samples, then the frame.
    xb: Vec<f32>,
    /// Centred bank taps, bands 0..3 (symmetric, so in dot-product order).
    bank: [Vec<f32>; BANDS - 1],
    /// Overlap-save real FFT filterbank for bands 0..3 (used when `hist >= 32`).
    bank_fft: Option<RealFft>,
    bank_spec: [Vec<(f64, f64)>; BANDS - 1],
    fft_in: Vec<(f64, f64)>,
    fft_z: Vec<(f64, f64)>,
    fft_xspec: Vec<(f64, f64)>,
    #[cfg(target_arch = "aarch64")]
    fft2_in_re: Vec<[f64; 2]>,
    #[cfg(target_arch = "aarch64")]
    fft2_in_im: Vec<[f64; 2]>,
    #[cfg(target_arch = "aarch64")]
    fft2_out_re: Vec<[f64; 2]>,
    #[cfg(target_arch = "aarch64")]
    fft2_out_im: Vec<[f64; 2]>,
    /// Bank-stage bands: the OD frames before the frame, then the frame.
    ab: [Vec<f32>; BANDS],
    /// The ordinary sample-peak allocator's one-sample-earlier realization
    /// of `ab`, with the same W-sample span (Daybreak t-4876).
    peak_ab: [Vec<f32>; BANDS],
    peak_previous: [f32; BANDS],
    /// Bank-stage full band (the delayed input), same layout.
    xc: Vec<f32>,
    // Motion models on the bank stage.
    disp: Biquad,
    vel: Biquad,
    vel_band: [Biquad; BANDS - 1],
    /// The velocity model in its zero state (residuals 5: five fresh models
    /// per decision over the retained window).
    vel_proto: Biquad32,
    /// The displacement model in its zero state and five band displacement
    /// buffers. The fixed term comes from `dcar_m`.
    disp_proto: Biquad,
    /// Persistent full-band displacement state driven by protected output.
    dcar_m: Biquad32,
    rd: Vec<f32>,
    db: [Vec<f32>; BANDS],
    /// Retained full-band displacement peaks on the two sides of the
    /// bank/output handoff.
    disp_bound_old: f32,
    disp_bound_new: f32,
    disp_bound_ready: bool,
    /// The persistent full-band displacement and velocity models at the
    /// window start (Float32), and their zero-input carries over the first
    /// filterbank latency of the window (t-4751).
    vcar_m: Biquad32,
    vcar: Vec<f32>,
    /// Streaming one-second mean of the protected full-band model's
    /// controller-frame peak.
    protected_peak: ProtectedPeak,
    protected_peak_now: f32,
    protected_peak_advanced: bool,
    input_centroid_previous: f32,
    protected_trial_previous: f32,
    /// Per-substep peaks over the window (ring of RING slots).
    pk_x: [f32; RING],
    pk_d: [f32; RING],
    pk_v: [f32; RING],
    pk_vb: [[f32; RING]; BANDS],
    // Masking path (residuals 3): the velocity model on the input, its
    // retained window (oldest first) and the spectral detector.
    masker: Option<Masker>,
    mvel: Biquad,
    vwin: Vec<f32>,
    vel_lim: [f32; 3],
    mask_knots: [f32; 4],
    vel_limit_now: f64,
    vel_bound_ready: bool,
    vel_bound_release: bool,
    /// Native's one retained producer window. Each decision shifts it by one
    /// controller frame and admits that frame's protected peak as one
    /// segment: the unit decides on whole buffered frames, as the reference
    /// does at its production slicing, never on the host's call geometry.
    vel_bound_window: Vec<f32>,
    /// A velocity episode chooses its solve topology on its first ordinary
    /// cut. An onset before the streaming peak has a complete window stays
    /// ordinary; an onset with retained history adds the retained solve.
    vel_episode: bool,
    vel_episode_retained: bool,
    // Fast gains.
    band: [BandGain; BANDS],
    /// The modeled band velocities over the decision window: the output
    /// region's look-ahead behind it, then the frame (as `ab`).
    vb: [Vec<f32>; BANDS],
    /// Bands the velocity allocation may cut (the others are ignored).
    vel_active: (usize, usize),
    /// The fast gains over the frame's output region, per sample.
    eg: [Vec<f32>; BANDS],
    // Power path (fast-gained bank stage): the committed state at the
    // start of the frame's output region.
    cur_in: Current,
    pbar_in: [f64; 4],
    /// Per-substep `u i` of the fast-gained bank stage, output region.
    p_sub: [f64; SUBSTEPS],
    // Temperature axis (residuals 2): the input model, unattenuated, on
    // the input's own current model; its temperature points by global
    // substep (ring), the newest at `tn - 1`.
    tin_cur: MonitorCurrent,
    /// One thermal substep of `u*i` products (monitor sum).
    power_work: Vec<f32>,
    tp_vc: f32,
    tp_mg: f32,
    tring: [f32; TRING],
    tn: usize,
    gt: f64,
    // Slow gain.
    slow: SlowGain,
    // Monitor on the output.
    cur_out: MonitorCurrent,
    th_vc: f32,
    th_mg: f32,
    /// The preceding output frame before slow gain, and the output-model
    /// state at each of its substep starts. Runtime attack changes move the
    /// native ceiling window's start within this retained frame.
    ceil_fast_prev: Vec<f32>,
    ceil_cur_prev: [MonitorCurrent; SUBSTEPS],
    ceil_vc_prev: [f32; SUBSTEPS],
    ceil_mg_prev: [f32; SUBSTEPS],
    pbar: [f64; 4],
    pbar1_frame: f64,
    pbar1s_frame: f64,
    // Per-channel constants.
    load_scale: f64,
    br_vc: ThermalBranch,
    br_mg: ThermalBranch,
    tau_vc: f64,
    tau_mag: f64,
    ambient: f64,
    /// Ambient captured when the AU was initialised. Native coil telemetry
    /// keeps this reference across the post-initialisation ambient write.
    telemetry_ambient: f64,
    amp_limit: f64,
    disp_limit: f64,
    vel_floor: f64,
    vel_off: bool,
    t_soft: f64,
    t_hard: f64,
    t_headroom: f64,
    /// `10^(-MaxTemperatureAttenuation/20)`: the lowest gain the temperature
    /// axis applies, its candidate and the output ceiling together.
    temp_floor: f64,
    /// The logged candidates: peak, displacement, velocity, linked power,
    /// temperature.
    cand: [f64; 5],
    /// Number of controller frames where `enforce_fast_axes` entered its
    /// verified fallback after exhausting or stalling the 16-pass loop.
    fast_axis_fallback_count: u64,
}

impl Chan {
    /// Output sample `i` of the frame at slow gain `sg`: the fast-gained
    /// band sum followed by the scalar slow trajectory.
    #[inline]
    fn out_sample(&self, i: usize, sg: f32) -> f32 {
        // past the frame (the look-ahead) the fast gains hold their last value
        let e = i.min(self.eg[0].len() - 1);
        let g0 = self.eg[0][e] * sg;
        let mut same = true;
        let mut g = [0.0f32; BANDS];
        for k in 0..BANDS {
            g[k] = self.eg[k][e] * sg;
            same &= g[k] == g0;
        }
        if same {
            g0 * self.xc[i]
        } else {
            let mut v = 0.0f32;
            for k in 0..BANDS {
                v += g[k] * self.ab[k][i];
            }
            v
        }
    }

    /// The output-temperature ceiling (residuals 2.4): on the frame's
    /// fast-gained output at slow unity, the output model at substep `k` under
    /// the absolute slow gain `g` is `B_k + g L_k + g^2 Q_k` (the retained
    /// state, the current model's retained response crossed with the new
    /// signal, the new signal alone); multiplicative quadratic-root
    /// corrections start at the absolute ordinary request and continue at
    /// the hottest substep until every substep is within
    /// `TemperatureHardLimit + max(TemperatureHeadroom, 0)`.
    fn ceiling_scale(&self, g0: f32, ctl: usize, sub: usize, fb: usize, shift: isize) -> f32 {
        let extra = shift.max(0) as usize;
        let skip = (-shift).max(0) as usize;
        let full = extra + self.xc.len();
        let discard = skip / sub;
        let subs = (full - skip) / sub;
        let mut base = [0.0f32; CEIL_FRAMES * SUBSTEPS];
        let mut lin = [0.0f32; CEIL_FRAMES * SUBSTEPS];
        let mut quad = [0.0f32; CEIL_FRAMES * SUBSTEPS];
        let hist_sub = (ctl - extra) / sub;
        let mut zi = if extra == 0 { self.cur_out } else { self.ceil_cur_prev[hist_sub] };
        let mut zs = self.cur_out;
        zs.clear();
        let (mut bv, mut bm) = if extra == 0 {
            (self.th_vc, self.th_mg)
        } else {
            (self.ceil_vc_prev[hist_sub], self.ceil_mg_prev[hist_sub])
        };
        let (mut lv, mut lm, mut qv, mut qm) = (0.0f32, 0.0f32, 0.0f32, 0.0f32);
        let amb = self.ambient as f32;
        let mut i = 0;
        for raw_k in 0..full / sub {
            let mut voltage = [0.0f32; MAX_SUBSTEP_FRAMES];
            for j in 0..sub {
                let y = if i + j < extra {
                    self.ceil_fast_prev[ctl - extra + i + j]
                } else {
                    self.out_sample(i + j - extra, 1.0)
                };
                voltage[j] = self.vfs * y;
            }
            let mut retained = [0.0f32; MAX_SUBSTEP_FRAMES];
            let keep = fb.saturating_sub(i).min(sub);
            if keep != 0 {
                zi.process(&[0.0; MAX_SUBSTEP_FRAMES][..keep], &mut retained[..keep]);
            }
            let mut zero = [0.0f32; MAX_SUBSTEP_FRAMES];
            zs.process(&voltage[..sub], &mut zero[..sub]);
            let mut j = 0;
            let [sl, sq] = vdsp_sve(sub, || {
                let u = voltage[j];
                let products =
                    [(f64::from(u) * f64::from(retained[j])) as f32, (f64::from(u) * f64::from(zero[j])) as f32];
                j += 1;
                products
            });
            i += sub;
            let (pl, pq) = (sl / sub as f32, sq / sub as f32);
            bv = self.br_vc.step(bv, 0.0);
            bm = self.br_mg.step(bm, 0.0);
            lv = self.br_vc.step(lv, pl);
            lm = self.br_mg.step(lm, pl);
            qv = self.br_vc.step(qv, pq);
            qm = self.br_mg.step(qm, pq);
            if raw_k >= discard {
                let k = raw_k - discard;
                base[k] = amb + (bv + bm);
                lin[k] = lv + lm;
                quad[k] = qv + qm;
            }
        }
        let limit = (self.t_hard + self.t_headroom.max(0.0)) as f32;
        Self::ceiling_solve(&base[..subs], &lin[..subs], &quad[..subs], limit, g0)
    }

    /// The multiplicative quadratic-root solve of residuals 2.4 on the
    /// substep decomposition `base + g lin + g^2 quad`.
    fn ceiling_solve(base: &[f32], lin: &[f32], quad: &[f32], limit: f32, g0: f32) -> f32 {
        let subs = base.len();
        let mut g = g0.min(1.0);
        loop {
            let (mut kmax, mut tmax) = (0usize, f32::NEG_INFINITY);
            for k in 0..subs {
                let t = (g * lin[k] + (g * g) * quad[k]) + base[k];
                if t > tmax {
                    tmax = t;
                    kmax = k;
                }
            }
            if tmax <= limit || tmax.is_nan() {
                return g;
            }
            let room = limit - base[kmax];
            if room <= 0.0 {
                return 0.0;
            }
            let (a, b) = (quad[kmax], lin[kmax]);
            let ratio = if a > 0.0 {
                let disc = b * b + (4.0 * a) * room;
                (libm::sqrtf(disc.max(0.0)) - b) / (a + a)
            } else if b > 0.0 {
                room / b
            } else {
                return 0.0;
            };
            let ratio = ratio.clamp(0.0, 1.0);
            if ratio == 1.0 {
                return g;
            }
            let next = g * ratio;
            if next == 0.0 || next == g {
                return next;
            }
            g = next;
        }
    }
}

pub struct Unit {
    params: Params,
    run: Option<Run>,
    companion: Option<companion::Companion>,
    estimator: Option<crate::lsid::Estimator>,
    handoff: Option<crate::lsid::Handoff>,
    /// Sense source the host has bound to this unit's LSID companion (see
    /// [`Unit::bind_sense_source`]); `None` means the host made no binding.
    sense_source: Option<crate::lsid::Topology>,
    model_frames: u64,
    /// Geometry is fixed by AU initialisation. Runtime parameter writes may
    /// move the ceiling window inside it, but do not rebuild the audio delay.
    geometry_lookahead_ms: f32,
    telemetry_ambient: [f32; MAX_CHANNELS],
}

struct Run {
    n: usize,
    /// Controller frame, substep, bank stage, output offset, frames.
    ctl: usize,
    sub: usize,
    fb: usize,
    od: usize,
    latency: usize,
    /// Runtime ceiling-window start relative to the initial output region.
    /// Positive values retain this many frames from the preceding region;
    /// negative values skip the corresponding leading frames.
    ceiling_shift: isize,
    /// A model state went non-finite: the fail-safe is latched until reset.
    fault: bool,
    /// Frames into the current controller frame (input FIFO fill).
    pos: usize,
    frame: u64,
    last_frame: u64,
    frames_done: u64,
    /// Ring slot of the next substep.
    ring: usize,
    ring_len: usize,
    /// The temperature buffer (residuals 2.3): `tb_hist` retained points,
    /// the peak over its oldest `tb_sel` points with the frame's.
    tb_hist: usize,
    tb_sel: usize,
    /// [`Params::temperature_rate_factor`].
    temp_rate_factor: f32,
    axis: [bool; 5],
    /// ControlVelocity alone: the published velocity candidate is computed
    /// whenever the axis is configured, also with EnableMitigation = 0
    /// (rig: the therm/meter law cases log it with unity audio).
    vel_logged: bool,
    /// The amplifier power model is complete: no mid/high rail or battery
    /// model is configured. Otherwise its power is not reported.
    amp_power_known: bool,
    link: bool,
    unlink_temp: bool,
    p_pole: [f64; 4],
    budget: [f64; 4],
    idle: f64,
    ratio: f64,
    a_fast: f64,
    a_low: f64,
    slow_lambda: f64,
    slow_step: f64,
    linked_power: f64,
    /// `10^(-MaxPowerAttenuation/20)`.
    power_floor: f64,
    /// Per channel: the frame's input and output (FIFO).
    xin: Vec<Vec<f32>>,
    /// Per channel: its resonator compensation, if it has one.
    compensation: Vec<Option<crate::resonator::Filter>>,
    yout: Vec<Vec<f32>>,
    ch: Vec<Chan>,
}

impl Unit {
    /// Allocation happens here, never in `process`. Unusable parameters
    /// give a unit that is the fail-safe; `init_error` says why.
    pub fn new(params: Params) -> Self {
        let geometry_lookahead_ms = params.speaker_response_lookahead_ms;
        let telemetry_ambient = core::array::from_fn(|i| params.ch[i].ambient);
        let run =
            params.check_protects().and_then(|()| Run::new(&params, geometry_lookahead_ms, &telemetry_ambient)).ok();
        Unit {
            params,
            run,
            geometry_lookahead_ms,
            telemetry_ambient,
            companion: None,
            estimator: None,
            handoff: None,
            sense_source: None,
            model_frames: 0,
        }
    }
    pub fn from_blob(bytes: &[u8]) -> Result<Self, InitError> {
        Self::from_blob_at_rate(bytes, 0)
    }
    /// Decode the companion and initialise at the stream rate, or the blob rate
    /// when `rate` is zero. Geometry and estimator share this initial rate.
    pub fn from_blob_at_rate(bytes: &[u8], rate: u32) -> Result<Self, InitError> {
        let (mut params, companion) = companion::decode_blob(bytes)?;
        if rate != 0 {
            params.sample_rate = rate;
        }
        if let Some(c) = &companion {
            // The run factor must be the companion's own saved record (0
            // where the schema has none), bit for bit.
            let id = ids::controller(companion::extension::CONTROLLER_TEMPERATURE_RATE_FACTOR);
            let saved = c.lsm2_records.iter().find(|r| r.0 == id).map_or(0.0, |r| r.1);
            if params.temperature_rate_factor.to_bits() != saved.to_bits() {
                return Err(InitError::Invalid("temperature rate factor"));
            }
        }
        let mut unit = Self::new(params);
        if let Some(c) = &companion {
            if let Some(topology) = c.topology {
                let preset =
                    crate::lsid::Preset::decode(&c.lsid_records).map_err(|_| InitError::Invalid("LSID preset"))?;
                let estimator = crate::lsid::Estimator::new(preset, topology, params.sample_rate)
                    .map_err(|_| InitError::Invalid("LSID seed"))?;
                unit.handoff = Some(crate::lsid::Handoff::new(estimator.model().clone()));
                unit.estimator = Some(estimator);
            }
        }
        unit.companion = companion;
        Ok(unit)
    }
    pub fn companion(&self) -> Option<&companion::Companion> {
        self.companion.as_ref()
    }
    pub fn estimator(&self) -> Option<&crate::lsid::Estimator> {
        self.estimator.as_ref()
    }
    pub fn model_generation(&self) -> Option<&crate::lsid::ModelGeneration> {
        self.handoff.as_ref().map(|h| h.current())
    }
    pub fn stage_model(&mut self, model: crate::lsid::ModelGeneration) -> Result<(), crate::lsid::Error> {
        self.handoff.as_mut().ok_or(crate::lsid::Error::Unsupported)?.stage(model)
    }
    /// Advance the companion with an authenticated graph-source identity and
    /// stage one complete property-6630 generation. This is exposed for the
    /// offline graph host; the ordinary [`ProtectionUnit::process`] interface
    /// has no source identity and therefore passes an empty identity.
    pub fn observe_estimator(&mut self, source: &str, sense: &[&[f32]], frames: usize) {
        let candidate = self.estimator.as_mut().and_then(|estimator| {
            let before = estimator.model().generation();
            estimator.observe(source, sense, frames);
            if estimator.model().generation() > before {
                Some(estimator.model().clone())
            } else {
                None
            }
        });
        if let (Some(candidate), Some(handoff)) = (candidate, &mut self.handoff) {
            // The estimator has already validated the complete candidate. A
            // rejected stage can only be stale; retain the current generation.
            let _ = handoff.stage(candidate);
        }
    }
    /// Bind the sense input that the host has proven to be the companion's
    /// graph source (the board's V/I lanes in the order the self-check
    /// verified). Only a unit with an LSID companion accepts a binding, and
    /// only for the source its topology names. The binding lets
    /// [`ProtectionUnit::process`] feed the estimator; it does not touch the
    /// companion's release gates, so a gated unit stays muted.
    pub fn bind_sense_source(&mut self, source: &str) -> Result<(), crate::lsid::Error> {
        let topology = self.companion.as_ref().and_then(|c| c.topology).ok_or(crate::lsid::Error::Unsupported)?;
        if self.estimator.is_none() || !topology.source_matches(source) {
            return Err(crate::lsid::Error::Geometry);
        }
        self.sense_source = Some(topology);
        Ok(())
    }
    /// Drop the host's binding: the estimator sees no source identity again.
    pub fn unbind_sense_source(&mut self) {
        self.sense_source = None;
    }
    pub fn sense_source_bound(&self) -> bool {
        self.sense_source.is_some()
    }
    pub fn set_runtime_budgets(&mut self, budgets: [f32; 4]) {
        self.params.runtime_budget_present = 1;
        self.params.runtime_budget_w = budgets;
        self.run = self
            .params
            .check_protects()
            .and_then(|()| Run::new(&self.params, self.geometry_lookahead_ms, &self.telemetry_ambient))
            .ok();
    }
    /// Why [`Unit::new`] gives the fail-safe for `params`: unprotected
    /// (mitigation off, or no thermal axis) or unusable.
    pub fn init_error(params: &Params) -> Option<InitError> {
        let ambient = core::array::from_fn(|i| params.ch[i].ambient);
        params.check_protects().and_then(|()| Run::new(params, params.speaker_response_lookahead_ms, &ambient)).err()
    }
    pub fn params(&self) -> &Params {
        &self.params
    }
    pub fn is_failsafe(&self) -> bool {
        self.run.is_none() || self.companion.as_ref().is_some_and(|c| c.gates != 0)
    }
    pub fn fast_axis_fallback_count(&self, ch: usize) -> u64 {
        self.run.as_ref().and_then(|r| r.ch.get(ch)).map_or(0, |c| c.fast_axis_fallback_count)
    }

    #[cfg(test)]
    #[allow(clippy::too_many_arguments)]
    fn fast_axis_probe(
        &mut self,
        ch: usize,
        db: [f32; BANDS],
        vb: [f32; BANDS],
        peak_ab: [f32; BANDS],
        disp_limit: f64,
        vlim: f32,
        amp_limit: f64,
        vel_floor: f64,
    ) -> ([f32; BANDS], bool) {
        let Some(r) = self.run.as_mut() else {
            return ([0.0; BANDS], false);
        };
        let disp_on = r.axis[1];
        let vel_on = r.axis[2] && r.ch.get(ch).is_some_and(|c| !c.vel_off);
        let peak_on = r.axis[0];
        let od = r.od;
        let Some(c) = r.ch.get_mut(ch) else {
            return ([0.0; BANDS], false);
        };
        c.disp_limit = disp_limit;
        c.disp_bound_old = disp_limit as f32;
        c.disp_bound_new = disp_limit as f32;
        c.amp_limit = amp_limit;
        c.vel_floor = vel_floor;
        c.rd.fill(0.0);
        c.vcar.fill(0.0);
        for k in 0..BANDS {
            c.db[k].fill(db[k]);
            c.vb[k].fill(vb[k]);
            c.peak_ab[k].fill(peak_ab[k]);
        }
        let vfloor = c.vel_floor as f32;
        let (got, used_fallback) = enforce_fast_axes(
            c,
            disp_on,
            vel_on,
            peak_on,
            od,
            0,
            1.0,
            vlim,
            &|req, _, apply_floor| {
                velocity_band_gains(
                    &c.vb,
                    &c.vcar,
                    0,
                    vlim,
                    1.0,
                    c.vel_active,
                    req,
                    if apply_floor { vfloor } else { 0.0 },
                )
            },
            [1.0; BANDS],
        );
        if used_fallback {
            c.fast_axis_fallback_count += 1;
        }
        (got, used_fallback)
    }
}

/// Bilinear models `X/U` and `V/U` of one block, `R = Rdc` (rig law 1).
fn motion(rdc: f32, bl: f32, mms: f32, rms: f32, kms: f32, rate: f64, vel: bool) -> Biquad {
    let (r, bl, m, rm, k) = (rdc as f64, bl as f64, mms as f64, rms as f64, kms as f64);
    let den = [r * k, r * rm + bl * bl, r * m];
    let num = if vel { [0.0, bl, 0.0] } else { [bl, 0.0, 0.0] };
    Biquad::bilinear(num, den, rate)
}

/// Exact `f64` Phase-I Simplex feasibility search helpers for `enforce_fast_axes`
/// (zero-allocation, `no_std`).
const LP_MAX_CUTS: usize = 96;
const LP_MAX_ROWS: usize = BANDS + 1 + LP_MAX_CUTS;
const LP_MAX_COLS: usize = BANDS + 1;

#[derive(Clone, Copy, PartialEq)]
enum BoxSearch {
    Feasible([f32; BANDS]),
    Infeasible,
    Undecided,
}

struct Phase1LpResult {
    u: [f64; BANDS],
    t_lp: f64,
    t_exact: f64,
    active_cuts: [bool; LP_MAX_CUTS],
}

/// Minimize `t` subject to `0 <= u[i] <= upper[i]` (`i < d`),
/// `sum_i cuts_a[m][i] * u[i] - t <= cuts_b[m]` (`m < num_cuts`), and `t >= -1.0`.
/// Returns `None` if Simplex fails to terminate within the pivot budget.
fn solve_phase1_simplex(
    d: usize,
    upper: &[f64; BANDS],
    cuts_a: &[[f64; BANDS]; LP_MAX_CUTS],
    cuts_b: &[f64; LP_MAX_CUTS],
    num_cuts: usize,
) -> Option<Phase1LpResult> {
    let k_cols = d + 1;
    let mut t0 = 0.0f64;
    for m in 0..num_cuts {
        t0 = t0.max(-cuts_b[m]);
    }
    t0 += 1.0;
    let r_rows = d + 1 + num_cuts;

    let mut tab = [[0.0f64; LP_MAX_COLS]; LP_MAX_ROWS];
    let mut rhs = [0.0f64; LP_MAX_ROWS];
    for i in 0..d {
        tab[i][i] = 1.0;
        rhs[i] = upper[i];
    }
    tab[d][d] = 1.0;
    rhs[d] = t0 + 1.0;
    for m in 0..num_cuts {
        let r = d + 1 + m;
        for i in 0..d {
            tab[r][i] = cuts_a[m][i];
        }
        tab[r][d] = 1.0;
        rhs[r] = cuts_b[m] + t0;
    }

    let mut obj = [0.0f64; LP_MAX_COLS];
    obj[d] = -1.0;
    let mut obj_val = t0;

    let mut nb = [0usize; LP_MAX_COLS];
    for c in 0..k_cols {
        nb[c] = c;
    }
    let mut bas = [0usize; LP_MAX_ROWS];
    for r in 0..r_rows {
        bas[r] = k_cols + r;
    }

    let mut optimal = false;
    for it in 0..4096 {
        let mut enter: Option<usize> = None;
        if it < 256 {
            let mut best_c = -1e-13;
            for c in 0..k_cols {
                if obj[c] < best_c {
                    best_c = obj[c];
                    enter = Some(c);
                }
            }
        } else {
            // Bland's anti-cycling rule
            for c in 0..k_cols {
                if obj[c] < -1e-13 && enter.is_none_or(|e| nb[c] < nb[e]) {
                    enter = Some(c);
                }
            }
        }
        let Some(e) = enter else {
            optimal = true;
            break;
        };

        let mut leave: Option<usize> = None;
        let mut best_ratio = f64::INFINITY;
        let mut best_piv = 0.0f64;
        for r in 0..r_rows {
            let col_val = tab[r][e];
            if col_val > 1e-12 {
                let ratio = rhs[r] / col_val;
                let better = if it < 256 {
                    ratio < best_ratio - 1e-13 || ((ratio - best_ratio).abs() <= 1e-13 && col_val > best_piv)
                } else {
                    ratio < best_ratio - 1e-13
                        || ((ratio - best_ratio).abs() <= 1e-13 && leave.is_none_or(|p| bas[r] < bas[p]))
                };
                if better {
                    best_ratio = ratio;
                    best_piv = col_val;
                    leave = Some(r);
                }
            }
        }
        let p = leave?;

        let inv = 1.0 / tab[p][e];
        if !inv.is_finite() {
            return None;
        }
        rhs[p] *= inv;
        tab[p][e] = inv;
        for c in 0..k_cols {
            if c != e {
                tab[p][c] *= inv;
            }
        }
        for r in 0..r_rows {
            if r == p {
                continue;
            }
            let f = tab[r][e];
            if f == 0.0 {
                continue;
            }
            rhs[r] -= f * rhs[p];
            if rhs[r] < 0.0 {
                rhs[r] = 0.0;
            }
            tab[r][e] = -f * inv;
            for c in 0..k_cols {
                if c != e {
                    tab[r][c] -= f * tab[p][c];
                }
            }
        }
        let f = obj[e];
        obj_val += f * rhs[p];
        obj[e] = -f * inv;
        for c in 0..k_cols {
            if c != e {
                obj[c] -= f * tab[p][c];
            }
        }
        core::mem::swap(&mut nb[e], &mut bas[p]);
    }
    if !optimal || !obj_val.is_finite() {
        return None;
    }

    let mut u = [0.0f64; BANDS];
    let mut active_cuts = [false; LP_MAX_CUTS];
    for r in 0..r_rows {
        let var = bas[r];
        if var < d {
            u[var] = rhs[r].clamp(0.0, upper[var]);
        }
    }
    for c in 0..k_cols {
        let var = nb[c];
        if var > k_cols + d {
            let m = var - (k_cols + d + 1);
            if m < num_cuts {
                active_cuts[m] = true;
            }
        }
    }

    let mut t_exact = -1.0f64;
    for m in 0..num_cuts {
        let mut val = -cuts_b[m];
        for i in 0..d {
            val += cuts_a[m][i] * u[i];
        }
        if val > t_exact {
            t_exact = val;
        }
    }

    Some(Phase1LpResult { u, t_lp: obj_val, t_exact, active_cuts })
}

fn step_f32_ulp(v: f32, delta: i32, lo: f32, hi: f32) -> f32 {
    if !v.is_finite() || v < 0.0 {
        return v.clamp(lo, hi);
    }
    let bits = if v == 0.0 { 0u32 } else { v.to_bits() };
    let shifted = if delta >= 0 { bits.saturating_add(delta as u32) } else { bits.saturating_sub((-delta) as u32) };
    f32::from_bits(shifted).clamp(lo, hi)
}

/// Verify and enforce all enabled fast-axis limits (`disp_on`, `vel_on`,
/// `peak_on`) on `req` over up to 16 alternating passes, falling back to a
/// verified conservative scale-down (respecting `vel_floor` whenever feasible)
/// if passes stall or exhaust the retry budget while a limit remains violated.
/// Returns `(verified_req, used_fallback)`.
#[allow(clippy::too_many_arguments)]
fn enforce_fast_axes(
    c: &Chan,
    disp_on: bool,
    vel_on: bool,
    peak_on: bool,
    od: usize,
    vfirst: usize,
    sg: f32,
    vlim_g: f32,
    solve_vel: &impl Fn([f32; BANDS], bool, bool) -> [f32; BANDS],
    req: [f32; BANDS],
) -> ([f32; BANDS], bool) {
    let req_in = req;
    let all = (0, BANDS);
    let disp_room = 0.25 * (c.disp_limit as f32 - c.disp_bound_new).max(0.0);
    let disp_pass = |r: [f32; BANDS]| {
        velocity_band_gains_window(&c.db, &c.rd, 0, c.disp_bound_old, c.disp_bound_new, od, disp_room, sg, all, r)
    };
    let disp_bad = |r: &[f32; BANDS]| {
        disp_on && (modeled_velocity_peak(&c.db, &c.rd, 0, sg, r) > c.disp_limit as f32 || disp_pass(*r) != *r)
    };
    let vel_reducible = |r: &[f32; BANDS]| {
        let n = c.vb[0].len();
        for i in vfirst..n {
            let mut y = if c.vcar.is_empty() { 0.0f32 } else { c.vcar[i] };
            for k in 0..BANDS {
                y += (r[k] * sg) * c.vb[k][i];
            }
            if y.abs() > vlim_g {
                let sign = if y >= 0.0 { 1.0f32 } else { -1.0 };
                if (c.vel_active.0..c.vel_active.1).any(|k| r[k] > 0.0 && (sign * sg) * c.vb[k][i] > 0.0) {
                    return true;
                }
            }
        }
        false
    };
    let is_vel_active = |k: usize| vel_on && k >= c.vel_active.0 && k < c.vel_active.1;
    let vel_active_lo_in: [f32; BANDS] = core::array::from_fn(|k| if is_vel_active(k) { 0.0 } else { req_in[k] });
    let vel_full_ok = |r: &[f32; BANDS]| !vel_on || modeled_velocity_peak(&c.vb, &c.vcar, vfirst, sg, r) <= vlim_g;
    // Classify velocity samples against the gains actually fixed at the point
    // or box being checked: active velocity bands span `[0, req_in[k]]` so
    // narrowed fallback boxes cannot mask controllable cancellation samples,
    // while velocity-ignored bands use `[lo[k], hi[k]]` (or `[r[k], r[k]]` for
    // point checks) so cuts on ignored bands do not hide avoidable overshoots.
    let vel_sample_avoidable = |i: usize, lo: &[f32; BANDS], hi: &[f32; BANDS]| -> bool {
        let base = if c.vcar.is_empty() { 0.0f32 } else { c.vcar[i] };
        let mut y_min = base;
        let mut y_max = base;
        for k in 0..BANDS {
            let (g_lo, g_hi) = if is_vel_active(k) { (0.0, req_in[k]) } else { (lo[k], hi[k]) };
            let a = (g_lo * sg) * c.vb[k][i];
            let b = (g_hi * sg) * c.vb[k][i];
            y_min += a.min(b);
            y_max += a.max(b);
        }
        y_min <= vlim_g && y_max >= -vlim_g
    };
    let vel_avoidable = |r: &[f32; BANDS]| -> bool {
        if !vel_on {
            return false;
        }
        if vel_reducible(r) {
            return true;
        }
        let n = c.vb[0].len();
        for i in vfirst..n {
            let base = if c.vcar.is_empty() { 0.0f32 } else { c.vcar[i] };
            let mut y = base;
            for k in 0..BANDS {
                y += (r[k] * sg) * c.vb[k][i];
            }
            if y.abs() > vlim_g && vel_sample_avoidable(i, r, r) {
                return true;
            }
        }
        false
    };
    let vel_bad = |r: &[f32; BANDS]| vel_on && vel_reducible(r);
    let peak_bad = |r: &[f32; BANDS]| peak_on && modeled_velocity_peak(&c.peak_ab, &[], 0, sg, r) > c.amp_limit as f32;
    let all_ok = |r: &[f32; BANDS]| !disp_bad(r) && !vel_bad(r) && !peak_bad(r);

    let run_passes = |mut r: [f32; BANDS], max_iters: usize, apply_floor: bool, record_cut: bool| -> [f32; BANDS] {
        for _ in 0..max_iters {
            let prev = r;
            if disp_on {
                r = disp_pass(r);
            }
            if vel_on && modeled_velocity_peak(&c.vb, &c.vcar, vfirst, sg, &r) > vlim_g {
                r = solve_vel(r, record_cut, apply_floor);
            }
            if peak_on && modeled_velocity_peak(&c.peak_ab, &[], 0, sg, &r) > c.amp_limit as f32 {
                r = velocity_band_gains(&c.peak_ab, &[], 0, c.amp_limit as f32, sg, all, r, 0.0);
            }
            if r == prev {
                break;
            }
        }
        r
    };

    let vel_point_ok = |r: &[f32; BANDS]| vel_full_ok(r) || !vel_avoidable(r);
    let axes_point_ok = |r: &[f32; BANDS]| !disp_bad(r) && !peak_bad(r) && vel_point_ok(r);
    let req = run_passes(req_in, 16, true, true);
    if axes_point_ok(&req) {
        return (req, false);
    }

    let vfloor = c.vel_floor as f32 / sg;
    let need_non_vel_cuts = disp_bad(&req) || peak_bad(&req);
    let floor_lo: [f32; BANDS] = core::array::from_fn(|k| {
        if is_vel_active(k) {
            req[k].min(vfloor)
        } else if need_non_vel_cuts {
            0.0
        } else {
            req[k]
        }
    });
    let floor_req: [f32; BANDS] = core::array::from_fn(|k| {
        if is_vel_active(k) {
            req[k].min(vfloor)
        } else if need_non_vel_cuts {
            0.0
        } else {
            req[k]
        }
    });
    let bisect = |lo_r: [f32; BANDS], hi_r: [f32; BANDS]| -> [f32; BANDS] {
        let keep_vel_full = vel_on && vel_full_ok(&lo_r);
        let keep_vel_unavoidable = vel_on && !vel_avoidable(&lo_r);
        let (mut lo, mut hi) = (0.0f32, 1.0f32);
        for _ in 0..24 {
            let mid = 0.5 * (lo + hi);
            let cand: [f32; BANDS] = core::array::from_fn(|k| lo_r[k] + mid * (hi_r[k] - lo_r[k]));
            if all_ok(&cand)
                && (!keep_vel_full || vel_full_ok(&cand))
                && (!keep_vel_unavoidable || !vel_avoidable(&cand))
            {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        core::array::from_fn(|k| lo_r[k] + lo * (hi_r[k] - lo_r[k]))
    };

    if axes_point_ok(&floor_req) {
        return (bisect(floor_req, req), true);
    }

    let disp_window_limit = |i: usize, n: usize| -> f32 {
        if i < od {
            c.disp_bound_old
        } else if c.disp_bound_new >= c.disp_bound_old {
            c.disp_bound_new
        } else {
            let count = n - od;
            let step = (c.disp_bound_new - c.disp_bound_old) / count as f32;
            c.disp_bound_old + step * (i - od + 1) as f32
        }
    };

    // Search a box `[lo, hi]` using an exact `f64` cutting-plane Phase-I
    // Simplex LP over active coordinates (at most `BANDS = 5`), distinguishing
    // established infeasibility from search failure.
    let find_feasible_linear_box = |lo: [f32; BANDS],
                                    hi: [f32; BANDS],
                                    check_disp: bool,
                                    check_vel: bool,
                                    check_peak: bool,
                                    skip_unavoidable_vel: bool|
     -> BoxSearch {
        let vel_box_ok = |r: &[f32; BANDS]| -> bool {
            if !check_vel {
                return true;
            }
            if !skip_unavoidable_vel {
                return modeled_velocity_peak(&c.vb, &c.vcar, vfirst, sg, r) <= vlim_g;
            }
            let n = c.vb[0].len();
            for i in vfirst..n {
                let base = if c.vcar.is_empty() { 0.0f32 } else { c.vcar[i] };
                let mut y = base;
                for k in 0..BANDS {
                    y += (r[k] * sg) * c.vb[k][i];
                }
                if y.abs() > vlim_g && vel_sample_avoidable(i, &lo, &hi) {
                    return false;
                }
            }
            true
        };
        let axes_ok =
            |r: &[f32; BANDS]| (!check_disp || !disp_bad(r)) && vel_box_ok(r) && (!check_peak || !peak_bad(r));
        let mut active = [0usize; BANDS];
        let mut d = 0usize;
        let mut upper = [0.0f64; BANDS];
        for k in 0..BANDS {
            if hi[k] > lo[k] {
                active[d] = k;
                upper[d] = hi[k] as f64 - lo[k] as f64;
                d += 1;
            }
        }
        if d == 0 || axes_ok(&lo) {
            return if axes_ok(&lo) { BoxSearch::Feasible(lo) } else { BoxSearch::Infeasible };
        }

        let round_to_box = |u: &[f64; BANDS]| -> [f32; BANDS] {
            let mut r = lo;
            for (i, &k) in active[..d].iter().enumerate() {
                r[k] = ((lo[k] as f64 + u[i]) as f32).clamp(lo[k], hi[k]);
            }
            r
        };

        let f32_max_viol = |r: &[f32; BANDS]| -> f32 {
            let mut v = 0.0f32;
            if check_disp {
                v = v.max(modeled_velocity_peak(&c.db, &c.rd, 0, sg, r) - c.disp_limit as f32);
                if v <= 0.0 && disp_bad(r) {
                    let n = c.db[0].len();
                    let (mut idx, mut worst) = (0usize, 0.0f32);
                    for i in 0..n {
                        let mut y = c.rd[i];
                        for k in 0..BANDS {
                            y += (r[k] * sg) * c.db[k][i];
                        }
                        if y.abs() > worst.abs() {
                            worst = y;
                            idx = i;
                        }
                    }
                    v = v.max(worst.abs() - (disp_window_limit(idx, n) + disp_room));
                }
            }
            if check_vel {
                if !skip_unavoidable_vel {
                    v = v.max(modeled_velocity_peak(&c.vb, &c.vcar, vfirst, sg, r) - vlim_g);
                } else {
                    let n = c.vb[0].len();
                    for i in vfirst..n {
                        if !vel_sample_avoidable(i, &lo, &hi) {
                            continue;
                        }
                        let mut y = if c.vcar.is_empty() { 0.0f32 } else { c.vcar[i] };
                        for k in 0..BANDS {
                            y += (r[k] * sg) * c.vb[k][i];
                        }
                        v = v.max(y.abs() - vlim_g);
                    }
                }
            }
            if check_peak {
                v = v.max(modeled_velocity_peak(&c.peak_ab, &[], 0, sg, r) - c.amp_limit as f32);
            }
            v
        };

        let nudge_f32_feasible = |start: [f32; BANDS]| -> Option<[f32; BANDS]> {
            let mut cur = start;
            let mut cur_v = f32_max_viol(&cur);
            for _ in 0..8 {
                let mut best = cur;
                let mut best_v = cur_v;
                for &k in &active[..d] {
                    for delta in [-1, 1] {
                        let mut cand = cur;
                        cand[k] = step_f32_ulp(cur[k], delta, lo[k], hi[k]);
                        if cand[k] == cur[k] {
                            continue;
                        }
                        if axes_ok(&cand) {
                            return Some(cand);
                        }
                        let v = f32_max_viol(&cand);
                        if v < best_v {
                            best = cand;
                            best_v = v;
                        }
                    }
                }
                if best_v < cur_v {
                    cur = best;
                    cur_v = best_v;
                } else {
                    break;
                }
            }
            for (ii, &ki) in active[..d].iter().enumerate() {
                for delta_i in [-2, -1, 1, 2] {
                    let mut cand = cur;
                    cand[ki] = step_f32_ulp(cur[ki], delta_i, lo[ki], hi[ki]);
                    if axes_ok(&cand) {
                        return Some(cand);
                    }
                }
                for &kj in &active[ii + 1..d] {
                    for di in [-1, 1] {
                        for dj in [-1, 1] {
                            let mut cand = cur;
                            cand[ki] = step_f32_ulp(cur[ki], di, lo[ki], hi[ki]);
                            cand[kj] = step_f32_ulp(cur[kj], dj, lo[kj], hi[kj]);
                            if axes_ok(&cand) {
                                return Some(cand);
                            }
                        }
                    }
                }
            }
            None
        };

        let f32_dot_round_bound = |vb: &[Vec<f32>; BANDS], resid: &[f32], i: usize| -> f64 {
            let u = f64::from(f32::EPSILON) * 0.5;
            let sub_eps = f64::from(f32::MIN_POSITIVE);
            let sg64 = sg as f64;
            let mut y_lo = if resid.is_empty() { 0.0f64 } else { resid[i] as f64 };
            let mut y_hi = y_lo;
            let mut err = 0.0f64;
            for k in 0..BANDS {
                let v = vb[k][i] as f64;
                if v == 0.0 || (lo[k] == 0.0 && hi[k] == 0.0) {
                    continue;
                }
                let lo_k = lo[k] as f64;
                let hi_k = hi[k] as f64;
                let max_k = lo_k.abs().max(hi_k.abs());
                let e_p = if sg == 1.0 { 0.0 } else { u * (max_k * sg64.abs()) + sub_eps };
                let w = sg64 * v;
                let prod_lo = (lo_k * w).min(hi_k * w);
                let prod_hi = (lo_k * w).max(hi_k * w);
                let t_max = (max_k * sg64.abs() + e_p) * v.abs();
                let e_t = e_p * v.abs() + (u * t_max + sub_eps);
                let t_lo = prod_lo - e_t;
                let t_hi = prod_hi + e_t;
                let e_add = if y_lo == 0.0 && y_hi == 0.0 {
                    0.0
                } else {
                    let sum_max = (y_lo + t_lo).abs().max((y_hi + t_hi).abs());
                    u * sum_max + sub_eps
                };
                err += e_t + e_add;
                y_lo = y_lo + t_lo - e_add;
                y_hi = y_hi + t_hi + e_add;
            }
            err
        };

        let scan_worst_f64 = |vb: &[Vec<f32>; BANDS],
                              resid: &[f32],
                              first: usize,
                              x_f64: &[f64; BANDS],
                              relax_f32: bool,
                              skip_unavoidable: bool,
                              lim_at: &dyn Fn(usize) -> f64|
         -> Option<([f64; BANDS], f64, f64)> {
            let n = vb[0].len();
            let mut best_viol = 1e-13;
            let mut best_idx = 0usize;
            let mut best_sign = 1.0f64;
            let mut best_lim = 0.0f64;
            let mut best_eps = 0.0f64;
            for i in first..n {
                if skip_unavoidable && !vel_sample_avoidable(i, &lo, &hi) {
                    continue;
                }
                let mut y = if resid.is_empty() { 0.0f64 } else { resid[i] as f64 };
                for k in 0..BANDS {
                    y += x_f64[k] * (sg as f64) * (vb[k][i] as f64);
                }
                let lim = lim_at(i);
                let eps = if relax_f32 { f32_dot_round_bound(vb, resid, i) } else { 0.0 };
                let exc = y.abs() - (lim + eps);
                if exc > best_viol {
                    best_viol = exc;
                    best_idx = i;
                    best_sign = if y >= 0.0 { 1.0 } else { -1.0 };
                    best_lim = lim;
                    best_eps = eps;
                }
            }
            if best_viol > 1e-13 {
                let mut a = [0.0f64; BANDS];
                for (j, &k) in active[..d].iter().enumerate() {
                    a[j] = best_sign * (sg as f64) * (vb[k][best_idx] as f64);
                }
                let mut fixed = if resid.is_empty() { 0.0f64 } else { best_sign * (resid[best_idx] as f64) };
                for k in 0..BANDS {
                    fixed += best_sign * (lo[k] as f64) * (sg as f64) * (vb[k][best_idx] as f64);
                }
                let b = best_lim - fixed;
                let eps = if relax_f32 { best_eps } else { f32_dot_round_bound(vb, resid, best_idx) };
                Some((a, b, eps))
            } else {
                None
            }
        };

        let mut cuts_a = [[0.0f64; BANDS]; LP_MAX_CUTS];
        let mut cuts_b = [0.0f64; LP_MAX_CUTS];
        let mut cuts_eps = [0.0f64; LP_MAX_CUTS];
        let mut cuts_b_rel = [0.0f64; LP_MAX_CUTS];
        let mut num_cuts = 0usize;

        let push_cut = |cuts_a: &mut [[f64; BANDS]; LP_MAX_CUTS],
                        cuts_b: &mut [f64; LP_MAX_CUTS],
                        cuts_eps: &mut [f64; LP_MAX_CUTS],
                        cuts_b_rel: &mut [f64; LP_MAX_CUTS],
                        num_cuts: &mut usize,
                        a: [f64; BANDS],
                        b: f64,
                        eps: f64| {
            let mut norm = b.abs();
            for j in 0..d {
                norm = norm.max(a[j].abs());
            }
            if norm <= 0.0 || !norm.is_finite() {
                return;
            }
            let inv = 1.0 / norm;
            let idx = *num_cuts;
            for j in 0..d {
                cuts_a[idx][j] = a[j] * inv;
            }
            cuts_b[idx] = b * inv;
            cuts_eps[idx] = eps * inv;
            cuts_b_rel[idx] = (b + eps) * inv;
            *num_cuts += 1;
        };

        // Solve the exact `f64` LP first; if it reports infeasibility (or
        // stalls without an `f32`-verified point), re-solve with each row
        // RHS relaxed by its worst-case `f32` dot-product rounding bound so
        // `BoxSearch::Infeasible` is only returned when proved beyond `f32`
        // rounding, and otherwise return `BoxSearch::Undecided`.
        for relaxed in [false, true] {
            let mut exhausted = true;
            for _ in 0..256 {
                let rhs_b = if relaxed { &cuts_b_rel } else { &cuts_b };
                let Some(res) = solve_phase1_simplex(d, &upper, &cuts_a, rhs_b, num_cuts) else {
                    return BoxSearch::Undecided;
                };
                let cand = round_to_box(&res.u);
                if axes_ok(&cand) {
                    return BoxSearch::Feasible(cand);
                }
                if res.t_lp > 1e-11 && res.t_exact > 1e-11 {
                    if let Some(nudged) = nudge_f32_feasible(cand) {
                        return BoxSearch::Feasible(nudged);
                    }
                    if relaxed {
                        return BoxSearch::Infeasible;
                    }
                    exhausted = false;
                    break;
                }

                let mut x_f64 = [0.0f64; BANDS];
                for k in 0..BANDS {
                    x_f64[k] = lo[k] as f64;
                }
                for (i, &k) in active[..d].iter().enumerate() {
                    x_f64[k] += res.u[i];
                }

                let mut pending_a = [[0.0f64; BANDS]; 3];
                let mut pending_b = [0.0f64; 3];
                let mut pending_eps = [0.0f64; 3];
                let mut pending_n = 0usize;

                if check_disp {
                    if let Some((a, b, eps)) =
                        scan_worst_f64(&c.db, &c.rd, 0, &x_f64, relaxed, false, &|_| (c.disp_limit as f32) as f64)
                    {
                        pending_a[pending_n] = a;
                        pending_b[pending_n] = b;
                        pending_eps[pending_n] = eps;
                        pending_n += 1;
                    } else if disp_bad(&cand) {
                        let n = c.db[0].len();
                        if let Some((a, b, eps)) = scan_worst_f64(&c.db, &c.rd, 0, &x_f64, relaxed, false, &|i| {
                            (disp_window_limit(i, n) + disp_room) as f64
                        }) {
                            pending_a[pending_n] = a;
                            pending_b[pending_n] = b;
                            pending_eps[pending_n] = eps;
                            pending_n += 1;
                        }
                    }
                }
                if check_vel {
                    if let Some((a, b, eps)) =
                        scan_worst_f64(&c.vb, &c.vcar, vfirst, &x_f64, relaxed, skip_unavoidable_vel, &|_| {
                            vlim_g as f64
                        })
                    {
                        pending_a[pending_n] = a;
                        pending_b[pending_n] = b;
                        pending_eps[pending_n] = eps;
                        pending_n += 1;
                    }
                }
                if check_peak {
                    if let Some((a, b, eps)) =
                        scan_worst_f64(&c.peak_ab, &[], 0, &x_f64, relaxed, false, &|_| (c.amp_limit as f32) as f64)
                    {
                        pending_a[pending_n] = a;
                        pending_b[pending_n] = b;
                        pending_eps[pending_n] = eps;
                        pending_n += 1;
                    }
                }

                if pending_n == 0 {
                    if let Some(nudged) = nudge_f32_feasible(cand) {
                        return BoxSearch::Feasible(nudged);
                    }
                    if relaxed {
                        return BoxSearch::Undecided;
                    }
                    exhausted = false;
                    break;
                }

                if num_cuts + pending_n > LP_MAX_CUTS {
                    // Preserve active basis cuts plus the most recent inactive cuts.
                    let recent_floor = num_cuts.saturating_sub(LP_MAX_CUTS / 2);
                    let mut keep = 0usize;
                    for m in 0..num_cuts {
                        if res.active_cuts[m] || m >= recent_floor {
                            cuts_a[keep] = cuts_a[m];
                            cuts_b[keep] = cuts_b[m];
                            cuts_eps[keep] = cuts_eps[m];
                            cuts_b_rel[keep] = cuts_b_rel[m];
                            keep += 1;
                        }
                    }
                    num_cuts = keep;
                }
                for p in 0..pending_n {
                    push_cut(
                        &mut cuts_a,
                        &mut cuts_b,
                        &mut cuts_eps,
                        &mut cuts_b_rel,
                        &mut num_cuts,
                        pending_a[p],
                        pending_b[p],
                        pending_eps[p],
                    );
                }
            }
            if exhausted {
                return BoxSearch::Undecided;
            }
        }

        BoxSearch::Undecided
    };

    // Floor-pinned velocity fallback: when `vb <= vlim_g` is infeasible inside
    // `[lo, req]`, check whether `disp_on`/`peak_on` can be satisfied while
    // `solve_vel` leaves the solution unchanged (e.g. pinning active velocity
    // bands at `lo`).
    let find_feasible_in_box_vel_pin =
        |lo: [f32; BANDS], hi: [f32; BANDS], apply_floor: bool, pin_ok: &dyn Fn(&[f32; BANDS]) -> bool| -> BoxSearch {
            let hi_all_pinned: [f32; BANDS] = core::array::from_fn(|k| if is_vel_active(k) { lo[k] } else { hi[k] });
            match find_feasible_linear_box(lo, hi_all_pinned, disp_on, false, peak_on, false) {
                BoxSearch::Feasible(f) if pin_ok(&f) => return BoxSearch::Feasible(f),
                BoxSearch::Undecided => return BoxSearch::Undecided,
                BoxSearch::Feasible(_) | BoxSearch::Infeasible => {}
            }

            fn dfs(
                mask: u8,
                visited: &mut u32,
                lo: [f32; BANDS],
                hi: [f32; BANDS],
                vel_active: (usize, usize),
                pin_ok: &dyn Fn(&[f32; BANDS]) -> bool,
                solve_vel: &dyn Fn([f32; BANDS], bool) -> [f32; BANDS],
                find_box: &dyn Fn([f32; BANDS], [f32; BANDS]) -> BoxSearch,
            ) -> BoxSearch {
                *visited |= 1u32 << mask;
                let pin_hi: [f32; BANDS] = core::array::from_fn(|k| if (mask & (1 << k)) != 0 { lo[k] } else { hi[k] });
                match find_box(lo, pin_hi) {
                    BoxSearch::Infeasible => BoxSearch::Infeasible,
                    BoxSearch::Undecided => BoxSearch::Undecided,
                    BoxSearch::Feasible(cand) => {
                        if pin_ok(&cand) {
                            return BoxSearch::Feasible(cand);
                        }
                        let r_v = solve_vel(cand, false);
                        if pin_ok(&r_v) {
                            return BoxSearch::Feasible(r_v);
                        }
                        let mut any_pinned = false;
                        let mut saw_undecided = false;
                        for k in vel_active.0..vel_active.1 {
                            if (mask & (1 << k)) == 0 && cand[k] > lo[k] && r_v[k] <= lo[k] + 1e-6 {
                                any_pinned = true;
                                let next = mask | (1 << k);
                                if (*visited & (1u32 << next)) == 0 {
                                    match dfs(next, visited, lo, hi, vel_active, pin_ok, solve_vel, find_box) {
                                        BoxSearch::Feasible(f) => return BoxSearch::Feasible(f),
                                        BoxSearch::Undecided => saw_undecided = true,
                                        BoxSearch::Infeasible => {}
                                    }
                                }
                            }
                        }
                        if any_pinned {
                            if saw_undecided {
                                BoxSearch::Undecided
                            } else {
                                BoxSearch::Infeasible
                            }
                        } else {
                            BoxSearch::Undecided
                        }
                    }
                }
            }

            let mut visited = 0u32;
            dfs(0, &mut visited, lo, hi, c.vel_active, pin_ok, &|r, rc| solve_vel(r, rc, apply_floor), &|b_lo, b_hi| {
                find_feasible_linear_box(b_lo, b_hi, disp_on, false, peak_on, false)
            })
        };

    if vel_on && vfloor > 0.0 {
        // Constrain active velocity gains to `[floor_lo, req]` first; only
        // permit below-floor cuts if `[floor_lo, req]` yields no verified
        // feasible point (infeasible or undecided), and never return an
        // unverified `floor_req` that violates `disp_on` or `peak_on`.
        match find_feasible_linear_box(floor_lo, req, disp_on, true, peak_on, false) {
            BoxSearch::Feasible(feasible) => return (bisect(feasible, req), true),
            BoxSearch::Infeasible | BoxSearch::Undecided => {}
        }
        match find_feasible_in_box_vel_pin(floor_lo, req, true, &axes_point_ok) {
            BoxSearch::Feasible(feasible) => return (bisect(feasible, req), true),
            BoxSearch::Infeasible | BoxSearch::Undecided => {}
        }
    }

    // No verified feasible point was found in `[floor_lo, req]` (or velocity
    // floor is inactive). First try the alternating water-fill passes without
    // `vel_floor` so floor-limited velocity violations cut only `c.vel_active`
    // without touching ignored bands, accepting the retry only when the full
    // modeled waveform is within `vlim_g` (plus `disp_on`/`peak_on`).
    let unfloored = if vel_on && vfloor > 0.0 {
        let u = run_passes(req, 64, false, true);
        if !disp_bad(&u) && !peak_bad(&u) && vel_full_ok(&u) {
            return (u, true);
        }
        Some(u)
    } else {
        None
    };
    let mut keep_floor = floor_req;
    for _ in 0..16 {
        let prev = keep_floor;
        if disp_on {
            keep_floor = disp_pass(keep_floor);
        }
        if peak_on && modeled_velocity_peak(&c.peak_ab, &[], 0, sg, &keep_floor) > c.amp_limit as f32 {
            keep_floor = velocity_band_gains(&c.peak_ab, &[], 0, c.amp_limit as f32, sg, all, keep_floor, 0.0);
        }
        if keep_floor == prev {
            break;
        }
    }
    if !disp_bad(&keep_floor) && !peak_bad(&keep_floor) && vel_full_ok(&keep_floor) {
        return (bisect(keep_floor, req), true);
    }
    let vel_active_lo: [f32; BANDS] = core::array::from_fn(|k| if is_vel_active(k) { 0.0 } else { req[k] });
    let vel_hi_in: [f32; BANDS] = core::array::from_fn(|k| if is_vel_active(k) { req_in[k] } else { req[k] });
    let below_lo: [f32; BANDS] =
        core::array::from_fn(|k| if is_vel_active(k) || need_non_vel_cuts { 0.0 } else { req[k] });
    let below_lo_in: [f32; BANDS] =
        core::array::from_fn(|k| if is_vel_active(k) || need_non_vel_cuts { 0.0 } else { req_in[k] });
    let try_linear_boxes = |skip_unavoidable: bool| -> Option<[f32; BANDS]> {
        let mut boxes = [([0.0; BANDS], [0.0; BANDS]); 6];
        let mut n_boxes = 0usize;
        if vel_on && vel_active_lo != below_lo {
            boxes[n_boxes] = (vel_active_lo, req);
            n_boxes += 1;
        }
        boxes[n_boxes] = (below_lo, req);
        n_boxes += 1;
        if vel_on && vel_hi_in != req && vel_hi_in != req_in {
            if vel_active_lo != below_lo {
                boxes[n_boxes] = (vel_active_lo, vel_hi_in);
                n_boxes += 1;
            }
            boxes[n_boxes] = (below_lo, vel_hi_in);
            n_boxes += 1;
        }
        if req != req_in {
            if vel_on && vel_active_lo_in != below_lo_in {
                boxes[n_boxes] = (vel_active_lo_in, req_in);
                n_boxes += 1;
            }
            boxes[n_boxes] = (below_lo_in, req_in);
            n_boxes += 1;
        }
        for &(lo_box, hi_box) in &boxes[..n_boxes] {
            if let BoxSearch::Feasible(feasible) =
                find_feasible_linear_box(lo_box, hi_box, disp_on, vel_on, peak_on, skip_unavoidable)
            {
                return Some(bisect(feasible, hi_box));
            }
        }
        None
    };
    let try_vel_pin = |lo_box: [f32; BANDS]| -> Option<[f32; BANDS]> {
        if vel_on {
            if let BoxSearch::Feasible(feasible) = find_feasible_in_box_vel_pin(lo_box, req, false, &all_ok) {
                return Some(bisect(feasible, req));
            }
        }
        None
    };
    let out = if let Some(found) = try_linear_boxes(false) {
        found
    } else if let Some(u) = unfloored.filter(|u| axes_point_ok(u)) {
        u
    } else if let Some(found) = try_linear_boxes(true) {
        found
    } else if let Some(u) = unfloored.filter(|u| all_ok(u)) {
        u
    } else if vel_on && vel_active_lo != below_lo {
        if let Some(found) = try_vel_pin(vel_active_lo) {
            found
        } else if let Some(found) = try_vel_pin(below_lo) {
            found
        } else if all_ok(&[0.0; BANDS]) {
            bisect([0.0; BANDS], req)
        } else {
            [0.0; BANDS]
        }
    } else if let Some(found) = try_vel_pin(below_lo) {
        found
    } else if all_ok(&[0.0; BANDS]) {
        bisect([0.0; BANDS], req)
    } else {
        [0.0; BANDS]
    };
    (out, true)
}

impl Run {
    fn new(p: &Params, geometry_lookahead_ms: f32, telemetry_ambient: &[f32; MAX_CHANNELS]) -> Result<Run, InitError> {
        // The geometry (latency floor, look-ahead region) is the one built at
        // initialisation; a runtime look-ahead write only moves the ceiling
        // window inside it (checked below against the substep grid).
        let mut geometry = *p;
        geometry.speaker_response_lookahead_ms = geometry_lookahead_ms;
        geometry.validate()?;
        p.validate_runtime_lookahead()?;
        if p.model_only == 0 {
            return Err(InitError::Unsupported("system ID or closed-loop temperature"));
        }
        // The mid/high rail and battery amplifier models and the power soft
        // knee act only on the power axis: with ControlPower off they change
        // no gain, and the unit runs without them.
        // TODO(SPEC): the mid/high rail and battery amplifier power models.
        if p.control_power != 0 && p.other_power_features != 0 {
            return Err(InitError::Unsupported("mid/high rail or battery power model"));
        }
        if p.control_power != 0 && p.power_soft_limit_pct.iter().any(|&v| v != 100.0) {
            return Err(InitError::Unsupported("power soft knee below 100 %"));
        }
        let n = p.channels as usize;
        let rate = p.sample_rate as f64;
        let ctl = controller_frames(p.sample_rate);
        let sub = ctl / SUBSTEPS;
        let fb = p.filterbank_frames();
        let geometry_lookahead = vector_frames(geometry_lookahead_ms, p.sample_rate);
        let od = fb + geometry_lookahead;
        let ring_len = (ctl + od) / sub;
        let sub_dt = sub as f64 / rate;
        let ctl_dt = ctl as f64 / rate;
        // residuals 2.4: AttackTime clamped to 10 ms, the raised-cosine
        // window at most one controller frame
        let attack_len = (libm::round((p.attack_time_ms as f64 * 1e-3).min(0.010) * rate) as u32).clamp(1, ctl as u32);
        // Native keeps the AU's initial latency allocation fixed. A runtime
        // look-ahead write moves the retained ceiling window's start; the
        // window still ends at the newest retained sample. (t-4870 also moved
        // it on a runtime attack write; on the arm64 rig that took t3-att50's
        // displacement over macOS, so the attack write keeps the window.)
        let ceiling_shift = p.lookahead_frames() as isize - geometry_lookahead as isize;
        if ceiling_shift > (ctl - sub) as isize || ceiling_shift.unsigned_abs() % sub != 0 {
            return Err(InitError::Invalid("ceiling window against the controller cadence"));
        }
        let mut ch = Vec::with_capacity(n);
        for (ci, c) in p.ch[..n].iter().enumerate() {
            let h = filterbank(rate, &c.band_center_hz, c.bandwidth, fb);
            let bank: [Vec<f32>; BANDS - 1] = core::array::from_fn(|k| h[k].clone());
            let hist_len = 2 * fb - 1;
            let (bank_fft, bank_spec, fft_in, fft_z, fft_xspec) = if hist_len >= 32 {
                let fft_n = next_real_fft_len(hist_len + ctl - 1);
                let rfft = RealFft::new(fft_n);
                let specs: [Vec<(f64, f64)>; BANDS - 1] = core::array::from_fn(|k| {
                    let mut unrev = bank[k].clone();
                    unrev.reverse();
                    rfft.prepare_filter(&unrev)
                });
                let m = fft_n / 2;
                (Some(rfft), specs, vec![(0.0, 0.0); m], vec![(0.0, 0.0); m], vec![(0.0, 0.0); m + 1])
            } else {
                (None, core::array::from_fn(|_| Vec::new()), Vec::new(), Vec::new(), Vec::new())
            };
            let taps = c.pressure_taps as usize;
            let mwin = (ctl + p.latency_frames()).min(laws::MASK_MAX_POINTS);
            // no extracted lattice (or no pressure response): no masking
            // credit, the velocity limit stays at its lowest anchor
            let masker = if taps > 0 && p.mask_lattice_len as usize == laws::MASK_BUCKETS {
                Masker::new(
                    &p.mask_lattice,
                    mwin,
                    rate,
                    &c.pressure_fir[..taps],
                    c.mask_band_hz,
                    c.mask_attack_s,
                    c.mask_release_s,
                    c.mask_attack_fast_s,
                    c.mask_attack_range_db,
                    ctl,
                )
            } else {
                None
            };
            let vel = motion(c.vel_rdc, c.vel_bl, c.vel_mms_kg, c.vel_rms, c.vel_kms, rate, true);
            let disp = motion(c.disp_rdc, c.disp_bl, c.disp_mms_kg, c.disp_rms, c.disp_kms, rate, false);
            let coefficients = bounded_current_coefficients(c, rate);
            let cur = Current::new(coefficients);
            let monitor_cur = MonitorCurrent::new(coefficients);
            let br_vc = ThermalBranch::new(c.rth_vc as f64, c.tau_vc as f64, sub_dt);
            let br_mg = ThermalBranch::new(c.rth_mag as f64, c.tau_mag as f64, sub_dt);
            #[cfg(target_arch = "aarch64")]
            let fft2_half = bank_fft.as_ref().map_or(0, |f| f.len() / 2);
            ch.push(Chan {
                src: c.source as usize,
                vfs: c.volts_full_scale,
                xb: vec![0.0; 2 * fb - 1 + ctl],
                bank,
                bank_fft,
                bank_spec,
                fft_in,
                fft_z,
                fft_xspec,
                #[cfg(target_arch = "aarch64")]
                fft2_in_re: vec![[0.0; 2]; fft2_half],
                #[cfg(target_arch = "aarch64")]
                fft2_in_im: vec![[0.0; 2]; fft2_half],
                #[cfg(target_arch = "aarch64")]
                fft2_out_re: vec![[0.0; 2]; fft2_half],
                #[cfg(target_arch = "aarch64")]
                fft2_out_im: vec![[0.0; 2]; fft2_half],
                ab: core::array::from_fn(|_| vec![0.0; od + ctl]),
                peak_ab: core::array::from_fn(|_| vec![0.0; od + ctl]),
                peak_previous: [0.0; BANDS],
                xc: vec![0.0; od + ctl],
                disp,
                vel,
                vel_band: [vel; BANDS - 1],
                vel_proto: Biquad32::from(&vel),
                disp_proto: disp,
                dcar_m: Biquad32::from(&disp),
                db: core::array::from_fn(|_| vec![0.0; od + ctl]),
                disp_bound_old: 0.0,
                disp_bound_new: 0.0,
                disp_bound_ready: false,
                vcar_m: Biquad32::from(&vel),
                protected_peak: ProtectedPeak::new(rate as usize),
                protected_peak_now: 0.0,
                protected_peak_advanced: false,
                input_centroid_previous: 0.0,
                protected_trial_previous: 0.0,
                rd: vec![0.0; od + ctl],
                vcar: vec![0.0; od + ctl],
                pk_x: [0.0; RING],
                pk_d: [0.0; RING],
                pk_v: [0.0; RING],
                pk_vb: [[0.0; RING]; BANDS],
                masker,
                mvel: vel,
                vwin: vec![0.0; mwin],
                vel_lim: c.velocity_limit,
                mask_knots: c.mask_energy_db,
                vel_limit_now: c.velocity_limit[0] as f64,
                vel_bound_ready: false,
                vel_bound_release: false,
                vel_bound_window: vec![0.0; od + ctl],
                vel_episode: false,
                vel_episode_retained: false,
                band: [BandGain::unity(attack_len); BANDS],
                vb: core::array::from_fn(|_| vec![0.0; od + ctl]),
                vel_active: (
                    (c.velocity_ignore_low_band != 0) as usize,
                    if c.velocity_ignore_high_band != 0 { BANDS - 1 } else { BANDS },
                ),
                eg: core::array::from_fn(|_| vec![1.0; ctl]),
                cur_in: cur,
                pbar_in: [0.0; 4],
                p_sub: [0.0; SUBSTEPS],
                tin_cur: monitor_cur,
                power_work: vec![0.0; sub],
                tp_vc: 0.0,
                tp_mg: 0.0,
                tring: [c.ambient; TRING],
                tn: 0,
                gt: 1.0,
                slow: SlowGain::unity(attack_len),
                cur_out: monitor_cur,
                th_vc: 0.0,
                th_mg: 0.0,
                ceil_fast_prev: vec![0.0; ctl],
                ceil_cur_prev: [monitor_cur; SUBSTEPS],
                ceil_vc_prev: [0.0; SUBSTEPS],
                ceil_mg_prev: [0.0; SUBSTEPS],
                pbar: [0.0; 4],
                pbar1_frame: 0.0,
                pbar1s_frame: 0.0,
                load_scale: (c.rdc as f64 + c.parasitic_resistance as f64) / c.rdc as f64,
                br_vc,
                br_mg,
                tau_vc: c.tau_vc as f64,
                tau_mag: c.tau_mag as f64,
                ambient: c.ambient as f64,
                telemetry_ambient: telemetry_ambient[ci] as f64,
                amp_limit: c.amplitude_limit as f64 - c.pilot_reserve as f64,
                disp_limit: c.displacement_limit as f64,
                vel_floor: db_to_lin(c.max_velocity_attenuation_db as f64),
                // rig law 10: Bandwidth 2 gives no velocity attenuation
                vel_off: c.bandwidth == 2,
                t_soft: c.temperature_soft_limit as f64,
                t_hard: c.temperature_hard_limit as f64,
                t_headroom: c.temperature_headroom as f64,
                temp_floor: db_to_lin(c.max_temperature_attenuation_db as f64),
                cand: [1.0; 5],
                fast_axis_fallback_count: 0,
            });
        }
        // Derive the reported delay from the bank we actually constructed.
        // A centred 2*F-1-tap FIR occupies an F-frame allocated stage (one
        // frame beyond its centre); the reported saved Latency parameter is
        // advisory and never supplies this geometry.
        let filterbank_stage = ch[0].bank[0].len().div_ceil(2);
        debug_assert_eq!(filterbank_stage, fb);
        let mut p_pole = [0.0; 4];
        let mut budget = [0.0; 4];
        for j in 0..4 {
            p_pole[j] = pole(sub_dt, p.power_time_scale_s[j] as f64);
            let b = if p.runtime_budget_present != 0 { p.runtime_budget_w[j] } else { p.power_hard_limit_w[j] };
            budget[j] = b as f64 * p.power_budgets_scale as f64;
        }
        let mut compensation = Vec::with_capacity(n);
        for c in &p.ch[..n] {
            compensation.push(if c.compensation[0] != 0.0 {
                let [_, desired_hz, desired_q, max_boost_db, max_cut_db, rdc, bl, mass_kg, damping, stiffness] =
                    c.compensation.map(f64::from);
                let params = crate::resonator::Params {
                    rdc,
                    bl,
                    mass_kg,
                    damping,
                    stiffness,
                    desired_hz,
                    desired_q,
                    max_boost_db,
                    max_cut_db,
                    rate,
                };
                Some(crate::resonator::Filter::new(params).map_err(|_| InitError::Invalid("resonator compensation"))?)
            } else {
                None
            });
        }
        Ok(Run {
            n,
            ctl,
            sub,
            fb,
            od,
            latency: 2 * filterbank_stage + geometry_lookahead + ctl,
            ceiling_shift,
            fault: false,
            pos: 0,
            frame: 0,
            last_frame: 0,
            frames_done: 0,
            ring: 0,
            ring_len,
            tb_hist: p.latency_frames() / sub,
            tb_sel: p.latency_frames() / sub + SUBSTEPS - fb / sub,
            temp_rate_factor: p.temperature_rate_factor,
            // EnableMitigation = 0: every axis off, the models and meters run
            axis: [
                p.control_sample_peak,
                p.control_displacement,
                p.control_velocity,
                p.control_power,
                p.control_temperature,
            ]
            .map(|f| f != 0 && p.enable_mitigation != 0),
            vel_logged: p.control_velocity != 0,
            amp_power_known: p.other_power_features == 0,
            link: p.link_slow_gains != 0,
            unlink_temp: p.unlink_temperature_gains != 0,
            p_pole,
            budget,
            idle: p.low_rail_idle_power_w as f64,
            ratio: p.low_rail_power_ratio as f64,
            a_fast: release_lambda(rate, p.fast_release_time_ms as f64 * 1e-3),
            a_low: release_lambda(rate, p.low_band_release_ms() as f64 * 1e-3),
            slow_lambda: release_lambda(rate, p.slow_release_time_ms as f64 * 1e-3),
            slow_step: settle_step(ctl_dt, p.slow_release_time_ms as f64 * 1e-3),
            linked_power: 1.0,
            power_floor: db_to_lin(p.max_power_attenuation_db as f64),
            xin: vec![vec![0.0; ctl]; n],
            compensation,
            yout: vec![vec![0.0; ctl]; n],
            ch,
        })
    }

    fn reset(&mut self) {
        let ctl = self.ctl;
        for f in self.compensation.iter_mut().flatten() {
            f.reset();
        }
        for c in self.ch.iter_mut() {
            c.xb.iter_mut().for_each(|v| *v = 0.0);
            c.ab.iter_mut().for_each(|b| b.iter_mut().for_each(|v| *v = 0.0));
            c.peak_ab.iter_mut().for_each(|b| b.iter_mut().for_each(|v| *v = 0.0));
            c.peak_previous = [0.0; BANDS];
            c.xc.iter_mut().for_each(|v| *v = 0.0);
            c.disp.clear();
            c.dcar_m.clear();
            c.disp_bound_old = 0.0;
            c.disp_bound_new = 0.0;
            c.disp_bound_ready = false;
            c.vel.clear();
            c.vel_band.iter_mut().for_each(Biquad::clear);
            c.pk_x = [0.0; RING];
            c.pk_d = [0.0; RING];
            c.pk_v = [0.0; RING];
            c.pk_vb = [[0.0; RING]; BANDS];
            if let Some(m) = c.masker.as_mut() {
                m.clear();
            }
            c.mvel.clear();
            c.vwin.iter_mut().for_each(|v| *v = 0.0);
            c.vel_limit_now = c.vel_lim[0] as f64;
            c.vel_bound_ready = false;
            c.vel_bound_release = false;
            c.vel_bound_window.iter_mut().for_each(|v| *v = 0.0);
            c.vel_episode = false;
            c.vel_episode_retained = false;
            c.band = [BandGain::unity(c.slow.len); BANDS];
            for b in c.vb.iter_mut().chain(c.db.iter_mut()) {
                b.iter_mut().for_each(|v| *v = 0.0);
            }
            c.vcar_m.clear();
            c.protected_peak.clear();
            c.protected_peak_now = 0.0;
            c.protected_peak_advanced = false;
            c.input_centroid_previous = 0.0;
            c.protected_trial_previous = 0.0;
            c.vcar.iter_mut().chain(c.rd.iter_mut()).for_each(|v| *v = 0.0);
            c.eg.iter_mut().for_each(|e| e.iter_mut().for_each(|v| *v = 1.0));
            c.cur_in.clear();
            c.pbar_in = [0.0; 4];
            c.p_sub = [0.0; SUBSTEPS];
            c.tin_cur.clear();
            c.power_work.fill(0.0);
            c.tp_vc = 0.0;
            c.tp_mg = 0.0;
            c.tring = [c.ambient as f32; TRING];
            c.tn = 0;
            c.gt = 1.0;
            c.slow = SlowGain::unity(c.slow.len);
            c.cur_out.clear();
            c.th_vc = 0.0;
            c.th_mg = 0.0;
            c.ceil_fast_prev.fill(0.0);
            c.ceil_cur_prev = [c.cur_out; SUBSTEPS];
            c.ceil_vc_prev = [0.0; SUBSTEPS];
            c.ceil_mg_prev = [0.0; SUBSTEPS];
            c.pbar = [0.0; 4];
            c.pbar1_frame = 0.0;
            c.pbar1s_frame = 0.0;
            c.cand = [1.0; 5];
            c.fast_axis_fallback_count = 0;
        }
        for b in self.xin.iter_mut().chain(self.yout.iter_mut()) {
            b[..ctl].iter_mut().for_each(|v| *v = 0.0);
        }
        self.pos = 0;
        self.frame = 0;
        self.last_frame = 0;
        self.frames_done = 0;
        self.ring = 0;
        self.linked_power = 1.0;
        self.fault = false;
    }

    /// Analysis of one channel's frame: the bank stage, the motion models,
    /// the per-substep peaks and the mask energy. When `fft_done` is true,
    /// `c.xb[hist..hist + ctl]` and `c.fft_xspec` have already been filled by
    /// a paired 2-channel forward real FFT.
    fn analyse(&mut self, ci: usize, fft_done: bool) {
        let (ctl, sub, fb, od, ring_len) = (self.ctl, self.sub, self.fb, self.od, self.ring_len);
        debug_assert_eq!(ctl, SUBSTEPS * sub);
        let mut slot = self.ring;
        let c = &mut self.ch[ci];
        let xin = &self.xin[ci];
        let hist = 2 * fb - 1;
        if c.masker.is_some() {
            c.vwin.copy_within(ctl.., 0);
        }
        if !fft_done {
            c.xb[hist..hist + ctl].copy_from_slice(&xin[..ctl]);
        }
        // Filterbank: overlap-save f64 real FFT when `hist >= 32` (accurate to
        // < 1e-6 vs scalar f32 FIR, ~6x fewer ops), else NEON 2x2 FIR tile.
        if let Some(ref rfft) = c.bank_fft {
            if !fft_done {
                rfft.forward_real(&c.xb[..hist + ctl - 1], &mut c.fft_in, &mut c.fft_z, &mut c.fft_xspec);
            }
            #[cfg(target_arch = "aarch64")]
            {
                let (ab01, ab23) = c.ab.split_at_mut(2);
                let (ab0, ab1) = ab01.split_at_mut(1);
                let (ab2, ab3) = ab23.split_at_mut(1);
                rfft.convolve_2bands(
                    &c.fft_xspec,
                    &c.bank_spec[0],
                    &c.bank_spec[1],
                    &mut c.fft2_in_re,
                    &mut c.fft2_in_im,
                    &mut c.fft2_out_re,
                    &mut c.fft2_out_im,
                    hist - 1,
                    &mut ab0[0][od..od + ctl],
                    &mut ab1[0][od..od + ctl],
                );
                rfft.convolve_2bands(
                    &c.fft_xspec,
                    &c.bank_spec[2],
                    &c.bank_spec[3],
                    &mut c.fft2_in_re,
                    &mut c.fft2_in_im,
                    &mut c.fft2_out_re,
                    &mut c.fft2_out_im,
                    hist - 1,
                    &mut ab2[0][od..od + ctl],
                    &mut ab3[0][od..od + ctl],
                );
            }
            #[cfg(not(target_arch = "aarch64"))]
            for k in 0..BANDS - 1 {
                rfft.convolve_band(
                    &c.fft_xspec,
                    &c.bank_spec[k],
                    &mut c.fft_in,
                    &mut c.fft_z,
                    hist - 1,
                    &mut c.ab[k][od..od + ctl],
                );
            }
        } else {
            for pair in 0..2 {
                let k0 = 2 * pair;
                let k1 = k0 + 1;
                let taps0 = &c.bank[k0];
                let taps1 = &c.bank[k1];
                let (ab_lo, ab_hi) = c.ab.split_at_mut(k1);
                let ab0 = &mut ab_lo[k0][od..od + ctl];
                let ab1 = &mut ab_hi[0][od..od + ctl];
                let mut i = 0;
                while i + 2 <= ctl {
                    let ys = crate::dsp::dot_f32_2x2(taps0, taps1, &c.xb[i..i + hist + 1]);
                    ab0[i] = ys[0][0];
                    ab0[i + 1] = ys[0][1];
                    ab1[i] = ys[1][0];
                    ab1[i + 1] = ys[1][1];
                    i += 2;
                }
                while i < ctl {
                    let w = &c.xb[i..i + hist];
                    ab0[i] = fir_reversed(taps0, w);
                    ab1[i] = fir_reversed(taps1, w);
                    i += 1;
                }
            }
        }
        let vfs = c.vfs as f64;
        // Pre-compute band 4 residual and xc slice cleanly.
        for i in 0..ctl {
            let xc = c.xb[i + fb - 1];
            c.ab[BANDS - 1][od + i] = xc - c.ab[0][od + i] - c.ab[1][od + i] - c.ab[2][od + i] - c.ab[3][od + i];
            c.xc[od + i] = xc;
        }
        let has_masker = c.masker.is_some();
        let mw = c.vwin.len();
        #[cfg(target_arch = "aarch64")]
        {
            use core::arch::aarch64::*;
            // Pack (disp, vel) into one float64x2_t biquad and vel_band[0..4] into
            // two float64x2_t biquads (0 ULP exact vs scalar Biquad::step).
            // SAFETY: NEON is mandatory on aarch64; all buffers have length >= od + ctl / ctl.
            unsafe {
                let dv_b0 = vld1q_f64([c.disp.b[0], c.vel.b[0]].as_ptr());
                let dv_b1 = vld1q_f64([c.disp.b[1], c.vel.b[1]].as_ptr());
                let dv_b2 = vld1q_f64([c.disp.b[2], c.vel.b[2]].as_ptr());
                let dv_a0 = vld1q_f64([c.disp.a[0], c.vel.a[0]].as_ptr());
                let dv_a1 = vld1q_f64([c.disp.a[1], c.vel.a[1]].as_ptr());
                let mut dv_x0 = vld1q_f64([c.disp.x[0], c.vel.x[0]].as_ptr());
                let mut dv_x1 = vld1q_f64([c.disp.x[1], c.vel.x[1]].as_ptr());
                let mut dv_y0 = vld1q_f64([c.disp.y[0], c.vel.y[0]].as_ptr());
                let mut dv_y1 = vld1q_f64([c.disp.y[1], c.vel.y[1]].as_ptr());

                let vb_b0 = vdupq_n_f64(c.vel_band[0].b[0]);
                let vb_b1 = vdupq_n_f64(c.vel_band[0].b[1]);
                let vb_b2 = vdupq_n_f64(c.vel_band[0].b[2]);
                let vb_a0 = vdupq_n_f64(c.vel_band[0].a[0]);
                let vb_a1 = vdupq_n_f64(c.vel_band[0].a[1]);
                let mut va_x0 = vld1q_f64([c.vel_band[0].x[0], c.vel_band[1].x[0]].as_ptr());
                let mut va_x1 = vld1q_f64([c.vel_band[0].x[1], c.vel_band[1].x[1]].as_ptr());
                let mut va_y0 = vld1q_f64([c.vel_band[0].y[0], c.vel_band[1].y[0]].as_ptr());
                let mut va_y1 = vld1q_f64([c.vel_band[0].y[1], c.vel_band[1].y[1]].as_ptr());
                let mut vb_x0 = vld1q_f64([c.vel_band[2].x[0], c.vel_band[3].x[0]].as_ptr());
                let mut vb_x1 = vld1q_f64([c.vel_band[2].x[1], c.vel_band[3].x[1]].as_ptr());
                let mut vb_y0 = vld1q_f64([c.vel_band[2].y[0], c.vel_band[3].y[0]].as_ptr());
                let mut vb_y1 = vld1q_f64([c.vel_band[2].y[1], c.vel_band[3].y[1]].as_ptr());
                let vvfs = vdupq_n_f64(vfs);

                let pxc = c.xc.as_ptr().add(od);
                let (p0, p1, p2, p3) = (
                    c.ab[0].as_ptr().add(od),
                    c.ab[1].as_ptr().add(od),
                    c.ab[2].as_ptr().add(od),
                    c.ab[3].as_ptr().add(od),
                );
                let pxin = xin.as_ptr();
                let mut tmp = [0.0f64; 2];
                for s in 0..SUBSTEPS {
                    let base = s * sub;
                    let mut px = 0.0f32;
                    let mut dv_pk = vdupq_n_f64(0.0);
                    let mut va_pk = vdupq_n_f64(0.0);
                    let mut vb_pk = vdupq_n_f64(0.0);
                    let mut pv4 = 0.0f64;
                    for j in 0..sub {
                        let i = base + j;
                        let xc = *pxc.add(i);
                        let u = vfs * xc as f64;
                        let vu = vdupq_n_f64(u);
                        let dv_y = vsubq_f64(
                            vsubq_f64(
                                vaddq_f64(
                                    vaddq_f64(vmulq_f64(dv_b0, vu), vmulq_f64(dv_b1, dv_x0)),
                                    vmulq_f64(dv_b2, dv_x1),
                                ),
                                vmulq_f64(dv_a0, dv_y0),
                            ),
                            vmulq_f64(dv_a1, dv_y1),
                        );
                        dv_x1 = dv_x0;
                        dv_x0 = vu;
                        dv_y1 = dv_y0;
                        dv_y0 = dv_y;
                        dv_pk = vmaxnmq_f64(dv_pk, vabsq_f64(dv_y));

                        let xa = vmulq_f64(vvfs, vld1q_f64([*p0.add(i) as f64, *p1.add(i) as f64].as_ptr()));
                        let xb = vmulq_f64(vvfs, vld1q_f64([*p2.add(i) as f64, *p3.add(i) as f64].as_ptr()));
                        let ya = vsubq_f64(
                            vsubq_f64(
                                vaddq_f64(
                                    vaddq_f64(vmulq_f64(vb_b0, xa), vmulq_f64(vb_b1, va_x0)),
                                    vmulq_f64(vb_b2, va_x1),
                                ),
                                vmulq_f64(vb_a0, va_y0),
                            ),
                            vmulq_f64(vb_a1, va_y1),
                        );
                        let yb = vsubq_f64(
                            vsubq_f64(
                                vaddq_f64(
                                    vaddq_f64(vmulq_f64(vb_b0, xb), vmulq_f64(vb_b1, vb_x0)),
                                    vmulq_f64(vb_b2, vb_x1),
                                ),
                                vmulq_f64(vb_a0, vb_y0),
                            ),
                            vmulq_f64(vb_a1, vb_y1),
                        );
                        va_x1 = va_x0;
                        va_x0 = xa;
                        va_y1 = va_y0;
                        va_y0 = ya;
                        vb_x1 = vb_x0;
                        vb_x0 = xb;
                        vb_y1 = vb_y0;
                        vb_y0 = yb;
                        va_pk = vmaxnmq_f64(va_pk, vabsq_f64(ya));
                        vb_pk = vmaxnmq_f64(vb_pk, vabsq_f64(yb));

                        // Exact left-to-right subtraction: v - vk0 - vk1 - vk2 - vk3.
                        let vrest = vgetq_lane_f64::<1>(dv_y)
                            - vgetq_lane_f64::<0>(ya)
                            - vgetq_lane_f64::<1>(ya)
                            - vgetq_lane_f64::<0>(yb)
                            - vgetq_lane_f64::<1>(yb);
                        pv4 = pv4.max(libm::fabs(vrest));
                        px = px.max(xc.abs());
                        let xi = *pxin.add(i);
                        if has_masker {
                            *c.vwin.get_unchecked_mut(mw - ctl + i) = c.mvel.step(vfs * xi as f64) as f32;
                        }
                        *c.power_work.get_unchecked_mut(j) = c.vfs * xi;
                    }
                    c.tin_cur.power_products_in_place(&mut c.power_work);
                    let p = (vdsp_sve_slice(&c.power_work) / sub as f32).max(0.0);
                    c.tp_vc = c.br_vc.step(c.tp_vc, p);
                    c.tp_mg = c.br_mg.step(c.tp_mg, p);
                    c.tring[c.tn % TRING] = c.ambient as f32 + (c.tp_vc + c.tp_mg);
                    c.tn += 1;
                    c.pk_x[slot] = px;
                    vst1q_f64(tmp.as_mut_ptr(), dv_pk);
                    c.pk_d[slot] = tmp[0] as f32;
                    c.pk_v[slot] = tmp[1] as f32;
                    vst1q_f64(tmp.as_mut_ptr(), va_pk);
                    c.pk_vb[0][slot] = tmp[0] as f32;
                    c.pk_vb[1][slot] = tmp[1] as f32;
                    vst1q_f64(tmp.as_mut_ptr(), vb_pk);
                    c.pk_vb[2][slot] = tmp[0] as f32;
                    c.pk_vb[3][slot] = tmp[1] as f32;
                    c.pk_vb[BANDS - 1][slot] = pv4 as f32;
                    slot += 1;
                    if slot == ring_len {
                        slot = 0;
                    }
                }
                vst1q_f64(tmp.as_mut_ptr(), dv_x0);
                c.disp.x[0] = tmp[0];
                c.vel.x[0] = tmp[1];
                vst1q_f64(tmp.as_mut_ptr(), dv_x1);
                c.disp.x[1] = tmp[0];
                c.vel.x[1] = tmp[1];
                vst1q_f64(tmp.as_mut_ptr(), dv_y0);
                c.disp.y[0] = tmp[0];
                c.vel.y[0] = tmp[1];
                vst1q_f64(tmp.as_mut_ptr(), dv_y1);
                c.disp.y[1] = tmp[0];
                c.vel.y[1] = tmp[1];

                vst1q_f64(tmp.as_mut_ptr(), va_x0);
                c.vel_band[0].x[0] = tmp[0];
                c.vel_band[1].x[0] = tmp[1];
                vst1q_f64(tmp.as_mut_ptr(), va_x1);
                c.vel_band[0].x[1] = tmp[0];
                c.vel_band[1].x[1] = tmp[1];
                vst1q_f64(tmp.as_mut_ptr(), va_y0);
                c.vel_band[0].y[0] = tmp[0];
                c.vel_band[1].y[0] = tmp[1];
                vst1q_f64(tmp.as_mut_ptr(), va_y1);
                c.vel_band[0].y[1] = tmp[0];
                c.vel_band[1].y[1] = tmp[1];

                vst1q_f64(tmp.as_mut_ptr(), vb_x0);
                c.vel_band[2].x[0] = tmp[0];
                c.vel_band[3].x[0] = tmp[1];
                vst1q_f64(tmp.as_mut_ptr(), vb_x1);
                c.vel_band[2].x[1] = tmp[0];
                c.vel_band[3].x[1] = tmp[1];
                vst1q_f64(tmp.as_mut_ptr(), vb_y0);
                c.vel_band[2].y[0] = tmp[0];
                c.vel_band[3].y[0] = tmp[1];
                vst1q_f64(tmp.as_mut_ptr(), vb_y1);
                c.vel_band[2].y[1] = tmp[0];
                c.vel_band[3].y[1] = tmp[1];
            }
        }
        #[cfg(not(target_arch = "aarch64"))]
        for s in 0..SUBSTEPS {
            let base = s * sub;
            let (mut px, mut pd, mut pv) = (0.0f32, 0.0f32, 0.0f32);
            let mut pvb = [0.0f32; BANDS];
            for j in 0..sub {
                let i = base + j;
                let xc = c.xc[od + i];
                let u = vfs * xc as f64;
                let d = c.disp.step(u);
                let v = c.vel.step(u);
                let mut vrest = v;
                for k in 0..BANDS - 1 {
                    let vk = c.vel_band[k].step(vfs * c.ab[k][od + i] as f64);
                    vrest -= vk;
                    pvb[k] = pvb[k].max(libm::fabs(vk) as f32);
                }
                pvb[BANDS - 1] = pvb[BANDS - 1].max(libm::fabs(vrest) as f32);
                px = px.max(xc.abs());
                pd = pd.max(libm::fabs(d) as f32);
                pv = pv.max(libm::fabs(v) as f32);
                if has_masker {
                    c.vwin[mw - ctl + i] = c.mvel.step(vfs * xin[i] as f64) as f32;
                }
                c.power_work[j] = c.vfs * xin[i];
            }
            c.tin_cur.power_products_in_place(&mut c.power_work);
            let p = (vdsp_sve_slice(&c.power_work) / sub as f32).max(0.0);
            c.tp_vc = c.br_vc.step(c.tp_vc, p);
            c.tp_mg = c.br_mg.step(c.tp_mg, p);
            c.tring[c.tn % TRING] = c.ambient as f32 + (c.tp_vc + c.tp_mg);
            c.tn += 1;
            c.pk_x[slot] = px;
            c.pk_d[slot] = pd;
            c.pk_v[slot] = pv;
            for k in 0..BANDS {
                c.pk_vb[k][slot] = pvb[k];
            }
            slot += 1;
            if slot == ring_len {
                slot = 0;
            }
        }
        for k in 0..BANDS {
            realize_peak_window(&mut c.peak_ab[k], c.peak_previous[k], &c.ab[k]);
        }
        // keep the bank's history
        c.xb.copy_within(ctl..ctl + hist, 0);
    }

    /// One controller frame: every channel's input in `xin`, its output to
    /// `yout`.
    fn process_frame(&mut self) {
        // a gain state that went non-finite since the last frame is caught
        // before this frame's min/max could turn it into a number
        if !self.ch.iter().all(|c| c.band.iter().all(BandGain::finite) && c.slow.finite()) {
            self.fault = true;
            return;
        }
        #[cfg(target_arch = "aarch64")]
        let mut fft_done = [false; 16];
        #[cfg(not(target_arch = "aarch64"))]
        let fft_done = [false; 16];
        #[cfg(target_arch = "aarch64")]
        {
            let hist = 2 * self.fb - 1;
            let ctl = self.ctl;
            let mut ci = 0;
            while ci + 1 < self.n && ci + 1 < fft_done.len() {
                let (left, right) = self.ch.split_at_mut(ci + 1);
                let c0 = &mut left[ci];
                let c1 = &mut right[0];
                if let (Some(r0), Some(r1)) = (c0.bank_fft.as_ref(), c1.bank_fft.as_ref()) {
                    if r0.len() == r1.len() {
                        c0.xb[hist..hist + ctl].copy_from_slice(&self.xin[ci][..ctl]);
                        c1.xb[hist..hist + ctl].copy_from_slice(&self.xin[ci + 1][..ctl]);
                        r0.forward_real_2ch(
                            &c0.xb[..hist + ctl - 1],
                            &c1.xb[..hist + ctl - 1],
                            &mut c0.fft2_in_re,
                            &mut c0.fft2_in_im,
                            &mut c0.fft2_out_re,
                            &mut c0.fft2_out_im,
                            &mut c0.fft_xspec,
                            &mut c1.fft_xspec,
                        );
                        fft_done[ci] = true;
                        fft_done[ci + 1] = true;
                    }
                }
                ci += 2;
            }
        }
        for ci in 0..self.n {
            self.analyse(ci, ci < fft_done.len() && fft_done[ci]);
        }
        self.ring = (self.ring + SUBSTEPS) % self.ring_len;
        let (ctl, sub, od) = (self.ctl, self.sub, self.od);
        let fbl = self.fb;
        let slow_lambda = self.slow_lambda;
        let ring_len = self.ring_len;
        let window_max = |r: &[f32; RING]| r[..ring_len].iter().copied().fold(0.0f32, f32::max);
        let ratio = |limit: f64, q: f32| (limit / (q as f64).max(EPS)).min(1.0);
        let (a_fast, a_low) = (self.a_fast, self.a_low);
        let velocity_release = 1.0 - libm::exp(-(ctl as f64) * a_fast);
        // the allocator span excludes the first millisecond (t-4719)
        let vfirst = libm::round(self.ctl as f64 * 3.0 / 16.0) as usize;
        // ---- fast axes: candidates, band requests, the frame's trajectories
        // mask level (residuals 3): each channel's detector, the largest
        // level for every channel's velocity curve
        let mut level = f32::NEG_INFINITY;
        #[cfg(target_arch = "aarch64")]
        {
            let mut ci = 0;
            while ci < self.n {
                if ci + 1 < self.n && self.ch[ci].masker.is_some() && self.ch[ci + 1].masker.is_some() {
                    let (left, right) = self.ch.split_at_mut(ci + 1);
                    let c0 = &mut left[ci];
                    let c1 = &mut right[0];
                    let (l0, l1) = Masker::update_pair(
                        c0.masker.as_mut().unwrap(),
                        &c0.vwin,
                        c1.masker.as_mut().unwrap(),
                        &c1.vwin,
                    );
                    level = level.max(l0).max(l1);
                    ci += 2;
                } else {
                    let c = &mut self.ch[ci];
                    if let Some(m) = c.masker.as_mut() {
                        level = level.max(m.update(&c.vwin));
                    }
                    ci += 1;
                }
            }
        }
        #[cfg(not(target_arch = "aarch64"))]
        for c in self.ch.iter_mut() {
            if let Some(m) = c.masker.as_mut() {
                level = level.max(m.update(&c.vwin));
            }
        }
        for c in self.ch.iter_mut() {
            if c.masker.is_some() {
                c.vel_limit_now = velocity_limit(level, &c.mask_knots, &c.vel_lim, VELOCITY_PARAM_MAX) as f64;
            }
            let (mut energy, mut weighted_energy) = (0.0f64, 0.0f64);
            for k in 0..BANDS {
                let slice = &c.ab[k][od..od + ctl];
                #[cfg(target_arch = "aarch64")]
                let band_energy = {
                    use core::arch::aarch64::*;
                    // SAFETY: NEON is mandatory on aarch64; `i + 4 <= slice.len()`.
                    unsafe {
                        let p = slice.as_ptr();
                        let len = slice.len();
                        let mut acc0 = vdupq_n_f64(0.0);
                        let mut acc1 = vdupq_n_f64(0.0);
                        let mut i = 0;
                        while i + 4 <= len {
                            let v = vld1q_f32(p.add(i));
                            let lo = vcvt_f64_f32(vget_low_f32(v));
                            let hi = vcvt_high_f64_f32(v);
                            acc0 = vaddq_f64(acc0, vmulq_f64(lo, lo));
                            acc1 = vaddq_f64(acc1, vmulq_f64(hi, hi));
                            i += 4;
                        }
                        let sum = vaddq_f64(acc0, acc1);
                        let mut s = vgetq_lane_f64::<0>(sum) + vgetq_lane_f64::<1>(sum);
                        while i < len {
                            let x = *p.add(i) as f64;
                            s += x * x;
                            i += 1;
                        }
                        s
                    }
                };
                #[cfg(not(target_arch = "aarch64"))]
                let band_energy = slice.iter().map(|&x| (x as f64) * (x as f64)).sum::<f64>();
                energy += band_energy;
                weighted_energy += (k + 1) as f64 * band_energy;
            }
            let centroid = if energy > 0.0 { (weighted_energy / energy) as f32 } else { 0.0 };
            let g_peak = if self.axis[0] { ratio(c.amp_limit, window_max(&c.pk_x)) } else { 1.0 };
            let g_disp = if self.axis[1] { ratio(c.disp_limit, window_max(&c.pk_d)) } else { 1.0 };
            let vel_on = self.axis[2] && !c.vel_off;
            // the published velocity candidate: the full-band ratio before
            // the MaxVelocityAttenuation floor (the floor caps the applied
            // band gains only), unity when Bandwidth 2 turns the axis off,
            // and computed with mitigation off (rig law cases fb5, fb8-bw2,
            // fb-vel-ignlow-bw2, therm, meter)
            let g_vel = if self.vel_logged && !c.vel_off { ratio(c.vel_limit_now, window_max(&c.pk_v)) } else { 1.0 };
            // residuals 5 (t-4731): one sequential fast-request chain of
            // signed worst-sample allocations on five band buffers each:
            // displacement, then velocity, then sample peak, each starting
            // from the preceding stage's requests; the logged candidates are
            // diagnostics only
            // the slow scalar: the decision-local predicted endpoint of the
            // slow follower (t-4758): its current ramp's target, else the
            // gain with this frame's provisional recovery estimate
            let sg = {
                let f = c.slow;
                let e = if f.attack && f.n < f.len {
                    f.target
                } else {
                    let mut e = f.released_toward(1.0);
                    for _ in 0..ctl {
                        e.sample(slow_lambda);
                    }
                    e.g
                };
                (e as f64).clamp(EPS, 1.0) as f32
            };
            let disp_on = self.axis[1];
            let peak_on = self.axis[0];
            let vfs = c.vfs as f64;
            if vel_on {
                // five fresh zero-state velocity models over the retained
                // window on the unattenuated bank signals (t-4719)
                #[cfg(target_arch = "aarch64")]
                {
                    Biquad32::run_zero_state_4bands(&c.vel_proto, c.vfs, &c.ab, &mut c.vb);
                    let mut m = c.vel_proto;
                    for i in 0..c.vb[4].len() {
                        c.vb[4][i] = m.step(c.vfs * c.ab[4][i]);
                    }
                }
                #[cfg(not(target_arch = "aarch64"))]
                for k in 0..BANDS {
                    let mut m = c.vel_proto;
                    for i in 0..c.vb[k].len() {
                        c.vb[k][i] = m.step(c.vfs * c.ab[k][i]);
                    }
                }
            }
            if disp_on {
                // five fresh displacement models, and the fixed residual of
                // the retained full-band trajectory
                #[cfg(target_arch = "aarch64")]
                {
                    Biquad::run_zero_state_4bands(&c.disp_proto, vfs, &c.ab, &mut c.db);
                    let mut m = c.disp_proto;
                    for i in 0..c.db[4].len() {
                        c.db[4][i] = m.step(vfs * c.ab[4][i] as f64) as f32;
                    }
                }
                #[cfg(not(target_arch = "aarch64"))]
                for k in 0..BANDS {
                    let mut m = c.disp_proto;
                    for i in 0..c.db[k].len() {
                        c.db[k][i] = m.step(vfs * c.ab[k][i] as f64) as f32;
                    }
                }
                c.dcar_m.carry(&mut c.rd, fbl);
                let next = window_max(&c.pk_d).min(c.disp_limit as f32);
                if c.disp_bound_ready {
                    c.disp_bound_old = c.disp_bound_new;
                    c.disp_bound_new = next;
                } else {
                    c.disp_bound_old = next;
                    c.disp_bound_new = next;
                    c.disp_bound_ready = true;
                }
            }
            let vlim_g = c.vel_limit_now as f32;
            let stream_ready = c.protected_peak.ready();
            c.protected_peak_advanced = false;
            let prior_bound = c.vel_bound_window.last().copied().unwrap_or(0.0);
            let next_bound = if c.vel_bound_release && c.vel_bound_ready {
                (prior_bound as f64 + velocity_release * (c.vel_limit_now - prior_bound as f64)) as f32
            } else {
                c.protected_peak_now.max(0.25 * vlim_g).min(vlim_g)
            };
            if c.vel_bound_ready && stream_ready {
                c.vel_bound_window.copy_within(ctl.., 0);
                c.vel_bound_window[od..].fill(next_bound);
            } else if stream_ready {
                c.vel_bound_ready = true;
                c.vel_bound_window.fill(next_bound);
            }
            // the velocity fixed term (t-4751, t-4763): the zero-input carry
            // of the persistent full-band velocity model, over one
            // filterbank latency, zeros after; the model itself advances on
            // the protected output, below
            c.vcar_m.carry(&mut c.vcar, fbl);
            let all = (0, BANDS);
            let mut producer_r = [1.0; BANDS];
            if disp_on {
                let room = 0.25 * (c.disp_limit as f32 - c.disp_bound_new).max(0.0);
                producer_r = velocity_band_gains_window(
                    &c.db,
                    &c.rd,
                    0,
                    c.disp_bound_old,
                    c.disp_bound_new,
                    od,
                    room,
                    sg,
                    all,
                    producer_r,
                );
            }
            let protected_trial = (od..od + ctl).fold(0.0f32, |peak, i| {
                let y = (0..BANDS).fold(c.vcar[i], |y, k| y + (producer_r[k] * sg) * c.vb[k][i]);
                peak.max(y.abs())
            });
            let streaming_ramp = centroid > c.input_centroid_previous
                && protected_trial > c.protected_trial_previous
                && protected_trial < vlim_g;
            c.input_centroid_previous = centroid;
            c.protected_trial_previous = protected_trial;
            // Native arbitrates each newly admitted segment while shifted
            // samples keep their source. The greater of the streaming
            // protected envelope and the decision-local protected trial owns
            // the segment. This compares existing producer states, not signal
            // levels, spectra, case identities, or fitted thresholds.
            // The buffered frame is one admitted segment whatever the host's
            // call sizes were, so the decision depends on the stream only
            // (the reference at its production slicing). Its peak is the
            // decision-local protected trial.
            if vel_on && stream_ready && !c.vel_bound_release {
                let ordinary_onset = velocity_band_gains(&c.vb, &c.vcar, vfirst, vlim_g, sg, all, producer_r, 0.0);
                let onset_admitted = (c.vel_active.0..c.vel_active.1).any(|k| ordinary_onset[k] < producer_r[k]);
                if !streaming_ramp || onset_admitted {
                    let boundary = c.vel_bound_window[od - 1];
                    let onset_bound = protected_trial.min(vlim_g);
                    // The streaming producer is the moving protected trial
                    // envelope advanced by one controller frame. Quiet
                    // history is seeded at the structural floor; a nonzero
                    // trial, including one below that floor, is admitted.
                    let stream_source = if onset_bound == 0.0 { 0.25 * vlim_g } else { onset_bound };
                    let stream_bound = c.protected_peak.update(stream_source, ctl).min(vlim_g);
                    c.protected_peak_now = stream_bound;
                    c.protected_peak_advanced = true;
                    let admitted = arbitrate_producer_segment(onset_bound, stream_bound);
                    let segment = &mut c.vel_bound_window[od..od + ctl];
                    if admitted >= boundary {
                        segment.fill(admitted);
                    } else {
                        let step = (admitted - boundary) / ctl as f32;
                        for (i, value) in segment.iter_mut().enumerate() {
                            *value = boundary + step * (i + 1) as f32;
                        }
                    }
                }
            }
            let retained_room_bound = c.vel_bound_window[od..].iter().copied().fold(0.0f32, f32::max);
            let velocity_cut = core::cell::Cell::new(false);
            let retained_episode = core::cell::Cell::new(c.vel_episode && c.vel_episode_retained);
            let solve_vel = |c: &Chan,
                             mut r: [f32; BANDS],
                             start_episode: bool,
                             record_cut: bool,
                             active: (usize, usize),
                             apply_floor: bool|
             -> [f32; BANDS] {
                let vfloor = if apply_floor { c.vel_floor as f32 / sg } else { 0.0 };
                let ordinary = velocity_band_gains(&c.vb, &c.vcar, vfirst, vlim_g, sg, active, r, vfloor);
                let ordinary_cut = (c.vel_active.0..c.vel_active.1).any(|k| ordinary[k] < r[k]);
                let retained = if stream_ready && c.vel_bound_ready {
                    velocity_band_gains_limit_window(
                        &c.vb,
                        &c.vcar,
                        vfirst,
                        &c.vel_bound_window,
                        0.25 * (vlim_g - retained_room_bound).max(0.0),
                        sg,
                        active,
                        ordinary,
                        vfloor,
                    )
                } else {
                    ordinary
                };
                if start_episode && !c.vel_episode && (ordinary_cut || streaming_ramp) && stream_ready {
                    retained_episode.set(true);
                }
                let q = if retained_episode.get() { retained } else { ordinary };
                for k in c.vel_active.0..c.vel_active.1 {
                    // MaxVelocityAttenuation bounds the cut on the floored
                    // solves; the unfloored fallback (`apply_floor = false`)
                    // is allowed below it when the floor cannot meet `vlim`.
                    let v = if apply_floor { (sg * q[k]).max(c.vel_floor as f32) / sg } else { q[k] };
                    if record_cut {
                        velocity_cut.set(velocity_cut.get() || v < r[k]);
                    }
                    r[k] = r[k].min(v);
                }
                r
            };
            let chain = |c: &Chan, seed: [f32; BANDS]| -> [f32; BANDS] {
                let mut r = seed;
                if disp_on {
                    let room = 0.25 * (c.disp_limit as f32 - c.disp_bound_new).max(0.0);
                    r = velocity_band_gains_window(
                        &c.db,
                        &c.rd,
                        0,
                        c.disp_bound_old,
                        c.disp_bound_new,
                        od,
                        room,
                        sg,
                        all,
                        r,
                    );
                }
                if vel_on {
                    r = solve_vel(c, r, true, true, all, true);
                }
                if peak_on {
                    r = velocity_band_gains(&c.peak_ab, &[], 0, c.amp_limit as f32, sg, all, r, 0.0);
                }
                r
            };
            let mut req: [f32; BANDS] = if disp_on || vel_on || peak_on {
                // The scalar shapes every allocator trial, but the fast
                // follower's request stays in the band domain. The output
                // applies the slow trajectory after the fast-gained sum;
                // scaling the request by `sg` here would apply it twice.
                let p = chain(c, [1.0; BANDS]);
                // residuals 5.2 (t-4713): upward lanes (primary above the
                // applied gain); one second chain seeded from the predicted
                // endpoint toward the complete primary request of upward
                // lanes whose applied gain at the decision boundary is 3 dB
                // or more below it. The others take the
                // second (t-4772). An upward lane keeps the primary unless
                // the second solve cut it below its own seed: then it takes
                // the second request too (a lane the second solve leaves at
                // its seed, unity included, is not a request of that solve)
                let up: [bool; BANDS] = core::array::from_fn(|k| p[k] > c.band[k].g);
                if up.iter().any(|&u| u) {
                    let guard = libm::pow(10.0, 3.0 / 20.0) as f32;
                    let seed: [f32; BANDS] = core::array::from_fn(|k| {
                        let end = c.band[k].end_after(p[k], ctl, if k == 0 { a_low } else { a_fast });
                        if up[k] && guard * c.band[k].g <= p[k] {
                            end
                        } else {
                            1.0
                        }
                    });
                    let q = chain(c, seed);
                    core::array::from_fn(|k| if up[k] && q[k] >= seed[k] { p[k] } else { q[k] })
                } else {
                    p
                }
            } else {
                [1.0; BANDS]
            };
            // Final verification of the chosen request against all enabled fast
            // axes before handing `req` to the fast band followers: if
            // modeled velocity exceeds `vlim_g`, re-solve over `c.vel_active`
            // (treating ignored bands as fixed and pinning any band at
            // `vel_floor` while unpinned eligible bands still reduce the peak),
            // and re-check displacement and sample peak so cutting a cancelling
            // band cannot undo another axis's protection. If the 16-pass loop
            // stalls or exhausts its budget while an enabled fast-axis limit is
            // still violated, fall back to a verified conservative scale-down
            // (respecting `vel_floor` whenever feasible).
            if disp_on || vel_on || peak_on {
                let (verified, fallback_used) = enforce_fast_axes(
                    c,
                    disp_on,
                    vel_on,
                    peak_on,
                    od,
                    vfirst,
                    sg,
                    vlim_g,
                    &|r, record_cut, apply_floor| solve_vel(c, r, false, record_cut, c.vel_active, apply_floor),
                    req,
                );
                req = verified;
                if fallback_used {
                    c.fast_axis_fallback_count += 1;
                }
            }
            if velocity_cut.get() {
                if !c.vel_episode {
                    c.vel_episode = true;
                    c.vel_episode_retained = retained_episode.get();
                }
            } else {
                c.vel_episode = false;
                c.vel_episode_retained = false;
            }
            c.vel_bound_release = c.vel_episode && c.vel_episode_retained;
            for k in 0..BANDS {
                c.band[k].decide(req[k]);
            }
            c.cand[0] = g_peak;
            c.cand[1] = g_disp;
            c.cand[2] = g_vel;
            for k in 0..BANDS {
                let a = if k == 0 { a_low } else { a_fast };
                c.band[k].fill(&mut c.eg[k][..ctl], a);
            }
        }
        // ---- power path on the fast-gained bank stage, from the committed
        // state at the start of the output region through the look-ahead
        let mut phat = [[0.0f64; 4]; MAX_CHANNELS];
        let idle = self.idle;
        let ratio = self.ratio;
        let p_pole = self.p_pole;
        let run_power_scalar = |c: &mut Chan, phat_row: &mut [f64; 4]| {
            let mut cur = c.cur_in;
            let mut pb = c.pbar_in;
            let mut acc = 0.0f64;
            let vfs = c.vfs;
            let xc_slice = &c.xc[..ctl + od];
            if cur.s2.is_none() {
                let b0 = cur.s1.b[0] as f64;
                let b1 = cur.s1.b[1] as f64;
                let b2 = cur.s1.b[2] as f64;
                let a0 = cur.s1.a[0] as f64;
                let a1 = cur.s1.a[1] as f64;
                let (mut u0, mut u1) = (cur.s1.u[0] as f64, cur.s1.u[1] as f64);
                let (mut i0, mut i1) = (cur.s1.i[0] as f64, cur.s1.i[1] as f64);
                for (idx, &xc) in xc_slice.iter().enumerate() {
                    // input-referred (rig law 4): the power and temperature
                    // candidates see the bank stage before any gain
                    let u = vfs * xc;
                    let u_f64 = u as f64;
                    let iv = (b0 * u_f64 + b1 * u0 + b2 * u1 - a0 * i0 - a1 * i1) as f32;
                    u1 = u0;
                    u0 = u_f64;
                    i1 = i0;
                    i0 = iv as f64;
                    acc += u_f64 * (iv as f64);
                    if (idx + 1) % sub == 0 {
                        let p = acc / sub as f64;
                        acc = 0.0;
                        let s = idx / sub;
                        if s < SUBSTEPS {
                            c.p_sub[s] = p;
                        }
                        let pamp = idle + ratio * (p * c.load_scale).max(0.0);
                        for j in 0..4 {
                            pb[j] = p_pole[j] * pb[j] + (1.0 - p_pole[j]) * pamp;
                            phat_row[j] = if idx + 1 == sub { pb[j] } else { phat_row[j].max(pb[j]) };
                        }
                        if idx + 1 == ctl {
                            cur.s1.u = [u0 as f32, u1 as f32];
                            cur.s1.i = [i0 as f32, i1 as f32];
                            c.cur_in = cur;
                            c.pbar_in = pb;
                        }
                    }
                }
            } else {
                for (idx, &xc) in xc_slice.iter().enumerate() {
                    let u = vfs * xc;
                    let iv = cur.step(u);
                    acc += (u as f64) * (iv as f64);
                    if (idx + 1) % sub == 0 {
                        let p = acc / sub as f64;
                        acc = 0.0;
                        let s = idx / sub;
                        if s < SUBSTEPS {
                            c.p_sub[s] = p;
                        }
                        let pamp = idle + ratio * (p * c.load_scale).max(0.0);
                        for j in 0..4 {
                            pb[j] = p_pole[j] * pb[j] + (1.0 - p_pole[j]) * pamp;
                            phat_row[j] = if idx + 1 == sub { pb[j] } else { phat_row[j].max(pb[j]) };
                        }
                        if idx + 1 == ctl {
                            c.cur_in = cur;
                            c.pbar_in = pb;
                        }
                    }
                }
            }
        };
        #[cfg(target_arch = "aarch64")]
        {
            use core::arch::aarch64::*;
            let mut ci = 0;
            while ci + 1 < self.n {
                let (left, right) = self.ch.split_at_mut(ci + 1);
                let c0 = &mut left[ci];
                let c1 = &mut right[0];
                if c0.cur_in.s2.is_some() || c1.cur_in.s2.is_some() {
                    run_power_scalar(c0, &mut phat[ci]);
                    run_power_scalar(c1, &mut phat[ci + 1]);
                    ci += 2;
                    continue;
                }
                let mut cur0 = c0.cur_in;
                let mut cur1 = c1.cur_in;
                let mut pb0 = c0.pbar_in;
                let mut pb1 = c1.pbar_in;
                // SAFETY: NEON is mandatory on aarch64; `xc` has length `ctl + od`.
                unsafe {
                    let b0 = vld1q_f64([cur0.s1.b[0] as f64, cur1.s1.b[0] as f64].as_ptr());
                    let b1 = vld1q_f64([cur0.s1.b[1] as f64, cur1.s1.b[1] as f64].as_ptr());
                    let b2 = vld1q_f64([cur0.s1.b[2] as f64, cur1.s1.b[2] as f64].as_ptr());
                    let a0 = vld1q_f64([cur0.s1.a[0] as f64, cur1.s1.a[0] as f64].as_ptr());
                    let a1 = vld1q_f64([cur0.s1.a[1] as f64, cur1.s1.a[1] as f64].as_ptr());
                    let mut u0 = vld1q_f64([cur0.s1.u[0] as f64, cur1.s1.u[0] as f64].as_ptr());
                    let mut u1 = vld1q_f64([cur0.s1.u[1] as f64, cur1.s1.u[1] as f64].as_ptr());
                    let mut i0 = vld1q_f64([cur0.s1.i[0] as f64, cur1.s1.i[0] as f64].as_ptr());
                    let mut i1 = vld1q_f64([cur0.s1.i[1] as f64, cur1.s1.i[1] as f64].as_ptr());
                    let mut acc = vdupq_n_f64(0.0);
                    let vfs0 = c0.vfs;
                    let vfs1 = c1.vfs;
                    let p_xc0 = c0.xc.as_ptr();
                    let p_xc1 = c1.xc.as_ptr();
                    let mut sub_rem = sub;
                    let mut s_idx = 0usize;
                    let inv_sub = 1.0 / sub as f64;
                    let mut tmp = [0.0f64; 2];
                    for idx in 0..ctl + od {
                        let uf0 = (vfs0 * *p_xc0.add(idx)) as f64;
                        let uf1 = (vfs1 * *p_xc1.add(idx)) as f64;
                        let u = vld1q_f64([uf0, uf1].as_ptr());
                        let iv_raw = vsubq_f64(
                            vsubq_f64(
                                vaddq_f64(vaddq_f64(vmulq_f64(b0, u), vmulq_f64(b1, u0)), vmulq_f64(b2, u1)),
                                vmulq_f64(a0, i0),
                            ),
                            vmulq_f64(a1, i1),
                        );
                        let iv = vcvt_f64_f32(vcvt_f32_f64(iv_raw));
                        u1 = u0;
                        u0 = u;
                        i1 = i0;
                        i0 = iv;
                        acc = vaddq_f64(acc, vmulq_f64(u, iv));
                        sub_rem -= 1;
                        if sub_rem == 0 {
                            sub_rem = sub;
                            vst1q_f64(tmp.as_mut_ptr(), acc);
                            acc = vdupq_n_f64(0.0);
                            let p0 = tmp[0] * inv_sub;
                            let p1 = tmp[1] * inv_sub;
                            if s_idx < SUBSTEPS {
                                c0.p_sub[s_idx] = p0;
                                c1.p_sub[s_idx] = p1;
                            }
                            let pamp0 = idle + ratio * (p0 * c0.load_scale).max(0.0);
                            let pamp1 = idle + ratio * (p1 * c1.load_scale).max(0.0);
                            for j in 0..4 {
                                pb0[j] = p_pole[j] * pb0[j] + (1.0 - p_pole[j]) * pamp0;
                                pb1[j] = p_pole[j] * pb1[j] + (1.0 - p_pole[j]) * pamp1;
                                phat[ci][j] = if s_idx == 0 { pb0[j] } else { phat[ci][j].max(pb0[j]) };
                                phat[ci + 1][j] = if s_idx == 0 { pb1[j] } else { phat[ci + 1][j].max(pb1[j]) };
                            }
                            s_idx += 1;
                            if idx + 1 == ctl {
                                let mut t_u0 = [0.0f32; 2];
                                let mut t_u1 = [0.0f32; 2];
                                let mut t_i0 = [0.0f32; 2];
                                let mut t_i1 = [0.0f32; 2];
                                vst1_f32(t_u0.as_mut_ptr(), vcvt_f32_f64(u0));
                                vst1_f32(t_u1.as_mut_ptr(), vcvt_f32_f64(u1));
                                vst1_f32(t_i0.as_mut_ptr(), vcvt_f32_f64(i0));
                                vst1_f32(t_i1.as_mut_ptr(), vcvt_f32_f64(i1));
                                cur0.s1.u = [t_u0[0], t_u1[0]];
                                cur0.s1.i = [t_i0[0], t_i1[0]];
                                cur1.s1.u = [t_u0[1], t_u1[1]];
                                cur1.s1.i = [t_i0[1], t_i1[1]];
                                c0.cur_in = cur0;
                                c1.cur_in = cur1;
                                c0.pbar_in = pb0;
                                c1.pbar_in = pb1;
                            }
                        }
                    }
                }
                ci += 2;
            }
            if ci < self.n {
                run_power_scalar(&mut self.ch[ci], &mut phat[ci]);
            }
        }
        #[cfg(not(target_arch = "aarch64"))]
        for (ci, c) in self.ch.iter_mut().enumerate() {
            run_power_scalar(c, &mut phat[ci]);
        }
        // power (rig law 7): one gain for all systems
        let g_pow = if self.axis[3] {
            let mut g = 1.0f64;
            let nidle = self.n as f64 * self.idle;
            for j in 0..4 {
                let demand: f64 = phat[..self.n].iter().map(|p| p[j] - self.idle).sum();
                if demand > 0.0 {
                    g = g.min(libm::sqrt((self.budget[j] - nidle).max(0.0) / demand));
                }
            }
            g.min(1.0)
        } else {
            1.0
        };
        self.linked_power = g_pow;
        // ---- temperature axis (residuals 2): the input model's selected
        // peak, its current rises and the output body rise before this frame
        let (hist, sel) = (self.tb_hist, self.tb_sel);
        for c in self.ch.iter_mut() {
            // buffer: the `hist` retained points then the frame's, oldest
            // first; the peak over its first `sel`
            let start = c.tn + TRING - hist - SUBSTEPS;
            let tpk = (0..sel).map(|j| c.tring[(start + j) % TRING]).fold(f32::NEG_INFINITY, f32::max);
            c.gt = if self.axis[4] {
                temperature_candidate(
                    tpk,
                    c.tp_vc,
                    c.tp_mg,
                    c.th_mg,
                    c.ambient as f32,
                    c.t_soft as f32,
                    c.t_hard as f32,
                    c.br_vc.r_eff,
                    c.br_mg.r_eff,
                    self.temp_rate_factor,
                ) as f64
            } else {
                1.0
            };
            c.cand[3] = g_pow;
            c.cand[4] = c.gt;
        }
        let linked_temp = self.link && !self.unlink_temp;
        let gt_all = self.ch.iter().map(|c| c.gt).fold(1.0f64, f64::min);
        // ---- slow gain: the 0.99 law, then the hard ceiling on the monitor
        let n = self.n;
        let mut req = [1.0f64; MAX_CHANNELS];
        for (ci, c) in self.ch.iter().enumerate() {
            // the applied gains are capped at MaxPowerAttenuation (spec 6.1;
            // 25G83 rig: the logged candidate is not, the audio is) and at
            // MaxTemperatureAttenuation (25G83 rig: a temperature-only ramp
            // whose candidate asks for more holds the audio at the cap)
            let gt = if linked_temp { gt_all } else { c.gt };
            req[ci] = g_pow.max(self.power_floor).min(gt.max(c.temp_floor));
        }
        if self.link && n > 1 {
            let m = req[..n].iter().copied().fold(1.0f64, f64::min);
            req[..n].iter_mut().for_each(|r| *r = m);
        }
        // residuals 2.4, in its native order: (1) the output-temperature
        // ceiling solves the absolute ordinary power/temperature request on
        // the fast-gained waveform at slow unity, over the retained frame and
        // look-ahead; (2) an idle slow follower releases one decision toward
        // that solved request; (3) a result below the provisionally advanced
        // endpoint makes one downward follower call toward 0.99 x the solved
        // request. Thus recovery follows the ceiling while it binds, and the
        // ordinary request otherwise. The provisional trajectory is follower
        // state only: baking it into B/L/Q and normalizing the proposal by its
        // endpoint is not equivalent because the ceiling's root corrections
        // multiply the proposal.
        let mut prov = [SlowGain::unity(1); MAX_CHANNELS];
        let mut end = [1.0f32; MAX_CHANNELS];
        let mut want = [1.0f32; MAX_CHANNELS];
        for ci in 0..n {
            want[ci] = req[ci] as f32;
        }
        if self.axis[4] {
            for (ci, c) in self.ch.iter().enumerate() {
                // The output ceiling at TemperatureHardLimit + headroom is
                // part of the temperature axis and capped with it: it never
                // takes the gain below MaxTemperatureAttenuation (25G83 rig:
                // a 0.5 dB cap holds the audio while the model coil passes
                // the hard limit), and never lifts a lower request of
                // another axis.
                let floor = (c.temp_floor as f32).min(want[ci]);
                want[ci] = c.ceiling_scale(want[ci], ctl, sub, self.fb, self.ceiling_shift).max(floor);
            }
        }
        if self.link && n > 1 {
            let m = want[..n].iter().copied().fold(1.0f32, f32::min);
            want[..n].iter_mut().for_each(|v| *v = m);
        }
        for (ci, c) in self.ch.iter().enumerate() {
            let f = c.slow.released_toward(want[ci]);
            prov[ci] = f;
            let mut e = f;
            for _ in 0..ctl {
                e.sample(slow_lambda);
            }
            end[ci] = e.g;
        }
        for (ci, c) in self.ch.iter_mut().enumerate() {
            let request = want[ci];
            if request < end[ci] {
                let mut f = prov[ci];
                for _ in 0..ctl {
                    f.sample(slow_lambda);
                }
                // the second call starts at the provisionally advanced value
                f.start = f.g;
                f.target = CUT * request;
                f.n = 0;
                f.attack = true;
                c.slow = f;
            } else {
                c.slow = prov[ci];
            }
        }
        // ---- output region and the monitor
        let (idle, ratio_p) = (self.idle, self.ratio);
        for (ci, c) in self.ch.iter_mut().enumerate() {
            let y = &mut self.yout[ci];
            let mut protected_model_peak = 0.0f32;
            let (mut p1, mut p1s) = (0.0f64, 0.0f64);
            #[cfg(target_arch = "aarch64")]
            // SAFETY: NEON is mandatory on aarch64; slices have length >= ctl / sub.
            unsafe {
                use core::arch::aarch64::*;
                let dv_b0 = vld1_f32([c.dcar_m.b[0], c.vcar_m.b[0]].as_ptr());
                let dv_b1 = vld1_f32([c.dcar_m.b[1], c.vcar_m.b[1]].as_ptr());
                let dv_b2 = vld1_f32([c.dcar_m.b[2], c.vcar_m.b[2]].as_ptr());
                let dv_ma0 = vld1_f32([-c.dcar_m.a[0], -c.vcar_m.a[0]].as_ptr());
                let dv_ma1 = vld1_f32([-c.dcar_m.a[1], -c.vcar_m.a[1]].as_ptr());
                let mut dv_x0 = vld1_f32([c.dcar_m.x[0], c.vcar_m.x[0]].as_ptr());
                let mut dv_x1 = vld1_f32([c.dcar_m.x[1], c.vcar_m.x[1]].as_ptr());
                let mut dv_y0 = vld1_f32([c.dcar_m.y[0], c.vcar_m.y[0]].as_ptr());
                let mut dv_y1 = vld1_f32([c.dcar_m.y[1], c.vcar_m.y[1]].as_ptr());
                let (pe0, pe1, pe2, pe3, pe4) =
                    (c.eg[0].as_ptr(), c.eg[1].as_ptr(), c.eg[2].as_ptr(), c.eg[3].as_ptr(), c.eg[4].as_ptr());
                let (pa0, pa1, pa2, pa3, pa4) =
                    (c.ab[0].as_ptr(), c.ab[1].as_ptr(), c.ab[2].as_ptr(), c.ab[3].as_ptr(), c.ab[4].as_ptr());
                let pxc = c.xc.as_ptr();
                let py = y.as_mut_ptr();
                let pcf = c.ceil_fast_prev.as_mut_ptr();
                let ppw = c.power_work.as_mut_ptr();
                let vfs = c.vfs;
                for s in 0..SUBSTEPS {
                    c.ceil_cur_prev[s] = c.cur_out;
                    c.ceil_vc_prev[s] = c.th_vc;
                    c.ceil_mg_prev[s] = c.th_mg;
                    let base = s * sub;
                    for j in 0..sub {
                        let i = base + j;
                        let e0 = *pe0.add(i);
                        let e1 = *pe1.add(i);
                        let e2 = *pe2.add(i);
                        let e3 = *pe3.add(i);
                        let e4 = *pe4.add(i);
                        let same_e = (e1 == e0) & (e2 == e0) & (e3 == e0) & (e4 == e0);
                        let sg = c.slow.sample(slow_lambda);
                        let (fast, v) = if same_e {
                            let xc = *pxc.add(i);
                            (e0 * xc, (e0 * sg) * xc)
                        } else {
                            let a0 = *pa0.add(i);
                            let a1 = *pa1.add(i);
                            let a2 = *pa2.add(i);
                            let a3 = *pa3.add(i);
                            let a4 = *pa4.add(i);
                            let fast = e0 * a0 + e1 * a1 + e2 * a2 + e3 * a3 + e4 * a4;
                            let v = if sg == 1.0 {
                                fast
                            } else {
                                let g0 = e0 * sg;
                                let g1 = e1 * sg;
                                let g2 = e2 * sg;
                                let g3 = e3 * sg;
                                let g4 = e4 * sg;
                                if (g1 == g0) & (g2 == g0) & (g3 == g0) & (g4 == g0) {
                                    g0 * *pxc.add(i)
                                } else {
                                    g0 * a0 + g1 * a1 + g2 * a2 + g3 * a3 + g4 * a4
                                }
                            };
                            (fast, v)
                        };
                        *pcf.add(i) = fast;
                        *ppw.add(j) = vfs * v;
                        let yo = v.clamp(-1.0, 1.0);
                        *py.add(i) = yo;
                        // Persistent motion models (dcar_m, vcar_m) in float32x2_t (0 ULP exact).
                        let x_in = vdup_n_f32(vfs * yo);
                        let mut acc = vmul_f32(dv_b2, dv_x1);
                        acc = vfma_f32(acc, dv_ma1, dv_y1);
                        acc = vfma_f32(acc, dv_b1, dv_x0);
                        acc = vfma_f32(acc, dv_ma0, dv_y0);
                        let y_out = vfma_f32(acc, dv_b0, x_in);
                        dv_x1 = dv_x0;
                        dv_x0 = x_in;
                        dv_y1 = dv_y0;
                        dv_y0 = y_out;
                        let modeled_velocity = vget_lane_f32::<1>(y_out);
                        protected_model_peak = protected_model_peak.max(modeled_velocity.abs());
                    }
                    let p = c.cur_out.power_products_in_place(&mut c.power_work) / sub as f64;
                    let pp = (vdsp_sve_slice(&c.power_work) / sub as f32).max(0.0);
                    c.th_vc = c.br_vc.step(c.th_vc, pp);
                    c.th_mg = c.br_mg.step(c.th_mg, pp);
                    let pamp = idle + ratio_p * (p * c.load_scale).max(0.0);
                    for j in 0..4 {
                        c.pbar[j] = self.p_pole[j] * c.pbar[j] + (1.0 - self.p_pole[j]) * pamp;
                    }
                    p1 = if s == 0 { c.pbar[0] } else { p1.max(c.pbar[0]) };
                    p1s = if s == 0 { c.pbar[2] } else { p1s.max(c.pbar[2]) };
                }
                let mut tmp = [0.0f32; 2];
                vst1_f32(tmp.as_mut_ptr(), dv_x0);
                c.dcar_m.x[0] = tmp[0];
                c.vcar_m.x[0] = tmp[1];
                vst1_f32(tmp.as_mut_ptr(), dv_x1);
                c.dcar_m.x[1] = tmp[0];
                c.vcar_m.x[1] = tmp[1];
                vst1_f32(tmp.as_mut_ptr(), dv_y0);
                c.dcar_m.y[0] = tmp[0];
                c.vcar_m.y[0] = tmp[1];
                vst1_f32(tmp.as_mut_ptr(), dv_y1);
                c.dcar_m.y[1] = tmp[0];
                c.vcar_m.y[1] = tmp[1];
            }
            #[cfg(not(target_arch = "aarch64"))]
            for s in 0..SUBSTEPS {
                c.ceil_cur_prev[s] = c.cur_out;
                c.ceil_vc_prev[s] = c.th_vc;
                c.ceil_mg_prev[s] = c.th_mg;
                let base = s * sub;
                for j in 0..sub {
                    let i = base + j;
                    let fast = c.out_sample(i, 1.0);
                    c.ceil_fast_prev[i] = fast;
                    let sg = c.slow.sample(slow_lambda);
                    let v = c.out_sample(i, sg);
                    c.power_work[j] = c.vfs * v;
                    let yo = v.clamp(-1.0, 1.0);
                    y[i] = yo;
                    c.dcar_m.step(c.vfs * yo);
                    let modeled_velocity = c.vcar_m.step(c.vfs * yo);
                    protected_model_peak = protected_model_peak.max(modeled_velocity.abs());
                }
                let p = c.cur_out.power_products_in_place(&mut c.power_work) / sub as f64;
                let pp = (vdsp_sve_slice(&c.power_work) / sub as f32).max(0.0);
                c.th_vc = c.br_vc.step(c.th_vc, pp);
                c.th_mg = c.br_mg.step(c.th_mg, pp);
                let pamp = idle + ratio_p * (p * c.load_scale).max(0.0);
                for j in 0..4 {
                    c.pbar[j] = self.p_pole[j] * c.pbar[j] + (1.0 - self.p_pole[j]) * pamp;
                }
                p1 = if s == 0 { c.pbar[0] } else { p1.max(c.pbar[0]) };
                p1s = if s == 0 { c.pbar[2] } else { p1s.max(c.pbar[2]) };
            }
            if !c.protected_peak_advanced {
                let stream_source = protected_model_peak.max(0.25 * c.vel_limit_now as f32);
                c.protected_peak_now = c.protected_peak.update(stream_source, ctl);
            }
            c.pbar1_frame = p1;
            c.pbar1s_frame = p1s;
            // shift the bank-stage buffers: keep the look-ahead region
            for (k, b) in c.ab.iter_mut().enumerate() {
                c.peak_previous[k] = b[ctl - 1];
                b.copy_within(ctl..ctl + od, 0);
            }
            c.xc.copy_within(ctl..ctl + od, 0);
            let model = [c.th_vc, c.th_mg, c.tp_vc, c.tp_mg].iter().all(|v| v.is_finite())
                && c.masker.as_ref().is_none_or(Masker::is_finite)
                && c.pbar.iter().chain(&c.pbar_in).all(|v| v.is_finite())
                && c.gt.is_finite();
            let motion = c.disp.y[0].is_finite()
                && c.dcar_m.y[0].is_finite()
                && c.vel.y[0].is_finite()
                && c.vel_band.iter().all(|b| b.y[0].is_finite())
                && c.cur_in.is_finite()
                && c.cur_out.is_finite();
            let gains = c.cand.iter().all(|v| v.is_finite()) && c.band.iter().all(BandGain::finite) && c.slow.finite();
            if !(model && motion && gains) {
                self.fault = true;
            }
        }
        let _ = sub;
        self.last_frame = self.frames_done;
        self.frames_done += ctl as u64;
    }

    fn process(&mut self, io: &mut Io<'_, '_>) {
        let mut start = 0;
        while start < io.frames {
            let take = (io.frames - start).min(self.ctl - self.pos);
            for k in start..start + take {
                let pos = self.pos + k - start;
                for ci in 0..self.n {
                    let src = self.ch[ci].src;
                    let mut x = io.input[src][k];
                    // the compensation runs ahead of the models and the limiter,
                    // on the metered sample (a non-finite one is 0 to it too)
                    if let Some(f) = self.compensation[ci].as_mut() {
                        let mut one = [dsp::meter1(x)];
                        if f.process(&mut one).is_err() {
                            self.fault = true;
                        }
                        if x.is_finite() {
                            x = one[0];
                        }
                    }
                    // a non-finite sample is 0 to the audio and the models;
                    // the peak axis sees it as the most restrictive
                    self.xin[ci][pos] = if x.is_finite() { dsp::meter1(x) } else { dsp::METER_FS };
                    io.output[src][k] = self.yout[ci][pos];
                }
            }
            self.pos += take;
            self.frame += take as u64;
            if self.pos == self.ctl {
                self.pos = 0;
                self.process_frame();
                if self.fault {
                    crate::failsafe::fill_from(io, start + take, FAILSAFE_GAIN);
                    return;
                }
            }
            start += take;
        }
    }
}

/// Spec 15.4: water filling on the five band velocity frame peaks `pk`.
/// The unique level `L >= 0` with `sum(active, min(pk, L)) = vlim`; an
/// active band above it gets `L / pk`, floored at `floor`; every other band
/// 1.
pub fn waterfill(pk: &[f64; BANDS], active: &[bool; BANDS], vlim: f64, floor: f64) -> [f64; BANDS] {
    let mut g = [1.0f64; BANDS];
    let total: f64 = (0..BANDS).filter(|&k| active[k]).map(|k| pk[k]).sum();
    // a NaN total also leaves every band at unity (the fault check latches)
    if total.partial_cmp(&vlim) != Some(core::cmp::Ordering::Greater) {
        return g;
    }
    // sort the active peaks ascending and find the segment holding L
    let mut v = [0.0f64; BANDS];
    let mut m = 0;
    for k in 0..BANDS {
        if active[k] {
            v[m] = pk[k];
            m += 1;
        }
    }
    let v = &mut v[..m];
    v.sort_unstable_by(|a, b| a.partial_cmp(b).unwrap_or(core::cmp::Ordering::Equal));
    let mut below = 0.0f64;
    let mut level = 0.0f64;
    for i in 0..m {
        // L in [v[i-1], v[i]]: below + (m - i) L = vlim
        let l = (vlim - below) / (m - i) as f64;
        if l <= v[i] {
            level = l.max(0.0);
            break;
        }
        below += v[i];
    }
    for k in 0..BANDS {
        if active[k] && pk[k] > level {
            g[k] = (level / pk[k]).max(floor);
        }
    }
    g
}

/// The velocity limit of spec 6.2 for smoothed mask level `e` dB.
pub fn mask_curve(e: f64, k: &[f64; 4], v: &[f64; 3]) -> f64 {
    let lerp = |a: f64, b: f64, t: f64| a + (b - a) * t;
    if e <= k[0] {
        v[0]
    } else if e < k[1] {
        lerp(v[0], v[1], (e - k[0]) / (k[1] - k[0]))
    } else if e <= k[2] {
        v[1]
    } else if e < k[3] {
        lerp(v[1], v[2], (e - k[2]) / (k[3] - k[2]))
    } else {
        v[2]
    }
}

impl ProtectionUnit for Unit {
    fn kind(&self) -> UnitKind {
        UnitKind::Lsm2
    }
    fn latency_frames(&self) -> u32 {
        self.run.as_ref().map_or(0, |r| r.latency as u32)
    }
    fn process(&mut self, mut io: Io<'_, '_>) -> Health {
        let frames = io.frames;
        // Io carries no source identity. Never infer it from port count: only
        // a source the host bound with bind_sense_source() is passed on, so
        // without a binding no candidate is accepted, even with twelve sense
        // ports.
        let id = self.sense_source.map_or([0u8; 64], |t| t.source);
        let end = id.iter().position(|&b| b == 0).unwrap_or(id.len());
        let source = core::str::from_utf8(&id[..end]).unwrap_or("");
        self.observe_estimator(source, io.sense, frames);
        let cadence = controller_frames(self.params.sample_rate) as u64;
        let end = self.model_frames.saturating_add(frames as u64);
        if self.model_frames % cadence == 0 || end / cadence > self.model_frames / cadence {
            if let Some(handoff) = &mut self.handoff {
                handoff.commit();
            }
        }
        self.model_frames = end;
        if self.companion.as_ref().is_some_and(|c| c.gates != 0) {
            if let Some(run) = &mut self.run {
                if !run.fault
                    && io.input.len() == run.n
                    && io.output.len() == run.n
                    && io.input.iter().all(|b| b.len() >= frames)
                    && io.output.iter().all(|b| b.len() >= frames)
                {
                    run.process(&mut io);
                }
            }
            // Section-10 release gates are unresolved. The complete model is
            // preserved, but it cannot grant audible output or relax protection.
            crate::failsafe::fill_from(&mut io, 0, 0.0);
            return Health(Health::FAILSAFE | Health::NO_PARAMS);
        }
        let Some(run) = self.run.as_mut() else {
            crate::spp3::failsafe_io(&mut io);
            return Health(Health::FAILSAFE | Health::NO_PARAMS);
        };
        let fits = |b: &[f32]| b.len() >= frames;
        if io.input.len() != run.n
            || io.output.len() != run.n
            || !io.input.iter().all(|b| fits(b))
            || !io.output.iter().all(|b| fits(b))
        {
            crate::spp3::failsafe_io(&mut io);
            return Health(Health::FAILSAFE | Health::CHANNEL_MISMATCH);
        }
        if run.fault {
            crate::spp3::failsafe_io(&mut io);
            return Health(Health::FAILSAFE | Health::MODEL_FAULT);
        }
        run.process(&mut io);
        if run.fault {
            return Health(Health::FAILSAFE | Health::MODEL_FAULT);
        }
        Health::OK
    }
    fn telemetry(&self, out: &mut Telemetry) {
        out.clear();
        if self.companion.as_ref().is_some_and(|c| c.gates != 0) {
            out.health = Health(Health::FAILSAFE | Health::NO_PARAMS);
            for channel in &mut out.channels {
                channel.gain = 0.0;
            }
            return;
        }
        let Some(run) = self.run.as_ref() else {
            out.health = Health(Health::FAILSAFE | Health::NO_PARAMS);
            for ch in out.channels.iter_mut() {
                ch.gain = FAILSAFE_GAIN;
            }
            return;
        };
        out.frame = run.last_frame;
        if run.fault {
            out.health = Health(Health::FAILSAFE | Health::MODEL_FAULT);
        }
        let (mut amp_1s, mut amp_now) = (0.0f64, 0.0f64);
        for c in &run.ch {
            let mut s = ChannelState::ABSENT;
            let t = c.ambient + c.th_mg as f64 + c.th_vc as f64;
            // binary32, ambient plus the coil rise, then the magnet rise
            let coil_telemetry = (c.telemetry_ambient as f32 + c.th_vc) + c.th_mg;
            s.modeled_power_w = c.pbar[2] as f32;
            s.coil_temp_c = coil_telemetry;
            s.magnet_temp_c = (c.ambient + c.th_mg as f64) as f32;
            s.control_temp_c = t as f32;
            s.ol_temp_c = t as f32;
            s.velocity_limit_m_s = c.vel_limit_now as f32;
            s.mask_db = c.masker.as_ref().map_or(f32::NAN, |m| m.level);
            for (a, &g) in s.axis_gain.iter_mut().zip(&c.cand) {
                *a = g as f32;
            }
            s.band_gain = core::array::from_fn(|k| c.band[k].g);
            s.gain = if run.fault { FAILSAFE_GAIN } else { c.slow.g };
            out.channels[c.src] = s;
            amp_1s += c.pbar1s_frame;
            if c.src == 0 {
                amp_now = c.pbar1_frame;
            }
        }
        let g = &mut out.global;
        g.power_hard_limit_w = run.budget.map(|b| b as f32);
        g.power_gain = run.linked_power as f32;
        if run.amp_power_known {
            g.modeled_amp_power_w = amp_1s as f32;
            g.amp_input_power_w = amp_now as f32;
        }
    }
    fn reset(&mut self) {
        self.model_frames = 0;
        if let Some(e) = &mut self.estimator {
            e.reset();
        }
        if let Some(h) = &mut self.handoff {
            h.discard_pending();
        }
        if let Some(r) = self.run.as_mut() {
            r.reset();
        }
    }

    fn set_parameter(&mut self, id: u32, value: f32) -> bool {
        // A change rebuilds the unit, so only before the first frame (the
        // host's post-initialisation setup, as on macOS). This is the
        // reference AU's parameter path, which only the differential rig
        // drives: it may switch axes or mitigation off as the reference
        // allows. A unit built from a blob (`Unit::new`) always protects.
        if self.run.as_ref().is_some_and(|r| r.frame != 0) {
            return false;
        }
        let mut p = self.params;
        if !p.set(id, value) {
            return false;
        }
        self.params = p;
        self.run = Run::new(&self.params, self.geometry_lookahead_ms, &self.telemetry_ambient).ok();
        true
    }

    fn save_state(&self, out: &mut HandOff) -> bool {
        let Some(run) = self.run.as_ref().filter(|r| !r.fault) else { return false };
        *out = HandOff::EMPTY;
        out.kind = UnitKind::Lsm2 as u32;
        out.channels = run.n as u32;
        out.sample_rate = self.params.sample_rate;
        for (i, c) in run.ch.iter().enumerate() {
            let n = &mut out.node[i];
            // rises (coil over magnet, magnet over ambient); a node below
            // its reference carries no heat
            n[0] = (c.th_vc as f64).max(0.0);
            n[1] = (c.th_mg as f64).max(0.0);
            n[2..6].copy_from_slice(&c.pbar.map(|v| v.max(0.0)));
            n[6] = (c.tp_vc as f64).max(0.0);
            n[7] = (c.tp_mg as f64).max(0.0);
            out.gain[i] = (c.slow.g as f64).min(c.gt).clamp(f64::MIN_POSITIVE, 1.0);
        }
        true
    }

    fn restore_state(&mut self, state: &HandOff, gap_s: f64) -> bool {
        let rate = self.params.sample_rate;
        let Some(run) = self.run.as_mut() else { return false };
        if !state.fits(UnitKind::Lsm2, run.n, rate) {
            return false;
        }
        let t = gap_or_zero(gap_s);
        let frames = t * rate as f64 / run.ctl as f64;
        let substeps = t * rate as f64 / run.sub as f64;
        for (i, c) in run.ch.iter_mut().enumerate() {
            let s = &state.node[i];
            // the series nodes cool independently, each with its own constant
            let (ev, em) = (libm::exp(-t / c.tau_vc), libm::exp(-t / c.tau_mag));
            c.th_vc = (s[0] * ev) as f32;
            c.th_mg = (s[1] * em) as f32;
            c.tp_vc = (s[6] * ev) as f32;
            c.tp_mg = (s[7] * em) as f32;
            // the input model's buffer holds the cooled temperature
            c.tring = [c.ambient as f32 + (c.tp_vc + c.tp_mg); TRING];
            for j in 0..4 {
                let v = run.idle + (s[2 + j] - run.idle) * libm::pow(run.p_pole[j], substeps);
                c.pbar[j] = v;
                c.pbar_in[j] = v;
            }
            // the slow gain released over the gap by its per-frame law; the
            // temperature candidate follows from the restored states
            let g = state.gain[i];
            let slow = 1.0 - (1.0 - g) * libm::pow(1.0 - run.slow_step, frames);
            c.slow.set(slow.clamp(0.0, 1.0) as f32);
            c.gt = 1.0;
        }
        true
    }
}

#[cfg(test)]
mod fault_tests {
    use super::*;

    #[test]
    fn current_bulk_table_and_state_are_chunk_stable() {
        let b = [0.75, -0.25, 0.125];
        let a = [-0.5, 0.25];
        let table = MonitorCurrent::bulk_table(b, a);
        assert_eq!(&table[..4], &[0.75, 0.125, 0.0, -0.03125]);
        assert_eq!(&table[16..20], &[1.0, 0.5, 0.0, -0.125]);
        assert_eq!(&table[24..32], &[0.125, 0.0, -0.25, 0.125, 0.25, 0.0, -0.5, 0.25]);

        let input: [f32; 16] = core::array::from_fn(|i| (i as f32 - 7.0) / 13.0);
        let mut whole = MonitorCurrent { s1: MonitorCurrentStage { b, a, table, z: [0.0; 2] }, s2: None };
        let mut split = whole;
        let mut whole_output = [0.0; 16];
        let mut split_output = [0.0; 16];
        whole.process(&input, &mut whole_output);
        split.process(&input[..8], &mut split_output[..8]);
        split.process(&input[8..], &mut split_output[8..]);
        assert_eq!(whole_output.map(f32::to_bits), split_output.map(f32::to_bits));
        assert_eq!(whole.s1.z.map(f32::to_bits), split.s1.z.map(f32::to_bits));

        // Two-stage (LR2) cascade is also chunk-stable and agrees with Current.
        let secs = lr2_current_sections(4.0, 1.8, 1.0e-3, 1.2, 10_000.0, [0.25, 1.0e-4, 6.0e-5], 48_000.0).unwrap();
        let mut whole2 = MonitorCurrent::new(secs);
        let mut split2 = whole2;
        let mut scalar2 = Current::new(secs);
        whole2.process(&input, &mut whole_output);
        split2.process(&input[..8], &mut split_output[..8]);
        split2.process(&input[8..], &mut split_output[8..]);
        assert_eq!(whole_output.map(f32::to_bits), split_output.map(f32::to_bits));
        for (x, y) in input.iter().zip(whole_output.iter()) {
            let s = scalar2.step(*x);
            assert!((s - y).abs() < 1e-5, "scalar {s} vs monitor {y}");
        }
    }

    #[test]
    fn sample_peak_window_keeps_the_span_and_prepends_the_previous_sample() {
        let bank = [10.0, 11.0, 12.0, 13.0];
        let mut peak = [0.0; 4];
        realize_peak_window(&mut peak, 9.0, &bank);
        assert_eq!(peak, [9.0, 10.0, 11.0, 12.0]);
    }

    fn params() -> Params {
        let mut p = Params {
            channels: 2,
            sample_rate: 48_000,
            enable_mitigation: 1,
            control_power: 1,
            control_temperature: 1,
            link_slow_gains: 1,
            model_only: 1,
            attack_time_ms: 2.0,
            fast_release_time_ms: 150.0,
            slow_release_time_ms: 10_000.0,
            low_band_release_time_ms: 150.0,
            filterbank_latency_ms: 2.0,
            speaker_response_lookahead_ms: 4.0 / 3.0,
            power_time_scale_s: [0.002, 0.2, 2.0, 30.0],
            power_hard_limit_w: [50.0, 20.0, 2.0, 1.5],
            power_soft_limit_pct: [100.0; 4],
            max_power_attenuation_db: 4.0,
            low_rail_power_ratio: 1.0,
            ..Params::default()
        };
        for c in 0..2 {
            p.ch[c] = ChannelParams {
                source: c as u32,
                volts_full_scale: 6.0,
                parasitic_resistance: 0.2,
                rdc: 4.0,
                bl: 0.8,
                mms_kg: 0.0002,
                rms: 0.2,
                kms: 1500.0,
                disp_rdc: 4.0,
                disp_bl: 0.8,
                disp_mms_kg: 0.00022,
                disp_rms: 0.25,
                disp_kms: 1600.0,
                vel_rdc: 4.0,
                vel_bl: 0.8,
                vel_mms_kg: 0.0002,
                vel_rms: 0.2,
                vel_kms: 1500.0,
                rth_vc: 30.0,
                tau_vc: 2.0,
                rth_mag: 20.0,
                tau_mag: 60.0,
                ambient: 40.0,
                amplitude_limit: 1.0,
                displacement_limit: 0.0005,
                velocity_limit: [0.5, 0.6, 0.9],
                mask_energy_db: [-40.0, -30.0, -20.0, -10.0],
                mask_band_hz: [8000.0, 12000.0],
                mask_attack_s: 0.01,
                mask_release_s: 0.1,
                mask_attack_fast_s: 0.005,
                mask_attack_range_db: 70.0,
                max_velocity_attenuation_db: 18.0,
                temperature_soft_limit: 110.0,
                temperature_hard_limit: 125.0,
                temperature_headroom: 4.0,
                max_temperature_attenuation_db: 10.0,
                band_center_hz: [60.0, 300.0, 650.0, 1600.0, 5000.0],
                ..ChannelParams::default()
            };
        }
        p
    }

    fn run(u: &mut Unit, x: f32, n: usize) -> (Vec<f32>, Health) {
        let input = vec![x; n];
        let ins: [&[f32]; 2] = [&input, &input];
        let mut o0 = vec![0.0f32; n];
        let mut o1 = vec![0.0f32; n];
        let mut outs: [&mut [f32]; 2] = [&mut o0, &mut o1];
        let h = u.process(Io { frames: n, input: &ins, sense: &[], output: &mut outs });
        (o0, h)
    }

    #[test]
    fn only_the_static_class_carries_zero_gates() {
        let base: Vec<(u32, f32)> = companion::base_ids().into_iter().map(|id| (id, 0.0)).collect();
        let released = companion::Companion {
            gates: 0,
            channels: 4,
            lsm2_records: base.clone(),
            lsid_records: vec![(0, 1.0)],
            topology: None,
            flow: Vec::new(),
            property_64004: 0,
            flow_roles: [[0; 2]; 6],
            systems: [0; MAX_CHANNELS],
        };
        assert!(released.is_static());
        let bytes = released.encode().unwrap();
        assert_eq!(companion::Companion::decode(&bytes).unwrap(), released);
        // An incomplete model, or one record off the base schema, is gated.
        let mut short = released.clone();
        short.lsm2_records.pop();
        assert!(!short.is_static());
        assert!(short.encode().is_err());
        let mut renumbered = released.clone();
        renumbered.lsm2_records[0].0 = 999_999;
        assert!(!renumbered.is_static());
        assert!(renumbered.encode().is_err());
        // The six-lane schema runs its estimator: never released.
        let mut six = released.clone();
        six.channels = 6;
        assert!(!six.is_static());
        assert!(six.encode().is_err());
        // The same complete companion with a gate stays loadable and muted.
        let mut gated = released.clone();
        gated.gates = companion::LEGACY_ESTIMATOR;
        assert!(gated.encode().is_ok());
    }

    #[test]
    fn gated_static_model_handles_malformed_buffers_without_losing_mute() {
        let mut unit = Unit::new(params());
        assert!(!unit.is_failsafe());
        unit.companion = Some(companion::Companion {
            gates: companion::LEGACY_ESTIMATOR,
            channels: 2,
            lsm2_records: vec![(0, 0.0)],
            lsid_records: vec![(0, 0.0)],
            topology: None,
            flow: Vec::new(),
            property_64004: 0,
            flow_roles: [[0; 2]; 6],
            systems: [0; MAX_CHANNELS],
        });
        assert!(unit.is_failsafe());
        for (inputs, frames) in [(0, 9), (1, 9), (2, 10)] {
            let input = [0.5; 8];
            let ins: [&[f32]; 2] = [&input, &input];
            let mut first = [9.0; 8];
            let mut second = [9.0; 8];
            let health =
                unit.process(Io { frames, input: &ins[..inputs], sense: &[], output: &mut [&mut first, &mut second] });
            assert!(health.is_failsafe());
            assert_eq!(first, [0.0; 8]);
            assert_eq!(second, [0.0; 8]);
        }
        unit.reset();
        assert!(unit.is_failsafe());
    }

    /// The reference unit's delay, measured offline on macOS 25G83 with an
    /// impulse while only `Latency`, the look-ahead or the rate changed
    /// (speakerguardd#182): the engine's latency from the derived
    /// `FilterbankLatency` equals it in every case.
    #[test]
    fn effective_filterbank_latency_reproduces_the_reference_delay() {
        let la = 2.0 / 3.0;
        let cases: [(u32, f32, f32, usize); 22] = [
            (48_000, 4.0, la, 192),
            (48_000, 5.0, la, 224),
            (48_000, 6.0, la, 288),
            (48_000, 22.0 / 3.0, la, 352),
            // a total stored to three decimals still rounds to 352 frames
            (48_000, 7.333, la, 352),
            (48_000, 7.325, la, 352),
            (48_000, 7.320_833, la, 320),
            (48_000, 8.0, la, 384),
            (48_000, 8.2, la, 384),
            (48_000, 8.5, la, 384),
            (48_000, 9.0, la, 416),
            (48_000, 22.0 / 3.0, 0.0, 352),
            (48_000, 22.0 / 3.0, 4.0 / 3.0, 352),
            (48_000, 22.0 / 3.0, 2.0, 352),
            (32_000, 22.0 / 3.0, la, 216),
            (44_100, 22.0 / 3.0, la, 320),
            (44_100, 7.0, la, 288),
            (88_200, 22.0 / 3.0, la, 640),
            (96_000, 22.0 / 3.0, la, 704),
            (96_000, 8.5, la, 768),
            // not measured: the rate families' own grids
            (176_400, 22.0 / 3.0, la, 1280),
            (192_000, 22.0 / 3.0, la, 1408),
        ];
        for (rate, latency, lookahead, delay) in cases {
            let mut p = params();
            p.sample_rate = rate;
            p.speaker_response_lookahead_ms = lookahead;
            p.filterbank_latency_ms = effective_filterbank_latency_ms(latency, lookahead, rate).unwrap();
            assert_eq!(p.latency_frames(), delay, "{rate} Hz, Latency {latency} ms, look-ahead {lookahead} ms");
        }
    }

    #[test]
    fn effective_filterbank_latency_replaces_a_published_value_the_unit_does_not_run() {
        // The issue's case: 2 ms published, a 160-frame stage run.
        let mut p = params();
        p.filterbank_latency_ms = 2.0;
        p.speaker_response_lookahead_ms = 2.0 / 3.0;
        assert_eq!(p.validate(), Err(InitError::Invalid("latency below the controller cadence")));
        p.filterbank_latency_ms = effective_filterbank_latency_ms(22.0 / 3.0, 2.0 / 3.0, 48_000).unwrap();
        assert_eq!((p.filterbank_frames(), p.latency_frames()), (160, 352));
        assert_eq!(p.filterbank_latency_ms, 10.0 / 3.0, "a full preset's own value, to the bit");
        assert!(Unit::init_error(&p).is_none());
        // 32 kHz floors its stage: the value must not fall a float step short.
        let ms = effective_filterbank_latency_ms(22.0 / 3.0, 2.0 / 3.0, 32_000).unwrap();
        assert_eq!(filterbank_stage_frames(ms, 32_000), 96);
        for bad in [(f32::NAN, 0.5), (-1.0, 0.5), (7.0, f32::INFINITY), (0.1, 2.0), (1e30, 0.5)] {
            assert_eq!(effective_filterbank_latency_ms(bad.0, bad.1, 48_000), None, "{bad:?}");
        }
        assert_eq!(effective_filterbank_latency_ms(7.0, 0.5, 0), None);
    }

    #[test]
    fn forty_four_khz_geometry_keeps_the_native_vector_cadence() {
        let mut p = params();
        p.sample_rate = 44_100;
        p.filterbank_latency_ms = 10.0 / 3.0;
        p.speaker_response_lookahead_ms = 2.0 / 3.0;
        assert_eq!(controller_frames(p.sample_rate), 256);
        assert_eq!(p.filterbank_frames(), 144);
        assert_eq!(p.lookahead_frames(), 32);
        assert_eq!(p.latency_frames(), 320);
        assert_eq!(p.unit_latency_frames(), 576);
        assert!(Unit::init_error(&p).is_none());
    }

    #[test]
    fn eighty_eight_khz_geometry_uses_the_two_x_rate_family() {
        let mut p = params();
        p.sample_rate = 88_200;
        p.filterbank_latency_ms = 10.0 / 3.0;
        p.speaker_response_lookahead_ms = 2.0 / 3.0;
        assert_eq!(controller_frames(p.sample_rate), 512);
        assert_eq!(p.filterbank_frames(), 288);
        assert_eq!(p.lookahead_frames(), 64);
        assert_eq!(p.latency_frames(), 640);
        assert_eq!(p.unit_latency_frames(), 1152);
        assert!(Unit::init_error(&p).is_none());
    }

    #[test]
    fn other_native_rate_families_keep_their_geometry() {
        let mut p = params();
        p.filterbank_latency_ms = 10.0 / 3.0;
        p.speaker_response_lookahead_ms = 2.0 / 3.0;

        p.sample_rate = 32_000;
        assert_eq!(controller_frames(p.sample_rate), 192);
        assert_eq!((p.filterbank_frames(), p.lookahead_frames(), p.latency_frames()), (96, 24, 216));
        assert!(Unit::init_error(&p).is_none());

        p.sample_rate = 176_400;
        assert_eq!(controller_frames(p.sample_rate), 512);
        assert_eq!((p.filterbank_frames(), p.lookahead_frames(), p.latency_frames()), (576, 128, 1280));

        p.sample_rate = 192_000;
        assert_eq!(controller_frames(p.sample_rate), 512);
        assert_eq!((p.filterbank_frames(), p.lookahead_frames(), p.latency_frames()), (640, 128, 1408));
    }

    /// A non-finite state latches 20 dB until reset.
    #[test]
    fn a_non_finite_model_state_latches_the_failsafe_until_reset() {
        let poisons: [fn(&mut Run); 3] =
            [|r| r.ch[0].th_mg = f32::NAN, |r| r.ch[1].pbar[2] = f64::INFINITY, |r| r.ch[0].slow.g = f32::NAN];
        for poison in poisons {
            let mut u = Unit::new(params());
            let (o, h) = run(&mut u, 0.01, 2048);
            assert_eq!((o[2047], h), (0.01, Health::OK));
            poison(u.run.as_mut().unwrap());
            let (_, h) = run(&mut u, 0.01, 512);
            assert!(h.0 & Health::MODEL_FAULT != 0 && h.is_failsafe());
            for _ in 0..4 {
                let (o, h) = run(&mut u, 1.0, 300);
                assert!(h.0 & Health::MODEL_FAULT != 0);
                assert!(o.iter().all(|&v| (v - FAILSAFE_GAIN).abs() < 1e-7));
            }
            let mut t = Telemetry::new();
            u.telemetry(&mut t);
            assert!(t.health.0 & Health::MODEL_FAULT != 0 && t.channels[0].gain == FAILSAFE_GAIN);
            let mut rec = HandOff::EMPTY;
            assert!(!u.save_state(&mut rec));
            u.reset();
            let (o, h) = run(&mut u, 0.01, 2048);
            assert_eq!((o[2047], h), (0.01, Health::OK));
        }
    }

    #[test]
    fn slow_recovery_follows_the_solved_ceiling_request() {
        let mut f = SlowGain::unity(256);
        f.set(0.4);
        let step = 0.125;
        let ceiling = 0.6;
        let lambda = step;
        let mut got = f.released_toward(ceiling);
        assert_eq!(got.g, 0.4);
        got.sample(lambda);
        assert_eq!(got.g, 0.425);

        // A lower solve is an attack request, not a provisional release.
        let mut lower = f.released_toward(0.3);
        lower.sample(lambda);
        assert_eq!(lower.g, f.g);
    }

    #[test]
    fn thermal_substeps_use_the_vdsp_sum_tree() {
        let x: [f32; 32] = core::array::from_fn(|i| (i + 1) as f32 * 0.1);
        assert_eq!(vdsp_sve_slice(&x).to_bits(), 0x4253_3334);
    }

    #[test]
    fn runtime_ceiling_parameters_move_the_window_without_moving_latency() {
        let mut no_lookahead = Unit::new(params());
        assert!(no_lookahead.set_parameter(ids::controller(ids::C_LOOKAHEAD), 0.0));
        let r = no_lookahead.run.as_ref().unwrap();
        assert_eq!((r.latency, r.ceiling_shift), (512, -64));

        let mut long_attack = Unit::new(params());
        assert!(long_attack.set_parameter(ids::controller(ids::C_ATTACK), 50.0));
        let r = long_attack.run.as_ref().unwrap();
        assert_eq!((r.latency, r.ceiling_shift), (512, 0));
    }

    #[test]
    fn coil_telemetry_keeps_the_initial_ambient_reference() {
        let mut u = Unit::new(params());
        assert!(u.set_parameter(ids::thermal(0, ids::T_AMBIENT), 30.0));
        run(&mut u, 0.2, 2048);
        let mut t = Telemetry::new();
        u.telemetry(&mut t);
        let c = t.channels[0];
        assert!((c.coil_temp_c - c.control_temp_c - 10.0).abs() < 1e-4);
        assert!(c.magnet_temp_c >= 30.0 && c.magnet_temp_c < c.control_temp_c);
    }

    #[test]
    fn displacement_fixed_term_is_the_truncated_protected_output_carry() {
        let mut p = params();
        p.control_displacement = 1;
        let mut u = Unit::new(p);
        run(&mut u, 1.0, CONTROLLER_FRAMES);

        let r = u.run.as_ref().unwrap();
        let c = &r.ch[0];
        let q = motion(
            p.ch[0].disp_rdc,
            p.ch[0].disp_bl,
            p.ch[0].disp_mms_kg,
            p.ch[0].disp_rms,
            p.ch[0].disp_kms,
            p.sample_rate as f64,
            false,
        );
        let mut replay = Biquad32::from(&q);
        for &y in &r.yout[0] {
            replay.step(p.ch[0].volts_full_scale * y);
        }
        assert_eq!(c.dcar_m.x.map(f32::to_bits), replay.x.map(f32::to_bits));
        assert_eq!(c.dcar_m.y.map(f32::to_bits), replay.y.map(f32::to_bits));

        let mut want = vec![0.0; c.rd.len()];
        c.dcar_m.carry(&mut want, r.fb);
        assert!(want[..r.fb].iter().any(|&v| v != 0.0));
        run(&mut u, 1.0, CONTROLLER_FRAMES);
        let r = u.run.as_ref().unwrap();
        assert!(r.ch[0].disp_bound_ready);
        assert_eq!(
            r.ch[0].rd.iter().map(|v| v.to_bits()).collect::<Vec<_>>(),
            want.iter().map(|v| v.to_bits()).collect::<Vec<_>>()
        );
        assert!(r.ch[0].rd[r.fb..].iter().all(|&v| v == 0.0));
    }

    #[test]
    fn waterfill_levels_the_active_peaks() {
        let all = [true; BANDS];
        // no attenuation when the sum fits
        assert_eq!(waterfill(&[0.1, 0.1, 0.1, 0.1, 0.1], &all, 0.6, 0.1), [1.0; BANDS]);
        // two equal bands over the limit: each halves
        let g = waterfill(&[0.0, 0.5, 0.5, 0.0, 0.0], &all, 0.5, 0.0);
        assert!((g[1] - 0.5).abs() < 1e-12 && (g[2] - 0.5).abs() < 1e-12 && g[0] == 1.0);
        // a small band stays whole, the large one takes the rest
        let g = waterfill(&[0.1, 0.9, 0.0, 0.0, 0.0], &all, 0.5, 0.0);
        assert_eq!(g[0], 1.0);
        assert!((g[1] - 0.4 / 0.9).abs() < 1e-12);
        // inactive bands are not counted and keep unity
        let mut act = all;
        act[1] = false;
        let g = waterfill(&[0.3, 0.9, 0.3, 0.0, 0.0], &act, 0.4, 0.0);
        assert_eq!(g[1], 1.0);
        assert!((g[0] - 0.2 / 0.3).abs() < 1e-12 && (g[2] - 0.2 / 0.3).abs() < 1e-12);
        // the floor
        let g = waterfill(&[0.0, 10.0, 0.0, 0.0, 0.0], &all, 0.1, 0.1);
        assert_eq!(g[1], 0.1);
    }

    #[test]
    fn fast_axis_verification_recovers_when_sixteen_passes_exhaust() {
        let mut p = params();
        p.control_displacement = 1;
        p.control_velocity = 1;
        let mut u = Unit::new(p);
        let r = u.run.as_mut().unwrap();
        let od = r.od;
        let c = &mut r.ch[0];
        c.disp_limit = 0.002;
        c.disp_bound_old = 0.002;
        c.disp_bound_new = 0.002;
        c.vel_active = (1, 4);
        c.vel_floor = 0.25;
        c.rd.fill(0.0);
        c.vcar.fill(0.0);
        for b in &mut c.db {
            b.fill(0.0);
        }
        for b in &mut c.vb {
            b.fill(0.0);
        }
        // Cancelling pair across displacement and velocity: 16 alternating
        // passes stall far above disp_limit = 0.002 while [1.0, 0.25, 0.25, ...]
        // or [0.25; 5] is feasible and respects vel_floor = 0.25.
        c.db[0].fill(2.0);
        c.db[1].fill(-1.996);
        c.vb[0].fill(-1.996);
        c.vb[1].fill(2.0);

        let vlim_g = 0.002f32;
        let sg = 1.0f32;
        let vfloor = c.vel_floor as f32 / sg;
        let mut raw_16 = [1.0f32; BANDS];
        for _ in 0..16 {
            raw_16 = velocity_band_gains_window(
                &c.db,
                &c.rd,
                0,
                c.disp_bound_old,
                c.disp_bound_new,
                od,
                0.0,
                sg,
                (0, BANDS),
                raw_16,
            );
            raw_16 = velocity_band_gains(&c.vb, &c.vcar, 0, vlim_g, sg, c.vel_active, raw_16, vfloor);
        }
        assert!(
            modeled_velocity_peak(&c.db, &c.rd, 0, sg, &raw_16) > c.disp_limit as f32,
            "expected 16 passes alone to remain over disp_limit"
        );

        let (got, used_fallback) = enforce_fast_axes(
            c,
            true,
            true,
            false,
            od,
            0,
            sg,
            vlim_g,
            &|req, _, apply_floor| {
                velocity_band_gains(
                    &c.vb,
                    &c.vcar,
                    0,
                    vlim_g,
                    sg,
                    c.vel_active,
                    req,
                    if apply_floor { vfloor } else { 0.0 },
                )
            },
            [1.0; BANDS],
        );
        assert!(used_fallback, "expected fallback entry after 16 passes exhausted");
        assert!(modeled_velocity_peak(&c.db, &c.rd, 0, sg, &got) <= c.disp_limit as f32, "{got:?}");
        assert!(modeled_velocity_peak(&c.vb, &c.vcar, 0, sg, &got) <= vlim_g, "{got:?}");
        assert!(got[1] >= vfloor, "expected band 1 >= {vfloor}, got {got:?}");
    }

    #[test]
    fn fast_axis_fallback_preserves_feasible_velocity_floor_on_coupled_disp_and_peak() {
        let mut p = params();
        p.control_sample_peak = 1;
        p.control_displacement = 1;
        p.control_velocity = 1;
        let mut u = Unit::new(p);
        let r = u.run.as_mut().unwrap();
        let od = r.od;
        let c = &mut r.ch[0];
        c.disp_limit = 0.0012;
        c.disp_bound_old = 0.0012;
        c.disp_bound_new = 0.0012;
        c.amp_limit = 0.0012;
        c.vel_active = (1, 4);
        c.vel_floor = 0.5;
        c.rd.fill(0.0);
        c.vcar.fill(0.0);
        for b in &mut c.db {
            b.fill(0.0);
        }
        for b in &mut c.vb {
            b.fill(0.0);
        }
        for b in &mut c.peak_ab {
            b.fill(0.0);
        }
        // Coupled displacement (2a - 1.9b) and sample peak (-1.996a + 1.9b) on
        // active velocity bands 1 and 2 with limits 0.0012 and floor 0.5:
        // (0.5, 0.52579) satisfies both limits, whereas unconstrained cuts
        // from floor_req = (0.5, 0.5) drive `a` down to ~0.4756.
        c.db[1].fill(2.0);
        c.db[2].fill(-1.9);
        c.peak_ab[1].fill(-1.996);
        c.peak_ab[2].fill(1.9);

        let vlim_g = 0.5f32;
        let sg = 1.0f32;
        let vfloor = c.vel_floor as f32 / sg;
        let (got, used_fallback) = enforce_fast_axes(
            c,
            true,
            true,
            true,
            od,
            0,
            sg,
            vlim_g,
            &|req, _, apply_floor| {
                velocity_band_gains(
                    &c.vb,
                    &c.vcar,
                    0,
                    vlim_g,
                    sg,
                    c.vel_active,
                    req,
                    if apply_floor { vfloor } else { 0.0 },
                )
            },
            [1.0; BANDS],
        );
        assert!(used_fallback, "expected fallback entry after 16 passes exhausted");
        assert!(modeled_velocity_peak(&c.db, &c.rd, 0, sg, &got) <= c.disp_limit as f32, "{got:?}");
        assert!(modeled_velocity_peak(&c.peak_ab, &[], 0, sg, &got) <= c.amp_limit as f32, "{got:?}");
        assert!(got[1] >= vfloor && got[2] >= vfloor, "expected active gains >= {vfloor}, got {got:?}");

        // Thin-sliver feasible region at floor = 0.5999999:
        // (0.5999999, 0.6309473) preserves the floor and yields ~0.00119996
        // on both axes, within the 0.0012 limits.
        let sliver_floor = 0.5999999f64;
        c.vel_floor = sliver_floor;
        let sliver_vfloor = sliver_floor as f32 / sg;
        let (got_sliver, used_sliver) = enforce_fast_axes(
            c,
            true,
            true,
            true,
            od,
            0,
            sg,
            vlim_g,
            &|req, _, apply_floor| {
                velocity_band_gains(
                    &c.vb,
                    &c.vcar,
                    0,
                    vlim_g,
                    sg,
                    c.vel_active,
                    req,
                    if apply_floor { sliver_vfloor } else { 0.0 },
                )
            },
            [1.0; BANDS],
        );
        assert!(used_sliver, "expected fallback entry on thin-sliver disp/peak fixture");
        assert!(modeled_velocity_peak(&c.db, &c.rd, 0, sg, &got_sliver) <= c.disp_limit as f32, "{got_sliver:?}");
        assert!(modeled_velocity_peak(&c.peak_ab, &[], 0, sg, &got_sliver) <= c.amp_limit as f32, "{got_sliver:?}");
        assert!(
            got_sliver[1] >= sliver_vfloor && got_sliver[2] >= sliver_vfloor,
            "expected floor-preserving active gains >= {sliver_vfloor}, got {got_sliver:?}"
        );

        // Exact-f64 infeasible / f32-feasible rounding boundary at floor = 0.6
        // with displacement limit 0.0012013912 and peak limit 0.0011985302:
        // (0.6, 0.6309467) and (0.60000235, 0.63094914) pass both f32 checks.
        c.disp_limit = 0.0012013912;
        c.disp_bound_old = 0.0012013912;
        c.disp_bound_new = 0.0012013912;
        c.amp_limit = 0.0011985302;
        c.vel_floor = 0.6;
        let round_vfloor = c.vel_floor as f32 / sg;
        let (got_round, used_round) = enforce_fast_axes(
            c,
            true,
            true,
            true,
            od,
            0,
            sg,
            vlim_g,
            &|req, _, apply_floor| {
                velocity_band_gains(
                    &c.vb,
                    &c.vcar,
                    0,
                    vlim_g,
                    sg,
                    c.vel_active,
                    req,
                    if apply_floor { round_vfloor } else { 0.0 },
                )
            },
            [1.0; BANDS],
        );
        assert!(used_round, "expected fallback entry on f32-rounding disp/peak fixture");
        assert!(modeled_velocity_peak(&c.db, &c.rd, 0, sg, &got_round) <= c.disp_limit as f32, "{got_round:?}");
        assert!(modeled_velocity_peak(&c.peak_ab, &[], 0, sg, &got_round) <= c.amp_limit as f32, "{got_round:?}");
        assert!(
            got_round[1] >= round_vfloor && got_round[2] >= round_vfloor,
            "expected floor-preserving active gains >= {round_vfloor}, got {got_round:?}"
        );
    }

    #[test]
    fn fast_axis_fallback_enforces_limits_when_box_search_undecided() {
        let mut p = params();
        p.control_sample_peak = 1;
        p.control_displacement = 1;
        p.control_velocity = 1;
        let mut u = Unit::new(p);
        let r = u.run.as_mut().unwrap();
        let od = r.od;
        let c = &mut r.ch[0];
        // Lowering only amp_limit from 0.0011985302 to 0.00119849 at floor = 0.6
        // leaves the relaxed LP feasible in f64 (so box search returns
        // BoxSearch::Undecided) while no f32 point in [0.6, 1.0]^2 is feasible;
        // fallback must still enforce displacement and sample peak rather than
        // returning an unverified floor_req.
        c.disp_limit = 0.0012013912;
        c.disp_bound_old = 0.0012013912;
        c.disp_bound_new = 0.0012013912;
        c.amp_limit = 0.00119849;
        c.vel_active = (1, 4);
        c.vel_floor = 0.6;
        c.rd.fill(0.0);
        c.vcar.fill(0.0);
        for b in &mut c.db {
            b.fill(0.0);
        }
        for b in &mut c.vb {
            b.fill(0.0);
        }
        for b in &mut c.peak_ab {
            b.fill(0.0);
        }
        c.db[1].fill(2.0);
        c.db[2].fill(-1.9);
        c.peak_ab[1].fill(-1.996);
        c.peak_ab[2].fill(1.9);

        let vlim_g = 0.5f32;
        let sg = 1.0f32;
        let vfloor = c.vel_floor as f32 / sg;
        let (got, used_fallback) = enforce_fast_axes(
            c,
            true,
            true,
            true,
            od,
            0,
            sg,
            vlim_g,
            &|req, _, apply_floor| {
                velocity_band_gains(
                    &c.vb,
                    &c.vcar,
                    0,
                    vlim_g,
                    sg,
                    c.vel_active,
                    req,
                    if apply_floor { vfloor } else { 0.0 },
                )
            },
            [1.0; BANDS],
        );
        assert!(used_fallback, "expected fallback entry when BoxSearch::Undecided");
        assert!(modeled_velocity_peak(&c.db, &c.rd, 0, sg, &got) <= c.disp_limit as f32, "{got:?}");
        assert!(modeled_velocity_peak(&c.peak_ab, &[], 0, sg, &got) <= c.amp_limit as f32, "{got:?}");
        assert!(got[1] > 0.0 && got[2] > 0.0 && got[1] < vfloor, "{got:?}");
    }

    #[test]
    fn fast_axis_fallback_triggers_when_unfloored_solver_stalls_over_vlim() {
        let mut p = params();
        p.control_sample_peak = 0;
        p.control_displacement = 0;
        p.control_velocity = 1;
        let mut u = Unit::new(p);
        let r = u.run.as_mut().unwrap();
        let od = r.od;
        let c = &mut r.ch[0];
        c.vel_active = (1, 4);
        c.vcar.fill(0.0);
        for b in &mut c.vb {
            b.fill(0.0);
        }
        // `2.0 - 1.5 = 0.5 > 0.49999997`, where `0.49999997 - (-1.5)` rounds to
        // `2.0` in binary32 so `velocity_band_gains` stalls at `[1.0; 5]`, even
        // unfloored, whereas stepping band 1 down by 1 ULP gives `0.49999988`.
        c.vb[1].fill(2.0);
        c.vb[2].fill(-1.5);

        let vlim_g = f32::from_bits(0.5f32.to_bits() - 1); // 0.49999997
        assert_eq!(vlim_g, 0.499_999_97);
        let sg = 1.0f32;
        assert_eq!(velocity_band_gains(&c.vb, &c.vcar, 0, vlim_g, sg, c.vel_active, [1.0; BANDS], 0.0), [1.0; BANDS]);

        for vel_floor in [0.5f64, 1.0f64] {
            c.vel_floor = vel_floor;
            let vfloor = vel_floor as f32 / sg;
            let (got, used_fallback) = enforce_fast_axes(
                c,
                false,
                true,
                false,
                od,
                0,
                sg,
                vlim_g,
                &|req, _, apply_floor| {
                    velocity_band_gains(
                        &c.vb,
                        &c.vcar,
                        0,
                        vlim_g,
                        sg,
                        c.vel_active,
                        req,
                        if apply_floor { vfloor } else { 0.0 },
                    )
                },
                [1.0; BANDS],
            );
            assert!(used_fallback, "expected fallback entry for vel_floor={vel_floor}");
            let peak = modeled_velocity_peak(&c.vb, &c.vcar, 0, sg, &got);
            assert!(peak <= vlim_g, "vel_floor={vel_floor}: peak {peak:.9} > {vlim_g:.9}, got {got:?}");
        }

        // An over-limit velocity violation solely in an ignored band (`band 0`)
        // cannot be reduced by `c.vel_active = (1, 4)` and must not trigger
        // fallback or attenuate the ignored band.
        for b in &mut c.vb {
            b.fill(0.0);
        }
        c.vb[0].fill(1.0);
        c.vel_floor = 0.5;
        let (got_ignored, used_ignored) = enforce_fast_axes(
            c,
            false,
            true,
            false,
            od,
            0,
            sg,
            0.5,
            &|req, _, apply_floor| {
                velocity_band_gains(&c.vb, &c.vcar, 0, 0.5, sg, c.vel_active, req, if apply_floor { 0.5 } else { 0.0 })
            },
            [1.0; BANDS],
        );
        assert!(!used_ignored, "ignored-band-only violation must not enter fallback");
        assert_eq!(got_ignored, [1.0; BANDS]);

        // Carry-only peak at sample 0 with floor 0.5 and vlim 1.0: the unfloored
        // retry must cut only band 1 on reducible sample 1 (`[0, 4, 0]` -> 0.25)
        // and preserve unrelated band 2 (`[0, 0, 0.5]` -> 1.0).
        c.vel_active = (1, 3);
        c.vcar.fill(0.0);
        c.vcar[0] = 3.0;
        for b in &mut c.vb {
            b.fill(0.0);
        }
        c.vb[1][1] = 4.0;
        c.vb[2][2] = 0.5;
        c.vel_floor = 0.5;
        let (got_carry, used_carry) = enforce_fast_axes(
            c,
            false,
            true,
            false,
            od,
            0,
            sg,
            1.0,
            &|req, _, apply_floor| {
                velocity_band_gains(&c.vb, &c.vcar, 0, 1.0, sg, c.vel_active, req, if apply_floor { 0.5 } else { 0.0 })
            },
            [1.0; BANDS],
        );
        assert!(used_carry, "expected unfloored fallback when floor 0.5 leaves sample 1 at 2.0 > 1.0");
        assert_eq!(got_carry[1], 0.25, "{got_carry:?}");
        assert_eq!(got_carry[2], 1.0, "{got_carry:?}");
    }

    #[test]
    fn fast_axis_fallback_rejects_avoidable_cancellation_overshoot() {
        let mut p = params();
        p.control_sample_peak = 0;
        p.control_displacement = 0;
        p.control_velocity = 1;
        let mut u = Unit::new(p);
        let r = u.run.as_mut().unwrap();
        let od = r.od;
        let c = &mut r.ch[0];
        let sg = 1.0f32;
        let vlim_g = 1.0f32;

        // Samples `2a + 2b` (sample 0) and `-2 + 2a` (sample 1), limit 1.0:
        // unfloored water-fill returns `[0.25, 0.25]` giving `-1.5` on sample 1,
        // whereas `[0.5, 0.0]` satisfies both samples (`1.0` and `-1.0`).
        for vel_floor in [0.5f64, 0.1f64, 0.0f64] {
            c.vel_active = (1, 3);
            c.vcar.fill(0.0);
            c.vcar[1] = -2.0;
            for b in &mut c.vb {
                b.fill(0.0);
            }
            c.vb[1][0] = 2.0;
            c.vb[2][0] = 2.0;
            c.vb[1][1] = 2.0;
            c.vel_floor = vel_floor;
            let vfloor = vel_floor as f32 / sg;
            let (got, used_fallback) = enforce_fast_axes(
                c,
                false,
                true,
                false,
                od,
                0,
                sg,
                vlim_g,
                &|req, _, apply_floor| {
                    velocity_band_gains(
                        &c.vb,
                        &c.vcar,
                        0,
                        vlim_g,
                        sg,
                        c.vel_active,
                        req,
                        if apply_floor { vfloor } else { 0.0 },
                    )
                },
                [1.0; BANDS],
            );
            assert!(used_fallback, "vel_floor={vel_floor}: expected fallback entry");
            assert!(
                modeled_velocity_peak(&c.vb, &c.vcar, 0, sg, &got) <= vlim_g,
                "vel_floor={vel_floor}: avoidable overshoot in {got:?}"
            );
            assert_eq!(got[1], 0.5, "vel_floor={vel_floor}: {got:?}");
            assert!(got[2] <= 1e-7, "vel_floor={vel_floor}: {got:?}");
        }

        // Same cancellation combined with an unavoidable carry-only peak (`3.0`
        // at sample 0): sample 1 (`2a + 2b`) and sample 2 (`-2 + 2a`) must still
        // resolve to `[0.5, 0.0]` rather than leaving `-1.5` at sample 2 across
        // all velocity floors (`0.5`, `0.1`, `0.0`).
        for vel_floor in [0.5f64, 0.1f64, 0.0f64] {
            c.vel_active = (1, 3);
            c.vcar.fill(0.0);
            c.vcar[0] = 3.0;
            c.vcar[2] = -2.0;
            for b in &mut c.vb {
                b.fill(0.0);
            }
            c.vb[1][1] = 2.0;
            c.vb[2][1] = 2.0;
            c.vb[1][2] = 2.0;
            c.vel_floor = vel_floor;
            let vfloor = vel_floor as f32 / sg;
            let (got_comb, used_comb) = enforce_fast_axes(
                c,
                false,
                true,
                false,
                od,
                0,
                sg,
                vlim_g,
                &|req, _, apply_floor| {
                    velocity_band_gains(
                        &c.vb,
                        &c.vcar,
                        0,
                        vlim_g,
                        sg,
                        c.vel_active,
                        req,
                        if apply_floor { vfloor } else { 0.0 },
                    )
                },
                [1.0; BANDS],
            );
            assert!(used_comb, "vel_floor={vel_floor}: expected fallback entry");
            assert!((2.0 * got_comb[1] + 2.0 * got_comb[2]).abs() <= vlim_g, "vel_floor={vel_floor}: {got_comb:?}");
            assert!((-2.0 + 2.0 * got_comb[1]).abs() <= vlim_g, "vel_floor={vel_floor}: {got_comb:?}");
            assert_eq!(got_comb[1], 0.5, "vel_floor={vel_floor}: {got_comb:?}");
            assert!(got_comb[2] <= 1e-7, "vel_floor={vel_floor}: {got_comb:?}");
        }

        // Peak limiting cutting velocity-ignored band `i = band 3` (`4i <= 1`
        // -> `i = 0.25`) turns `-1.5 - 2i + 2a` into `-2.0 + 2a`, so
        // `vel_sample_avoidable` must evaluate ignored bands at the candidate
        // point rather than freezing `req_in[3] = 1.0`.
        for vel_floor in [0.5f64, 0.1f64, 0.0f64] {
            c.vel_active = (1, 3);
            c.amp_limit = 1.0;
            c.vcar.fill(0.0);
            c.vcar[1] = -1.5;
            for b in &mut c.vb {
                b.fill(0.0);
            }
            for b in &mut c.peak_ab {
                b.fill(0.0);
            }
            c.vb[1][0] = 2.0;
            c.vb[2][0] = 2.0;
            c.vb[1][1] = 2.0;
            c.vb[3][1] = -2.0;
            c.peak_ab[3][0] = 4.0;
            c.vel_floor = vel_floor;
            let vfloor = vel_floor as f32 / sg;
            let (got_peak, used_peak) = enforce_fast_axes(
                c,
                false,
                true,
                true,
                od,
                0,
                sg,
                vlim_g,
                &|req, _, apply_floor| {
                    velocity_band_gains(
                        &c.vb,
                        &c.vcar,
                        0,
                        vlim_g,
                        sg,
                        c.vel_active,
                        req,
                        if apply_floor { vfloor } else { 0.0 },
                    )
                },
                [1.0; BANDS],
            );
            assert!(used_peak, "vel_floor={vel_floor}: expected fallback entry");
            assert!(
                modeled_velocity_peak(&c.vb, &c.vcar, 0, sg, &got_peak) <= vlim_g,
                "vel_floor={vel_floor}: avoidable overshoot in {got_peak:?}"
            );
            assert!(
                modeled_velocity_peak(&c.peak_ab, &[], 0, sg, &got_peak) <= c.amp_limit as f32,
                "vel_floor={vel_floor}: peak overshoot in {got_peak:?}"
            );
            assert_eq!(got_peak[1], 0.5, "vel_floor={vel_floor}: {got_peak:?}");
            assert!(got_peak[2] <= 1e-7, "vel_floor={vel_floor}: {got_peak:?}");
            assert_eq!(got_peak[3], 0.25, "vel_floor={vel_floor}: {got_peak:?}");
        }
    }

    #[test]
    fn fast_axis_probe_covers_coupled_rounding_and_stall_fixtures() {
        let probe_params = |axes: [bool; 5]| -> Params {
            let mut p = params();
            let [a, b, c, d, e] = axes.map(u32::from);
            (
                p.control_sample_peak,
                p.control_displacement,
                p.control_velocity,
                p.control_power,
                p.control_temperature,
            ) = (a, b, c, d, e);
            for ch in &mut p.ch[..2] {
                ch.velocity_ignore_low_band = 1;
                ch.velocity_ignore_high_band = 1;
            }
            p
        };

        // 1) Coupled displacement (2a - 1.9b) and sample peak (-1.996a + 1.9b) on
        // active velocity bands 1 and 2 with floor 0.5 and limits 0.0012:
        // (0.5, 0.52579) is feasible, so fallback must preserve >= 0.5.
        let mut probe = Unit::new(probe_params([true, true, true, false, true]));
        let (got_coupled, used_coupled) = probe.fast_axis_probe(
            0,
            [0.0, 2.0, -1.9, 0.0, 0.0],
            [0.0; BANDS],
            [0.0, -1.996, 1.9, 0.0, 0.0],
            0.0012,
            0.5,
            0.0012,
            0.5,
        );
        assert!(used_coupled, "expected fallback entry on coupled disp/peak fixture");
        assert_eq!(probe.fast_axis_fallback_count(0), 1);
        assert!((2.0 * got_coupled[1] - 1.9 * got_coupled[2]).abs() <= 0.0012, "{got_coupled:?}");
        assert!((-1.996 * got_coupled[1] + 1.9 * got_coupled[2]).abs() <= 0.0012, "{got_coupled:?}");
        assert!(
            got_coupled[1] >= 0.5 && got_coupled[2] >= 0.5,
            "expected floor-preserving active gains >= 0.5, got {got_coupled:?}"
        );

        // 1b) Thin-sliver feasible region on the same coupled fixture with
        // floor = 0.5999999: (0.5999999, 0.6309473) preserves the floor and stays
        // within the 0.0012 limits.
        let sliver_floor = 0.5999999;
        let (got_sliver, used_sliver) = probe.fast_axis_probe(
            0,
            [0.0, 2.0, -1.9, 0.0, 0.0],
            [0.0; BANDS],
            [0.0, -1.996, 1.9, 0.0, 0.0],
            0.0012,
            0.5,
            0.0012,
            sliver_floor,
        );
        assert!(used_sliver, "expected fallback entry on thin-sliver coupled disp/peak fixture");
        assert_eq!(probe.fast_axis_fallback_count(0), 2);
        assert!((2.0 * got_sliver[1] - 1.9 * got_sliver[2]).abs() <= 0.0012, "{got_sliver:?}");
        assert!((-1.996 * got_sliver[1] + 1.9 * got_sliver[2]).abs() <= 0.0012, "{got_sliver:?}");
        assert!(
            got_sliver[1] >= sliver_floor as f32 && got_sliver[2] >= sliver_floor as f32,
            "expected floor-preserving active gains >= {sliver_floor}, got {got_sliver:?}"
        );

        // 1c) Exact-f64 infeasible / f32-feasible rounding boundary on the same
        // coupled fixture: floor = 0.6 with limits (0.0012013912, 0.0011985302).
        let (got_round, used_round) = probe.fast_axis_probe(
            0,
            [0.0, 2.0, -1.9, 0.0, 0.0],
            [0.0; BANDS],
            [0.0, -1.996, 1.9, 0.0, 0.0],
            0.0012013912,
            0.5,
            0.0011985302,
            0.6,
        );
        assert!(used_round, "expected fallback entry on f32-rounding coupled disp/peak fixture");
        assert_eq!(probe.fast_axis_fallback_count(0), 3);
        assert!((2.0 * got_round[1] - 1.9 * got_round[2]).abs() <= 0.0012013912, "{got_round:?}");
        assert!((-1.996 * got_round[1] + 1.9 * got_round[2]).abs() <= 0.0011985302, "{got_round:?}");
        assert!(
            got_round[1] >= 0.6 && got_round[2] >= 0.6,
            "expected floor-preserving active gains >= 0.6, got {got_round:?}"
        );

        // 1d) Lowering only the peak limit to 0.00119849 at floor = 0.6 makes the
        // relaxed LP feasible in f64 (BoxSearch::Undecided) while [0.6, 1.0]^2 is
        // f32-infeasible; fallback must cut below floor rather than returning an
        // unverified floor_req that violates displacement and sample peak.
        let (got_undecided, used_undecided) = probe.fast_axis_probe(
            0,
            [0.0, 2.0, -1.9, 0.0, 0.0],
            [0.0; BANDS],
            [0.0, -1.996, 1.9, 0.0, 0.0],
            0.0012013912,
            0.5,
            0.00119849,
            0.6,
        );
        assert!(used_undecided, "expected fallback entry when BoxSearch::Undecided");
        assert_eq!(probe.fast_axis_fallback_count(0), 4);
        assert!((2.0 * got_undecided[1] - 1.9 * got_undecided[2]).abs() <= 0.0012013912, "{got_undecided:?}");
        assert!((-1.996 * got_undecided[1] + 1.9 * got_undecided[2]).abs() <= 0.00119849, "{got_undecided:?}");
        assert!(got_undecided[1] > 0.0 && got_undecided[2] > 0.0 && got_undecided[1] < 0.6, "{got_undecided:?}");

        // 2) Coupled displacement (2a - 1.996b) and velocity (-1.996a + 2b) with
        // floor 0.25 on active band 1 and limits 0.002.
        let (got_vel, used_vel) = probe.fast_axis_probe(
            0,
            [2.0, -1.996, 0.0, 0.0, 0.0],
            [-1.996, 2.0, 0.0, 0.0, 0.0],
            [0.0; BANDS],
            0.002,
            0.002,
            1.0,
            0.25,
        );
        assert!(used_vel, "expected fallback entry on coupled disp/vel fixture");
        assert_eq!(probe.fast_axis_fallback_count(0), 5);
        assert!((2.0 * got_vel[0] - 1.996 * got_vel[1]).abs() <= 0.002, "{got_vel:?}");
        assert!((-1.996 * got_vel[0] + 2.0 * got_vel[1]).abs() <= 0.002, "{got_vel:?}");
        assert!(got_vel[1] >= 0.25, "expected active gain >= 0.25, got {got_vel:?}");

        // 3) Truly floor-infeasible coupled fixture (floor 0.7 > 0.6 max feasible `a`
        // for 2a - 1.9b <= 0.0012 and -1.996a + 1.9b <= 0.0012): below-floor cut
        // is permitted and still satisfies both limits.
        let (got_below, used_below) = probe.fast_axis_probe(
            0,
            [0.0, 2.0, -1.9, 0.0, 0.0],
            [0.0; BANDS],
            [0.0, -1.996, 1.9, 0.0, 0.0],
            0.0012,
            0.7,
            0.0012,
            0.7,
        );
        assert!(used_below, "expected fallback entry on below-floor coupled fixture");
        assert!((2.0 * got_below[1] - 1.9 * got_below[2]).abs() <= 0.0012, "{got_below:?}");
        assert!((-1.996 * got_below[1] + 1.9 * got_below[2]).abs() <= 0.0012, "{got_below:?}");
        assert!(got_below[1] < 0.7 && got_below[1] > 0.0, "{got_below:?}");

        // 4) Unfloored velocity solver 1-ULP stall: `2.0 - 1.5 = 0.5` against
        // `vlim = 0.49999997` stalls `velocity_band_gains` at `[1.0; 5]`; fallback
        // must still trigger based on modeled peak and cut to `<= vlim`.
        let vlim_stall = f32::from_bits(0.5f32.to_bits() - 1);
        let mut probe_vel = Unit::new(probe_params([false, false, true, false, true]));
        assert!(!probe_vel.is_failsafe());
        for (i, vel_floor) in [0.5f64, 1.0f64].into_iter().enumerate() {
            let (got_stall, used_stall) = probe_vel.fast_axis_probe(
                0,
                [0.0; BANDS],
                [0.0, 2.0, -1.5, 0.0, 0.0],
                [0.0; BANDS],
                1.0,
                vlim_stall,
                1.0,
                vel_floor,
            );
            assert!(used_stall, "expected fallback entry on unfloored velocity stall (vel_floor={vel_floor})");
            assert_eq!(probe_vel.fast_axis_fallback_count(0), (i + 1) as u64);
            let peak_stall = (2.0f32 * got_stall[1]) - (1.5f32 * got_stall[2]);
            assert!(peak_stall.abs() <= vlim_stall, "vel_floor={vel_floor}: peak {peak_stall:.9} > {vlim_stall:.9}");
        }

        // Invalid channel index must return safely without panicking.
        assert_eq!(
            probe.fast_axis_probe(99, [0.0; BANDS], [0.0; BANDS], [0.0; BANDS], 1.0, 1.0, 1.0, 0.5),
            ([0.0; BANDS], false)
        );
    }
}
