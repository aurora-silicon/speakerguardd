// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! The BuzzKill detector's quadrature matrix the installer extracts.
//!
//! macOS's BuzzKill unit filters its 12 kHz analysis stream through a
//! two-output matrix of second-order sections before the transform. Its
//! coefficients are a table inside the Mac's own AudioDSP component, so the
//! installer reads them from the user's macOS (`buzzkill_matrix.py`) into
//! the tuning bundle, as it does the lsm2 lattice, and this crate never
//! carries them. This module checks the bundle's copy with the installer's
//! structural rule and hands the voicing compiler the amplitude-record
//! cascade (the matrix's second output). A bundle without a valid matrix
//! compiles no Buzz box: the voicing reports it and the Mac stays on the
//! interim voicing.

use crate::error::{Error, Result};

/// The bundle file the installer writes.
pub const NAME: &str = "buzzkill-quadrature.bin";
/// The installer's record version and byte format.
pub const VERSION: u32 = 1;
pub const FORMAT: &str = "f32le-sos4-output-major";
/// Four second-order sections `[b0, b1, b2, a1, a2]`, output-major.
pub const SECTIONS: usize = 4;
pub const SIZE: usize = SECTIONS * 5 * 4;
/// Bounded peak magnitude of the amplitude-record cascade (`m[2]` then `m[3]`)
/// across the analysis band: refuses a zero/near-zero numerator that would
/// blind the detector as well as a corrupt runaway numerator.
const CASCADE_GAIN_MIN: f64 = 1.0e-3;
const CASCADE_GAIN_MAX: f64 = 1.0e3;
const GAIN_GRID_POINTS: usize = 64;

/// The matrix: output 0 sections 0 and 1, then output 1 sections 0 and 1.
pub type Matrix = [[f32; 5]; SECTIONS];

fn stable(s: &[f32; 5]) -> bool {
    sgv2_core::voicing::buzz::stable_section(s)
}

fn section(s: &[f32; 5]) -> sgv2_core::prestage::Section {
    sgv2_core::prestage::Section { b0: s[0] as f64, b1: s[1] as f64, b2: s[2] as f64, a1: s[3] as f64, a2: s[4] as f64 }
}

fn cascade_peak_gain(m: &Matrix) -> f64 {
    let s2 = section(&m[2]);
    let s3 = section(&m[3]);
    let mut peak = 0.0f64;
    for k in 0..=GAIN_GRID_POINTS {
        let f = 0.5 * (k as f64) / (GAIN_GRID_POINTS as f64);
        let gain = s2.magnitude(f, 1.0) * s3.magnitude(f, 1.0);
        if !gain.is_finite() {
            return f64::NAN;
        }
        peak = peak.max(gain);
    }
    peak
}

fn pattern(s: &[f32; 5], unit: bool, b0_is_a2: bool, b1_is_a1: bool) -> bool {
    let [b0, b1, b2, a1, a2] = *s;
    (b2 == 1.0) == unit && (b0 == a2) == b0_is_a2 && (b1 == a1) == b1_is_a1
}

/// The matrix in `bytes`, checked with the installer's structural rule: 80
/// little-endian binary32 words, every section finite and strictly stable,
/// and the four sections' equality pattern (see `buzzkill_matrix.py`).
pub fn parse(bytes: &[u8]) -> Result<Matrix> {
    if bytes.len() != SIZE {
        return Err(Error::format(NAME, format!("{} bytes, expected {SIZE}", bytes.len())));
    }
    let mut m = [[0.0f32; 5]; SECTIONS];
    for (k, word) in bytes.chunks_exact(4).enumerate() {
        m[k / 5][k % 5] = f32::from_le_bytes([word[0], word[1], word[2], word[3]]);
    }
    if !m.iter().all(stable) {
        return Err(Error::format(NAME, "a section is not finite and stable"));
    }
    let shaped = pattern(&m[0], true, true, false)
        && pattern(&m[1], true, true, true)
        && pattern(&m[2], true, false, true)
        && pattern(&m[3], false, false, false);
    if !shaped {
        return Err(Error::format(NAME, "the sections do not have the matrix's structure"));
    }
    let peak = cascade_peak_gain(&m);
    if !(CASCADE_GAIN_MIN..=CASCADE_GAIN_MAX).contains(&peak) {
        return Err(Error::format(
            NAME,
            format!(
                "amplitude-record cascade peak gain {peak:.3e} is outside [{CASCADE_GAIN_MIN:.0e}, {CASCADE_GAIN_MAX:.0e}]"
            ),
        ));
    }
    Ok(m)
}

/// Reads and checks a matrix file (extracted with `buzzkill_matrix.py
/// --out`) for a raw tuning tree, which has no installer record.
pub fn read(path: &std::path::Path) -> Result<Matrix> {
    let bytes = std::fs::read(path).map_err(|e| Error::format(NAME, format!("{}: {e}", path.display())))?;
    parse(&bytes)
}

/// The rig examples' override: `SGV2_BUZZKILL_MATRIX` names a matrix file
/// for raw tuning trees. The installed `aurora-speaker-tuning` binary does
/// not read it (it takes `--buzzkill-matrix` with `--tunings-root` only).
pub fn from_env() -> Result<Option<Matrix>> {
    match std::env::var_os("SGV2_BUZZKILL_MATRIX") {
        None => Ok(None),
        Some(path) => read(std::path::Path::new(&path)).map(Some),
    }
}

/// The amplitude-record cascade: the matrix's second output.
pub fn amplitude_cascade(m: &Matrix) -> [[f32; 5]; 2] {
    [m[2], m[3]]
}

#[cfg(test)]
mod tests {
    use super::*;

    // Synthetic sections with the structure only (not the unit's values).
    fn synthetic() -> Matrix {
        [
            [0.25, -0.5, 1.0, 0.1, 0.25],
            [0.3, -0.4, 1.0, -0.4, 0.3],
            [0.7, 0.2, 1.0, 0.2, -0.1],
            [1.1, -1.9, 0.9, -1.8, 0.81],
        ]
    }

    fn bytes(m: &Matrix) -> Vec<u8> {
        m.iter().flatten().flat_map(|v| v.to_le_bytes()).collect()
    }

    #[test]
    fn the_structural_rule_accepts_the_shape_and_returns_output_one() {
        let m = synthetic();
        let parsed = parse(&bytes(&m)).unwrap();
        assert_eq!(parsed, m);
        assert_eq!(amplitude_cascade(&parsed), [m[2], m[3]]);
    }

    #[test]
    fn anything_else_is_refused() {
        assert!(parse(&bytes(&synthetic())[..76]).is_err());
        let mut m = synthetic();
        m[1][0] = 0.31; // section 2 no longer an exact allpass
        assert!(parse(&bytes(&m)).is_err());
        let mut m = synthetic();
        m[3][4] = 1.2; // unstable
        assert!(parse(&bytes(&m)).is_err());
        let mut m = synthetic();
        m[0][2] = f32::NAN;
        assert!(parse(&bytes(&m)).is_err());
    }

    #[test]
    fn cascade_gain_bound_refuses_blind_and_runaway_numerators() {
        // An all-zero numerator on section 3 satisfies stability and the section
        // equality pattern, but would blind the detector completely.
        let mut zero = synthetic();
        zero[3][0] = 0.0;
        zero[3][1] = 0.0;
        zero[3][2] = 0.0;
        assert!(parse(&bytes(&zero)).is_err());

        // Near-zero numerator below the detector gain floor is also refused.
        let mut tiny = synthetic();
        tiny[3][0] = 1.0e-6;
        tiny[3][1] = 0.0;
        tiny[3][2] = 0.0;
        assert!(parse(&bytes(&tiny)).is_err());

        // Runaway numerator above the gain ceiling is refused.
        let mut huge = synthetic();
        huge[3][0] = 1.0e4;
        huge[3][1] = 0.0;
        huge[3][2] = 0.0;
        assert!(parse(&bytes(&huge)).is_err());
    }
}
