// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! Windows support for `speakerguardd` v2:
//! - [`page`]: shared-memory `EnginePage` and thermal hand-off `Slot`
//! - [`engine`]: real-time `sgv2-core` voicing + prestage + protection runtime
//! - [`ioctl`]: `AppleMcaAudio.sys` kernel interlock IOCTL ABI & Win32 client
//! - [`apo`]: Windows Audio Processing Object (sAPO) COM implementation

pub mod apo;
pub mod engine;
pub mod ioctl;
pub mod page;

#[cfg(test)]
mod tests {
    use super::*;
    use sgv2_core::blob::{build_for, machine_field, Pod};
    use sgv2_core::{atsp, Health, UnitKind};

    fn synthetic_atsp_blob(board: &str) -> Vec<u8> {
        // 100% synthetic test parameters (never Apple factory values).
        let slot_l = atsp::Slot {
            channel_mask: 1,
            gain_link: 1,
            amplifier_sensitivity: 9.0,
            rdc: 6.0,
            rth_vc: 32.0,
            tau_vc: 1.4,
            rth_mg: 42.0,
            tau_mg: 28.0,
            ambient: 40.0,
            temperature_limit: 110.0,
            attack_ms: 400.0,
            release_ms: 8000.0,
            hard_limit_headroom: 8.0,
        };
        let slot_r = atsp::Slot { channel_mask: 2, rdc: 6.2, ..slot_l };
        let params = atsp::Params {
            channels: 2,
            sample_rate: 48_000,
            block_frames: 0,
            bypass: 0,
            gain_link_all: 1,
            slot: [slot_l, slot_r, atsp::Slot::default()],
        };
        build_for(UnitKind::Atsp, 2, 0, 48_000, machine_field(board).unwrap(), 9_000, params.as_bytes())
    }

    #[test]
    fn engine_fails_closed_on_missing_corrupt_or_mismatched_blob() {
        let mut eng = engine::WindowsEngine::from_blob(None, Some("j313"), 2, 48_000);
        assert!(eng.is_failsafe());
        assert_eq!(eng.load_error(), Some(engine::LoadError::Missing));
        let input = [0.8f32; 512 * 2];
        let mut output = [0.0f32; 512 * 2];
        let h = eng.process_interleaved_f32(&input, &mut output, 512, None);
        assert_ne!(h.0 & Health::FAILSAFE, 0);
        assert!(output.iter().all(|&y| (y - 0.08).abs() < 1e-4));

        // Corrupt bytes -> FailSafe.
        let eng_bad = engine::WindowsEngine::from_blob(Some(b"NOT_A_BLOB"), Some("j313"), 2, 48_000);
        assert_eq!(eng_bad.load_error(), Some(engine::LoadError::Blob));

        // Wrong board -> FailSafe.
        let blob = synthetic_atsp_blob("j293");
        let eng_board = engine::WindowsEngine::from_blob(Some(&blob), Some("j313"), 2, 48_000);
        assert_eq!(eng_board.load_error(), Some(engine::LoadError::BoardMismatch));

        // Wrong sample rate -> FailSafe.
        let blob_j313 = synthetic_atsp_blob("j313");
        let eng_rate = engine::WindowsEngine::from_blob(Some(&blob_j313), Some("j313"), 2, 44_100);
        assert_eq!(eng_rate.load_error(), Some(engine::LoadError::Rate));
    }

    #[test]
    fn engine_protects_beats_page_and_restores_thermal_handoff() {
        let blob = synthetic_atsp_blob("j313");
        let page = page::EnginePage::new_in_memory();
        let mut eng = engine::WindowsEngine::from_blob(Some(&blob), Some("j313"), 2, 48_000);
        assert_eq!(eng.load_error(), None);
        assert!(!eng.is_failsafe());
        eng.attach_and_restore(&page);
        assert_eq!(page.header().magic.load(core::sync::atomic::Ordering::Acquire), page::MAGIC);
        assert_eq!(page.header().params_crc.load(core::sync::atomic::Ordering::Relaxed), eng.params_crc());

        // Drive hot signal for ~15 s to raise modelled coil temperature and engage attenuation.
        let input = [0.9f32; 480 * 2];
        let mut output = [0.0f32; 480 * 2];
        for _ in 0..1500 {
            let h = eng.process_interleaved_f32(&input, &mut output, 480, Some(&page));
            assert_eq!(h.0 & Health::FAILSAFE, 0);
            assert!(output.iter().all(|y| y.is_finite()));
        }
        assert!(page.header().seq.load(core::sync::atomic::Ordering::Acquire) >= 1500);
        assert!(page.header().frames.load(core::sync::atomic::Ordering::Relaxed) == 1500 * 480);

        let (saved, t_saved) = page.header().saved.read_raw().expect("saved handoff present");
        assert!(saved.node[0][0] > 10.0, "coil should be hot after 15s full drive: {:?}", saved.node[0]);

        // Simulate audiodg.exe restart: supervisor offers `saved` into `provided`.
        page.provide(&saved, t_saved, eng.params_crc());
        let mut eng2 = engine::WindowsEngine::from_blob(Some(&blob), Some("j313"), 2, 48_000);
        assert!(eng2.attach_and_restore(&page), "new engine must restore hot thermal state");
        let _ = eng2.process_interleaved_f32(&[0.0f32; 480 * 2], &mut output, 480, Some(&page));
        assert!(
            eng2.last_telemetry().channels[0].coil_temp_c > 50.0,
            "restored coil temp must remain hot, got {}",
            eng2.last_telemetry().channels[0].coil_temp_c
        );
    }

    #[test]
    fn atsp_provision_preserves_distinct_lr_slots() {
        let blob = synthetic_atsp_blob("j313");
        let prov = ioctl::build_atsp_provision_from_blob(&blob).expect("provision build");
        assert_eq!(prov.channels, 2);
        assert_eq!(prov.sample_rate, 48_000);
        assert_eq!(&prov.board[..4], b"j313");
        assert_eq!(prov.slots[0].vfs_mv, 9000);
        assert_eq!(prov.slots[0].rdc_mohm, 6000);
        assert_eq!(prov.slots[1].rdc_mohm, 6200);
        assert_eq!(prov.slots[0].temp_limit_mdeg, 110_000);
    }

    #[test]
    fn com_apo_lifecycle_and_realtime_process_work() {
        let dir = std::env::temp_dir().join(format!("sgv2-win-apo-test-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let params_path = dir.join("params.bin");
        let page_path = dir.join("engine.shm");
        std::fs::write(&params_path, synthetic_atsp_blob("j313")).unwrap();
        let _pg = page::EnginePage::create(&page_path).unwrap();

        let health = apo::self_test_apo(&params_path.to_string_lossy(), &page_path.to_string_lossy(), 480);
        assert_eq!(health & Health::FAILSAFE, 0, "APO self-test health={health:#x}");
        assert_eq!(apo::dll_can_unload_now(), apo::S_OK, "all COM refs must be released");
        let _ = std::fs::remove_dir_all(&dir);
    }
}
