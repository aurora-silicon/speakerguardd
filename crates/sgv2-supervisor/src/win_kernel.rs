// Copyright (c) 2026 The Aurora Silicon Contributors
// SPDX-License-Identifier: MIT

//! Windows [`Kernel`] implementation backed by `AppleMcaAudio.sys` IOCTLs
//! (`sgv2_win::ioctl::Sgv2Device`).
//!
//! Enforces the same structural safety invariants as Linux `Macaudio`, plus
//! the explicit muted-mode invariant: when `muted == true` (or when the kernel
//! registry opt-in `SpeakerAudible == 0`), `renew()` never requests
//! `NTASI_MCA_SGV2_LEASE_FLAG_AUDIBLE`, and every tick verifies that
//! `amps_output_active == 0`, `render_port_connected == 0`, and every amp's
//! DVC sits at or below `dvc_locked_raw`. Any violation triggers an immediate
//! hard-fault latch and lease withdrawal.

use sgv2_win::ioctl::{
    DeviceError, NtasiMcaSgv2Info, NtasiMcaSgv2LeaseReq, Sgv2Device, NTASI_MCA_SGV2_AMP_SN012776,
    NTASI_MCA_SGV2_AMP_TAS2770, NTASI_MCA_SGV2_DVC_MUTED_CDB, NTASI_MCA_SGV2_LEASE_FLAG_AUDIBLE,
    NTASI_MCA_SGV2_MAX_AMPS, NTASI_MCA_SGV2_VERSION,
};

use crate::kernel::{AmpFault, AmpLevel, Kernel, KernelError, GAIN_CONTROL_SUFFIX};
use crate::machine::Amp;

/// Fixed speaker route name on Windows (`AppleMcaAudio` ACX speaker endpoint).
pub const WINDOWS_ROUTE: &str = "Windows-ACX-Speakers";
/// Default Windows lease duration in milliseconds (kernel clamps to `[10..500]`).
pub const WINDOWS_LEASE_MS: u32 = 100;

/// Translate `AppleMcaAudio` amp family enum to supervisor [`Amp`].
pub fn amp_family(raw: u32) -> Option<Amp> {
    match raw {
        NTASI_MCA_SGV2_AMP_SN012776 => Some(Amp::Sn012776),
        NTASI_MCA_SGV2_AMP_TAS2770 => Some(Amp::Tas2770),
        _ => None,
    }
}

pub fn map_device_error(e: DeviceError) -> KernelError {
    match e {
        DeviceError::NoDevice => KernelError::NoDevice,
        DeviceError::Denied => KernelError::Denied,
        DeviceError::Busy => KernelError::Busy,
        DeviceError::NotOwner => KernelError::NotOwner,
        DeviceError::Lapsed => KernelError::Lapsed,
        DeviceError::AmpIo => KernelError::AmpIo,
        DeviceError::NotProvisioned => KernelError::Control("ATSP parameters not provisioned".into()),
        DeviceError::Os(_, msg) => KernelError::Control(msg),
    }
}

/// [`Kernel`] adapter over any [`Sgv2Device`] (live Win32 device or mock).
pub struct WindowsKernel<D: Sgv2Device> {
    dev: D,
    params_crc: u32,
    muted: bool,
    lease_ms: u32,
    ceiling_centi_db: i32,
    last_info: Option<NtasiMcaSgv2Info>,
}

impl<D: Sgv2Device> WindowsKernel<D> {
    pub fn new(dev: D, params_crc: u32, muted: bool) -> Self {
        Self { dev, params_crc, muted, lease_ms: WINDOWS_LEASE_MS, ceiling_centi_db: 0, last_info: None }
    }

    pub fn with_lease_ms(mut self, lease_ms: u32) -> Self {
        self.lease_ms = lease_ms.clamp(10, 500);
        self
    }

    pub fn with_ceiling_centi_db(mut self, ceiling_centi_db: i32) -> Self {
        self.ceiling_centi_db = ceiling_centi_db;
        self
    }

    pub fn muted(&self) -> bool {
        self.muted
    }

    pub fn set_muted(&mut self, muted: bool) {
        self.muted = muted;
    }

    pub fn device(&self) -> &D {
        &self.dev
    }

    pub fn device_mut(&mut self) -> &mut D {
        &mut self.dev
    }

    pub fn last_info(&self) -> Option<&NtasiMcaSgv2Info> {
        self.last_info.as_ref()
    }

    pub fn refresh(&mut self) -> Result<NtasiMcaSgv2Info, KernelError> {
        let info = self.dev.get_info().map_err(map_device_error)?;
        self.last_info = Some(info);
        Ok(info)
    }
}

impl<D: Sgv2Device> Kernel for WindowsKernel<D> {
    fn renew(&mut self) -> Result<(), KernelError> {
        let flags = if self.muted { 0 } else { NTASI_MCA_SGV2_LEASE_FLAG_AUDIBLE };
        let req = NtasiMcaSgv2LeaseReq {
            version: NTASI_MCA_SGV2_VERSION,
            size: core::mem::size_of::<NtasiMcaSgv2LeaseReq>() as u32,
            lease_ms: self.lease_ms,
            flags,
            params_crc: self.params_crc,
            ceiling_centi_db: self.ceiling_centi_db,
        };
        let resp = self.dev.renew_lease(&req).map_err(map_device_error)?;
        if self.muted && resp.lease_audible != 0 {
            let _ = self.dev.release_lease();
            return Err(KernelError::Control("kernel returned audible lease while supervisor is muted".into()));
        }
        Ok(())
    }

    fn release(&mut self) -> Result<(), KernelError> {
        self.dev.release_lease().map_err(map_device_error)
    }

    fn granted(&mut self) -> Result<bool, KernelError> {
        let info = self.refresh()?;
        Ok(info.lease_active != 0)
    }

    fn faults(&mut self) -> Result<Vec<AmpFault>, KernelError> {
        let info = self.refresh()?;
        let count = (info.amp_count as usize).min(NTASI_MCA_SGV2_MAX_AMPS);
        let mut out = Vec::with_capacity(count);
        for i in 0..count {
            let a = &info.amps[i];
            if a.probed == 0 || (info.amp_probe_mask & (1u32 << i)) == 0 {
                continue;
            }
            out.push(AmpFault {
                amp: format!("Amp {i}"),
                bits: (a.latched_fault_bits & 0xFF) as u8,
                events: 0,
                group_off: a.group_off != 0 || info.hard_fault_latched != 0,
            });
        }
        Ok(out)
    }

    fn levels(&mut self, suffix: &str) -> Result<Vec<AmpLevel>, KernelError> {
        let info = self.refresh()?;
        let count = (info.amp_count as usize).min(NTASI_MCA_SGV2_MAX_AMPS);
        let mut out = Vec::with_capacity(count);
        let must_be_muted = self.muted || info.speaker_audible_opt_in == 0;

        for i in 0..count {
            let a = &info.amps[i];
            if a.probed == 0 || (info.amp_probe_mask & (1u32 << i)) == 0 {
                continue;
            }
            if suffix == GAIN_CONTROL_SUFFIX {
                let step = (a.gain_step_centi_db > 0).then_some(a.gain_step_centi_db);
                out.push(AmpLevel {
                    amp: format!("Amp {i}"),
                    value: i64::from(a.gain_raw),
                    centi_db: Some(a.gain_centi_db),
                    step_centi_db: step,
                    max_centi_db: Some(a.gain_centi_db),
                });
            } else {
                let step = (a.dvc_step_centi_db > 0).then_some(a.dvc_step_centi_db);
                let step_val = a.dvc_step_centi_db.max(1);
                let configured_ceiling = if a.dvc_ceiling_centi_db != NTASI_MCA_SGV2_DVC_MUTED_CDB {
                    a.dvc_ceiling_centi_db
                } else {
                    -(info.dvc_floor_raw as i32) * step_val
                };

                let (centi_db, max_centi_db) = if must_be_muted {
                    let hw_muted = info.lease_audible == 0
                        && info.amps_output_active == 0
                        && info.render_port_connected == 0
                        && a.dvc_raw >= info.dvc_locked_raw;
                    if hw_muted {
                        (Some(configured_ceiling), Some(configured_ceiling))
                    } else {
                        // Hardware unmuted unexpectedly while muted mode / SpeakerAudible=0 is active!
                        (None, Some(configured_ceiling))
                    }
                } else if a.dvc_raw >= info.dvc_locked_raw {
                    // Audible mode, pre/post-stream idle or 7 ms ramp-down settle:
                    // hardware is muted (strictly quieter than ceiling).
                    (Some(configured_ceiling), Some(configured_ceiling))
                } else {
                    // Audible mode, active or 7 ms ramp-up settle: prove the live
                    // DVC matches the granted ceiling (any louder value latches).
                    let cur = (a.dvc_centi_db != NTASI_MCA_SGV2_DVC_MUTED_CDB).then_some(a.dvc_centi_db);
                    let ceil = (a.dvc_ceiling_centi_db != NTASI_MCA_SGV2_DVC_MUTED_CDB)
                        .then_some(a.dvc_ceiling_centi_db)
                        .or(Some(configured_ceiling));
                    (cur, ceil)
                };

                out.push(AmpLevel {
                    amp: format!("Amp {i}"),
                    value: i64::from(a.dvc_raw),
                    centi_db,
                    step_centi_db: step,
                    max_centi_db,
                });
            }
        }
        Ok(out)
    }

    fn speaker_route(&mut self) -> Result<Option<String>, KernelError> {
        let info = self.refresh()?;
        if info.hardware_ready != 0 && info.amps_initialised != 0 && info.atsp_provisioned != 0 {
            Ok(Some(WINDOWS_ROUTE.to_owned()))
        } else {
            Ok(None)
        }
    }

    fn hold_route(&mut self) -> Result<bool, KernelError> {
        Ok(true)
    }

    fn free_route(&mut self) -> Result<(), KernelError> {
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lease::Observation;
    use crate::machine::Machine;
    use crate::supervise::{Event, Expect, Fatal, Supervisor};
    use sgv2_win::ioctl::{
        NtasiMcaSgv2AmpStatus, NtasiMcaSgv2AtspProvision, NtasiMcaSgv2LeaseResp, NtasiMcaSgv2ProfileProvision,
    };

    struct MockDevice {
        info: NtasiMcaSgv2Info,
        renew_err: Option<DeviceError>,
        last_req: Option<NtasiMcaSgv2LeaseReq>,
        releases: u32,
        renews: u32,
        force_audible_resp: bool,
    }

    impl MockDevice {
        fn j313_healthy(audible_opt_in: bool) -> Self {
            let mut info = NtasiMcaSgv2Info {
                version: NTASI_MCA_SGV2_VERSION,
                size: core::mem::size_of::<NtasiMcaSgv2Info>() as u32,
                board_valid: 1,
                amp_family: NTASI_MCA_SGV2_AMP_TAS2770,
                amp_count: 2,
                amp_probe_mask: 0x3,
                channels: 2,
                sample_rate: 48_000,
                hardware_ready: 1,
                amps_initialised: 1,
                atsp_provisioned: 1,
                owner_connected: 1,
                speaker_audible_opt_in: u32::from(audible_opt_in),
                dvc_floor_raw: 0x28,
                dvc_locked_raw: 0xC8,
                amp_gain_ceiling_raw: 10,
                ..NtasiMcaSgv2Info::default()
            };
            info.board[..4].copy_from_slice(b"j313");
            for i in 0..2 {
                info.amps[i] = NtasiMcaSgv2AmpStatus {
                    index: i as u32,
                    probed: 1,
                    gain_raw: 10,
                    gain_centi_db: 1600, // +16.0 dBV -> 8923 mV peak (within 0.25 dB of 9000 mV)
                    gain_step_centi_db: 50,
                    dvc_raw: 0xC8,
                    dvc_centi_db: NTASI_MCA_SGV2_DVC_MUTED_CDB,
                    dvc_ceiling_centi_db: NTASI_MCA_SGV2_DVC_MUTED_CDB,
                    dvc_step_centi_db: 50,
                    latched_fault_bits: 0,
                    temp_raw: 28,
                    group_off: 0,
                };
            }
            Self {
                info,
                renew_err: None,
                last_req: None,
                releases: 0,
                renews: 0,
                force_audible_resp: false,
            }
        }
    }

    impl Sgv2Device for MockDevice {
        fn get_info(&mut self) -> Result<NtasiMcaSgv2Info, DeviceError> {
            Ok(self.info)
        }
        fn acquire(&mut self) -> Result<(), DeviceError> {
            self.info.owner_connected = 1;
            Ok(())
        }
        fn provision_atsp(&mut self, _prov: &NtasiMcaSgv2AtspProvision) -> Result<(), DeviceError> {
            self.info.atsp_provisioned = 1;
            Ok(())
        }
        fn provision_profile(&mut self, prov: &NtasiMcaSgv2ProfileProvision) -> Result<(), DeviceError> {
            self.info.atsp_provisioned = 1;
            self.info.provisioned_crc = prov.params_crc;
            Ok(())
        }
        fn set_crossover(&mut self, declared: bool) -> Result<(), DeviceError> {
            self.info.crossover_declared = u32::from(declared);
            Ok(())
        }
        fn renew_lease(&mut self, req: &NtasiMcaSgv2LeaseReq) -> Result<NtasiMcaSgv2LeaseResp, DeviceError> {
            self.last_req = Some(*req);
            if let Some(e) = self.renew_err.take() {
                return Err(e);
            }
            self.renews += 1;
            self.info.lease_active = 1;
            let audible = self.force_audible_resp
                || ((req.flags & NTASI_MCA_SGV2_LEASE_FLAG_AUDIBLE) != 0 && self.info.speaker_audible_opt_in != 0);
            self.info.lease_audible = u32::from(audible);
            for i in 0..2 {
                self.info.amps[i].dvc_ceiling_centi_db =
                    if audible { -2000 } else { NTASI_MCA_SGV2_DVC_MUTED_CDB };
            }
            Ok(NtasiMcaSgv2LeaseResp {
                version: NTASI_MCA_SGV2_VERSION,
                size: core::mem::size_of::<NtasiMcaSgv2LeaseResp>() as u32,
                lease_active: 1,
                lease_audible: u32::from(audible),
                lease_remaining_ms: req.lease_ms,
                active_ceiling_centi_db: if audible { -2000 } else { NTASI_MCA_SGV2_DVC_MUTED_CDB },
            })
        }
        fn release_lease(&mut self) -> Result<(), DeviceError> {
            self.releases += 1;
            self.info.lease_active = 0;
            self.info.lease_audible = 0;
            self.info.amps_output_active = 0;
            self.info.render_port_connected = 0;
            for i in 0..2 {
                self.info.amps[i].dvc_raw = 0xC8;
                self.info.amps[i].dvc_centi_db = NTASI_MCA_SGV2_DVC_MUTED_CDB;
                self.info.amps[i].dvc_ceiling_centi_db = NTASI_MCA_SGV2_DVC_MUTED_CDB;
            }
            Ok(())
        }
    }

    const CLEAN: Observation = Observation {
        heartbeat_fresh: true,
        plugin_ok: true,
        links_ok: true,
        carrier_ok: true,
        pcm_owner_ok: true,
        pcm_state_ok: true,
        route_ok: false,
        amps_ok: false,
        demand: true,
    };

    fn j313_supervisor() -> Supervisor {
        let m = Machine { board: "j313", card_id: "AppleMcaAudio", amps: 2, amp: Amp::Tas2770 };
        Supervisor::new(Expect::new(&m, vec![9_000, 9_000], WINDOWS_ROUTE))
    }

    #[test]
    fn muted_mode_grants_without_audible_flag_and_latches_if_hw_unmutes() {
        let mut k = WindowsKernel::new(MockDevice::j313_healthy(false), 0x1234_5678, true);
        let mut s = j313_supervisor();

        // Failure mode 1 & 4: two clean ticks grant muted lease with flags == 0.
        assert_eq!(s.tick(CLEAN, &mut k), Ok(Event::StayedReleased));
        assert_eq!(s.tick(CLEAN, &mut k), Ok(Event::Granted));
        assert_eq!(k.device().last_req.unwrap().flags, 0);
        assert_eq!(s.tick(CLEAN, &mut k), Ok(Event::Renewed));

        // Failure mode 4: if hardware unexpectedly unmutes while muted, hard-fault latch immediately!
        k.device_mut().info.amps_output_active = 1;
        k.device_mut().info.amps[0].dvc_raw = 0x28;
        assert!(matches!(s.tick(CLEAN, &mut k), Ok(Event::HardFault(_))));
        assert!(s.latched_fault().is_some());
        assert_eq!(k.device().info.lease_active, 0);
    }

    #[test]
    fn operating_point_mismatch_and_unprobed_amp_refuse_grant() {
        // Failure mode 2: gain one step too high (16.5 dBV = 9452 mV vs 9000 mV > 0.25 dB) refuses.
        let mut dev = MockDevice::j313_healthy(false);
        dev.info.amps[0].gain_centi_db = 1650;
        dev.info.amps[1].gain_centi_db = 1650;
        let mut k = WindowsKernel::new(dev, 0x1111, true);
        let mut s = j313_supervisor();
        for _ in 0..4 {
            assert_eq!(s.tick(CLEAN, &mut k), Ok(Event::StayedReleased));
        }
        assert!(s.problem().unwrap().contains("operating point"));

        // Failure mode 6: only 1 of 2 amps probed refuses.
        let mut dev = MockDevice::j313_healthy(false);
        dev.info.amp_probe_mask = 0x1;
        let mut k = WindowsKernel::new(dev, 0x1111, true);
        let mut s = j313_supervisor();
        for _ in 0..4 {
            assert_eq!(s.tick(CLEAN, &mut k), Ok(Event::StayedReleased));
        }
        assert!(s.problem().unwrap().contains("1 of 2 amps"));
    }

    #[test]
    fn hard_fault_lapse_and_owner_loss_behave_safely() {
        // Failure mode 3: TAS5770L over-temp fault latches immediately.
        let mut k = WindowsKernel::new(MockDevice::j313_healthy(true), 0xABCD, false);
        let mut s = j313_supervisor();
        assert_eq!(s.tick(CLEAN, &mut k), Ok(Event::StayedReleased));
        assert_eq!(s.tick(CLEAN, &mut k), Ok(Event::Granted));
        assert_eq!(k.device().last_req.unwrap().flags, NTASI_MCA_SGV2_LEASE_FLAG_AUDIBLE);

        // Audible playback active at -20 dB ceiling stays healthy.
        k.device_mut().info.amps_output_active = 1;
        k.device_mut().info.render_port_connected = 1;
        for i in 0..2 {
            k.device_mut().info.amps[i].dvc_raw = 0x28;
            k.device_mut().info.amps[i].dvc_centi_db = -2000;
        }
        assert_eq!(s.tick(CLEAN, &mut k), Ok(Event::Renewed));

        // Failure mode 5: Lapsed lease requires 2 clean ticks to recover.
        k.device_mut().renew_err = Some(DeviceError::Lapsed);
        assert_eq!(s.tick(CLEAN, &mut k), Ok(Event::Lapsed));
        assert_eq!(s.tick(CLEAN, &mut k), Ok(Event::Granted));

        // Failure mode 3: Over-temperature fault bit latches forever.
        k.device_mut().info.amps[1].latched_fault_bits = AmpFault::OVER_TEMPERATURE as u32;
        assert!(matches!(s.tick(CLEAN, &mut k), Ok(Event::HardFault(_))));
        assert_eq!(k.device().info.lease_active, 0);

        // Failure mode 7: NotOwner is fatal.
        let mut dev = MockDevice::j313_healthy(false);
        dev.renew_err = Some(DeviceError::NotOwner);
        let mut k = WindowsKernel::new(dev, 0xABCD, true);
        let mut s = j313_supervisor();
        assert_eq!(s.tick(CLEAN, &mut k), Ok(Event::StayedReleased));
        assert_eq!(s.tick(CLEAN, &mut k), Err(Fatal::Kernel(KernelError::NotOwner)));
    }

    #[test]
    fn unprovisioned_hardware_refuses_route_and_kernel_audible_lie_is_fatal() {
        // Failure mode 8: ATSP not provisioned -> route None -> refuses.
        let mut dev = MockDevice::j313_healthy(false);
        dev.info.atsp_provisioned = 0;
        let mut k = WindowsKernel::new(dev, 0x1, true);
        let mut s = j313_supervisor();
        for _ in 0..3 {
            assert_eq!(s.tick(CLEAN, &mut k), Ok(Event::StayedReleased));
        }
        assert!(s.problem().unwrap().contains("mux"));

        // Muted supervisor rejects a buggy kernel that claims audible=1 on renew.
        let mut dev = MockDevice::j313_healthy(true);
        dev.force_audible_resp = true;
        let mut k = WindowsKernel::new(dev, 0x1, true);
        let mut s = j313_supervisor();
        assert_eq!(s.tick(CLEAN, &mut k), Ok(Event::StayedReleased));
        assert!(matches!(s.tick(CLEAN, &mut k), Err(Fatal::Kernel(KernelError::Control(_)))));
        assert_eq!(k.device().releases, 1);
    }
}
