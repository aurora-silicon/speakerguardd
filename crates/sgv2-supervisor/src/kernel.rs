//! The kernel and amp interface, behind a trait so tests never touch
//! hardware.
//!
//! The kernel contract (macaudio, "Speaker Protection"):
//!
//! - The owner is the control file that holds `SNDRV_CTL_IOCTL_ELEM_LOCK` on
//!   the card's "Speaker Protection" control. Only one file can hold it, and
//!   taking the lock or writing the control needs CAP_SYS_ADMIN (else
//!   `EPERM`).
//! - The first write after a system resume, like the one after a lapse,
//!   fails with `ETIMEDOUT` and grants nothing.
//! - Writing a lease length in milliseconds ([`LEASE_MIN_MS`] to
//!   [`LEASE_MAX_MS`]) grants protection for that long: the kernel puts every
//!   speaker amp at its fixed operating gain and lets speaker playback start.
//!   Writing again renews it.
//! - Writing 0, unlocking the control or closing the file withdraws it at
//!   once: speaker playback is refused and stopped, and the amps go to the
//!   kernel's safe level (the hardware floor).
//! - A lease that runs out does the same, and the owner's next write fails
//!   with `ETIMEDOUT` and grants nothing ([`KernelError::Lapsed`]).
//! - The speaker volume controls are the kernel's: userspace never writes
//!   them, so there is no amp control traffic during playback.
//! - Each V/I amp has a read-only "<amp> Amp Fault Status" control: the
//!   interrupt's latched fault bits since probe, an event count and the
//!   SDZ-group shutdown flag. A change is notified on the control file.
//! - Every amp's "<amp> Amp Gain Volume" and DVC ("<amp> Speaker Volume",
//!   "<amp> Speaker Playback Volume" on software-gain amps) are readable, with
//!   a dB TLV: the supervisor reads the operating point back (KERNEL.md 2.3).
//! - "Speaker Playback Mux" names the front-end ("Primary" or "Secondary")
//!   that drives the speakers: the supervisor watches that PCM only, so it
//!   checks the mux every tick. Under a grant the kernel refuses every write
//!   of it (`EBUSY`); before one, any file may write it. So a first grant
//!   holds the mux's `SNDRV_CTL_IOCTL_ELEM_LOCK` on the owning file from its
//!   last read of the route to the grant: no other file can re-route in
//!   between, and the route granted is the route read. A kernel that saw
//!   another file write the mux since its last grant decision refuses the
//!   next grant with `EBUSY` too, as during a sleep: nothing is granted, and
//!   the route is read again on the clean ticks before the next grant.
//! - "Speaker Switch" (boolean) connects the speakers. It starts on, but any
//!   mixer program may switch it off, and `alsactl` saves and restores what
//!   it finds. The supervisor owns it: it switches it on before a grant, and
//!   grants nothing while it stays off (silent speakers under a grant).
//! - "Speaker Protection Crossover" (boolean): the owner declares, before a
//!   grant, that the engine runs the Mac's own crossover and high-pass ahead
//!   of the amps (the plugin's pre-stage, compiled from the tuning). The
//!   owner takes the control's lock after "Speaker Protection" and writes it
//!   while not granted; the grant latches it. Only with it set does the
//!   kernel open the tweeters' amp high-pass on machines that open it under
//!   a grant; without it they stay at the safe corner. Unlocking or closing
//!   clears it. A kernel without the control opens the high-pass itself
//!   (no declaration possible or needed).

/// The lease the supervisor asks for: three 10 ms ticks.
pub const LEASE_MS: u32 = 30;
/// The kernel's accepted range.
pub const LEASE_MIN_MS: u32 = 10;
pub const LEASE_MAX_MS: u32 = 100;

/// The protection control on the speaker card.
pub const PROTECTION_CONTROL: &str = "Speaker Protection";
/// The owner's declaration that the engine runs the Mac's crossover.
pub const CROSSOVER_CONTROL: &str = "Speaker Protection Crossover";
/// The per-amp fault control's name suffix.
pub const FAULT_CONTROL_SUFFIX: &str = "Amp Fault Status";

/// The kernel's count of system sleeps begun since the card bound, bumped
/// before the freezer (macaudio "Speaker Protection Sleeps"). Read before a
/// renewal and again at a lapse, an unchanged count proves the lapse was a
/// stall, not a sleep. Kernels without it answer [`Kernel::sleeps`] `None`.
pub const SLEEPS_CONTROL: &str = "Speaker Protection Sleeps";
/// The per-amp analog gain control's name suffix.
pub const GAIN_CONTROL_SUFFIX: &str = "Amp Gain Volume";
/// The mux that picks the front-end driving the speakers.
pub const SPEAKER_MUX: &str = "Speaker Playback Mux";
/// The switch that connects the speakers.
pub const SPEAKER_SWITCH: &str = "Speaker Switch";

#[derive(Debug, PartialEq, Eq)]
pub enum KernelError {
    /// The control device is not there (yet): the card has not registered.
    /// Retryable.
    NoDevice,
    /// Opening the control device was refused (`EACCES`/`EPERM`: device
    /// policy or SELinux). Retryable, and logged.
    Denied,
    /// The card has no "Speaker Protection" control (`ENOENT` on the lock):
    /// not a v2 kernel.
    NotV2,
    /// Another file owns the speakers (`EBUSY` on the lock). Retryable: a
    /// previous owner may still be closing.
    Busy,
    /// The lock was lost (`EPERM`): take ownership again.
    NotOwner,
    /// The lease ran out before this renewal, which granted nothing.
    Lapsed,
    /// `EBUSY` on the write: a system sleep is in progress, or the kernel
    /// saw another file write the speaker mux since its last grant decision.
    /// Either way nothing was granted, and the checks run again.
    Sleeping,
    /// `EIO` on a grant or release: an amp write failed (the operating gain
    /// on a grant, the floor on a release; an I2C error either way). Fatal.
    AmpIo,
    Control(String),
}

impl KernelError {
    /// Whether waiting and opening again can help.
    pub fn retryable(&self) -> bool {
        matches!(self, KernelError::NoDevice | KernelError::Denied | KernelError::Busy)
    }
}

/// One amp's level control, read back: its raw value and, from the
/// control's dB TLV, the level in hundredths of a dB (`None`: no dB scale,
/// or muted), the level at the control's maximum and the size of one
/// control step.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AmpLevel {
    /// The amp's control prefix, for example "Left Woofer 1".
    pub amp: String,
    pub value: i64,
    pub centi_db: Option<i32>,
    /// One control step in hundredths of a dB, from the same TLV (`None`:
    /// no fixed-step dB scale). The operating-point match is held to half
    /// of it, so the tolerance is the card's own, not an assumed step.
    pub step_centi_db: Option<i32>,
    /// The level at the control's current maximum, hundredths of a dB on
    /// the same TLV (`None`: no dB scale there). Under a grant this is the
    /// highest volume the kernel lets the amp reach: macaudio limits every
    /// amp volume to 0 dB, or, on a machine whose speaker only a lease may
    /// lift (spk_fixed_ceiling, the J873g), to that machine's ceiling.
    pub max_centi_db: Option<i32>,
}

/// One amp's fault report.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AmpFault {
    /// The amp's control prefix, for example "Left Tweeter".
    pub amp: String,
    /// The latched INT_LTCH0 bits since probe.
    pub bits: u8,
    /// Fault interrupts since probe.
    pub events: u32,
    /// The amp's SDZ group was forced off.
    pub group_off: bool,
}

impl AmpFault {
    pub const OVER_TEMPERATURE: u8 = 1 << 0;
    pub const OVER_CURRENT: u8 = 1 << 1;
    pub const TDM_CLOCK: u8 = 1 << 2;
    pub const LIMITER_ACTIVE: u8 = 1 << 3;
    pub const PVDD_BELOW_INFLECTION: u8 = 1 << 4;
    pub const LIMITER_MAX_ATTENUATION: u8 = 1 << 5;
    pub const BOP_INFINITE_HOLD: u8 = 1 << 6;
    pub const BOP_MUTE: u8 = 1 << 7;

    /// A hardware fault: protection is withdrawn and not granted again.
    pub fn hard(&self) -> bool {
        self.group_off || self.bits & (Self::OVER_TEMPERATURE | Self::OVER_CURRENT) != 0
    }
}

pub trait Kernel {
    /// Grant or renew protection for [`LEASE_MS`]. While granted the amps run
    /// at the fixed operating gain; otherwise the kernel's safe level applies.
    fn renew(&mut self) -> Result<(), KernelError>;
    /// Withdraw protection now (the kernel's safe level applies at once).
    fn release(&mut self) -> Result<(), KernelError>;
    /// Whether the kernel currently grants protection.
    fn granted(&mut self) -> Result<bool, KernelError>;
    /// Every amp's fault report (empty on amps without fault reporting).
    fn faults(&mut self) -> Result<Vec<AmpFault>, KernelError>;
    /// Every control named "<amp> <suffix>", read back with its dB level.
    fn levels(&mut self, suffix: &str) -> Result<Vec<AmpLevel>, KernelError>;
    /// The front-end "Speaker Playback Mux" selects ("Primary", "Secondary"),
    /// or `None` if the card has no such mux.
    fn speaker_route(&mut self) -> Result<Option<String>, KernelError>;
    /// Select the front-end `route` on the mux. Only while nothing is
    /// granted: the kernel refuses it under a grant.
    fn set_speaker_route(&mut self, route: &str) -> Result<(), KernelError>;
    /// Whether [`SPEAKER_SWITCH`] is on, or `None` if the card has no such
    /// switch.
    fn speaker_switch(&mut self) -> Result<Option<bool>, KernelError>;
    /// Switch the speakers on.
    fn speaker_switch_on(&mut self) -> Result<(), KernelError>;
    /// The kernel's sleep count ([`SLEEPS_CONTROL`]), or `None` on a kernel
    /// without it.
    fn sleeps(&mut self) -> Result<Option<u32>, KernelError> {
        Ok(None)
    }
    /// Lock "Speaker Playback Mux" on this file, so that no other file can
    /// write it until [`Kernel::free_route`]. `Ok(false)` if another file
    /// holds its lock. A card without the mux has nothing to hold.
    fn hold_route(&mut self) -> Result<bool, KernelError>;
    /// Unlock the mux [`Kernel::hold_route`] locked.
    fn free_route(&mut self) -> Result<(), KernelError>;
}

/// A level's raw value and centi-dB, for the double.
pub type Level = (i64, Option<i32>);

/// A kernel double for tests: records calls. [`Recorder::healthy`] builds
/// a card whose amps follow the kernel contract: floor while released, the
/// operating volume while held.
#[derive(Default, Debug)]
pub struct Recorder {
    pub held: bool,
    pub renewals: u32,
    pub releases: u32,
    pub amp_faults: Vec<AmpFault>,
    pub amps: Vec<String>,
    /// (suffix, value and dB while held, value and dB while released)
    pub volume: Option<(String, Level, Level)>,
    /// Analog gain per amp, as (value, centi-dB).
    pub gain: Option<(i64, i32)>,
    /// The dB step every level control's TLV states, centi-dB.
    pub step_centi_db: Option<i32>,
    /// The dB at the volume control's maximum while held, when it is not
    /// the held level's own (`None`, the default: the kernel holds a grant
    /// at its limit, so the held level is the maximum). While released the
    /// maximum is the released level, the kernel's floor.
    pub ceiling: Option<Option<i32>>,
    pub route: Option<String>,
    /// The routes this file wrote, in order.
    pub routes_set: Vec<String>,
    /// Every write of the mux fails.
    pub route_refused: bool,
    /// "Speaker Switch"; `None`: a card without it.
    pub speakers_on: Option<bool>,
    /// Writes of the switch.
    pub switched_on: u32,
    /// The switch takes a write and stays as it is.
    pub switch_stuck: bool,
    /// Every write of the switch fails.
    pub switch_refused: bool,
    /// The kernel's sleep count; `None`: a kernel without the control.
    pub sleeps: Option<u32>,
    /// The route at each renewal, in order.
    pub renewed_routes: Vec<Option<String>>,
    /// The mux is locked on this file.
    pub route_held: bool,
    pub route_holds: u32,
    /// Another file holds the mux's lock.
    pub route_locked_elsewhere: bool,
    /// Another file writes this route right after the n-th route read from
    /// now (1: the next one), unless the mux is held on this file then.
    pub reroute: Option<(u32, String)>,
    /// Re-routes refused because the mux was held.
    pub reroutes_refused: u32,
    /// The error the next renewal fails with.
    pub refuse_next: Option<KernelError>,
}

impl Recorder {
    /// A SN012776 card: `n` amps with fault controls, gain 15 (18.5 dB),
    /// DVC 201 (0 dB) held and 0 (mute) released, the mux on "Secondary".
    pub fn healthy(n: usize) -> Self {
        let amps: Vec<String> = (0..n).map(|i| format!("Amp {i}")).collect();
        Recorder {
            amp_faults: amps
                .iter()
                .map(|a| AmpFault { amp: a.clone(), bits: 0, events: 0, group_off: false })
                .collect(),
            amps,
            volume: Some(("Speaker Volume".into(), (201, Some(0)), (0, None))),
            gain: Some((15, 1850)),
            // the tas2764 and macaudio TLVs: 0.5 dB a step
            step_centi_db: Some(50),
            route: Some("Secondary".into()),
            speakers_on: Some(true),
            ..Default::default()
        }
    }
}

impl Kernel for Recorder {
    fn renew(&mut self) -> Result<(), KernelError> {
        if let Some(e) = self.refuse_next.take() {
            return Err(e);
        }
        self.held = true;
        self.renewals += 1;
        self.renewed_routes.push(self.route.clone());
        Ok(())
    }
    fn release(&mut self) -> Result<(), KernelError> {
        self.held = false;
        self.releases += 1;
        Ok(())
    }
    fn granted(&mut self) -> Result<bool, KernelError> {
        Ok(self.held)
    }
    fn faults(&mut self) -> Result<Vec<AmpFault>, KernelError> {
        Ok(self.amp_faults.clone())
    }
    fn levels(&mut self, suffix: &str) -> Result<Vec<AmpLevel>, KernelError> {
        let level = if suffix == GAIN_CONTROL_SUFFIX {
            self.gain.map(|(v, d)| (v, Some(d), Some(d)))
        } else {
            match &self.volume {
                Some((s, on, _)) if s == suffix && self.held => Some((on.0, on.1, self.ceiling.unwrap_or(on.1))),
                Some((s, _, off)) if s == suffix => Some((off.0, off.1, off.1)),
                _ => None,
            }
        };
        Ok(level
            .map(|(value, centi_db, max_centi_db)| {
                self.amps
                    .iter()
                    .map(|a| AmpLevel {
                        amp: a.clone(),
                        value,
                        centi_db,
                        step_centi_db: self.step_centi_db,
                        max_centi_db,
                    })
                    .collect()
            })
            .unwrap_or_default())
    }
    fn speaker_route(&mut self) -> Result<Option<String>, KernelError> {
        let route = self.route.clone();
        if let Some((n, to)) = self.reroute.take() {
            if n > 1 {
                self.reroute = Some((n - 1, to));
            } else if self.route_held {
                self.reroutes_refused += 1;
            } else {
                self.route = Some(to);
            }
        }
        Ok(route)
    }
    fn hold_route(&mut self) -> Result<bool, KernelError> {
        assert!(!self.route_held, "the mux is locked twice");
        if self.route_locked_elsewhere {
            return Ok(false);
        }
        self.route_held = true;
        self.route_holds += 1;
        Ok(true)
    }
    fn free_route(&mut self) -> Result<(), KernelError> {
        assert!(self.route_held, "the mux is unlocked without its lock");
        self.route_held = false;
        Ok(())
    }
    fn set_speaker_route(&mut self, route: &str) -> Result<(), KernelError> {
        assert!(!self.held, "the mux is written under a grant");
        self.routes_set.push(route.to_owned());
        if self.route_refused {
            return Err(KernelError::Control("write: errno 1".into()));
        }
        self.route = Some(route.to_owned());
        Ok(())
    }
    fn speaker_switch(&mut self) -> Result<Option<bool>, KernelError> {
        Ok(self.speakers_on)
    }
    fn speaker_switch_on(&mut self) -> Result<(), KernelError> {
        self.switched_on += 1;
        if self.switch_refused {
            return Err(KernelError::Control("write: errno 1".into()));
        }
        if !self.switch_stuck {
            self.speakers_on = Some(true);
        }
        Ok(())
    }
    fn sleeps(&mut self) -> Result<Option<u32>, KernelError> {
        Ok(self.sleeps)
    }
}

/// The level in hundredths of a dB of `value` on a `SNDRV_CTL_TLVT_DB_SCALE`
/// TLV (`[type 1, 8, min, step | mute << 16]`), for a control whose minimum
/// is `min_value`. `None` for any other TLV, or for the muted minimum.
pub fn db_scale_centi(tlv: &[u32], value: i64, min_value: i64) -> Option<i32> {
    const DB_SCALE: u32 = 1;
    if tlv.len() < 4 || tlv[0] != DB_SCALE || tlv[1] < 8 {
        return None;
    }
    let min = tlv[2] as i32;
    let step = (tlv[3] & 0xffff) as i32;
    let mute = tlv[3] & 0x1_0000 != 0;
    let steps = value.checked_sub(min_value)?;
    if steps < 0 || (mute && steps == 0) {
        return None;
    }
    i32::try_from(steps).ok()?.checked_mul(step)?.checked_add(min)
}

/// One control step, hundredths of a dB, of a `SNDRV_CTL_TLVT_DB_SCALE` TLV.
/// `None` for any other TLV (no fixed step) or a 0 dB step.
pub fn db_scale_step(tlv: &[u32]) -> Option<i32> {
    const DB_SCALE: u32 = 1;
    if tlv.len() < 4 || tlv[0] != DB_SCALE || tlv[1] < 8 {
        return None;
    }
    Some((tlv[3] & 0xffff) as i32).filter(|s| *s > 0)
}

#[cfg(target_os = "linux")]
pub use alsa::Macaudio;

/// The ALSA control-device implementation: raw ioctls, no alsa-lib.
#[cfg(target_os = "linux")]
trait SenseControls {
    fn amp_names(&mut self, volume_suffix: &str) -> Result<Vec<String>, KernelError>;
    fn sense_enabled(&mut self, name: &str) -> Result<bool, KernelError>;
    fn enable_sense_switch(&mut self, name: &str) -> Result<(), KernelError>;
}

#[cfg(target_os = "linux")]
fn initialize_sense(card: &mut impl SenseControls, machine: &crate::machine::Machine) -> Result<usize, KernelError> {
    if !machine.amp.has_sense() {
        return Ok(0);
    }
    let amps = card.amp_names(machine.amp.volume_suffix())?;
    let unique: std::collections::BTreeSet<_> = amps.iter().collect();
    if amps.len() != machine.amps || unique.len() != machine.amps {
        return Err(KernelError::Control(format!("sense: expected {} distinct amps, found {:?}", machine.amps, amps)));
    }
    // Validate the complete set before changing any switch.
    let mut switches = Vec::new();
    for amp in amps {
        for suffix in ["ISENSE Switch", "VSENSE Switch"] {
            let name = if amp.is_empty() { suffix.to_owned() } else { format!("{amp} {suffix}") };
            let enabled = card.sense_enabled(&name)?;
            switches.push((name, enabled));
        }
    }
    for (name, enabled) in &switches {
        if !enabled {
            card.enable_sense_switch(name)?;
            if !card.sense_enabled(name)? {
                return Err(KernelError::Control(format!("{name} stayed disabled after its write")));
            }
        }
    }
    Ok(switches.len())
}

#[cfg(target_os = "linux")]
mod alsa {
    use super::*;
    use std::fs::{File, OpenOptions};
    use std::os::unix::fs::OpenOptionsExt;
    use std::os::unix::io::AsRawFd;

    pub(super) const IFACE_MIXER: i32 = 2;
    const ID_NAME_LEN: usize = 44;
    const O_CLOEXEC: i32 = 0o2000000;
    const EPERM: i32 = 1;
    const ENOENT: i32 = 2;
    const ENXIO: i32 = 6;
    const EIO: i32 = 5;
    const EACCES: i32 = 13;
    const EBUSY: i32 = 16;
    const ENODEV: i32 = 19;
    const ETIMEDOUT: i32 = 110;
    /// The element was added by a program, not by the driver.
    pub(super) const ACCESS_USER: u32 = 1 << 29;
    const ELEM_TYPE_BOOLEAN: i32 = 1;
    const ELEM_TYPE_INTEGER: i32 = 2;
    const ELEM_TYPE_ENUMERATED: i32 = 3;

    #[repr(C)]
    #[derive(Clone, Copy)]
    pub(super) struct ElemId {
        pub numid: u32,
        pub iface: i32,
        pub device: u32,
        pub subdevice: u32,
        pub name: [u8; ID_NAME_LEN],
        pub index: u32,
    }

    #[repr(C)]
    pub(super) struct ElemValue {
        pub id: ElemId,
        pub indirect: u32,
        pub value: [i64; 128],
        pub reserved: [u8; 128],
    }

    #[repr(C)]
    pub(super) struct ElemList {
        pub offset: u32,
        pub space: u32,
        pub used: u32,
        pub count: u32,
        pub pids: *mut ElemId,
        pub reserved: [u8; 50],
    }

    /// `struct snd_ctl_elem_info`, with the value union as raw words.
    #[repr(C)]
    pub(super) struct ElemInfo {
        pub id: ElemId,
        pub kind: i32,
        pub access: u32,
        pub count: u32,
        pub owner: i32,
        /// integer: min, max, step (i64); enumerated: items, item (u32),
        /// name[64]
        pub value: [u64; 16],
        pub reserved: [u8; 64],
    }

    /// `struct snd_ctl_tlv` with room for a short TLV.
    #[repr(C)]
    pub(super) struct Tlv {
        pub numid: u32,
        pub length: u32,
        pub tlv: [u32; 30],
    }

    const fn ioc(dir: u64, nr: u64, size: usize) -> u64 {
        (dir << 30) | ((size as u64) << 16) | (0x55 << 8) | nr
    }
    const W: u64 = 1;
    const RW: u64 = 3;
    pub(super) const ELEM_LIST: u64 = ioc(RW, 0x10, core::mem::size_of::<ElemList>());
    pub(super) const ELEM_INFO: u64 = ioc(RW, 0x11, core::mem::size_of::<ElemInfo>());
    /// `_IOWR('U', 0x1a, struct snd_ctl_tlv)`: the header only.
    pub(super) const TLV_READ: u64 = ioc(RW, 0x1a, 8);
    pub(super) const ELEM_READ: u64 = ioc(RW, 0x12, core::mem::size_of::<ElemValue>());
    pub(super) const ELEM_WRITE: u64 = ioc(RW, 0x13, core::mem::size_of::<ElemValue>());
    pub(super) const ELEM_LOCK: u64 = ioc(W, 0x14, core::mem::size_of::<ElemId>());
    pub(super) const ELEM_UNLOCK: u64 = ioc(W, 0x15, core::mem::size_of::<ElemId>());
    #[cfg(test)]
    pub(super) const SUBSCRIBE_EVENTS: u64 = ioc(RW, 0x16, core::mem::size_of::<i32>());

    extern "C" {
        fn ioctl(fd: i32, request: u64, ...) -> i32;
    }

    pub(super) fn elem_id(name: &str) -> ElemId {
        let mut id = ElemId { numid: 0, iface: IFACE_MIXER, device: 0, subdevice: 0, name: [0; ID_NAME_LEN], index: 0 };
        let n = name.len().min(ID_NAME_LEN - 1);
        id.name[..n].copy_from_slice(&name.as_bytes()[..n]);
        id
    }

    fn id_name(id: &ElemId) -> String {
        let end = id.name.iter().position(|&b| b == 0).unwrap_or(ID_NAME_LEN);
        String::from_utf8_lossy(&id.name[..end]).into_owned()
    }

    /// The driver's own elements among `ids`. Programs can add elements with
    /// any name to a card: none of them is an amp, a route or a fault.
    /// `access` gives an element's access bits, or the errno. One that is
    /// gone by now (`ENOENT`) was a program's too, since the driver's stay as
    /// long as the card. Any other error keeps the element: its reader
    /// reports it.
    pub(super) fn driver_elements(ids: Vec<ElemId>, mut access: impl FnMut(ElemId) -> Result<u32, i32>) -> Vec<ElemId> {
        ids.into_iter()
            .filter(|id| match access(*id) {
                Ok(bits) => bits & ACCESS_USER == 0,
                Err(e) => e != ENOENT,
            })
            .collect()
    }

    fn errno() -> i32 {
        std::io::Error::last_os_error().raw_os_error().unwrap_or(0)
    }

    /// How a failure to open the control device maps: a missing node is a
    /// card that has not registered yet, a refusal is policy; both retry.
    pub(super) fn open_error(errno: Option<i32>) -> KernelError {
        match errno {
            Some(ENOENT | ENODEV | ENXIO) => KernelError::NoDevice,
            Some(EACCES | EPERM) => KernelError::Denied,
            e => KernelError::Control(format!("open: errno {}", e.unwrap_or(0))),
        }
    }

    /// One driver control cached by `Macaudio`: its `ElemId`, decoded name,
    /// and (for integer level controls) its static dB TLV read once on first use.
    pub(super) struct CachedElem {
        pub id: ElemId,
        pub name: String,
        pub tlv: Option<Option<Vec<u32>>>,
    }

    pub(super) struct ElemIndex {
        pub elems: Vec<CachedElem>,
        pub fault_idx: Vec<(usize, String)>,
        pub sleeps_id: Option<ElemId>,
        pub switch_id: Option<ElemId>,
    }

    pub(super) fn index_elems(ids: Vec<ElemId>) -> ElemIndex {
        let mut elems = Vec::with_capacity(ids.len());
        let mut fault_idx = Vec::new();
        let mut sleeps_id = None;
        let mut switch_id = None;
        for (idx, id) in ids.into_iter().enumerate() {
            let name = id_name(&id);
            if sleeps_id.is_none() && name == SLEEPS_CONTROL {
                sleeps_id = Some(id);
            }
            if switch_id.is_none() && name == SPEAKER_SWITCH && id.iface == IFACE_MIXER {
                switch_id = Some(id);
            }
            if let Some(amp) = name.strip_suffix(FAULT_CONTROL_SUFFIX) {
                fault_idx.push((idx, amp.trim_end().to_owned()));
            }
            elems.push(CachedElem { id, name, tlv: None });
        }
        ElemIndex { elems, fault_idx, sleeps_id, switch_id }
    }

    pub(super) fn cached_tlv(elem: &mut CachedElem, fetch: impl FnOnce(u32) -> Option<Vec<u32>>) -> Option<&[u32]> {
        elem.tlv.get_or_insert_with(|| fetch(elem.id.numid)).as_deref()
    }

    struct CtlFd(File);

    impl CtlFd {
        fn fd(&self) -> i32 {
            self.0.as_raw_fd()
        }
    }

    /// The speaker card's control file, owning "Speaker Protection".
    /// Dropping it closes the file, which withdraws protection at once.
    pub struct Macaudio {
        ctl: CtlFd,
        /// The card's driver controls, listed once (the set is fixed while the
        /// file is open: a card that goes away takes the file with it).
        elems: Option<Vec<CachedElem>>,
        /// Pre-indexed fault controls: `(index into elems, trimmed amp prefix)`.
        fault_idx: Vec<(usize, String)>,
        /// Pre-indexed control ids for singletons looked up on every tick.
        sleeps_id: Option<ElemId>,
        switch_id: Option<ElemId>,
        /// The mux's id and item names, read once.
        mux: Option<Option<(ElemId, Vec<String>)>>,
        /// Reusable ioctl scratch buffers: avoids per-ioctl heap alloc/free on
        /// the RT supervisor loop.
        scratch_val: Box<ElemValue>,
        scratch_info: Box<ElemInfo>,
    }

    impl Macaudio {
        /// Open `/dev/snd/controlC<card>` and take ownership. The event
        /// subscription is not taken: the loop reads the fault controls on
        /// every 10 ms tick, so events would add nothing.
        pub fn open(card: u32) -> Result<Self, KernelError> {
            let file = OpenOptions::new()
                .read(true)
                .write(true)
                .custom_flags(O_CLOEXEC)
                .open(format!("/dev/snd/controlC{card}"))
                .map_err(|e| open_error(e.raw_os_error()))?;
            let k = Macaudio {
                ctl: CtlFd(file),
                elems: None,
                fault_idx: Vec::new(),
                sleeps_id: None,
                switch_id: None,
                mux: None,
                scratch_val: Self::value(elem_id("")),
                scratch_info: Self::elem_info(elem_id(""), 0),
            };
            let id = elem_id(PROTECTION_CONTROL);
            // SAFETY: a valid fd and a pointer to a live, correctly sized ElemId.
            if unsafe { ioctl(k.fd(), ELEM_LOCK, &id as *const ElemId) } < 0 {
                return Err(match errno() {
                    EBUSY => KernelError::Busy,
                    // The card has no "Speaker Protection": not a v2 kernel
                    ENOENT => KernelError::NotV2,
                    // sgv2k2: the lock needs CAP_SYS_ADMIN
                    EPERM => KernelError::Control("lock: EPERM (CAP_SYS_ADMIN is required)".into()),
                    e => KernelError::Control(format!("lock: errno {e}")),
                });
            }
            Ok(k)
        }

        /// Enable the proved V/I paths before the first grant, through the
        /// same control file that owns protection. Other files cannot write
        /// these switches while this file owns the card.
        pub fn enable_sense(&mut self, machine: &crate::machine::Machine) -> Result<usize, KernelError> {
            initialize_sense(self, machine)
        }

        /// Declare whether the engine runs the Mac's own crossover ahead of
        /// the amps (see the module documentation). Call after `open` and
        /// before the first grant. `Ok(false)` on a kernel without the
        /// control.
        pub fn declare_crossover(&mut self, on: bool) -> Result<bool, KernelError> {
            let id = elem_id(CROSSOVER_CONTROL);
            // SAFETY: a valid fd and a pointer to a live, correctly sized ElemId.
            if unsafe { ioctl(self.fd(), ELEM_LOCK, &id as *const ElemId) } < 0 {
                return match errno() {
                    ENOENT => Ok(false),
                    EPERM => Err(KernelError::NotOwner),
                    EBUSY => Err(KernelError::Busy),
                    e => Err(KernelError::Control(format!("lock crossover: errno {e}"))),
                };
            }
            let ctl = &self.ctl;
            Self::reset_value(&mut self.scratch_val, id);
            self.scratch_val.value[0] = i64::from(on);
            // SAFETY: a valid fd and a live, correctly sized ElemValue.
            if unsafe { ioctl(ctl.fd(), ELEM_WRITE, &mut *self.scratch_val as *mut ElemValue) } < 0 {
                return Err(match errno() {
                    EPERM => KernelError::NotOwner,
                    EBUSY => KernelError::Control("crossover: written while granted".into()),
                    e => KernelError::Control(format!("write crossover: errno {e}")),
                });
            }
            if self.read_scratch(id)?.value[0] != i64::from(on) {
                return Err(KernelError::Control("crossover: the kernel kept another value".into()));
            }
            Ok(true)
        }

        /// Open the control device without taking ownership: reads only
        /// (levels, route, faults), for the probe tool. A write fails with
        /// `EPERM`.
        pub fn open_unowned(card: u32) -> Result<Self, KernelError> {
            let file = OpenOptions::new()
                .read(true)
                .write(true)
                .custom_flags(O_CLOEXEC)
                .open(format!("/dev/snd/controlC{card}"))
                .map_err(|e| open_error(e.raw_os_error()))?;
            Ok(Macaudio {
                ctl: CtlFd(file),
                elems: None,
                fault_idx: Vec::new(),
                sleeps_id: None,
                switch_id: None,
                mux: None,
                scratch_val: Self::value(elem_id("")),
                scratch_info: Self::elem_info(elem_id(""), 0),
            })
        }

        fn ensure_elems(&mut self) -> Result<(), KernelError> {
            if self.elems.is_some() {
                return Ok(());
            }
            let ids = self.list()?;
            let indexed = index_elems(ids);
            self.fault_idx = indexed.fault_idx;
            self.sleeps_id = indexed.sleeps_id;
            self.switch_id = indexed.switch_id;
            self.elems = Some(indexed.elems);
            Ok(())
        }

        pub(super) fn elem_info(id: ElemId, item: u32) -> Box<ElemInfo> {
            let mut i =
                Box::new(ElemInfo { id, kind: 0, access: 0, count: 0, owner: 0, value: [0; 16], reserved: [0; 64] });
            // enumerated.item: the item whose name to return
            i.value[0] = u64::from(item) << 32;
            i
        }

        pub(super) fn reset_info(dst: &mut ElemInfo, id: ElemId, item: u32) {
            dst.id = id;
            dst.kind = 0;
            dst.access = 0;
            dst.count = 0;
            dst.owner = 0;
            dst.value = [0; 16];
            dst.value[0] = u64::from(item) << 32;
            dst.reserved = [0; 64];
        }

        fn info_scratch(&mut self, id: ElemId, item: u32) -> Result<&ElemInfo, KernelError> {
            let ctl = &self.ctl;
            Self::reset_info(&mut self.scratch_info, id, item);
            // SAFETY: a valid fd and a live, correctly sized ElemInfo.
            if unsafe { ioctl(ctl.fd(), ELEM_INFO, &mut *self.scratch_info as *mut ElemInfo) } < 0 {
                return Err(KernelError::Control(format!("info {}: errno {}", id_name(&id), errno())));
            }
            Ok(&self.scratch_info)
        }

        fn tlv_ctl(ctl: &CtlFd, numid: u32) -> Option<Vec<u32>> {
            let mut t = Tlv { numid, length: (30 * 4) as u32, tlv: [0; 30] };
            // SAFETY: a valid fd and a live Tlv whose `length` is its payload size.
            if unsafe { ioctl(ctl.fd(), TLV_READ, &mut t as *mut Tlv) } < 0 {
                return None;
            }
            let words = ((t.tlv[1] as usize + 8) / 4).min(30);
            Some(t.tlv[..words].to_vec())
        }

        /// The fd to poll for control events (grant changes, amp faults).
        pub fn fd(&self) -> i32 {
            self.ctl.fd()
        }

        pub(super) fn value(id: ElemId) -> Box<ElemValue> {
            Box::new(ElemValue { id, indirect: 0, value: [0; 128], reserved: [0; 128] })
        }

        pub(super) fn reset_value(dst: &mut ElemValue, id: ElemId) {
            dst.id = id;
            dst.indirect = 0;
            dst.value = [0; 128];
            dst.reserved = [0; 128];
        }

        fn write(&mut self, ms: u32) -> Result<(), KernelError> {
            let ctl = &self.ctl;
            Self::reset_value(&mut self.scratch_val, elem_id(PROTECTION_CONTROL));
            self.scratch_val.value[0] = i64::from(ms);
            // SAFETY: a valid fd and a live, correctly sized ElemValue.
            if unsafe { ioctl(ctl.fd(), ELEM_WRITE, &mut *self.scratch_val as *mut ElemValue) } < 0 {
                return Err(match errno() {
                    ETIMEDOUT => KernelError::Lapsed,
                    EPERM => KernelError::NotOwner,
                    EBUSY => KernelError::Sleeping,
                    EIO => KernelError::AmpIo,
                    e => KernelError::Control(format!("write: errno {e}")),
                });
            }
            Ok(())
        }

        fn read_scratch(&mut self, id: ElemId) -> Result<&ElemValue, KernelError> {
            let ctl = &self.ctl;
            Self::reset_value(&mut self.scratch_val, id);
            // SAFETY: a valid fd and a live, correctly sized ElemValue.
            if unsafe { ioctl(ctl.fd(), ELEM_READ, &mut *self.scratch_val as *mut ElemValue) } < 0 {
                return Err(KernelError::Control(format!("read {}: errno {}", id_name(&id), errno())));
            }
            Ok(&self.scratch_val)
        }

        fn list(&mut self) -> Result<Vec<ElemId>, KernelError> {
            let mut l =
                ElemList { offset: 0, space: 0, used: 0, count: 0, pids: core::ptr::null_mut(), reserved: [0; 50] };
            // SAFETY: a valid fd and a live ElemList with no space: the kernel only counts.
            if unsafe { ioctl(self.fd(), ELEM_LIST, &mut l as *mut ElemList) } < 0 {
                return Err(KernelError::Control(format!("list: errno {}", errno())));
            }
            let mut ids = vec![elem_id(""); l.count as usize];
            l.space = l.count;
            l.pids = ids.as_mut_ptr();
            // SAFETY: pids points at `space` live ElemIds.
            if unsafe { ioctl(self.fd(), ELEM_LIST, &mut l as *mut ElemList) } < 0 {
                return Err(KernelError::Control(format!("list: errno {}", errno())));
            }
            ids.truncate(l.used as usize);
            let ctl = &self.ctl;
            let scratch_info = &mut self.scratch_info;
            Ok(driver_elements(ids, |id| {
                Self::reset_info(scratch_info, id, 0);
                // SAFETY: a valid fd and a live, correctly sized ElemInfo.
                if unsafe { ioctl(ctl.fd(), ELEM_INFO, &mut **scratch_info as *mut ElemInfo) } < 0 {
                    return Err(errno());
                }
                Ok(scratch_info.access)
            }))
        }
    }

    impl SenseControls for Macaudio {
        fn amp_names(&mut self, volume_suffix: &str) -> Result<Vec<String>, KernelError> {
            Ok(self.levels(volume_suffix)?.into_iter().map(|level| level.amp).collect())
        }

        fn sense_enabled(&mut self, name: &str) -> Result<bool, KernelError> {
            let id = elem_id(name);
            let info = self.info_scratch(id, 0)?;
            if info.kind != ELEM_TYPE_BOOLEAN || info.count != 1 {
                return Err(KernelError::Control(format!("{name} is not one boolean switch")));
            }
            match self.read_scratch(id)?.value[0] {
                0 => Ok(false),
                1 => Ok(true),
                value => Err(KernelError::Control(format!("{name} returned invalid boolean {value}"))),
            }
        }

        fn enable_sense_switch(&mut self, name: &str) -> Result<(), KernelError> {
            let ctl = &self.ctl;
            Self::reset_value(&mut self.scratch_val, elem_id(name));
            self.scratch_val.value[0] = 1;
            // SAFETY: the owning fd and a live, correctly sized ElemValue.
            if unsafe { ioctl(ctl.fd(), ELEM_WRITE, &mut *self.scratch_val as *mut ElemValue) } < 0 {
                return Err(KernelError::Control(format!("enable {name}: errno {}", errno())));
            }
            Ok(())
        }
    }

    impl Kernel for Macaudio {
        fn renew(&mut self) -> Result<(), KernelError> {
            self.write(LEASE_MS)
        }
        fn release(&mut self) -> Result<(), KernelError> {
            self.write(0)
        }
        fn granted(&mut self) -> Result<bool, KernelError> {
            Ok(self.read_scratch(elem_id(PROTECTION_CONTROL))?.value[0] == 1)
        }
        fn sleeps(&mut self) -> Result<Option<u32>, KernelError> {
            self.ensure_elems()?;
            let Some(id) = self.sleeps_id else {
                return Ok(None);
            };
            Ok(Some(self.read_scratch(id)?.value[0].clamp(0, i64::from(u32::MAX)) as u32))
        }
        fn faults(&mut self) -> Result<Vec<AmpFault>, KernelError> {
            self.ensure_elems()?;
            let n = self.fault_idx.len();
            let mut out = Vec::with_capacity(n);
            for i in 0..n {
                let (elem_i, amp) = (self.fault_idx[i].0, self.fault_idx[i].1.clone());
                let id = self.elems.as_ref().unwrap()[elem_i].id;
                let v = self.read_scratch(id)?;
                out.push(AmpFault {
                    amp,
                    bits: v.value[0] as u8,
                    events: v.value[1].clamp(0, i64::from(u32::MAX)) as u32,
                    group_off: v.value[2] != 0,
                });
            }
            Ok(out)
        }
        fn levels(&mut self, suffix: &str) -> Result<Vec<AmpLevel>, KernelError> {
            self.ensure_elems()?;
            let len = self.elems.as_ref().unwrap().len();
            let mut out = Vec::new();
            for i in 0..len {
                let (id, amp) = {
                    let e = &self.elems.as_ref().unwrap()[i];
                    let Some(amp) = e.name.strip_suffix(suffix) else { continue };
                    if !amp.is_empty() && !amp.ends_with(' ') {
                        continue;
                    }
                    (e.id, amp.trim_end().to_owned())
                };
                // Always read live ELEM_INFO (to observe snd_soc_limit_volume's
                // current ceiling `max`) and live ELEM_READ (`value`).
                let (kind, min, max) = {
                    let info = self.info_scratch(id, 0)?;
                    (info.kind, info.value[0] as i64, info.value[1] as i64)
                };
                if kind != ELEM_TYPE_INTEGER {
                    continue;
                }
                let value = self.read_scratch(id)?.value[0];
                // Driver dB TLV metadata is immutable while the card is bound;
                // read once per element and cache.
                let ctl = &self.ctl;
                let tlv = cached_tlv(&mut self.elems.as_mut().unwrap()[i], |numid| Self::tlv_ctl(ctl, numid));
                let centi_db = tlv.and_then(|t| db_scale_centi(t, value, min));
                let step_centi_db = tlv.and_then(db_scale_step);
                // the maximum as the driver limits it now (snd_soc_limit_volume)
                let max_centi_db = tlv.and_then(|t| db_scale_centi(t, max, min));
                out.push(AmpLevel { amp, value, centi_db, step_centi_db, max_centi_db });
            }
            Ok(out)
        }
        fn speaker_route(&mut self) -> Result<Option<String>, KernelError> {
            self.ensure_mux()?;
            let Some((id, _)) = self.mux.as_ref().and_then(|m| m.as_ref()) else { return Ok(None) };
            let id = *id;
            // enumerated.item[0]: the low word of the first value
            let item = self.read_scratch(id)?.value[0] as u32;
            let names = &self.mux.as_ref().unwrap().as_ref().unwrap().1;
            Ok(names.get(item as usize).cloned())
        }
        fn set_speaker_route(&mut self, route: &str) -> Result<(), KernelError> {
            self.ensure_mux()?;
            let Some((id, item)) = self
                .mux
                .as_ref()
                .and_then(|m| m.as_ref())
                .map(|(id, names)| (*id, names.iter().position(|n| n == route)))
            else {
                return Err(KernelError::Control(format!("no {SPEAKER_MUX}")));
            };
            let Some(item) = item else {
                return Err(KernelError::Control(format!("{SPEAKER_MUX} has no \"{route}\"")));
            };
            let ctl = &self.ctl;
            Self::reset_value(&mut self.scratch_val, id);
            // enumerated.item[0]: the low word of the first value
            self.scratch_val.value[0] = item as i64;
            // SAFETY: the owning fd and a live, correctly sized ElemValue.
            if unsafe { ioctl(ctl.fd(), ELEM_WRITE, &mut *self.scratch_val as *mut ElemValue) } < 0 {
                return Err(KernelError::Control(format!("write {SPEAKER_MUX}: errno {}", errno())));
            }
            Ok(())
        }
        fn speaker_switch(&mut self) -> Result<Option<bool>, KernelError> {
            self.ensure_elems()?;
            let Some(id) = self.switch_id else { return Ok(None) };
            Ok(Some(self.read_scratch(id)?.value[0] != 0))
        }
        fn speaker_switch_on(&mut self) -> Result<(), KernelError> {
            self.ensure_elems()?;
            let Some(id) = self.switch_id else { return Ok(()) };
            let ctl = &self.ctl;
            Self::reset_value(&mut self.scratch_val, id);
            self.scratch_val.value[0] = 1;
            // SAFETY: the owning fd and a live, correctly sized ElemValue.
            if unsafe { ioctl(ctl.fd(), ELEM_WRITE, &mut *self.scratch_val as *mut ElemValue) } < 0 {
                return Err(KernelError::Control(format!("write {SPEAKER_SWITCH}: errno {}", errno())));
            }
            Ok(())
        }
        fn hold_route(&mut self) -> Result<bool, KernelError> {
            self.ensure_mux()?;
            let Some((id, _)) = self.mux.as_ref().and_then(|m| m.as_ref()) else { return Ok(true) };
            let id = *id;
            // SAFETY: the owning fd and a pointer to a live, correctly sized ElemId.
            if unsafe { ioctl(self.fd(), ELEM_LOCK, &id as *const ElemId) } < 0 {
                return match errno() {
                    EBUSY => Ok(false),
                    e => Err(KernelError::Control(format!("lock {SPEAKER_MUX}: errno {e}"))),
                };
            }
            Ok(true)
        }
        fn free_route(&mut self) -> Result<(), KernelError> {
            self.ensure_mux()?;
            let Some((id, _)) = self.mux.as_ref().and_then(|m| m.as_ref()) else { return Ok(()) };
            let id = *id;
            // SAFETY: the owning fd and a pointer to a live, correctly sized ElemId.
            if unsafe { ioctl(self.fd(), ELEM_UNLOCK, &id as *const ElemId) } < 0 {
                return Err(KernelError::Control(format!("unlock {SPEAKER_MUX}: errno {}", errno())));
            }
            Ok(())
        }
    }

    impl Macaudio {
        /// The mux's id and item names, looked up once.
        fn ensure_mux(&mut self) -> Result<(), KernelError> {
            if self.mux.is_some() {
                return Ok(());
            }
            self.ensure_elems()?;
            let mux_id = self
                .elems
                .as_ref()
                .unwrap()
                .iter()
                .find(|e| e.name == SPEAKER_MUX && e.id.iface == IFACE_MIXER)
                .map(|e| e.id);
            let mut found = None;
            if let Some(id) = mux_id {
                let (kind, items) = {
                    let info = self.info_scratch(id, 0)?;
                    (info.kind, info.value[0] as u32)
                };
                if kind == ELEM_TYPE_ENUMERATED {
                    let mut names = Vec::new();
                    for k in 0..items.min(16) {
                        let i = self.info_scratch(id, k)?;
                        // enumerated.name: 64 bytes after items and item
                        let raw: Vec<u8> = i.value[1..9].iter().flat_map(|w| w.to_le_bytes()).collect();
                        let end = raw.iter().position(|&b| b == 0).unwrap_or(raw.len());
                        names.push(String::from_utf8_lossy(&raw[..end]).into_owned());
                    }
                    found = Some((id, names));
                }
            }
            self.mux = Some(found);
            Ok(())
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_the_drivers_elements_are_listed() {
        use super::alsa::{driver_elements, elem_id, ACCESS_USER};
        let ids: Vec<_> = (0..5).map(|n| super::alsa::ElemId { numid: n, ..elem_id("Speaker Volume") }).collect();
        let kept = driver_elements(ids, |id| match id.numid {
            0 => Ok(0x3),
            1 => Ok(0x3 | ACCESS_USER),
            2 => Err(2), // ENOENT: removed since it was listed
            3 => Err(5), // EIO: for its reader to report
            _ => Ok(0x13),
        });
        assert_eq!(kept.iter().map(|id| id.numid).collect::<Vec<_>>(), [0, 3, 4]);
    }

    #[test]
    fn lease_is_inside_the_kernel_range_and_spans_three_ticks() {
        assert!((LEASE_MIN_MS..=LEASE_MAX_MS).contains(&LEASE_MS));
        assert_eq!(LEASE_MS, 3 * 10);
    }

    #[test]
    fn hard_faults_are_over_temperature_over_current_and_group_off() {
        let f = |bits, group_off| AmpFault { amp: "Left Tweeter".into(), bits, events: 1, group_off };
        assert!(f(AmpFault::OVER_TEMPERATURE, false).hard());
        assert!(f(AmpFault::OVER_CURRENT, false).hard());
        assert!(f(0, true).hard());
        for soft in [
            AmpFault::TDM_CLOCK,
            AmpFault::LIMITER_ACTIVE,
            AmpFault::PVDD_BELOW_INFLECTION,
            AmpFault::LIMITER_MAX_ATTENUATION,
            AmpFault::BOP_INFINITE_HOLD,
            AmpFault::BOP_MUTE,
        ] {
            assert!(!f(soft, false).hard());
        }
    }

    #[test]
    fn recorder_tracks_the_grant() {
        let mut k = Recorder::default();
        assert_eq!(k.granted(), Ok(false));
        k.renew().unwrap();
        assert_eq!(k.granted(), Ok(true));
        k.release().unwrap();
        assert_eq!(k.granted(), Ok(false));
        assert_eq!((k.renewals, k.releases), (1, 1));
    }

    #[cfg(all(target_os = "linux", target_pointer_width = "64"))]
    #[test]
    fn ioctl_numbers_match_the_kernel_uapi() {
        use super::alsa::*;
        // include/uapi/sound/asound.h on a 64-bit kernel
        assert_eq!(core::mem::size_of::<ElemId>(), 64);
        assert_eq!(core::mem::size_of::<ElemValue>(), 1224);
        assert_eq!(core::mem::size_of::<ElemList>(), 80);
        assert_eq!(core::mem::size_of::<ElemInfo>(), 272);
        assert_eq!(ELEM_INFO, 0xc110_5511);
        assert_eq!(TLV_READ, 0xc008_551a);
        assert_eq!(ELEM_LIST, 0xc050_5510);
        assert_eq!(ELEM_READ, 0xc4c8_5512);
        assert_eq!(ELEM_WRITE, 0xc4c8_5513);
        assert_eq!(ELEM_LOCK, 0x4040_5514);
        assert_eq!(ELEM_UNLOCK, 0x4040_5515);
        assert_eq!(SUBSCRIBE_EVENTS, 0xc004_5516);
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn control_names_fit_and_are_nul_terminated() {
        let id = super::alsa::elem_id(PROTECTION_CONTROL);
        assert_eq!(&id.name[..PROTECTION_CONTROL.len()], PROTECTION_CONTROL.as_bytes());
        assert_eq!(id.name[PROTECTION_CONTROL.len()], 0);
        assert_eq!(id.iface, super::alsa::IFACE_MIXER);
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn cached_elems_preindex_faults_sleeps_and_mixer_switch() {
        use super::alsa::{elem_id, index_elems, ElemId, IFACE_MIXER};
        let ids = vec![
            ElemId { numid: 1, iface: 0, ..elem_id(SPEAKER_SWITCH) }, // non-mixer: must not match switch_id
            ElemId { numid: 2, ..elem_id("Left Tweeter Amp Fault Status") },
            ElemId { numid: 3, ..elem_id(SLEEPS_CONTROL) },
            ElemId { numid: 4, iface: IFACE_MIXER, ..elem_id(SPEAKER_SWITCH) },
            ElemId { numid: 5, ..elem_id("Right Woofer 1 Amp Fault Status") },
            ElemId { numid: 6, ..elem_id("Left Tweeter Speaker Volume") },
        ];
        let indexed = index_elems(ids);
        assert_eq!(indexed.elems.len(), 6);
        assert!(indexed.elems.iter().all(|e| e.tlv.is_none()));
        assert_eq!(indexed.fault_idx, vec![(1, "Left Tweeter".to_owned()), (4, "Right Woofer 1".to_owned())]);
        assert_eq!(indexed.sleeps_id.map(|id| id.numid), Some(3));
        assert_eq!(indexed.switch_id.map(|id| id.numid), Some(4));
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn cached_elem_tlv_fetches_once_and_caches_none() {
        use super::alsa::{cached_tlv, elem_id, CachedElem, ElemId};
        let mut with_tlv = CachedElem {
            id: ElemId { numid: 11, ..elem_id("Left Tweeter Amp Gain Volume") },
            name: "Left Tweeter Amp Gain Volume".into(),
            tlv: None,
        };
        let mut calls = 0u32;
        for _ in 0..3 {
            let got = cached_tlv(&mut with_tlv, |numid| {
                assert_eq!(numid, 11);
                calls += 1;
                Some(vec![1, 8, 1100, 50])
            });
            assert_eq!(got, Some(&[1, 8, 1100, 50][..]));
        }
        assert_eq!(calls, 1);

        let mut without_tlv = CachedElem {
            id: ElemId { numid: 12, ..elem_id("Left Tweeter Amp Fault") },
            name: "Left Tweeter Amp Fault".into(),
            tlv: None,
        };
        let mut none_calls = 0u32;
        for _ in 0..3 {
            let got = cached_tlv(&mut without_tlv, |numid| {
                assert_eq!(numid, 12);
                none_calls += 1;
                None
            });
            assert_eq!(got, None);
        }
        assert_eq!(none_calls, 1);
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn scratch_reset_clears_stale_elem_value_and_info_fields() {
        use super::alsa::{elem_id, ElemId, Macaudio};
        let mut val = Macaudio::value(elem_id("Old"));
        val.indirect = 7;
        val.value.fill(0x55aa);
        val.reserved.fill(0xff);
        let new_id = ElemId { numid: 42, ..elem_id("New") };
        Macaudio::reset_value(&mut val, new_id);
        assert_eq!(val.id.numid, 42);
        assert_eq!(val.indirect, 0);
        assert!(val.value.iter().all(|&w| w == 0));
        assert!(val.reserved.iter().all(|&b| b == 0));

        let mut info = Macaudio::elem_info(elem_id("Old"), 9);
        info.kind = 2;
        info.access = 0x1234;
        info.count = 6;
        info.owner = 99;
        info.value.fill(0xdead_beef);
        info.reserved.fill(0xcc);
        Macaudio::reset_info(&mut info, new_id, 3);
        assert_eq!(info.id.numid, 42);
        assert_eq!(info.kind, 0);
        assert_eq!(info.access, 0);
        assert_eq!(info.count, 0);
        assert_eq!(info.owner, 0);
        assert_eq!(info.value[0], 3u64 << 32);
        assert!(info.value[1..].iter().all(|&w| w == 0));
        assert!(info.reserved.iter().all(|&b| b == 0));
    }

    #[test]
    fn db_scale_tlv_levels() {
        // tas2764 "Amp Gain Volume": 11 dB + 0.5 dB a step
        let gain = [1, 8, 1100, 50];
        assert_eq!(db_scale_centi(&gain, 15, 0), Some(1850));
        assert_eq!(db_scale_centi(&gain, 0, 0), Some(1100));
        // tas2764 "Speaker Volume": -100.5 dB + 0.5 dB a step, mute at 0
        let dvc = [1, 8, (-10050i32) as u32, 50 | 0x1_0000];
        assert_eq!(db_scale_centi(&dvc, 201, 0), Some(0));
        assert_eq!(db_scale_centi(&dvc, 0, 0), None);
        assert_eq!(db_scale_centi(&[3, 8, 0, 0], 1, 0), None);
        assert_eq!(db_scale_centi(&gain, -1, 0), None);
        // the step of both, and of the J700's "Speaker Playback Volume"
        // (-63.5 dB + 0.5 dB a step, mute), as each Mac's kernel reports them
        assert_eq!(db_scale_step(&gain), Some(50));
        assert_eq!(db_scale_step(&dvc), Some(50));
        assert_eq!(db_scale_step(&[1, 8, 0xffff_e732, 0x0001_0032]), Some(50));
        // no fixed step: another TLV type, a 0 dB step, a short TLV
        assert_eq!(db_scale_step(&[3, 8, 0, 0]), None);
        assert_eq!(db_scale_step(&[1, 8, 1100, 0x1_0000]), None);
        assert_eq!(db_scale_step(&[1, 4, 1100]), None);
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn a_missing_device_retries_and_a_missing_control_does_not() {
        use super::alsa::open_error;
        assert_eq!(open_error(Some(2)), KernelError::NoDevice);
        assert_eq!(open_error(Some(19)), KernelError::NoDevice);
        assert_eq!(open_error(Some(13)), KernelError::Denied);
        assert!(open_error(Some(13)).retryable());
        assert!(KernelError::Busy.retryable());
        assert!(!KernelError::NotV2.retryable());
        assert!(!KernelError::AmpIo.retryable());
    }

    #[test]
    fn the_healthy_double_follows_the_contract() {
        let mut k = Recorder::healthy(6);
        assert_eq!(k.levels("Speaker Volume").unwrap()[0].value, 0);
        k.renew().unwrap();
        let v = k.levels("Speaker Volume").unwrap();
        assert_eq!((v.len(), v[0].value, v[0].centi_db), (6, 201, Some(0)));
        assert_eq!(k.levels(GAIN_CONTROL_SUFFIX).unwrap()[5].centi_db, Some(1850));
        assert_eq!(k.speaker_route().unwrap().as_deref(), Some("Secondary"));
        assert_eq!(k.faults().unwrap().len(), 6);
    }

    #[cfg(target_os = "linux")]
    mod sense {
        use super::*;
        use crate::machine::{Amp, Machine};
        use std::collections::BTreeMap;

        #[derive(Default)]
        struct Controls {
            amps: Vec<String>,
            switches: BTreeMap<String, bool>,
            writes: Vec<String>,
            reads: usize,
            write_error: bool,
            ineffective_write: bool,
            readback_error: bool,
        }

        impl Controls {
            fn off() -> Self {
                let amps = vec!["Left".to_owned(), "Right".to_owned()];
                let switches =
                    ["Left ISENSE Switch", "Left VSENSE Switch", "Right ISENSE Switch", "Right VSENSE Switch"]
                        .into_iter()
                        .map(|s| (s.to_owned(), false))
                        .collect();
                Self { amps, switches, ..Self::default() }
            }
        }

        impl SenseControls for Controls {
            fn amp_names(&mut self, _: &str) -> Result<Vec<String>, KernelError> {
                self.reads += 1;
                Ok(self.amps.clone())
            }
            fn sense_enabled(&mut self, name: &str) -> Result<bool, KernelError> {
                self.reads += 1;
                if self.readback_error && self.writes.iter().any(|s| s == name) {
                    return Err(KernelError::Control(format!("readback {name}")));
                }
                self.switches.get(name).copied().ok_or_else(|| KernelError::Control(format!("missing {name}")))
            }
            fn enable_sense_switch(&mut self, name: &str) -> Result<(), KernelError> {
                self.writes.push(name.to_owned());
                if self.write_error {
                    return Err(KernelError::Control(format!("write {name}")));
                }
                if !self.ineffective_write {
                    *self.switches.get_mut(name).unwrap() = true;
                }
                Ok(())
            }
        }

        fn machine(amp: Amp) -> Machine {
            Machine { board: "test", card_id: "Test", amps: 2, amp }
        }

        #[test]
        fn enables_both_sense_switches_on_every_amp_and_reads_them_back() {
            let mut c = Controls::off();
            assert_eq!(initialize_sense(&mut c, &machine(Amp::Sn012776)), Ok(4));
            assert!(c.switches.values().all(|on| *on));
            assert_eq!(c.writes.len(), 4);
            assert_eq!(c.reads, 9);
        }

        #[test]
        fn already_enabled_switches_are_not_written() {
            let mut c = Controls::off();
            c.switches.insert("Left ISENSE Switch".into(), true);
            initialize_sense(&mut c, &machine(Amp::Tas2770)).unwrap();
            assert!(c.switches.values().all(|on| *on));
            assert_eq!(c.writes.len(), 3);
            assert!(!c.writes.iter().any(|name| name == "Left ISENSE Switch"));
        }

        #[test]
        fn a_family_without_sense_never_touches_controls() {
            let mut c = Controls::default();
            assert_eq!(initialize_sense(&mut c, &machine(Amp::Max98360a)), Ok(0));
            assert_eq!(c.reads, 0);
            assert!(c.writes.is_empty());
        }

        #[test]
        fn missing_or_duplicate_amps_are_refused_before_writes() {
            for amps in [vec!["Left".into()], vec!["Left".into(), "Left".into()]] {
                let mut c = Controls { amps, ..Controls::off() };
                assert!(initialize_sense(&mut c, &machine(Amp::Sn012776)).is_err());
                assert!(c.writes.is_empty());
            }
        }

        #[test]
        fn all_switches_must_exist_before_any_write() {
            let mut c = Controls::off();
            c.switches.remove("Right VSENSE Switch");
            assert!(initialize_sense(&mut c, &machine(Amp::Sn012776)).is_err());
            assert!(c.writes.is_empty());
        }

        #[test]
        fn a_failed_write_or_readback_refuses_initialization() {
            for mut c in [
                Controls { write_error: true, ..Controls::off() },
                Controls { ineffective_write: true, ..Controls::off() },
                Controls { readback_error: true, ..Controls::off() },
            ] {
                assert!(initialize_sense(&mut c, &machine(Amp::Sn012776)).is_err());
            }
        }
    }
}
