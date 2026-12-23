//! Gathering one tick's [`Observation`] from the plugin's engine page, the
//! speaker PCM's state and the session helper's report, each behind a trait
//! so the loop is tested without hardware.
//!
//! Every check fails closed: a page that is absent, from another layout, or
//! not advancing, a PCM whose owner is unknown, or a missing, stale or
//! future-dated session report is a fault, and the lease is not renewed.
//!
//! A session report counts only while the helper that wrote it is alive
//! (its pid and start time, checked against /proc), and only if it was
//! written after the current engine generation began (the engine page's
//! process changed, the page became valid, or its sequence restarted). A
//! stopped helper's last report, or one from before a PipeWire restart,
//! never grants (lane B6 on the M1 Pro: one 10 ms grant on a stopped
//! helper's report across a PipeWire restart).
//!
//! # Proof that the engine runs
//!
//! The heartbeat must be fresh in every PCM state, Closed included: the
//! lease is never renewed on a page that merely exists. That works because
//! the protect stage runs before the amps are linked: a client stream runs
//! it on PipeWire's dummy driver until the amps' sink joins its graph, and
//! the session helper's link to the hold (a sink with no device) keeps it
//! running while the speakers are wanted. The grant-before-start sequence
//! is:
//!
//! 1. The supervisor owns "Speaker Protection"; the kernel holds the floor.
//! 2. PipeWire instantiates the plugin, which maps the page. A client
//!    stream starts and runs the protect stage on the dummy driver: the
//!    heartbeat advances while the speaker PCM is Closed.
//! 3. Two clean ticks (fresh heartbeat, plugin healthy with the published
//!    parameters, the helper's report fresh with only allowed links, the
//!    speaker mux on the watched PCM, the amps at the operating point) and
//!    the supervisor grants.
//! 4. The session helper sees the grant and links the amps; the amps' sink
//!    opens and prepares the PCM and starts it (the kernel admits the start
//!    because the grant is live), and the driver moves from the dummy driver
//!    to the sink. The graph reactivates across that switch (the page's
//!    frame count restarts) and the heartbeat pauses: lane B2 measured up to
//!    63 ms on the J616s.
//! 5. From then on the grant is renewed while the engine beats and the PCM
//!    is Closed, Setup (OPEN, SETUP), Open (PREPARED) or RUNNING, owned by
//!    the engine's process, or in an XRUN the sink is recovering from
//!    (below). PAUSED, SUSPENDED, an unknown state, or an XRUN that outlasts
//!    the heartbeat bound releases at once, as does any other fault. The
//!    kernel stops the stream, the helper unlinks the amps, the protect
//!    stage falls back to the dummy driver (the hold or the client keeps it
//!    running) and beats again; the sink keeps the PCM PREPARED and retries
//!    its start, and the sequence resumes at 3 from there.
//! 6. With no client stream playing (the helper reports `play=0` once it has
//!    unlinked and suspended the amps and the sense, so both PCMs are
//!    Closed), a clean tick gives the grant back as idle: the kernel floors
//!    the amps and refuses every start, so a closed PCM is never left
//!    granted for anyone to open. The helper then unlinks the hold and the
//!    protect stage stops with the last stream, as macOS stops its speaker
//!    engine; the heartbeat goes stale, which grants nothing while nothing
//!    is wanted, and every other check keeps running (at the idle pace, see
//!    `pace`). The next stream runs the stage again from its first frame,
//!    the report says `play=1`, and the grant comes once the engine has
//!    beaten for two clean ticks; the sequence continues at 4.
//!
//! The heartbeat bound is two quanta plus a tick, plus [`START_GRACE_NS`]
//! where the driver switch happens and nothing can play:
//! - Closed: strict. Anyone could open and start the PCM while it is granted.
//! - Setup (OPEN, SETUP), owned by the engine's process, entered from a
//!   fresh heartbeat (outside sleep or graph settle): grace of
//!   [`PREPARE_GRACE_NS`]. The kernel refuses `SNDRV_PCM_TRIGGER_START`
//!   (`-EBADFD`) until `snd_pcm_prepare` completes and moves the stream to
//!   PREPARED, and `snd_pcm_prepare` runs synchronously on PipeWire's data
//!   thread while the stream stays in SETUP (blocking engine beats for the
//!   driver's prepare duration, e.g. AOP back-end firmware round trips).
//!   Once SETUP finishes, the same pre-prepare beat gets a one-shot handoff
//!   until the first post-prepare beat: at most [`START_GRACE_NS`] while
//!   Open (PREPARED), and once RUNNING is observed, at most the strict
//!   heartbeat bound (`2 quanta + tick`) counted from the last tick that saw
//!   it in Setup/Open (the earliest DMA can have started), so DMA never runs
//!   past that bound without a new beat, however late the first RUNNING
//!   tick lands. Re-entering Setup without a
//!   new beat never resets either deadline, and an already-stale beat
//!   never arms this grace.
//! - Open (PREPARED), owned by the engine's process: + grace. The PCM is
//!   not running, only that process holds it and can start it, and it can
//!   do so only by running the graph, which beats.
//! - Opening (the status read waits behind an open in progress, so the
//!   last proof is Closed and no stream can start until the open returns):
//!   grace of [`OPENING_GRACE_NS`]. The sink's open blocks the graph's data
//!   thread, so the engine cannot beat during it (~190 ms on the J700).
//!   Once that open completes, the same pre-open beat keeps this allowance
//!   for at most [`START_GRACE_NS`], until the first post-open beat. The PCM
//!   reader can see Setup/Open/RUNNING before the graph runs again; reducing
//!   the allowed age at that instant would make the old beat stale
//!   retroactively. This handoff never extends Opening's heartbeat-age
//!   bound, survives a transition only to the engine's own
//!   Setup/Open/RUNNING PCM, and ends at the next beat (or any other PCM
//!   state).
//! - RUNNING: + grace for [`START_GRACE_NS`] after it is first seen running,
//!   strict from then on.
//! - For [`GRANT_GRACE_WINDOW_NS`] after each grant, in any of those states,
//!   the grace is [`GRANT_GRACE_NS`]. Each grant is followed by the helper's
//!   re-link and the driver switch, and lane B2 saw the heartbeat pause there
//!   more than once in the first 200 ms after a re-grant. The PCM checks
//!   (owner, a paused or suspended stream, an XRUN past the strict bound)
//!   are never relaxed by these graces, and with the heartbeat they floor a
//!   stopped or killed engine (B2: 19.6-31.0 ms).
//!
//! An XRUN with the engine's process still the owner is the sink's own
//! recovery: ALSA has stopped the DMA, so nothing plays, and the sink
//! prepares and starts the PCM again on its next wake, within a quantum.
//! Releasing there turned every underrun into a dropout: the kernel refused
//! the restart, and the grant came back two ticks later (J316s, 9-24 ms).
//! Only a start can make it play again, and the kernel admits one only
//! within the lease. So an XRUN is held for at most the heartbeat bound
//! from when it is first seen, with every other check as strict as ever.
//!
//! The stall that caused the XRUN also stops the engine's beats, because
//! both run on the same thread: one that lasts longer than the heartbeat
//! bound (31 ms) was released before the sink could recover, and the settle
//! after the release turned it into 0.3 s of silence (M5 Pro and M5 Max,
//! #380). So an XRUN entered from a fresh heartbeat adds [`XRUN_GRACE_NS`]
//! to both bounds. Each beat gets this once: leaving the XRUN ends it, and a
//! beat that already carried a prepare gets none, so a stream that restarts
//! without the engine cannot collect it again. A beat made during the XRUN
//! gets none either: the graph runs, but the sink does not recover. No bound
//! of a RUNNING PCM changes.
//!
//! A dead or stopped engine therefore releases within one staleness bound,
//! and nothing renews without it.
//!
//! # After a system sleep
//!
//! CLOCK_MONOTONIC does not count the time the system spent suspended, so
//! the engine's last beat before the sleep can look only a tick old at the
//! thaw although the graph has not run since. Granting on that beat let
//! the helper re-link the amps while PipeWire was still restarting its
//! driver: the heartbeat went stale within the grant grace, the lease was
//! released and granted again, and the sink's start failed (EPERM, then
//! EPIPE) until the next resume left all five amps with a bad TDM clock
//! (J316s, s2idle). So after the supervisor sees a sleep
//! ([`Observer::note_sleep`]) the heartbeat counts as stale until the page's
//! sequence advances past the value read on the first tick after it: a beat
//! the engine made after the thaw. Nothing else changes: if no beat comes,
//! no grant comes either.
//!
//! The first grant after a sleep is followed by a longer heartbeat pause
//! than at boot: the helper re-links the amps and the sink opens and
//! prepares the PCM on hardware that has just resumed (J316s, pm_test and
//! s2idle: the engine had beaten after the thaw, the grant came, and the
//! heartbeat was stale ~120 ms later with the PCM prepared, not running).
//! Releasing there made the sink's start fail and the lease flap. So for
//! that grant only, while the PCM is the engine's own and not running
//! (Opening, or Open by the engine's process: nothing reaches the amps), the
//! heartbeat may be up to [`RESUME_GRACE_NS`] old, until the first beat
//! after the grant. RUNNING, Closed, any other owner or state, and every
//! other check stay as strict as ever; once the window passes without a
//! beat, the lease is released as before.
//!
//! # After a graph change
//!
//! A WirePlumber restart under a grant takes the graph down and builds it
//! again: the protect stage stops beating and the supervisor releases.
//! While the graph comes back the engine beats in short runs. Each run gave
//! two clean ticks and a grant, and the next pause or a transient link
//! report ended it again (J413: 17 grants for 10 restarts, each a possible
//! click or gap). So after a fault release on a stale heartbeat or a PCM
//! held by another process ([`Observer::note_fault_release`]) the heartbeat
//! counts as stale until it has been fresh on every tick for
//! [`GRAPH_SETTLE_NS`]. One graph change gives one grant. A stale tick in
//! that time starts the wait again. This only delays a grant: the settle
//! is over before the next grant can come, so it never touches a held
//! lease. Releases on any other fault, and a stream starting from idle,
//! still need just the two clean ticks.

use crate::lease::Observation;

/// What the supervisor reads from the plugin's engine page.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct EngineState {
    pub valid: bool,
    pub pid: u32,
    pub params_crc: u32,
    pub seq: u64,
    /// Frames processed in all, as of `seq`.
    pub frames: u64,
    pub mono_ns: u64,
    pub health: u32,
    /// The most restrictive gain of the active channels in the last record,
    /// as f32 bits. NaN when an active channel's gain is non-finite (a model
    /// the unit no longer trusts, v2-B/engine afcd163): a fault, never "no
    /// attenuation".
    pub min_gain_bits: u32,
}

impl EngineState {
    /// Whether the published gain is a gain: finite and not negative.
    pub fn gain_ok(&self) -> bool {
        let g = f32::from_bits(self.min_gain_bits);
        g.is_finite() && g >= 0.0
    }
}

pub trait EngineView {
    fn read(&mut self) -> EngineState;
}

/// The speaker playback PCM as `/proc/asound/card<N>/pcm<D>p/sub*/status`
/// shows it, every substream folded into one. Owners are process ids
/// (tgid), never thread ids.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PcmState {
    Closed,
    /// Open and being configured or prepared (OPEN, SETUP): ALSA refuses
    /// `SNDRV_PCM_TRIGGER_START` (`-EBADFD`) until `snd_pcm_prepare` moves
    /// the stream to `PREPARED`.
    Setup {
        owner: u32,
    },
    /// Prepared and ready to start (PREPARED).
    Open {
        owner: u32,
    },
    /// Stopped by an underrun (or by the kernel's own withdrawal, which
    /// has already ended the lease). The sink recovers from it with a
    /// prepare and a start; renewed for at most the heartbeat bound.
    Xrun {
        owner: u32,
    },
    /// Open and stopped by anything but a close or an underrun: PAUSED,
    /// SUSPENDED, DISCONNECTED. Never renewed.
    Stopped {
        owner: u32,
    },
    Running {
        owner: u32,
    },
    /// Closed at the last read, and the read since then has been waiting
    /// behind an open in progress (the status read takes the PCM's
    /// open_mutex). No stream can start before that open returns; the read
    /// that follows proves its owner. Only the supervisor's snapshot view
    /// makes this state, never a `/proc` parse.
    Opening,
    /// Not readable, or not read recently enough: no proof of anything.
    Unknown,
}

impl PcmState {
    /// Packed for a lock-free snapshot: kind in the high bits, owner low.
    pub fn pack(self) -> u64 {
        let (k, o) = match self {
            PcmState::Closed => (0u64, 0),
            PcmState::Open { owner } => (1, owner),
            PcmState::Stopped { owner } => (2, owner),
            PcmState::Running { owner } => (3, owner),
            PcmState::Unknown => (4, 0),
            PcmState::Xrun { owner } => (5, owner),
            PcmState::Opening => (6, 0),
            PcmState::Setup { owner } => (7, owner),
        };
        k << 32 | u64::from(o)
    }

    pub fn unpack(v: u64) -> PcmState {
        let owner = v as u32;
        match v >> 32 {
            0 => PcmState::Closed,
            1 => PcmState::Open { owner },
            2 => PcmState::Stopped { owner },
            3 => PcmState::Running { owner },
            5 => PcmState::Xrun { owner },
            6 => PcmState::Opening,
            7 => PcmState::Setup { owner },
            _ => PcmState::Unknown,
        }
    }

    pub fn owner(self) -> Option<u32> {
        match self {
            PcmState::Setup { owner }
            | PcmState::Open { owner }
            | PcmState::Xrun { owner }
            | PcmState::Stopped { owner }
            | PcmState::Running { owner } => Some(owner),
            _ => None,
        }
    }
}

pub trait PcmView {
    fn read(&mut self) -> PcmState;
}

/// What the per-user session helper reports about the PipeWire graph: the
/// link set to the speaker sink and sense ports, the carrier stream's
/// volume, and when (CLOCK_MONOTONIC) it looked.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SessionReport {
    pub present: bool,
    pub links_ok: bool,
    pub carrier_ok: bool,
    pub mono_ns: u64,
    /// The writer, as the report names it: pid and start time (clock ticks
    /// since boot, `/proc/<pid>/stat` field 22).
    pub helper: Option<(u32, u64)>,
    /// Set by the view: that process is alive, is the one that started at
    /// that time, and is the session user's.
    pub helper_alive: bool,
    /// The wiring the protect stage was built with (its `sgv2.wiring`), as
    /// the helper read it from the graph.
    pub wiring: Option<u64>,
    /// Whether a client stream plays into the protect stage (`play=`). A
    /// helper that does not report it always wants the speakers.
    pub demand: bool,
}

pub trait SessionView {
    fn read(&mut self) -> SessionReport;
}

/// The largest graph quantum the heartbeat bound accepts (PipeWire's
/// default `clock.max-quantum`). A page claiming more is not fresh.
pub const MAX_QUANTUM: u64 = 2048;
/// How old the helper's report may be. It bounds only the links and carrier
/// checks, which guard against a foreign link in the graph. The writer's
/// liveness is checked separately and strictly (a dead or replaced helper
/// counts at once), and so are the engine heartbeat, the PCM state and its
/// owner, which protect the speakers. The helper writes on every link
/// change and every 50 ms; 500 ms rides out a helper starved by desktop
/// load (J616s, full-volume YouTube with a busy browser: a missed 50 ms
/// window went past the old 100 ms bound and dropped the audio).
pub const SESSION_STALE_NS: u64 = 500_000_000;
/// How far in the future a session report may be dated. The helper and
/// the supervisor read the same CLOCK_MONOTONIC and the supervisor reads its
/// clock after the file, so a report is never ahead: 1 ms is slack only.
pub const SESSION_SKEW_NS: u64 = 1_000_000;
/// Extra heartbeat age tolerated while PipeWire moves the protect stage from
/// the dummy driver to the amps' sink: while the PCM is open but not
/// running, and for this long after it starts running. Steady state (RUNNING
/// after that, or Closed) has none.
pub const START_GRACE_NS: u64 = 50_000_000;
/// How long after a grant [`GRANT_GRACE_NS`] applies.
pub const GRANT_GRACE_WINDOW_NS: u64 = 250_000_000;
/// Extra heartbeat age tolerated just after a grant (not added to
/// [`START_GRACE_NS`]: the larger of the two applies).
pub const GRANT_GRACE_NS: u64 = 100_000_000;
/// Extra heartbeat age tolerated while the speaker PCM is [`PcmState::Opening`]
/// (and [`START_GRACE_NS`] once it is open): the sink's open blocks the
/// graph's data thread, so the engine cannot beat, and nothing can play
/// until the open returns. The J700's first open after a grant takes about
/// 190 ms; the supervisor's view keeps Opening for at most this long.
pub const OPENING_GRACE_NS: u64 = 500_000_000;
/// Extra heartbeat age tolerated while the engine's own PCM is in
/// [`PcmState::Setup`] (`OPEN`/`SETUP`, where `snd_pcm_prepare` runs
/// synchronously on the graph's data thread and the kernel refuses
/// `SNDRV_PCM_TRIGGER_START` with `-EBADFD`). Same ceiling as
/// [`OPENING_GRACE_NS`]: a wedged audio server still releases within half a
/// second, while driver/firmware prepare round trips do not read as an
/// engine stall.
pub const PREPARE_GRACE_NS: u64 = OPENING_GRACE_NS;
/// Extra heartbeat age, and extra time in the state, tolerated while the
/// engine's own PCM is in an XRUN entered from a fresh heartbeat. ALSA has
/// stopped the DMA, so nothing plays (see the module notes).
pub const XRUN_GRACE_NS: u64 = 100_000_000;
/// Extra heartbeat age tolerated, after the first grant that follows a
/// system sleep, while the engine's PCM is opening or open but not running
/// and the engine has not beaten since that grant (see the module notes).
pub const RESUME_GRACE_NS: u64 = 500_000_000;
/// After a system sleep the heartbeat counts as fresh only once the engine
/// has beaten steadily (every tick fresh) for this long: PipeWire resyncs
/// its graph and drivers in the first moments after the thaw.
pub const RESUME_SETTLE_NS: u64 = 500_000_000;
/// After a fault release on a stale heartbeat or a foreign PCM owner (the
/// graph changed under the grant), the heartbeat counts as fresh only once
/// the engine has beaten steadily (every tick fresh) for this long.
pub const GRAPH_SETTLE_NS: u64 = 300_000_000;

/// Freshness bound while the engine runs: two unit quanta (the
/// architecture's "at most 2 quanta stale") plus one supervisor tick.
pub fn stale_ns(quantum_frames: u64, rate: u32, tick_ns: u64) -> u64 {
    2 * quantum_frames * 1_000_000_000 / rate.max(1) as u64 + tick_ns
}

pub struct Observer {
    pub expected_params_crc: u32,
    pub rate: u32,
    pub tick_ns: u64,
    last_seq: Option<u64>,
    last_seq_before: Option<u64>,
    /// The engine's process and validity, to see a new generation.
    engine_pid: Option<(u32, bool)>,
    /// When the current engine generation was first seen.
    generation_ns: Option<u64>,
    session_why: &'static str,
    last_frames: u64,
    /// When the sequence was last seen to advance.
    last_advance_ns: Option<u64>,
    /// The graph quantum, from frames over beats between two advances.
    quantum: Option<u64>,
    was_running: bool,
    grace_until: Option<u64>,
    /// The engine beat seen while Opening, and the one-shot deadline for
    /// handing it to Setup/Open/RUNNING. Cleared on a new beat or any other
    /// state.
    opening_beat: Option<(u32, u64)>,
    opening_handoff_until: Option<u64>,
    /// The engine pid whose heartbeat was fresh on the previous tick (outside
    /// sleep/graph settle), so entering Setup cannot resurrect a stale beat.
    last_fresh_engine: Option<u32>,
    /// The engine beat `(pid, seq)` active when Setup was entered from a fresh
    /// heartbeat, plus its one-shot handoff deadlines once Setup finishes.
    prepare_beat: Option<(u32, u64)>,
    prepare_handoff_until: Option<u64>,
    prepare_running_since: Option<u64>,
    /// The last tick that saw the handoff's PCM in Setup/Open: DMA can have
    /// started right after it, so the running window counts from there.
    prepare_stopped_ns: u64,
    /// When the current XRUN was first seen.
    xrun_since: Option<u64>,
    /// The engine beat `(pid, seq)` that has had its [`XRUN_GRACE_NS`], and
    /// whether the XRUN it was given for is over.
    xrun_beat: Option<(u32, u64)>,
    xrun_left: bool,
    granted_at: Option<u64>,
    /// The wiring the self-check proved; a graph built with any other is
    /// not the protected path.
    expected_wiring: Option<u64>,
    /// The last fresh report's wiring, when it was not the expected one.
    wrong_wiring: Option<Option<u64>>,
    /// After a system sleep: `Some(None)` until the next tick reads the
    /// page, then `Some(Some(seq))` until the sequence passes that value.
    after_sleep: Option<Option<u64>>,
    /// After the first post-sleep beat: since when every tick was fresh.
    settle_since: Option<u64>,
    /// The last tick's PCM state and heartbeat age, for the release log.
    last_pcm: Option<PcmState>,
    last_beat_age_ns: Option<u64>,
    /// A sleep happened and no grant has followed it yet.
    sleep_before_grant: bool,
    /// The first grant after a sleep: when, and the sequence at that tick.
    resume_grant: Option<(u64, u64)>,
    /// The last tick proved the engine's sense input (see
    /// [`Observer::sense_proven`]).
    sense_proven: bool,
    /// After a fault release that changed the graph: `Some(None)` until the
    /// heartbeat is fresh, then `Some(Some(since))` while every tick stays
    /// fresh, until [`GRAPH_SETTLE_NS`] has passed.
    graph_settle: Option<Option<u64>>,
}

impl Observer {
    pub fn new(expected_params_crc: u32, rate: u32, tick_ns: u64) -> Self {
        Observer {
            expected_params_crc,
            rate,
            tick_ns,
            last_seq: None,
            last_seq_before: None,
            engine_pid: None,
            generation_ns: None,
            session_why: "",
            last_frames: 0,
            last_advance_ns: None,
            quantum: None,
            was_running: false,
            grace_until: None,
            opening_beat: None,
            opening_handoff_until: None,
            last_fresh_engine: None,
            prepare_beat: None,
            prepare_handoff_until: None,
            prepare_running_since: None,
            prepare_stopped_ns: 0,
            xrun_since: None,
            xrun_beat: None,
            xrun_left: false,
            granted_at: None,
            expected_wiring: None,
            wrong_wiring: None,
            after_sleep: None,
            settle_since: None,
            last_pcm: None,
            last_beat_age_ns: None,
            sleep_before_grant: false,
            resume_grant: None,
            sense_proven: false,
            graph_settle: None,
        }
    }

    /// Whether the last tick proved that the engine's sense ports carry the
    /// sense input the self-check verified: the page is valid and runs the
    /// expected blob, and a fresh report from the live session helper says
    /// the protect stage was built with the proven wiring, nothing but the
    /// sense node feeds its sense ports (in order), and the sense node is at
    /// unity. The engine's health is not part of it: a unit whose release
    /// gates mute it (an unqualified LSID companion) still has a proven
    /// sense input. With no expected wiring nothing is proven.
    pub fn sense_proven(&self) -> bool {
        self.sense_proven
    }

    /// The system slept since the last tick (the kernel's suspend counters
    /// or CLOCK_BOOTTIME ran ahead of CLOCK_MONOTONIC): no beat from before
    /// it counts as fresh (see the module notes).
    pub fn note_sleep(&mut self) {
        self.after_sleep = Some(None);
        self.settle_since = None;
        self.sleep_before_grant = true;
        self.resume_grant = None;
    }

    /// Whether the heartbeat is held stale for a beat made after a sleep.
    pub fn waiting_after_sleep(&self) -> bool {
        self.after_sleep.is_some() || self.settle_since.is_some()
    }

    /// The last tick's speaker PCM state and engine heartbeat age (ms), for
    /// the release log.
    pub fn last_tick(&self) -> (Option<PcmState>, Option<u64>) {
        (self.last_pcm, self.last_beat_age_ns.map(|a| a / 1_000_000))
    }

    /// The wiring a fresh session report named, when it is not the one the
    /// self-check proved (`Some(None)`: it named none), for the journal.
    pub fn wrong_wiring(&self) -> Option<Option<u64>> {
        self.wrong_wiring
    }

    /// Links count only while the session helper reports this wiring.
    pub fn expect_wiring(&mut self, wiring: u64) {
        self.expected_wiring = Some(wiring);
    }

    /// The supervisor released on a fault (`why`). A stale heartbeat or a
    /// PCM held by another process means the graph changed under the
    /// grant: the next grant waits until the engine has beaten steadily for
    /// [`GRAPH_SETTLE_NS`] (see the module notes). Any other fault keeps
    /// the plain two clean ticks.
    pub fn note_fault_release(&mut self, why: &Observation) {
        if !why.heartbeat_fresh || !why.pcm_owner_ok {
            self.graph_settle = Some(None);
        }
    }

    /// Whether the heartbeat is held stale while the graph settles after a
    /// fault release.
    pub fn graph_settling(&self) -> bool {
        self.graph_settle.is_some()
    }

    /// The supervisor granted at `now_ns`: the re-link and driver switch
    /// that follow get [`GRANT_GRACE_NS`].
    pub fn note_grant(&mut self, now_ns: u64) {
        self.granted_at = Some(now_ns);
        if std::mem::take(&mut self.sleep_before_grant) {
            self.resume_grant = self.last_seq.map(|seq| (now_ns, seq));
        }
    }

    /// Why the last tick's session report did not hold ("" if it did): for
    /// the release log.
    pub fn session_why(&self) -> &'static str {
        self.session_why
    }

    /// The current heartbeat staleness bound, once the quantum is known.
    pub fn bound_ns(&self) -> Option<u64> {
        self.quantum.map(|q| stale_ns(q, self.rate, self.tick_ns))
    }

    /// One tick. `clock` is read after the page, the PCM and the report, so
    /// a beat that lands between the reads is never dated in the future.
    pub fn observe(
        &mut self,
        clock: &mut dyn FnMut() -> u64,
        engine: &mut dyn EngineView,
        pcm: &mut dyn PcmView,
        session: &mut dyn SessionView,
    ) -> Observation {
        let e = engine.read();
        let p = pcm.read();
        let s = session.read();
        let now_ns = clock();
        let plugin_ok = e.valid
            && e.params_crc == self.expected_params_crc
            && e.health & sgv2_core::Health::FAILSAFE == 0
            && e.health & sgv2_core::Health::NO_PARAMS == 0
            && e.gain_ok();

        self.last_seq_before = self.last_seq;
        match self.last_seq {
            Some(l) if e.seq > l => {
                let beats = e.seq - l;
                // a reactivated graph restarts the frame count: keep the
                // quantum learnt so far and learn again from the next beat
                if let Some(q) = e.frames.checked_sub(self.last_frames).filter(|f| *f > 0).map(|f| f / beats) {
                    self.quantum = Some(q);
                }
                self.last_advance_ns = Some(now_ns);
            }
            Some(l) if e.seq < l => {
                // a new page or a restarted plugin: start over
                self.quantum = None;
                self.last_advance_ns = None;
            }
            _ => {}
        }
        self.last_seq = Some(e.seq);
        self.last_frames = e.frames;
        // after a sleep, only a beat made after the first post-sleep read counts
        let held_after_sleep = match self.after_sleep {
            Some(None) => {
                self.after_sleep = Some(Some(e.seq));
                true
            }
            Some(Some(floor)) if e.valid && e.seq > floor => {
                // a beat after the thaw: now it must keep beating for a while
                self.after_sleep = None;
                self.settle_since = None;
                true
            }
            Some(Some(floor)) => {
                // a restarted page counts again from its own sequence
                if e.seq < floor {
                    self.after_sleep = Some(Some(e.seq));
                }
                true
            }
            None => false,
        };

        let restarted = self.last_seq_before.is_some_and(|l| e.seq < l);
        let owned_by_engine = |owner: u32| e.valid && owner != 0 && owner == e.pid;
        let strict_fresh = e.valid
            && self.quantum.filter(|q| (1..=MAX_QUANTUM).contains(q)).is_some_and(|q| {
                let strict = stale_ns(q, self.rate, self.tick_ns);
                self.last_advance_ns.is_some_and(|t| now_ns.saturating_sub(t) <= strict)
                    && e.mono_ns <= now_ns
                    && now_ns - e.mono_ns <= strict
            });
        let settling_now = held_after_sleep || self.settle_since.is_some() || self.graph_settle.is_some();
        let running_window = self
            .quantum
            .filter(|q| (1..=MAX_QUANTUM).contains(q))
            .map(|q| stale_ns(q, self.rate, self.tick_ns))
            .unwrap_or(0);

        let closed = matches!(p, PcmState::Closed);
        let running = matches!(p, PcmState::Running { .. });
        if running && !self.was_running {
            self.grace_until = Some(now_ns + START_GRACE_NS);
        }
        if !running {
            self.grace_until = None;
        }
        self.was_running = running;
        let opening_handoff = match p {
            PcmState::Opening => {
                self.opening_beat = e.valid.then_some((e.pid, e.seq));
                self.opening_handoff_until = None;
                0
            }
            PcmState::Setup { owner } | PcmState::Open { owner } | PcmState::Running { owner }
                if owned_by_engine(owner) && self.opening_beat == Some((e.pid, e.seq)) =>
            {
                let until = *self.opening_handoff_until.get_or_insert(now_ns.saturating_add(START_GRACE_NS));
                if now_ns < until {
                    OPENING_GRACE_NS
                } else {
                    self.opening_beat = None;
                    self.opening_handoff_until = None;
                    0
                }
            }
            _ => {
                self.opening_beat = None;
                self.opening_handoff_until = None;
                0
            }
        };
        // before prepare_grace, which forgets its beat in an XRUN
        let xrun_grace = match p {
            PcmState::Xrun { owner } if owned_by_engine(owner) && !settling_now => {
                let beat = Some((e.pid, e.seq));
                if self.xrun_beat == beat {
                    if self.xrun_left {
                        0
                    } else {
                        XRUN_GRACE_NS
                    }
                } else if self.xrun_since.is_none()
                    && self.prepare_beat != beat
                    && (strict_fresh || (!restarted && self.last_fresh_engine == Some(e.pid)))
                {
                    self.xrun_beat = beat;
                    self.xrun_left = false;
                    XRUN_GRACE_NS
                } else {
                    0
                }
            }
            _ => {
                self.xrun_left = true;
                0
            }
        };
        let prepare_grace = match p {
            PcmState::Setup { owner } if owned_by_engine(owner) && !settling_now => {
                if self.prepare_beat == Some((e.pid, e.seq)) {
                    let handoff_ok = self.prepare_handoff_until.is_none_or(|u| now_ns < u);
                    let run_ok =
                        self.prepare_running_since.is_none_or(|r0| now_ns.saturating_sub(r0) <= running_window);
                    if handoff_ok && run_ok {
                        PREPARE_GRACE_NS
                    } else {
                        self.prepare_beat = None;
                        self.prepare_handoff_until = None;
                        self.prepare_running_since = None;
                        0
                    }
                } else if strict_fresh || (!restarted && self.last_fresh_engine == Some(e.pid)) {
                    self.prepare_beat = Some((e.pid, e.seq));
                    self.prepare_handoff_until = None;
                    self.prepare_running_since = None;
                    PREPARE_GRACE_NS
                } else {
                    self.prepare_beat = None;
                    self.prepare_handoff_until = None;
                    self.prepare_running_since = None;
                    0
                }
            }
            PcmState::Open { owner }
                if owned_by_engine(owner) && !settling_now && self.prepare_beat == Some((e.pid, e.seq)) =>
            {
                let until = *self.prepare_handoff_until.get_or_insert(now_ns.saturating_add(START_GRACE_NS));
                let run_ok = self.prepare_running_since.is_none_or(|r0| now_ns.saturating_sub(r0) <= running_window);
                if now_ns < until && run_ok {
                    PREPARE_GRACE_NS
                } else {
                    self.prepare_beat = None;
                    self.prepare_handoff_until = None;
                    self.prepare_running_since = None;
                    0
                }
            }
            PcmState::Running { owner }
                if owned_by_engine(owner) && !settling_now && self.prepare_beat == Some((e.pid, e.seq)) =>
            {
                let until = *self.prepare_handoff_until.get_or_insert(now_ns.saturating_add(START_GRACE_NS));
                if self.prepare_running_since.is_some() || now_ns < until {
                    let run0 = *self.prepare_running_since.get_or_insert(self.prepare_stopped_ns);
                    if now_ns.saturating_sub(run0) <= running_window {
                        PREPARE_GRACE_NS
                    } else {
                        self.prepare_beat = None;
                        self.prepare_handoff_until = None;
                        self.prepare_running_since = None;
                        0
                    }
                } else {
                    self.prepare_beat = None;
                    self.prepare_handoff_until = None;
                    self.prepare_running_since = None;
                    0
                }
            }
            _ => {
                self.prepare_beat = None;
                self.prepare_handoff_until = None;
                self.prepare_running_since = None;
                0
            }
        };
        if prepare_grace > 0 && matches!(p, PcmState::Setup { .. } | PcmState::Open { .. }) {
            self.prepare_stopped_ns = now_ns;
        }
        let start_grace = match p {
            PcmState::Opening => OPENING_GRACE_NS,
            PcmState::Open { .. } => START_GRACE_NS,
            PcmState::Running { .. } if self.grace_until.is_some_and(|t| now_ns < t) => START_GRACE_NS,
            _ => 0,
        };
        let grant_grace = match self.granted_at {
            Some(t) if now_ns.saturating_sub(t) < GRANT_GRACE_WINDOW_NS => GRANT_GRACE_NS,
            _ => {
                self.granted_at = None;
                0
            }
        };
        // the first grant after a sleep: the engine's own PCM, not running,
        // until the first beat after the grant or the window ends
        let resume_grace = match self.resume_grant {
            Some((t, seq0)) if e.valid && e.seq == seq0 && now_ns.saturating_sub(t) < RESUME_GRACE_NS => match p {
                PcmState::Opening => RESUME_GRACE_NS,
                PcmState::Setup { owner } | PcmState::Open { owner } if owner != 0 && owner == e.pid => RESUME_GRACE_NS,
                _ => 0,
            },
            _ => {
                self.resume_grant = None;
                0
            }
        };
        let grace =
            start_grace.max(grant_grace).max(opening_handoff).max(prepare_grace).max(resume_grace).max(xrun_grace);

        let heartbeat_fresh = match self.quantum.filter(|q| (1..=MAX_QUANTUM).contains(q)) {
            Some(q) => {
                let bound = stale_ns(q, self.rate, self.tick_ns) + grace;
                let advanced = self.last_advance_ns.is_some_and(|t| now_ns.saturating_sub(t) <= bound);
                let recent = e.mono_ns <= now_ns && now_ns - e.mono_ns <= bound;
                e.valid && advanced && recent
            }
            None => false,
        };
        self.last_pcm = Some(p);
        self.last_beat_age_ns = self.last_advance_ns.map(|t| now_ns.saturating_sub(t));
        // after a sleep: fresh only once every tick has been fresh for RESUME_SETTLE_NS
        let settling = if held_after_sleep {
            if self.after_sleep.is_none() {
                if heartbeat_fresh {
                    self.settle_since = Some(now_ns);
                } else {
                    self.after_sleep = Some(Some(e.seq));
                }
            }
            true
        } else if let Some(t0) = self.settle_since {
            if !heartbeat_fresh {
                self.settle_since = None;
                self.after_sleep = Some(Some(e.seq));
                true
            } else if now_ns.saturating_sub(t0) >= RESUME_SETTLE_NS {
                self.settle_since = None;
                false
            } else {
                true
            }
        } else {
            false
        };
        // after a fault release that changed the graph: fresh only once
        // every tick has been fresh for GRAPH_SETTLE_NS
        let graph_settling = match self.graph_settle {
            None => false,
            Some(_) if !heartbeat_fresh => {
                self.graph_settle = Some(None);
                true
            }
            Some(None) => {
                self.graph_settle = Some(Some(now_ns));
                true
            }
            Some(Some(t0)) if now_ns.saturating_sub(t0) >= GRAPH_SETTLE_NS => {
                self.graph_settle = None;
                false
            }
            Some(Some(_)) => true,
        };
        let heartbeat_fresh = heartbeat_fresh && !settling && !graph_settling;
        self.last_fresh_engine = (heartbeat_fresh && e.valid && e.pid != 0).then_some(e.pid);
        // only the plugin's host process may hold the speaker PCM
        let pcm_owner_ok = match p.owner() {
            Some(owner) => owner == e.pid && e.pid != 0,
            None => closed || matches!(p, PcmState::Opening),
        };
        // an underrun the sink recovers from, for at most the heartbeat bound
        // (and the grace, if this beat has it)
        if matches!(p, PcmState::Xrun { .. }) {
            self.xrun_since.get_or_insert(now_ns);
        } else {
            self.xrun_since = None;
        }
        let recovering = match (self.xrun_since, self.quantum.filter(|q| (1..=MAX_QUANTUM).contains(q))) {
            (Some(t), Some(q)) => now_ns.saturating_sub(t) <= stale_ns(q, self.rate, self.tick_ns) + xrun_grace,
            _ => false,
        };
        let pcm_state_ok = matches!(
            p,
            PcmState::Closed
                | PcmState::Opening
                | PcmState::Setup { .. }
                | PcmState::Open { .. }
                | PcmState::Running { .. }
        ) || recovering;
        // A new engine generation: another process, a page that became
        // valid, or a sequence that restarted.
        if self.engine_pid != Some((e.pid, e.valid)) || restarted || self.generation_ns.is_none() {
            if self.engine_pid != Some((e.pid, e.valid)) || restarted {
                self.generation_ns = Some(now_ns);
            }
            self.generation_ns.get_or_insert(now_ns);
            self.engine_pid = Some((e.pid, e.valid));
        }
        let generation = self.generation_ns.unwrap_or(now_ns);
        self.session_why = if !s.present {
            "no report (missing, unreadable or malformed)"
        } else if !s.helper_alive {
            "writer not vouched alive (pid/start check)"
        } else if s.mono_ns < generation {
            "written before this engine generation"
        } else if s.mono_ns > now_ns.saturating_add(SESSION_SKEW_NS) {
            "dated in the future"
        } else if now_ns.saturating_sub(s.mono_ns) > SESSION_STALE_NS {
            "stale"
        } else if !s.links_ok || !s.carrier_ok {
            "the helper reports links or carrier not ok"
        } else {
            ""
        };
        let session_fresh = s.present
            && s.helper_alive
            && s.mono_ns >= generation
            && s.mono_ns <= now_ns.saturating_add(SESSION_SKEW_NS)
            && now_ns.saturating_sub(s.mono_ns) <= SESSION_STALE_NS;
        let wiring_ok = self.expected_wiring.is_none_or(|w| s.wiring == Some(w));
        if session_fresh {
            self.wrong_wiring = (!wiring_ok).then_some(s.wiring);
        }
        self.sense_proven = e.valid
            && e.params_crc == self.expected_params_crc
            && self.expected_wiring.is_some()
            && session_fresh
            && wiring_ok
            && s.links_ok
            && s.carrier_ok;
        Observation {
            heartbeat_fresh,
            plugin_ok,
            links_ok: session_fresh && s.links_ok && wiring_ok,
            carrier_ok: session_fresh && s.carrier_ok,
            pcm_owner_ok,
            pcm_state_ok,
            pcm_closed: closed,
            // the supervisor fills these from the kernel
            route_ok: false,
            amps_ok: false,
            demand: session_fresh && s.demand,
        }
    }
}

/// Parse the `/proc` status text of a playback substream. The owner is the
/// opening thread's id, as the kernel prints it (`task_pid(current)`).
pub fn parse_pcm_status(text: &str) -> PcmState {
    let t = text.trim();
    if t == "closed" {
        return PcmState::Closed;
    }
    let mut state = None;
    let mut owner = None;
    for line in t.lines() {
        let (k, v) = match line.split_once(':') {
            Some(kv) => kv,
            None => continue,
        };
        match k.trim() {
            "state" => state = Some(v.trim().to_string()),
            "owner_pid" => owner = v.trim().parse::<u32>().ok(),
            _ => {}
        }
    }
    match (state.as_deref(), owner) {
        (Some("RUNNING" | "DRAINING"), Some(o)) => PcmState::Running { owner: o },
        (Some("OPEN" | "SETUP"), Some(o)) => PcmState::Setup { owner: o },
        (Some("PREPARED"), Some(o)) => PcmState::Open { owner: o },
        (Some("XRUN"), Some(o)) => PcmState::Xrun { owner: o },
        (Some(_), Some(o)) => PcmState::Stopped { owner: o },
        _ => PcmState::Unknown,
    }
}

/// Map a state's owner from a thread id to its process id with `tgid`; an
/// owner that cannot be mapped is Unknown.
pub fn owner_to_tgid(state: PcmState, tgid: &mut dyn FnMut(u32) -> Option<u32>) -> PcmState {
    match state {
        PcmState::Setup { owner } => tgid(owner).map_or(PcmState::Unknown, |o| PcmState::Setup { owner: o }),
        PcmState::Open { owner } => tgid(owner).map_or(PcmState::Unknown, |o| PcmState::Open { owner: o }),
        PcmState::Xrun { owner } => tgid(owner).map_or(PcmState::Unknown, |o| PcmState::Xrun { owner: o }),
        PcmState::Stopped { owner } => tgid(owner).map_or(PcmState::Unknown, |o| PcmState::Stopped { owner: o }),
        PcmState::Running { owner } => tgid(owner).map_or(PcmState::Unknown, |o| PcmState::Running { owner: o }),
        s => s,
    }
}

/// The `Tgid:` line of `/proc/<tid>/status`.
pub fn parse_tgid(status: &str) -> Option<u32> {
    status.lines().find_map(|l| l.strip_prefix("Tgid:")).and_then(|v| v.trim().parse().ok())
}

/// Fold every substream of the speaker PCM into one state. The worst state
/// wins (Unknown, then Stopped, Xrun, Running, Open, Setup, Opening, Closed),
/// and two different owners are a foreign opener (owner 0, which never
/// matches the plugin).
pub fn combine(states: &[PcmState]) -> PcmState {
    fn rank(x: PcmState) -> u8 {
        match x {
            PcmState::Closed => 0,
            PcmState::Opening => 1,
            PcmState::Setup { .. } => 2,
            PcmState::Open { .. } => 3,
            PcmState::Running { .. } => 4,
            PcmState::Xrun { .. } => 5,
            PcmState::Stopped { .. } => 6,
            PcmState::Unknown => 7,
        }
    }
    let mut out = PcmState::Closed;
    let mut owner: Option<u32> = None;
    for &s in states {
        if let Some(o) = s.owner() {
            owner = Some(match owner {
                Some(prev) if prev != o => 0,
                _ => o,
            });
        }
        if rank(s) > rank(out) {
            out = s;
        }
    }
    let o = owner.unwrap_or(0);
    match out {
        PcmState::Setup { .. } => PcmState::Setup { owner: o },
        PcmState::Open { .. } => PcmState::Open { owner: o },
        PcmState::Xrun { .. } => PcmState::Xrun { owner: o },
        PcmState::Stopped { .. } => PcmState::Stopped { owner: o },
        PcmState::Running { .. } => PcmState::Running { owner: o },
        s => s,
    }
}

/// A playback PCM's `/proc/asound/card<N>/pcm<D>p/info`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PcmInfo {
    pub card: u32,
    pub device: u32,
    pub playback: bool,
    /// The front-end's name, without the " (*)" ASoC adds.
    pub id: String,
    pub subdevices: u32,
}

pub fn parse_pcm_info(text: &str) -> Option<PcmInfo> {
    let get = |k: &str| {
        text.lines().find_map(|l| l.split_once(':').filter(|(a, _)| a.trim() == k).map(|(_, v)| v.trim().to_owned()))
    };
    let id = get("id")?;
    let id = id.strip_suffix("(*)").map(str::trim_end).unwrap_or(&id).to_owned();
    Some(PcmInfo {
        card: get("card")?.parse().ok()?,
        device: get("device")?.parse().ok()?,
        playback: get("stream")? == "PLAYBACK",
        id,
        subdevices: get("subdevices_count")?.parse().ok()?,
    })
}

/// Why `info` is not a macaudio speaker front-end on card `card` at
/// `device`, or `None` if it is one. Which front-end the speaker mux
/// selects is checked on every tick.
pub fn speaker_pcm_problem(info: &PcmInfo, card: u32, device: u32) -> Option<String> {
    if info.card != card || info.device != device {
        return Some(format!("pcm info names card {} device {}", info.card, info.device));
    }
    if !info.playback {
        return Some("not a playback PCM".into());
    }
    if info.id != "Primary" && info.id != "Secondary" {
        return Some(format!("\"{}\" is not a macaudio speaker front-end", info.id));
    }
    if info.subdevices == 0 || info.subdevices > 8 {
        return Some(format!("{} substreams", info.subdevices));
    }
    None
}

/// Parse the helper's report,
/// `links=<0|1> carrier=<0|1> mono_ns=<t> pid=<pid> start=<ticks>\n`, with
/// optional `wiring=<hash>` and `play=<0|1>` (absent: playing). Anything
/// else, including a report without its final newline or without its
/// writer, or a `play` other than 0 or 1, is absent.
///
/// The view then sets `helper_alive` with [`helper_is`].
pub fn parse_session(text: &str) -> SessionReport {
    let Some(body) = text.strip_suffix('\n') else { return SessionReport::default() };
    let mut links = None;
    let mut carrier = None;
    let mut mono = None;
    let mut pid = None;
    let mut start = None;
    let mut wiring = None;
    let mut play = None;
    for w in body.split_whitespace() {
        let Some((k, v)) = w.split_once('=') else { return SessionReport::default() };
        let slot = match k {
            "links" => &mut links,
            "carrier" => &mut carrier,
            "mono_ns" => &mut mono,
            "pid" => &mut pid,
            "start" => &mut start,
            "play" => &mut play,
            "wiring" => {
                if wiring.is_some() {
                    return SessionReport::default();
                }
                wiring = Some(crate::selfcheck::parse_wiring(v));
                continue;
            }
            _ => continue,
        };
        if slot.is_some() {
            return SessionReport::default();
        }
        *slot = Some(v.parse::<u64>().ok());
    }
    let demand = match play {
        None => true,
        Some(Some(1)) => true,
        Some(Some(0)) => false,
        Some(_) => return SessionReport::default(),
    };
    match (links.flatten(), carrier.flatten(), mono.flatten()) {
        (Some(l @ 0..=1), Some(c @ 0..=1), Some(m)) if m > 0 => match (pid.flatten(), start.flatten()) {
            (Some(p), Some(st)) if p > 0 && p <= u64::from(u32::MAX) => SessionReport {
                present: true,
                links_ok: l == 1,
                carrier_ok: c == 1,
                mono_ns: m,
                helper: Some((p as u32, st)),
                helper_alive: false,
                wiring: wiring.flatten(),
                demand,
            },
            _ => SessionReport::default(),
        },
        _ => SessionReport::default(),
    }
}

/// The start time (clock ticks since boot) in `/proc/<pid>/stat`: field 22,
/// counted after the command name's closing parenthesis (the name may hold
/// spaces and parentheses).
pub fn parse_stat_start(stat: &str) -> Option<u64> {
    let rest = &stat[stat.rfind(')')? + 1..];
    // rest starts at field 3 (state)
    let mut f = rest.split_whitespace();
    let state = f.next()?;
    if state == "Z" || state == "X" {
        return None;
    }
    f.nth(18)?.parse().ok()
}

/// Whether the report's writer is alive: `stat` is `/proc/<pid>/stat` (if
/// readable), `owner` that directory's uid, and `uid` the session user.
pub fn helper_is(report: &SessionReport, stat: Option<&str>, owner: Option<u32>, uid: u32) -> bool {
    match (report.helper, stat, owner) {
        (Some((_, start)), Some(st), Some(o)) => o == uid && parse_stat_start(st) == Some(start),
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A synthetic machine: six SN012776 amps.
    const SN6: crate::machine::Machine =
        crate::machine::Machine { board: "t6s", card_id: "AppleT6", amps: 6, amp: crate::machine::Amp::Sn012776 };

    struct E(EngineState);
    impl EngineView for E {
        fn read(&mut self) -> EngineState {
            self.0
        }
    }
    struct P(PcmState);
    impl PcmView for P {
        fn read(&mut self) -> PcmState {
            self.0
        }
    }
    struct S(SessionReport);
    impl SessionView for S {
        fn read(&mut self) -> SessionReport {
            self.0
        }
    }

    const TICK: u64 = 10_000_000;
    const PID: u32 = 4242;

    fn session(at: u64) -> SessionReport {
        SessionReport {
            present: true,
            links_ok: true,
            carrier_ok: true,
            mono_ns: at,
            helper: Some((77, 1234)),
            helper_alive: true,
            wiring: Some(0x0979_c55e_d5dd_f377),
            demand: true,
        }
    }

    fn beat(seq: u64, quantum: u64, mono_ns: u64) -> EngineState {
        EngineState {
            valid: true,
            pid: PID,
            params_crc: 7,
            seq,
            frames: seq * quantum,
            mono_ns,
            health: 0,
            min_gain_bits: 1.0f32.to_bits(),
        }
    }

    /// A healthy engine beating once per `quantum` frames at 48 kHz from
    /// t = 0, and a helper reporting every 50 ms, observed by 10 ms ticks
    /// that start at `phase_ns` and run late by up to `jitter_ns`. Returns
    /// the faulted ticks after the first 100 ms (the quantum is learnt then).
    fn simulate(quantum: u64, pcm: PcmState, seconds: u64, phase_ns: u64, jitter_ns: u64) -> usize {
        let period = quantum * 1_000_000_000 / 48_000;
        let mut o = Observer::new(7, 48_000, TICK);
        let mut faults = 0;
        for k in 0..seconds * 100 {
            let now = phase_ns + k * TICK + (k * 7919 % 13) * jitter_ns / 12;
            let beats = now / period;
            let r = session(now / 50_000_000 * 50_000_000 + 1);
            let obs = o.observe(&mut || now, &mut E(beat(beats, quantum, beats * period)), &mut P(pcm), &mut S(r));
            if k >= 10
                && !(obs.heartbeat_fresh && obs.plugin_ok && obs.links_ok && obs.pcm_owner_ok && obs.pcm_state_ok)
            {
                faults += 1;
            }
        }
        faults
    }

    #[test]
    fn a_healthy_engine_is_fresh_at_every_quantum() {
        let run = PcmState::Running { owner: PID };
        for q in [256, 512, 1024, 2048] {
            for phase in [0, 1_000_000, 3_333_333, 9_999_999] {
                assert_eq!(simulate(q, run, 10, phase, 0), 0, "quantum {q}, phase {phase}");
                // the supervisor's own wakeups late by up to 2 ms
                assert_eq!(simulate(q, run, 10, phase, 2_000_000), 0, "quantum {q}, phase {phase}, jitter");
            }
            // idle (the protect stage on the dummy driver) needs the same proof
            assert_eq!(simulate(q, PcmState::Closed, 5, 0, 0), 0, "quantum {q} closed");
        }
    }

    /// The heartbeat pauses while the sink's open blocks the graph (the
    /// J700: ~190 ms): Opening tolerates it up to OPENING_GRACE_NS, Closed
    /// does not, and the owner and PCM checks hold throughout.
    #[test]
    fn an_opening_pcm_tolerates_the_heartbeat_pause_of_the_open() {
        for (pcm, fresh) in [(PcmState::Opening, true), (PcmState::Closed, false)] {
            let mut o = Observer::new(7, 48_000, TICK);
            o.observe(&mut || 1, &mut E(beat(1, 512, 1)), &mut P(PcmState::Closed), &mut S(session(1)));
            o.observe(
                &mut || 10_666_667,
                &mut E(beat(2, 512, 10_666_667)),
                &mut P(PcmState::Closed),
                &mut S(session(10_666_667)),
            );
            // no beat for 300 ms, well past any grant window (none here)
            let now = 10_666_667 + 300_000_000;
            let obs = o.observe(&mut || now, &mut E(beat(2, 512, 10_666_667)), &mut P(pcm), &mut S(session(now)));
            assert_eq!(obs.heartbeat_fresh, fresh, "{pcm:?}");
            assert!(obs.pcm_owner_ok && obs.pcm_state_ok, "{pcm:?}");
            // and not forever
            let late = 10_666_667 + OPENING_GRACE_NS + 100_000_000;
            let obs = o.observe(&mut || late, &mut E(beat(2, 512, 10_666_667)), &mut P(pcm), &mut S(session(late)));
            assert!(!obs.heartbeat_fresh, "{pcm:?} after the grace");
        }
        assert_eq!(PcmState::unpack(PcmState::Opening.pack()), PcmState::Opening);
        assert_eq!(PcmState::Opening.owner(), None);
    }

    /// J700: after the first grant, the sink's open blocks the graph for
    /// about 190 ms. The PCM reader sees the completed open before the
    /// graph publishes its first post-open beat. Dropping Opening's age
    /// allowance on that tick withdrew a healthy grant at about +210 ms.
    #[test]
    fn first_grant_survives_open_completion_before_the_next_heartbeat() {
        use crate::lease::{Action, Lease};

        for completed in [PcmState::Open { owner: PID }, PcmState::Running { owner: PID }] {
            let mut o = Observer::new(7, 48_000, TICK);
            let mut lease = Lease::default();
            let mut seq = 0;
            let mut mono = 0;
            let mut at = |o: &mut Observer, now: u64, advancing: bool, pcm| {
                if advancing {
                    seq += 1;
                    mono = now;
                }
                let obs = o.observe(&mut || now, &mut E(beat(seq, 512, mono)), &mut P(pcm), &mut S(session(now)));
                Observation { route_ok: true, amps_ok: true, ..obs }
            };
            // The sequence also repeats after a service restart on resume.
            for cycle in 0..6 {
                let base = 1_000_000_000 + cycle * 1_000_000_000;
                for k in 0..4 {
                    lease.tick(at(&mut o, base + k * TICK, true, PcmState::Closed));
                }
                assert!(lease.held());
                let grant = base + 3 * TICK;
                o.note_grant(grant);
                for k in 1..21 {
                    assert_eq!(lease.tick(at(&mut o, grant + k * TICK, false, PcmState::Opening)), Action::Renew);
                }
                // Open has completed, but the engine page still contains
                // the pre-open beat. The next beat is three ticks later.
                for k in 21..24 {
                    assert_eq!(lease.tick(at(&mut o, grant + k * TICK, false, completed)), Action::Renew);
                }
                assert_eq!(lease.tick(at(&mut o, grant + 24 * TICK, true, completed)), Action::Renew);
                // A real stop must still withdraw immediately.
                assert_eq!(
                    lease.tick(at(&mut o, grant + 25 * TICK, true, PcmState::Stopped { owner: PID })),
                    Action::Release
                );
            }
        }
    }

    /// A completed open gets one bounded handoff of the old beat, not a
    /// new watchdog deadline on every Open/RUNNING transition.
    #[test]
    fn opening_handoff_expires_and_a_resumed_heartbeat_ends_it() {
        for resumed in [false, true] {
            let mut o = Observer::new(7, 48_000, TICK);
            let last = 100_000_000;
            let run = PcmState::Running { owner: PID };
            let at =
                |o: &mut Observer, now, e, pcm| o.observe(&mut || now, &mut E(e), &mut P(pcm), &mut S(session(now)));
            at(&mut o, last - TICK, beat(1, 512, last - TICK), PcmState::Closed);
            at(&mut o, last, beat(2, 512, last), PcmState::Closed);
            let old = beat(2, 512, last);
            assert!(at(&mut o, last + 300_000_000, old, PcmState::Opening).heartbeat_fresh);
            let complete = last + 310_000_000;
            assert!(at(&mut o, complete, old, PcmState::Open { owner: PID }).heartbeat_fresh);
            // Open -> RUNNING must not restart the handoff timer.
            assert!(at(&mut o, complete + START_GRACE_NS - 1, old, run).heartbeat_fresh);
            if resumed {
                let now = complete + START_GRACE_NS;
                let fresh = beat(3, 512, now);
                assert!(at(&mut o, now, fresh, run).heartbeat_fresh);
                // The old 500 ms Opening allowance is gone; the ordinary
                // RUNNING/driver-switch bound applies, then a real stall
                // releases. Clock and advancement checks both still run.
                assert!(
                    !at(&mut o, now + stale_ns(512, 48_000, TICK) + START_GRACE_NS + 1, fresh, run).heartbeat_fresh
                );
            } else {
                assert!(!at(&mut o, complete + START_GRACE_NS, old, run).heartbeat_fresh);
                assert!(!at(&mut o, complete + START_GRACE_NS + 1, old, PcmState::Open { owner: PID }).heartbeat_fresh);
            }
        }
    }

    #[test]
    fn opening_handoff_never_extends_the_original_heartbeat_age_bound() {
        let mut o = Observer::new(7, 48_000, TICK);
        let last = 100_000_000;
        let at = |o: &mut Observer, now, e, pcm| o.observe(&mut || now, &mut E(e), &mut P(pcm), &mut S(session(now)));
        at(&mut o, last - TICK, beat(1, 512, last - TICK), PcmState::Closed);
        at(&mut o, last, beat(2, 512, last), PcmState::Closed);
        let old = beat(2, 512, last);
        let deadline = last + OPENING_GRACE_NS + stale_ns(512, 48_000, TICK);
        assert!(at(&mut o, deadline - 2, old, PcmState::Opening).heartbeat_fresh);
        let open = PcmState::Open { owner: PID };
        assert!(at(&mut o, deadline - 1, old, open).heartbeat_fresh);
        assert!(!at(&mut o, deadline + 1, old, open).heartbeat_fresh);
    }

    #[test]
    fn opening_handoff_cannot_cross_a_fault_or_engine_generation() {
        let last = 100_000_000;
        let old = beat(2, 512, last);
        let open = PcmState::Open { owner: PID };
        for (e, pcm) in [
            (old, PcmState::Closed),
            (old, PcmState::Unknown),
            (old, PcmState::Stopped { owner: PID }),
            (old, PcmState::Xrun { owner: PID }),
            (old, PcmState::Open { owner: PID + 1 }),
            (EngineState { pid: PID + 1, ..old }, PcmState::Open { owner: PID + 1 }),
            (EngineState { valid: false, ..old }, open),
            (EngineState { seq: 1, ..old }, open),
        ] {
            let mut o = Observer::new(7, 48_000, TICK);
            let at =
                |o: &mut Observer, now, e, pcm| o.observe(&mut || now, &mut E(e), &mut P(pcm), &mut S(session(now)));
            at(&mut o, last - TICK, beat(1, 512, last - TICK), PcmState::Closed);
            at(&mut o, last, old, PcmState::Closed);
            assert!(at(&mut o, last + 300_000_000, old, PcmState::Opening).heartbeat_fresh);
            at(&mut o, last + 310_000_000, e, pcm);
            assert!(!at(&mut o, last + 320_000_000, old, open).heartbeat_fresh, "{e:?}, {pcm:?}");
        }
    }

    #[test]
    fn the_bound_follows_the_quantum() {
        let mut o = Observer::new(7, 48_000, TICK);
        let mut s = S(session(1));
        o.observe(&mut || 1, &mut E(beat(1, 1024, 1)), &mut P(PcmState::Closed), &mut s);
        assert_eq!(o.bound_ns(), None);
        o.observe(&mut || 21_400_000, &mut E(beat(2, 1024, 21_333_333)), &mut P(PcmState::Closed), &mut s);
        assert_eq!(o.bound_ns(), Some(stale_ns(1024, 48_000, TICK)));
        assert_eq!(stale_ns(1024, 48_000, TICK), 52_666_666);
        assert_eq!(stale_ns(512, 48_000, TICK), 31_333_333);
    }

    #[test]
    fn a_dead_engine_is_stale_within_the_bound_in_every_pcm_state() {
        for pcm in [PcmState::Closed, PcmState::Running { owner: PID }] {
            let mut o = Observer::new(7, 48_000, TICK);
            let period = 10_666_666;
            let mut last_fresh = 0;
            for k in 0..30u64 {
                let now = k * TICK;
                // the engine dies at 100 ms
                let beats = now.min(100_000_000) / period;
                let obs =
                    o.observe(&mut || now, &mut E(beat(beats, 512, beats * period)), &mut P(pcm), &mut S(session(now)));
                if obs.heartbeat_fresh {
                    last_fresh = now;
                }
            }
            let last_beat = 100_000_000 / period * period;
            assert!(last_fresh > 0, "{pcm:?}");
            assert!(last_fresh - last_beat <= stale_ns(512, 48_000, TICK), "{pcm:?}: fresh until {last_fresh}");
        }
    }

    #[test]
    fn the_page_existing_is_not_proof_of_an_engine() {
        // magic and the right parameters, but nothing beats: never fresh,
        // not even while the PCM is closed
        let mut o = Observer::new(7, 48_000, TICK);
        let e = EngineState { valid: true, pid: PID, params_crc: 7, ..Default::default() };
        for k in 0..20 {
            let obs = o.observe(&mut || k * TICK, &mut E(e), &mut P(PcmState::Closed), &mut S(session(k * TICK)));
            assert!(!obs.heartbeat_fresh);
        }
    }

    #[test]
    fn an_absurd_quantum_is_not_fresh() {
        let mut o = Observer::new(7, 48_000, TICK);
        o.observe(&mut || 1, &mut E(beat(1, 100_000, 1)), &mut P(PcmState::Closed), &mut S(session(1)));
        let obs = o.observe(&mut || 10, &mut E(beat(2, 100_000, 10)), &mut P(PcmState::Closed), &mut S(session(10)));
        assert!(!obs.heartbeat_fresh);
    }

    #[test]
    fn a_beat_dated_after_the_clock_is_not_fresh_and_the_clock_is_read_last() {
        let mut o = Observer::new(7, 48_000, TICK);
        let mut s = S(session(1));
        o.observe(&mut || 1, &mut E(beat(1, 512, 1)), &mut P(PcmState::Closed), &mut s);
        let obs = o.observe(&mut || 20_000_000, &mut E(beat(2, 512, 30_000_000)), &mut P(PcmState::Closed), &mut s);
        assert!(!obs.heartbeat_fresh);

        use std::cell::RefCell;
        let order = RefCell::new(Vec::new());
        struct Logged<'a>(&'a RefCell<Vec<&'static str>>);
        impl EngineView for Logged<'_> {
            fn read(&mut self) -> EngineState {
                self.0.borrow_mut().push("page");
                beat(1, 512, 1)
            }
        }
        let mut o = Observer::new(7, 48_000, TICK);
        o.observe(
            &mut || {
                order.borrow_mut().push("clock");
                5
            },
            &mut Logged(&order),
            &mut P(PcmState::Closed),
            &mut s,
        );
        assert_eq!(*order.borrow(), vec!["page", "clock"]);
    }

    #[test]
    fn the_first_start_has_a_grace_and_steady_state_does_not() {
        let period = 10_666_666u64;
        let run = PcmState::Running { owner: PID };
        let mut o = Observer::new(7, 48_000, TICK);
        let mut tick = |now: u64, seq: u64, mono: u64, pcm: PcmState| {
            o.observe(&mut || now, &mut E(beat(seq, 512, mono)), &mut P(pcm), &mut S(session(now))).heartbeat_fresh
        };
        // idle, beating on the dummy driver
        let (mut seq, mut mono) = (0, 0);
        for k in 0..10u64 {
            let now = k * TICK;
            seq = now / period;
            mono = seq * period;
            let fresh = tick(now, seq, mono, PcmState::Closed);
            assert!(fresh || k < 2, "idle tick {k}");
        }
        // at 100 ms the sink starts, and the engine stalls for 50 ms while
        // the driver moves (60 ms after its last beat): inside the grace
        for k in 0..5u64 {
            assert!(tick(100_000_000 + k * TICK, seq, mono, run), "start tick {k}");
        }
        // it resumes at 150 ms and runs
        for k in 0..20u64 {
            seq += 1;
            mono = 150_000_000 + k * period;
            assert!(tick(mono + 1_000, seq, mono, run), "steady beat {k}");
        }
        // a stall in steady state gets no grace
        let bound = stale_ns(512, 48_000, TICK);
        assert!(tick(mono + bound - 1_000_000, seq, mono, run));
        assert!(!tick(mono + bound + 1_000_000, seq, mono, run));
    }

    #[test]
    fn the_grace_is_never_a_way_around_the_owner_or_the_report() {
        let mut o = Observer::new(7, 48_000, TICK);
        let e = beat(1, 512, 1);
        o.observe(&mut || 1, &mut E(e), &mut P(PcmState::Closed), &mut S(session(1)));
        let obs = o.observe(&mut || 2, &mut E(e), &mut P(PcmState::Running { owner: 1 }), &mut S(session(2)));
        assert!(!obs.pcm_owner_ok);
        let obs = o.observe(&mut || 3, &mut E(e), &mut P(PcmState::Running { owner: PID }), &mut S(Default::default()));
        assert!(!obs.links_ok && !obs.carrier_ok);
    }

    #[test]
    fn the_plugin_must_own_the_pcm_and_failsafe_or_wrong_params_are_not_ok() {
        let mut o = Observer::new(7, 48_000, TICK);
        let mut s = S(session(5));
        let e = beat(0, 512, 0);
        assert!(!o.observe(&mut || 5, &mut E(e), &mut P(PcmState::Running { owner: 1 }), &mut s).pcm_owner_ok);
        assert!(!o.observe(&mut || 5, &mut E(e), &mut P(PcmState::Open { owner: 1 }), &mut s).pcm_owner_ok);
        assert!(o.observe(&mut || 5, &mut E(e), &mut P(PcmState::Open { owner: PID }), &mut s).pcm_owner_ok);
        assert!(!o.observe(&mut || 5, &mut E(e), &mut P(PcmState::Stopped { owner: 1 }), &mut s).pcm_owner_ok);
        assert!(!o.observe(&mut || 5, &mut E(e), &mut P(PcmState::Unknown), &mut s).pcm_owner_ok);
        let mut bad = e;
        bad.params_crc = 8;
        assert!(!o.observe(&mut || 5, &mut E(bad), &mut P(PcmState::Closed), &mut s).plugin_ok);
        let mut fs = e;
        fs.health = sgv2_core::Health::FAILSAFE;
        assert!(!o.observe(&mut || 5, &mut E(fs), &mut P(PcmState::Closed), &mut s).plugin_ok);
        assert!(!o.observe(&mut || 5, &mut E(EngineState::default()), &mut P(PcmState::Closed), &mut s).plugin_ok);
    }

    #[test]
    fn session_reports_must_be_fresh_and_never_from_the_future() {
        let mut o = Observer::new(7, 48_000, TICK);
        let now = 10_000_000_000u64;
        // the engine generation began well before these reports
        o.observe(&mut || 1, &mut E(EngineState::default()), &mut P(PcmState::Closed), &mut S(session(1)));
        let mut at = |r: SessionReport| {
            o.observe(&mut || now, &mut E(EngineState::default()), &mut P(PcmState::Closed), &mut S(r)).links_ok
        };
        assert!(at(session(now)));
        assert!(at(session(now - SESSION_STALE_NS)));
        assert!(!at(session(now - SESSION_STALE_NS - 1)));
        assert!(at(session(now + SESSION_SKEW_NS)));
        // a stamp from the future (another clock, or CLOCK_BOOTTIME after a
        // suspend) is never fresh
        assert!(!at(session(now + SESSION_SKEW_NS + 1)));
        assert!(!at(session(u64::MAX)));
        assert!(!at(SessionReport::default()));
    }

    #[test]
    fn demand_comes_only_from_a_fresh_report_that_says_a_stream_plays() {
        let mut o = Observer::new(7, 48_000, TICK);
        let now = 10_000_000_000u64;
        o.observe(&mut || 1, &mut E(EngineState::default()), &mut P(PcmState::Closed), &mut S(session(1)));
        let mut at = |r: SessionReport| {
            o.observe(&mut || now, &mut E(EngineState::default()), &mut P(PcmState::Closed), &mut S(r)).demand
        };
        assert!(at(session(now)));
        assert!(!at(SessionReport { demand: false, ..session(now) }));
        // a stale report or a dead writer asks for nothing
        assert!(!at(session(now - SESSION_STALE_NS - 1)));
        assert!(!at(SessionReport { helper_alive: false, ..session(now) }));
        assert!(!at(SessionReport::default()));
    }

    #[test]
    fn links_count_only_for_the_wiring_the_self_check_proved() {
        let mut o = Observer::new(7, 48_000, TICK);
        o.expect_wiring(0x0979_c55e_d5dd_f377);
        o.observe(&mut || 1, &mut E(EngineState::default()), &mut P(PcmState::Closed), &mut S(session(1)));
        let now = 1_000_000_000u64;
        let mut at = |r: SessionReport| {
            o.observe(&mut || now, &mut E(EngineState::default()), &mut P(PcmState::Closed), &mut S(r)).links_ok
        };
        assert!(at(session(now)));
        // the graph was built with another map (an identity channel order,
        // swapped V/I), or names none
        assert!(!at(SessionReport { wiring: Some(0x291295bd06c656d0), ..session(now) }));
        assert!(!at(SessionReport { wiring: None, ..session(now) }));
        assert_eq!(o.wrong_wiring(), Some(None));
        o.observe(&mut || now, &mut E(EngineState::default()), &mut P(PcmState::Closed), &mut S(session(now)));
        assert_eq!(o.wrong_wiring(), None);
    }

    #[test]
    fn the_sense_input_is_proven_only_for_this_blob_and_the_proven_wiring() {
        let now = 1_000_000_000u64;
        // health is not part of the proof: a release-gated (fail-safe) unit
        // still has a proven sense input
        let gated = sgv2_core::Health::FAILSAFE | sgv2_core::Health::NO_PARAMS;
        let e = EngineState { valid: true, pid: PID, params_crc: 7, health: gated, ..Default::default() };
        let proven = |o: &mut Observer, e: EngineState, r: SessionReport| {
            o.observe(&mut || now, &mut E(e), &mut P(PcmState::Closed), &mut S(r));
            o.sense_proven()
        };
        // no self-check wiring: nothing to prove against
        let mut o = Observer::new(7, 48_000, TICK);
        assert!(!proven(&mut o, e, session(now)));
        let mut o = Observer::new(7, 48_000, TICK);
        o.expect_wiring(0x0979_c55e_d5dd_f377);
        o.observe(&mut || 1, &mut E(e), &mut P(PcmState::Closed), &mut S(session(1)));
        assert!(proven(&mut o, e, session(now)));
        // another blob, an invalid page
        assert!(!proven(&mut o, EngineState { params_crc: 8, ..e }, session(now)));
        assert!(!proven(&mut o, EngineState { valid: false, ..e }, session(now)));
        // another wiring, a foreign link, a scaled sense node
        assert!(!proven(&mut o, e, SessionReport { wiring: Some(0x291295bd06c656d0), ..session(now) }));
        assert!(!proven(&mut o, e, SessionReport { links_ok: false, ..session(now) }));
        assert!(!proven(&mut o, e, SessionReport { carrier_ok: false, ..session(now) }));
        // a stale report or a writer not vouched alive
        assert!(!proven(&mut o, e, session(now - SESSION_STALE_NS - 1)));
        assert!(!proven(&mut o, e, SessionReport { helper_alive: false, ..session(now) }));
        // and back
        assert!(proven(&mut o, e, session(now)));
    }

    #[test]
    fn session_parsing_rejects_partial_and_mixed_reports() {
        let w = " pid=77 start=1234";
        let r = parse_session(&format!("links=1 carrier=1 mono_ns=123{w}\n"));
        assert_eq!(
            r,
            SessionReport {
                present: true,
                links_ok: true,
                carrier_ok: true,
                mono_ns: 123,
                helper: Some((77, 1234)),
                helper_alive: false,
                wiring: None,
                demand: true,
            }
        );
        // play: whether a client stream plays (absent: an older helper,
        // which always wants the speakers)
        assert!(!parse_session(&format!("links=1 carrier=1 mono_ns=123{w} play=0\n")).demand);
        let r = parse_session(&format!("links=1 carrier=1 mono_ns=123{w} play=1\n"));
        assert!(r.present && r.demand);
        for bad in ["play=2", "play=", "play=x", "play=0 play=1"] {
            assert!(!parse_session(&format!("links=1 carrier=1 mono_ns=123{w} {bad}\n")).present, "{bad}");
        }
        let r = parse_session(&format!("links=0 carrier=1 mono_ns=123{w}\n"));
        assert!(r.present && !r.links_ok);
        // the protect stage's wiring, when the graph names one
        let r = parse_session(&format!("links=1 carrier=1 mono_ns=123{w} wiring=0979c55ed5ddf377\n"));
        assert_eq!(r.wiring, Some(0x0979_c55e_d5dd_f377));
        assert_eq!(parse_session(&format!("links=1 carrier=1 mono_ns=123{w} wiring=zz\n")).wiring, None);
        assert!(!parse_session(&format!("links=1 carrier=1 mono_ns=123{w} wiring=1 wiring=2\n")).present);
        for bad in [
            String::new(),
            format!("links=1 carrier=1 mono_ns=123{w}"),
            format!("links=1 carrier=1 mono_ns={w}\n"),
            format!("links=1 carrier=1{w}\n"),
            format!("links=1 carrier=1 mono_ns=12 mono_ns=13{w}\n"),
            format!("links=2 carrier=1 mono_ns=12{w}\n"),
            format!("links=1 carrier=1 mono_ns=0{w}\n"),
            format!("links=1 carrier=1 mono_ns=12 junk{w}\n"),
            format!("links=1 carrier=1 mono_ns=12{w}\nlinks=1 carrier=1 mono_ns=13{w}\n"),
            // no writer: an older helper's report
            "links=1 carrier=1 mono_ns=12\n".to_string(),
            "links=1 carrier=1 mono_ns=12 pid=77\n".to_string(),
            "links=1 carrier=1 mono_ns=12 pid=0 start=5\n".to_string(),
        ] {
            assert!(!parse_session(&bad).present, "{bad:?}");
        }
    }

    #[test]
    fn the_helper_must_be_the_live_process_that_wrote_the_report() {
        let r = parse_session("links=1 carrier=1 mono_ns=12 pid=4321 start=98765\n");
        // /proc/<pid>/stat: the name may hold spaces and parentheses
        let stat = |state: &str, start: u64| {
            let mut f = vec![state.to_string()];
            f.extend((4..=21).map(|n| n.to_string()));
            f.push(start.to_string());
            f.extend(["1000", "2000"].map(String::from));
            format!("4321 (python3 -I (sgs)) {}\n", f.join(" "))
        };
        assert_eq!(parse_stat_start(&stat("S", 98765)), Some(98765));
        assert!(helper_is(&r, Some(&stat("S", 98765)), Some(1000), 1000));
        // another process now holds the pid (it started later)
        assert!(!helper_is(&r, Some(&stat("S", 99999)), Some(1000), 1000));
        // a zombie or a dead pid
        assert!(!helper_is(&r, Some(&stat("Z", 98765)), Some(1000), 1000));
        assert!(!helper_is(&r, None, None, 1000));
        // another user's process
        assert!(!helper_is(&r, Some(&stat("S", 98765)), Some(1001), 1000));
        assert!(!helper_is(&SessionReport::default(), Some(&stat("S", 98765)), Some(1000), 1000));
    }

    /// Lane B6 on the M1 Pro: the helper is stopped, PipeWire restarts, and
    /// the supervisor granted once (10 ms) on the stopped helper's last
    /// report. Neither the dead helper's report nor one written before the
    /// new engine generation may count.
    #[test]
    fn a_stopped_helpers_report_never_grants_across_a_pipewire_restart() {
        use crate::kernel::Recorder;
        use crate::supervise::{Event, Expect, Supervisor};
        let q = 10_666_666u64;
        let mut o = Observer::new(7, 48_000, TICK);
        let mut k = Recorder::healthy(6);
        let mut sup = Supervisor::new(Expect::new(&SN6, vec![11_890; 6], "Secondary"));
        let tick = |o: &mut Observer,
                    sup: &mut Supervisor,
                    k: &mut Recorder,
                    now: u64,
                    pid: u32,
                    seq: u64,
                    r: SessionReport| {
            let e = EngineState { pid, ..beat(seq, 512, now - 1_000) };
            let obs = o.observe(&mut || now, &mut E(e), &mut P(PcmState::Closed), &mut S(r));
            sup.tick(obs, k).unwrap()
        };
        // granted on engine A with a live helper
        let mut seq = 0;
        let mut now = 0;
        let mut granted = false;
        for _ in 0..10 {
            seq += 1;
            now += q;
            granted |= tick(&mut o, &mut sup, &mut k, now, PID, seq, session(now - 1)) == Event::Granted;
        }
        assert!(granted && k.held);
        // the helper is stopped: its last report stays on disk, fresh by
        // its stamp, but its process is gone
        let last = SessionReport { helper_alive: false, ..session(now) };
        seq += 1;
        now += q;
        assert!(matches!(tick(&mut o, &mut sup, &mut k, now, PID, seq, last), Event::Released { .. }));
        // PipeWire restarts: engine B (another pid) beats within the old
        // report's 100 ms; whether or not the dead helper's pid passes the
        // liveness check (pid reuse), nothing grants
        let restart = now + 5_000_000;
        let stale_but_alive = SessionReport { helper_alive: true, ..session(now) };
        for (n, r) in [last, stale_but_alive].into_iter().enumerate() {
            let mut o = Observer::new(7, 48_000, TICK);
            let mut t = restart;
            let mut s2 = 0;
            for _ in 0..8 {
                s2 += 1;
                t += q;
                if t - now > SESSION_STALE_NS {
                    break;
                }
                let ev = tick(&mut o, &mut sup, &mut k, t, PID + 1, s2, r);
                assert_ne!(ev, Event::Granted, "case {n} at +{} ms", (t - now) / 1_000_000);
                assert!(!k.held);
            }
        }
        // a new helper writes after engine B started: grants again
        let mut t = restart + 10 * q;
        let mut s2 = 100;
        let mut granted = false;
        for _ in 0..4 {
            s2 += 1;
            t += q;
            granted |= tick(
                &mut o,
                &mut sup,
                &mut k,
                t,
                PID + 1,
                s2,
                SessionReport { helper: Some((88, 5)), ..session(t - 1) },
            ) == Event::Granted;
        }
        assert!(granted);
    }

    #[test]
    fn proc_status_parsing_and_owner_mapping() {
        assert_eq!(parse_pcm_status("closed\n"), PcmState::Closed);
        let run = "state: RUNNING\nowner_pid   : 342135\ntrigger_time: 1.0\n";
        assert_eq!(parse_pcm_status(run), PcmState::Running { owner: 342135 });
        let prep = "state: PREPARED\nowner_pid   : 12\n";
        assert_eq!(parse_pcm_status(prep), PcmState::Open { owner: 12 });
        for setup in ["OPEN", "SETUP"] {
            let t = format!("state: {setup}\nowner_pid   : 12\n");
            assert_eq!(parse_pcm_status(&t), PcmState::Setup { owner: 12 }, "{setup}");
        }
        assert_eq!(parse_pcm_status("garbage"), PcmState::Unknown);
        for stopped in ["PAUSED", "SUSPENDED", "DISCONNECTED"] {
            let t = format!("state: {stopped}\nowner_pid   : 12\n");
            assert_eq!(parse_pcm_status(&t), PcmState::Stopped { owner: 12 }, "{stopped}");
        }
        assert_eq!(parse_pcm_status("state: XRUN\nowner_pid   : 12\n"), PcmState::Xrun { owner: 12 });
        for st in [
            PcmState::Closed,
            PcmState::Setup { owner: 6 },
            PcmState::Open { owner: 7 },
            PcmState::Xrun { owner: 9 },
            PcmState::Stopped { owner: 8 },
            PcmState::Running { owner: u32::MAX },
            PcmState::Opening,
            PcmState::Unknown,
        ] {
            assert_eq!(PcmState::unpack(st.pack()), st);
        }
        // owner_pid is the opening thread (a PipeWire data-loop thread);
        // the page stores the process id
        let status = "Name:\tdata-loop.0\nUmask:\t0077\nState:\tS (sleeping)\nTgid:\t4242\nNgid:\t0\nPid:\t4250\n";
        assert_eq!(parse_tgid(status), Some(4242));
        let mut map = |tid: u32| if tid == 4250 { Some(4242) } else { None };
        assert_eq!(owner_to_tgid(PcmState::Running { owner: 4250 }, &mut map), PcmState::Running { owner: 4242 });
        assert_eq!(owner_to_tgid(PcmState::Setup { owner: 4250 }, &mut map), PcmState::Setup { owner: 4242 });
        assert_eq!(owner_to_tgid(PcmState::Setup { owner: 1 }, &mut map), PcmState::Unknown);
        assert_eq!(owner_to_tgid(PcmState::Open { owner: 1 }, &mut map), PcmState::Unknown);
        assert_eq!(owner_to_tgid(PcmState::Closed, &mut map), PcmState::Closed);
        // the thread's own id never passes for the process
        let mut o = Observer::new(7, 48_000, TICK);
        let obs = o.observe(
            &mut || 5,
            &mut E(beat(0, 512, 0)),
            &mut P(PcmState::Running { owner: 4250 }),
            &mut S(session(5)),
        );
        assert!(!obs.pcm_owner_ok);
    }

    #[test]
    fn substreams_fold_into_one_state() {
        use PcmState::*;
        assert_eq!(combine(&[Closed, Closed]), Closed);
        assert_eq!(combine(&[Closed, Setup { owner: 5 }]), Setup { owner: 5 });
        assert_eq!(combine(&[Opening, Setup { owner: 5 }]), Setup { owner: 5 });
        assert_eq!(combine(&[Setup { owner: 5 }, Open { owner: 5 }]), Open { owner: 5 });
        assert_eq!(combine(&[Setup { owner: 5 }, Open { owner: 6 }]), Open { owner: 0 });
        assert_eq!(combine(&[Setup { owner: 5 }, Running { owner: 5 }]), Running { owner: 5 });
        assert_eq!(combine(&[Closed, Open { owner: 5 }]), Open { owner: 5 });
        assert_eq!(combine(&[Open { owner: 5 }, Running { owner: 5 }]), Running { owner: 5 });
        assert_eq!(combine(&[Running { owner: 5 }, Open { owner: 6 }]), Running { owner: 0 });
        assert_eq!(combine(&[Running { owner: 5 }, Unknown]), Unknown);
        assert_eq!(combine(&[Running { owner: 5 }, Stopped { owner: 5 }]), Stopped { owner: 5 });
        assert_eq!(combine(&[Running { owner: 5 }, Xrun { owner: 5 }]), Xrun { owner: 5 });
        assert_eq!(combine(&[Xrun { owner: 5 }, Stopped { owner: 5 }]), Stopped { owner: 5 });
        assert_eq!(combine(&[Open { owner: 6 }, Running { owner: 5 }]), Running { owner: 0 });
        assert_eq!(combine(&[]), Closed);
    }

    #[test]
    fn only_a_macaudio_playback_front_end_is_the_speaker_pcm() {
        let info = "card: 1\ndevice: 1\nsubdevice: 0\nstream: PLAYBACK\nid: Secondary (*)\nname: \n\
                    subname: subdevice #0\nclass: 0\nsubclass: 0\nsubdevices_count: 1\nsubdevices_avail: 1\n";
        let i = parse_pcm_info(info).unwrap();
        assert_eq!((i.card, i.device, i.playback, i.id.as_str(), i.subdevices), (1, 1, true, "Secondary", 1));
        assert_eq!(speaker_pcm_problem(&i, 1, 1), None);
        assert!(speaker_pcm_problem(&i, 1, 0).is_some());
        assert!(speaker_pcm_problem(&i, 0, 1).is_some());
        let sense = info.replace("PLAYBACK", "CAPTURE").replace("Secondary", "Speaker Sense");
        assert!(speaker_pcm_problem(&parse_pcm_info(&sense).unwrap(), 1, 1).is_some());
        let hdmi = info.replace("Secondary (*)", "HDMI 0");
        assert!(speaker_pcm_problem(&parse_pcm_info(&hdmi).unwrap(), 1, 1).is_some());
        assert_eq!(parse_pcm_info("card: 1\n"), None);
    }

    /// Lane B2's J616s cold start (f9d2b08, r3): the protect stage beats at
    /// 1024 on the dummy driver; after the grant the sink opens and prepares
    /// the PCM, the heartbeat pauses 63 ms across the driver switch, the
    /// graph reactivates (frames restart at 768), and it runs at 512.
    #[test]
    fn the_j616s_cold_start_stays_fresh_and_a_prepared_pcm_can_be_granted() {
        let q1024 = 21_333_333u64;
        let q512 = 10_666_666u64;
        let mut o = Observer::new(7, 48_000, TICK);
        let obs_at = |o: &mut Observer, now: u64, seq: u64, frames: u64, mono: u64, pcm: PcmState| {
            let e = EngineState { frames, ..beat(seq, 0, mono) };
            o.observe(&mut || now, &mut E(e), &mut P(pcm), &mut S(session(now)))
        };
        let ok = |obs: Observation| obs.heartbeat_fresh && obs.pcm_state_ok && obs.pcm_owner_ok;
        // idle on the dummy driver, 1024 frames a beat
        let (mut seq, mut frames, mut mono) = (0u64, 0u64, 0u64);
        for k in 0..20u64 {
            let now = k * TICK;
            let beats = now / q1024;
            if beats > seq {
                frames += (beats - seq) * 1024;
                seq = beats;
                mono = beats * q1024;
            }
            let obs = obs_at(&mut o, now, seq, frames, mono, PcmState::Closed);
            assert!(ok(obs) || k < 3, "idle tick {k}");
        }
        // granted at 200 ms; the sink prepares, and the engine pauses 63 ms
        // after its last beat
        let open = PcmState::Open { owner: PID };
        let pause_end = mono + 63_000_000;
        let mut now = 200_000_000;
        while now < pause_end {
            assert!(ok(obs_at(&mut o, now, seq, frames, mono, open)), "prepared, paused, at {now}");
            now += TICK;
        }
        // the graph reactivates: frames restart at 768, then 512 a beat, and
        // the sink starts
        seq += 1;
        frames = 768;
        mono = pause_end;
        assert!(ok(obs_at(&mut o, now, seq, frames, mono, open)), "reactivated");
        let run = PcmState::Running { owner: PID };
        for k in 0..30u64 {
            let t = now + 1_000 + k * q512;
            seq += 1;
            frames += 512;
            mono = t - 1_000;
            assert!(ok(obs_at(&mut o, t, seq, frames, mono, run)), "running beat {k}");
            now = t;
        }
        assert_eq!(o.bound_ns(), Some(stale_ns(512, 48_000, TICK)));
        // steady state is strict: a stall past 2 quanta + a tick is stale
        assert!(
            !obs_at(&mut o, mono + stale_ns(512, 48_000, TICK) + 1_000_000, seq, frames, mono, run).heartbeat_fresh
        );
        // a paused or suspended PCM is a fault at once, even with a fresh heartbeat
        seq += 1;
        frames += 512;
        mono += q512;
        let obs = obs_at(&mut o, mono + 1_000, seq, frames, mono, PcmState::Stopped { owner: PID });
        assert!(obs.heartbeat_fresh && !obs.pcm_state_ok);
        // an XRUN is the sink's recovery: held up to the strict bound plus
        // the grace from when it is first seen, then a fault (J316s, lad3:
        // 9-24 ms dropouts)
        let xrun = PcmState::Xrun { owner: PID };
        let x0 = mono + 2_000;
        let held = stale_ns(512, 48_000, TICK) + XRUN_GRACE_NS;
        assert!(obs_at(&mut o, x0, seq, frames, mono, xrun).pcm_state_ok);
        assert!(obs_at(&mut o, x0 + held, seq, frames, mono, xrun).pcm_state_ok);
        assert!(!obs_at(&mut o, x0 + held + 1, seq, frames, mono, xrun).pcm_state_ok);
        // and never on another owner's stream
        let foreign = obs_at(&mut o, x0 + 1_000, seq, frames, mono, PcmState::Xrun { owner: PID + 1 });
        assert!(!foreign.pcm_owner_ok);
        // after the release the sink re-prepares and retries; the engine
        // beats again on the dummy driver: a prepared PCM owned by the engine
        // can be granted again (B2 r3 waited 5.2 s for a close)
        let t0 = mono;
        for k in 1..6u64 {
            seq += 1;
            frames += 1024;
            mono = t0 + k * q1024;
            assert!(ok(obs_at(&mut o, mono + 1_000, seq, frames, mono, open)), "re-prepared {k}");
        }
        // but not owned by anyone else, and not with a dead engine
        assert!(!obs_at(&mut o, mono + 2_000, seq, frames, mono, PcmState::Open { owner: 1 }).pcm_owner_ok);
        let bound = stale_ns(1024, 48_000, TICK) + START_GRACE_NS;
        assert!(!obs_at(&mut o, mono + bound + 1_000_000, seq, frames, mono, open).heartbeat_fresh);
    }

    /// An observer whose engine has beaten steadily on a RUNNING PCM, well
    /// past every start grace, and its last beat `(seq, mono_ns)`.
    fn running_steadily() -> (Observer, u64, u64) {
        let mut o = Observer::new(7, 48_000, TICK);
        let q = 10_666_666u64;
        let run = PcmState::Running { owner: PID };
        for k in 1..=60u64 {
            let obs =
                o.observe(&mut || k * q + 1_000, &mut E(beat(k, 512, k * q)), &mut P(run), &mut S(session(k * q)));
            assert!(k < 3 || obs.heartbeat_fresh, "beat {k}");
        }
        (o, 60, 60 * q)
    }

    fn xrun_tick(o: &mut Observer, now: u64, seq: u64, mono: u64, pcm: PcmState) -> bool {
        let obs = o.observe(&mut || now, &mut E(beat(seq, 512, mono)), &mut P(pcm), &mut S(session(now)));
        obs.heartbeat_fresh && obs.pcm_state_ok && obs.pcm_owner_ok
    }

    /// #380 (M5 Pro, M5 Max): the audio thread stalls, the PCM underruns and
    /// the beat ages past the bound before the sink recovers. Nothing plays
    /// in an XRUN, so the lease outlasts the stall; the restart is held to
    /// the same bounds as every other one.
    #[test]
    fn a_stall_that_ends_in_an_xrun_recovers_under_the_same_grant() {
        let (mut o, seq, last) = running_steadily();
        let own = |p: fn(u32) -> PcmState| p(PID);
        let xrun = own(|owner| PcmState::Xrun { owner });
        let setup = own(|owner| PcmState::Setup { owner });
        let open = own(|owner| PcmState::Open { owner });
        let run = own(|owner| PcmState::Running { owner });
        let ms = 1_000_000;
        assert!(xrun_tick(&mut o, last + 20 * ms, seq, last, run));
        for t in (30..=80).step_by(10) {
            assert!(xrun_tick(&mut o, last + t * ms, seq, last, xrun), "stalled for {t} ms");
        }
        // the sink drops, prepares and starts again, then the engine beats
        assert!(xrun_tick(&mut o, last + 90 * ms, seq, last, setup));
        assert!(xrun_tick(&mut o, last + 100 * ms, seq, last, setup));
        assert!(xrun_tick(&mut o, last + 110 * ms, seq, last, open));
        assert!(xrun_tick(&mut o, last + 120 * ms, seq, last, run));
        assert!(xrun_tick(&mut o, last + 130 * ms, seq + 1, last + 129 * ms, run));
    }

    #[test]
    fn a_dead_engine_in_an_xrun_is_released_when_the_grace_ends() {
        let (mut o, seq, last) = running_steadily();
        let xrun = PcmState::Xrun { owner: PID };
        let end = last + stale_ns(512, 48_000, TICK) + XRUN_GRACE_NS;
        assert!(xrun_tick(&mut o, last + TICK, seq, last, xrun));
        assert!(xrun_tick(&mut o, end, seq, last, xrun));
        assert!(!xrun_tick(&mut o, end + 1, seq, last, xrun));
        assert!(!xrun_tick(&mut o, end + TICK, seq, last, xrun), "and it stays released");
    }

    #[test]
    fn the_xrun_grace_is_never_given_to_a_stale_beat_or_another_owner() {
        let strict = stale_ns(512, 48_000, TICK);
        // stale while RUNNING: that is a release, and an XRUN after it stays one
        let (mut o, seq, last) = running_steadily();
        assert!(!xrun_tick(&mut o, last + strict + 1, seq, last, PcmState::Running { owner: PID }));
        assert!(!xrun_tick(&mut o, last + strict + TICK, seq, last, PcmState::Xrun { owner: PID }));
        // another process holds the PCM
        let (mut o, seq, last) = running_steadily();
        assert!(!xrun_tick(&mut o, last + TICK, seq, last, PcmState::Xrun { owner: PID + 1 }));
        assert!(!xrun_tick(&mut o, last + strict + 1, seq, last, PcmState::Xrun { owner: PID + 1 }));
        // a sleep in between
        let (mut o, seq, last) = running_steadily();
        o.note_sleep();
        assert!(!xrun_tick(&mut o, last + TICK, seq, last, PcmState::Xrun { owner: PID }));
        assert!(!xrun_tick(&mut o, last + 2 * TICK, seq, last, PcmState::Xrun { owner: PID }));
    }

    /// A stream that keeps restarting without a beat of the engine gets the
    /// grace once, whichever way it left the first XRUN.
    #[test]
    fn a_restart_without_a_beat_does_not_get_the_xrun_grace_again() {
        let xrun = PcmState::Xrun { owner: PID };
        let run = PcmState::Running { owner: PID };
        for between in [PcmState::Setup { owner: PID }, PcmState::Open { owner: PID }, run] {
            let (mut o, seq, last) = running_steadily();
            assert!(xrun_tick(&mut o, last + TICK, seq, last, xrun));
            assert!(xrun_tick(&mut o, last + 4 * TICK, seq, last, xrun));
            xrun_tick(&mut o, last + 5 * TICK, seq, last, between);
            assert!(!xrun_tick(&mut o, last + 6 * TICK, seq, last, xrun), "after {between:?}");
        }
        // nor after a prepare that began on the same beat
        let (mut o, seq, last) = running_steadily();
        assert!(xrun_tick(&mut o, last + TICK, seq, last, PcmState::Setup { owner: PID }));
        assert!(xrun_tick(&mut o, last + 4 * TICK, seq, last, PcmState::Setup { owner: PID }));
        assert!(!xrun_tick(&mut o, last + 5 * TICK, seq, last, xrun));
        // a new beat gets it again
        let (mut o, seq, last) = running_steadily();
        assert!(xrun_tick(&mut o, last + 2 * TICK, seq, last, xrun));
        assert!(xrun_tick(&mut o, last + 3 * TICK, seq + 1, last + 3 * TICK, run));
        assert!(xrun_tick(&mut o, last + 5 * TICK, seq + 1, last + 3 * TICK, xrun));
        assert!(xrun_tick(&mut o, last + 9 * TICK, seq + 1, last + 3 * TICK, xrun));
    }

    #[test]
    fn closed_is_strict_and_unknown_or_stopped_is_never_ok() {
        let mut o = Observer::new(7, 48_000, TICK);
        let q = 10_666_666u64;
        for k in 0..5u64 {
            let seq = k * TICK / q;
            o.observe(
                &mut || k * TICK,
                &mut E(beat(seq, 512, seq * q)),
                &mut P(PcmState::Closed),
                &mut S(session(k * TICK)),
            );
        }
        let seq = 40_000_000 / q;
        let last = seq * q;
        let strict = stale_ns(512, 48_000, TICK);
        let at = |o: &mut Observer, now: u64, pcm: PcmState| {
            o.observe(&mut || now, &mut E(beat(seq, 512, last)), &mut P(pcm), &mut S(session(now)))
        };
        assert!(!at(&mut o, last + strict + 1_000_000, PcmState::Closed).heartbeat_fresh);
        assert!(!at(&mut o, last + 1_000_000, PcmState::Unknown).pcm_state_ok);
        assert!(!at(&mut o, last + 1_000_000, PcmState::Stopped { owner: PID }).pcm_state_ok);
    }

    #[test]
    fn a_killed_engine_with_the_pcm_closed_never_regrants() {
        // B2, J616s: after a SIGKILL the page keeps its magic, pid and
        // parameters; the grant must not come back on that alone
        let mut o = Observer::new(7, 48_000, TICK);
        let period = 10_666_666u64;
        let mut last = 0;
        for k in 0..10u64 {
            last = k * TICK / period;
            o.observe(
                &mut || k * TICK,
                &mut E(beat(last, 512, last * period)),
                &mut P(PcmState::Closed),
                &mut S(session(k * TICK)),
            );
        }
        let mut fresh_after = 0;
        for k in 10..60u64 {
            let now = k * TICK;
            let obs = o.observe(
                &mut || now,
                &mut E(beat(last, 512, last * period)),
                &mut P(PcmState::Closed),
                &mut S(session(now)),
            );
            if obs.heartbeat_fresh {
                fresh_after = now;
            }
        }
        assert!(fresh_after <= last * period + stale_ns(512, 48_000, TICK));
    }

    #[test]
    fn a_regrant_tolerates_the_relink_pauses_and_then_is_strict() {
        // B2 0d7ee6c: after a re-grant the heartbeat paused twice in the
        // first 200 ms (the re-link and the driver switch)
        let q = 10_666_666u64;
        let mut o = Observer::new(7, 48_000, TICK);
        let open = PcmState::Open { owner: PID };
        let run = PcmState::Running { owner: PID };
        let mut seq = 0u64;
        let mut mono = 0u64;
        let mut at = |o: &mut Observer, now: u64, beat_now: bool, pcm: PcmState| {
            if beat_now {
                seq += 1;
                mono = now - 1_000;
            }
            o.observe(&mut || now, &mut E(beat(seq, 512, mono)), &mut P(pcm), &mut S(session(now)))
        };
        for k in 1..10u64 {
            at(&mut o, k * q, true, open);
        }
        let grant = 10 * q;
        o.note_grant(grant);
        // a 90 ms pause while prepared, then a 90 ms pause just after it runs
        let mut now = grant;
        while now < grant + 90_000_000 {
            assert!(at(&mut o, now, false, open).heartbeat_fresh, "first pause at {}", now - grant);
            now += TICK;
        }
        at(&mut o, now, true, run);
        let resume = now;
        while now < resume + 90_000_000 {
            assert!(at(&mut o, now, false, run).heartbeat_fresh, "second pause at {}", now - grant);
            now += TICK;
        }
        // after the window: strict again
        let t = grant + GRANT_GRACE_WINDOW_NS + q;
        assert!(at(&mut o, t, true, run).heartbeat_fresh);
        let strict = stale_ns(512, 48_000, TICK);
        assert!(at(&mut o, t + strict - 1_000_000, false, run).heartbeat_fresh);
        assert!(!at(&mut o, t + strict + 1_000_000, false, run).heartbeat_fresh);
        // and the grace never covers a paused stream or a long XRUN
        o.note_grant(t);
        assert!(!at(&mut o, t + 1_000_000, true, PcmState::Stopped { owner: PID }).pcm_state_ok);
        let xrun = PcmState::Xrun { owner: PID };
        assert!(at(&mut o, t + 2_000_000, true, xrun).pcm_state_ok);
        assert!(!at(&mut o, t + 2_000_000 + strict + 1_000_000, true, xrun).pcm_state_ok);
    }

    #[test]
    fn a_nan_or_non_finite_gain_is_a_fault_and_releases() {
        // v2-B/engine afcd163: an active channel whose gain is non-finite is
        // published as NaN; it must never read as "no attenuation"
        let mut o = Observer::new(7, 48_000, TICK);
        let at = |o: &mut Observer, k: u64, g: f32| {
            let now = k * 10_666_666;
            let e = EngineState { min_gain_bits: g.to_bits(), ..beat(k, 512, now) };
            o.observe(&mut || now + 1_000, &mut E(e), &mut P(PcmState::Running { owner: PID }), &mut S(session(now)))
        };
        at(&mut o, 1, 1.0);
        assert!(at(&mut o, 2, 1.0).plugin_ok);
        assert!(at(&mut o, 3, 0.25).plugin_ok);
        assert!(at(&mut o, 4, 0.0).plugin_ok);
        for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, -0.5, f32::from_bits(0x7fc0_0001)] {
            let obs = at(&mut o, 5, bad);
            assert!(!obs.plugin_ok && !obs.clean(), "{bad}");
        }
        // through the lease: a granted supervisor releases at once
        use crate::kernel::Recorder;
        use crate::lease::Observation;
        use crate::supervise::{Event, Expect, Supervisor};
        let mut k = Recorder::healthy(6);
        let mut s = Supervisor::new(Expect::new(&SN6, vec![11_890; 6], "Secondary"));
        let clean = Observation {
            heartbeat_fresh: true,
            plugin_ok: true,
            links_ok: true,
            carrier_ok: true,
            pcm_owner_ok: true,
            pcm_state_ok: true,
            pcm_closed: false,
            route_ok: false,
            amps_ok: false,
            demand: true,
        };
        s.tick(clean, &mut k).unwrap();
        assert_eq!(s.tick(clean, &mut k), Ok(Event::Granted));
        let nan = at(&mut o, 6, f32::NAN);
        assert!(matches!(s.tick(nan, &mut k), Ok(Event::Released { .. })));
        assert!(!k.held);
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn the_start_time_parses_from_a_real_proc_stat() {
        let stat = std::fs::read_to_string("/proc/self/stat").unwrap();
        let start = parse_stat_start(&stat).unwrap();
        let r = parse_session(&format!("links=1 carrier=1 mono_ns=1 pid={} start={start}\n", std::process::id()));
        // SAFETY: getuid has no preconditions.
        let uid = unsafe { libc::getuid() };
        assert!(helper_is(&r, Some(&stat), Some(uid), uid));
        assert!(!helper_is(&r, Some(&stat), Some(uid), uid + 1));
    }

    /// J616s under desktop load: the helper (alive) misses its window and
    /// its report is 150 ms old while the engine is healthy and the PCM runs.
    /// No release; a dead helper still releases on the next tick.
    #[test]
    fn a_150_ms_helper_stall_with_a_healthy_engine_does_not_release() {
        use crate::kernel::Recorder;
        use crate::supervise::{Event, Expect, Supervisor};
        let q = 10_666_666u64;
        let mut o = Observer::new(7, 48_000, TICK);
        let mut k = Recorder::healthy(6);
        let mut sup = Supervisor::new(Expect::new(&SN6, vec![11_890; 6], "Secondary"));
        let run = PcmState::Running { owner: PID };
        let mut seq = 0;
        let mut now = 1_000_000_000;
        let mut report = session(now);
        let step = |o: &mut Observer, sup: &mut Supervisor, k: &mut Recorder, now: u64, seq: u64, r| {
            let e = beat(seq, 512, now - 1_000);
            sup.tick(o.observe(&mut || now, &mut E(e), &mut P(run), &mut S(r)), k).unwrap()
        };
        // steady: the helper reports every 50 ms
        for i in 0..30u64 {
            seq += 1;
            now += q;
            if i % 5 == 0 {
                report = session(now);
            }
            step(&mut o, &mut sup, &mut k, now, seq, report);
        }
        assert!(k.held);
        let releases = k.releases;
        // the helper stalls for 150 ms (its last report ages to 150+ ms)
        let stall_end = now + 150_000_000;
        while now < stall_end {
            seq += 1;
            now += q;
            let ev = step(&mut o, &mut sup, &mut k, now, seq, report);
            assert!(matches!(ev, Event::Renewed), "{ev:?} at report age {} ms", (now - report.mono_ns) / 1_000_000);
        }
        assert_eq!(k.releases, releases);
        // it is still bounded: a report past the bound releases
        let old = SessionReport { mono_ns: now - SESSION_STALE_NS - 1, ..report };
        seq += 1;
        now += q;
        assert!(matches!(step(&mut o, &mut sup, &mut k, now, seq, old), Event::Released { .. }));
        // and a dead helper releases at once, whatever its report's age
        let mut o = Observer::new(7, 48_000, TICK);
        let mut sup = Supervisor::new(Expect::new(&SN6, vec![11_890; 6], "Secondary"));
        let mut k = Recorder::healthy(6);
        let mut t = 0;
        for s2 in 1..6u64 {
            t += q;
            step(&mut o, &mut sup, &mut k, t, s2, session(t));
        }
        assert!(k.held);
        t += q;
        let dead = SessionReport { helper_alive: false, ..session(t) };
        assert!(matches!(step(&mut o, &mut sup, &mut k, t, 6, dead), Event::Released { .. }));
    }

    #[test]
    fn the_reason_a_report_did_not_hold_is_named() {
        let mut o = Observer::new(7, 48_000, TICK);
        let now = 2_000_000_000u64;
        o.observe(&mut || 1, &mut E(EngineState::default()), &mut P(PcmState::Closed), &mut S(session(1)));
        let mut why = |r: SessionReport| {
            o.observe(&mut || now, &mut E(EngineState::default()), &mut P(PcmState::Closed), &mut S(r));
            o.session_why()
        };
        assert_eq!(why(session(now)), "");
        assert!(why(SessionReport::default()).starts_with("no report"));
        assert!(why(SessionReport { helper_alive: false, ..session(now) }).starts_with("writer"));
        assert_eq!(why(session(now - SESSION_STALE_NS - 1)), "stale");
        assert_eq!(why(session(now + SESSION_SKEW_NS + 1)), "dated in the future");
        assert!(why(SessionReport { links_ok: false, ..session(now) }).starts_with("the helper reports"));
    }

    /// One tick of a 512-frame engine at 48 kHz whose last beat was `seq`
    /// at `beat_ns`, the PCM running and the helper's report fresh.
    fn sleep_tick(o: &mut Observer, now: u64, seq: u64, beat_ns: u64) -> bool {
        let run = PcmState::Running { owner: PID };
        o.observe(&mut || now, &mut E(beat(seq, 512, beat_ns)), &mut P(run), &mut S(session(now))).heartbeat_fresh
    }

    /// After a sleep the pre-sleep beat never counts, however recent it
    /// looks on CLOCK_MONOTONIC: fresh again only after a beat made after
    /// the first post-sleep read (J316s s2idle grant/release flap).
    #[test]
    fn a_beat_from_before_a_sleep_is_not_fresh() {
        let mut o = Observer::new(7, 48_000, TICK);
        let mut seq = 0;
        let mut t = 0;
        // a steady engine: fresh once the quantum is learnt
        for k in 0..20 {
            t += TICK;
            seq += 1;
            let fresh = sleep_tick(&mut o, t, seq, t - 1);
            assert!(fresh || k < 2, "steady");
        }
        // the system sleeps; at the thaw CLOCK_MONOTONIC has not moved, so
        // the last beat looks a tick old
        o.note_sleep();
        assert!(o.waiting_after_sleep());
        for _ in 0..30 {
            t += TICK;
            assert!(!sleep_tick(&mut o, t, seq, t - TICK), "a pre-sleep beat counted");
        }
        // the engine beats again after the thaw: fresh once it has kept
        // beating for RESUME_SETTLE_NS, and the hold ends
        let first = t + TICK;
        loop {
            t += TICK;
            seq += 1;
            if sleep_tick(&mut o, t, seq, t - 1) {
                break;
            }
            assert!(t - first <= RESUME_SETTLE_NS + TICK, "never fresh again");
        }
        assert!(t - first >= RESUME_SETTLE_NS, "fresh before the settle");
        assert!(!o.waiting_after_sleep());
    }

    /// A beat that landed between the last tick and the sleep is read on
    /// the first tick after it: it sets the floor and does not count.
    #[test]
    fn a_beat_read_first_after_the_sleep_does_not_count() {
        let mut o = Observer::new(7, 48_000, TICK);
        let (mut seq, mut t) = (0, 0);
        for _ in 0..20 {
            t += TICK;
            seq += 1;
            sleep_tick(&mut o, t, seq, t - 1);
        }
        o.note_sleep();
        t += TICK;
        seq += 1;
        assert!(!sleep_tick(&mut o, t, seq, t - 1));
        t += TICK;
        assert!(!sleep_tick(&mut o, t, seq, t - TICK));
        t += TICK;
        seq += 1;
        assert!(!sleep_tick(&mut o, t, seq, t - 1), "fresh without the settle");
    }

    /// No beat after a sleep: the heartbeat stays stale, so nothing grants.
    #[test]
    fn no_beat_after_a_sleep_stays_stale() {
        let mut o = Observer::new(7, 48_000, TICK);
        let (mut seq, mut t) = (0, 0);
        for _ in 0..20 {
            t += TICK;
            seq += 1;
            sleep_tick(&mut o, t, seq, t - 1);
        }
        o.note_sleep();
        for _ in 0..1000 {
            t += TICK;
            assert!(!sleep_tick(&mut o, t, seq, t - 1));
        }
        assert!(o.waiting_after_sleep());
    }

    /// Ticks with the engine silent since `beat_ns` (its last beat `seq`)
    /// and the PCM in state `p`, from `from` to `to`: whether every tick was
    /// fresh, and the first stale tick.
    fn silent_run(o: &mut Observer, from: u64, to: u64, seq: u64, beat_ns: u64, p: PcmState) -> Option<u64> {
        let mut t = from;
        while t <= to {
            let fresh =
                o.observe(&mut || t, &mut E(beat(seq, 512, beat_ns)), &mut P(p), &mut S(session(t))).heartbeat_fresh;
            if !fresh {
                return Some(t);
            }
            t += TICK;
        }
        None
    }

    /// After a sleep: beats every tick until the heartbeat is fresh again
    /// (the settle); returns (seq, t) of that fresh tick.
    fn settle(o: &mut Observer, mut seq: u64, mut t: u64) -> (u64, u64) {
        for _ in 0..200 {
            t += TICK;
            seq += 1;
            let c = PcmState::Closed;
            if o.observe(&mut || t, &mut E(beat(seq, 512, t)), &mut P(c), &mut S(session(t))).heartbeat_fresh {
                return (seq, t);
            }
        }
        panic!("never fresh after the sleep");
    }

    /// A stall during the settle starts it again from the next beat.
    #[test]
    fn a_stall_during_the_settle_starts_it_again() {
        let mut o = Observer::new(7, 48_000, TICK);
        let (mut seq, mut t) = steady(&mut o, PcmState::Closed);
        o.note_sleep();
        for _ in 0..20 {
            t += TICK;
            seq += 1;
            assert!(!sleep_tick(&mut o, t, seq, t - 1));
        }
        // a 100 ms stall
        let stall = t;
        for _ in 0..10 {
            t += TICK;
            assert!(!sleep_tick(&mut o, t, seq, stall));
        }
        let restart = t;
        loop {
            t += TICK;
            seq += 1;
            if sleep_tick(&mut o, t, seq, t - 1) {
                break;
            }
            assert!(t - restart < 2 * RESUME_SETTLE_NS, "never fresh again");
        }
        assert!(t - restart >= RESUME_SETTLE_NS);
    }

    /// A steady engine with the PCM `p`, the last beat at `t`; returns (seq, t).
    fn steady(o: &mut Observer, p: PcmState) -> (u64, u64) {
        let (mut seq, mut t) = (0, 0);
        for _ in 0..30 {
            t += TICK;
            seq += 1;
            o.observe(&mut || t, &mut E(beat(seq, 512, t - 1)), &mut P(p), &mut S(session(t)));
        }
        (seq, t)
    }

    /// The first grant after a sleep: the re-link and the sink's open and
    /// prepare on just-resumed hardware pause the heartbeat for longer than
    /// at boot. While the PCM is the engine's own and not running, the
    /// heartbeat may be RESUME_GRACE_NS old until the first beat after the
    /// grant (J316s: the lease flapped ~120 ms after every post-resume grant).
    #[test]
    fn the_first_grant_after_a_sleep_rides_out_the_reopen() {
        let open = PcmState::Open { owner: PID };
        let mut o = Observer::new(7, 48_000, TICK);
        let (seq, t) = steady(&mut o, PcmState::Closed);
        o.note_sleep();
        let (seq, t) = settle(&mut o, seq, t);
        o.note_grant(t);
        // no beat while the sink opens and prepares: fresh well past the boot-time bound
        let stale =
            silent_run(&mut o, t + TICK, t + 2_000_000_000, seq, t, open).expect("a silent engine never goes stale");
        assert!(stale - t > 300_000_000, "released after {} ms", (stale - t) / 1_000_000);
        assert!(stale - t <= RESUME_GRACE_NS + stale_ns(512, 48_000, TICK) + TICK, "the window is bounded");
    }

    /// The same pause with no sleep before the grant keeps the boot-time bound.
    #[test]
    fn without_a_sleep_the_grant_grace_is_unchanged() {
        let open = PcmState::Open { owner: PID };
        let mut o = Observer::new(7, 48_000, TICK);
        let (seq, t) = steady(&mut o, PcmState::Closed);
        o.note_grant(t);
        let stale = silent_run(&mut o, t + TICK, t + 2_000_000_000, seq, t, open).unwrap();
        assert!(stale - t <= GRANT_GRACE_NS + stale_ns(512, 48_000, TICK) + TICK);
    }

    /// A RUNNING PCM, a Closed one, or another owner never gets the resume
    /// window: something could reach the amps.
    #[test]
    fn the_resume_window_never_covers_a_running_or_foreign_pcm() {
        for p in [PcmState::Running { owner: PID }, PcmState::Closed, PcmState::Open { owner: PID + 1 }] {
            let mut o = Observer::new(7, 48_000, TICK);
            let (seq, t) = steady(&mut o, PcmState::Closed);
            o.note_sleep();
            let (seq, t) = settle(&mut o, seq, t);
            o.note_grant(t);
            let stale = silent_run(&mut o, t + TICK, t + 2_000_000_000, seq, t, p).unwrap();
            assert!(stale - t <= GRANT_GRACE_NS + START_GRACE_NS + stale_ns(512, 48_000, TICK) + TICK, "{p:?}");
        }
    }

    /// Only the first grant after the sleep gets the window, and a beat
    /// after the grant ends it.
    #[test]
    fn the_resume_window_is_one_grant_and_ends_at_the_next_beat() {
        let open = PcmState::Open { owner: PID };
        let mut o = Observer::new(7, 48_000, TICK);
        let (seq, t) = steady(&mut o, PcmState::Closed);
        o.note_sleep();
        let (seq, t) = settle(&mut o, seq, t);
        o.note_grant(t);
        // a beat after the grant: from here the boot-time rules apply
        let (seq, t) = (seq + 1, t + TICK);
        assert!(o.observe(&mut || t, &mut E(beat(seq, 512, t)), &mut P(open), &mut S(session(t))).heartbeat_fresh);
        let stale = silent_run(&mut o, t + TICK, t + 2_000_000_000, seq, t, open).unwrap();
        assert!(stale - t <= GRANT_GRACE_NS + stale_ns(512, 48_000, TICK) + TICK);
        // a second grant in the same wake: no window either
        let (seq, t) = (seq + 1, stale + TICK);
        o.observe(&mut || t, &mut E(beat(seq, 512, t)), &mut P(PcmState::Closed), &mut S(session(t)));
        o.note_grant(t);
        let stale2 = silent_run(&mut o, t + TICK, t + 2_000_000_000, seq, t, open).unwrap();
        assert!(stale2 - t <= GRANT_GRACE_NS + stale_ns(512, 48_000, TICK) + TICK);
    }

    /// A WirePlumber restart under a grant (J413): the engine stops beating
    /// while the graph is rebuilt, then beats in short runs while it comes
    /// back. After the fault release the heartbeat counts as fresh only once
    /// the engine has beaten on every tick for GRAPH_SETTLE_NS, so the runs
    /// give one grant, not one each.
    #[test]
    fn after_a_stale_release_the_graph_settles_before_the_heartbeat_counts() {
        let mut o = Observer::new(7, 48_000, TICK);
        let (mut seq, mut t) = (0, 0);
        for _ in 0..20 {
            t += TICK;
            seq += 1;
            sleep_tick(&mut o, t, seq, t - 1);
        }
        let why = Observation { heartbeat_fresh: false, ..Observation::default() };
        o.note_fault_release(&why);
        assert!(o.graph_settling());
        // runs of beats shorter than the settle, each ended by a pause
        for _ in 0..3 {
            for _ in 0..(GRAPH_SETTLE_NS / TICK - 2) {
                t += TICK;
                seq += 1;
                assert!(!sleep_tick(&mut o, t, seq, t - 1), "fresh while the graph settles");
            }
            for _ in 0..5 {
                t += TICK;
                assert!(!sleep_tick(&mut o, t, seq, t - 5 * TICK));
            }
        }
        // then steady: fresh once it has beaten for the whole settle
        let first = t + TICK;
        loop {
            t += TICK;
            seq += 1;
            if sleep_tick(&mut o, t, seq, t - 1) {
                break;
            }
            assert!(t - first <= GRAPH_SETTLE_NS + TICK, "never fresh again");
        }
        assert!(t - first >= GRAPH_SETTLE_NS, "fresh before the settle");
        assert!(!o.graph_settling());
        // and from then on as before
        for _ in 0..3 {
            t += TICK;
            seq += 1;
            assert!(sleep_tick(&mut o, t, seq, t - 1));
        }
    }

    /// A PCM opened by another process is a graph change too; every other
    /// fault keeps the plain two clean ticks.
    #[test]
    fn only_a_stale_heartbeat_or_a_foreign_owner_waits_for_the_settle() {
        let clean = Observation {
            heartbeat_fresh: true,
            plugin_ok: true,
            links_ok: true,
            carrier_ok: true,
            pcm_owner_ok: true,
            pcm_state_ok: true,
            pcm_closed: false,
            route_ok: true,
            amps_ok: true,
            demand: true,
        };
        for (why, settles) in [
            (Observation { heartbeat_fresh: false, ..clean }, true),
            (Observation { pcm_owner_ok: false, ..clean }, true),
            (Observation { heartbeat_fresh: false, links_ok: false, ..clean }, true),
            (Observation { links_ok: false, ..clean }, false),
            (Observation { pcm_state_ok: false, ..clean }, false),
            (Observation { plugin_ok: false, ..clean }, false),
        ] {
            let mut o = Observer::new(7, 48_000, TICK);
            let (mut seq, mut t) = (0, 0);
            for _ in 0..20 {
                t += TICK;
                seq += 1;
                sleep_tick(&mut o, t, seq, t - 1);
            }
            o.note_fault_release(&why);
            assert_eq!(o.graph_settling(), settles, "{why:?}");
            t += TICK;
            seq += 1;
            assert_eq!(sleep_tick(&mut o, t, seq, t - 1), !settles, "{why:?}");
        }
    }

    /// A stream that starts from idle is not a graph change: it still needs
    /// only the two clean ticks.
    #[test]
    fn a_stream_from_idle_does_not_wait_for_the_settle() {
        let mut o = Observer::new(7, 48_000, TICK);
        let (mut seq, mut t) = (0, 0);
        for k in 0..20 {
            t += TICK;
            seq += 1;
            let fresh = sleep_tick(&mut o, t, seq, t - 1);
            assert!(fresh || k < 2);
        }
        assert!(!o.graph_settling());
    }

    /// A mid-stream re-prepare (`RUNNING -> [XRUN] -> SETUP -> [PREPARED] ->
    /// RUNNING`, well past `GRANT_GRACE_WINDOW_NS`) where `snd_pcm_prepare`
    /// blocks PipeWire's data thread for 62–200 ms: the lease stays renewed
    /// through `Setup` and the one-shot handoff into `Open`/`Running`, and
    /// steady-state `Running` is strict again on the first post-prepare beat.
    #[test]
    fn midstream_reprepare_survives_slow_prepare_without_releasing() {
        use crate::lease::{Action, Lease};

        let run = PcmState::Running { owner: PID };
        let setup = PcmState::Setup { owner: PID };
        let open = PcmState::Open { owner: PID };
        let xrun = PcmState::Xrun { owner: PID };

        for (with_xrun, with_open, prepare_ms) in
            [(false, true, 65u64), (false, false, 65), (true, true, 65), (true, false, 180)]
        {
            let mut o = Observer::new(7, 48_000, TICK);
            let mut lease = Lease::default();
            let mut seq = 0u64;
            let mut now = 1_000_000_000u64;
            let mut mono = now;
            let mut step = |o: &mut Observer, now: u64, beat_now: bool, pcm: PcmState| {
                if beat_now {
                    seq += 1;
                    mono = now - 1_000;
                }
                let obs = o.observe(&mut || now, &mut E(beat(seq, 512, mono)), &mut P(pcm), &mut S(session(now)));
                Observation { route_ok: true, amps_ok: true, ..obs }
            };
            // Steady playback well past GRANT_GRACE_WINDOW_NS (500 ms).
            let mut granted = false;
            for _ in 0..50 {
                now += TICK;
                let a = lease.tick(step(&mut o, now, true, run));
                if a == Action::Renew && !granted {
                    granted = true;
                    o.note_grant(now);
                }
            }
            assert!(lease.held());
            // Optional XRUN tick before do_drop -> SETUP.
            if with_xrun {
                now += TICK;
                assert_eq!(lease.tick(step(&mut o, now, false, xrun)), Action::Renew);
            }
            // snd_pcm_prepare runs in SETUP with no engine beats.
            for k in 0..(prepare_ms / 10) {
                now += TICK;
                assert_eq!(
                    lease.tick(step(&mut o, now, false, setup)),
                    Action::Renew,
                    "setup tick {k} ({with_xrun}, {with_open}, {prepare_ms} ms)"
                );
            }
            // Optional PREPARED tick before snd_pcm_start.
            if with_open {
                now += TICK;
                assert_eq!(lease.tick(step(&mut o, now, false, open)), Action::Renew, "prepared handoff");
            }
            // First Running tick after prepare, before the first period IRQ beat.
            now += TICK;
            assert_eq!(lease.tick(step(&mut o, now, false, run)), Action::Renew, "running handoff");
            // First post-prepare beat arrives within one quantum: the 500 ms
            // prepare allowance is gone immediately.
            now += TICK;
            let strict = stale_ns(512, 48_000, TICK);
            assert_eq!(lease.tick(step(&mut o, now, true, run)), Action::Renew, "first post-prepare beat");
            // After steady running past START_GRACE_NS, strict bound applies.
            for _ in 0..6 {
                now += TICK;
                assert_eq!(lease.tick(step(&mut o, now, true, run)), Action::Renew);
            }
            let last_beat = now - 1_000;
            assert!(step(&mut o, last_beat + strict, false, run).heartbeat_fresh);
            assert!(!step(&mut o, last_beat + strict + 1, false, run).heartbeat_fresh);
        }
    }

    /// After a slow `Setup`, `Running` without a post-prepare beat ends at the
    /// strict bound (`2 quanta + tick`) counted from the last `Setup` tick,
    /// the earliest DMA can have started, and `Open` (`PREPARED`) expires at
    /// `START_GRACE_NS`.
    #[test]
    fn prepare_handoff_keeps_running_within_strict_bound() {
        let setup = PcmState::Setup { owner: PID };
        let open = PcmState::Open { owner: PID };
        let run = PcmState::Running { owner: PID };

        for q in [512u64, 2048] {
            let period = q * 1_000_000_000 / 48_000;
            let mut o = Observer::new(7, 48_000, TICK);
            let mut seq = 0u64;
            let mut t = 1_000_000_000u64;
            for _ in 0..5 {
                t += period;
                seq += 1;
                o.observe(&mut || t, &mut E(beat(seq, q, t)), &mut P(run), &mut S(session(t)));
            }
            let last = t;
            let old = beat(seq, q, last);
            let at = |o: &mut Observer, now: u64, pcm: PcmState| {
                o.observe(&mut || now, &mut E(old), &mut P(pcm), &mut S(session(now))).heartbeat_fresh
            };
            // 100 ms prepare in Setup (well past START_GRACE_NS at 512).
            let mut now = last + TICK;
            while now <= last + 100_000_000 {
                assert!(at(&mut o, now, setup), "q={q} setup at {}", now - last);
                now += TICK;
            }
            // Transitions to Running with no beat: strict from the last Setup tick.
            let last_setup = now - TICK;
            let strict = stale_ns(q, 48_000, TICK);
            assert!(at(&mut o, now, run), "q={q} first running tick");
            assert!(at(&mut o, last_setup + strict, run), "q={q} at the strict bound");
            assert!(!at(&mut o, last_setup + strict + 1, run), "q={q} past the strict bound must be stale");
        }

        // Hanging in Open (PREPARED) after Setup expires at START_GRACE_NS.
        let mut o = Observer::new(7, 48_000, TICK);
        let (seq, last) = steady(&mut o, run);
        let old = beat(seq, 512, last - 1);
        let at = |o: &mut Observer, now: u64, pcm: PcmState| {
            o.observe(&mut || now, &mut E(old), &mut P(pcm), &mut S(session(now))).heartbeat_fresh
        };
        assert!(at(&mut o, last + 100_000_000, setup));
        let prep_done = last + 110_000_000;
        assert!(at(&mut o, prep_done, open));
        assert!(at(&mut o, prep_done + START_GRACE_NS - 1, open));
        assert!(!at(&mut o, prep_done + START_GRACE_NS, open));
        // Entering Running after the Open handoff already expired stays stale.
        assert!(!at(&mut o, prep_done + START_GRACE_NS + 1, run));
    }

    /// A late first `Running` tick cannot stretch the handoff: DMA can start
    /// right after the last `Setup` sample, so with that sample 12 ms before
    /// the first `Running` one and two 10 ms ticks after it (512 frames at
    /// 48 kHz), the tick at 32 ms of possible DMA with no new beat releases
    /// instead of renewing past the 31,333,333 ns strict bound.
    #[test]
    fn prepare_handoff_counts_running_from_the_last_setup_sample() {
        use crate::lease::{Action, Lease};

        let setup = PcmState::Setup { owner: PID };
        let run = PcmState::Running { owner: PID };
        let mut o = Observer::new(7, 48_000, TICK);
        let mut lease = Lease::default();
        let (seq, last) = steady(&mut o, run);
        let old = beat(seq, 512, last - 1);
        let mut tick = |o: &mut Observer, now: u64, pcm: PcmState| {
            let obs = o.observe(&mut || now, &mut E(old), &mut P(pcm), &mut S(session(now)));
            lease.tick(Observation { route_ok: true, amps_ok: true, ..obs })
        };
        // Grant on clean steady ticks, then a 100 ms prepare with no beats.
        assert_eq!(tick(&mut o, last, run), Action::StayReleased);
        assert_eq!(tick(&mut o, last + 1, run), Action::Renew);
        let mut setup_t = last;
        for _ in 0..10 {
            setup_t += TICK;
            assert_eq!(tick(&mut o, setup_t, setup), Action::Renew);
        }
        let strict = stale_ns(512, 48_000, TICK);
        assert_eq!(strict, 31_333_333);
        let first_run = setup_t + 12_000_000;
        assert_eq!(tick(&mut o, first_run, run), Action::Renew, "delayed first running tick");
        assert_eq!(tick(&mut o, first_run + TICK, run), Action::Renew);
        let late = first_run + 2 * TICK;
        assert!(late - setup_t > strict);
        assert_eq!(tick(&mut o, late, run), Action::Release, "renewed {} ns after the last Setup", late - setup_t);
    }

    /// `Setup` cannot resurrect an already-stale beat, cannot run forever,
    /// cannot reset its handoff by bouncing `Running -> Setup -> Running`
    /// without a new beat, cannot cross a fault or generation change, and
    /// cannot satisfy `graph_settle` or `after_sleep` without real beats.
    #[test]
    fn prepare_grace_cannot_resurrect_oscillate_or_bypass_settle() {
        let setup = PcmState::Setup { owner: PID };
        let open = PcmState::Open { owner: PID };
        let run = PcmState::Running { owner: PID };

        // 1. An already-stale beat entering Setup stays stale.
        for from in [PcmState::Closed, open, run] {
            let mut o = Observer::new(7, 48_000, TICK);
            let (seq, last) = steady(&mut o, from);
            let old = beat(seq, 512, last - 1);
            let stale_t = last + stale_ns(512, 48_000, TICK) + START_GRACE_NS + TICK;
            assert!(!o.observe(&mut || stale_t, &mut E(old), &mut P(from), &mut S(session(stale_t))).heartbeat_fresh);
            assert!(
                !o.observe(&mut || stale_t + TICK, &mut E(old), &mut P(setup), &mut S(session(stale_t + TICK)))
                    .heartbeat_fresh,
                "stale beat from {from:?} must not resurrect in Setup"
            );
        }

        // 2. Staying in Setup forever is bounded by PREPARE_GRACE_NS.
        {
            let mut o = Observer::new(7, 48_000, TICK);
            let (seq, last) = steady(&mut o, run);
            let old = beat(seq, 512, last - 1);
            let deadline = (last - 1) + stale_ns(512, 48_000, TICK) + PREPARE_GRACE_NS;
            assert!(
                o.observe(&mut || last + TICK, &mut E(old), &mut P(setup), &mut S(session(last + TICK)))
                    .heartbeat_fresh
            );
            assert!(o.observe(&mut || deadline, &mut E(old), &mut P(setup), &mut S(session(deadline))).heartbeat_fresh);
            assert!(
                !o.observe(&mut || deadline + 1, &mut E(old), &mut P(setup), &mut S(session(deadline + 1)))
                    .heartbeat_fresh
            );
        }

        // 3. Bouncing Setup -> Running -> Setup -> Running without a new beat
        //    never resets the running deadline.
        {
            let mut o = Observer::new(7, 48_000, TICK);
            let (seq, last) = steady(&mut o, run);
            let old = beat(seq, 512, last - 1);
            let at = |o: &mut Observer, now: u64, pcm: PcmState| {
                o.observe(&mut || now, &mut E(old), &mut P(pcm), &mut S(session(now))).heartbeat_fresh
            };
            assert!(at(&mut o, last + 100_000_000, setup));
            let run0 = last + 110_000_000;
            let two_quanta = stale_ns(512, 48_000, TICK) - TICK;
            assert!(at(&mut o, run0, run));
            assert!(at(&mut o, run0 + 10_000_000, setup));
            assert!(at(&mut o, run0 + 15_000_000, run));
            assert!(!at(&mut o, run0 + two_quanta + 1, run), "oscillating Setup/Running must not extend");
        }

        // 4. Faults, foreign owners, and engine generation changes clear it.
        {
            let mut base = Observer::new(7, 48_000, TICK);
            let (seq, last) = steady(&mut base, run);
            let old = beat(seq, 512, last - 1);
            for (e, pcm) in [
                (old, PcmState::Closed),
                (old, PcmState::Unknown),
                (old, PcmState::Stopped { owner: PID }),
                (old, PcmState::Xrun { owner: PID }),
                (old, PcmState::Setup { owner: PID + 1 }),
                (EngineState { pid: PID + 1, ..old }, PcmState::Setup { owner: PID + 1 }),
                (EngineState { valid: false, ..old }, setup),
                (EngineState { seq: seq - 1, ..old }, setup),
            ] {
                let mut o = Observer::new(7, 48_000, TICK);
                let (s, l) = steady(&mut o, run);
                assert_eq!((s, l), (seq, last));
                let t1 = last + 100_000_000;
                assert!(o.observe(&mut || t1, &mut E(old), &mut P(setup), &mut S(session(t1))).heartbeat_fresh);
                o.observe(&mut || t1 + TICK, &mut E(e), &mut P(pcm), &mut S(session(t1 + TICK)));
                assert!(
                    !o.observe(&mut || t1 + 2 * TICK, &mut E(old), &mut P(run), &mut S(session(t1 + 2 * TICK)))
                        .heartbeat_fresh,
                    "{e:?}, {pcm:?}"
                );
            }
        }

        // 5. During graph_settle or after_sleep, sitting in Setup without beats
        //    never satisfies the settle window.
        {
            let mut o = Observer::new(7, 48_000, TICK);
            let (seq, last) = steady(&mut o, run);
            let old = beat(seq, 512, last - 1);
            o.note_fault_release(&Observation { heartbeat_fresh: false, ..Observation::default() });
            for k in 1..40u64 {
                let t = last + k * TICK;
                assert!(
                    !o.observe(&mut || t, &mut E(old), &mut P(setup), &mut S(session(t))).heartbeat_fresh,
                    "graph_settle satisfied without beats at tick {k}"
                );
            }
            assert!(o.graph_settling());
        }
    }

    #[test]
    fn speaker_start_error_blocks_grants_even_with_demand_and_a_fresh_hold_beat() {
        use crate::kernel::Recorder;
        use crate::supervise::{Event, Expect, Supervisor};

        let mut o = Observer::new(7, 48_000, TICK);
        let mut k = Recorder::healthy(6);
        let mut s = Supervisor::new(Expect::new(&SN6, vec![11_890; 6], "Secondary"));
        let mut tick = |seq, links_ok| {
            let now = seq * TICK;
            let report = SessionReport { links_ok, ..session(now) };
            let obs = o.observe(&mut || now, &mut E(beat(seq, 512, now)), &mut P(PcmState::Closed), &mut S(report));
            assert!(obs.demand && obs.pcm_closed);
            s.tick(obs, &mut k).unwrap()
        };
        // The helper reports links=0 play=1 while the speaker sink is in
        // error. No grant on the hold driver alone, even after many beats.
        for seq in 1..=8 {
            assert_eq!(tick(seq, false), Event::StayedReleased);
        }
        assert_eq!(tick(9, true), Event::StayedReleased);
        assert_eq!(tick(10, true), Event::Granted);
        // A start can also fail just after the grant. Release on the error
        // report itself, before the stalled engine's heartbeat ages out.
        let Event::Released { why } = tick(11, false) else { panic!("expected fault release") };
        assert!(why.heartbeat_fresh && !why.links_ok && why.demand && why.pcm_closed);
        assert_eq!(tick(12, false), Event::StayedReleased);
        assert!(!k.held);
    }

    /// Issue #416: when a short stream ends at a 512-frame quantum, PipeWire
    /// can close the speaker PCM and stop driving the engine right before the
    /// session helper reports `demand = false`, so the last beat's `mono_ns`
    /// crosses the 31.33 ms staleness bound on the close tick. With `!demand`,
    /// `PcmState::Closed`, and every other check holding, the supervisor must
    /// withdraw immediately as `Event::Idle` (no `graph_settle`, no short-grant
    /// backoff) while still resetting `clean_run` so the next stream needs two
    /// fresh ticks. Any non-closed PCM state, active demand, or failed check
    /// still takes `Event::Released`.
    #[test]
    fn stale_heartbeat_when_stream_closes_idle_is_not_a_fault_release() {
        use crate::kernel::Recorder;
        use crate::lease::Regrant;
        use crate::supervise::{Event, Expect, Supervisor};

        let run = PcmState::Running { owner: PID };
        let setup_granted = || {
            let mut o = Observer::new(7, 48_000, TICK);
            let mut k = Recorder::healthy(6);
            let mut s = Supervisor::new(Expect::new(&SN6, vec![11_890; 6], "Secondary"));
            let mut r = Regrant::default();
            let mut seq = 0u64;
            let mut t = 0u64;
            for _ in 0..10 {
                t += TICK;
                seq += 1;
                let e = beat(seq, 512, t - 4_143_978);
                let obs = o.observe(&mut || t, &mut E(e), &mut P(run), &mut S(session(t)));
                if matches!(s.tick(obs, &mut k).unwrap(), Event::Granted) {
                    o.note_grant(t);
                    r.granted(t);
                }
            }
            // advance past GRANT_GRACE_WINDOW_NS so only the strict 31.33 ms bound applies
            for _ in 0..30 {
                t += TICK;
                seq += 1;
                let e = beat(seq, 512, t - 4_143_978);
                let obs = o.observe(&mut || t, &mut E(e), &mut P(run), &mut S(session(t)));
                assert_eq!(s.tick(obs, &mut k).unwrap(), Event::Renewed);
            }
            assert!(k.held);
            (o, k, s, r, seq, t)
        };

        // Hold the last beat across 10 ms and 20 ms while demand is still true,
        // then close the PCM and drop demand at +29.069 ms (header age 33.213 ms > 31.333 ms).
        {
            let (mut o, mut k, mut s, mut r, seq, last) = setup_granted();
            let held_beat = beat(seq, 512, last - 4_143_978);
            for dt in [10_000_000u64, 20_000_000] {
                let t = last + dt;
                let obs = o.observe(&mut || t, &mut E(held_beat), &mut P(run), &mut S(session(t)));
                assert_eq!(s.tick(obs, &mut k).unwrap(), Event::Renewed);
            }
            let close_t = last + 29_069_000;
            let idle_s = SessionReport { demand: false, ..session(close_t) };
            let obs = o.observe(&mut || close_t, &mut E(held_beat), &mut P(PcmState::Closed), &mut S(idle_s));
            assert!(!obs.heartbeat_fresh, "beat age 33.213 ms exceeds strict 31.333 ms bound");
            assert!(obs.pcm_closed);
            assert_eq!(s.tick(obs, &mut k).unwrap(), Event::Idle);
            assert!(!k.held, "kernel lease must be withdrawn immediately");
            assert!(!o.graph_settling());
            r.released(close_t, false);
            r.idle();
            assert!(!r.holding(close_t));

            // Next stream arrives on the following ticks: needs 2 clean ticks (20 ms), not 320 ms.
            let t1 = close_t + TICK;
            let obs1 = o.observe(&mut || t1, &mut E(beat(seq + 1, 512, t1 - 1)), &mut P(run), &mut S(session(t1)));
            assert_eq!(s.tick(obs1, &mut k).unwrap(), Event::StayedReleased);
            let t2 = t1 + TICK;
            let obs2 = o.observe(&mut || t2, &mut E(beat(seq + 2, 512, t2 - 1)), &mut P(run), &mut S(session(t2)));
            assert_eq!(s.tick(obs2, &mut k).unwrap(), Event::Granted);
            assert!(k.held);
        }

        // Negative controls: non-closed PCM states (even with demand=false),
        // active demand on a closed PCM, and any failed session/plugin/kernel check
        // all still take Event::Released and arm graph_settle.
        let non_closed = [
            PcmState::Running { owner: PID },
            PcmState::Open { owner: PID },
            PcmState::Setup { owner: PID },
            PcmState::Opening,
            PcmState::Xrun { owner: PID },
            PcmState::Stopped { owner: PID },
            PcmState::Unknown,
        ];
        for pcm in non_closed {
            let (mut o, mut k, mut s, _, seq, last) = setup_granted();
            let held_beat = beat(seq, 512, last - 4_143_978);
            // age far enough past any opening/prepare/start grace too
            let t = last + 600_000_000;
            let idle_s = SessionReport { demand: false, ..session(t) };
            let obs = o.observe(&mut || t, &mut E(held_beat), &mut P(pcm), &mut S(idle_s));
            assert!(!obs.pcm_closed);
            let ev = s.tick(obs, &mut k).unwrap();
            assert!(matches!(ev, Event::Released { .. }), "{pcm:?} -> {ev:?}");
            assert!(!k.held);
        }
        // demand still true with Closed PCM -> fault release
        {
            let (mut o, mut k, mut s, _, seq, last) = setup_granted();
            let held_beat = beat(seq, 512, last - 4_143_978);
            let t = last + 29_069_000;
            let obs = o.observe(&mut || t, &mut E(held_beat), &mut P(PcmState::Closed), &mut S(session(t)));
            let ev = s.tick(obs, &mut k).unwrap();
            assert!(matches!(ev, Event::Released { .. }), "demand=true -> {ev:?}");
            assert!(!k.held);
        }
        // links_ok false with Closed PCM and demand false -> fault release
        {
            let (mut o, mut k, mut s, _, seq, last) = setup_granted();
            let held_beat = beat(seq, 512, last - 4_143_978);
            let t = last + 29_069_000;
            let bad_s = SessionReport { demand: false, links_ok: false, ..session(t) };
            let obs = o.observe(&mut || t, &mut E(held_beat), &mut P(PcmState::Closed), &mut S(bad_s));
            let ev = s.tick(obs, &mut k).unwrap();
            assert!(matches!(ev, Event::Released { .. }), "links_ok=false -> {ev:?}");
            assert!(!k.held);
        }
    }
}
