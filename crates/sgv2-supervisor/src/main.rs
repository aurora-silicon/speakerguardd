//! speakerguardd v2: the supervisor loop.
//!
//! ```text
//! speakerguardd [--card <N|ID>] --pcm <D> --uid <UID> --params <blob> [--selfcheck <record>]
//! ```
//!
//! - Identifies the Mac from the device tree and refuses a parameter blob
//!   compiled for another board, for another channel count, or with no
//!   operating point or CRC (exit 78, not restarted).
//! - Refuses to run without a passing first-boot self-check
//!   (speakerguardd-selfcheck, `--selfcheck`, default
//!   /var/lib/speakerguardd/selfcheck.bind) for exactly this board, kernel
//!   release and parameter blob, and grants only while the session helper
//!   reports that the protect stage was built with the wiring it proved. A
//!   board the supervisor's table does not know runs from the record's
//!   derived description.
//! - Publishes the blob for the plugin (`/run/speakerguardd/params.bin`, by
//!   atomic rename), keeps or creates the plugin's engine page for user
//!   `UID`, and gives the session helper a directory of its own
//!   (`/run/speakerguardd/<uid>/helper/`, setgid root) where it renames its
//!   report into place.
//! - Waits, with a bounded backoff and the systemd watchdog fed, for the
//!   speaker card (`--card`, by index or id; the machine's own card by
//!   default) and its speaker PCM, then takes ownership of "Speaker
//!   Protection". A card without that control is not a v2 kernel: exit 78.
//! - Every 10 ms (absolute deadlines, SCHED_FIFO when permitted, memory
//!   locked) it reads the engine page, the speaker PCM's state and the
//!   session helper's report, and renews the 30 ms lease only while every
//!   check holds; any fault releases at once. The PCM's `/proc` status can
//!   block for tens of ms while a stream closes, so a separate thread reads
//!   it, and the loop only takes that thread's latest snapshot: a snapshot
//!   older than `PCM_SNAPSHOT_MAX_NS` is no proof. When the reader sees the
//!   PCM go to XRUN, paused, suspended, unreadable or a new owner, it wakes
//!   the loop for an extra tick at once (an eventfd), so a paused or
//!   suspended stream or a new owner is released within the reader's 1 ms
//!   poll instead of at the next 10 ms tick (B2 measured 11.7 ms from XRUN
//!   to release, 31.0 ms to the floor, on 0d7ee6c). An XRUN is now held
//!   for the sink's recovery, up to the heartbeat bound and a short grace
//!   (see `observe`).
//! - With nothing playing (no grant, no demand) for half a second it goes
//!   idle (see `pace`): the pollers read every second and the loop ticks
//!   every 250 ms or when the helper renames a new report into place. A demand
//!   wakes everything to full rate before it can lead to a grant. The RT loop
//!   and pollers keep `uclamp_min = 0` and prefer efficiency cores on
//!   heterogeneous SoCs so active playback does not wake or boost performance
//!   clusters.
//! - Exits on losing ownership or any kernel error: closing the control file
//!   withdraws protection at once.
//!
//! TODO(lane A, #209): compile the blob from the bundle instead of `--params`.

#[cfg(target_os = "linux")]
fn main() {
    std::process::exit(linux::run());
}

#[cfg(not(target_os = "linux"))]
fn main() {
    eprintln!("speakerguardd runs on Linux only");
    std::process::exit(78);
}

#[cfg(target_os = "linux")]
mod linux {
    use std::io::Read;
    use std::os::unix::fs::PermissionsExt;
    use std::path::{Path, PathBuf};
    use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
    use std::sync::Arc;

    use sgv2_lv2::cpus::prefer_efficiency_cores;
    use sgv2_lv2::page::{EnginePage, LAYOUT, MAGIC, PAGE_BYTES};
    use sgv2_supervisor::kernel::{Kernel, KernelError, Macaudio};
    use sgv2_supervisor::lease::{LapseCause, LapseWitness, Observation, Regrant};
    use sgv2_supervisor::machine::{blob_full_scales, board_from_compatible, Machine};
    use sgv2_supervisor::observe::{
        combine, helper_is, owner_to_tgid, parse_pcm_info, parse_pcm_status, parse_session, parse_tgid,
        speaker_pcm_problem, EngineState, EngineView, Observer, PcmInfo, PcmState, PcmView, SessionReport, SessionView,
    };
    use sgv2_supervisor::pace::{self, Change, Pace, ReadyNote, Spell};
    use sgv2_supervisor::selfcheck;
    use sgv2_supervisor::supervise::{Corrected, Event, Expect, Fatal, Supervisor};

    const TICK_NS: u64 = 10_000_000;
    // The idle tick refreshes the engine page's Amps::Held word; keep it
    // within half of AMPS_STALE_NS so pre-roll never sees an expired word.
    const _: () = assert!(pace::IDLE_TICK_NS * 2 <= sgv2_lv2::page::AMPS_STALE_NS);
    /// How long the speaker PCM runs before the plugin lets a wake's held
    /// frames out: two quanta, about the lead macOS gives its speaker engine
    /// before a client's first frame (1172 frames at 48 kHz,
    /// traces/audio/20261111-m1pro-macos-speaker-wake).
    const AMPS_SETTLE_FRAMES: u64 = 1024;
    const EX_CONFIG: i32 = 78;
    const EX_UNAVAILABLE: i32 = 69;
    /// The PCM reader's period.
    const PCM_POLL_NS: u64 = 1_000_000;
    /// The helper checker's active period: with `pidfd_open` watching the
    /// live helper for immediate exit notification (and kicks from the main
    /// loop when a new helper PID appears), the periodic check runs at 20 Hz
    /// — 5x faster than `HELPER_CHECK_MAX_NS` (250 ms) and 10x faster than
    /// `SESSION_STALE_NS` (500 ms).
    const HELPER_POLL_NS: u64 = 50_000_000;
    /// A PCM snapshot whose read started longer ago than this is Unknown.
    const PCM_SNAPSHOT_MAX_NS: u64 = 12_000_000;
    /// How long a status read blocked behind an open in progress reads as
    /// Opening: no stream can start before that open returns, and the read
    /// that follows it proves the owner at once. The J700's speaker PCM takes
    /// ~190 ms to open (its first open after a grant).
    const PCM_OPENING_MAX_NS: u64 = sgv2_supervisor::observe::OPENING_GRACE_NS;
    /// A helper liveness check older than this vouches for nothing.
    ///
    /// The checker thread watches the helper via `pidfd_open` (waking on exit
    /// immediately) and re-checks every `HELPER_POLL_NS` (50 ms) while active,
    /// and a "dead" verdict counts at once however fresh it is. This bound only
    /// decides how long an "alive" verdict stands while the checker itself is
    /// late: under host load (j414s, load 16-38) the checker can miss its slot,
    /// and at 12 ms the report counted as absent, released a live grant and
    /// refused the next starts. The report carries only the graph's links, the
    /// carrier and the demand, and is itself accepted for up to
    /// `SESSION_STALE_NS` (500 ms) from a live but slow helper; the engine
    /// heartbeat, the PCM's state and owner and the kernel-side checks, which
    /// protect the speakers, are unchanged. Half that report bound.
    const HELPER_CHECK_MAX_NS: u64 = sgv2_supervisor::observe::SESSION_STALE_NS / 2;
    const _: () = assert!(HELPER_POLL_NS * 4 <= HELPER_CHECK_MAX_NS);
    /// Waiting for the card: 50 ms doubling to 2 s.
    const BACKOFF_MIN_MS: u64 = 50;
    const BACKOFF_MAX_MS: u64 = 2_000;
    const SELFCHECK: &str = "/var/lib/speakerguardd/selfcheck.bind";

    /// The kernel release (`uname -r`).
    fn kernel_release() -> Option<String> {
        // SAFETY: a zeroed utsname is a valid out-buffer.
        let mut u: libc::utsname = unsafe { core::mem::zeroed() };
        // SAFETY: valid out-pointer.
        if unsafe { libc::uname(&mut u) } != 0 {
            return None;
        }
        // SAFETY: uname NUL-terminates release.
        let r = unsafe { std::ffi::CStr::from_ptr(u.release.as_ptr()) };
        r.to_str().ok().map(str::to_owned)
    }

    /// The self-check record: root's, not writable by anyone else, parsed.
    fn read_selfcheck(path: &str) -> Result<selfcheck::Bind, String> {
        use std::os::unix::fs::MetadataExt;
        let md =
            std::fs::symlink_metadata(path).map_err(|e| format!("{path}: {e} (has speakerguardd-selfcheck run?)"))?;
        if !md.file_type().is_file() || md.uid() != 0 || md.mode() & 0o022 != 0 {
            return Err(format!("{path}: not a regular file of root's, writable by root only"));
        }
        let text = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
        selfcheck::parse(&text).map_err(|e| format!("{path}: {e}"))
    }

    /// Whether to offer the sense binding on this tick: only on a Mac whose
    /// self-check proved V/I sense, while this tick proved the engine's sense
    /// input, and while speakers are demanded or granted. Idle, there is no
    /// sense stream to bind, and the helper liveness poll (`IDLE_POLL_NS`,
    /// 1 s) ages out after `HELPER_CHECK_MAX_NS` (250 ms), so offering while
    /// idle flaps on/off whenever a fresh idle report is present. An
    /// unqualified LSID companion whose release gates keep `granted` false
    /// still gets the binding while a stream plays (`demand == true`).
    fn should_offer_sense_bind(sense_channels: usize, sense_proven: bool, demand: bool, granted: bool) -> bool {
        sense_channels > 0 && sense_proven && (demand || granted)
    }

    /// The plugin's report on the sense binding, for the journal (`None`:
    /// a plugin that does not report it).
    fn sense_bound_words(state: u32) -> Option<&'static str> {
        use sgv2_lv2::page::{SENSE_BOUND, SENSE_NO_COMPANION, SENSE_REFUSED, SENSE_UNBOUND};
        match state {
            SENSE_UNBOUND => Some("none"),
            SENSE_BOUND => Some("bound to the LSID companion (its release gates still apply)"),
            SENSE_NO_COMPANION => Some("not bound: the unit has no LSID companion"),
            SENSE_REFUSED => Some("refused by the unit's LSID companion"),
            _ => None,
        }
    }

    struct Page(EnginePage);
    impl EngineView for Page {
        fn read(&mut self) -> EngineState {
            let h = self.0.header();
            // seq, then the fields it publishes, then seq again: a beat in
            // between is read again (the plugin never waits)
            let mut seq = h.seq.load(Ordering::Acquire);
            let mut frames = h.frames.load(Ordering::Relaxed);
            let mut mono_ns = h.mono_ns.load(Ordering::Relaxed);
            for _ in 0..3 {
                let again = h.seq.load(Ordering::Acquire);
                if again == seq {
                    break;
                }
                seq = again;
                frames = h.frames.load(Ordering::Relaxed);
                mono_ns = h.mono_ns.load(Ordering::Relaxed);
            }
            EngineState {
                valid: h.magic.load(Ordering::Acquire) == MAGIC && h.layout.load(Ordering::Relaxed) == LAYOUT,
                pid: h.pid.load(Ordering::Relaxed),
                params_crc: h.params_crc.load(Ordering::Relaxed),
                seq,
                frames,
                mono_ns,
                health: h.health.load(Ordering::Relaxed),
                min_gain_bits: h.min_gain_bits.load(Ordering::Relaxed),
            }
        }
    }

    /// The PCM reader's latest snapshot: the packed state, and when (before
    /// the read began) it was taken.
    #[derive(Default)]
    struct PcmSnapshot {
        state: AtomicU64,
        taken_ns: AtomicU64,
        /// When the read in progress began, 0 between reads.
        reading_ns: AtomicU64,
    }

    /// What the RT loop may take from the reader: the snapshot while it is
    /// fresh; while a read has been blocked since right after a Closed
    /// snapshot (the PCM's `/proc` status waits for an open in progress),
    /// Opening for at most `PCM_OPENING_MAX_NS` (the observer then tolerates
    /// the heartbeat pause the open causes); otherwise Unknown, which is no
    /// proof. Before this, the first open after a grant (its status read
    /// blocked ~190 ms on the J700) read as Unknown and released the grant
    /// it had just given, and PipeWire's start hit the floor.
    fn snapshot_view(state: PcmState, taken: u64, reading: u64, now: u64) -> PcmState {
        if taken != 0 && now.saturating_sub(taken) <= PCM_SNAPSHOT_MAX_NS {
            return state;
        }
        let opening = matches!(state, PcmState::Closed)
            && taken != 0
            && reading >= taken
            && reading - taken <= PCM_SNAPSHOT_MAX_NS
            && now.saturating_sub(reading) <= PCM_OPENING_MAX_NS;
        if opening {
            PcmState::Opening
        } else {
            PcmState::Unknown
        }
    }

    /// Whether a read that began at `started` and ended at `finished` may be
    /// published. A read that blocked behind an open (or close) took the
    /// whole open, so its snapshot is stale the moment it lands, with no read
    /// in progress either: the view was Unknown until the next poll, and a
    /// tick in that millisecond released the grant the open was for (#420,
    /// about 1 in 15-30 J700 starts). Such a read is read again at once
    /// instead, and the view meanwhile keeps the blocked read's start, so it
    /// stays Opening within `PCM_OPENING_MAX_NS` and goes Unknown after it.
    fn publishable(started: u64, finished: u64) -> bool {
        finished.saturating_sub(started) <= PCM_SNAPSHOT_MAX_NS
    }

    /// The RT side: never touches /proc.
    struct PcmLatest(Arc<PcmSnapshot>);
    impl PcmView for PcmLatest {
        fn read(&mut self) -> PcmState {
            let reading = self.0.reading_ns.load(Ordering::Acquire);
            let taken = self.0.taken_ns.load(Ordering::Acquire);
            let state = PcmState::unpack(self.0.state.load(Ordering::Acquire));
            snapshot_view(state, taken, reading, now_ns())
        }
    }

    /// The pollers' pace, set by the loop: active (`PCM_POLL_NS` for PCM,
    /// `HELPER_POLL_NS` for the helper checker), or every `pace::IDLE_POLL_NS`
    /// while idle. Leaving idle stores `idle` false and kicks both pollers'
    /// eventfds, so a poller asleep at the idle pace reads at once.
    struct PollPace {
        idle: AtomicBool,
        kick_pcm: i32,
        kick_helper: i32,
        /// The PCM reader's wake for the loop (an extra tick at once).
        wake_loop: i32,
    }

    impl PollPace {
        fn new() -> std::io::Result<Self> {
            let fd = || {
                // SAFETY: a plain eventfd, non-blocking and close-on-exec.
                let fd = unsafe { libc::eventfd(0, libc::EFD_NONBLOCK | libc::EFD_CLOEXEC) };
                if fd < 0 {
                    Err(std::io::Error::last_os_error())
                } else {
                    Ok(fd)
                }
            };
            Ok(PollPace { idle: AtomicBool::new(false), kick_pcm: fd()?, kick_helper: fd()?, wake_loop: fd()? })
        }

        fn set_idle(&self, idle: bool) {
            self.idle.store(idle, Ordering::Release);
            if !idle {
                let one: u64 = 1;
                for fd in [self.kick_pcm, self.kick_helper] {
                    // SAFETY: an eventfd we own; an 8-byte counter write.
                    unsafe { libc::write(fd, (&one as *const u64).cast(), 8) };
                }
            }
        }

        /// A poller's sleep after a read that began at `started`.
        fn sleep(&self, started: u64, active_ns: u64, kick: i32) {
            if self.idle.load(Ordering::Acquire) {
                wait_until(started + pace::IDLE_POLL_NS, &[kick]);
            } else {
                sleep_until(started + active_ns);
            }
        }
    }

    fn read_small(path: &str, buf: &mut String) -> bool {
        buf.clear();
        std::fs::File::open(path).and_then(|mut f| f.read_to_string(buf)).is_ok()
    }

    /// Event-driven exit watch on the session helper via `pidfd_open`.
    /// When the helper exits, the pidfd becomes readable immediately so
    /// `sgv2-helper` wakes and notifies the main loop without waiting for
    /// `HELPER_POLL_NS`. Falls back transparently to timed polling if
    /// `pidfd_open` is unavailable.
    struct HelperPidWatch {
        target: Option<(u32, u64)>,
        fd: Option<std::os::fd::OwnedFd>,
    }

    impl HelperPidWatch {
        fn new() -> Self {
            Self { target: None, fd: None }
        }

        fn clear(&mut self) {
            self.target = None;
            self.fd = None;
        }

        /// Attach a pidfd watch to `(pid, start)` owned by `uid`.
        /// Returns `false` if the target exited (`ESRCH`) or failed post-open
        /// identity verification so the caller can re-check immediately rather
        /// than waiting a full poll period. Returns `true` when watching or
        /// when `pidfd_open` is unavailable (transparent timed-poll fallback).
        fn track(&mut self, pid: u32, start: u64, uid: u32, stat_path: &mut String, buf: &mut String) -> bool {
            use std::fmt::Write as _;
            use std::os::fd::FromRawFd;
            use std::os::unix::fs::MetadataExt;
            if self.target == Some((pid, start)) && self.fd.is_some() {
                return true;
            }
            self.clear();
            // SAFETY: pidfd_open takes (pid, flags) and returns a CLOEXEC fd or -1.
            let raw =
                unsafe { libc::syscall(libc::SYS_pidfd_open, pid as libc::c_long, libc::O_NONBLOCK as libc::c_uint) };
            if raw < 0 {
                return std::io::Error::last_os_error().raw_os_error() != Some(libc::ESRCH);
            }
            // SAFETY: raw >= 0 is a newly created owned pidfd.
            let fd = unsafe { std::os::fd::OwnedFd::from_raw_fd(raw as i32) };
            // Re-verify (uid, start_time) after opening the pidfd so PID reuse
            // before pidfd_open can never pin the watch to an unrelated task.
            stat_path.clear();
            let _ = write!(stat_path, "/proc/{pid}");
            let owner = std::fs::metadata(&*stat_path).ok().map(|m| m.uid());
            let _ = stat_path.write_str("/stat");
            let stat = read_small(stat_path, buf).then_some(buf.as_str());
            let probe = SessionReport { helper: Some((pid, start)), ..SessionReport::default() };
            if helper_is(&probe, stat, owner, uid) {
                self.target = Some((pid, start));
                self.fd = Some(fd);
                true
            } else {
                false
            }
        }

        /// Wait until `deadline`, `kick` eventfd, or helper exit (`pidfd`).
        /// Returns true if woken by helper exit.
        fn wait_until(&mut self, deadline: u64, kick: i32) -> bool {
            use std::os::fd::AsRawFd;
            let pid_fd = self.fd.as_ref().map(|f| f.as_raw_fd());
            let mut pfds = [
                libc::pollfd { fd: kick, events: libc::POLLIN, revents: 0 },
                libc::pollfd { fd: pid_fd.unwrap_or(-1), events: libc::POLLIN, revents: 0 },
            ];
            let nfds: libc::nfds_t = if pid_fd.is_some() { 2 } else { 1 };
            loop {
                let now = now_ns();
                if now >= deadline {
                    return false;
                }
                let left = deadline - now;
                let ts =
                    libc::timespec { tv_sec: (left / 1_000_000_000) as i64, tv_nsec: (left % 1_000_000_000) as i64 };
                // SAFETY: live pollfds and a valid timeout.
                let r = unsafe { libc::ppoll(pfds.as_mut_ptr(), nfds, &ts, core::ptr::null()) };
                if r > 0 {
                    if pfds[0].revents & libc::POLLIN != 0 {
                        drain(kick);
                        return false;
                    }
                    if nfds == 2 && pfds[1].revents != 0 {
                        // A pidfd becomes level-triggered POLLIN (or error) once
                        // the process exits; drop it so the next loop re-checks.
                        self.clear();
                        return true;
                    }
                    pfds[0].revents = 0;
                    pfds[1].revents = 0;
                }
            }
        }
    }

    /// The reader thread: every substream's `/proc` status, owners mapped
    /// from thread to process id, folded into one state.
    fn spawn_pcm_reader(
        dir: String,
        subs: u32,
        out: Arc<PcmSnapshot>,
        report: std::ffi::CString,
        uid: u32,
        live: Arc<HelperLive>,
        pace: Arc<PollPace>,
    ) -> std::io::Result<()> {
        let pace2 = pace.clone();
        std::thread::Builder::new().name("sgv2-pcm".into()).spawn(move || {
            use std::fmt::Write as _;
            // SCHED_FIFO 10, below the loop's 70: desktop load (SCHED_OTHER)
            // cannot starve the snapshots the loop needs every tick. A
            // blocked /proc read only sleeps this thread.
            let sp = libc::sched_param { sched_priority: 10 };
            // SAFETY: this thread's own policy; failure is tolerated.
            if unsafe { libc::sched_setscheduler(0, libc::SCHED_FIFO, &sp) } != 0 {
                eprintln!("PCM reader: SCHED_FIFO unavailable; normal priority");
            }
            no_frequency_floor();
            prefer_efficiency_cores(0, 0);
            let paths: Vec<String> = (0..subs).map(|s| format!("{dir}/sub{s}/status")).collect();
            let mut buf = String::with_capacity(1024);
            let mut tbuf = String::with_capacity(2048);
            let mut tpath = String::with_capacity(32);
            let mut states = Vec::with_capacity(paths.len());
            let mut last = PcmState::Closed;
            // The start of a read that came back too late to publish.
            let mut blocked_since: Option<u64> = None;
            loop {
                let started = now_ns();
                out.reading_ns.store(blocked_since.unwrap_or(started), Ordering::Release);
                states.clear();
                for p in &paths {
                    let st = if read_small(p, &mut buf) { parse_pcm_status(&buf) } else { PcmState::Unknown };
                    let mut tgid = |tid: u32| {
                        tpath.clear();
                        let _ = write!(&mut tpath, "/proc/{tid}/status");
                        read_small(&tpath, &mut tbuf).then(|| parse_tgid(&tbuf)).flatten()
                    };
                    states.push(owner_to_tgid(st, &mut tgid));
                }
                let now = combine(&states);
                if !publishable(started, now_ns()) {
                    // See `publishable`: read again at once; until then the
                    // view keeps the blocked read's start.
                    blocked_since.get_or_insert(started);
                    continue;
                }
                blocked_since = None;
                out.state.store(now.pack(), Ordering::Release);
                out.taken_ns.store(started, Ordering::Release);
                out.reading_ns.store(0, Ordering::Release);
                if wakes(last, now) {
                    let one: u64 = 1;
                    // SAFETY: an eventfd we own; an 8-byte counter write.
                    unsafe { libc::write(pace.wake_loop, (&one as *const u64).cast(), 8) };
                }
                last = now;
                pace.sleep(started, PCM_POLL_NS, pace.kick_pcm);
            }
        })?;
        // The helper's liveness on its own thread: a PCM status read blocked
        // behind an open or close must not leave the report unvouched (the
        // J700 released its first grant of every boot and wake that way).
        std::thread::Builder::new().name("sgv2-helper".into()).spawn(move || {
            let sp = libc::sched_param { sched_priority: 10 };
            // SAFETY: this thread's own policy; failure is tolerated.
            if unsafe { libc::sched_setscheduler(0, libc::SCHED_FIFO, &sp) } != 0 {
                eprintln!("helper checker: SCHED_FIFO unavailable; normal priority");
            }
            no_frequency_floor();
            prefer_efficiency_cores(0, 0);
            let mut hbuf = String::with_capacity(1024);
            let mut pbuf = String::with_capacity(32);
            let mut pid_watch = HelperPidWatch::new();
            let mut was_alive = false;
            loop {
                let started = now_ns();
                let mut res = check_helper(&report, uid, &live, &mut pbuf, &mut hbuf);
                let first_alive = matches!(res, Some((_, _, true)));
                if let Some((pid, start, true)) = res {
                    if !pid_watch.track(pid, start, uid, &mut pbuf, &mut hbuf) {
                        // Helper exited or changed identity between check_helper() and
                        // pidfd_open/re-verification: re-check immediately so death is
                        // published without waiting for the next poll period.
                        res = check_helper(&report, uid, &live, &mut pbuf, &mut hbuf);
                        if let Some((pid2, start2, true)) = res {
                            let _ = pid_watch.track(pid2, start2, uid, &mut pbuf, &mut hbuf);
                        }
                    }
                }
                let alive = matches!(res, Some((_, _, true)));
                if !alive {
                    pid_watch.clear();
                    if was_alive || first_alive {
                        let one: u64 = 1;
                        // SAFETY: an eventfd we own; an 8-byte counter write.
                        unsafe { libc::write(pace2.wake_loop, (&one as *const u64).cast(), 8) };
                    }
                }
                was_alive = alive;
                let period = if pace2.idle.load(Ordering::Acquire) { pace::IDLE_POLL_NS } else { HELPER_POLL_NS };
                pid_watch.wait_until(started + period, pace2.kick_helper);
            }
        })?;
        Ok(())
    }

    /// Whether a change from `a` to `b` is worth a tick now: the PCM
    /// stopped, became unreadable, or changed hands.
    fn wakes(a: PcmState, b: PcmState) -> bool {
        let owner = |s: PcmState| s.owner();
        let bad = |s: PcmState| matches!(s, PcmState::Xrun { .. } | PcmState::Stopped { .. } | PcmState::Unknown);
        (bad(b) && !bad(a)) || (owner(b).is_some() && owner(a).is_some() && owner(a) != owner(b))
    }

    /// Sleep until `deadline` or until one of `fds` (eventfds, or the
    /// inotify watch) is readable; whatever is readable is drained. True if
    /// woken.
    fn wait_until(deadline: u64, fds: &[i32]) -> bool {
        let mut pfds = [libc::pollfd { fd: -1, events: libc::POLLIN, revents: 0 }; 2];
        let n = fds.len().min(pfds.len());
        for (p, fd) in pfds.iter_mut().zip(fds) {
            p.fd = *fd;
        }
        loop {
            let now = now_ns();
            if now >= deadline {
                return false;
            }
            let left = deadline - now;
            let ts = libc::timespec { tv_sec: (left / 1_000_000_000) as i64, tv_nsec: (left % 1_000_000_000) as i64 };
            // SAFETY: n live pollfds and a valid timeout.
            let r = unsafe { libc::ppoll(pfds.as_mut_ptr(), n as libc::nfds_t, &ts, core::ptr::null()) };
            if r > 0 {
                let mut woke = false;
                for p in &mut pfds[..n] {
                    if p.revents & libc::POLLIN != 0 {
                        drain(p.fd);
                        woke = true;
                    }
                    p.revents = 0;
                }
                if woke {
                    return true;
                }
            }
        }
    }

    /// Empty a non-blocking eventfd or inotify descriptor.
    fn drain(fd: i32) {
        let mut buf = [0u8; 512];
        // SAFETY: reading into a live buffer from a non-blocking fd we own;
        // an eventfd yields its 8-byte counter, inotify whole events.
        while unsafe { libc::read(fd, buf.as_mut_ptr().cast(), buf.len()) } > 0 {}
    }

    const WATCH_RETRY_NS: u64 = 1_000_000_000;

    fn libc_inotify_add_watch(fd: i32, path: *const libc::c_char, mask: u32) -> i32 {
        // SAFETY: plain inotify syscall on a descriptor and NUL-terminated path we own.
        unsafe { libc::inotify_add_watch(fd, path, mask) }
    }

    /// A watch on the helper's directory and its ancestors up to the
    /// supervisor's own runtime root (so system directories like `/run` are
    /// never watched under SELinux): a new report renamed into place wakes the
    /// idle loop at once. Ancestors above the runtime root still have their
    /// `(dev, ino)` identity checked on every tick. If any watched or checked
    /// directory is removed, moved, or the queue overflows, the watch drops to
    /// inactive so the loop keeps its 10 ms tick until `rearm()` binds the
    /// replacement directory. Failed rearm attempts back off to at most once
    /// per second (`WATCH_RETRY_NS`).
    struct ReportWatch {
        dir: PathBuf,
        stop_at: PathBuf,
        fd: Option<i32>,
        watched: Vec<(PathBuf, (u64, u64))>,
        checked: Vec<(PathBuf, (u64, u64))>,
        retry_after_ns: u64,
        add_watch: fn(i32, *const libc::c_char, u32) -> i32,
    }

    fn dir_identity(dir: &Path) -> Option<(u64, u64)> {
        use std::os::unix::fs::MetadataExt;
        let m = std::fs::symlink_metadata(dir).ok()?;
        (!m.file_type().is_symlink() && m.is_dir()).then(|| (m.dev(), m.ino()))
    }

    /// Adjust the next tick's deadline after leaving slow idle (e.g. watch
    /// loss on an unscheduled wake), after re-arming a previously lost watch
    /// (to catch reports written before the new watch bound), or on leaving
    /// idle for a demand.
    fn adjust_deadline(mut deadline: u64, now: u64, slow: bool, rearmed: bool, woke: bool) -> u64 {
        if !slow && deadline > now.saturating_add(TICK_NS) {
            deadline = now.saturating_add(TICK_NS);
        }
        if rearmed {
            deadline = now;
        }
        if woke {
            deadline = now.saturating_add(pace::WAKE_TICK_NS);
        }
        deadline
    }

    /// Drain an inotify fd; true if any watched directory moved, was deleted,
    /// was ignored, or the queue overflowed.
    fn drain_inotify_invalidated(fd: i32) -> bool {
        let mut buf = [0u8; 4096];
        let mut invalidated = false;
        let hdr = core::mem::size_of::<libc::inotify_event>();
        loop {
            // SAFETY: reading into our own buffer from a non-blocking inotify fd.
            let n = unsafe { libc::read(fd, buf.as_mut_ptr().cast(), buf.len()) };
            if n <= 0 {
                break;
            }
            let mut off = 0usize;
            let end = n as usize;
            while off + hdr <= end {
                // SAFETY: `off + hdr <= end`, unaligned read of POD struct.
                let ev = unsafe { core::ptr::read_unaligned(buf.as_ptr().add(off).cast::<libc::inotify_event>()) };
                if ev.mask & (libc::IN_DELETE_SELF | libc::IN_MOVE_SELF | libc::IN_IGNORED | libc::IN_Q_OVERFLOW) != 0 {
                    invalidated = true;
                }
                let step = hdr.saturating_add(ev.len as usize);
                if step == 0 || off + step > end {
                    break;
                }
                off += step;
            }
        }
        invalidated
    }

    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    enum WatchState {
        Down,
        Retained,
        Rebuilt,
    }

    impl ReportWatch {
        fn new(dir: PathBuf, stop_at: PathBuf) -> Self {
            Self::with_add_watch(dir, stop_at, libc_inotify_add_watch, now_ns())
        }

        fn with_add_watch(
            dir: PathBuf,
            stop_at: PathBuf,
            add_watch: fn(i32, *const libc::c_char, u32) -> i32,
            now: u64,
        ) -> Self {
            let mut w =
                Self { dir, stop_at, fd: None, watched: Vec::new(), checked: Vec::new(), retry_after_ns: 0, add_watch };
            let _ = w.rearm(now);
            w
        }

        fn fd(&self) -> Option<i32> {
            self.fd
        }

        fn close(&mut self) {
            if let Some(fd) = self.fd.take() {
                // SAFETY: closing our own inotify fd.
                unsafe { libc::close(fd) };
            }
            self.watched.clear();
            self.checked.clear();
        }

        fn valid(&self) -> bool {
            self.fd.is_some()
                && !self.watched.is_empty()
                && self.checked.iter().all(|(d, id)| dir_identity(d) == Some(*id))
        }

        fn rearm(&mut self, now: u64) -> WatchState {
            use std::os::unix::ffi::OsStrExt;
            if self.valid() {
                self.retry_after_ns = 0;
                return WatchState::Retained;
            }
            self.close();
            if now < self.retry_after_ns {
                return WatchState::Down;
            }
            let fail = |w: &mut Self| -> WatchState {
                w.retry_after_ns = now.saturating_add(WATCH_RETRY_NS);
                WatchState::Down
            };
            if !self.dir.is_absolute()
                || !self.stop_at.is_absolute()
                || self.stop_at == Path::new("/")
                || !self.dir.starts_with(&self.stop_at)
                || self.dir.components().any(|c| matches!(c, std::path::Component::ParentDir))
                || self.stop_at.components().any(|c| matches!(c, std::path::Component::ParentDir))
            {
                return fail(self);
            }
            let mut watched = Vec::new();
            let mut seen_watched = Vec::new();
            let mut checked = Vec::new();
            let mut seen_checked = Vec::new();
            let mut past_stop = false;
            for anc in self.dir.ancestors() {
                if anc.as_os_str().is_empty() || anc == Path::new("/") {
                    break;
                }
                let Some(id) = dir_identity(anc) else { return fail(self) };
                if !seen_checked.contains(&id) {
                    seen_checked.push(id);
                    checked.push((anc.to_path_buf(), id));
                }
                if !past_stop {
                    if !seen_watched.contains(&id) {
                        seen_watched.push(id);
                        watched.push((anc.to_path_buf(), id));
                    }
                    if anc == self.stop_at {
                        past_stop = true;
                    }
                }
            }
            if !past_stop || watched.is_empty() {
                return fail(self);
            }
            // SAFETY: plain inotify syscalls on descriptors we own.
            unsafe {
                let fd = libc::inotify_init1(libc::IN_NONBLOCK | libc::IN_CLOEXEC);
                if fd < 0 {
                    return fail(self);
                }
                let leaf_mask = libc::IN_MOVED_TO | libc::IN_CLOSE_WRITE | libc::IN_DELETE_SELF | libc::IN_MOVE_SELF;
                let anc_mask = libc::IN_DELETE_SELF | libc::IN_MOVE_SELF;
                for (i, (dir, id)) in watched.iter().enumerate() {
                    let Ok(path) = std::ffi::CString::new(dir.as_os_str().as_bytes()) else {
                        libc::close(fd);
                        return fail(self);
                    };
                    let mask = if i == 0 { leaf_mask } else { anc_mask };
                    if (self.add_watch)(fd, path.as_ptr(), mask) < 0 || dir_identity(dir) != Some(*id) {
                        libc::close(fd);
                        return fail(self);
                    }
                }
                if !checked.iter().all(|(d, id)| dir_identity(d) == Some(*id)) {
                    libc::close(fd);
                    return fail(self);
                }
                self.fd = Some(fd);
                self.watched = watched;
                self.checked = checked;
                self.retry_after_ns = 0;
                WatchState::Rebuilt
            }
        }

        #[cfg(test)]
        fn drain(&mut self) {
            let Some(fd) = self.fd else { return };
            if drain_inotify_invalidated(fd) || !self.valid() {
                self.close();
            }
        }

        /// Drain queued inotify events while active (without `lstat`ing every
        /// ancestor on every 10 ms tick). If any watched directory moved, was
        /// deleted, or the queue overflowed, drops the watch so the next idle
        /// transition re-arms it cleanly.
        fn drain_active(&mut self) {
            let Some(fd) = self.fd else { return };
            if drain_inotify_invalidated(fd) {
                self.close();
            }
        }

        /// Wait until `deadline`, `wake` eventfd, or a report event; drops and
        /// invalidates the watch if the helper directory or an ancestor went
        /// away so the caller immediately falls back to the 10 ms tick.
        fn wait_until(&mut self, deadline: u64, wake: i32) -> bool {
            let Some(rfd) = self.fd else {
                return wait_until(deadline, &[wake]);
            };
            let mut pfds = [
                libc::pollfd { fd: wake, events: libc::POLLIN, revents: 0 },
                libc::pollfd { fd: rfd, events: libc::POLLIN, revents: 0 },
            ];
            loop {
                let now = now_ns();
                if now >= deadline {
                    return false;
                }
                let left = deadline - now;
                let ts =
                    libc::timespec { tv_sec: (left / 1_000_000_000) as i64, tv_nsec: (left % 1_000_000_000) as i64 };
                // SAFETY: two live pollfds and a valid timeout.
                let r = unsafe { libc::ppoll(pfds.as_mut_ptr(), 2, &ts, core::ptr::null()) };
                if r > 0 {
                    let mut woke = false;
                    if pfds[0].revents & libc::POLLIN != 0 {
                        drain(wake);
                        woke = true;
                    }
                    if pfds[1].revents != 0 {
                        if pfds[1].revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL) != 0
                            || drain_inotify_invalidated(rfd)
                            || !self.valid()
                        {
                            self.close();
                        }
                        woke = true;
                    }
                    pfds[0].revents = 0;
                    pfds[1].revents = 0;
                    if woke {
                        return true;
                    }
                }
            }
        }
    }

    impl Drop for ReportWatch {
        fn drop(&mut self) {
            self.close();
        }
    }

    /// The reader thread's verdict on the report's writer: one word
    /// (pid, the low 31 bits of its start time, alive) and the time of the
    /// check, so the RT loop never sees a half-written verdict. The checker
    /// stores the verdict before the time and the loop loads the time
    /// first, so a verdict is never older than its time. (A seqlock here
    /// failed under desktop load: a checker preempted inside its write left
    /// the RT loop's three tries all odd, and the report read as absent,
    /// B2 on the J616s at 2852.451 s.)
    #[derive(Default)]
    struct HelperLive {
        verdict: AtomicU64,
        checked_ns: AtomicU64,
    }

    fn verdict_word(pid: u32, start: u64, alive: bool) -> u64 {
        u64::from(pid) << 32 | (start & 0x7fff_ffff) << 1 | u64::from(alive)
    }

    impl HelperLive {
        fn publish(&self, pid: u32, start: u64, alive: bool, at: u64) {
            self.verdict.store(verdict_word(pid, start, alive), Ordering::Release);
            self.checked_ns.store(at, Ordering::Release);
        }

        /// Whether `helper` was checked alive within `HELPER_CHECK_MAX_NS`.
        fn vouches(&self, helper: Option<(u32, u64)>, now: u64) -> bool {
            let Some((pid, start)) = helper else { return false };
            let at = self.checked_ns.load(Ordering::Acquire);
            let v = self.verdict.load(Ordering::Acquire);
            v == verdict_word(pid, start, true) && now.saturating_sub(at) <= HELPER_CHECK_MAX_NS
        }

        /// Whether `helper` is missing or was already checked dead within
        /// `SESSION_STALE_NS`.
        fn vouched_dead(&self, helper: Option<(u32, u64)>, now: u64) -> bool {
            let Some((pid, start)) = helper else { return true };
            let at = self.checked_ns.load(Ordering::Acquire);
            let v = self.verdict.load(Ordering::Acquire);
            v == verdict_word(pid, start, false) && now.saturating_sub(at) <= sgv2_supervisor::observe::SESSION_STALE_NS
        }
    }

    /// Whether an idle tick's raw session report carries a fresh demand that
    /// should wake the pollers from their idle pace so the next active tick
    /// can vouch for the writer at full rate. Never grants on its own.
    fn wake_for_demand(r: &SessionReport, live: &HelperLive, now: u64) -> bool {
        r.present
            && r.demand
            && r.mono_ns <= now.saturating_add(sgv2_supervisor::observe::SESSION_SKEW_NS)
            && now.saturating_sub(r.mono_ns) <= sgv2_supervisor::observe::SESSION_STALE_NS
            && !live.vouched_dead(r.helper, now)
    }

    /// The helper's report and its writer's liveness. The report is read on
    /// the RT path (a tmpfs file, never blocking); the writer is checked
    /// against /proc by the reader thread.
    struct Session {
        path: std::ffi::CString,
        live: Arc<HelperLive>,
        kick_helper: i32,
        last_helper: Option<(u32, u64)>,
        last_raw: SessionReport,
    }
    impl Session {
        fn new(path: std::ffi::CString, live: Arc<HelperLive>, kick_helper: i32) -> Self {
            Self { path, live, kick_helper, last_helper: None, last_raw: SessionReport::default() }
        }

        fn wake_demand(&self, now: u64) -> bool {
            wake_for_demand(&self.last_raw, &self.live, now)
        }
    }
    impl SessionView for Session {
        fn read(&mut self) -> SessionReport {
            let mut r = read_report(&self.path);
            self.last_raw = r;
            let now = now_ns();
            r.helper_alive = self.live.vouches(r.helper, now);
            if r.helper != self.last_helper {
                self.last_helper = r.helper;
                if r.helper.is_some() && !r.helper_alive {
                    let one: u64 = 1;
                    // SAFETY: an eventfd we own; an 8-byte counter write.
                    unsafe { libc::write(self.kick_helper, (&one as *const u64).cast(), 8) };
                }
            }
            r
        }
    }

    /// The helper's report: opened without following links and without
    /// blocking, a regular file only, at most 255 bytes, read into a stack
    /// buffer. The helper renames each report into place, so a read sees
    /// one whole report or the one before.
    fn read_report(path: &std::ffi::CStr) -> SessionReport {
        {
            let flags = libc::O_RDONLY | libc::O_NOFOLLOW | libc::O_NONBLOCK | libc::O_CLOEXEC;
            // SAFETY: a NUL-terminated path.
            let fd = unsafe { libc::open(path.as_ptr(), flags) };
            if fd < 0 {
                return SessionReport::default();
            }
            let mut buf = [0u8; 256];
            // SAFETY: a zeroed stat is a valid out-buffer.
            let mut st: libc::stat = unsafe { core::mem::zeroed() };
            // SAFETY: fd is ours, the buffers are live and sized.
            let n = unsafe {
                if libc::fstat(fd, &mut st) == 0 && st.st_mode & libc::S_IFMT == libc::S_IFREG {
                    libc::read(fd, buf.as_mut_ptr().cast(), buf.len())
                } else {
                    -1
                }
            };
            // SAFETY: closing our own fd.
            unsafe { libc::close(fd) };
            if n <= 0 || n as usize >= buf.len() {
                return SessionReport::default();
            }
            core::str::from_utf8(&buf[..n as usize]).map(parse_session).unwrap_or_default()
        }
    }

    /// Check the report's writer: alive, started when it says, the user's.
    fn check_helper(
        path: &std::ffi::CStr,
        uid: u32,
        live: &HelperLive,
        pbuf: &mut String,
        buf: &mut String,
    ) -> Option<(u32, u64, bool)> {
        use std::fmt::Write as _;
        use std::os::unix::fs::MetadataExt;
        let r = read_report(path);
        let at = now_ns();
        let Some((pid, start)) = r.helper else {
            live.publish(0, 0, false, at);
            return None;
        };
        pbuf.clear();
        let _ = write!(pbuf, "/proc/{pid}");
        let owner = std::fs::metadata(&*pbuf).ok().map(|m| m.uid());
        let _ = pbuf.write_str("/stat");
        let stat = read_small(pbuf, buf).then_some(buf.as_str());
        let alive = helper_is(&r, stat, owner, uid);
        live.publish(pid, start, alive, at);
        Some((pid, start, alive))
    }

    fn now_ns() -> u64 {
        let mut ts = libc::timespec { tv_sec: 0, tv_nsec: 0 };
        // SAFETY: valid out-pointer.
        unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut ts) };
        ts.tv_sec as u64 * 1_000_000_000 + ts.tv_nsec as u64
    }

    /// The supervisor's own hang watch. systemd's service watchdog runs on
    /// CLOCK_MONOTONIC, which keeps counting while a system sleep freezes
    /// userspace (the freezer, the device suspend and resume, a pm_test
    /// delay), so a frozen supervisor looks hung at the thaw however long
    /// WatchdogSec is. This watch counts a stall only when no system sleep
    /// happened since it last looked (the kernel's suspend counters), and
    /// aborts a supervisor whose loop really stopped; systemd then restarts
    /// it (Restart=on-failure). The unit's WatchdogSec stays as a last
    /// resort for a wedged process, set far above any freeze.
    pub(crate) const HANG_NS: u64 = 10_000_000_000;
    static HEARTBEAT_NS: AtomicU64 = AtomicU64::new(0);

    /// The loop is alive: feed systemd and the hang watch.
    fn alive(notify: &Notify) {
        HEARTBEAT_NS.store(now_ns(), Ordering::Relaxed);
        notify.send("WATCHDOG=1");
    }

    /// Every suspend attempt the kernel finished, successful or not
    /// (/sys/power/suspend_stats); None without the counters.
    fn sleeps() -> Option<u64> {
        let n =
            |f: &str| std::fs::read_to_string(format!("/sys/power/suspend_stats/{f}")).ok()?.trim().parse::<u64>().ok();
        Some(n("success")? + n("fail")?)
    }

    /// CLOCK_BOOTTIME minus CLOCK_MONOTONIC: grows by the time the system
    /// spent suspended (not by a freeze with the clock running).
    fn suspended_ns() -> u64 {
        let mut ts = libc::timespec { tv_sec: 0, tv_nsec: 0 };
        // SAFETY: valid out-pointer.
        unsafe { libc::clock_gettime(libc::CLOCK_BOOTTIME, &mut ts) };
        (ts.tv_sec as u64 * 1_000_000_000 + ts.tv_nsec as u64).saturating_sub(now_ns())
    }

    /// The watch thread wakes every second. A wake that comes this much
    /// later means the whole process was frozen (the system's freezer during
    /// a sleep, including a pm_test sleep whose clocks keep running and which
    /// the suspend counters do not count), not that the loop hung: a hung
    /// loop leaves this thread running.
    pub(crate) const FROZEN_GAP_NS: u64 = 3_000_000_000;

    /// Whether the watch's own wake gap shows the process was frozen.
    pub(crate) fn frozen(gap_ns: u64) -> bool {
        gap_ns > FROZEN_GAP_NS
    }

    /// The watch's decision: hung only when the heartbeat is older than the
    /// limit and no sleep happened since the last look (`slept`).
    pub(crate) fn hung(now: u64, heartbeat: u64, limit: u64, slept: bool) -> bool {
        heartbeat != 0 && !slept && now.saturating_sub(heartbeat) > limit
    }

    fn spawn_hang_watch() -> std::io::Result<()> {
        std::thread::Builder::new().name("hang-watch".into()).spawn(|| {
            let (mut seen, mut asleep) = (sleeps(), suspended_ns());
            let mut woke = now_ns();
            loop {
                std::thread::sleep(std::time::Duration::from_secs(1));
                let (count, susp, now) = (sleeps(), suspended_ns(), now_ns());
                // a sleep since the last look, or a freeze of the whole
                // process (this thread too): its stall is not the loop's
                let slept = count != seen || susp > asleep + 500_000_000 || frozen(now.saturating_sub(woke));
                woke = now;
                if slept {
                    // the loop gets a full limit after the thaw
                    HEARTBEAT_NS.store(now_ns(), Ordering::Relaxed);
                }
                seen = count;
                asleep = susp;
                let hb = HEARTBEAT_NS.load(Ordering::Relaxed);
                if hung(now_ns(), hb, HANG_NS, slept) {
                    eprintln!("supervisor loop stalled for over {} s outside any system sleep; aborting for a restart (the kernel floor holds)", HANG_NS / 1_000_000_000);
                    std::process::abort();
                }
            }
        })?;
        Ok(())
    }

    /// The kernel's `sched_attr` up to the utilization clamps (size 56).
    #[repr(C)]
    struct SchedAttr {
        size: u32,
        sched_policy: u32,
        sched_flags: u64,
        sched_nice: i32,
        sched_priority: u32,
        sched_runtime: u64,
        sched_deadline: u64,
        sched_period: u64,
        sched_util_min: u32,
        sched_util_max: u32,
    }
    const SCHED_FLAG_KEEP_POLICY: u64 = 0x08;
    const SCHED_FLAG_KEEP_PARAMS: u64 = 0x10;
    const SCHED_FLAG_UTIL_CLAMP_MIN: u64 = 0x20;
    /// Drop this thread's utilization floor to 0, keeping its policy and
    /// priority. A real-time thread with no clamp of its own inherits
    /// `sched_util_clamp_min_rt_default` (1024), and schedutil then runs its
    /// cluster at the top frequency every time it wakes. Both the supervisor
    /// loop (every 10 ms) and the pollers wake for a few microseconds of
    /// `/proc` or control-file work; keeping `uclamp_min` at 0 prevents them
    /// from slamming a performance cluster to max clock during playback.
    /// They need the CPU on time, not fast. Failure (no uclamp support) is
    /// harmless and ignored.
    fn no_frequency_floor() {
        let attr = SchedAttr {
            size: core::mem::size_of::<SchedAttr>() as u32,
            sched_policy: 0,
            sched_flags: SCHED_FLAG_KEEP_POLICY | SCHED_FLAG_KEEP_PARAMS | SCHED_FLAG_UTIL_CLAMP_MIN,
            sched_nice: 0,
            sched_priority: 0,
            sched_runtime: 0,
            sched_deadline: 0,
            sched_period: 0,
            sched_util_min: 0,
            sched_util_max: 0,
        };
        // SAFETY: this thread's own attributes; a valid, fully initialised
        // sched_attr whose size field matches the struct.
        unsafe { libc::syscall(libc::SYS_sched_setattr, 0, &attr as *const SchedAttr, 0u32) };
    }

    fn sleep_until(t: u64) {
        let ts = libc::timespec { tv_sec: (t / 1_000_000_000) as i64, tv_nsec: (t % 1_000_000_000) as i64 };
        // SAFETY: valid timespec; absolute monotonic deadline.
        unsafe { libc::clock_nanosleep(libc::CLOCK_MONOTONIC, libc::TIMER_ABSTIME, &ts, core::ptr::null_mut()) };
    }

    /// systemd notification (READY=1, WATCHDOG=1, STATUS=) without libsystemd.
    struct Notify(Option<std::os::unix::net::UnixDatagram>, Option<PathBuf>, Vec<u8>);
    impl Notify {
        fn new() -> Self {
            let Ok(path) = std::env::var("NOTIFY_SOCKET") else { return Notify(None, None, Vec::new()) };
            let sock = std::os::unix::net::UnixDatagram::unbound().ok();
            if let Some(abs) = path.strip_prefix('@') {
                let mut name = vec![0u8];
                name.extend_from_slice(abs.as_bytes());
                Notify(sock, None, name)
            } else {
                Notify(sock, Some(path.into()), Vec::new())
            }
        }
        fn send(&self, msg: &str) {
            let Some(s) = &self.0 else { return };
            if let Some(p) = &self.1 {
                let _ = s.send_to(msg.as_bytes(), p);
            } else {
                use std::os::linux::net::SocketAddrExt;
                if let Ok(a) = std::os::unix::net::SocketAddr::from_abstract_name(&self.2[1..]) {
                    let _ = s.send_to_addr(msg.as_bytes(), &a);
                }
            }
        }
    }

    fn arg(args: &[String], name: &str) -> Option<String> {
        args.iter().position(|a| a == name).and_then(|i| args.get(i + 1)).cloned()
    }

    /// The card index for `--card` (an index or an ALSA card id), once the
    /// card is there.
    fn card_index(card: &str) -> Option<u32> {
        if let Ok(n) = card.parse::<u32>() {
            return Path::new(&format!("/proc/asound/card{n}")).exists().then_some(n);
        }
        let link = std::fs::read_link(format!("/proc/asound/{card}")).ok()?;
        link.to_str()?.strip_prefix("card")?.parse().ok()
    }

    enum Wait {
        /// Not there yet, or refused: try again.
        Retry(String),
        /// Wrong for good: exit 78.
        Config(String),
    }

    /// One attempt at the card: its identity, the speaker PCM, ownership.
    fn try_card(machine: &Machine, card: &str, pcm: u32) -> Result<(Macaudio, u32, PcmInfo), Wait> {
        let Some(index) = card_index(card) else { return Err(Wait::Retry(format!("no card {card} yet"))) };
        let id = std::fs::read_to_string(format!("/proc/asound/card{index}/id")).unwrap_or_default();
        if id.trim() != machine.card_id {
            return Err(Wait::Config(format!("card {index} is {:?}, not {}", id.trim(), machine.card_id)));
        }
        let info_path = format!("/proc/asound/card{index}/pcm{pcm}p/info");
        let Ok(text) = std::fs::read_to_string(&info_path) else {
            return Err(Wait::Retry(format!("{info_path}: not there yet")));
        };
        let Some(info) = parse_pcm_info(&text) else { return Err(Wait::Config(format!("{info_path}: unreadable"))) };
        if let Some(p) = speaker_pcm_problem(&info, index, pcm) {
            return Err(Wait::Config(format!("--pcm {pcm}: {p}")));
        }
        match Macaudio::open(index) {
            Ok(k) => Ok((k, index, info)),
            Err(KernelError::NotV2) => {
                Err(Wait::Config(format!("card {index} has no \"Speaker Protection\" control: not a v2 kernel")))
            }
            Err(e) if e.retryable() => Err(Wait::Retry(format!("taking ownership of card {index}: {e:?}"))),
            Err(e) => Err(Wait::Config(format!("taking ownership of card {index}: {e:?}"))),
        }
    }

    /// The engine page: kept across restarts (the unit preserves the runtime
    /// directory), so a plugin that already maps it keeps writing to the
    /// file the supervisor reads. A file that is not a regular page of the
    /// right size is replaced; a live mapping is never truncated.
    ///
    /// It is the session user's, group root, 0660: the service has no
    /// CAP_DAC_OVERRIDE, so a restarted supervisor opens the page it handed
    /// to the user through the group. Ownership and mode are set (CAP_CHOWN,
    /// CAP_FOWNER) before the open, so a page left 0600 by an earlier
    /// version is reopened too (B2: "engine page: Permission denied" after
    /// every restart on 6b0b0e3).
    fn engine_page(path: &Path, uid: u32) -> std::io::Result<EnginePage> {
        let s = path.to_string_lossy().into_owned();
        let hand_over = |p: &Path| -> std::io::Result<()> {
            std::os::unix::fs::lchown(p, Some(uid), Some(0))?;
            std::fs::set_permissions(p, std::fs::Permissions::from_mode(0o660))
        };
        match std::fs::symlink_metadata(path) {
            Ok(m) if m.file_type().is_file() && m.len() == PAGE_BYTES as u64 => {
                hand_over(path)?;
                EnginePage::open(&s)
            }
            Ok(_) => {
                std::fs::remove_file(path)?;
                let page = EnginePage::create(&s)?;
                hand_over(path)?;
                Ok(page)
            }
            Err(_) => {
                let page = EnginePage::create(&s)?;
                hand_over(path)?;
                Ok(page)
            }
        }
    }

    /// The thermal hand-off across engine and PipeWire restarts (see the
    /// `thermal` module): every 100 ms (every second once the engine has
    /// published nothing new for a second: it is not running) take the
    /// engine's `saved` record if it is trusted, offer it in the page's
    /// `provided` slot, and persist it to `files[0]` (root's, 0600) at most
    /// once a second. Before it returns (so before the unit is ready, and any
    /// session is started on it), offer the newest record of `files` and of
    /// the page the last supervisor ran on (`last_host` names its user: the
    /// file may be a second behind that page) if this boot, board, blob and
    /// geometry match and it is at most ten minutes old. The page outlives the session that ran it: a `saved` record not
    /// newer than the one offered is an earlier session's of this user, from
    /// before another had the speakers. Normal priority, off the RT loop.
    fn spawn_thermal(
        page_path: PathBuf,
        files: [PathBuf; 2],
        (last_host, uid): (PathBuf, u32),
        header: sgv2_core::blob::Header,
        board: [u8; 8],
        engine_crc: u32,
    ) {
        use sgv2_supervisor::thermal::{last_page, newest, parse_boot_id, trusted, Persisted};
        let boot_id = std::fs::read_to_string("/proc/sys/kernel/random/boot_id").ok().and_then(|t| parse_boot_id(&t));
        let now = sgv2_lv2::handoff::boottime_ns;
        let mut last_stamp = 0u64;
        // Live trust names the complete deployment; persistent thermal
        // state remains tied to the protection payload across voicing updates.
        let engine_header = sgv2_core::blob::Header { payload_crc: engine_crc, ..header };
        let tmp = files[0].with_extension("new");
        let replace = move |file: &Path, bytes: &[u8]| {
            let written = std::fs::write(&tmp, bytes)
                .and_then(|()| std::fs::set_permissions(&tmp, std::fs::Permissions::from_mode(0o600)))
                .and_then(|()| std::fs::rename(&tmp, file));
            if let Err(e) = written {
                eprintln!("thermal: {e}");
            }
        };
        {
            let Ok(page) = EnginePage::open(&page_path.to_string_lossy()) else {
                eprintln!("thermal: cannot map the engine page; no hand-off across restarts");
                return;
            };
            let saved = files.iter().filter_map(|f| std::fs::read(f).ok()).filter_map(|b| Persisted::decode(&b));
            let last = || {
                let host: u32 = std::fs::read_to_string(&last_host).ok()?.trim().parse().ok()?;
                let path = last_host.with_file_name(host.to_string()).join("engine");
                let m = std::fs::symlink_metadata(&path).ok()?;
                if !m.file_type().is_file() || m.len() != PAGE_BYTES as u64 {
                    return None;
                }
                let page = EnginePage::open(&path.to_string_lossy()).ok()?;
                last_page(page.header(), &engine_header, header.payload_crc, boot_id?, board)
            };
            match boot_id.map(|id| newest(saved.chain(last()), &id, &board, &header, now())) {
                None => eprintln!("thermal: no boot id; the state is not persisted"),
                Some(Err(why)) => eprintln!("thermal: not restoring the saved state: {why}"),
                Some(Ok(None)) => {}
                Some(Ok(Some(p))) => {
                    page.provide(&p.record, p.stamp_boottime_ns, engine_crc);
                    last_stamp = p.stamp_boottime_ns;
                    replace(&files[0], &p.encode());
                    eprintln!(
                        "thermal: offering the state saved {} s ago",
                        now().saturating_sub(p.stamp_boottime_ns) / 1_000_000_000
                    );
                }
            }
        }
        replace(&last_host, format!("{uid}\n").as_bytes());
        let [file, _] = files;
        let _ = std::thread::Builder::new().name("sgv2-thermal".into()).spawn(move || {
            let Ok(page) = EnginePage::open(&page_path.to_string_lossy()) else {
                eprintln!("thermal: cannot map the engine page; no hand-off across restarts");
                return;
            };
            let mut last_write = 0u64;
            let (mut seen, mut seen_at) = (0u64, now());
            loop {
                let h = page.header();
                if let Some((rec, stamp)) = h.saved.read() {
                    if stamp != seen {
                        (seen, seen_at) = (stamp, now());
                    }
                    let ok = trusted(
                        &rec,
                        &engine_header,
                        h.params_crc.load(Ordering::Acquire),
                        h.health.load(Ordering::Acquire),
                    );
                    if ok && stamp > last_stamp && stamp <= now() {
                        last_stamp = stamp;
                        page.provide(&rec, stamp, engine_crc);
                        if let Some(id) = boot_id {
                            if now().saturating_sub(last_write) >= 1_000_000_000 {
                                last_write = now();
                                let p = Persisted {
                                    boot_id: id,
                                    board,
                                    params_crc: header.payload_crc,
                                    stamp_boottime_ns: stamp,
                                    record: rec,
                                };
                                replace(&file, &p.encode());
                            }
                        }
                    }
                }
                let quiet = now().saturating_sub(seen_at) >= 1_000_000_000;
                std::thread::sleep(std::time::Duration::from_millis(if quiet { 1000 } else { 100 }));
            }
        });
    }

    /// The helper's own directory: the user's, group root, setgid, 02750,
    /// so its reports (created 0640) are readable by the supervisor through
    /// the group, without CAP_DAC_OVERRIDE.
    fn helper_dir(dir: &Path, uid: u32) -> std::io::Result<()> {
        match std::fs::symlink_metadata(dir) {
            Ok(m) if m.file_type().is_dir() => {}
            Ok(_) => {
                std::fs::remove_file(dir)?;
                std::fs::create_dir(dir)?;
            }
            Err(_) => std::fs::create_dir(dir)?,
        }
        std::os::unix::fs::lchown(dir, Some(uid), Some(0))?;
        std::fs::set_permissions(dir, std::fs::Permissions::from_mode(0o2750))?;
        Ok(())
    }

    pub fn run() -> i32 {
        let args: Vec<String> = std::env::args().collect();
        let (Some(pcm), Some(uid), Some(params)) = (arg(&args, "--pcm"), arg(&args, "--uid"), arg(&args, "--params"))
        else {
            eprintln!("usage: speakerguardd [--card N|ID] --pcm D --uid UID --params BLOB");
            return EX_CONFIG;
        };
        let (Ok(pcm), Ok(uid)) = (pcm.parse::<u32>(), uid.parse::<u32>()) else {
            eprintln!("bad --pcm or --uid");
            return EX_CONFIG;
        };
        let compatible = std::fs::read("/proc/device-tree/compatible").unwrap_or_default();
        let Some(board) = board_from_compatible(&compatible) else {
            eprintln!("no Apple board in /proc/device-tree/compatible");
            return EX_CONFIG;
        };
        let bind = match read_selfcheck(&arg(&args, "--selfcheck").unwrap_or_else(|| SELFCHECK.to_owned())) {
            Ok(b) => b,
            Err(why) => {
                eprintln!("no self-check record: {why}; not granting (the kernel floor stays)");
                return EX_CONFIG;
            }
        };
        let machine = match selfcheck::machine_for(&board, &bind) {
            Ok(m) => m,
            Err(why) => {
                eprintln!("{why}; not granting (the kernel floor stays)");
                return EX_CONFIG;
            }
        };
        let card = arg(&args, "--card").unwrap_or_else(|| machine.card_id.to_owned());

        let blob = match std::fs::read(&params) {
            Ok(b) => b,
            Err(e) => {
                eprintln!("{params}: {e}");
                return EX_CONFIG;
            }
        };
        let header = match sgv2_core::blob::Header::parse(&blob) {
            Ok((h, _)) => h,
            Err(e) => {
                eprintln!("{params}: not a valid parameter blob ({e:?})");
                return EX_CONFIG;
            }
        };
        let refuse = |why: String| {
            eprintln!("{params}: {why}; refusing it (the kernel floor stays)");
            EX_CONFIG
        };
        if header.machine() != Some(board.as_str()) {
            return refuse(format!("compiled for {:?}, this Mac is {board}", header.machine()));
        }
        if header.channels as usize != machine.amps {
            return refuse(format!("{} channels, {board} has {} amps", header.channels, machine.amps));
        }
        if header.full_scale_mv == 0 {
            return refuse("states no operating point".into());
        }
        if header.payload_crc == 0 {
            return refuse("payload CRC 0".into());
        }
        if !(8_000..=192_000).contains(&header.sample_rate) {
            return refuse(format!("sample rate {}", header.sample_rate));
        }
        // The Mac's own filtering ahead of the unit: the plugin runs it and
        // refuses a blob whose pre-stage is bad, so the supervisor does too.
        if let Err(e) = sgv2_core::blob::voicing(&blob) {
            return refuse(format!("voicing rejected ({e:?})"));
        }
        let crossover = match sgv2_core::blob::prestage(&blob, header.sample_rate as f64) {
            Ok(p) => p.from_tuning(),
            Err(e) => return refuse(format!("pre-stage rejected ({e:?})")),
        };
        let full_scales = match blob_full_scales(&blob) {
            Ok(v) => v,
            Err(why) => return refuse(why),
        };
        let engine_crc = match sgv2_core::blob::engine_crc(&blob) {
            Ok(crc) if crc != 0 => crc,
            _ => return refuse("invalid deployment identity".into()),
        };
        let params_sha256 = aurora_speaker_tuning::manifest::sha256_hex(&blob);
        let Some(kernel_rel) = kernel_release() else {
            eprintln!("uname failed");
            return EX_UNAVAILABLE;
        };
        if let Err(why) = selfcheck::covers(&bind, &board, &kernel_rel, &params_sha256) {
            eprintln!("{why}; not granting (the kernel floor stays)");
            return EX_CONFIG;
        }
        eprintln!(
            "self-check: {} wiring {:016x} ({}), kernel {}, params {}",
            board,
            bind.wiring,
            bind.method,
            bind.kernel,
            &params_sha256[..12]
        );

        let run_dir = Path::new("/run/speakerguardd");
        let user_dir = run_dir.join(uid.to_string());
        let publish = || -> std::io::Result<()> {
            std::fs::create_dir_all(&user_dir)?;
            let tmp = run_dir.join(".params.bin.new");
            std::fs::write(&tmp, &blob)?;
            std::fs::rename(&tmp, run_dir.join("params.bin"))?;
            Ok(())
        };
        if let Err(e) = publish() {
            eprintln!("publishing parameters: {e}");
            return EX_UNAVAILABLE;
        }
        let page_path = user_dir.join("engine");
        let page = match engine_page(&page_path, uid) {
            Ok(p) => p,
            Err(e) => {
                eprintln!("engine page: {e}");
                return EX_UNAVAILABLE;
            }
        };
        let board_field = sgv2_core::blob::machine_field(&board).unwrap_or([0; 8]);
        // The second: where supervisors up to 1.0.0-alpha.2 kept it, for an
        // upgrade in the middle of a boot.
        let thermal = [run_dir.join("thermal"), user_dir.join("thermal")];
        spawn_thermal(page_path.clone(), thermal, (run_dir.join("host"), uid), header, board_field, engine_crc);
        let helper = user_dir.join("helper");
        if let Err(e) = helper_dir(&helper, uid) {
            eprintln!("helper directory: {e}");
            return EX_UNAVAILABLE;
        }
        // the in-place report and the granted flag of earlier versions
        let _ = std::fs::remove_file(user_dir.join("session"));
        let _ = std::fs::remove_file(run_dir.join("granted"));
        let _ = std::fs::remove_file(run_dir.join(".granted.new"));
        // the last run's fault: one that is still there latches again below
        let _ = std::fs::remove_file(user_dir.join(FAULT_FILE));
        let Ok(session_path) = std::ffi::CString::new(helper.join("session").to_string_lossy().into_owned()) else {
            return EX_UNAVAILABLE;
        };

        // Up, holding nothing: the kernel floor is the state. The watchdog
        // guards the wait for the card as well as the loop.
        let notify = Notify::new();
        HEARTBEAT_NS.store(now_ns(), Ordering::Relaxed);
        if let Err(e) = spawn_hang_watch() {
            eprintln!("hang watch: {e}");
            return EX_UNAVAILABLE;
        }
        notify.send("READY=1\nSTATUS=waiting for the speaker card");
        let mut attempt = 0u32;
        let mut last_why = String::new();
        let (mut kernel, index, info) = loop {
            match try_card(machine, &card, pcm) {
                Ok((mut k, index, info)) => {
                    match k.enable_sense(machine) {
                        Ok(n) => eprintln!("V/I sense initialized: {n} switches enabled and read back"),
                        Err(e) => {
                            eprintln!("initializing V/I sense: {e:?}; exiting (the kernel floor stays)");
                            return EX_CONFIG;
                        }
                    }
                    // Before any grant: the tweeters' amp high-pass opens
                    // only for an engine that runs the Mac's crossover.
                    match k.declare_crossover(crossover) {
                        Ok(true) => eprintln!("crossover declared to the kernel: {crossover}"),
                        Ok(false) => {
                            eprintln!("kernel has no crossover declaration; it keeps its own high-pass policy")
                        }
                        Err(e) => {
                            eprintln!("declaring the crossover: {e:?}; exiting (the kernel floor stays)");
                            return EX_CONFIG;
                        }
                    }
                    break (k, index, info);
                }
                Err(Wait::Config(why)) => {
                    eprintln!("{why}; exiting");
                    return EX_CONFIG;
                }
                Err(Wait::Retry(why)) => {
                    if why != last_why {
                        eprintln!("{why}; waiting");
                        notify.send(&format!("STATUS={why}"));
                        last_why = why;
                    }
                    let ms = (BACKOFF_MIN_MS << attempt.min(6)).min(BACKOFF_MAX_MS);
                    attempt += 1;
                    let until = now_ns() + ms * 1_000_000;
                    loop {
                        alive(&notify);
                        let now = now_ns();
                        if now >= until {
                            break;
                        }
                        sleep_until((now + 200_000_000).min(until));
                    }
                }
            }
        };
        eprintln!(
            "{board}: card {index} ({}), speaker PCM {pcm} \"{}\" ({} substreams), blob {:#010x} at {} mV full scale",
            machine.card_id, info.id, info.subdevices, header.payload_crc, header.full_scale_mv
        );

        let snapshot = Arc::new(PcmSnapshot::default());
        let live = Arc::new(HelperLive::default());
        let poll_pace = match PollPace::new() {
            Ok(p) => Arc::new(p),
            Err(e) => {
                eprintln!("eventfd: {e}");
                return EX_UNAVAILABLE;
            }
        };
        let mut reports = ReportWatch::new(helper.clone(), run_dir.to_path_buf());
        if reports.fd().is_none() {
            eprintln!("cannot watch {}: the loop keeps its 10 ms tick while idle", helper.display());
        }
        // before SCHED_FIFO: the reader runs at normal priority
        let pcm_dir = format!("/proc/asound/card{index}/pcm{pcm}p");
        if let Err(e) = spawn_pcm_reader(
            pcm_dir,
            info.subdevices,
            snapshot.clone(),
            session_path.clone(),
            uid,
            live.clone(),
            poll_pace.clone(),
        ) {
            eprintln!("PCM reader: {e}");
            return EX_UNAVAILABLE;
        }
        let wake = poll_pace.wake_loop;
        // SAFETY: process-wide calls; failure is tolerated and logged.
        unsafe {
            if libc::mlockall(libc::MCL_CURRENT | libc::MCL_FUTURE) != 0 {
                eprintln!("mlockall failed; continuing");
            }
            let sp = libc::sched_param { sched_priority: 70 };
            if libc::sched_setscheduler(0, libc::SCHED_FIFO, &sp) != 0 {
                eprintln!("SCHED_FIFO unavailable; continuing at normal priority");
            }
        }
        no_frequency_floor();
        prefer_efficiency_cores(0, 0);
        let mut engine = Page(page);
        let mut pcm_view = PcmLatest(snapshot);
        let mut session = Session::new(session_path, live, poll_pace.kick_helper);
        let mut observer = Observer::new(engine_crc, header.sample_rate, TICK_NS);
        observer.expect_wiring(bind.wiring);
        let mut sup =
            Supervisor::new(Expect::new(machine, full_scales, &info.id).with_volume_cap_cdb(bind.volume_cap_cdb));
        let mut deadline = now_ns();
        let mut ticks = 0u64;
        let mut last_problem: Option<String> = None;
        let mut last_wiring: Option<Option<u64>> = None;
        // "protection ready", once per spell (see `pace::ReadyNote`)
        let mut ready_note = ReadyNote::default();
        // when the speaker PCM was first seen running under this grant, and
        // whether the amps play (told to the plugin every tick)
        let mut running_since: Option<u64> = None;
        let mut amps_playing = false;
        let settle_ns = AMPS_SETTLE_FRAMES * 1_000_000_000 / u64::from(header.sample_rate.max(1));
        let mut wakes_seen = engine.0.header().wakes.load(Ordering::Acquire);
        // the sense binding offered, and what the plugin last said about it
        let mut last_sense = (false, 0u32);
        notify.send("STATUS=supervising");
        let mut scheduled = true;
        // CLOCK_BOOTTIME - CLOCK_MONOTONIC grows only while the system is
        // suspended: a jump since the last tick means the engine's last beat
        // predates a sleep (see observe's module notes).
        // The kernel's suspend counters catch a pm_test sleep (the clocks
        // keep running) too; reading them is two small sysfs files a tick.
        let mut suspended = suspended_ns();
        let mut slept = sleeps();
        let mut waiting_after_sleep = false;
        // after a fault release that changed the graph (see observe)
        let mut graph_settling = false;
        // grants that keep ending in a fault at once are spaced out
        let mut regrant = Regrant::default();
        let mut held_off = false;
        // a lapse after a late tick is not a sleep (see `lease::LapseWitness`)
        let mut lapse = LapseWitness::default();
        // nothing plays: slow pollers and loop (see `pace`)
        let mut pace = Pace::default();
        let mut idle_ready_said = false;
        loop {
            let (s, n) = (suspended_ns(), sleeps());
            if s > suspended.saturating_add(1_000_000) || n != slept {
                observer.note_sleep();
                lapse.sleep();
            }
            (suspended, slept) = (s, n);
            // the kernel's sleep count before this tick's renewal: a lapse
            // is a stall only if it has not moved since (see
            // `lease::LapseWitness`); unreadable counts as unknown
            let kernel_sleeps = kernel.sleeps().unwrap_or(None);
            let obs = observer.observe(&mut now_ns, &mut engine, &mut pcm_view, &mut session);
            // a held-off re-grant: this tick counts as one without demand
            // (every check still runs, so the grant comes on the first tick
            // after the hold)
            let demand_seen = obs.demand;
            let holding = regrant.holding(now_ns());
            if holding != held_off {
                held_off = holding;
                if !holding {
                    eprintln!("re-grant hold over");
                }
            }
            let obs = if holding { Observation { demand: false, ..obs } } else { obs };
            // a demand seen while idle wakes the pollers first; it counts
            // from the next tick
            let obs = Observation { demand: pace.demand(obs.demand), ..obs };
            if observer.waiting_after_sleep() != waiting_after_sleep {
                waiting_after_sleep = observer.waiting_after_sleep();
                eprintln!(
                    "{}",
                    if waiting_after_sleep {
                        "system sleep: waiting for the engine's first beat after the thaw before trusting its heartbeat"
                    } else {
                        "the engine beats again after the sleep"
                    }
                );
            }
            if observer.graph_settling() != graph_settling {
                graph_settling = observer.graph_settling();
                if !graph_settling {
                    eprintln!(
                        "the engine has beaten steadily for {} ms since the graph changed",
                        sgv2_supervisor::observe::GRAPH_SETTLE_NS / 1_000_000
                    );
                }
            }
            let event = sup.tick(obs, &mut kernel);
            for c in sup.take_corrected() {
                match c {
                    Corrected::Route(to) => eprintln!("the speaker mux selected another PCM; set to \"{to}\" again"),
                    Corrected::Switch => {
                        eprintln!("the speakers were switched off (\"Speaker Switch\"); switched on again")
                    }
                }
            }
            // the observer leaves the kernel-side checks to the supervisor,
            // which records any failure as its problem
            let card_ok = sup.problem().is_none() && sup.latched_fault().is_none();
            let ready = card_ok && !demand_seen && Observation { route_ok: true, amps_ok: true, ..obs }.clean();
            let spell = match event {
                Ok(Event::Idle) => Spell::GivenBack,
                Ok(Event::Granted | Event::Released { .. } | Event::HardFault(_) | Event::Lapsed) => Spell::New,
                _ if demand_seen || sup.problem() != last_problem.as_deref() => Spell::New,
                _ => Spell::Same,
            };
            if ready_note.tick(ready, spell) {
                eprintln!("protection ready: every check holds, granted while a stream plays");
            }
            // what a lapse is measured from (the lapse itself is answered below)
            match &event {
                Ok(Event::Granted | Event::Renewed) => lapse.renewed(now_ns(), kernel_sleeps),
                Ok(Event::Lapsed) => {}
                _ if !sup.granted() => lapse.released(),
                _ => {}
            }
            match event {
                Ok(Event::Idle) => {
                    regrant.released(now_ns(), false);
                    regrant.idle();
                    eprintln!("nothing plays: protection released, granted again when a stream starts")
                }
                Ok(Event::StayedReleased) if !obs.demand && !holding => regrant.idle(),
                Ok(Event::Granted) => {
                    observer.note_grant(now_ns());
                    regrant.granted(now_ns());
                    eprintln!("protection granted");
                }
                Ok(Event::Released { why }) => {
                    let session = observer.session_why();
                    let (pcm, age) = observer.last_tick();
                    eprintln!(
                        "protection released: {why:?}{}{session} (pcm {pcm:?}, engine beat {age:?} ms ago)",
                        if session.is_empty() { "" } else { "; session: " }
                    );
                    observer.note_fault_release(&why);
                    if let Some(hold) = regrant.released(now_ns(), true) {
                        eprintln!(
                            "{} grants in a row ended within {} ms: next grant held off {} ms",
                            regrant.short_run(),
                            sgv2_supervisor::lease::SHORT_GRANT_NS / 1_000_000,
                            hold / 1_000_000
                        );
                    }
                }
                Ok(Event::HardFault(f)) => {
                    eprintln!("amp fault, protection withdrawn until restart: {f}");
                    // protection is already withdrawn: only the message depends on this
                    if let Err(e) = write_fault(&user_dir, &f) {
                        eprintln!("fault note for the session: {e}");
                    }
                }
                Ok(Event::Lapsed) => {
                    regrant.released(now_ns(), false);
                    // the counters again, as late as possible: a sleep that
                    // shows now is answered as one
                    let (s, n) = (suspended_ns(), sleeps());
                    if s > suspended.saturating_add(1_000_000) || n != slept {
                        observer.note_sleep();
                        lapse.sleep();
                    }
                    (suspended, slept) = (s, n);
                    match lapse.answer(now_ns(), kernel.sleeps().unwrap_or(None), &mut observer) {
                        // after a sleep the next grant waits for the engine
                        // to beat steadily after the thaw
                        LapseCause::Sleep => eprintln!("lease lapsed; re-qualifying"),
                        // a late tick, proven by the kernel's sleep count:
                        // the engine's beats and this tick's checks are
                        // honest, and the lease's own rule (two clean
                        // ticks) re-grants
                        LapseCause::Stall { since_renew_ns } => eprintln!(
                            "lease lapsed: renewed {} ms after the last renewal, and the kernel counted no system sleep; re-qualifying",
                            since_renew_ns / 1_000_000
                        ),
                    }
                }
                Ok(_) => {}
                Err(Fatal::Kernel(e)) => {
                    eprintln!("kernel: {e:?}; exiting (the kernel floor holds)");
                    let _ = kernel.release();
                    return EX_UNAVAILABLE;
                }
            }
            // The amps play once granted and their PCM has run for the
            // settle (the plugin holds a wake's first frames until then);
            // from then until the grant ends, whatever the PCM does.
            let now = now_ns();
            if !sup.granted() {
                running_since = None;
                amps_playing = false;
            } else if !amps_playing && matches!(pcm_view.read(), PcmState::Running { .. }) {
                let since = *running_since.get_or_insert(now);
                amps_playing = now.saturating_sub(since) >= settle_ns;
            }
            engine.0.set_amps(amps_playing);
            // The sense binding (LSID): offered while this tick proved the
            // engine's sense input for this blob, on a Mac whose self-check
            // proved V/I sense, and while the speakers are demanded or
            // granted. The plugin binds only a unit with an LSID companion;
            // the companion's release gates still decide its output.
            let offer = should_offer_sense_bind(bind.sense, observer.sense_proven(), obs.demand, sup.granted());
            engine.0.set_sense_bind(offer.then_some(engine_crc));
            let bound = engine.0.header().sense_bound.load(Ordering::Acquire);
            if (offer, bound) != last_sense {
                if offer != last_sense.0 {
                    eprintln!(
                        "{}",
                        if offer {
                            "sense binding offered: the engine's sense input is the one the self-check proved"
                        } else {
                            "sense binding withdrawn"
                        }
                    );
                }
                if bound != last_sense.1 {
                    if let Some(what) = sense_bound_words(bound) {
                        eprintln!("engine sense binding: {what}");
                    }
                }
                last_sense = (offer, bound);
            }
            let wakes = engine.0.header().wakes.load(Ordering::Acquire);
            if wakes != wakes_seen {
                wakes_seen = wakes;
                let h = engine.0.header();
                let held = h.wake_frames.load(Ordering::Relaxed);
                eprintln!(
                    "wake: the first {held} frames ({:.1} ms) held until the amps played; {} frames over capacity since start",
                    f64::from(held) * 1000.0 / f64::from(header.sample_rate.max(1)),
                    h.wake_overflow.load(Ordering::Relaxed)
                );
            }
            if observer.wrong_wiring() != last_wiring {
                if let Some(w) = observer.wrong_wiring() {
                    let named = w.map_or("no wiring".to_owned(), |w| format!("wiring {w:016x}"));
                    eprintln!(
                        "not granting: the protect stage was built with {named}, the self-check proved {:016x}",
                        bind.wiring
                    );
                }
                last_wiring = observer.wrong_wiring();
            }
            if sup.problem() != last_problem.as_deref() {
                if let Some(p) = sup.problem() {
                    eprintln!("not granting: {p}");
                }
                last_problem = sup.problem().map(str::to_owned);
            }
            // The pace: idle after a quiet spell, full rate on a demand or
            // a grant. The loop keeps `uclamp_min = 0` permanently (set at
            // startup) so active ticks do not boost a cluster to max clock.
            let mut woke = false;
            let now = now_ns();
            let wake_demand = pace.idle() && session.wake_demand(now);
            match pace.after_tick(now, sup.granted() || demand_seen || wake_demand) {
                Change::Idle => {
                    poll_pace.set_idle(true);
                }
                Change::Active => {
                    poll_pace.set_idle(false);
                    idle_ready_said = false;
                    woke = true;
                }
                Change::None => {}
            }
            // Idle, the protect stage stops with the last stream, so there is
            // no heartbeat to prove; that every other check holds is said once.
            let idle_ok = card_ok && obs.plugin_ok && obs.links_ok && obs.carrier_ok;
            if pace.idle() && idle_ok && !ready && !idle_ready_said {
                eprintln!("protection ready: every check holds; the protect stage idles until a stream starts");
                idle_ready_said = true;
            }
            let (slow, rearmed) = if pace.idle() {
                let watch_state = reports.rearm(now_ns());
                (watch_state != WatchState::Down, watch_state == WatchState::Rebuilt)
            } else {
                (false, false)
            };
            let tick_ns = if slow { pace::IDLE_TICK_NS } else { TICK_NS };
            if scheduled {
                if slow || ticks % 20 == 0 {
                    // every 200 ms (every idle tick): systemd and the hang watch
                    alive(&notify);
                }
                ticks += 1;
                deadline += tick_ns;
                let now = now_ns();
                if now > deadline + tick_ns {
                    // overran by more than a tick: resynchronise, never burst
                    deadline = now;
                }
            }
            deadline = adjust_deadline(deadline, now_ns(), slow, rearmed, woke);
            // an extra tick when the PCM reader (or, idle, a new report)
            // wakes us; the deadlines are unchanged
            scheduled = if slow {
                !reports.wait_until(deadline, wake)
            } else {
                reports.drain_active();
                !wait_until(deadline, &[wake])
            };
        }
    }

    /// The latched fault, for the session helper's desktop message:
    /// `/run/speakerguardd/<uid>/fault`, in a directory only root writes.
    const FAULT_FILE: &str = "fault";

    /// Write the fault note whole (a rename), so it is never read in part.
    fn write_fault(user_dir: &Path, why: &str) -> std::io::Result<()> {
        let tmp = user_dir.join(".fault.new");
        std::fs::write(&tmp, format!("{why}\n"))?;
        std::fs::rename(&tmp, user_dir.join(FAULT_FILE))
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        #[test]
        fn the_fault_note_is_whole_and_replaced_by_the_next() {
            let dir = std::env::temp_dir().join(format!("sgv2-fault-{}", std::process::id()));
            std::fs::create_dir_all(&dir).unwrap();
            for why in ["Left Tweeter (bits 0x01, group off false)", "Left Woofer (bits 0x00, group off true)"] {
                write_fault(&dir, why).unwrap();
                assert_eq!(std::fs::read_to_string(dir.join(FAULT_FILE)).unwrap(), format!("{why}\n"));
                assert!(!dir.join(".fault.new").exists());
            }
            std::fs::remove_dir_all(&dir).unwrap();
        }

        #[test]
        fn a_freeze_for_a_sleep_is_not_a_hang() {
            let s = 1_000_000_000u64;
            // fresh heartbeat: alive
            assert!(!hung(100 * s, 99 * s, HANG_NS, false));
            // stalled past the limit with no sleep: hung
            assert!(hung(120 * s, 99 * s, HANG_NS, false));
            // the same gap across a system sleep (pm_test or a long device suspend): not a hang
            assert!(!hung(140 * s, 99 * s, HANG_NS, true));
            // not started yet
            assert!(!hung(140 * s, 0, HANG_NS, false));
            // the watch's own wake gap: a frozen process, not a hung loop
            assert!(!frozen(s + s / 10));
            assert!(frozen(25 * s));
            assert!(!frozen(FROZEN_GAP_NS));
            // exactly at the limit: not yet
            assert!(!hung(109 * s, 99 * s, HANG_NS, false));
        }

        #[test]
        fn a_status_read_blocked_by_an_open_reads_as_opening_for_a_while() {
            let ms = 1_000_000u64;
            let closed = PcmState::Closed;
            // fresh: as read
            assert_eq!(snapshot_view(closed, 100 * ms, 0, 105 * ms), closed);
            // stale and no read in progress (a starved reader): no proof
            assert_eq!(snapshot_view(closed, 100 * ms, 0, 120 * ms), PcmState::Unknown);
            // a read blocked since right after a Closed snapshot: Opening for up to the bound
            assert_eq!(snapshot_view(closed, 100 * ms, 101 * ms, 300 * ms), PcmState::Opening);
            assert_eq!(snapshot_view(closed, 100 * ms, 101 * ms, 101 * ms + PCM_OPENING_MAX_NS), PcmState::Opening);
            assert_eq!(snapshot_view(closed, 100 * ms, 101 * ms, 102 * ms + PCM_OPENING_MAX_NS), PcmState::Unknown);
            // a read that began long after the last snapshot proves nothing
            assert_eq!(snapshot_view(closed, 100 * ms, 140 * ms, 150 * ms), PcmState::Unknown);
            // never taken
            assert_eq!(snapshot_view(closed, 0, 1, 2), PcmState::Unknown);
        }

        #[test]
        fn a_read_that_blocked_behind_an_open_is_read_again_before_it_counts() {
            let ms = 1_000_000u64;
            // the J700 case: a read blocked 82 ms behind the speaker open
            assert!(!publishable(101 * ms, 183 * ms));
            assert!(publishable(183 * ms, 183 * ms + 200_000));
            assert!(publishable(100 * ms, 100 * ms + PCM_SNAPSHOT_MAX_NS));
            // while it is read again the view keeps the blocked start: Opening
            let closed = PcmState::Closed;
            assert_eq!(snapshot_view(closed, 100 * ms, 101 * ms, 183 * ms), PcmState::Opening);
            // what the view was before: the late snapshot as published, no read in progress
            let open = parse_pcm_status("state: OPEN\nowner_pid   : 42\n");
            assert_eq!(snapshot_view(open, 101 * ms, 0, 183 * ms), PcmState::Unknown);
        }

        #[test]
        fn a_blocked_read_after_an_open_stream_is_no_proof() {
            let ms = 1_000_000u64;
            let open = parse_pcm_status("state: RUNNING\nowner_pid   : 42\n");
            assert_ne!(open, PcmState::Closed);
            assert_eq!(snapshot_view(open, 100 * ms, 105 * ms, 110 * ms), open);
            assert_eq!(snapshot_view(open, 100 * ms, 101 * ms, 150 * ms), PcmState::Unknown);
        }

        #[test]
        fn the_helper_verdict_is_one_word_and_never_reads_half_written() {
            let live = HelperLive::default();
            assert!(!live.vouches(Some((77, 1234)), 10));
            live.publish(77, 1234, true, 1_000);
            assert!(live.vouches(Some((77, 1234)), 1_000 + HELPER_CHECK_MAX_NS));
            // stale, another pid, another start, or dead
            assert!(!live.vouches(Some((77, 1234)), 1_001 + HELPER_CHECK_MAX_NS));
            assert!(!live.vouches(Some((78, 1234)), 1_000));
            assert!(!live.vouches(Some((77, 1235)), 1_000));
            assert!(!live.vouches(None, 1_000));
            live.publish(77, 1234, false, 2_000);
            assert!(!live.vouches(Some((77, 1234)), 2_000));
            // a checker preempted between its two stores leaves the last
            // whole verdict, not a torn one
            live.publish(77, 1234, true, 3_000);
            live.verdict.store(verdict_word(77, 1234, true), Ordering::Release);
            assert!(live.vouches(Some((77, 1234)), 3_000));
        }

        #[test]
        fn idle_demand_wakes_pollers_even_after_idle_helper_verdict_ages_out() {
            let live = HelperLive::default();
            let now = 5_000_000_000u64;
            let mut r = SessionReport {
                present: true,
                links_ok: true,
                carrier_ok: true,
                mono_ns: now - 1_000_000,
                helper: Some((77, 1234)),
                helper_alive: false,
                wiring: None,
                demand: true,
            };
            // Idle checker last ran 900 ms ago (> HELPER_CHECK_MAX_NS): vouches()
            // is false, yet a fresh play=1 report must wake the pollers.
            live.publish(77, 1234, true, now - 900_000_000);
            assert!(!live.vouches(r.helper, now));
            assert!(wake_for_demand(&r, &live, now));
            // play=0, stale mono_ns, future mono_ns, or missing helper never wake.
            r.demand = false;
            assert!(!wake_for_demand(&r, &live, now));
            r.demand = true;
            r.mono_ns = now - sgv2_supervisor::observe::SESSION_STALE_NS - 1;
            assert!(!wake_for_demand(&r, &live, now));
            r.mono_ns = now + sgv2_supervisor::observe::SESSION_SKEW_NS + 1;
            assert!(!wake_for_demand(&r, &live, now));
            r.mono_ns = now - 1_000_000;
            r.helper = None;
            assert!(!wake_for_demand(&r, &live, now));
            // A helper already checked dead does not keep waking the pollers.
            r.helper = Some((77, 1234));
            live.publish(77, 1234, false, now - 10_000_000);
            assert!(!wake_for_demand(&r, &live, now));
            // A new helper pid/start does wake the pollers to check it.
            r.helper = Some((78, 5678));
            assert!(wake_for_demand(&r, &live, now));
        }

        #[test]
        fn report_watch_invalidates_on_dir_replace_and_rearms() {
            let base = std::env::temp_dir().join(format!("sgv2-repwatch-{}", std::process::id()));
            let uid_dir = base.join("1000");
            let helper = uid_dir.join("helper");
            let _ = std::fs::remove_dir_all(&base);
            std::fs::create_dir_all(&helper).unwrap();
            let mut t = 10_000_000_000u64;
            let mut w = ReportWatch::with_add_watch(helper.clone(), base.clone(), libc_inotify_add_watch, t);
            assert!(w.fd().is_some());
            assert_eq!(w.rearm(t), WatchState::Retained);
            // Same-tick directory replacement (without an intervening drain)
            // must report WatchState::Rebuilt immediately so the loop rereads.
            let old = uid_dir.join("helper.old");
            std::fs::rename(&helper, &old).unwrap();
            std::fs::create_dir_all(&helper).unwrap();
            assert_eq!(w.rearm(t), WatchState::Rebuilt);
            assert_eq!(w.rearm(t), WatchState::Retained);
            // Removing the helper directory invalidates the watch so the loop
            // drops back to the 10 ms tick until it exists again.
            std::fs::remove_dir_all(&helper).unwrap();
            w.drain();
            assert!(w.fd().is_none());
            assert_eq!(w.rearm(t), WatchState::Down);
            // Recreating the directory stays backed off until WATCH_RETRY_NS
            // has elapsed, then re-arms and wakes wait_until on rename.
            std::fs::create_dir_all(&helper).unwrap();
            assert_eq!(w.rearm(t + 10_000_000), WatchState::Down);
            t += WATCH_RETRY_NS;
            assert_eq!(w.rearm(t), WatchState::Rebuilt);
            assert!(w.fd().is_some());
            let tmp = helper.join(".session.tmp");
            std::fs::write(&tmp, b"play=1\n").unwrap();
            std::fs::rename(&tmp, helper.join("session")).unwrap();
            let wake = unsafe { libc::eventfd(0, libc::EFD_NONBLOCK | libc::EFD_CLOEXEC) };
            assert!(wake >= 0);
            assert!(w.wait_until(now_ns() + 200_000_000, wake));
            unsafe { libc::close(wake) };
            let _ = std::fs::remove_dir_all(&base);
        }

        #[test]
        fn report_watch_stops_at_runtime_root_and_backs_off_on_failure() {
            use std::sync::Mutex;
            static RECORDED: Mutex<Vec<PathBuf>> = Mutex::new(Vec::new());
            static FAIL_WATCH: AtomicBool = AtomicBool::new(false);

            fn spy_add_watch(fd: i32, path: *const libc::c_char, mask: u32) -> i32 {
                // SAFETY: `path` is a valid NUL-terminated string from `ReportWatch`.
                let cstr = unsafe { std::ffi::CStr::from_ptr(path) };
                let p = PathBuf::from(cstr.to_string_lossy().into_owned());
                RECORDED.lock().unwrap().push(p);
                if FAIL_WATCH.load(Ordering::Acquire) {
                    return -1;
                }
                libc_inotify_add_watch(fd, path, mask)
            }

            let base = std::env::temp_dir().join(format!("sgv2-repwatch-stop-{}", std::process::id()));
            let uid_dir = base.join("1000");
            let helper = uid_dir.join("helper");
            let _ = std::fs::remove_dir_all(&base);
            std::fs::create_dir_all(&helper).unwrap();

            // 1. Ancestor walk stops at `stop_at` (`base`) and never watches
            // system parents like `/tmp` or `/run`.
            RECORDED.lock().unwrap().clear();
            FAIL_WATCH.store(false, Ordering::Release);
            let t0 = 20_000_000_000u64;
            let w = ReportWatch::with_add_watch(helper.clone(), base.clone(), spy_add_watch, t0);
            assert!(w.fd().is_some());
            assert_eq!(*RECORDED.lock().unwrap(), vec![helper.clone(), uid_dir.clone(), base.clone()]);
            drop(w);

            // 2. When `inotify_add_watch` fails on an ancestor (e.g. SELinux
            // denial on the last ancestor after earlier watches succeeded),
            // partial watches are closed, the watch stays Down, and retries
            // happen at most once per WATCH_RETRY_NS.
            fn spy_fail_last_ancestor(fd: i32, path: *const libc::c_char, mask: u32) -> i32 {
                // SAFETY: `path` is a valid NUL-terminated string from `ReportWatch`.
                let cstr = unsafe { std::ffi::CStr::from_ptr(path) };
                let p = PathBuf::from(cstr.to_string_lossy().into_owned());
                RECORDED.lock().unwrap().push(p.clone());
                if FAIL_WATCH.load(Ordering::Acquire)
                    && p.file_name().and_then(|n| n.to_str()).is_some_and(|n| n.starts_with("sgv2-repwatch-stop-"))
                {
                    return -1;
                }
                libc_inotify_add_watch(fd, path, mask)
            }

            RECORDED.lock().unwrap().clear();
            FAIL_WATCH.store(true, Ordering::Release);
            let mut w = ReportWatch::with_add_watch(helper.clone(), base.clone(), spy_fail_last_ancestor, t0);
            assert!(w.fd().is_none());
            // All three watches (helper, uid_dir, base) were attempted before
            // failing on `base` and closing the fd.
            assert_eq!(RECORDED.lock().unwrap().len(), 3);
            // 99 ticks inside the 1 s backoff window make zero extra syscalls.
            for step in 1..100u64 {
                assert_eq!(w.rearm(t0 + step * TICK_NS), WatchState::Down);
            }
            assert_eq!(RECORDED.lock().unwrap().len(), 3);
            // At t0 + WATCH_RETRY_NS, one retry runs and backs off again.
            assert_eq!(w.rearm(t0 + WATCH_RETRY_NS), WatchState::Down);
            assert_eq!(RECORDED.lock().unwrap().len(), 6);
            assert_eq!(w.rearm(t0 + WATCH_RETRY_NS + TICK_NS), WatchState::Down);
            assert_eq!(RECORDED.lock().unwrap().len(), 6);
            // Once the failure clears, the next due retry succeeds.
            FAIL_WATCH.store(false, Ordering::Release);
            assert_eq!(w.rearm(t0 + 2 * WATCH_RETRY_NS), WatchState::Rebuilt);
            assert!(w.fd().is_some());
            drop(w);
            let _ = std::fs::remove_dir_all(&base);
        }

        #[test]
        fn watch_loss_clamps_slow_deadline_and_rearm_rereads_immediately() {
            let now = 10_000_000_000u64;
            let far = now + 900_000_000;
            // Watch lost while asleep on a 1 s deadline: clamp to TICK_NS (10 ms).
            assert_eq!(adjust_deadline(far, now, false, false, false), now + TICK_NS);
            // Still slow with a live watch: keep the 1 s deadline unchanged.
            assert_eq!(adjust_deadline(far, now, true, false, false), far);
            // Watch re-armed after being down: tick immediately to reread any
            // report renamed before the new watch bound.
            assert_eq!(adjust_deadline(far, now, true, true, false), now);
            // Waking for demand always schedules WAKE_TICK_NS (2 ms).
            assert_eq!(adjust_deadline(far, now, false, true, true), now + pace::WAKE_TICK_NS);
        }

        #[test]
        fn sense_bind_is_not_offered_while_idle_and_drops_when_unproven() {
            // No V/I sense proven by self-check: never offered.
            assert!(!should_offer_sense_bind(0, true, true, true));
            // Idle (play=0, granted=0): never offered even if a fresh idle
            // report and a periodic helper poll briefly prove the wiring.
            assert!(!should_offer_sense_bind(12, true, false, false));
            assert!(!should_offer_sense_bind(12, false, false, false));
            // Active demand without a grant (e.g. an unqualified LSID
            // companion whose release gates mute it): offered while proven.
            assert!(should_offer_sense_bind(12, true, true, false));
            assert!(!should_offer_sense_bind(12, false, true, false));
            // Granted during teardown (demand already false): offered while proven.
            assert!(should_offer_sense_bind(12, true, false, true));
            assert!(!should_offer_sense_bind(12, false, false, true));
            // Active and granted: offered while proven, withdrawn immediately
            // if wiring/links/carrier fail or the session goes stale.
            assert!(should_offer_sense_bind(12, true, true, true));
            assert!(!should_offer_sense_bind(12, false, true, true));
        }

        #[test]
        fn helper_pid_watch_wakes_immediately_on_exit_and_kick() {
            use std::process::Command;
            let mut child = Command::new("/bin/sleep").arg("60").spawn().unwrap();
            let pid = child.id();
            let stat = std::fs::read_to_string(format!("/proc/{pid}/stat")).unwrap();
            let start = stat
                .rfind(')')
                .and_then(|i| stat[i + 2..].split_whitespace().nth(19))
                .and_then(|s| s.parse::<u64>().ok())
                .unwrap();
            // SAFETY: getuid has no preconditions.
            let uid = unsafe { libc::getuid() };
            let mut pbuf = String::new();
            let mut hbuf = String::new();
            let mut watch = HelperPidWatch::new();
            assert!(watch.track(pid, start, uid, &mut pbuf, &mut hbuf));
            assert!(watch.fd.is_some(), "pidfd_open should attach to live child");
            // SAFETY: plain non-blocking eventfd.
            let kick = unsafe { libc::eventfd(0, libc::EFD_NONBLOCK | libc::EFD_CLOEXEC) };
            assert!(kick >= 0);
            // Deadline expiry while child is still alive -> false.
            assert!(!watch.wait_until(now_ns() + 2_000_000, kick));
            // Kick while child is still alive -> false, wakes before far deadline.
            let one: u64 = 1;
            // SAFETY: 8-byte write to owned eventfd.
            assert_eq!(unsafe { libc::write(kick, (&one as *const u64).cast(), 8) }, 8);
            let t0 = now_ns();
            assert!(!watch.wait_until(t0 + 5_000_000_000, kick));
            assert!(now_ns() - t0 < 500_000_000);
            // Identity mismatch (wrong start time) drops pidfd and signals recheck (false).
            assert!(!watch.track(pid, start.wrapping_add(1), uid, &mut pbuf, &mut hbuf));
            assert!(watch.fd.is_none());
            // Re-attach cleanly to the live child before killing it.
            assert!(watch.track(pid, start, uid, &mut pbuf, &mut hbuf));
            assert!(watch.fd.is_some());
            // Killing the child wakes immediately with true (exited) and clears fd.
            let _ = child.kill();
            let _ = child.wait();
            let t1 = now_ns();
            assert!(watch.wait_until(t1 + 5_000_000_000, kick));
            assert!(now_ns() - t1 < 500_000_000);
            assert!(watch.fd.is_none());
            // Attempting to track an already-exited PID (ESRCH) signals recheck (false).
            assert!(!watch.track(pid, start, uid, &mut pbuf, &mut hbuf));
            assert!(watch.fd.is_none());
            // SAFETY: closing owned eventfd.
            unsafe { libc::close(kick) };
        }
    }
}
