//! Give the speaker data loop a small CPU clock floor.
//!
//! PipeWire's threads run with `uclamp.min = 0`, so the governor may leave a
//! cluster at its lowest clock while `sgv2-speakers` works. On a K114s a
//! period took half of its 10.67 ms there, and a heavier one overran it and
//! the speaker PCM hit an XRUN (speakerguardd#380).

/// The data loop that runs the speaker graph (`packaging/session/gen.py`).
const LOOP: &str = "sgv2-speakers";
/// The value measured on K114s, and `asahi-audio`'s `uclamp.max` for PipeWire.
const FLOOR: u32 = 128;

/// Raise `uclamp.min` of the speaker loop to [`FLOOR`]. Not real time. The
/// kernel counts it only while the thread is runnable, so an idle loop needs
/// no undo. Any failure leaves the thread as it was.
pub fn raise_speaker_loop() {
    for task in std::fs::read_dir("/proc/self/task").into_iter().flatten().flatten() {
        let name = std::fs::read_to_string(task.path().join("comm")).unwrap_or_default();
        if let (LOOP, Some(tid)) = (name.trim_end(), task.file_name().to_str().and_then(|t| t.parse().ok())) {
            raise(tid);
        }
    }
}

fn raise(tid: libc::pid_t) {
    /// The kernel's `struct sched_attr`.
    #[repr(C)]
    #[derive(Default)]
    struct SchedAttr {
        size: u32,
        policy: u32,
        flags: u64,
        nice: i32,
        priority: u32,
        deadline: [u64; 3],
        util_min: u32,
        util_max: u32,
    }
    const SIZE: u32 = core::mem::size_of::<SchedAttr>() as u32;
    let mut now = SchedAttr::default();
    // SAFETY: `now` is writable and SIZE bytes long.
    let got = unsafe { libc::syscall(libc::SYS_sched_getattr, tid, &mut now, SIZE, 0) } == 0;
    // never above the thread's own ceiling, never lower than it already is
    let floor = FLOOR.min(now.util_max);
    if got && now.util_min < floor {
        // KEEP_POLICY | KEEP_PARAMS | UTIL_CLAMP_MIN: change nothing else
        let set = SchedAttr { size: SIZE, flags: 0x08 | 0x10 | 0x20, util_min: floor, ..Default::default() };
        // SAFETY: `set` is initialised and SIZE bytes long.
        unsafe { libc::syscall(libc::SYS_sched_setattr, tid, &set, 0) };
    }
}
