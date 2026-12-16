//! Keep khugepaged out of the host process.
//!
//! glibc's malloc (2.43 on Fedora 44, 2.44 on Fedora 45) marks the heap and every thread
//! arena `MADV_HUGEPAGE` when transparent huge pages are in `madvise` mode.
//! khugepaged then wakes every `scan_sleep_millisecs` (10 s) and collapses
//! those ranges into PMD pages, 32 MiB on the 16K-page Apple kernels, even
//! when they are nearly empty (`max_ptes_none` is 2047 there). While it
//! copies a range, any thread that touches it waits in the kernel. The
//! PipeWire data thread that runs this plugin keeps its state and
//! PipeWire's own in that heap, so it blocked for ~12 ms on K114s,
//! overran its 10.67 ms cycle, and the speaker PCM's XRUN recovery then
//! froze the heartbeat for ~75 ms (speakerguardd#380, #415).
//!
//! [`disable_for_host`] sets `PR_SET_THP_DISABLE` on the host process once,
//! from `instantiate` (not real time). khugepaged skips the process from
//! then on, including ranges it had already registered; huge pages already
//! in place stay mapped. The cost is that the audio server's heap uses base
//! pages, which it needs no TLB reach for. A failure is not fatal: the
//! plugin protects as before.

use std::sync::OnceLock;

static DONE: OnceLock<bool> = OnceLock::new();

/// Turn transparent huge pages off for the whole host process (once).
/// Returns whether the kernel accepted it.
pub fn disable_for_host() -> bool {
    *DONE.get_or_init(|| {
        #[cfg(target_os = "linux")]
        {
            let off: libc::c_ulong = 1;
            // SAFETY: PR_SET_THP_DISABLE takes plain integers and touches
            // no memory of ours.
            unsafe {
                libc::prctl(libc::PR_SET_THP_DISABLE, off, 0 as libc::c_ulong, 0 as libc::c_ulong, 0 as libc::c_ulong)
                    == 0
            }
        }
        #[cfg(not(target_os = "linux"))]
        false
    })
}

#[cfg(all(test, target_os = "linux"))]
mod tests {
    #[test]
    fn the_host_process_is_kept_off_khugepaged() {
        assert!(super::disable_for_host());
        // SAFETY: PR_GET_THP_DISABLE takes no pointers.
        let got = unsafe { libc::prctl(libc::PR_GET_THP_DISABLE, 0, 0, 0, 0) };
        assert_eq!(got, 1, "PR_GET_THP_DISABLE after disable_for_host");
        // idempotent
        assert!(super::disable_for_host());
    }
}
