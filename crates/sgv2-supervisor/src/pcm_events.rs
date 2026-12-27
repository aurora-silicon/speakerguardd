//! When the speaker PCM starts and stops, told by the kernel.
//!
//! `/proc/asound` shows the PCM's state and owner but cannot be waited on, so
//! seeing a stop at once took a read every millisecond for as long as a
//! stream played. ALSA gives every PCM substream a slave timer
//! (`/dev/snd/timer`, class PCM) that queues an event when the stream starts,
//! stops (an underrun included), pauses, suspends or continues. Waiting on it
//! costs nothing while the stream just plays, and needs neither the PCM nor
//! its owner's help.
//!
//! An event only says when to look: the state and the owner still come from
//! `/proc`, and a slower timed read stays behind the events. Without the
//! timer (`CONFIG_SND_PCM_TIMER=n`, or a card that went away) the caller goes
//! back to the fast poll.

use std::fs::{File, OpenOptions};
use std::io::{Error, ErrorKind, Read, Result};
use std::os::fd::AsRawFd;
use std::os::unix::fs::OpenOptionsExt;

/// `SNDRV_TIMER_CLASS_PCM`
const CLASS_PCM: i32 = 3;
/// `SNDRV_TIMER_PSFLG_AUTO`: keep running after an event.
const FLAG_AUTO: u32 = 1;
/// The smallest queue the kernel takes.
const QUEUE: u32 = 32;
/// `SNDRV_TIMER_EVENT_{MSTART,MSTOP,MCONTINUE,MPAUSE,MSUSPEND,MRESUME}`: what
/// happens to the stream. The timer's own ticks (one a period) stay off.
const EVENTS: [u32; 6] = [12, 13, 14, 15, 17, 18];

/// `struct snd_timer_select`
#[repr(C)]
struct Select {
    dev_class: i32,
    dev_sclass: i32,
    card: i32,
    device: i32,
    subdevice: i32,
    reserved: [u8; 32],
}

/// `struct snd_timer_params`
#[repr(C)]
struct Params {
    flags: u32,
    ticks: u32,
    queue_size: u32,
    reserved0: u32,
    filter: u32,
    reserved: [u8; 60],
}

const fn ioc(dir: u64, nr: u64, size: usize) -> u64 {
    (dir << 30) | ((size as u64) << 16) | (0x54 << 8) | nr
}
const W: u64 = 1;
const TIMER_TREAD64: u64 = ioc(W, 0xa4, core::mem::size_of::<i32>());
const TIMER_SELECT: u64 = ioc(W, 0x10, core::mem::size_of::<Select>());
const TIMER_PARAMS: u64 = ioc(W, 0x12, core::mem::size_of::<Params>());
const TIMER_START: u64 = ioc(0, 0xa0, 0);

/// The timer's subdevice number for a playback substream.
const fn playback_subdevice(substream: u32) -> i32 {
    // SNDRV_PCM_STREAM_PLAYBACK is 0
    (substream << 1) as i32
}

fn check(r: i32) -> Result<()> {
    if r < 0 {
        Err(Error::last_os_error())
    } else {
        Ok(())
    }
}

/// What ended a wait.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Woke {
    Deadline,
    /// The caller's own eventfd.
    Kick,
    /// The stream started or stopped since the last wait.
    Stream,
}

/// The start and stop events of one PCM's playback substreams.
pub struct PcmEvents {
    timers: Vec<File>,
    /// The caller's eventfd, then the timers, in order.
    pfds: Vec<libc::pollfd>,
}

impl PcmEvents {
    /// Listen to the first `substreams` playback substreams of a PCM. It
    /// need not be open, and may close and open again meanwhile.
    pub fn open(card: u32, device: u32, substreams: u32) -> Result<Self> {
        let timers = (0..substreams).map(|s| Self::open_one(card, device, s)).collect::<Result<_>>()?;
        Ok(Self::new(timers))
    }

    fn new(timers: Vec<File>) -> Self {
        let fds = std::iter::once(-1).chain(timers.iter().map(|t| t.as_raw_fd()));
        let pfds = fds.map(|fd| libc::pollfd { fd, events: libc::POLLIN, revents: 0 }).collect();
        PcmEvents { timers, pfds }
    }

    fn open_one(card: u32, device: u32, substream: u32) -> Result<File> {
        let timer =
            OpenOptions::new().read(true).custom_flags(libc::O_NONBLOCK | libc::O_CLOEXEC).open("/dev/snd/timer")?;
        let on = 1i32;
        let select = Select {
            dev_class: CLASS_PCM,
            dev_sclass: 0,
            card: card as i32,
            device: device as i32,
            subdevice: playback_subdevice(substream),
            reserved: [0; 32],
        };
        let params = Params {
            flags: FLAG_AUTO,
            ticks: 1,
            queue_size: QUEUE,
            reserved0: 0,
            filter: EVENTS.iter().fold(0, |f, e| f | 1 << e),
            reserved: [0; 60],
        };
        let fd = timer.as_raw_fd();
        // SAFETY: an open timer fd and a live i32, only read by the kernel.
        check(unsafe { libc::ioctl(fd, TIMER_TREAD64 as _, &on as *const i32) })?;
        // SAFETY: as above, with a live, correctly sized Select.
        check(unsafe { libc::ioctl(fd, TIMER_SELECT as _, &select as *const Select) })?;
        // SAFETY: as above, with a live, correctly sized Params.
        check(unsafe { libc::ioctl(fd, TIMER_PARAMS as _, &params as *const Params) })?;
        // Only a started timer gets events.
        // SAFETY: the request takes no argument.
        check(unsafe { libc::ioctl(fd, TIMER_START as _) })?;
        Ok(timer)
    }

    /// Sleep for `timeout_ns`, or until the stream starts or stops or `kick`
    /// (a non-blocking eventfd) is written. An event queued since the last
    /// wait ends this one at once, so none is lost to the reading in between.
    /// An error means the timers tell nothing any more (the card is gone).
    pub fn wait(&mut self, timeout_ns: u64, kick: i32) -> Result<Woke> {
        self.pfds[0].fd = kick;
        let ts =
            libc::timespec { tv_sec: (timeout_ns / 1_000_000_000) as _, tv_nsec: (timeout_ns % 1_000_000_000) as _ };
        // SAFETY: live pollfds, their count and a valid timeout.
        let r = unsafe { libc::ppoll(self.pfds.as_mut_ptr(), self.pfds.len() as libc::nfds_t, &ts, core::ptr::null()) };
        if r < 0 {
            let e = Error::last_os_error();
            // a signal: as good as a deadline, the caller reads and waits again
            return if e.kind() == ErrorKind::Interrupted { Ok(Woke::Deadline) } else { Err(e) };
        }
        let mut woke = Woke::Deadline;
        if self.pfds[0].revents != 0 {
            let mut count = [0u8; 8];
            // SAFETY: an eventfd's 8-byte counter into a live buffer.
            check(unsafe { libc::read(kick, count.as_mut_ptr().cast(), count.len()) } as i32)?;
            woke = Woke::Kick;
        }
        for (timer, p) in self.timers.iter_mut().zip(&self.pfds[1..]) {
            // A timer whose card went away polls as an error for good, but a
            // non-blocking read of its empty queue still says `EAGAIN`.
            if p.revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL) != 0 {
                return Err(Error::from_raw_os_error(libc::ENODEV));
            }
            if p.revents != 0 {
                drain(timer)?;
                woke = Woke::Stream;
            }
        }
        Ok(woke)
    }
}

/// Take every queued event.
fn drain(timer: &mut File) -> Result<()> {
    // whole events only: `struct snd_timer_tread64` is 32 bytes
    let mut buf = [0u8; 32 * QUEUE as usize];
    loop {
        match timer.read(&mut buf) {
            Ok(0) => return Err(ErrorKind::UnexpectedEof.into()),
            Ok(_) => {}
            Err(e) if e.kind() == ErrorKind::WouldBlock => return Ok(()),
            Err(e) if e.kind() == ErrorKind::Interrupted => {}
            Err(e) => return Err(e),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;
    use std::net::UdpSocket;
    use std::os::fd::OwnedFd;
    use std::os::unix::net::UnixStream;

    const MS: u64 = 1_000_000;

    #[test]
    fn ioctl_numbers_match_the_kernel_uapi() {
        // include/uapi/sound/asound.h
        assert_eq!(core::mem::size_of::<Select>(), 52);
        assert_eq!(core::mem::size_of::<Params>(), 80);
        assert_eq!(TIMER_TREAD64, 0x4004_54a4);
        assert_eq!(TIMER_SELECT, 0x4034_5410);
        assert_eq!(TIMER_PARAMS, 0x4050_5412);
        assert_eq!(TIMER_START, 0x54a0);
        assert_eq!([playback_subdevice(0), playback_subdevice(3)], [0, 6]);
    }

    /// Two "timers" whose events the test writes, and a kick.
    fn fake() -> (PcmEvents, Vec<UnixStream>, i32) {
        let (mut timers, mut ends) = (Vec::new(), Vec::new());
        for _ in 0..2 {
            let (a, b) = UnixStream::pair().unwrap();
            a.set_nonblocking(true).unwrap();
            timers.push(File::from(OwnedFd::from(a)));
            ends.push(b);
        }
        // SAFETY: a plain eventfd.
        let kick = unsafe { libc::eventfd(0, libc::EFD_NONBLOCK | libc::EFD_CLOEXEC) };
        assert!(kick >= 0);
        (PcmEvents::new(timers), ends, kick)
    }

    #[test]
    fn an_event_of_any_substream_ends_the_wait_once() {
        let (mut ev, mut ends, kick) = fake();
        assert_eq!(ev.wait(MS, kick).unwrap(), Woke::Deadline);
        // two events queued between waits: seen by the next, and only by it
        ends[1].write_all(&[0; 64]).unwrap();
        assert_eq!(ev.wait(60_000 * MS, kick).unwrap(), Woke::Stream);
        assert_eq!(ev.wait(MS, kick).unwrap(), Woke::Deadline);
        let one = 1u64;
        // SAFETY: an 8-byte write to a live eventfd.
        assert_eq!(unsafe { libc::write(kick, (&one as *const u64).cast(), 8) }, 8);
        assert_eq!(ev.wait(60_000 * MS, kick).unwrap(), Woke::Kick);
        assert_eq!(ev.wait(MS, kick).unwrap(), Woke::Deadline);
    }

    #[test]
    fn a_lost_timer_is_an_error_not_a_busy_loop() {
        let (mut ev, mut ends, kick) = fake();
        drop(ends.remove(0));
        assert!(ev.wait(60_000 * MS, kick).is_err());
    }

    /// What a timer does once its card is gone: every poll reports an error,
    /// every read says `EAGAIN`. A UDP socket with a refused packet in its
    /// error queue behaves the same.
    #[test]
    fn a_timer_that_only_polls_as_an_error_is_lost() {
        let sock = UdpSocket::bind("127.0.0.1:0").unwrap();
        let closed = UdpSocket::bind("127.0.0.1:0").unwrap().local_addr().unwrap();
        let on = 1i32;
        // SAFETY: a live socket and a live i32 of the size given.
        let r = unsafe {
            libc::setsockopt(sock.as_raw_fd(), libc::IPPROTO_IP, libc::IP_RECVERR, (&on as *const i32).cast(), 4)
        };
        assert_eq!(r, 0);
        sock.set_nonblocking(true).unwrap();
        sock.connect(closed).unwrap();
        sock.send(&[0]).unwrap();
        // the pending error would end the first read
        assert!(sock.take_error().unwrap().is_some());
        let mut timer = File::from(OwnedFd::from(sock));
        assert_eq!(timer.read(&mut [0; 32]).unwrap_err().kind(), ErrorKind::WouldBlock);

        // SAFETY: a plain eventfd.
        let kick = unsafe { libc::eventfd(0, libc::EFD_NONBLOCK | libc::EFD_CLOEXEC) };
        assert!(kick >= 0);
        let mut ev = PcmEvents::new(vec![timer]);
        assert_eq!(ev.wait(60_000 * MS, kick).unwrap_err().raw_os_error(), Some(libc::ENODEV));
    }

    #[test]
    fn a_pcm_that_does_not_exist_has_no_events() {
        assert!(PcmEvents::open(4000, 0, 1).is_err());
    }
}
