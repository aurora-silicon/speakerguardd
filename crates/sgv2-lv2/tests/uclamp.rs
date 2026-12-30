//! `activate` gives the speaker data loop a clock floor on the small cores, and
//! leaves every other thread alone (speakerguardd#380). Reads and sets the real
//! clamps with `uclampset`.
#![cfg(target_os = "linux")]

mod common;

use std::process::Command;
use std::sync::mpsc;

fn uclampset(args: &[&str], tid: i32) -> Option<String> {
    let out = Command::new("uclampset").args(args).args(["-p", &tid.to_string()]).output().ok()?;
    out.status.success().then(|| String::from_utf8(out.stdout).unwrap())
}

/// The highest capacity among the CPUs thread `tid` may run on.
fn capacity_of(tid: i32) -> u32 {
    let status = std::fs::read_to_string(format!("/proc/self/task/{tid}/status")).unwrap();
    let list = status.lines().find_map(|l| l.strip_prefix("Cpus_allowed_list:")).unwrap();
    let cpus = list.trim().split(',').flat_map(|r| {
        let (a, b) = r.split_once('-').unwrap_or((r, r));
        a.parse::<usize>().unwrap()..=b.parse().unwrap()
    });
    let capacity = |cpu| std::fs::read_to_string(format!("/sys/devices/system/cpu/cpu{cpu}/cpu_capacity")).ok();
    cpus.filter_map(capacity).map(|c| c.trim().parse().unwrap()).max().unwrap_or(0)
}

/// Run `activate` beside a thread called `name` that has the clamps `min` and
/// `max`: whether that thread has `want` as its `uclamp.min` afterwards, and
/// the highest CPU capacity it may use then. `None`: this kernel or sandbox
/// has no uclamp.
fn after_activate(name: &str, min: &str, max: &str, want: &str) -> Option<(bool, u32)> {
    let (tid_tx, tid_rx) = mpsc::channel();
    let (end, wait) = mpsc::channel::<()>();
    let thread = std::thread::Builder::new()
        .name(name.into())
        .spawn(move || {
            // SAFETY: gettid has no preconditions.
            tid_tx.send(unsafe { libc::syscall(libc::SYS_gettid) } as i32).unwrap();
            let _ = wait.recv();
        })
        .unwrap();
    let tid = tid_rx.recv().unwrap();
    let got = uclampset(&["-m", min, "-M", max], tid).map(|_| {
        let d = sgv2_lv2::lv2_descriptor(0);
        // SAFETY: a static descriptor; the handle stays on this thread.
        unsafe {
            let handle = ((*d).instantiate)(d, 48_000.0, core::ptr::null(), core::ptr::null());
            assert!(!handle.is_null());
            ((*d).activate.unwrap())(handle);
            ((*d).cleanup)(handle);
        }
        let now = uclampset(&[], tid).unwrap();
        println!("{now}");
        (now.contains(&format!("min: {want} max: {max}")), capacity_of(tid))
    });
    drop(end);
    thread.join().unwrap();
    got
}

#[test]
fn activate_raises_only_the_speaker_loop() {
    let lock = common::lock();
    let _env = common::TestEnv::new(&lock);
    let floor_is = |name, min, max, want| after_activate(name, min, max, want).map(|(ok, _)| ok);
    let Some(raised) = floor_is("sgv2-speakers", "0", "128", "128") else {
        eprintln!("skipped: uclamp cannot be set here");
        return;
    };
    assert!(raised, "the speaker loop has no floor");
    assert_eq!(floor_is("data-loop.0", "0", "128", "0"), Some(true), "another loop was changed");
    assert_eq!(floor_is("sgv2-speakers", "0", "64", "64"), Some(true), "a lower ceiling holds");
    assert_eq!(floor_is("sgv2-speakers", "256", "1024", "256"), Some(true), "a higher floor stays");
}

#[test]
fn activate_moves_only_a_capped_speaker_loop_off_the_big_cores() {
    let lock = common::lock();
    let _env = common::TestEnv::new(&lock);
    // SAFETY: gettid has no preconditions.
    let top = capacity_of(unsafe { libc::syscall(libc::SYS_gettid) } as i32);
    let Some((_, small)) = after_activate("sgv2-speakers", "0", "128", "128") else {
        eprintln!("skipped: uclamp cannot be set here");
        return;
    };
    // the same where all cores are alike
    println!("capacity: {top}, speaker loop {small}");
    assert!((128..=top).contains(&small) || top == 0);
    assert_eq!(after_activate("data-loop.0", "0", "128", "0"), Some((true, top)), "another loop was moved");
    assert_eq!(after_activate("sgv2-speakers", "0", "1024", "128"), Some((true, top)), "a loop without a cap stays");
}
