//! Keep a real-time thread off the big cores.
//!
//! The scheduler leaves a real-time thread on the core where it last ran.
//! Unlike a normal thread it is not placed by energy, so one that wakes a
//! hundred times a second keeps a whole big cluster out of its deep idle state
//! for as long as chance put it there.

use std::path::Path;

/// Restrict thread `tid` (0: the caller) to the efficiency cores of a
/// heterogeneous SoC (e.g. Apple Silicon) that have a capacity of `at_least`.
/// Not real time. Cores the thread was not allowed on stay excluded. It is
/// left as it was on a homogeneous machine and on any failure.
pub fn prefer_efficiency_cores(tid: libc::pid_t, at_least: u32) {
    // SAFETY: `cpu_set_t` is plain old data; `sched_getaffinity` writes it.
    let mut current: libc::cpu_set_t = unsafe { core::mem::zeroed() };
    let set_size = core::mem::size_of::<libc::cpu_set_t>();
    // SAFETY: valid pointer and size for the thread's affinity mask.
    if unsafe { libc::sched_getaffinity(tid, set_size, &mut current) } != 0 {
        return;
    }
    let max_cpus = (libc::CPU_SETSIZE as usize).min(set_size * 8);
    // SAFETY: `cpu < CPU_SETSIZE` and `current` was initialised above.
    let allowed: Vec<usize> = (0..max_cpus).filter(|&cpu| unsafe { libc::CPU_ISSET(cpu, &current) }).collect();
    let Some(cpus) = select(&capacities(Path::new("/sys/devices/system/cpu")), &allowed, at_least) else {
        return;
    };
    // SAFETY: zero-initialised `cpu_set_t` filled with validated CPU indices.
    let mut next: libc::cpu_set_t = unsafe { core::mem::zeroed() };
    for cpu in cpus {
        // SAFETY: `cpu` is one of `allowed`, so it is below CPU_SETSIZE.
        unsafe { libc::CPU_SET(cpu, &mut next) };
    }
    // SAFETY: setting the thread's affinity to a subset of its current mask.
    unsafe { libc::sched_setaffinity(tid, set_size, &next) };
}

/// The CPUs of `allowed` whose capacity is below the machine's highest and not
/// below `at_least`. `None` on homogeneous systems, when capacity data is
/// missing, or when fewer than two are left, so that real-time threads never
/// serialize onto a single core. Choosing again from the result changes nothing.
fn select(capacities: &[(usize, u32)], allowed: &[usize], at_least: u32) -> Option<Vec<usize>> {
    let max = capacities.iter().map(|&(_, cap)| cap).max()?;
    let fits = |&(cpu, cap): &(usize, u32)| cap > 0 && cap < max && cap >= at_least && allowed.contains(&cpu);
    let mut cpus: Vec<usize> = capacities.iter().filter(|c| fits(c)).map(|&(cpu, _)| cpu).collect();
    cpus.sort_unstable();
    cpus.dedup();
    (cpus.len() >= 2).then_some(cpus)
}

/// `(cpu_id, cpu_capacity)` pairs from `cpu_root` (`/sys/devices/system/cpu`).
fn capacities(cpu_root: &Path) -> Vec<(usize, u32)> {
    let Ok(entries) = std::fs::read_dir(cpu_root) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for entry in entries.flatten() {
        let name = entry.file_name();
        let Some(name) = name.to_str() else { continue };
        let Some(id_str) = name.strip_prefix("cpu") else { continue };
        let Ok(cpu) = id_str.parse::<usize>() else { continue };
        let cap_path = entry.path().join("cpu_capacity");
        let Ok(text) = std::fs::read_to_string(cap_path) else { continue };
        if let Ok(cap) = text.trim().parse::<u32>() {
            out.push((cpu, cap));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn select_picks_e_cores_only_on_heterogeneous_topologies() {
        // M4 Max-like 14-core layout: 4 E-cores (1..4 @ 383), 10 P-cores (@ 1024).
        let m4max: Vec<(usize, u32)> = (0..14).map(|c| (c, if (1..=4).contains(&c) { 383 } else { 1024 })).collect();
        let all: Vec<usize> = (0..14).collect();
        assert_eq!(select(&m4max, &all, 0), Some(vec![1, 2, 3, 4]));

        // Respects operator affinity subset; refuses to pin to a single E-core.
        assert_eq!(select(&m4max, &[0, 2, 4, 9], 0), Some(vec![2, 4]));
        assert_eq!(select(&m4max, &[0, 2, 9], 0), None);

        // Homogeneous CPU topology (all equal capacity) -> no-op.
        let homog: Vec<(usize, u32)> = (0..8).map(|c| (c, 1024)).collect();
        assert_eq!(select(&homog, &(0..8).collect::<Vec<_>>(), 0), None);

        // Empty / zero capacities -> no-op.
        assert_eq!(select(&[], &all, 0), None);
        assert_eq!(select(&[(0, 0), (1, 0), (2, 1024)], &all, 0), None);
    }

    #[test]
    fn capacities_parse_the_sysfs_layout() {
        let base = std::env::temp_dir().join(format!("sgv2-cpucap-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&base);
        for (name, cap) in
            [("cpu0", Some("1024\n")), ("cpu1", Some("383\n")), ("cpu2", Some("383\n")), ("cpufreq", None)]
        {
            let d = base.join(name);
            std::fs::create_dir_all(&d).unwrap();
            if let Some(val) = cap {
                std::fs::write(d.join("cpu_capacity"), val).unwrap();
            }
        }
        let mut caps = capacities(&base);
        caps.sort_unstable();
        assert_eq!(caps, vec![(0, 1024), (1, 383), (2, 383)]);
        let _ = std::fs::remove_dir_all(&base);
    }

    #[test]
    fn select_leaves_a_thread_that_may_ask_for_more_than_the_small_cores_give() {
        // J815: 6 cores @ 445, 4 @ 1024
        let j815: Vec<(usize, u32)> = (0..10).map(|c| (c, if (1..=6).contains(&c) { 445 } else { 1024 })).collect();
        let all: Vec<usize> = (0..10).collect();
        let small = vec![1, 2, 3, 4, 5, 6];
        // PipeWire's threads under asahi-audio's uclamp.max
        assert_eq!(select(&j815, &all, 128), Some(small.clone()));
        assert_eq!(select(&j815, &all, 445), Some(small.clone()));
        // no clamp
        assert_eq!(select(&j815, &all, 1024), None);
        // chosen again at the next activation: the same cores
        assert_eq!(select(&j815, &small, 128), Some(small));
        // three kinds of cores: the middle ones stay
        let three = [(0, 300), (1, 300), (2, 700), (3, 700), (4, 1024)];
        assert_eq!(select(&three, &[0, 1, 2, 3, 4], 0), Some(vec![0, 1, 2, 3]));
        assert_eq!(select(&three, &[0, 1, 2, 3], 0), Some(vec![0, 1, 2, 3]));
        assert_eq!(select(&three, &[0, 1, 2, 3, 4], 512), Some(vec![2, 3]));
    }
}
