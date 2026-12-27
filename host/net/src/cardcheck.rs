//! Card admission and read-only reports. Runs on the card-owning core only.
use alloc::{format, string::String, vec::Vec};
use core::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use fatfs::{
    BlockDevice, Error,
    card::Card,
    check::{self, Quick, VolumeReport},
    layout::Layout,
};

pub static PHASE: AtomicU32 = AtomicU32::new(0);
pub static QUICK_US: AtomicU64 = AtomicU64::new(0);
pub static FULL_US: AtomicU64 = AtomicU64::new(0);
pub static BAD_RADIOS: AtomicU32 = AtomicU32::new(0);
pub fn status() -> &'static str {
    match PHASE.load(Ordering::Acquire) {
        0 => "booting",
        1 => "checking card",
        2 => "card quick check OK",
        3 => "card problem: writes disabled; see card check",
        4 => "card repaired; full check OK",
        _ => "card check OK",
    }
}
#[cfg(all(target_arch = "aarch64", target_os = "none"))]
fn now() -> u64 {
    bcm2711::micros()
}
#[cfg(not(all(target_arch = "aarch64", target_os = "none")))]
fn now() -> u64 {
    0
}
fn log(s: &str) {
    #[cfg(all(target_arch = "aarch64", target_os = "none"))]
    bcm2711::uart::print_line(format_args!("{s}"));
    #[cfg(not(all(target_arch = "aarch64", target_os = "none")))]
    let _ = s;
}
pub struct Report {
    pub quick: Quick,
    pub volumes: Vec<VolumeReport>,
    pub problems: Vec<String>,
    pub radios: Vec<String>,
}
impl Report {
    pub fn clean(&self) -> bool {
        self.problems.is_empty()
    }
    pub fn text(&self) -> String {
        let mut s = format!(
            "card: quick_us={} full_us={} last_error={}\n",
            QUICK_US.load(Ordering::Relaxed),
            FULL_US.load(Ordering::Relaxed),
            self.quick.last_error
        );
        for (i, r) in self.volumes.iter().enumerate() {
            s.push_str(&format!(
                "{}: FATs_agree={} dirty={} files={} lost={} consistent_copy={:?}\n",
                if i == 0 { "boot" } else { "data" },
                r.mirrors,
                r.dirty,
                r.copies[0].files,
                r.copies[0].lost.len(),
                r.source()
            ));
        }
        for p in &self.radios {
            s.push_str(&format!("{p}\n"));
        }
        for p in &self.problems {
            s.push_str(&format!("card problem: {p}\n"));
        }
        s
    }
}
#[allow(clippy::drop_non_drop)] // `drop` ends the borrow where a reader expects it to end.
pub fn inspect<D: BlockDevice>(d: &mut D, force: bool) -> Result<Report, Error> {
    PHASE.store(1, Ordering::Release);
    let l = Layout::read(d)?;
    let t = now();
    let mut quick = check::quick(d, l)?;
    let mut bank =
        zboot_slots::fixed::Bank::open(check::ReadOnly(&mut *d)).map_err(|_| Error::Corrupt)?;
    quick.problems.extend(bank.check_images());
    drop(bank);
    QUICK_US.store(now().saturating_sub(t), Ordering::Relaxed);
    let mut problems = quick.problems.clone();
    let mut volumes = Vec::new();
    if force || !quick.clean() {
        let t = now();
        for f in &quick.files {
            if check::extent_crc(d, f.spare, f.len)? != f.crc {
                problems.push(format!("boot spare CRC: {}", f.name));
            }
        }
        for (label, e) in [("boot", l.boot), ("data", l.data)] {
            let r = check::full(d, e)?;
            for (copy, s) in r.copies.iter().enumerate() {
                for p in &s.problems {
                    problems.push(format!("{label} FAT {copy}: {p}"));
                }
                if !s.lost.is_empty() {
                    problems.push(format!(
                        "{label} FAT {copy}: {} lost clusters",
                        s.lost.len()
                    ));
                }
            }
            volumes.push(r);
        }
        FULL_US.store(now().saturating_sub(t), Ordering::Relaxed);
    }
    let mut radios = Vec::new();
    if !volumes.is_empty() && volumes[1].mirrors && volumes[1].copies[0].consistent() {
        let mut f = fatfs::fat::Fat::mount(fatfs::Part {
            dev: &mut *d,
            first: l.data.first,
            count: l.data.count,
        })?;
        let mut bad = 0;
        for (i, r) in input::tiles::RADIOS.iter().enumerate() {
            let path = format!("radios/{}.img", r.name);
            match f.stat(&path) {
                Ok(_) => {
                    if !check::verify_image(&mut f, &path)? {
                        bad |= 1 << i;
                        radios.push(format!(
                            "radio {}: unusable (CRC bad or missing); re-upload this radio",
                            r.name
                        ));
                    }
                }
                Err(Error::NotFound) => {}
                Err(e) => return Err(e),
            }
        }
        BAD_RADIOS.store(bad, Ordering::Release);
    }
    let report = Report {
        quick,
        radios,
        volumes,
        problems,
    };
    PHASE.store(if report.clean() { 2 } else { 3 }, Ordering::Release);
    Ok(report)
}
fn banks_ok(r: &Report) -> bool {
    if r.problems.iter().any(|p| p.starts_with("boot spare CRC:")) {
        return false;
    }
    !r.quick.problems.iter().any(|p| p.contains("picker"))
}
fn just_intent(r: &Report) -> bool {
    r.problems
        .iter()
        .all(|s| s == "last card write failed or was interrupted")
}
/// Read-only scan precedes replay and repair. Neither can clear a live latch.
pub fn open<D: BlockDevice>(mut d: D, writable: bool) -> Result<Card<D>, Error> {
    // Legacy cards remain readable, with no automatic migration or repair.
    let l = match Layout::read(&mut d) {
        Ok(l) => l,
        Err(Error::Unsupported) => {
            PHASE.store(3, Ordering::Release);
            return Card::read_only(d);
        }
        Err(e) => {
            PHASE.store(3, Ordering::Release);
            return Err(e);
        }
    };
    let mut r = match inspect(&mut d, false) {
        Ok(r) => r,
        Err(e) => {
            PHASE.store(3, Ordering::Release);
            log(e.describe());
            return Err(e);
        }
    };
    log(&r.text());
    let quick_us = QUICK_US.load(Ordering::Relaxed);
    let mut repaired = false;
    let mut failed = false;
    if writable && !r.clean() && banks_ok(&r) {
        if fatfs::card::journal_pending(&mut d, l)? {
            // An existing transaction has checksummed original sectors. Its
            // complete undo set is preflighted by Card before any replay.
            let boot_ok = r
                .volumes
                .first()
                .is_some_and(|v| v.mirrors && !v.dirty && v.copies[0].consistent());
            if boot_ok
                && r.quick.problems.iter().all(|p| {
                    p == "last card write failed or was interrupted" || p.starts_with("data:")
                })
                && r.quick.bad_files.is_empty()
                && !r.quick.files.is_empty()
                && check::manifest(&mut d, l).is_ok_and(|(_, bad)| !bad)
            {
                d = Card::open(d)?.into_device();
                r = inspect(&mut d, true)?;
                repaired = true;
            }
        }
        match check::repair(&mut d, l, &r.quick, &r.volumes) {
            Ok(changed) => {
                repaired |= changed;
                if changed {
                    r = inspect(&mut d, true)?;
                }
                if just_intent(&r) {
                    check::acknowledge(&mut d)?;
                    r.quick.last_error = false;
                    r.quick.problems.clear();
                    r.problems.clear();
                }
            }
            Err(Error::ReadOnly | Error::Dirty) => {}
            Err(e) => {
                log(e.describe());
                failed = true;
            }
        }
    }
    QUICK_US.store(quick_us, Ordering::Relaxed);
    let mut c = if writable && r.clean() && !failed {
        Card::open(d)?
    } else {
        Card::read_only(d)?
    };
    if !r.clean() || failed {
        c.poison();
        c.mark_checked_after_error();
        PHASE.store(3, Ordering::Release);
    } else {
        PHASE.store(if repaired { 4 } else { 2 }, Ordering::Release);
    }
    log(&r.text());
    log(status());
    Ok(c)
}
pub fn command<D: BlockDevice>(mut d: D) -> String {
    match inspect(&mut d, true) {
        Ok(mut r) => {
            let mut repaired = false;
            if !r.clean() && banks_ok(&r)
                && let Ok(changed) = d.repair_card() {
                repaired = changed;
                match inspect(&mut d, true) {
                    Ok(after) => r = after,
                    Err(e) => {
                        d.poison();
                        PHASE.store(3, Ordering::Release);
                        return format!("err card problem: {}\n", e.describe());
                    }
                }
            }
            if d.write_locked() {
                r.problems
                    .push("write latch remains set until reboot".into());
            }
            if !r.clean() {
                d.poison();
                PHASE.store(3, Ordering::Release);
            } else if repaired {
                PHASE.store(4, Ordering::Release);
            } else {
                PHASE.store(5, Ordering::Release);
            }
            let text = r.text();
            log(&text);
            format!("ok {}\n{text}", status())
        }
        Err(e) => {
            d.poison();
            PHASE.store(3, Ordering::Release);
            format!("err card problem: {}\n", e.describe())
        }
    }
}

pub fn clear_radio(name: &str) {
    if let Some(i) = input::tiles::RADIOS.iter().position(|r| r.name == name) {
        BAD_RADIOS.fetch_and(!(1 << i), Ordering::Release);
    }
}
