//! Picker installs and health confirmation. Safe cards use fixed banks:
//! immutable FAT allocation, writes confined to the inactive bank followed by
//! one checksummed marker, and no copy of current over distinct rollback.
//! Legacy protocol support remains for host regressions/read-only inspection;
//! the physical Card guard refuses every legacy card write. See
//! notes/pi4-write-safety.md for network/USB boot and offline migration.

use alloc::vec::Vec;
use fatfs::BlockDevice;
use zboot_slots::slots::{self, Installed, Sd, State};
use zboot_slots::{Handoff, Source};

/// How long the radio's main image must have run before a trial
/// confirms: past the IC-9700's slowest start-up stretch (its bit-banged
/// EEPROM read ends about 5.4 s into the main image on the Pi 400) with
/// room, and long enough that an image which faults soon after start
/// never gets to confirm.
pub const CONFIRM_AFTER_S: u64 = 20;
/// How long after the network core starts a trial may take to become
/// healthy before hv resets so that zboot rolls it back. DHCP took 10 s
/// on board 1; the main image starts within a second on the IC-7300 and
/// a few on the others; 180 s is several times either.
pub const GIVE_UP_S: u64 = 180;
/// Core 0's housekeeping tick is 10 Hz; two seconds without one is a core
/// that has stopped (or a run that has finished: hv's `hold` does not
/// tick, and a finished run is not a healthy one to keep).
pub const TICK_STALE_US: u64 = 2_000_000;

/// Install `program` (a whole board image, CRC already checked) to the
/// card as zboot's next trial. On success the card holds it, read back.
pub fn install<D: BlockDevice>(mut dev: D, program: &[u8]) -> Result<Installed, &'static str> {
    // This service also restores the sibling kernel over the network.
    // Recognisable hv images must be v2; unrelated kernels retain zboot's
    // opaque framing contract. Old standalone hv starts with MRS MPIDR.
    if program.get(8..16) == Some(cardstore::image::MAGIC)
        || program.starts_with(&[0xa0, 0x00, 0x38, 0xd5])
        || matches!(program.get(0x100000..0x100004), Some(b"IHVF" | b"IHVZ"))
    {
        cardstore::image::validate(program, cardstore::image::FLASH)?;
    }
    match fatfs::layout::Layout::read(&mut dev) {
        Ok(_) => {
            return if zboot_slots::policy::current()
                .is_some_and(|p| p.medium == zboot_slots::policy::USB)
            {
                {
                    let installed =
                        zboot_slots::fixed::Bank::open(dev)?.install_external(program)?;
                    #[cfg(all(target_arch = "aarch64", target_os = "none", feature = "pi400"))]
                    if installed.changed {
                        let at = bcm2711::memmap::INSTALL_STAGING.start;
                        let m = cardstore::handoff::Mailbox {
                            image: at as u64,
                            len: program.len() as u32,
                            crc: installed.image.crc,
                        };
                        m.check()?;
                        let source = program.as_ptr() as usize;
                        if source != at
                            && source < at + program.len()
                            && at < source + program.len()
                        {
                            return Err(
                                "USB trial staging overlaps its source; reboot restores confirmed picker",
                            );
                        }
                        unsafe {
                            if source != at {
                                core::ptr::copy_nonoverlapping(
                                    program.as_ptr(),
                                    at as *mut u8,
                                    program.len(),
                                );
                            }
                            core::ptr::copy_nonoverlapping(
                                m.encode().as_ptr(),
                                cardstore::handoff::MAILBOX as *mut u8,
                                cardstore::handoff::MAILBOX_LEN,
                            );
                        }
                        hv_core::arch::dc_civac_range(at as u64, program.len() as u64);
                        hv_core::arch::dc_civac_range(
                            cardstore::handoff::MAILBOX as u64,
                            cardstore::handoff::MAILBOX_LEN as u64,
                        );
                    }
                    Ok(installed)
                }
            } else {
                zboot_slots::fixed::Bank::open(dev)?.install(program)
            };
        }
        Err(fatfs::Error::Unsupported) => {}
        Err(e) => {
            dev.poison();
            return Err(e.describe());
        }
    }
    let frame = slots::frame(program)?;
    Sd::open(dev)?.install(&frame)
}

/// Clear the trial zboot recorded as `sequence`. Ok(false): no such trial
/// (already confirmed, or a newer install since).
pub fn confirm<D: BlockDevice>(mut dev: D, sequence: u64) -> Result<bool, &'static str> {
    match fatfs::layout::Layout::read(&mut dev) {
        Ok(_) => return zboot_slots::fixed::Bank::open(dev)?.confirm(sequence),
        Err(fatfs::Error::Unsupported) => {}
        Err(e) => {
            dev.poison();
            return Err(e.describe());
        }
    }
    Sd::open(dev)?.confirm(sequence)
}

/// The card's install state, as zboot will read it at the next boot;
/// None for a card that has never had an install.
pub fn state<D: BlockDevice>(mut dev: D) -> Result<Option<State>, &'static str> {
    match fatfs::layout::Layout::read(&mut dev) {
        Ok(_) => {
            return Ok(Some(
                zboot_slots::fixed::Bank::open(dev)?.state()?.state.status(),
            ));
        }
        Err(fatfs::Error::Unsupported) => {}
        Err(e) => {
            dev.poison();
            return Err(e.describe());
        }
    }
    Ok(Sd::open(dev)?.state()?.map(|s| s.state))
}

/// One whole file from the boot partition's root (at most a frame of the
/// longest program, slots.rs's limit).
pub fn file<D: BlockDevice>(dev: D, name: &str) -> Result<Vec<u8>, &'static str> {
    // Wi-Fi credentials are managed only by wifi commands, never file reads.
    if private_wifi_path(name) {
        return Err("private Wi-Fi settings");
    }
    let mut fat = match fatfs::Volume::open_data(dev).map_err(fatfs::Error::describe)? {
        fatfs::Volume::Fat(f) => f,
        _ => return Err("boot partition is not FAT"),
    };
    let e = fat.stat(name).map_err(fatfs::Error::describe)?;
    // stat returns the long name even when opened by its FAT short alias.
    if private_wifi_path(&e.name) {
        return Err("private host settings");
    }
    if e.dir || e.size > (zboot_slots::HEADER_LEN + zboot_slots::MAX_LEN) as u64 {
        return Err("file too large");
    }
    let mut b = Vec::new();
    b.try_reserve_exact(e.size as usize)
        .map_err(|_| "no memory")?;
    b.resize(e.size as usize, 0);
    if fat
        .read_at(name, 0, &mut b)
        .map_err(fatfs::Error::describe)?
        != b.len()
    {
        return Err("short read");
    }
    Ok(b)
}

fn private_wifi_path(path: &str) -> bool {
    if cardstore::settings::private(path) {
        return true;
    }
    path.split(['/', '\\']).any(|p| {
        let p = p.trim_end_matches([' ', '.']);
        p.eq_ignore_ascii_case("wifi.lst")
            || p.eq_ignore_ascii_case("wifi.ap")
            || p.to_ascii_lowercase().starts_with("wifi.lst.")
    })
}

/// A directory of the boot partition as text: first `# PATH: free F of T
/// bytes`, then a line a file, `NAME SIZE CRC` (CRC-32 in hex), or `NAME/
/// dir`. Images also report `settings_cap` from linked code, reusing the
/// bytes already read for their CRC. What a card is recorded by before it is first written, and
/// checked against after: read-only.
pub fn listing<D: BlockDevice>(dev: D, path: &str) -> Result<Vec<u8>, &'static str> {
    use core::fmt::Write;
    let mut sd = match fatfs::Volume::open_data(dev).map_err(fatfs::Error::describe)? {
        fatfs::Volume::Fat(f) => f,
        _ => return Err("data partition is not FAT"),
    };
    let mut text = alloc::string::String::new();
    let (total, free) = (
        sd.total_bytes(),
        sd.free_bytes().map_err(fatfs::Error::describe)?,
    );
    let _ = writeln!(text, "# {path}: free {free} of {total} bytes");
    let base = path.trim_end_matches('/');
    for e in sd.read_dir(path).map_err(fatfs::Error::describe)? {
        if e.dir {
            let _ = writeln!(text, "{}/ dir", e.name);
            continue;
        }
        let full = alloc::format!("{base}/{}", e.name);
        if private_wifi_path(&full) {
            continue;
        }
        match (|| {
            if e.size > (zboot_slots::HEADER_LEN + zboot_slots::MAX_LEN) as u64 {
                return Err("file too large");
            }
            let mut b = alloc::vec![0; e.size as usize];
            if sd
                .read_at(&full, 0, &mut b)
                .map_err(fatfs::Error::describe)?
                != b.len()
            {
                return Err("short read");
            }
            Ok(b)
        })() {
            Ok(b) => {
                let _ = write!(text, "{} {} {:08x}", e.name, e.size, fatfs::crc::crc32(&b));
                if e.name.to_ascii_lowercase().ends_with(".img") {
                    let _ = write!(
                        text,
                        " settings_cap={}",
                        cardstore::settings::image_capability(&b).unwrap_or("unknown")
                    );
                }
                let _ = writeln!(text);
            }
            Err(why) => {
                let _ = writeln!(
                    text,
                    "{} {} unread:{}",
                    e.name,
                    e.size,
                    why.replace(' ', "_")
                );
            }
        }
    }
    Ok(text.into_bytes())
}

/// How zboot started this image, in one word for `card status` and the log.
pub fn boot_word(h: Option<Handoff>) -> &'static str {
    match h.map(|h| h.source) {
        Some(Source::Trial) => "trial",
        Some(Source::Card) => "card",
        Some(Source::Network) => "network",
        Some(Source::Recovery) => "recovery",
        Some(Source::Serial) => "serial",
        Some(Source::Reset) | None => "unknown",
    }
}

/// A state as `card status` gives it: one word, no spaces.
pub fn state_words(s: Option<State>, out: &mut impl core::fmt::Write) -> core::fmt::Result {
    match s {
        None => write!(out, "state=none"),
        Some(s) => write!(
            out,
            "state={} sequence={} current={}:{:08x} previous={}:{:08x} undone={}",
            match (s.trial, s.attempts) {
                (true, 0) => "trial-pending",
                (true, _) => "trial-booted",
                (false, _) => "confirmed",
            },
            s.sequence,
            s.current.len,
            s.current.crc,
            s.previous.len,
            s.previous.crc,
            s.rolled_back as u8
        ),
    }
}

/// What core 3 can see of this run's health, in microseconds on the
/// generic counter (the same clock on every core).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Health {
    pub now_us: u64,
    /// When the radio's main image started (core 0's milestone); None
    /// before.
    pub main_since_us: Option<u64>,
    /// Core 0's last housekeeping tick; None before the first.
    pub last_tick_us: Option<u64>,
    /// The network has an address (DHCP's, or the one kept from the last
    /// image).
    pub address: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    /// Not yet; what is still missing.
    Wait(&'static str),
    Confirm,
    /// Never healthy in time: reset, and let zboot put the previous
    /// program back. What was still missing.
    GiveUp(&'static str),
}

/// Whether a trial that began at `started_us` may confirm now.
pub fn judge(h: &Health, started_us: u64) -> Step {
    let missing = if h
        .main_since_us
        .is_none_or(|t| h.now_us.saturating_sub(t) < CONFIRM_AFTER_S * 1_000_000)
    {
        Some("the radio's main image has not run 20 s")
    } else if h
        .last_tick_us
        .is_none_or(|t| h.now_us.saturating_sub(t) > TICK_STALE_US)
    {
        Some("core 0's housekeeping tick has stopped")
    } else if !h.address {
        Some("the network has no address")
    } else {
        None
    };
    match missing {
        None => Step::Confirm,
        Some(why) if h.now_us.saturating_sub(started_us) >= GIVE_UP_S * 1_000_000 => {
            Step::GiveUp(why)
        }
        Some(why) => Step::Wait(why),
    }
}

#[cfg(test)]
mod tests;

/// Immutable recovery picker always waits for an explicit choice.
pub fn recovery_boot() -> bool {
    #[cfg(all(target_arch = "aarch64", target_os = "none"))]
    {
        let mut b = [0; zboot_slots::HANDOFF_LEN];
        for (i, v) in b.iter_mut().enumerate() {
            *v = unsafe { ((zboot_slots::HANDOFF + i) as *const u8).read_volatile() };
        }
        Handoff::decode(&b).is_some_and(|h| h.source == Source::Recovery)
    }
    #[cfg(not(all(target_arch = "aarch64", target_os = "none")))]
    {
        false
    }
}
