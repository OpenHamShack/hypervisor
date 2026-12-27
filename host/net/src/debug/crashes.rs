//! RAM journal and control-port views of the existing pidebug card log.
use super::*;
use hv_core::crashreport::Retained;

struct Bank(UnsafeCell<[Retained; 2]>);
unsafe impl Sync for Bank {}
// The linker fixes this NOLOAD section outside BSS and the loaded image.
// No retained locks/pointers/atomics are trusted after reset.
#[used]
#[cfg_attr(target_arch = "aarch64", unsafe(link_section = ".crash_retained"))]
static BANKS: [Bank; MAX_GUESTS] = [const { Bank(UnsafeCell::new([const { Retained::new() }; 2])) }; MAX_GUESTS];
static LOCKS: [AtomicBool; MAX_GUESTS] = [const { AtomicBool::new(false) }; MAX_GUESTS];
static NEXT: [AtomicU64; MAX_GUESTS] = [const { AtomicU64::new(0) }; MAX_GUESTS];
pub static NOTICE: AtomicU64 = AtomicU64::new(0);
pub static DISMISSED: AtomicU64 = AtomicU64::new(0);
pub static LATEST: AtomicUsize = AtomicUsize::new(0);

struct Guard(usize);
impl Drop for Guard { fn drop(&mut self) { LOCKS[self.0].store(false, Release); } }
fn with_bank<T>(guest: usize, f: impl FnOnce(&mut [Retained; 2]) -> T) -> Result<T, &'static str> {
    if LOCKS[guest].compare_exchange(false, true, Acquire, Relaxed).is_err() { return Err("crash RAM busy; retry"); }
    let _guard = Guard(guest);
    Ok(f(unsafe { &mut *BANKS[guest].0.get() }))
}
fn clean(at: usize, len: usize) {
    #[cfg(target_arch = "aarch64")]
    hv_core::arch::dc_civac_range(at as u64, len as u64);
    #[cfg(not(target_arch = "aarch64"))]
    let _ = (at, len);
}
/// Owner core, before publishing the queued card write. No allocation or I/O.
pub fn next_sequence(guest: usize) -> u64 { NEXT[guest].fetch_add(1, Relaxed) }
pub fn retain(guest: usize, seq: u64, bytes: &[u8]) -> Result<(), &'static str> {
    with_bank(guest, |bank| {
        let slot = seq as usize % 2;
        bank[slot].store(seq, bytes, clean);
        LATEST.store(guest*2+slot, Relaxed);
        NOTICE.fetch_add(1, Release);
    })
}
pub fn dismiss() { DISMISSED.store(NOTICE.load(Acquire), Release); }

fn card_id(guest: usize, seq: u64) -> Option<u64> { seq.checked_mul(2)?.checked_add(4+guest as u64) }
fn filename(guest: usize, seq: u64) -> String { format!("debug/dumps/g{guest}-{seq:08}.bin") }
fn parse_filename(name: &str) -> Option<(usize, u64)> {
    let (g, seq) = name.strip_prefix('g')?.strip_suffix(".bin")?.split_once('-')?;
    let guest: usize = g.parse().ok()?;
    let seq = seq.parse().ok()?;
    (guest < MAX_GUESTS && card_id(guest, seq).is_some()).then_some((guest, seq))
}
fn summary(text: &mut String, id: u64, source: &str, seq: u64, bytes: &[u8]) {
    if bytes.len() < 32 || &bytes[..8] != hv_core::crashreport::MAGIC { return; }
    let guest = u32::from_le_bytes(bytes[24..28].try_into().unwrap());
    let reason = u32::from_le_bytes(bytes[28..32].try_into().unwrap());
    let _ = writeln!(text, "id={id} source={source} guest={guest} sequence={seq} reason={reason} bytes={}", bytes.len());
}
pub fn list() -> String {
    let mut text = String::new();
    for g in 0..MAX_GUESTS {
        if let Err(e) = with_bank(g, |bank| {
            for (slot, r) in bank.iter().enumerate() {
                if let Some((seq, bytes)) = r.load() { summary(&mut text, (g*2+slot) as u64, "ram", seq, bytes); }
            }
        }) { let _ = writeln!(text, "ram guest={g}: {e}"); }
    }
    match card_list() {
        Ok(entries) => for (g,seq,len) in entries { let _ = writeln!(text, "id={} source=card guest={g} sequence={seq} bytes={len}", card_id(g,seq).unwrap()); },
        Err(e) => { let _ = writeln!(text, "card: {e} (RAM reports remain available)"); }
    }
    text
}
pub fn get(id: u64) -> Result<Vec<u8>, &'static str> {
    if id < 4 {
        return with_bank(id as usize / 2, |bank| bank[id as usize % 2].load().map(|(_,b)| b.to_vec()).ok_or("no retained crash in slot"))?;
    }
    card_get((id as usize - 4) % 2, (id - 4) / 2)
}
#[cfg(target_arch = "aarch64")]
fn card_list() -> Result<Vec<(usize, u64, u64)>, &'static str> {
    disk_list(super::super::core3::genet3::card()?)
}
pub(crate) fn disk_list<D: fatfs::BlockDevice>(dev: D) -> Result<Vec<(usize, u64, u64)>, &'static str> {
    let mut fs = fatfs::Volume::open_data(dev).map_err(fatfs::Error::describe)?;
    if fs.stat("debug/dumps").is_err() { return Ok(Vec::new()); }
    let mut out = Vec::new();
    for entry in fs.read_dir("debug/dumps").map_err(fatfs::Error::describe)? {
        if let Some((g,seq)) = parse_filename(&entry.name) { out.push((g,seq,entry.size as u64)); }
    }
    out.sort_unstable();
    Ok(out)
}
#[cfg(target_arch = "aarch64")]
fn card_get(g: usize, seq: u64) -> Result<Vec<u8>, &'static str> {
    let mut fs = fatfs::Volume::open_data(super::super::core3::genet3::card()?).map_err(fatfs::Error::describe)?;
    fs.read(&filename(g,seq), DUMP_SIZE).map_err(fatfs::Error::describe)
}
#[cfg(not(target_arch = "aarch64"))]
fn card_list() -> Result<Vec<(usize,u64,u64)>, &'static str> { Err("unavailable on host") }
#[cfg(not(target_arch = "aarch64"))]
fn card_get(_: usize, _: u64) -> Result<Vec<u8>, &'static str> { Err("unavailable on host") }

/// Core 3 before READY: seed numbering from both stores, and retry retained
/// reports whose previous card write might have been interrupted by reset.
#[cfg(target_arch = "aarch64")]
pub(super) fn recover() {
    if let Ok(entries) = card_list() {
        for (g,seq,_) in entries { NEXT[g].fetch_max(seq.saturating_add(1), Relaxed); }
    }
    for g in 0..MAX_GUESTS {
        let recovered = with_bank(g, |bank| bank.iter().filter_map(|r| r.load().map(|(seq,b)| (seq,b.to_vec()))).collect::<Vec<_>>()).unwrap_or_default();
        for (seq,bytes) in recovered {
            let expired = NEXT[g].load(Relaxed).saturating_sub(seq) > 16;
            NEXT[g].fetch_max(seq.saturating_add(1), Relaxed);
            LATEST.store(g*2+seq as usize%2, Relaxed);
            NOTICE.fetch_add(1, Release);
            if expired { continue; }
            match super::super::core3::genet3::card().and_then(|d| persist_sequence(d,g,seq,&bytes)) {
                Ok(_) => { GUESTS[g].dump.saved.fetch_add(1, Relaxed); }
                Err(_) => { GUESTS[g].dump.failed.fetch_add(1, Relaxed); }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn ids_are_stable_and_names_cannot_escape_log_area() {
        for (g,s) in [(0,0),(1,21),(0,100)] {
            assert_eq!(parse_filename(filename(g,s).rsplit('/').next().unwrap()), Some((g,s)));
            let n = card_id(g,s).unwrap(); assert_eq!(((n-4)%2,(n-4)/2), (g as u64,s));
        }
        for name in ["g2-00000000.bin", "../g0-1.bin", "g0-18446744073709551615.bin"] { assert_eq!(parse_filename(name),None); }
    }
}

/// Borrow a validated RAM report while its journal bank is locked. Unlike
/// `get`, this never allocates or accesses the card, so an owner core can use
/// it without racing core 3's single-core heap. The reader must not reenter
/// this bank; a concurrent reader/writer receives the usual busy result.
pub fn with_retained<T>(id: u64, read: impl FnOnce(&[u8]) -> T) -> Result<T, &'static str> {
    if id >= (MAX_GUESTS * 2) as u64 { return Err("not a RAM crash slot"); }
    with_bank(id as usize / 2, |bank| {
        let (_, bytes) = bank[id as usize % 2].load().ok_or("no retained crash in slot")?;
        Ok(read(bytes))
    })?
}

#[cfg(test)]
mod retained_borrow_tests {
    use super::*;

    #[test]
    fn owner_reads_validated_bytes_without_card_access_and_holds_the_bank_lock() {
        let mut bytes = [0; 32];
        hv_core::crashreport::Writer::new(&mut bytes, 1, 42, 1, hv_core::crashreport::DATA);
        with_bank(1, |bank| {
            bank[0] = Retained::new();
            bank[1].store(7, &bytes, |_, _| {});
        }).unwrap();
        assert_eq!(with_retained(3, |report| {
            assert_eq!(report, bytes);
            assert_eq!(with_retained(3, |_| ()).err(), Some("crash RAM busy; retry"));
            report.len()
        }), Ok(bytes.len()));
        assert_eq!(with_retained(2, |_| ()).err(), Some("no retained crash in slot"));
        for id in [4, u64::MAX] {
            assert_eq!(with_retained(id, |_| panic!("invalid slot reached reader")).err(), Some("not a RAM crash slot"));
        }
    }
}
