//! Core 3 owns this cache. Mount arenas are reclaimed between USB reads,
//! so private bytes live in fixed storage, never in a leaked allocation.
use fatfs::{BlockDevice, Volume};
use parts::iq::tables::{MAX_BLOB, Tables};

static mut BYTES: [u8; MAX_BLOB] = [0; MAX_BLOB];
static mut CACHED: Option<Tables> = None;
static mut ATTEMPTED: bool = false;
static mut DSP_BYTES: [u8; parts::iq::ic9700::MAX_BLOB] = [0; parts::iq::ic9700::MAX_BLOB];
static mut DSP_CACHED: Option<parts::iq::ic9700::Profile> = None;
static mut DSP_ATTEMPTED: bool = false;

/// Optional generated Nios bank, independently validated from the legacy
/// FPGA-ROM profile. Core 3 owns immutable storage for the whole boot.
pub(super) fn load_dsp<D: BlockDevice>(v: &mut Volume<D>) -> Option<parts::iq::ic9700::Profile> {
    let mut radio = [0; 64];
    let n = crate::ctl::RADIO.get(&mut radio);
    if &radio[..n] != b"ic9700" { return None; }
    unsafe {
        if DSP_ATTEMPTED { return DSP_CACHED; }
        DSP_ATTEMPTED = true;
        let mut reader = v.reader("/IC9700DSP.TBL").ok()?;
        let bytes = &mut *(&raw mut DSP_BYTES);
        let mut used = 0;
        while used < bytes.len() {
            let n = v.read_file(&mut reader, used as u64, &mut bytes[used..]).ok()?;
            if n == 0 { break; }
            used += n;
        }
        if used == bytes.len() { return None; }
        DSP_CACHED = parts::iq::ic9700::Profile::parse(&bytes[..used]).ok();
        DSP_CACHED
    }
}

pub(super) fn load<D: BlockDevice>(v: &mut Volume<D>) -> Option<Tables> {
    let mut radio = [0; 64];
    let n = crate::ctl::RADIO.get(&mut radio);
    if &radio[..n] != b"ic9700" {
        return None;
    }
    // Called exclusively by core 3's USB player. Once parsed, bytes are
    // immutable for the rest of the boot, including across source changes.
    unsafe {
        if ATTEMPTED {
            return CACHED;
        }
        ATTEMPTED = true;
        let mut reader = v.reader("/IC9700RX.TBL").ok()?;
        let bytes = &mut *(&raw mut BYTES);
        let mut used = 0;
        while used < bytes.len() {
            let n = v
                .read_file(&mut reader, used as u64, &mut bytes[used..])
                .ok()?;
            if n == 0 {
                break;
            }
            used += n;
        }
        if used == bytes.len() {
            return None;
        }
        CACHED = Tables::parse(&bytes[..used]).ok();
        CACHED
    }
}
