//! The window's header (its first 4 KB page) and the hv image's header.
//!
//! Every field is an atomic so that both sides may read it while the
//! other writes, and each says who writes it. Little endian throughout
//! (lib.rs refuses to build for anything else). Offsets are fixed by
//! `const` assertions below, and the table in lib.rs repeats them for a
//! reader who has only the documentation.
//!
//! **Frozen for ever:** `magic` at 0x00, `abi` at 0x08, `state` at 0x40,
//! `hv_abi` at 0x44 and `fault_kind` at 0x50. They never move in any ABI
//! version, so that a kernel and an hv of different versions can still
//! recognise each other and say "wrong version" rather than misreading a
//! layout they do not share.

use crate::flight::FlightCtl;
use crate::layout::{CHANNELS, Layout, REGIONS, RegionDesc, TABLE, TAPS};
use core::sync::atomic::{AtomicU32, AtomicU64, Ordering::{Acquire, Relaxed, Release}};

/// "IHVDESK" and a NUL, read as a little-endian u64.
pub const MAGIC: u64 = u64::from_le_bytes(*b"IHVDESK\0");

/// The radio's run state, in `Header::state`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u32)]
pub enum State {
    /// No hv on the core (a zeroed window reads as this). Written by hv
    /// as its last act before returning to the park.
    #[default]
    Parked = 0,
    /// The kernel is filling the slot; written by the kernel when it
    /// formats the window.
    Loading = 1,
    /// The guest runs. Written by hv from here on.
    Running = 2,
    /// Stopped for a debugger, a step, a breakpoint or PAUSE; the guest's
    /// clock stands still.
    Paused = 3,
    /// STOP accepted: hv is saving the EEPROM and tearing down.
    Stopping = 4,
    /// hv gave up: `fault_*` say why. The core may be in the park (it
    /// returned) or wedged (the heartbeat stops).
    Faulted = 5,
    /// The kernel gave the slot up: hv never handed the core back to the
    /// park within its time (`park::ACK_TIMEOUT_MS` after Parked or
    /// Faulted, `park::ENTRY_TIMEOUT_MS` after START with no sign of hv).
    /// Written by the kernel, with `fault_kind` [`fault::NO_ACK`]. The
    /// core and the slot are not used again until the Pi restarts.
    Lost = 6,
}

impl State {
    pub fn from_u32(v: u32) -> Option<State> {
        Some(match v {
            0 => State::Parked,
            1 => State::Loading,
            2 => State::Running,
            3 => State::Paused,
            4 => State::Stopping,
            5 => State::Faulted,
            6 => State::Lost,
            _ => return None,
        })
    }
}

/// `Header::fault_kind`.
pub mod fault {
    pub const NONE: u32 = 0;
    /// hv found a window of another ABI version (`hv_abi` says which hv
    /// is): it changed nothing else and went back to the park.
    pub const ABI: u32 = 1;
    /// The window's magic or layout table was refused.
    pub const LAYOUT: u32 = 2;
    /// An hv panic: `fault_pc` is where, `fault_detail` hv's own code.
    pub const PANIC: u32 = 3;
    /// An exception at EL2 hv could not handle: `fault_pc` is ELR_EL2,
    /// `fault_detail` is ESR_EL2.
    pub const EL2: u32 = 4;
    /// The guest did something hv cannot continue from (an abort with no
    /// model): `fault_pc` is the guest PC, `fault_detail` the address.
    pub const GUEST: u32 = 5;
    /// Written by the kernel, never hv: the park did not acknowledge in
    /// time (state [`super::State::Lost`]). `fault_detail` is the state hv
    /// had last written (`Header::set_lost`).
    pub const NO_ACK: u32 = 6;
}

/// What the guest may find in the slot, `Config::regions`.
pub mod guest_region {
    pub const NONE: u32 = 0;
    /// The radio's flash: its extent is the image the kernel loaded.
    pub const FLASH: u32 = 1;
    /// The EEPROM image: the kernel loads it before START, hv writes it
    /// back in place before STOP completes (and bumps `eeprom_gen`).
    pub const EEPROM: u32 = 2;
    /// An auxiliary flash; `id` is its aux id (notes/payload.md, AUXF).
    pub const AUX_FLASH: u32 = 3;
    /// The RAM SD card image (imageswap's SD_CARD).
    pub const SD: u32 = 4;
    /// Guest RAM beside the SoC's own (the IC-9700's CS3 SDRAM).
    pub const EXT_RAM: u32 = 5;
    /// The SoC's own RAM.
    pub const RAM: u32 = 6;
}

pub const GUEST_REGIONS: usize = 8;

/// One guest backing region, 24 bytes: `kind | id << 32`, then offset
/// and length in bytes from the slot's base.
#[repr(C)]
pub struct GuestRegion {
    pub kind_id: AtomicU64,
    pub off: AtomicU64,
    pub len: AtomicU64,
}

/// A control channel's handshake, 8 bytes. The kernel bumps `epoch` when
/// it hands the channel to a new app (and when it takes it back); hv,
/// when it next serves the channel, drops whatever the old owner left,
/// gives back its debug lease, and copies `epoch` to `served`. The new
/// owner sends nothing until `served == epoch` (`Client::start`).
#[repr(C)]
pub struct ChannelCtl {
    pub epoch: AtomicU32,
    pub served: AtomicU32,
}

#[repr(C)]
pub struct Header {
    // 0x000 identity: the kernel, when it formats the window.
    pub magic: AtomicU64,
    pub abi: AtomicU32,
    pub header_size: AtomicU32,
    pub window_size: AtomicU32,
    pub slot: AtomicU32,
    /// The radio's name, NUL padded ASCII ("IC-7300").
    pub radio: [AtomicU64; 2],
    _r0: [u64; 3],

    // 0x040 hv's status line.
    pub state: AtomicU32,
    /// hv writes its own ABI version here on entry, before anything else,
    /// so a mismatch is visible to the kernel either way round.
    pub hv_abi: AtomicU32,
    /// hv's housekeeping tick count: the kernel calls a core whose
    /// heartbeat stops for [`crate::park::HEARTBEAT_TIMEOUT_MS`] "not
    /// responding" (R3).
    pub heartbeat: AtomicU64,
    pub fault_kind: AtomicU32,
    _r1: u32,
    pub fault_pc: AtomicU64,
    pub fault_detail: AtomicU64,
    /// The EEPROM's generation: hv bumps it each time it writes the image
    /// back to its region (STOP, EEPROM_SNAPSHOT).
    pub eeprom_gen: AtomicU64,
    /// Who holds the debug registers ([`crate::Lease`] as u32).
    pub lease: AtomicU32,
    /// Hardware breakpoints | watchpoints << 8 the radio core has.
    pub debug_caps: AtomicU32,
    _r1b: u64,

    // 0x080 the kernel's status line.
    /// The EEPROM generation the kernel has saved to its file.
    pub eeprom_saved: AtomicU64,
    _r2: [u64; 7],

    // 0x0c0 the trace ring's control line (hv writes; records elsewhere).
    pub trace: FlightCtl,

    // 0x100 config: the kernel, before START; hv reads it once at entry.
    /// The slot's physical base (0x8000_0000 + slot x 0x2000_0000).
    pub slot_base: AtomicU64,
    /// Seconds to run before stopping on its own; 0 for ever (the
    /// payload's RUNS record).
    pub runs_s: AtomicU32,
    pub config_flags: AtomicU32,
    /// Wall-clock time, from the sibling kernel's clock: UTC nanoseconds since
    /// 1970 at system-counter value `wall_cnt`, the counter running at
    /// `cnt_hz`. The counter is the same on every core, so hv derives
    /// the time whenever it needs it (the radio's RTC).
    pub wall_ns: AtomicU64,
    pub wall_cnt: AtomicU64,
    pub cnt_hz: AtomicU64,
    /// The trace records: their offset from the slot's base, and how many
    /// (a power of two).
    pub trace_off: AtomicU64,
    pub trace_records: AtomicU32,
    _r3: [u32; 3],
    // 0x140
    pub regions: [GuestRegion; GUEST_REGIONS],

    // 0x200 the layout table: [`RegionDesc`] as four u32s each.
    pub table: [[AtomicU32; 4]; TABLE],

    // 0x300 control channels.
    pub channels: [ChannelCtl; CHANNELS],

    // 0x340 tap names, hv: NUL padded, empty for a tap it does not fill.
    pub tap_names: [[AtomicU64; 2]; TAPS],

    // 0x3c0 to the end of the page: reserved, zero.
    _rest: [u64; (4096 - 0x3c0) / 8],
}

const _: () = {
    use core::mem::{offset_of, size_of};
    assert!(size_of::<Header>() == 4096);
    assert!(offset_of!(Header, magic) == 0x00);
    assert!(offset_of!(Header, abi) == 0x08);
    assert!(offset_of!(Header, header_size) == 0x0c);
    assert!(offset_of!(Header, window_size) == 0x10);
    assert!(offset_of!(Header, slot) == 0x14);
    assert!(offset_of!(Header, radio) == 0x18);
    assert!(offset_of!(Header, state) == 0x40);
    assert!(offset_of!(Header, hv_abi) == 0x44);
    assert!(offset_of!(Header, heartbeat) == 0x48);
    assert!(offset_of!(Header, fault_kind) == 0x50);
    assert!(offset_of!(Header, fault_pc) == 0x58);
    assert!(offset_of!(Header, fault_detail) == 0x60);
    assert!(offset_of!(Header, eeprom_gen) == 0x68);
    assert!(offset_of!(Header, lease) == 0x70);
    assert!(offset_of!(Header, debug_caps) == 0x74);
    assert!(offset_of!(Header, eeprom_saved) == 0x80);
    assert!(offset_of!(Header, trace) == 0xc0);
    assert!(offset_of!(Header, slot_base) == 0x100);
    assert!(offset_of!(Header, runs_s) == 0x108);
    assert!(offset_of!(Header, config_flags) == 0x10c);
    assert!(offset_of!(Header, wall_ns) == 0x110);
    assert!(offset_of!(Header, wall_cnt) == 0x118);
    assert!(offset_of!(Header, cnt_hz) == 0x120);
    assert!(offset_of!(Header, trace_off) == 0x128);
    assert!(offset_of!(Header, trace_records) == 0x130);
    assert!(offset_of!(Header, regions) == 0x140);
    assert!(offset_of!(Header, table) == 0x200);
    assert!(offset_of!(Header, channels) == 0x300);
    assert!(offset_of!(Header, tap_names) == 0x340);
    assert!(size_of::<GuestRegion>() == 24);
    assert!(TABLE >= REGIONS);
};

fn put_name(dst: &[AtomicU64; 2], name: &str) {
    let mut b = [0u8; 16];
    let n = name.len().min(16);
    b[..n].copy_from_slice(&name.as_bytes()[..n]);
    dst[0].store(u64::from_le_bytes(b[..8].try_into().unwrap()), Relaxed);
    dst[1].store(u64::from_le_bytes(b[8..].try_into().unwrap()), Relaxed);
}

fn get_name(src: &[AtomicU64; 2]) -> [u8; 16] {
    let mut b = [0u8; 16];
    b[..8].copy_from_slice(&src[0].load(Relaxed).to_le_bytes());
    b[8..].copy_from_slice(&src[1].load(Relaxed).to_le_bytes());
    b
}

/// A guest backing region, as plain values.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct GuestRegionDesc {
    pub kind: u32,
    pub id: u32,
    pub off: u64,
    pub len: u64,
}

/// The config block as plain values: what the kernel writes before START
/// and hv copies at entry.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Config {
    pub slot_base: u64,
    pub runs_s: u32,
    pub flags: u32,
    pub wall_ns: u64,
    pub wall_cnt: u64,
    pub cnt_hz: u64,
    pub trace_off: u64,
    pub trace_records: u32,
    pub regions: [GuestRegionDesc; GUEST_REGIONS],
}

impl Config {
    /// The first region of `kind`.
    pub fn region(&self, kind: u32) -> Option<GuestRegionDesc> {
        self.regions.iter().copied().find(|r| r.kind == kind && kind != guest_region::NONE)
    }

    /// Wall-clock UTC nanoseconds at system-counter value `cnt`.
    pub fn wall_at(&self, cnt: u64) -> u64 {
        if self.cnt_hz == 0 {
            return self.wall_ns;
        }
        let d = cnt.wrapping_sub(self.wall_cnt) as u128;
        self.wall_ns.wrapping_add((d * 1_000_000_000 / self.cnt_hz as u128) as u64)
    }
}

impl Header {
    pub fn state(&self) -> Option<State> {
        State::from_u32(self.state.load(Acquire))
    }

    pub fn set_state(&self, s: State) {
        self.state.store(s as u32, Release);
    }

    pub fn radio_name(&self) -> [u8; 16] {
        get_name(&self.radio)
    }

    pub fn set_radio_name(&self, name: &str) {
        put_name(&self.radio, name)
    }

    pub fn tap_name(&self, i: usize) -> [u8; 16] {
        get_name(&self.tap_names[i])
    }

    /// hv: name tap `i` ("civ", "dsp"), before it fills it.
    pub fn set_tap_name(&self, i: usize, name: &str) {
        put_name(&self.tap_names[i], name)
    }

    /// hv: give up, saying why. The state is written last so a reader
    /// that sees Faulted sees the reason too.
    pub fn set_fault(&self, kind: u32, pc: u64, detail: u64) {
        self.fault_kind.store(kind, Relaxed);
        self.fault_pc.store(pc, Relaxed);
        self.fault_detail.store(detail, Relaxed);
        self.set_state(State::Faulted);
    }

    /// The kernel: give the slot up after the park's timeout. The state
    /// hv last wrote goes in `fault_detail`; Lost is written last.
    pub fn set_lost(&self) {
        let last = self.state.load(Acquire);
        self.fault_kind.store(fault::NO_ACK, Relaxed);
        self.fault_pc.store(0, Relaxed);
        self.fault_detail.store(last as u64, Relaxed);
        self.set_state(State::Lost);
    }
    pub fn beat(&self) {
        self.heartbeat.store(self.heartbeat.load(Relaxed).wrapping_add(1), Release);
    }

    pub fn layout(&self) -> Layout {
        let mut l = Layout { regions: [RegionDesc::default(); REGIONS] };
        for (d, t) in l.regions.iter_mut().zip(&self.table) {
            *d = RegionDesc {
                off: t[0].load(Relaxed),
                stride: t[1].load(Relaxed),
                count: t[2].load(Relaxed),
                cap: t[3].load(Relaxed),
            };
        }
        l
    }

    /// Reserved table rows are all zero.
    pub fn table_tail_clear(&self) -> bool {
        self.table[REGIONS..].iter().all(|t| t.iter().all(|w| w.load(Relaxed) == 0))
    }

    pub fn set_layout(&self, l: &Layout) {
        for (d, t) in l.regions.iter().zip(&self.table) {
            t[0].store(d.off, Relaxed);
            t[1].store(d.stride, Relaxed);
            t[2].store(d.count, Relaxed);
            t[3].store(d.cap, Relaxed);
        }
    }

    pub fn config(&self) -> Config {
        let mut regions = [GuestRegionDesc::default(); GUEST_REGIONS];
        for (d, s) in regions.iter_mut().zip(&self.regions) {
            let ki = s.kind_id.load(Relaxed);
            *d = GuestRegionDesc { kind: ki as u32, id: (ki >> 32) as u32, off: s.off.load(Relaxed), len: s.len.load(Relaxed) };
        }
        Config {
            slot_base: self.slot_base.load(Relaxed),
            runs_s: self.runs_s.load(Relaxed),
            flags: self.config_flags.load(Relaxed),
            wall_ns: self.wall_ns.load(Relaxed),
            wall_cnt: self.wall_cnt.load(Relaxed),
            cnt_hz: self.cnt_hz.load(Relaxed),
            trace_off: self.trace_off.load(Relaxed),
            trace_records: self.trace_records.load(Relaxed),
            regions,
        }
    }

    pub fn set_config(&self, c: &Config) {
        self.slot_base.store(c.slot_base, Relaxed);
        self.runs_s.store(c.runs_s, Relaxed);
        self.config_flags.store(c.flags, Relaxed);
        self.wall_ns.store(c.wall_ns, Relaxed);
        self.wall_cnt.store(c.wall_cnt, Relaxed);
        self.cnt_hz.store(c.cnt_hz, Relaxed);
        self.trace_off.store(c.trace_off, Relaxed);
        self.trace_records.store(c.trace_records, Relaxed);
        self.trace.cap.store(c.trace_records, Relaxed);
        for (d, s) in self.regions.iter().zip(&c.regions) {
            d.kind_id.store(s.kind as u64 | (s.id as u64) << 32, Relaxed);
            d.off.store(s.off, Relaxed);
            d.len.store(s.len, Relaxed);
        }
    }
}

// ------------------------------------------------------------ the image

/// "IHVSLOT" and a NUL.
pub const IMAGE_MAGIC: [u8; 8] = *b"IHVSLOT\0";
pub const IMAGE_HEADER: usize = 64;
/// The most an hv image may occupy, .bss and tables included: the
/// slot's first 32 MB (notes/desk-radios.md section 2).
pub const IMAGE_MAX: u64 = 32 << 20;
/// `ImageHeader::slot` for an image that runs in any slot (a future
/// position-independent hv).
pub const ANY_SLOT: u32 = u32::MAX;

/// The first 64 bytes of an hv image file, which the kernel checks
/// before it copies a byte of the image into a slot. The park enters the
/// image at its first byte, so `code` is two instructions that branch
/// over the header (as an arm64 Linux Image's do).
///
/// ```text
/// +0  code [u32; 2]   e.g. `b entry`, `nop`
/// +8  magic           "IHVSLOT\0"           (frozen)
/// +16 abi u32         ABI_VERSION hv was built with (frozen)
/// +20 header_size u32 64
/// +24 slot u32        the slot it is linked for, or 0xffff_ffff for any
/// +28 flags u32       0
/// +32 load_size u64   bytes of the file to copy to the slot's base
/// +40 mem_size u64    bytes it occupies running (with .bss), <= 32 MB
/// +48 radio [u8; 16]  NUL padded, the radio it runs ("IC-7300")
/// ```
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ImageHeader {
    pub code: [u32; 2],
    pub abi: u32,
    pub slot: u32,
    pub flags: u32,
    pub load_size: u64,
    pub mem_size: u64,
    pub radio: [u8; 16],
}

/// Why an image or a window was refused.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AbiError {
    /// Not an hv image, or not a formatted window.
    Magic,
    /// Built for another ABI version: `found`, where this side is
    /// `want`. The kernel says so by name and starts nothing.
    Version { found: u32, want: u32 },
    /// Linked for another slot.
    Slot { found: u32, want: u32 },
    /// Sizes that do not fit: an image bigger than its file or than
    /// 32 MB, a window smaller than its layout, a trace region smaller
    /// than its config.
    Size,
    Layout(crate::layout::LayoutError),
}

impl ImageHeader {
    pub const fn to_bytes(&self) -> [u8; IMAGE_HEADER] {
        let mut b = [0u8; IMAGE_HEADER];
        let mut i = 0;
        while i < 8 {
            b[8 + i] = IMAGE_MAGIC[i];
            i += 1;
        }
        let words = [self.code[0], self.code[1]];
        let mut k = 0;
        while k < 2 {
            let w = words[k].to_le_bytes();
            b[4 * k] = w[0];
            b[4 * k + 1] = w[1];
            b[4 * k + 2] = w[2];
            b[4 * k + 3] = w[3];
            k += 1;
        }
        let u32s = [(16, self.abi), (20, IMAGE_HEADER as u32), (24, self.slot), (28, self.flags)];
        let mut k = 0;
        while k < 4 {
            let (at, v) = u32s[k];
            let w = v.to_le_bytes();
            b[at] = w[0];
            b[at + 1] = w[1];
            b[at + 2] = w[2];
            b[at + 3] = w[3];
            k += 1;
        }
        let u64s = [(32, self.load_size), (40, self.mem_size)];
        let mut k = 0;
        while k < 2 {
            let (at, v) = u64s[k];
            let w = v.to_le_bytes();
            let mut j = 0;
            while j < 8 {
                b[at + j] = w[j];
                j += 1;
            }
            k += 1;
        }
        let mut j = 0;
        while j < 16 {
            b[48 + j] = self.radio[j];
            j += 1;
        }
        b
    }

    /// The kernel: read an image's header from the start of its file.
    /// Refuses a wrong magic, header size or ABI version; `check` then
    /// applies the slot's own limits.
    pub fn parse(file: &[u8]) -> Result<ImageHeader, AbiError> {
        if file.len() < IMAGE_HEADER || file[8..16] != IMAGE_MAGIC {
            return Err(AbiError::Magic);
        }
        let u32_at = |at: usize| u32::from_le_bytes(file[at..at + 4].try_into().unwrap());
        let u64_at = |at: usize| u64::from_le_bytes(file[at..at + 8].try_into().unwrap());
        let abi = u32_at(16);
        if abi != crate::ABI_VERSION {
            return Err(AbiError::Version { found: abi, want: crate::ABI_VERSION });
        }
        if u32_at(20) != IMAGE_HEADER as u32 {
            return Err(AbiError::Magic);
        }
        Ok(ImageHeader {
            code: [u32_at(0), u32_at(4)],
            abi,
            slot: u32_at(24),
            flags: u32_at(28),
            load_size: u64_at(32),
            mem_size: u64_at(40),
            radio: file[48..64].try_into().unwrap(),
        })
    }

    /// The kernel: may this image, from a file of `file_len` bytes, go
    /// into slot `slot`?
    pub fn check(&self, slot: u32, file_len: usize) -> Result<(), AbiError> {
        if self.slot != ANY_SLOT && self.slot != slot {
            return Err(AbiError::Slot { found: self.slot, want: slot });
        }
        if self.load_size < IMAGE_HEADER as u64
            || self.load_size > file_len as u64
            || self.mem_size < self.load_size
            || self.mem_size > IMAGE_MAX
        {
            return Err(AbiError::Size);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn image() -> ImageHeader {
        let mut radio = [0u8; 16];
        radio[..7].copy_from_slice(b"IC-7300");
        ImageHeader {
            code: [0x1400_0010, 0xd503_201f],
            abi: crate::ABI_VERSION,
            slot: 1,
            flags: 0,
            load_size: 3 << 20,
            mem_size: 20 << 20,
            radio,
        }
    }

    #[test]
    fn an_image_header_round_trips_and_is_checked_against_its_slot() {
        let h = image();
        let b = h.to_bytes();
        // The frozen offsets, as bytes.
        assert_eq!(&b[8..16], b"IHVSLOT\0");
        assert_eq!(u32::from_le_bytes(b[16..20].try_into().unwrap()), crate::ABI_VERSION);
        assert_eq!(b[0], 0x10);
        let mut file = [0u8; 4096];
        file[..64].copy_from_slice(&b);
        let p = ImageHeader::parse(&file).unwrap();
        assert_eq!(p, h);
        assert_eq!(p.check(1, 3 << 20), Ok(()));
        assert_eq!(p.check(0, 3 << 20), Err(AbiError::Slot { found: 1, want: 0 }));
        assert_eq!(p.check(1, 1 << 20), Err(AbiError::Size), "file shorter than load_size");
        let big = ImageHeader { mem_size: 33 << 20, ..h };
        assert_eq!(big.check(1, 3 << 20), Err(AbiError::Size));
        let any = ImageHeader { slot: ANY_SLOT, ..h };
        assert_eq!(any.check(0, 3 << 20), Ok(()));
    }

    #[test]
    fn an_image_of_another_version_is_refused_by_number() {
        let mut b = image().to_bytes();
        b[16..20].copy_from_slice(&(crate::ABI_VERSION + 1).to_le_bytes());
        assert_eq!(
            ImageHeader::parse(&b),
            Err(AbiError::Version { found: crate::ABI_VERSION + 1, want: crate::ABI_VERSION })
        );
        b[8] = b'X';
        assert_eq!(ImageHeader::parse(&b), Err(AbiError::Magic));
        assert_eq!(ImageHeader::parse(&b[..40]), Err(AbiError::Magic));
    }

    #[test]
    fn wall_clock_follows_the_counter() {
        let c = Config { wall_ns: 1_700_000_000_000_000_000, wall_cnt: 1000, cnt_hz: 54_000_000, ..Config::default() };
        assert_eq!(c.wall_at(1000 + 54_000_000 * 3), 1_700_000_003_000_000_000);
        assert_eq!(c.wall_at(1000), c.wall_ns);
    }
}
