//! Where everything is in the window: a table of regions in the header,
//! written by the kernel when it formats the window and checked by
//! whoever attaches.
//!
//! Offsets, never pointers: the kernel maps the window at one address in
//! an app and hv at another. Each region is `count` items, `stride` bytes
//! apart, starting at `off`; `cap` is a ring's data capacity in bytes (a
//! flight ring's in records). The standard layout ([`Layout::standard`])
//! is what the kernel writes today. The table exists so that the
//! capacities are data rather than constants compiled into both sides:
//! a kernel that wants a smaller window, or a bigger RF ring, changes the
//! table, and an hv of the same ABI version follows it.
//!
//! The table is only trusted after [`Layout::check`]: every region inside
//! the window, past the header, 64-byte aligned, rings a power of two, no
//! two regions overlapping. An app can write the header (the window is
//! mapped read-write into the radio's apps), so hv reads the table once,
//! at attach, and keeps its own checked copy: an app that scribbles on it
//! later changes nothing hv does.

use crate::flight::{FLIGHT_CTL, RECORD};
use crate::ring::RING_CTL;
use crate::seqlock::{LCD_SIZE, LIVE_SIZE, PANEL_SIZE, STATS_SIZE};

/// The whole shared window: 16 MB at slot offset 0x200_0000
/// (notes/desk-radios.md section 2).
pub const WINDOW_SIZE: usize = 16 << 20;
/// The header, at offset 0: one 4 KB page.
pub const HEADER_SIZE: usize = 4096;
/// The trace ring: 64 MB at slot offset 0x300_0000, outside the window
/// (apps map it read-only), records only. Its counters are in the
/// header.
pub const TRACE_SIZE: usize = 64 << 20;
pub const TRACE_RECORDS: u32 = (TRACE_SIZE / RECORD) as u32;

/// Control channels: one per client (the Radio app, each debug app),
/// each with its own request and response ring, so every ring keeps one
/// producer and one consumer. The kernel hands them out.
pub const CHANNELS: usize = 8;
/// Byte links, in this order: see [`Link`].
pub const LINKS: usize = 4;
/// Tap rings. hv names the ones it fills (header `tap_names`).
pub const TAPS: usize = 8;
/// Every region starts on a cache line; a ring's two indices each have
/// one of their own.
pub const ALIGN: usize = 64;
/// Slots in the header's table; [`Region`] uses the first 13, the rest
/// are zero (reserved, and checked to be zero).
pub const TABLE: usize = 16;

/// The byte links, by index into the `LinkIn`/`LinkOut` regions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Link {
    /// Front-panel control text (the shared fpctl verb set), from the
    /// Radio app; replies back.
    Fpctl = 0,
    /// Raw CI-V, both ways (tcp 7300, forwarded by the kernel).
    Civ = 1,
    /// The live receiver feed (tcp 7301): "RF" frames in, scope and
    /// status lines out. The busiest link, and the one sized for it.
    Rf = 2,
    /// GDB's remote protocol (tcp 7304) to hv's own stub.
    Gdb = 3,
}

/// The regions, by index into the header's table.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Region {
    /// Seqlocks: [`crate::Live`], [`crate::Stats`], [`crate::Lcd`],
    /// [`crate::Panel`].
    Live = 0,
    Stats = 1,
    Lcd = 2,
    Panel = 3,
    /// The event flight ring (hv to every reader).
    Events = 4,
    /// hv's log text (hv to the kernel).
    Log = 5,
    /// Control requests (an app to hv) and responses, one each per channel.
    CtlReq = 6,
    CtlResp = 7,
    /// Byte links: in is toward hv, out is from it. One each per [`Link`].
    LinkIn = 8,
    LinkOut = 9,
    /// Traffic taps (hv to an app): timestamped copies of a guest link.
    Tap = 10,
    /// The radio's speaker, 16-bit PCM (hv to the app that plays it).
    Speaker = 11,
    /// Bulk data for control requests, split evenly among the channels.
    Scratch = 12,
}

pub const REGIONS: usize = 13;

impl Region {
    pub const ALL: [Region; REGIONS] = [
        Region::Live,
        Region::Stats,
        Region::Lcd,
        Region::Panel,
        Region::Events,
        Region::Log,
        Region::CtlReq,
        Region::CtlResp,
        Region::LinkIn,
        Region::LinkOut,
        Region::Tap,
        Region::Speaker,
        Region::Scratch,
    ];

    /// How many items the ABI fixes for this region.
    pub const fn count(self) -> u32 {
        match self {
            Region::CtlReq | Region::CtlResp => CHANNELS as u32,
            Region::LinkIn | Region::LinkOut => LINKS as u32,
            Region::Tap => TAPS as u32,
            _ => 1,
        }
    }

    /// What an item is, which decides how `cap` and `stride` are checked.
    const fn kind(self) -> Kind {
        match self {
            Region::Live => Kind::Seq(LIVE_SIZE),
            Region::Stats => Kind::Seq(STATS_SIZE),
            Region::Lcd => Kind::Seq(LCD_SIZE),
            Region::Panel => Kind::Seq(PANEL_SIZE),
            Region::Events => Kind::Flight,
            // Tap records are 16 bytes and PCM samples 2: any power of
            // two from 64 holds a whole number of either.
            Region::Log
            | Region::CtlReq
            | Region::CtlResp
            | Region::LinkIn
            | Region::LinkOut
            | Region::Tap
            | Region::Speaker => Kind::Ring,
            Region::Scratch => Kind::Plain,
        }
    }
}

enum Kind {
    Seq(usize),
    Ring,
    Flight,
    Plain,
}

/// One row of the table: 16 bytes in the header, four little-endian
/// u32s in this order.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RegionDesc {
    pub off: u32,
    pub stride: u32,
    pub count: u32,
    pub cap: u32,
}

impl RegionDesc {
    /// Byte offset of item `i`. Callers index with `i < count`.
    pub const fn item(&self, i: usize) -> usize {
        self.off as usize + i * self.stride as usize
    }

    const fn end(&self) -> u64 {
        self.off as u64 + self.stride as u64 * self.count as u64
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    pub regions: [RegionDesc; REGIONS],
}

/// Why a table was refused, naming the region.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LayoutError {
    /// Outside the window, or inside the header.
    Bounds(Region),
    Align(Region),
    /// A ring's capacity is not a power of two from 64 to 1 GB, or its
    /// stride does not hold its control lines and data; a seqlock's
    /// stride is smaller than the seqlock; a flight ring's capacity is
    /// not a power of two.
    Size(Region),
    /// Not the number of items the ABI fixes.
    Count(Region),
    Overlap(Region, Region),
    /// A reserved table slot is not zero.
    Reserved,
}

/// The standard layout puts every region and every ring on a page of its
/// own, so a debugger's hex view of the window lines up with the table,
/// and a region could one day be mapped into an app on its own.
pub const PAGE: usize = 4096;

const fn up(n: usize) -> usize {
    (n + PAGE - 1) & !(PAGE - 1)
}

/// The capacities of the standard layout, in bytes (events in records).
/// Picked for the traffic each carries, with the 16 MB window two thirds
/// free for later regions:
/// - events: 4096 records, minutes of stops and state changes;
/// - log: 64 KB, about a second of hv's chattiest boot output if the
///   kernel stalls;
/// - control: 64 KB each way per channel, a dozen largest messages;
/// - links in: 256 KB, two seconds of the live receiver's 120 KB/s
///   (notes/net.md); out: 64 KB;
/// - taps: 256 KB, 16 K records, seconds of a busy UART;
/// - speaker: 128 KB, 64 K samples, 1.4 s at 48 kHz;
/// - scratch: 1 MB, 128 KB per channel.
pub const STD_EVENTS: u32 = 4096;
pub const STD_LOG: u32 = 64 << 10;
pub const STD_CTL: u32 = 64 << 10;
pub const STD_LINK_IN: u32 = 256 << 10;
pub const STD_LINK_OUT: u32 = 64 << 10;
pub const STD_TAP: u32 = 256 << 10;
pub const STD_SPEAKER: u32 = 128 << 10;
pub const STD_SCRATCH: u32 = 1 << 20;

impl Layout {
    /// The kernel's layout today: the regions in table order from the
    /// end of the header, each item on a page of its own.
    pub const fn standard() -> Layout {
        let mut regions = [RegionDesc { off: 0, stride: 0, count: 0, cap: 0 }; REGIONS];
        let mut at = HEADER_SIZE;
        let mut i = 0;
        while i < REGIONS {
            let r = Region::ALL[i];
            let (stride, cap) = match r {
                Region::Live => (up(LIVE_SIZE), 0),
                Region::Stats => (up(STATS_SIZE), 0),
                Region::Lcd => (up(LCD_SIZE), 0),
                Region::Panel => (up(PANEL_SIZE), 0),
                Region::Events => (up(FLIGHT_CTL + STD_EVENTS as usize * RECORD), STD_EVENTS),
                Region::Log => (up(RING_CTL + STD_LOG as usize), STD_LOG),
                Region::CtlReq | Region::CtlResp => (up(RING_CTL + STD_CTL as usize), STD_CTL),
                Region::LinkIn => (up(RING_CTL + STD_LINK_IN as usize), STD_LINK_IN),
                Region::LinkOut => (up(RING_CTL + STD_LINK_OUT as usize), STD_LINK_OUT),
                Region::Tap => (up(RING_CTL + STD_TAP as usize), STD_TAP),
                Region::Speaker => (up(RING_CTL + STD_SPEAKER as usize), STD_SPEAKER),
                Region::Scratch => (STD_SCRATCH as usize, STD_SCRATCH),
            };
            let count = r.count();
            regions[i] = RegionDesc { off: at as u32, stride: stride as u32, count, cap };
            at += stride * count as usize;
            i += 1;
        }
        Layout { regions }
    }

    pub const fn get(&self, r: Region) -> RegionDesc {
        self.regions[r as usize]
    }

    /// Bytes from the window's start to the end of the last region.
    pub fn end(&self) -> usize {
        self.regions.iter().map(|d| d.end() as usize).max().unwrap_or(HEADER_SIZE)
    }

    /// Everything [`LayoutError`] lists, against a window of `len` bytes.
    pub fn check(&self, len: usize) -> Result<(), LayoutError> {
        for (i, d) in self.regions.iter().enumerate() {
            let r = Region::ALL[i];
            if d.count != r.count() {
                return Err(LayoutError::Count(r));
            }
            if !(d.off as usize).is_multiple_of(ALIGN) || !(d.stride as usize).is_multiple_of(ALIGN) {
                return Err(LayoutError::Align(r));
            }
            if (d.off as usize) < HEADER_SIZE || d.end() > len as u64 {
                return Err(LayoutError::Bounds(r));
            }
            let ok = match r.kind() {
                Kind::Seq(size) => d.stride as usize >= size,
                Kind::Ring => {
                    d.cap.is_power_of_two()
                        && (64..=1 << 30).contains(&d.cap)
                        && d.stride as u64 >= RING_CTL as u64 + d.cap as u64
                }
                Kind::Flight => {
                    d.cap.is_power_of_two() && d.stride as u64 >= FLIGHT_CTL as u64 + d.cap as u64 * RECORD as u64
                }
                Kind::Plain => d.cap as u64 <= d.stride as u64 && d.cap > 0,
            };
            if !ok {
                return Err(LayoutError::Size(r));
            }
        }
        for (i, a) in self.regions.iter().enumerate() {
            for (j, b) in self.regions.iter().enumerate().skip(i + 1) {
                if (a.off as u64) < b.end() && (b.off as u64) < a.end() {
                    return Err(LayoutError::Overlap(Region::ALL[i], Region::ALL[j]));
                }
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_standard_layout_fits_the_window_and_passes_its_own_check() {
        let l = Layout::standard();
        assert_eq!(l.check(WINDOW_SIZE), Ok(()));
        // Room to grow: the standard regions take well under half.
        assert!(l.end() < WINDOW_SIZE / 2, "{}", l.end());
        assert_eq!(TRACE_RECORDS, 1 << 21);
    }

    #[test]
    fn a_bad_table_is_refused_naming_the_region() {
        let base = Layout::standard();
        let mut l = base;
        l.regions[Region::Log as usize].cap = 1000;
        assert_eq!(l.check(WINDOW_SIZE), Err(LayoutError::Size(Region::Log)));
        let mut l = base;
        l.regions[Region::Scratch as usize].off = (WINDOW_SIZE - 4096) as u32;
        assert_eq!(l.check(WINDOW_SIZE), Err(LayoutError::Bounds(Region::Scratch)));
        let mut l = base;
        l.regions[Region::Panel as usize].off = 0;
        assert_eq!(l.check(WINDOW_SIZE), Err(LayoutError::Bounds(Region::Panel)));
        let mut l = base;
        l.regions[Region::Tap as usize].off += 8;
        assert_eq!(l.check(WINDOW_SIZE), Err(LayoutError::Align(Region::Tap)));
        let mut l = base;
        l.regions[Region::CtlReq as usize].count = 9;
        assert_eq!(l.check(WINDOW_SIZE), Err(LayoutError::Count(Region::CtlReq)));
        let mut l = base;
        l.regions[Region::Speaker as usize].off = l.regions[Region::Log as usize].off;
        assert!(matches!(l.check(WINDOW_SIZE), Err(LayoutError::Overlap(_, _))));
        // A window too small for the table.
        assert!(base.check(base.end() - 64).is_err());
    }
}
