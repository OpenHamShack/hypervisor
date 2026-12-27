//! The driver's register sequence, generic over the bus and the clock so
//! the host tests run it against `fake.rs` and the renderer runs it
//! against the Pi 400's MMIO.
//!
//! The sibling kernel's libs/v3d42 driver.rs at d5b5266ca, less what needs a heap
//! or the GPU's MMU, which the renderer leaves off (V3D 4.2 then reads
//! ARM physical addresses, and all of our GPU memory is one contiguous
//! region): the register scan, the dump and the MMU calls. Every step returns what the hardware said; nothing
//! waits for ever.
//!
//! The order of a job is Mesa's simulator back end's
//! (`v3dx_simulator.c`, submit_cl): note the frame counter, start the
//! render thread at the list's start and end, wait for the counter to
//! move. Mesa starts it through the 4.2 queue registers (CT1QBA/CT1QEA);
//! we have only the 2.1 pair (CT1CA/CT1EA, regs.rs) and write those as
//! the Zero's driver does: current address first, then the end address,
//! which on 2.1 is what starts the thread.

use crate::ident;
use crate::regs::{core, hub};
use ::core::sync::atomic::{AtomicU32, Ordering};

/// 32-bit MMIO. `probe` is a read that may fail: a kernel implements it
/// with a survivable load (trap.rs probe_read) so a scan over addresses
/// that may answer with an external abort reports rather than faults.
pub trait Mmio {
    fn read(&self, addr: usize) -> u32;
    fn write(&self, addr: usize, value: u32);
    fn probe(&self, addr: usize) -> Option<u32> {
        Some(self.read(addr))
    }
}

pub trait Clock {
    fn micros(&self) -> u64;
}

/// The registers a hung job is described by.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Snapshot {
    pub ct1cs: u32,
    pub ct1ca: u32,
    pub ct1ea: u32,
    pub pcs: u32,
    pub bfc: u32,
    pub rfc: u32,
}

pub fn snapshot(bus: &impl Mmio, core_base: usize) -> Snapshot {
    let r = |off| bus.read(core_base + off);
    Snapshot { ct1cs: r(core::CT1CS), ct1ca: r(core::CT1CA), ct1ea: r(core::CT1EA), pcs: r(core::PCS), bfc: r(core::BFC), rfc: r(core::RFC) }
}

/// A finished render: how long it took and the counters before and after.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rendered {
    pub micros: u64,
    pub rfc_before: u32,
    pub rfc_after: u32,
    pub after: Snapshot,
}

/// A render that did not finish within the timeout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hung {
    pub micros: u64,
    pub before: Snapshot,
    pub after: Snapshot,
}

/// Start the render thread on `start..end` and wait for RFC to move.
/// `yield_` is called between polls so a kernel can let other threads
/// run; it returns nothing.
pub fn render(bus: &impl Mmio, clock: &impl Clock, core_base: usize, start: u32, end: u32, timeout_us: u64, mut yield_: impl FnMut()) -> Result<Rendered, Hung> {
    let before = snapshot(bus, core_base);
    let rfc0 = before.rfc & 0xFF;
    bus.write(core_base + core::CT1CS, core::CS_RESET);
    bus.write(core_base + core::CT1CA, start);
    let t0 = clock.micros();
    bus.write(core_base + core::CT1EA, end);
    loop {
        let now = clock.micros();
        let rfc = bus.read(core_base + core::RFC) & 0xFF;
        if rfc != rfc0 {
            let after = snapshot(bus, core_base);
            return Ok(Rendered { micros: now - t0, rfc_before: rfc0, rfc_after: rfc, after });
        }
        if now - t0 > timeout_us {
            let after = snapshot(bus, core_base);
            bus.write(core_base + core::CT1CS, core::CS_RESET);
            return Err(Hung { micros: now - t0, before, after });
        }
        yield_();
    }
}

/// The identity words of both blocks, raw, for the log.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Identity {
    pub hub_ident: [u32; 4],
    pub core_ident: [u32; 3],
    pub core: ident::Core,
    pub hub: ident::Hub,
}

/// `hub_ident` is the address of the "VHUB" word (IDENT0).
pub fn identify(bus: &impl Mmio, hub_ident: usize, core_base: usize) -> Option<Identity> {
    let h = |off| bus.read(hub_ident - hub::IDENT0 + off);
    let c = |off| bus.read(core_base + off);
    let hub_ident = [h(hub::IDENT0), h(hub::IDENT1), h(hub::IDENT2), h(hub::IDENT3)];
    let core_ident = [c(core::IDENT0), c(core::IDENT1), c(core::IDENT2)];
    if !ident::is_hub_magic(hub_ident[0]) {
        return None;
    }
    let core = ident::Core::decode(core_ident[0], core_ident[1])?;
    Some(Identity { hub_ident, core_ident, core, hub: ident::Hub::decode(hub_ident[1], hub_ident[2], hub_ident[3]) })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fake::{Fake, Ticks};

    #[test]
    fn identify_decodes_both_blocks() {
        let f = Fake::pi4(0xFEC0_0000);
        let id = identify(&f, 0xFEC0_0008, 0xFEC0_4000).unwrap();
        assert_eq!(id.core.version, 42);
        assert_eq!(id.hub.revision, 3);
        assert_eq!(id.core_ident[0] & ident::MAGIC_MASK, ident::MAGIC);
    }

    #[test]
    fn render_writes_the_thread_and_sees_the_frame_counter() {
        let f = Fake::pi4(0xFEC0_0000);
        let c = Ticks::default();
        let r = render(&f, &c, 0xFEC0_4000, 0x100, 0x180, 1000, || {}).unwrap();
        assert_eq!(r.rfc_after, r.rfc_before + 1);
        assert_eq!(r.after.ct1ca, 0x180);
        assert_eq!(f.writes(), [(0xFEC0_4000 + core::CT1CS, core::CS_RESET), (0xFEC0_4000 + core::CT1CA, 0x100), (0xFEC0_4000 + core::CT1EA, 0x180)]);
    }

    #[test]
    fn a_thread_that_never_finishes_times_out_and_is_reset() {
        let mut f = Fake::pi4(0xFEC0_0000);
        f.cle_works = false;
        let c = Ticks::default();
        let mut yields = 0;
        let e = render(&f, &c, 0xFEC0_4000, 0x100, 0x180, 50, || yields += 1).unwrap_err();
        assert!(e.micros > 50);
        assert!(yields > 0);
        assert_eq!(e.after.rfc, e.before.rfc);
        assert_eq!(f.writes().last().unwrap(), &(0xFEC0_4000 + core::CT1CS, core::CS_RESET));
    }

}

/// Invalidate the core's caches before a list runs, as the facts say a
/// driver does: the L2C cleared and enabled, the L2T flushed over the
/// whole address range, every slice cache cleared.
pub fn invalidate_caches(bus: &impl Mmio, core_base: usize) {
    let probe = CACHE_PROBE.load(Ordering::Relaxed);
    if probe & 8 == 0 {
        bus.write(core_base + core::L2CACTL, core::L2CACTL_CLEAR | core::L2CACTL_ENABLE);
    }
    l2t(bus, core_base, core::L2TCACTL_MODE_FLUSH, probe & 1 != 0);
    bus.write(core_base + core::SLCACTL, core::SLCACTL_ALL);
    if probe & 4 != 0 {
        let n = spin_clear(bus, core_base + core::SLCACTL, !0);
        SLC_POLLS.fetch_max(n, Ordering::Relaxed);
    }
}

/// An L2T operation over the whole address range, waited for when asked.
fn l2t(bus: &impl Mmio, core_base: usize, mode: u32, wait: bool) {
    bus.write(core_base + core::L2TFLSTA, 0);
    bus.write(core_base + core::L2TFLEND, !0);
    bus.write(core_base + core::L2TCACTL, core::L2TCACTL_FLUSH | mode);
    if wait {
        let n = spin_clear(bus, core_base + core::L2TCACTL, core::L2TCACTL_FLUSH);
        L2T_POLLS.fetch_max(n, Ordering::Relaxed);
    }
}

/// Reads until `reg & mask` is zero, at most a million; how many it took.
fn spin_clear(bus: &impl Mmio, reg: usize, mask: u32) -> u32 {
    let mut n = 0;
    while bus.read(reg) & mask != 0 && n < 1_000_000 {
        n += 1;
    }
    n
}

/// Board experiments on cache maintenance (`pi400 v3d scene ...
/// cache=N`), 0 in use: bit 0 wait for the L2T flush to finish, bit 1
/// clean the L2T after binning, bit 2 wait for SLCACTL to read zero,
/// bit 3 leave the L2C alone.
pub static CACHE_PROBE: AtomicU32 = AtomicU32::new(0);
/// The most reads a wait took since last cleared, for the log.
pub static L2T_POLLS: AtomicU32 = AtomicU32::new(0);
pub static SLC_POLLS: AtomicU32 = AtomicU32::new(0);

/// The binner's memory for a queued binning job: the tile allocation
/// (address, size) and the tile state's address, GPU addresses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BinMemory {
    pub tile_alloc: u32,
    pub tile_alloc_bytes: u32,
    pub tile_state: u32,
    /// The binner's overflow pool (address, bytes), or none: handed to the
    /// binner in chunks when it reports it is out of tile list memory.
    pub overflow: Option<(u32, u32)>,
}

/// Queue a binning list and wait for BFC to count it.
pub fn bin(bus: &impl Mmio, clock: &impl Clock, core_base: usize, mem: &BinMemory, start: u32, end: u32, timeout_us: u64, mut yield_: impl FnMut()) -> Result<Rendered, Hung> {
    let before = snapshot(bus, core_base);
    let bfc0 = before.bfc & 0xFF;
    invalidate_caches(bus, core_base);
    bus.write(core_base + core::BPOS, 0);
    bus.write(core_base + core::INT_CLR, core::INT_OUTOMEM | core::INT_FLDONE);
    bus.write(core_base + core::CT0QMA, mem.tile_alloc);
    bus.write(core_base + core::CT0QMS, mem.tile_alloc_bytes);
    bus.write(core_base + core::CT0QTS, core::CT0QTS_ENABLE | mem.tile_state);
    let t0 = clock.micros();
    bus.write(core_base + core::CT0QBA, start);
    bus.write(core_base + core::CT0QEA, end);
    // The overflow pool, handed over a chunk at a time when the binner
    // says it is out of tile list memory (OUTOMEM in INT_STS).
    let mut pool = mem.overflow.map(|(at, bytes)| (at, at + bytes));
    loop {
        let now = clock.micros();
        let bfc = bus.read(core_base + core::BFC) & 0xFF;
        // As for rendering: the count and the binner's done status both.
        if bfc != bfc0 && bus.read(core_base + core::INT_STS) & core::INT_FLDONE != 0 {
            if CACHE_PROBE.load(Ordering::Relaxed) & 2 != 0 {
                l2t(bus, core_base, core::L2TCACTL_MODE_CLEAN, true);
            }
            return Ok(Rendered { micros: now - t0, rfc_before: bfc0, rfc_after: bfc, after: snapshot(bus, core_base) });
        }
        if bus.read(core_base + core::INT_STS) & core::INT_OUTOMEM != 0
            && let Some((next, end)) = pool.as_mut().filter(|(n, e)| n < e) {
            let chunk = OVERFLOW_CHUNK.min(*end - *next);
            bus.write(core_base + core::BPOA, *next);
            bus.write(core_base + core::BPOS, chunk);
            *next += chunk;
            bus.write(core_base + core::INT_CLR, core::INT_OUTOMEM);
        }
        if now - t0 > timeout_us {
            let after = snapshot(bus, core_base);
            bus.write(core_base + core::CT0CS, core::CS_RESET);
            return Err(Hung { micros: now - t0, before, after });
        }
        yield_();
    }
}

/// How much of the overflow pool one out-of-memory answer gives.
pub const OVERFLOW_CHUNK: u32 = 256 << 10;

/// Start a render list through the queue and return at once, with the
/// frame counter it started from: a game's frame renders while the CPU
/// builds the next (`render_finished` says when it is done, by the same
/// test `render_queued` waits on).
pub fn render_start(bus: &impl Mmio, core_base: usize, start: u32, end: u32) -> u32 {
    let rfc0 = bus.read(core_base + core::RFC) & 0xFF;
    invalidate_caches(bus, core_base);
    bus.write(core_base + core::INT_CLR, core::INT_FRDONE);
    bus.write(core_base + core::CT1QBA, start);
    bus.write(core_base + core::CT1QEA, end);
    rfc0
}

/// Whether the render `render_start` began has finished.
pub fn render_finished(bus: &impl Mmio, core_base: usize, rfc0: u32) -> bool {
    bus.read(core_base + core::RFC) & 0xFF != rfc0 && bus.read(core_base + core::INT_STS) & core::INT_FRDONE != 0
}

/// Queue a render list through CT1QBA/CT1QEA (4.2's way; `render` is
/// the 2.1 way, which also works) and wait for RFC.
pub fn render_queued(bus: &impl Mmio, clock: &impl Clock, core_base: usize, start: u32, end: u32, timeout_us: u64, mut yield_: impl FnMut()) -> Result<Rendered, Hung> {
    let before = snapshot(bus, core_base);
    let rfc0 = before.rfc & 0xFF;
    invalidate_caches(bus, core_base);
    // Done is RFC moving *and* the frame-done status: RFC alone moved
    // while tiles were still being written. Read straight after it, the
    // frame of the piano room showed some sixty tiles that changed from
    // run to run (14 Nov), and the next frame's binner overwrote tile
    // lists the renderer had not finished reading.
    bus.write(core_base + core::INT_CLR, core::INT_FRDONE);
    let t0 = clock.micros();
    bus.write(core_base + core::CT1QBA, start);
    bus.write(core_base + core::CT1QEA, end);
    loop {
        let now = clock.micros();
        let rfc = bus.read(core_base + core::RFC) & 0xFF;
        if rfc != rfc0 && bus.read(core_base + core::INT_STS) & core::INT_FRDONE != 0 {
            return Ok(Rendered { micros: now - t0, rfc_before: rfc0, rfc_after: rfc, after: snapshot(bus, core_base) });
        }
        if now - t0 > timeout_us {
            let after = snapshot(bus, core_base);
            bus.write(core_base + core::CT1CS, core::CS_RESET);
            return Err(Hung { micros: now - t0, before, after });
        }
        yield_();
    }
}

#[cfg(test)]
mod stage2_tests {
    use super::*;
    use crate::fake::{Fake, Ticks};
    
    #[test]
    fn bin_then_render_through_the_queues() {
        let f = Fake::pi4(0xFEC0_0000);
        let c = Ticks::default();
        let core = 0xFEC0_4000;
        let mem = BinMemory { tile_alloc: 0x0100_0000, tile_alloc_bytes: 0x12000, tile_state: 0x0102_0000, overflow: None };
        let b = bin(&f, &c, core, &mem, 0x0100_8000, 0x0100_8040, 1000, || {}).unwrap();
        assert_eq!(b.rfc_after, b.rfc_before + 1);
        let w = f.writes();
        assert!(w.contains(&(core + core::CT0QMA, 0x0100_0000)));
        assert!(w.contains(&(core + core::CT0QMS, 0x12000)));
        assert!(w.contains(&(core + core::CT0QTS, core::CT0QTS_ENABLE | 0x0102_0000)));
        assert!(w.contains(&(core + core::SLCACTL, core::SLCACTL_ALL)));
        assert!(w.contains(&(core + core::BPOS, 0)));
        let r = render_queued(&f, &c, core, 0x0100_9000, 0x0100_9400, 1000, || {}).unwrap();
        assert_eq!(r.rfc_after, r.rfc_before + 1);
        assert_eq!(f.read(core + core::CT1CA), 0x0100_9400);
    }

    /// A binner out of tile list memory is fed the overflow pool, a chunk
    /// per out-of-memory signal, and nothing past the pool's end.
    #[test]
    fn an_out_of_memory_binner_gets_the_pool_in_chunks() {
        let mut f = Fake::pi4(0xFEC0_0000);
        f.cle_works = false;
        let core = 0xFEC0_4000;
        // The signal stays raised in the model (it does not model a
        // clear), so the driver hands over the whole pool, then waits.
        f.write(core + core::INT_STS, core::INT_OUTOMEM);
        let mem = BinMemory { tile_alloc: 0x0100_0000, tile_alloc_bytes: 0x12000, tile_state: 0x0102_0000, overflow: Some((0x0200_0000, 3 * OVERFLOW_CHUNK - 4096)) };
        bin(&f, &Ticks::default(), core, &mem, 0x0100_8000, 0x0100_8040, 50, || {}).unwrap_err();
        let w = f.writes();
        let given: Vec<(u32, u32)> = w.iter().enumerate().filter(|(_, (a, _))| *a == core + core::BPOA).map(|(i, (_, v))| (*v, w[i + 1].1)).collect();
        assert_eq!(given, [(0x0200_0000, OVERFLOW_CHUNK), (0x0200_0000 + OVERFLOW_CHUNK, OVERFLOW_CHUNK), (0x0200_0000 + 2 * OVERFLOW_CHUNK, OVERFLOW_CHUNK - 4096)]);
    }

    #[test]
    fn a_binner_that_never_finishes_is_reset() {
        let mut f = Fake::pi4(0xFEC0_0000);
        f.cle_works = false;
        let c = Ticks::default();
        let core = 0xFEC0_4000;
        let mem = BinMemory { tile_alloc: 0x0100_0000, tile_alloc_bytes: 0x12000, tile_state: 0x0102_0000, overflow: None };
        let e = bin(&f, &c, core, &mem, 0x0100_8000, 0x0100_8040, 50, || {}).unwrap_err();
        assert_eq!(e.after.bfc, e.before.bfc);
        assert_eq!(f.writes().last().unwrap(), &(core + core::CT0CS, core::CS_RESET));
    }
}
