//! Guest identity and identity-mapped memory. Backing belongs to the caller;
//! there is no process-wide IPA map. CPU, DMA, graphics and diagnostics must
//! use the same descriptor as the currently installed guest.
use crate::mmio::{BusMap, GuestMem};
use crate::stage2::{PAGE, SharedPages};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct GuestId(pub u8);

/// Eight-bit VMIDs work on both supported hosts. Live guests need distinct
/// IDs; recycling one requires invalidating that VMID before re-entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VmId(pub u8);
impl VmId {
    pub fn vttbr(self, tables: &crate::stage2::Tables) -> u64 {
        (self.0 as u64) << 48 | tables.l1_addr()
    }
}

/// Assembly ABI: TPIDR_EL2 points to a core context whose first field is
/// this state. The vector owns it while running; Rust reads it only at
/// exits with exceptions masked. LOG is 16 for fast-check, zero otherwise.
#[repr(C)]
pub struct FastState<const LOG: usize> {
    pub cpacr: u64,
    pub log: [[u64; 8]; LOG],
}
impl<const LOG: usize> FastState<LOG> {
    pub const fn new() -> Self {
        Self {
            cpacr: 0,
            log: [[0; 8]; LOG],
        }
    }
}

#[derive(Clone, Copy)]
pub struct GuestRam<'a> {
    pub map: BusMap<'a>,
    shared: &'a [SharedPages<'a>],
}
impl<'a> GuestRam<'a> {
    /// # Safety
    /// Every described PA must be identity-mapped, valid for the descriptor's
    /// lifetime and owned by this guest (or explicitly shared). The caller
    /// serializes CPU/host bus masters and implements shared-memory barriers.
    pub const unsafe fn new(map: BusMap<'a>, shared: &'a [SharedPages<'a>]) -> Self {
        Self { map, shared }
    }

    pub fn pa(&self, addr: u32, len: usize, write: bool) -> Result<u64, ()> {
        for s in self.shared {
            if let Some(pa) = s.pa(addr as u64, len) {
                return Ok(pa);
            }
            // A partial/cross-boundary shared access must never fall through
            // to a private alias.
            if (addr as u64) < s.end() && (addr as u64).saturating_add(len as u64) > s.ipa {
                return Err(());
            }
        }
        self.map.pa(addr, len, write).ok_or(())
    }

    fn span(&self, addr: u32, len: usize) -> usize {
        if self
            .shared
            .iter()
            .any(|s| (addr as u64) >= s.ipa && (addr as u64) < s.end())
        {
            len.min((PAGE - addr as u64 % PAGE) as usize)
        } else {
            len
        }
    }
}
impl GuestMem for GuestRam<'_> {
    fn read(&mut self, mut addr: u32, mut buf: &mut [u8]) -> Result<(), ()> {
        if buf.is_empty() {
            self.pa(addr, 0, false)?;
        }
        while !buf.is_empty() {
            let n = self.span(addr, buf.len());
            let pa = self.pa(addr, n, false)?;
            unsafe { core::ptr::copy_nonoverlapping(pa as *const u8, buf.as_mut_ptr(), n) };
            buf = &mut buf[n..];
            if !buf.is_empty() {
                addr = addr.checked_add(n as u32).ok_or(())?;
            }
        }
        Ok(())
    }
    // Not inlined under write-watch: `caller()` must run first in its own
    // frame for x30 to be this function's return address.
    #[cfg_attr(feature = "write-watch", inline(never))]
    fn write(&mut self, addr: u32, buf: &[u8]) -> Result<(), ()> {
        let caller = crate::mmio::bus_watch::caller();
        let r = self.write_inner(addr, buf);
        self.publish_fetch(addr, buf.len());
        crate::mmio::bus_watch::note(addr, buf.len(), caller);
        r
    }
    #[cfg_attr(feature = "write-watch", inline(never))]
    fn copy(&mut self, dst: u32, src: u32, len: usize, buf: &mut [u8]) -> Result<(), ()> {
        let caller = crate::mmio::bus_watch::caller();
        let r = self.copy_inner(dst, src, len, buf);
        self.publish_fetch(dst, len);
        crate::mmio::bus_watch::note(dst, len, caller);
        r
    }
}
impl GuestRam<'_> {
    /// A bus master's bytes landing in code the guest is running from
    /// with its instruction cache off: no stage-2 fault sees them, so
    /// publish them to instruction fetches here (fetchcoh). One flag test
    /// otherwise.
    #[inline(always)]
    fn publish_fetch(&self, addr: u32, len: usize) {
        #[cfg(target_arch = "aarch64")]
        crate::fetchcoh::PAGES.bus_wrote(addr, len, |a, n| {
            if let Ok(pa) = self.pa(a, n, false) {
                crate::arch::sync_icache_range(pa, n as u64);
            }
        });
        #[cfg(not(target_arch = "aarch64"))]
        let _ = (addr, len);
    }
    fn write_inner(&mut self, mut addr: u32, mut buf: &[u8]) -> Result<(), ()> {
        if buf.is_empty() {
            self.pa(addr, 0, true)?;
        }
        while !buf.is_empty() {
            let n = self.span(addr, buf.len());
            let pa = self.pa(addr, n, true)?;
            unsafe { core::ptr::copy_nonoverlapping(buf.as_ptr(), pa as *mut u8, n) };
            buf = &buf[n..];
            if !buf.is_empty() {
                addr = addr.checked_add(n as u32).ok_or(())?;
            }
        }
        Ok(())
    }
    fn copy_inner(&mut self, dst: u32, src: u32, len: usize, buf: &mut [u8]) -> Result<(), ()> {
        if let (Ok(s), Ok(d)) = (self.pa(src, len, false), self.pa(dst, len, true)) {
            unsafe { core::ptr::copy(s as *const u8, d as *mut u8, len) };
            return Ok(());
        }
        // Non-contiguous shared pages: the trait's bounce preserves overlap.
        let buf = buf.get_mut(..len).ok_or(())?;
        self.read(src, buf)?;
        self.write_inner(dst, buf)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn fast_path_abi_and_core_isolation() {
        assert_eq!(core::mem::offset_of!(FastState<16>, cpacr), 0);
        assert_eq!(core::mem::offset_of!(FastState<16>, log), 8);
        let mut cores = [FastState::<16>::new(), FastState::<16>::new()];
        // The same stores as sync32, through the installed core's pointer.
        let run = |s: &mut FastState<16>, value| unsafe {
            let p = s as *mut FastState<16>;
            core::ptr::write_volatile(&raw mut (*p).log[0][0], value);
            core::ptr::write_volatile(&raw mut (*p).cpacr, 1);
        };
        run(&mut cores[0], 42);
        assert_eq!(cores[1].cpacr, 0);
        assert_eq!(cores[1].log[0][0], 0);
        run(&mut cores[1], 99);
        assert_eq!(cores[0].log[0][0], 42);
        assert_eq!(cores[1].log[0][0], 99);
    }

    /// A bus master's write, and a copy, reach the write-watch hook after
    /// the bytes are in RAM, with the tag the master set: what hv's
    /// test-ramwatch relies on to see DMA that no watchpoint can.
    #[cfg(feature = "write-watch")]
    #[test]
    fn bus_writes_reach_the_write_watch_hook() {
        use crate::mmio::bus_watch;
        use std::sync::Mutex;
        static SEEN: Mutex<Vec<(u32, usize, u32, u8)>> = Mutex::new(Vec::new());
        static mut BACK: [u8; 64] = [0; 64];
        fn hook(addr: u32, len: usize, _caller: usize, tag: u32) {
            let first = unsafe { (*(&raw const BACK))[(addr - 0x2000_0000) as usize] };
            SEEN.lock().unwrap().push((addr, len, tag, first));
        }
        let pa = (&raw mut BACK) as u64;
        let map = BusMap { ram: (0x2000_0000, 64, pa), flash: (0, 0, 0), ext: &[], ext_pa: 0, ext_align: 1 };
        let mut ram = unsafe { GuestRam::new(map, &[]) };
        bus_watch::set_hook(hook);
        bus_watch::master(0x105);
        ram.write(0x2000_0010, &[7, 8]).unwrap();
        bus_watch::master(0);
        ram.copy(0x2000_0020, 0x2000_0010, 2, &mut [0; 2]).unwrap();
        assert_eq!(*SEEN.lock().unwrap(), [(0x2000_0010, 2, 0x105, 7), (0x2000_0020, 2, 0, 7)]);
    }
}
