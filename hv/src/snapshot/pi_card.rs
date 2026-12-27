//! Exclusive core-0 EMMC2 binding for the standalone snapshot profile.
use crate::host::{
    emmc2::{self, Emmc2},
    mbox,
};
use cardstore::ops::Disk;
use hv_core::{arch, snapshot::Result};
struct Bus;
static BUS: Bus = Bus;
impl emmc2::Bus for Bus {
    fn read(&self, a: usize) -> u32 {
        unsafe { core::ptr::read_volatile(a as *const u32) }
    }
    fn write(&self, a: usize, v: u32) {
        unsafe { core::ptr::write_volatile(a as *mut u32, v) }
    }
}
struct Clock;
static CLOCK: Clock = Clock;
impl emmc2::Clock for Clock {
    fn micros(&self) -> u64 {
        ((arch::cntpct_el0() as u128 * 1_000_000) / arch::cntfrq_el0() as u128) as u64
    }
}
pub(super) struct Sd {
    host: Emmc2<'static, Bus, Clock>,
    card: emmc2::Card,
}
pub(super) fn open() -> Result<Sd> {
    let hz = mbox::call(0x0003_0002, [12, 0, 0])
        .map(|v| v[1])
        .unwrap_or(0);
    let (mut host, _) = Emmc2::new(&BUS, &CLOCK, emmc2::EMMC2, hz)?;
    let card = host.identify()?;
    Ok(Sd { host, card })
}
impl Disk for Sd {
    fn sectors(&self) -> u64 {
        self.card.sectors
    }
    fn read(&mut self, s: u64, b: &mut [u8]) -> Result<()> {
        self.host.read_sectors(&self.card, s, b)
    }
    fn write(&mut self, s: u64, b: &[u8]) -> Result<()> {
        self.host.write_sectors(&self.card, s, b)
    }
    fn pet(&mut self) {
        crate::host::watchdog::arm(15);
    }
}
