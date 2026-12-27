//! What a firmware try needs of the hypervisor (tools/fw_try,
//! notes/fwtry.md): the boot flash writable by the firmware's own flash
//! driver, an SD card in the radio's slot, the guest's watchdog reset
//! restarting the radio in place, and the run's state published to the
//! network core's control port.
//!
//! **The flash.** SPIBSC0's flash part is given the XIP window's backing
//! (rza1 spibsc.rs), so the radio's SD-card updater erases and programs
//! the same bytes the guest boots from. What it did is in the report at the
//! end (`report`) and on the control port (`info`, `read flash`).
//!
//! **The SD card** is a RAM disk at `memmap::SD_CARD`, written from the build host
//! (`write sd`) and inserted on request (`sd insert`), as a user puts a
//! card in. It survives the guest's own restarts, as a card in the slot
//! does.
//!
//! **The guest's watchdog reset.** The updaters end by letting the RZ/A1's
//! watchdog overflow; on the radio that resets the chip, the bootstrap
//! reads the slot marker the updater just wrote and boots the new image.
//! Before this the run stopped there ("restarting the guest in place is
//! not built yet"). MAIN peripherals return to reset state. On IC-9700
//! external Parts and the device clock survive (SUB, FPGA, CPLD, DSP,
//! front, RTC, EEPROM); other radios retain the existing Board rebuild.
//! The watchdog's WRCSR is kept (WOVF
//! says why the chip restarted), RAM and the external SDRAM kept (a
//! warm reset keeps them, which is what the IC-7300's "Fup_AutoEnd_3765"
//! marker in RAM relies on), the flash as the updater left it, the
//! EEPROMs as the firmware last wrote them, the card still in the slot and
//! the RTC still running. The CPU starts again at the reset vector in SVC
//! mode with its MMU off, and the boot is timed and reported like the
//! first one.
//!
//! The rest of the hypervisor's state for a run (stage 2, the GIC's
//! virtual interface, the renderer, the network) is the Pi's, not the
//! radio's, and carries on.
                                                                                                  #[cfg(feature = "pi400")]                                   use crate::host as bcm2710;
use crate::{Phase, Vm, now, radio};
use bcm2710::memmap::{SD_CARD, BOOT_STAGING};
use bcm2710_net::ctl;
use core::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use hv_core::arch;
use hv_core::stage2::{Attr, Mem};
use rza1::sdcard::{BLOCK, BlockDevice};
use hv_core::vcpu::Frame;

const _: () = assert!(bcm2710_net::ctl::BOOT_STAGING == BOOT_STAGING.start, "the control port stages where memmap says");

macro_rules! println {
    ($($arg:tt)*) => {{ bcm2710::uart::print_line(format_args!($($arg)*)); }};
}

/// The SD card's blocks in RAM.
struct RamDisk {
    blocks: u32,
}

impl RamDisk {
    fn bytes(&self) -> &'static mut [u8] {
        unsafe { core::slice::from_raw_parts_mut(SD_CARD.start as *mut u8, self.blocks as usize * BLOCK) }
    }
}

impl BlockDevice for RamDisk {
    fn blocks(&self) -> u32 {
        self.blocks
    }
    fn read(&mut self, lba: u32, buf: &mut [u8; BLOCK]) -> Result<(), ()> {
        let o = lba as usize * BLOCK;
        buf.copy_from_slice(self.bytes().get(o..o + BLOCK).ok_or(())?);
        Ok(())
    }
    fn write(&mut self, lba: u32, buf: &[u8; BLOCK]) -> Result<(), ()> {
        let o = lba as usize * BLOCK;
        self.bytes().get_mut(o..o + BLOCK).ok_or(())?.copy_from_slice(buf);
        Ok(())
    }
}

/// SDHI polls this medium while the guest CPU continues to run. Core 3's
/// slow host-card I/O never holds core 0 away from the RX DMA/timer interrupts.
#[cfg(all(any(feature = "ic705", feature = "ic7610", feature = "ic9700"), feature = "sd-image"))]
struct ImageDisk { blocks: u32, read_only: bool, io: bcm2710_net::sdimage::Client }
#[cfg(all(any(feature = "ic705", feature = "ic7610", feature = "ic9700"), feature = "sd-image"))]
impl BlockDevice for ImageDisk {
    fn blocks(&self) -> u32 { self.blocks }
    fn read_only(&self) -> bool { self.read_only }
    fn cancel(&mut self) { self.io.cancel(); }
    // This medium requires the controller's asynchronous sector interface.
    fn read(&mut self, _: u32, _: &mut [u8; BLOCK]) -> Result<(), ()> { Err(()) }
    fn write(&mut self, _: u32, _: &[u8; BLOCK]) -> Result<(), ()> { Err(()) }
    fn poll_read(&mut self, lba: u32, buf: &mut [u8; BLOCK]) -> core::task::Poll<Result<(), ()>> {
        self.io.poll(&bcm2710_net::sdimage::IO, bcm2710_net::sdimage::Request::new(bcm2710_net::sdimage::READ, lba), arch::cntpct_el0(), 5 * arch::cntfrq_el0()).map(|r| {
            let r = r.map_err(|_| ())?; r.result.map_err(|_| ())?; *buf = r.data; Ok(())
        })
    }
    fn poll_write(&mut self, lba: u32, buf: &[u8; BLOCK]) -> core::task::Poll<Result<(), ()>> {
        let mut r = bcm2710_net::sdimage::Request::new(bcm2710_net::sdimage::WRITE, lba); r.data = *buf;
        self.io.poll(&bcm2710_net::sdimage::IO, r, arch::cntpct_el0(), 5 * arch::cntfrq_el0()).map(|r| r.map_err(|_| ())?.result.map(|_| ()).map_err(|_| ()))
    }
}

/// Open once after core 3 is ready, without blocking the guest while the FAT
/// chain is walked. The updater's manually inserted RAM card takes priority.
#[cfg(all(any(feature = "ic705", feature = "ic7610", feature = "ic9700"), feature = "sd-image"))]
fn image_card(vm: &mut Vm) {
    use bcm2710_net::sdimage::{self, IO};
    if !sdimage::READY.load(Ordering::Acquire) { return; }
    if !storage().image_tried.swap(true, Ordering::Relaxed) {
        if vm.board.soc.dev.sdhi0.card().is_some() { return; }
        let mut request = sdimage::Request::new(sdimage::OPEN, 0);
        #[cfg(feature = "ic7610")] { request.card = sdimage::Card::Ic7610; }
        #[cfg(feature = "ic9700")] { request.card = sdimage::Card::Ic9700; }
        if IO.begin(request).is_err() { return; }
        let open_seconds = if cfg!(any(feature = "ic7610", feature = "ic9700")) { 120 } else { 5 };
        storage().image_until.store(arch::cntpct_el0() + open_seconds * vm.freq, Ordering::Relaxed);
        return;
    }
    let until = storage().image_until.load(Ordering::Relaxed);
    if until == 0 { return; }
    if let Some(r) = IO.response() {
        storage().image_until.store(0, Ordering::Relaxed);
        if vm.board.soc.dev.sdhi0.card().is_some() { return; }
        match r.result {
            Ok(blocks) => {
                let d = unsafe { &mut *storage().image_disk.get() };
                d.blocks = blocks; d.read_only = r.read_only;
                vm.board.soc.dev.sdhi0.insert(d);
                // read/write sd addresses the updater's different RAM medium.
                ctl::SD_RAM.set(0, 0);
                ctl::SD_STATE.store(ctl::SD_IN | blocks, Ordering::Release);
                update_sdhi(vm);
                println!("sd: {} inserted: {blocks} sectors, read-only={}", r.card.path(), r.read_only);
            }
            Err(e) => println!("sd: {} unavailable: {}; slot empty", r.card.path(), e.describe()),
        }
    } else if arch::cntpct_el0() >= until {
        IO.poison(); storage().image_until.store(0, Ordering::Relaxed);
        println!("sd: card worker timed out; slot empty");
    }
}

fn clean(addr: usize, len: usize) {
    arch::dc_civac_range(addr as u64, len as u64);
}

fn flash() -> &'static mut [u8] {
    unsafe { core::slice::from_raw_parts_mut(crate::flash_pa() as *mut u8, radio::SOC.flash_size as usize) }
}

/// A v2 standby image explicitly names its STBY record in the descriptor;
/// The payload address is validated against its descriptor.




pub fn standby_if_asked() {
    let layout = crate::image_layout();
    if layout.kind != cardstore::image::STANDBY { return; }
    let image = unsafe { core::slice::from_raw_parts(cardstore::image::LOAD as *const u8, layout.len) };
    cardstore::image::validate(image, cardstore::image::STANDBY).unwrap_or_else(|why| crate::halt(why));
    let at = cardstore::image::LOAD + layout.payload;
    let hdr = unsafe { core::slice::from_raw_parts(at as *const u32, 4) };
    if hdr[0] != u32::from_le_bytes(*b"IHVX") || hdr[3] != u32::from_le_bytes(*b"STBY") || hdr[1] as usize > 64 {
        return;
    }
    let tag = unsafe { core::slice::from_raw_parts((at + 16) as *const u8, hdr[1] as usize) };
    if hv_core::crc32::update(0, tag) != hdr[2] || !tag.iter().all(|&b| b.is_ascii_alphanumeric() || b"._-".contains(&b)) {
        return;
    }
    println!("icom-hv: image {}", core::str::from_utf8(tag).unwrap_or("?"));
    println!("icom-hv: standby: no radio; waiting for an image on the control port (tcp {})", ctl::CTL_PORT);
    ctl::TAG.set(tag);
    ctl::RADIO.set(radio::NAME.as_bytes());
    crate::netlink::start();
    crate::hold()
}

/// At start, once the board exists: the flash behind SPIBSC0, and the
/// control port's view of this run.
pub fn start(vm: &mut Vm, tag: &[u8], unix_time: i64) {
    storage().unix_at_start.store(unix_time as u64, Ordering::Relaxed);
    storage().t_start.store(now(), Ordering::Relaxed);
    vm.board.soc.dev.spibsc0.attach(flash(), radio::SOC.flash_part, clean);
    ctl::TAG.set(tag);
    ctl::RADIO.set(radio::NAME.as_bytes());
    ctl::FLASH.set(crate::flash_pa() as usize, radio::SOC.flash_size as usize);
    ctl::RAM.set(crate::ram_pa() as usize, radio::SOC.ram_size as usize);
    if let Some(&(_, size)) = radio::EXT_RAM.first() {
        ctl::EXT.set(crate::guest().memory.map.ext_pa as usize, size as usize);
    }
    #[cfg(feature="net")]
    bcm2710_net::rtos::register(0,rza1::map::RAM_BASE,crate::ram_pa() as usize,radio::SOC.ram_size as usize);
    // A standalone card starts blank: RAM keeps whatever the last run left
    // across the Pi's reset, and a client then needs to send only the
    // card's non-zero blocks (a FAT32 card is mostly zeros).


    #[cfg(feature = "qemu-sd")]
    let preloaded = preloaded_card();
    #[cfg(not(feature = "qemu-sd"))]
    let preloaded: Option<u32> = None;
    if preloaded.is_none() {
        unsafe { core::ptr::write_bytes(SD_CARD.start as *mut u8, 0, SD_CARD.end - SD_CARD.start) };
    }
    ctl::SD_RAM.set(SD_CARD.start, SD_CARD.end - SD_CARD.start);
    ctl::SD_REQUEST.store(0, Ordering::Release);
    ctl::SD_STATE.store(ctl::SD_OUT, Ordering::Release);
    if let Some(blocks) = preloaded {
        assert!(sd_insert(vm, blocks));
    }
    publish(vm);
}

/// QEMU's generic loader puts the raw card in SD_CARD and its descriptor
/// at BOOT_STAGING.start before reset. Consume the descriptor once; guest
/// watchdog resets reuse the attached medium and never run start again.
#[cfg(feature = "qemu-sd")]
fn preloaded_card() -> Option<u32> {
    use cardstore::ram_sd::{self, HEADER};
    let mut header = [0; HEADER];
    unsafe {
        core::ptr::copy_nonoverlapping(BOOT_STAGING.start as *const u8, header.as_mut_ptr(), HEADER);
        core::ptr::write_bytes(BOOT_STAGING.start as *mut u8, 0, HEADER);
    }
    if header == [0; HEADER] { return None; }
    let n = ram_sd::length(&header, SD_CARD.end - SD_CARD.start).unwrap_or_else(|why| crate::halt(why));
    let data = unsafe { core::slice::from_raw_parts(SD_CARD.start as *const u8, n) };
    Some(ram_sd::validate(&header, data).unwrap_or_else(|why| crate::halt(why)))
}

#[cfg(feature = "qemu-sd")]
pub fn restarts() -> u64 { storage().restarts.load(Ordering::Relaxed) }

/// The EEPROM and LCD regions and the flash counters, where they are now.
fn publish(vm: &mut Vm) {
    let e = vm.board.parts.eeprom.contents();
    ctl::EEPROM.set(e.as_ptr() as usize, e.len());
    #[cfg(not(feature = "ic7610-dual"))] if let Some((stride, plane)) = crate::lcd_readback(vm) {
        ctl::LCD_GEOM[0].store(radio::LCD_WIDTH, Ordering::Relaxed);
        ctl::LCD_GEOM[1].store(radio::LCD_HEIGHT, Ordering::Relaxed);
        ctl::LCD_GEOM[2].store(stride, Ordering::Relaxed);
        ctl::LCD.set(plane.as_ptr() as usize, (stride * radio::LCD_HEIGHT) as usize);
    }
    let log = &vm.board.soc.dev.spibsc0.log;
    ctl::FLASH_ERASES.store(log.erases, Ordering::Relaxed);
    ctl::FLASH_PROGRAMS.store(log.page_programs, Ordering::Relaxed);
}

/// From the housekeeping tick: SD requests from the network, and the
/// published state brought up to date.
pub fn tick(vm: &mut Vm) {
    // The IC-9700's EEPROM save form is refreshed only when asked; the
    // card's own saves ask when it runs from the card (board 1's `card`,
    // the Pi picker's `picked`).
    #[cfg(not(any(feature = "card", feature = "picked")))]
    vm.board.parts.eeprom.take_dirty();
    match ctl::SD_REQUEST.swap(0, Ordering::AcqRel) {
        0 => {}
        r if r & ctl::SD_INSERT != 0 => {
            if !sd_insert(vm, r & !ctl::SD_INSERT) {
                println!("fwup: SD card: already in");
            }
        }
        _ => {
            sd_eject(vm);
        }
    }
    #[cfg(all(any(feature = "ic705", feature = "ic7610", feature = "ic9700"), feature = "sd-image"))]
    image_card(vm);
    publish(vm);
}

/// Insert the RAM-backed card. The caller bounds `blocks` to its loaded
/// region; the backing bounds are checked here as well. The call is
/// synchronous, so its response means insertion has completed.
pub fn sd_insert(vm: &mut Vm, blocks: u32) -> bool {
    if blocks == 0 || blocks as usize > (SD_CARD.end - SD_CARD.start) / BLOCK
        || vm.board.soc.dev.sdhi0.card().is_some()
    {
        return false;
    }
    let d = unsafe { &mut *storage().disk.get() };
    d.blocks = blocks;
    vm.board.soc.dev.sdhi0.insert(d);
    ctl::SD_STATE.store(ctl::SD_IN | blocks, Ordering::Release);
    println!("fwup: SD card in: {blocks} blocks ({} MB)", blocks / 2048);
    update_sdhi(vm);
    true
}

/// Eject before acknowledging the request: after this returns the guest
/// cannot write sectors while the kernel saves the region to a file.
pub fn sd_eject(vm: &mut Vm) -> bool {
    let removed = vm.board.soc.dev.sdhi0.eject().is_some();
    if removed {
        println!("fwup: SD card out");
        update_sdhi(vm);
    }
    #[cfg(all(any(feature = "ic705", feature = "ic7610", feature = "ic9700"), feature = "sd-image"))]
    ctl::SD_RAM.set(SD_CARD.start, SD_CARD.end - SD_CARD.start);
    ctl::SD_STATE.store(ctl::SD_OUT, Ordering::Release);
    removed
}

/// The SDHI's card-detect lines after a card came or went.
fn update_sdhi(vm: &mut Vm) {
    let ctx = hv_core::mmio::Ctx { now_ns: crate::guest_ns(vm, now()) };
    #[cfg(feature = "ic9700")] vm.board.touch(&ctx, rza1::map::SDHI0_BASE, &mut crate::guest_ram()); #[cfg(not(feature = "ic9700"))] vm.board.soc.touch(rza1::map::SDHI0_BASE, &ctx, &mut crate::guest_ram(), &mut vm.board.parts);
}

/// The wall clock now, as the radio's RTC has it (Unix seconds).
#[cfg(feature = "picked")]
pub fn unix_now(vm: &Vm) -> i64 {
    storage().unix_at_start.load(Ordering::Relaxed) as i64 + ((now() - storage().t_start.load(Ordering::Relaxed)) / vm.freq) as i64
}

/// The guest's watchdog asked for a chip reset: restart at the end of
/// this trap.
pub fn request_restart() {
    storage().restart.store(true, Ordering::Relaxed);
}

pub fn restart_pending() -> bool {
    storage().restart.load(Ordering::Relaxed)
}

/// At the end of a trap: the chip reset, if one is due. Only the flag is
/// looked at here, on every trap; the reset itself is out of line.
#[inline(always)]
pub fn take_restart(vm: &mut Vm, f: &mut Frame) {
    if storage().restart.load(Ordering::Relaxed) {
        storage().restart.store(false, Ordering::Relaxed);
        restart(vm, f);
    }
}

/// The chip reset. Never inlined, and cold: it builds a whole SoC on the
/// stack (OpenVG alone is 330 KB), and when it was inlined into hv_trap
/// every trap paid for probing that much stack - a trap round trip went
/// from 313 ns to 31 us, and the IC-9700 booted ten times slower.
#[inline(never)]
#[cold]
fn restart(vm: &mut Vm, f: &mut Frame) { #[cfg(feature = "ic7610-dual")] if crate::display::reset_together() {
    #[cfg(feature = "picked")] crate::picked::before_reset(vm);
    crate::host::watchdog::reset();
}
    let t = now();
    let n = storage().restarts.fetch_add(1, Ordering::Relaxed) + 1;
    let up_s = (t - vm.t_entry) / vm.freq;
    println!("icom-hv: the guest's watchdog reset the chip ({} s after the last start): restart {n}, in place", up_s);
    // Before `main_watchdog_reset`/the generic branch below replace the
    // WDT model: WRCSR is what both silicon and `Wdt::reset` carry across
    // the reset, so read it from the live (pre-reset) model, not a
    // reconstructed guess. WTCSR/WTCNT do not survive to be read here -
    // the overflow that got us into this function already reset them
    // (`Wdt::sync`, manual 12.3.2/3), on silicon as much as in hv.
    let line = hv_core::crash::ResetLine {
        cause: "watchdog timeout (MAIN RZ/A1H WDT)", uptime_s: up_s, wrcsr: vm.board.soc.dev.wdt.wrcsr(t),
    };
    println!("{line}");
    // Where the guest was at the trap that saw the overflow: the task
    // that was hogging the CPU, more often than not, since a starved
    // feeder is what lets a liveness WDT run out. On 15 Dec that was
    // ohs9700's `net` task bit-banging MDIO (one trap per PIR store).
    let (sp, lr) = (f.x[hv_core::vcpu::x_index(f.spsr, 13)] as u32, f.x[hv_core::vcpu::x_index(f.spsr, 14)] as u32);
    println!("icom-hv: reset-context: guest pc {:#010x} cpsr {:#010x} sp {sp:#010x} lr {lr:#010x}", f.pc(), f.spsr as u32);
    #[cfg(all(feature = "qemu", feature = "guest-ohs"))]
    {
        crate::netlink::rf_line(format_args!("{line}"));
        crate::netlink::rf_line(format_args!("icom-hv: reset-context: guest pc {:#010x} cpsr {:#010x} sp {sp:#010x} lr {lr:#010x}",
            f.pc(), f.spsr as u32));
    }
    #[cfg(feature = "test-wdt-recovery")] crate::wdt_recovery::reset(crate::guest_ns(vm, t));
    #[cfg(feature = "test-txcheck")] crate::txcheck::reset(crate::guest_ns(vm, t));
    report(vm);
    #[cfg(feature="net")]
    bcm2710_net::rtos::invalidate(crate::guest().id.0 as usize);
    // An update ends with this restart: a radio the picker started keeps
    // the flash it now has (picked.rs).
    #[cfg(feature = "picked")]
    crate::picked::flash_check(unix_now(vm));
    #[cfg(feature = "ic9700")]
    vm.board.main_watchdog_reset();
    #[cfg(not(feature = "ic9700"))]
    {
        vm.board.parts.eeprom.take_dirty();
        let keep = unsafe { &mut *storage().eeprom_keep.get() };
        let e = vm.board.parts.eeprom.contents();
        let n_e = e.len().min(keep.len());
        keep[..n_e].copy_from_slice(&e[..n_e]);
        let card = vm.board.soc.dev.sdhi0.eject();
        vm.board.soc.dev.spibsc0.detach();
        let mut wdt = core::mem::replace(&mut vm.board.soc.dev.wdt, rza1::wdt::Wdt::new(rza1::map::P0_HZ));
        wdt.reset();
        let unix = storage().unix_at_start.load(Ordering::Relaxed) as i64 + ((t - storage().t_start.load(Ordering::Relaxed)) / vm.freq) as i64;
        unsafe { core::ptr::write(&mut vm.board, radio::board::Board::new(&keep[..n_e], unix, crate::aux_slices())) };
        vm.board.soc.dev.wdt = wdt;
        vm.board.soc.dev.spibsc0.attach(flash(), radio::SOC.flash_part, clean);
        if let Some(c) = card { vm.board.soc.dev.sdhi0.insert(c); }
    }
    crate::board_setup(vm);
    crate::netlink::restart();
    // The virtual CPU interface as a chip reset leaves the PL390's: the
    // list registers empty, no active priorities, and the new GIC model
    // told it has them (it is built as the all-model GIC). Without this
    // the Pi's first restart in place came up with the model and GICV
    // disagreeing, every trap took 95 us instead of 0.5, and the new
    // firmware never drew (24 Nov, the first SD update on the Pi 4). The
    // Zero, where it was proven, has no list registers.
    crate::lr::start(vm);
    // The CPU as it leaves reset, and the hypervisor's view of a new boot.
    crate::reset_cpu(vm);
    vm.cp15 = hv_core::cp15::Cp15::new(rza1::CORTEX_A9_R3P0);
    for (k, p) in vm.probes[..vm.n_probes].iter_mut().enumerate() {
        arch::set_breakpoint(k, 0, 0);
        p.armed = false;
        p.first = 0;
        p.hits = 0;
    }
    arch::isb();
    // Guest RAM non-executable again, as hv_main leaves it for base.dat:
    // its first fetch from RAM (ram_code) and the jump to the main image
    // (milestone) are found the same way as on the first boot.
    // Out of write-xor-execute first (phase is still Main, but the reset
    // SCTLR is not what decides here): every page RW and executable, then
    // internal RAM non-executable below.
    #[cfg(feature = "ic9700")]
    {
        vm.phase = Phase::Base;
        crate::fetch_policy(vm, true);
    }
    let s2 = unsafe { crate::guest().s2.get() };
    let xn = Attr { mem: Mem::Normal, write: true, no_exec: true };
    let ram = (radio::SOC.ram_size as u64).next_multiple_of(hv_core::stage2::BLOCK);
    s2.set_attr(rza1::map::RAM_BASE as u64, ram, xn);
    let block = (radio::MAIN_ENTRY as u64) & !(hv_core::stage2::BLOCK - 1);
    for page in (block..block + hv_core::stage2::BLOCK).step_by(hv_core::stage2::PAGE as usize) {
        if let Err(e) = s2.set_page_attr(page, xn) {
            crate::halt(e);
        }
    }
    #[cfg(feature = "ic7610")]
    crate::ic7610_ram(s2, false, true);
    arch::dc_civac_range(s2.l1_addr(), core::mem::size_of::<hv_core::stage2::Tables>() as u64);
    arch::ic_iallu();
    vm.ram_code = false;
    arch::tlbi_guest_all();
    vm.phase = Phase::Base;
    vm.lcd_dumps = 0;
    // This boot's first events and interrupt counts, timed from its own
    // main image (the report subtracted the new start from the old ones).
    vm.first_gic = None;
    vm.first_timer = None;
    vm.first_ack = None;
    vm.acks = [(0, 0, 0); 32];
    vm.lcd_first_drawn = None;
    #[cfg(feature = "ic9700")] crate::timeline::restart(crate::guest_ns(vm, now()));
    vm.lcd_changed = None;
    vm.lcd_changes = 0;
    // The crash catcher's state (main.rs's crash_checks): a restart is not
    // itself a crash, and without this the new Main phase would start with
    // the liveness timestamp still the old boot's, already more than 3 s in
    // the past by the time the new boot's first tick is sampled - an
    // instant false "apparent lock-up".
    vm.crash_watch = hv_core::crash::Watch::default();
    vm.t_entry = now();
    crate::boottimes::restart(vm.t_entry);
    // Other radios retain their existing per-boot device epoch.
    #[cfg(not(feature = "ic9700"))]
    { vm.clock = hv_core::guestclock::GuestClock::new(
        vm.freq,
        if cfg!(feature = "stolen-time") { vm.freq * crate::MAX_DEBT_MS / 1000 } else { 0 },
    );
    vm.clock.t_entry = vm.t_entry; }
    // MAIN resets; the external peers and their absolute deadlines do not.
    #[cfg(feature = "ic9700")]
    { vm.ohs_handover = Default::default(); vm.ohs_dma_reported = false; }
    vm.traps_base = crate::trap_total(vm);
    vm.next_tick = vm.t_entry + vm.freq / crate::TICK_HZ;
    *f = Frame::reset(radio::RESET_PC, hv_core::vcpu::mode::SVC);
    #[cfg(feature = "test-wdt-recovery")] crate::wdt_recovery::event("bootstrap");
    #[cfg(feature = "test-txcheck")] crate::txcheck::event("bootstrap");
    publish(vm);
    println!("icom-hv: entering guest at {:#010x}, SVC, MMU off (restart {n})", radio::RESET_PC);
    crate::arm_timer(vm);
}

/// What the firmware did to the flash, for the run's report.
pub fn report(vm: &Vm) {
    let l = &vm.board.soc.dev.spibsc0.log;
    if !l.touched() && l.refused_wel == 0 && l.refused_busy == 0 && l.wrsr == 0 && l.garbled == 0 {
        println!("fwup: flash: not written");
        return;
    }
    let to_ms = |ns: u64| ns / 1_000_000;
    println!("fwup: flash: {} erases, {} page programs ({} bytes) in {:#08x}..{:#08x}, guest {} ms to {} ms; WRSR {} (last {:#04x}); refused: {} busy, {} without WEL, {} manual-mode frames with a CMNCR the part cannot take",
             l.erases, l.page_programs, l.bytes_programmed, if l.lowest == u32::MAX { 0 } else { l.lowest }, l.highest,
             to_ms(l.first_ns.unwrap_or(0)), to_ms(l.last_ns), l.wrsr, l.wrsr_last, l.refused_busy, l.refused_wel, l.garbled);
    let mut line = crate::heapless_line();
    for (k, &(a, kb, _)) in l.erase_at.iter().take(l.erases.min(rza1::spibsc::ERASES as u32) as usize).enumerate() {
        use core::fmt::Write;
        let _ = write!(line, " {a:06x}/{kb}K");
        if line.len >= 100 || k + 1 == l.erases as usize {
            println!("fwup: erased{}", line.as_str());
            line.clear();
        }
    }
    if line.len > 0 {
        println!("fwup: erased{}", line.as_str());
    }
    let sectors: u32 = l.programmed.iter().map(|w| w.count_ones()).sum();
    println!("fwup: programmed in {sectors} of the 64 KiB sectors");
    let crc = hv_core::crc32::update(0, flash());
    println!("fwup: flash CRC now {crc:08x}");
}

pub(super) struct State {
    disk: core::cell::UnsafeCell<RamDisk>,
    #[cfg(all(any(feature = "ic705", feature = "ic7610", feature = "ic9700"), feature = "sd-image"))]
    image_disk: core::cell::UnsafeCell<ImageDisk>,
    #[cfg(all(any(feature = "ic705", feature = "ic7610", feature = "ic9700"), feature = "sd-image"))]
    image_tried: AtomicBool,
    #[cfg(all(any(feature = "ic705", feature = "ic7610", feature = "ic9700"), feature = "sd-image"))]
    image_until: AtomicU64,
    /// Serviced at trap exit, where the frame can be replaced.
    restart: AtomicBool,
    restarts: AtomicU64,
    /// Radio RTC continuity across warm restarts.
    unix_at_start: AtomicU64,
    t_start: AtomicU64,
    /// The largest radio's EEPROM save form.
    eeprom_keep: core::cell::UnsafeCell<[u8; 256 * 1024]>,
}
impl State {
    pub(super) const fn new() -> Self { Self {
        #[cfg(all(any(feature = "ic705", feature = "ic7610", feature = "ic9700"), feature = "sd-image"))]
        image_disk: core::cell::UnsafeCell::new(ImageDisk { blocks: 0, read_only: false, io: bcm2710_net::sdimage::Client::new() }),
        #[cfg(all(any(feature = "ic705", feature = "ic7610", feature = "ic9700"), feature = "sd-image"))]
        image_tried: AtomicBool::new(false),
        #[cfg(all(any(feature = "ic705", feature = "ic7610", feature = "ic9700"), feature = "sd-image"))]
        image_until: AtomicU64::new(0),
        disk: core::cell::UnsafeCell::new(RamDisk { blocks: 0 }), restart: AtomicBool::new(false), restarts: AtomicU64::new(0), unix_at_start: AtomicU64::new(0), t_start: AtomicU64::new(0), eeprom_keep: core::cell::UnsafeCell::new([0; 256 * 1024]) } }
}
fn storage() -> &'static State { &crate::guest().fwup }
