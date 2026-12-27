//! Two bounded streams. PL011 is RF (fpctl with qemu-sd), AUX is SCIF0.
//! The QEMU profile starts no network/USB driver. No CI-V framing here.
use bcm2710_net::links::Link;

pub trait Serial {
    fn receive(&mut self) -> Option<u8>;
    fn send(&mut self, byte: u8) -> bool;
    fn receive_batch(&mut self, out: &mut [u8]) -> usize {
        let mut n = 0;
        while n < out.len() {
            let Some(byte) = self.receive() else { break };
            out[n] = byte;
            n += 1;
        }
        n
    }
}
pub struct Pump {
    pending: Option<u8>,
    pub received: u64,
    pub polls: u64,
    pub max_batch: usize,
    pub rx_ticks: u64,
}
impl Pump {
    pub const fn new() -> Self {
        Self { pending: None, received: 0, polls: 0, max_batch: 0, rx_ticks: 0 }
    }
    pub fn poll<const I: usize, const O: usize>(
        &mut self,
        serial: &mut impl Serial,
        link: &Link<I, O>,
    ) {
        // Drain the entire available FIFO, publishing one batch instead of
        // doing two acquire/release operations for every serial byte.
        #[cfg(target_arch = "aarch64")]
        let rx_begin = hv_core::arch::cntpct_el0();
        self.polls += 1;
        let mut count = 0;
        let mut buf = [0; 256];
        for _ in 0..16 {
            let room = link.to_radio.free().min(buf.len());
            let n = serial.receive_batch(&mut buf[..room]);
            link.to_radio.push(&buf[..n]);
            count += n;
            if n < buf.len() { break; }
        }
        #[cfg(target_arch = "aarch64")]
        { self.rx_ticks += hv_core::arch::cntpct_el0() - rx_begin; }
        self.received += count as u64;
        self.max_batch = self.max_batch.max(count);
        for _ in 0..4096 {
            if self.pending.is_none() {
                let mut b = [0];
                if link.from_radio.pop(&mut b) == 0 {
                    break;
                }
                self.pending = Some(b[0]);
            }
            if !serial.send(self.pending.unwrap()) {
                break;
            }
            self.pending = None;
        }
    }
}

/// Parsed-byte acknowledgement and guest-clock sample. QEMU only; the Pi's
/// transport and RF wire framing remain unchanged. A dropped sample is safe:
/// counters are cumulative and the next sample releases the same credit.
#[cfg(target_arch = "aarch64")]
pub fn pace(now_ns: u64, bytes: u64) {
    use core::fmt::Write;
    struct Line { buf: [u8; 80], n: usize }
    impl core::fmt::Write for Line {
        fn write_str(&mut self, s: &str) -> core::fmt::Result {
            if self.n + s.len() > self.buf.len() { return Err(core::fmt::Error); }
            self.buf[self.n..self.n + s.len()].copy_from_slice(s.as_bytes());
            self.n += s.len();
            Ok(())
        }
    }
    static mut LAST_NS: u64 = 0;
    // Core 0 owns this state, like both serial pumps.
    unsafe {
        if now_ns.saturating_sub(LAST_NS) < 10_000_000 { return; }
        let mut line = Line { buf: [0; 80], n: 0 };
        let _ = writeln!(&mut line, "pace {} {}", bytes, now_ns);
        let out = &bcm2710_net::links::RF.from_radio;
        if out.free() >= line.n {
            out.push(&line.buf[..line.n]);
            LAST_NS = now_ns;
        }
    }
}

#[cfg(target_arch = "aarch64")]
mod hardware {
    use super::*;
    #[cfg(feature = "qemu-sd")]
    use bcm2710_net::links::FP as PRIMARY;
    #[cfg(not(feature = "qemu-sd"))]
    use bcm2710_net::links::RF as PRIMARY;
    // BCM2711 physical addresses, identity-mapped as Device memory by EL2.
    const PL011: usize = 0xfe20_1000;
    const AUX: usize = 0xfe21_5040;
    fn read(a: usize) -> u32 {
        unsafe { core::ptr::read_volatile(a as *const u32) }
    }
    fn write(a: usize, v: u32) {
        unsafe { core::ptr::write_volatile(a as *mut u32, v) }
    }
    struct Uart(bool);
    impl Serial for Uart {
        fn receive(&mut self) -> Option<u8> {
            let (base, ready) = if self.0 {
                (PL011, read(PL011 + 0x18) & 0x10 == 0)
            } else {
                (AUX, read(AUX + 0x14) & 1 != 0)
            };
            ready.then(|| read(base) as u8)
        }
        fn receive_batch(&mut self, out: &mut [u8]) -> usize {
            // One hardware FIFO per visit, even if QEMU refills it during
            // DR reads. Returning lets its backend coalesce the next read;
            // repeatedly accepting single bytes here is very expensive.
            let limit = out.len().min(if self.0 { 16 } else { 8 });
            if self.0 && read(PL011 + 0x18) & 0x40 != 0 && limit == 16 {
                for byte in &mut out[..16] { *byte = read(PL011) as u8; }
                return 16;
            }
            let mut n = 0;
            while n < limit {
                let Some(byte) = self.receive() else { break };
                out[n] = byte;
                n += 1;
            }
            n
        }
        fn send(&mut self, b: u8) -> bool {
            let (base, ready) = if self.0 {
                (PL011, read(PL011 + 0x18) & 0x20 == 0)
            } else {
                (AUX, read(AUX + 0x14) & 0x20 != 0)
            };
            if ready {
                write(base, b as u32);
            }
            ready
        }
    }
    static mut POLL_TICKS: u64 = 0;
    static mut NEXT_POLL: u64 = u64::MAX;
    pub fn deadline() -> u64 { unsafe { NEXT_POLL } }
    pub fn defer(until: u64) {
        write(PL011 + 0x38, 0);
        unsafe { NEXT_POLL = until; }
    }
    static mut CONSOLE: Pump = Pump::new();
    static mut RF: Pump = Pump::new();
    // BCM2711: UART0 is legacy peripheral IRQ 57, GIC SPI 121 (ID 153).
    pub const RF_IRQ: u32 = 153;
    pub fn start() {
        // QEMU's ROM parks secondary CPUs in a runnable WFE loop at its
        // spin table. Release them into our secondary-entry WFI park, which
        // needs neither a stack nor an MMU. No secondary services run here.
        unsafe extern "C" { fn _start(); }
        for core in 1..=3 {
            unsafe { core::ptr::write_volatile((0xd8 + core * 8) as *mut u64, _start as *const () as u64); }
        }
        hv_core::arch::dc_civac_range(0xd8, 32);
        unsafe { core::arch::asm!("dsb sy", "sev", options(nostack)); }
        write(PL011 + 0x30, 0);
        write(PL011 + 0x24, 1);
        write(PL011 + 0x28, 0);
        write(PL011 + 0x2c, 0x70); // 8N1, FIFO
        write(PL011 + 0x30, 0x301);
        write(PL011 + 0x34, 0); // RX FIFO interrupt at 1/8 full
        write(PL011 + 0x44, 0x7ff);
        let gic = bcm2711::gic::GICD;
        let byte = |offset: usize, value: u8| unsafe {
            core::ptr::write_volatile((gic + offset) as *mut u8, value);
        };
        byte(0x400 + RF_IRQ as usize, 0xa0);
        byte(0x800 + RF_IRQ as usize, 1); // core 0
        write(gic + 0x100 + (RF_IRQ as usize / 32) * 4, 1 << (RF_IRQ % 32));
        write(PL011 + 0x38, (1 << 4) | (1 << 6)); // RX + receive timeout
        write(0xfe21_5004, 1); // AUX_ENABLES: mini UART
        write(AUX + 0x20, 0);
        write(AUX + 4, 0); // interrupts disabled; core 0 polls
        write(AUX + 8, 0xc6); // clear FIFOs
        write(AUX + 0xc, 3); // eight data bits
        write(AUX + 0x28, 270);
        write(AUX + 0x20, 3);
        PRIMARY.connected();
        bcm2710_net::links::USB_CIV.connected();
    }
    pub fn profile() -> [u64; 6] {
        unsafe { let rf = &*(&raw const RF); [rf.polls, rf.received, rf.max_batch as u64, POLL_TICKS, rf.rx_ticks, (&*(&raw const CONSOLE)).rx_ticks] }
    }
    pub fn poll() {
        let begin = hv_core::arch::cntpct_el0();
        // Only core 0 calls the netlink service.
        unsafe {
            (&mut *(&raw mut CONSOLE)).poll(&mut Uart(false), &bcm2710_net::links::USB_CIV);
            (&mut *(&raw mut RF)).poll(&mut Uart(true), &PRIMARY);
        }
        // A full software ring must backpressure QEMU's chardev, not cause
        // a level IRQ storm. The timer path rearms RX once the parser frees
        // space. A partial FIFO is covered by the PL011 receive timeout.
        let ready = unsafe { hv_core::arch::cntpct_el0() >= NEXT_POLL || NEXT_POLL == u64::MAX };
        if ready {
            unsafe { NEXT_POLL = u64::MAX; }
        }
        write(PL011 + 0x38, if ready && PRIMARY.to_radio.free() > 0 {
            (1 << 4) | (1 << 6)
        } else { 0 });
        write(PL011 + 0x44, 1 << 6);
        unsafe { POLL_TICKS += hv_core::arch::cntpct_el0() - begin; }
    }
}
#[cfg(target_arch = "aarch64")]
pub use hardware::{deadline, defer, poll, start, RF_IRQ};

// QMP sees host physical RAM, not the modelled VDC5 register bank. Publish
// the GR2 mapping explicitly. An atomic pointer selects a complete descriptor
// so stopping QEMU in the middle of a timer cannot expose a torn descriptor.
#[cfg(target_arch = "aarch64")]
#[unsafe(no_mangle)]
pub static OHS_QEMU_LCD: core::sync::atomic::AtomicU64 = core::sync::atomic::AtomicU64::new(0);
/// The UART evidence ring's size, for the host sampler (tools/ic9700_sd_qemu.py), which
/// reads this symbol from the ELF and assumes 64 KiB when it is absent (older builds).
#[cfg(feature = "qemu-sd")]
#[unsafe(no_mangle)]
#[used]
pub static OHS_QEMU_LOG_LEN: u64 = bcm2711::uart::log::LEN as u64;
#[cfg(target_arch = "aarch64")]
pub fn publish_lcd(vm: &crate::Vm) {
    #[cfg(feature = "qemu-sd")]
    {
        crate::qemu_gate::service(crate::now());
        crate::qemu_gate::publish(vm);
    }
    use core::sync::atomic::Ordering;
    static mut SLOTS: [[u64; 32]; 2] = [[0; 32]; 2];
    let layer = vm.board.soc.dev.vdc5.scanout().layers[2];
    let mut words = [0; 32];
    words[..8].copy_from_slice(&[u64::from_le_bytes(*b"OHSLCD01"), 0, 0, 480, 272, 0, 0, 0]);
    let profile = hardware::profile();
    words[8..11].copy_from_slice(&profile[..3]);
    words[16] = profile[3];
    words[23] = profile[4];
    words[7] = profile[5];
    words[11] = vm.timer_n;
    words[12] = vm.timer_ticks;
    words[13] = vm.freq;
    words[14] = hv_core::arch::cntpct_el0();
    words[15] = vm.stats.irqs as u64;
    let net = unsafe { crate::guest().net.get() };
    words[17] = net.ticks;
    words[18] = net.passes;
    words[19] = vm.board.soc.due_slowest.0;
    words[20] = vm.culprits.iter().filter(|e| e.0 == "board").map(|e| e.3).max().unwrap_or(0);
    words[21] = vm.culprits.iter().filter(|e| e.0 == "net").map(|e| e.3).max().unwrap_or(0);
    words[22] = vm.culprits.iter().filter(|e| e.0 == "housekeeping").map(|e| e.3).max().unwrap_or(0);
    #[cfg(feature = "qemu-sd")]
    {
        let (log, at) = bcm2711::uart::log::qemu_view();
        let flash = &vm.board.soc.dev.spibsc0.log;
        words[24..].copy_from_slice(&[
            crate::guest_ns(vm, crate::now()), (vm.phase == crate::Phase::Main) as u64,
            crate::fwup::restarts(), bcm2710_net::ctl::SD_STATE.load(Ordering::Acquire) as u64,
            flash.erases as u64, flash.page_programs as u64, log as u64, at as u64,
        ]);
    }
    if let Some(l) = layer {
        let map = crate::guest().memory.map.ram;
        if let Some(offset) = l.base().checked_sub(map.0) {
            if offset as u64 + l.span() as u64 <= map.1 as u64 {
                words[1] = map.2 + offset as u64;
                words[2] = l.stride as u64;
                words[3] = l.width as u64;
                words[4] = l.height as u64;
                words[5] = match l.format {
                    rza1::vdc5::PixelFormat::Rgb565 => 0,
                    rza1::vdc5::PixelFormat::Rgb888 => 1,
                    rza1::vdc5::PixelFormat::Argb8888 => 4,
                    _ => u64::MAX,
                };
                words[6] = l.swap as u64;
            }
        }
    }
    unsafe {
        let slots = &raw mut SLOTS;
        let first = slots.cast::<[u64; 32]>();
        let next = if OHS_QEMU_LCD.load(Ordering::Relaxed) == first as u64 { first.add(1) } else { first };
        core::ptr::write_volatile(next, words);
        OHS_QEMU_LCD.store(next as u64, Ordering::Release);
    }
}
