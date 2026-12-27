//! Clean-room DWC2 device-mode PIO backend. Register interface: Synopsys
//! OTG device registers as documented in ST RM0090's USB OTG chapter;
//! Pi address and power-domain convention from our existing host driver.
//! No DMA, allocator, IRQ handler, Linux driver or third-party source.
//! Requires dedicated TX FIFOs, full-speed UTMI device capability, and
//! exclusive ownership of the Pi 4B USB-C DWC2 (not the VL805 USB-A host).
use crate::{Controller, Event, Setup, descriptors::Profile};

pub const PI4_BASE: usize = 0xfe98_0000;
const GOTGCTL: usize = 0x000;
const BSESVLD: u32 = 1 << 19;
const GOTGINT: usize = 0x004;
const GAHBCFG: usize = 0x008;
const GUSBCFG: usize = 0x00c;
const GRSTCTL: usize = 0x010;
const GINTSTS: usize = 0x014;
const GINTMSK: usize = 0x018;
const GRXSTSP: usize = 0x020;
const GRXFSIZ: usize = 0x024;
const GSNPSID: usize = 0x040;
const GHWCFG2: usize = 0x048;
const GHWCFG3: usize = 0x04c;
const GHWCFG4: usize = 0x050;
const DCFG: usize = 0x800;
const DCTL: usize = 0x804;
const DSTS: usize = 0x808;
const DIEPMSK: usize = 0x810;
const DOEPMSK: usize = 0x814;
const DAINTMSK: usize = 0x81c;
const PCGCCTL: usize = 0xe00;
const CTL: usize = 0;
const INT: usize = 8;
const SIZ: usize = 0x10;
const FREE: usize = 0x18;
const EPENA: u32 = 1 << 31;
const EPDIS: u32 = 1 << 30;
const SNAK: u32 = 1 << 27;
const CNAK: u32 = 1 << 26;
const STALL: u32 = 1 << 21;
const ACTIVE: u32 = 1 << 15;
const DATA0: u32 = 1 << 28;
const SOF: u32 = 1 << 3;
const RX: u32 = 1 << 4;
const RESET: u32 = 1 << 12;
const ENUM: u32 = 1 << 13;
const SUSPEND: u32 = 1 << 11;
const WAKE: u32 = 1 << 31;
const ISO_MISSED: u32 = 1 << 20;
const OUT_MISSED: u32 = 1 << 21;
const SDIS: u32 = 1 << 1;
const MASK: u32 =
    SOF | RX | RESET | ENUM | SUSPEND | WAKE | ISO_MISSED | OUT_MISSED | (1 << 18) | (1 << 19) | 4;
const fn dep(input: bool, ep: u8, off: usize) -> usize {
    (if input { 0x900 } else { 0xb00 }) + ep as usize * 0x20 + off
}
const fn fifo(ep: u8) -> usize {
    0x1000 + ep as usize * 0x1000
}

pub trait Registers {
    fn read(&self, offset: usize) -> u32;
    fn write(&mut self, offset: usize, value: u32);
    fn delay_us(&mut self, us: u32);
}
/// MMIO only; valid after the board has powered domain 3 and mapped the
/// peripheral window as Device memory. No host register is ever touched.
pub struct Mmio {
    base: usize,
}
impl Mmio {
    /// # Safety
    /// `base` must be a mapped DWC2 device-capable controller exclusively
    /// owned by the caller. Do not use on a Pi 400's power-only connector.
    pub unsafe fn new(base: usize) -> Self {
        Self { base }
    }
}
impl Registers for Mmio {
    fn read(&self, o: usize) -> u32 {
        unsafe { ((self.base + o) as *const u32).read_volatile() }
    }
    fn write(&mut self, o: usize, v: u32) {
        unsafe { ((self.base + o) as *mut u32).write_volatile(v) };
    }
    fn delay_us(&mut self, us: u32) {
        #[cfg(target_arch = "aarch64")]
        {
            let start: u64;
            let freq: u64;
            unsafe {
                core::arch::asm!("mrs {}, cntpct_el0", out(reg) start);
                core::arch::asm!("mrs {}, cntfrq_el0", out(reg) freq);
            }
            loop {
                let now: u64;
                unsafe {
                    core::arch::asm!("mrs {}, cntpct_el0", out(reg) now);
                }
                if now.wrapping_sub(start) >= freq * us as u64 / 1_000_000 {
                    break;
                }
                core::hint::spin_loop();
            }
        }
        #[cfg(not(target_arch = "aarch64"))]
        {
            let _ = us;
        }
    }
}

pub struct Dwc2<R> {
    pub registers: R,
    profile: Profile,
    busy: [bool; 6],
    out_armed: [bool; 6],
    configured: bool,
    audio: [bool; 2], // OUT, IN
    failed: bool,
    reset_epoch: bool,
    attach_requested: bool,
    vbus: bool,
}
impl<R: Registers> Dwc2<R> {
    pub fn new(registers: R) -> Self {
        Self::with_profile(registers, Profile::Ic7610)
    }
    pub fn with_profile(registers: R, profile: Profile) -> Self {
        Self {
            profile,
            registers,
            busy: [false; 6],
            out_armed: [false; 6],
            configured: false,
            audio: [false; 2],
            failed: true,
            reset_epoch: false,
            attach_requested: false,
            vbus: false,
        }
    }
    fn r(&self, a: usize) -> u32 {
        self.registers.read(a)
    }
    fn w(&mut self, a: usize, v: u32) {
        self.registers.write(a, v);
    }
    fn modify(&mut self, a: usize, clear: u32, set: u32) {
        self.w(a, (self.r(a) & !clear) | set);
    }
    fn wait(&mut self, reg: usize, mask: u32, set: bool) -> Result<(), &'static str> {
        for _ in 0..10_000 {
            if (self.r(reg) & mask != 0) == set {
                return Ok(());
            }
            self.registers.delay_us(1);
        }
        self.failed = true;
        self.modify(DCTL, 0, SDIS);
        Err("DWC2 reset/flush timeout; disconnected")
    }
    /// Leaves the pullup disconnected. The caller validates identity
    /// before calling connect(). Failures keep SDIS asserted.
    pub fn init(&mut self) -> Result<(), &'static str> {
        self.failed = true;
        self.modify(DCTL, 0, SDIS);
        if self.r(GSNPSID) >> 16 != 0x4f54 {
            return Err("no Synopsys OTG controller");
        }
        let hw2 = self.r(GHWCFG2);
        let required = u32::from(self.profile.endpoints() - 1);
        if (hw2 >> 10) & 15 < required
            || self.r(GHWCFG4) & (1 << 25) == 0
            || (self.r(GHWCFG4) >> 26) & 15 < required
            || self.r(GHWCFG3) >> 16
                < if self.profile == Profile::Ic9700 {
                    320
                } else {
                    272
                }
            || (hw2 & 7) >= 5
        {
            return Err("DWC2 lacks required device endpoints/dedicated FIFO RAM");
        }
        self.w(GAHBCFG, 0); // PIO; global interrupts off, status still polled.
        self.wait(GRSTCTL, 1 << 31, true)?;
        self.w(GRSTCTL, 1);
        self.wait(GRSTCTL, 1, false)?;
        // Keep PHY selection, use the existing UTMI PHY, force device mode.
        let turnaround = if self.r(GUSBCFG) & 8 != 0 { 5 } else { 9 };
        self.modify(
            GUSBCFG,
            (1 << 29) | (15 << 10),
            (1 << 30) | (turnaround << 10),
        );
        self.registers.delay_us(50_000);
        if self.r(GINTSTS) & 1 != 0 {
            return Err("DWC2 did not enter device mode");
        }
        self.w(PCGCCTL, 0);
        self.w(DCFG, 1); // Full speed over the UTMI HS PHY (30/60 MHz).
        self.modify(DCTL, 0, SDIS);
        self.w(GRXFSIZ, 128);
        self.w(0x028, (32 << 16) | 128); // EP0 TX
        self.w(0x104, (32 << 16) | 160); // EP1 TX
        self.w(0x108, (16 << 16) | 192); // EP2 TX
        self.w(0x10c, (64 << 16) | 208); // EP3 TX
        if self.profile == Profile::Ic9700 {
            self.w(0x110, (32 << 16) | 272); // CDC B bulk IN
            self.w(0x114, (16 << 16) | 304); // CDC B notification
        }
        self.flush(0x10)?;
        self.w(GRSTCTL, 1 << 4);
        self.wait(GRSTCTL, 1 << 4, false)?;
        self.w(GINTSTS, !0);
        self.w(GOTGINT, !0);
        self.w(DIEPMSK, 1);
        self.w(DOEPMSK, 9);
        let mask = (1u32 << self.profile.endpoints()) - 1;
        self.w(DAINTMSK, mask | (mask << 16));
        self.w(GINTMSK, MASK);
        self.failed = false;
        Ok(())
    }
    pub fn connect(&mut self) -> Result<(), &'static str> {
        if self.failed {
            return Err("DWC2 is faulted");
        }
        self.reset();
        if self.failed {
            return Err("DWC2 reset failed");
        }
        self.attach_requested = true;
        self.vbus = self.r(GOTGCTL) & BSESVLD != 0;
        if self.vbus {
            self.modify(DCTL, SDIS, 0);
        }
        Ok(())
    }
    pub fn disconnect(&mut self) {
        self.attach_requested = false;
        self.modify(DCTL, 0, SDIS);
    }
    fn flush(&mut self, ep: u8) -> Result<(), &'static str> {
        self.w(GRSTCTL, (1 << 5) | ((ep as u32) << 6));
        self.wait(GRSTCTL, 1 << 5, false)
    }
    fn stop(&mut self, input: bool, ep: u8) {
        let a = dep(input, ep, CTL);
        if self.r(a) & EPENA != 0 {
            self.modify(a, 0, SNAK | EPDIS);
            if self.wait(a, EPENA, false).is_err() {
                return;
            }
        }
        self.w(a, 0);
        self.w(dep(input, ep, INT), !0);
        if input {
            self.busy[ep as usize] = false;
            let _ = self.flush(ep);
        } else {
            self.out_armed[ep as usize] = false;
        }
    }
    fn enable(&mut self, input: bool, ep: u8, ty: u32, mps: u32) {
        self.w(
            dep(input, ep, CTL),
            ACTIVE
                | SNAK
                | (ty << 18)
                | mps
                | if input { (ep as u32) << 22 } else { 0 }
                | if ty != 1 { DATA0 } else { 0 },
        );
    }
}
impl<R: Registers> Controller for Dwc2<R> {
    fn profile(&self) -> Profile {
        self.profile
    }
    fn event(&mut self, packet: &mut [u8; 128]) -> Event {
        if self.failed {
            return Event::Idle;
        }
        if self.attach_requested {
            let vbus = self.r(GOTGCTL) & BSESVLD != 0;
            if vbus != self.vbus {
                self.vbus = vbus;
                if vbus {
                    self.modify(DCTL, SDIS, 0);
                    return Event::Progress;
                }
                self.modify(DCTL, 0, SDIS);
                return Event::Disconnect;
            }
            if !vbus {
                return Event::Idle;
            }
        }
        let g = self.r(GINTSTS);
        if g & RESET != 0 {
            self.w(GINTSTS, RESET);
            self.reset_epoch = true;
            return Event::Reset;
        }
        if g & 4 != 0 {
            let otg = self.r(GOTGINT);
            self.w(GOTGINT, otg);
            if otg & 4 != 0 {
                return Event::Disconnect;
            }
        }
        if g & ENUM != 0 {
            self.w(GINTSTS, ENUM);
            if (self.r(DSTS) >> 1) & 3 != 1 {
                // Only full speed over UTMI supported.
                self.failed = true;
                self.disconnect();
                return Event::Disconnect;
            }
            self.arm_out(0);
        }
        if g & WAKE != 0 {
            self.w(GINTSTS, WAKE);
            return Event::Resume;
        }
        if g & SUSPEND != 0 {
            self.w(GINTSTS, SUSPEND);
            return Event::Suspend;
        }
        // Account for an ACKed EP0 status before a following SETUP.
        if self.r(dep(true, 0, INT)) & 1 != 0 {
            self.w(dep(true, 0, INT), 1);
            self.busy[0] = false;
            return Event::InComplete(0);
        }
        if g & RX != 0 {
            let st = self.r(GRXSTSP);
            let ep = (st & 15) as u8;
            let n = ((st >> 4) & 0x7ff) as usize;
            let kind = (st >> 17) & 15;
            for i in (0..n).step_by(4) {
                let b = self.r(fifo(0)).to_le_bytes();
                for k in 0..(n - i).min(4) {
                    if i + k < packet.len() {
                        packet[i + k] = b[k];
                    }
                }
            }
            if kind == 6 && ep == 0 && n == 8 {
                self.w(dep(false, 0, INT), 8); // STUP
                return Event::Setup(Setup::decode(packet[..8].try_into().unwrap()));
            }
            if kind == 2 && ep < self.profile.endpoints() {
                return Event::Out { ep, len: n };
            }
            // FIFO status entries need draining even if they carry no data.
        }
        for ep in 0..self.profile.endpoints() {
            let int = self.r(dep(true, ep, INT));
            if int & 1 != 0 {
                self.w(dep(true, ep, INT), 1);
                self.busy[ep as usize] = false;
                return Event::InComplete(ep);
            }
            let int = self.r(dep(false, ep, INT));
            if int & 1 != 0 {
                self.w(dep(false, ep, INT), 1);
                self.out_armed[ep as usize] = false;
                if ep == 0 || (ep == 3 && self.audio[0]) {
                    self.arm_out(ep);
                }
            }
        }
        if g & OUT_MISSED != 0 {
            self.w(GINTSTS, OUT_MISSED);
            self.stop(false, 3);
            if self.audio[0] {
                self.enable(false, 3, 1, 96);
                self.arm_out(3);
            }
        }
        if g & ISO_MISSED != 0 {
            self.w(GINTSTS, ISO_MISSED);
            self.stop(true, 3);
            if self.audio[1] {
                self.enable(true, 3, 1, self.profile.audio_bytes() as u32);
            }
        }
        if g & SOF != 0 {
            self.w(GINTSTS, SOF);
            return Event::Sof(((self.r(DSTS) >> 8) & 0x3fff) as u16);
        }
        // Return one more pass when the hardware still has RX statuses.
        if self.r(GINTSTS) & RX != 0 {
            return Event::Progress;
        }
        Event::Idle
    }
    fn reset(&mut self) {
        self.configured = false;
        self.audio = [false; 2];
        self.modify(DCFG, 0x7f << 4, 0);
        for ep in 0..self.profile.endpoints() {
            // Bus reset already disables endpoints in hardware; stop() is
            // still required for explicit disconnect/configuration changes.
            if self.reset_epoch {
                self.w(dep(true, ep, CTL), 0);
                self.w(dep(false, ep, CTL), 0);
                self.w(dep(true, ep, INT), !0);
                self.w(dep(false, ep, INT), !0);
                self.busy[ep as usize] = false;
                self.out_armed[ep as usize] = false;
            } else {
                self.stop(true, ep);
                self.stop(false, ep);
            }
        }
        self.reset_epoch = false;
        let _ = self.flush(0x10);
        self.w(GRSTCTL, 1 << 4);
        let _ = self.wait(GRSTCTL, 1 << 4, false);
        // EP0 MPS encoding: 0 is 64 bytes, unlike nonzero endpoints.
        self.w(dep(true, 0, CTL), ACTIVE | SNAK);
        self.w(dep(false, 0, CTL), ACTIVE | SNAK);
        self.arm_out(0);
    }
    fn address(&mut self, a: u8) {
        self.modify(DCFG, 0x7f << 4, (a as u32) << 4);
    }
    fn configure(&mut self, on: bool) {
        for ep in 1..self.profile.endpoints() {
            self.stop(true, ep);
            self.stop(false, ep);
        }
        self.audio = [false; 2];
        self.configured = on;
        if on {
            self.enable(true, 1, 2, 64);
            self.enable(false, 1, 2, 64);
            self.enable(true, 2, 3, 16);
            self.arm_out(1);
            if self.profile == Profile::Ic9700 {
                self.enable(true, 4, 2, 64);
                self.enable(false, 4, 2, 64);
                self.enable(true, 5, 3, 16);
                self.arm_out(4);
            }
        }
    }
    fn audio_alt(&mut self, input: bool, on: bool) {
        if !input && self.profile == Profile::Ic9700 {
            return;
        }
        self.stop(input, 3);
        self.audio[input as usize] = on;
        if on {
            self.enable(input, 3, 1, self.profile.audio_bytes() as u32);
            if !input {
                self.arm_out(3);
            }
        }
    }
    fn ready(&self, ep: u8) -> bool {
        ep < self.profile.endpoints()
            && !self.failed
            && !self.busy[ep as usize]
            && self.r(dep(true, ep, CTL)) & (ACTIVE | STALL) == ACTIVE
            && self.r(dep(true, ep, FREE)) & 0xffff
                >= if ep == 3 {
                    self.profile.audio_bytes().div_ceil(4) as u32
                } else {
                    16
                }
    }
    fn write_in(&mut self, ep: u8, b: &[u8]) -> bool {
        if b.len()
            > if ep == 3 {
                self.profile.audio_bytes()
            } else if matches!(ep, 2 | 5) {
                16
            } else {
                64
            }
            || !self.ready(ep)
        {
            return false;
        }
        self.w(
            dep(true, ep, SIZ),
            (1 << 19) | b.len() as u32 | if matches!(ep, 2 | 3 | 5) { 1 << 29 } else { 0 },
        );
        let parity = if ep == 3 {
            if (self.r(DSTS) >> 8) & 1 == 0 {
                1 << 29
            } else {
                1 << 28
            }
        } else {
            0
        };
        self.modify(
            dep(true, ep, CTL),
            SNAK | (if ep == 3 { 3 << 28 } else { 0 }),
            EPENA | CNAK | parity,
        );
        for chunk in b.chunks(4) {
            let mut word = [0; 4];
            word[..chunk.len()].copy_from_slice(chunk);
            self.w(fifo(ep), u32::from_le_bytes(word));
        }
        self.busy[ep as usize] = true;
        true
    }
    fn arm_out(&mut self, ep: u8) {
        if ep >= self.profile.endpoints()
            || self.failed
            || self.out_armed[ep as usize]
            || self.r(dep(false, ep, CTL)) & (ACTIVE | STALL) != ACTIVE
        {
            return;
        }
        let n = if ep == 3 { 96 } else { 64 };
        self.w(
            dep(false, ep, SIZ),
            (1 << 19) | n | if ep == 0 { 3 << 29 } else { 0 },
        );
        let parity = if ep == 3 {
            if (self.r(DSTS) >> 8) & 1 == 0 {
                1 << 29
            } else {
                1 << 28
            }
        } else {
            0
        };
        self.modify(
            dep(false, ep, CTL),
            SNAK | (if ep == 3 { 3 << 28 } else { 0 }),
            EPENA | CNAK | parity,
        );
        self.out_armed[ep as usize] = true;
    }
    fn halt(&mut self, ep: u8, halt: bool) {
        let input = ep & 0x80 != 0;
        let n = ep & 15;
        if n >= self.profile.endpoints() {
            return;
        }
        if halt {
            self.modify(dep(input, n, CTL), 0, STALL);
        } else {
            self.modify(dep(input, n, CTL), STALL, if n == 0 { 0 } else { DATA0 });
        }
    }
    fn setup(&mut self) {
        self.stop(true, 0);
        // A SETUP is accepted by the core even while EP0 is stalled.
        // Do not disable the OUT endpoint until STUP/XFRC is consumed.
        self.w(dep(false, 0, INT), !0);
        self.out_armed[0] = false;
        self.w(dep(true, 0, CTL), ACTIVE | SNAK);
        self.modify(dep(false, 0, CTL), STALL, ACTIVE);
        self.arm_out(0);
    }
}
