//! SCUX, the sampling-rate converter unit, as a register surface with no
//! audio passing through it.
//!
//! Names, offsets, widths and reset values are the RZ/A1H hardware
//! manual's (R01UH0403EJ0700, table 48.2 and §48.3); which of them are
//! modelled is decided by what firmware on this board reaches. Stock E1.50
//! writes only SWRSR_CIM (0 then 1) and SSIPMD_CIM (0x4501) at boot
//! (notes/ic9700-reference/cold-boot-values.md). The companion firmware
//! project's opt-in hardware SRC (src/board/ic9700/audio_accel.c, MIT)
//! adopts the IPC/OPC/FFD/FFU/2SRC blocks only after reading each block's
//! initialization register as its reset value 1 - unmapped, they read 0 and
//! the driver concluded "no SRC on this part" and fell back to software -
//! then configures them and streams through DMATDn/DMATUn_CIM with DMAC
//! channels whose request source is the FFD/FFU (table 9.4, MID 0x40+n).
//!
//! What this model does: every initialization register resets to 1 and
//! SWRSR_CIM = 0 puts them all back, holding every other register in reset
//! while it stays 0 (§48.3.63); status and event registers never raise a
//! flag, so an event-clear write finds nothing to clear; DMATDn_CIM swallows
//! samples and DMATUn_CIM yields zeros. The FIFOs, the converters, the DVU
//! and the MIX are not implemented: a driver taking the hardware path sees
//! its whole control sequence succeed and silence come out, which runs its
//! code without letting anyone hear it. Real conversion would make each
//! FFD/FFU a DMA request source (lib.rs `DmaSource`) with a resampler
//! between them; nothing here forecloses that.
//!
//! This is a `MAP` slot rather than the special case it began as (SWRSR and
//! SSIPMD alone, dispatched ahead of the map) because the DMAC's far-side
//! port (lib.rs `Port`) reaches only slots, and a transfer into DMATDn or
//! out of DMATUn has to be able to land here.

use hv_core::mmio::{Ctx, Device, RegFile};

pub const BASE: u32 = 0xe820_8000;
/// IPC at +0x000, OPC +0x400, FFD +0x800, FFU +0xc00, 2SRC +0x1000, DVU
/// +0x1200, MIX +0x1600 and CIM +0x1700, each block 0x100 apart per
/// channel; the CIM's last register is MIXRSEL at +0x1774.
pub const SIZE: u32 = 0x1800;

const CIM: u32 = 0x1700;
/// Software reset (§48.3.63): 1 operating, 0 resets the unit.
pub const SWRSR: u32 = CIM;
/// DMA control (§48.3.64): bits 0-3 enable DMA for FFD0_0..3, 4-7 for
/// FFU0_0..3 (the driver sets `1 << n | 1 << (n + 4)` for one engine).
pub const DMACR: u32 = CIM + 0x04;
/// DMA transfer registers (§48.3.65-66): writes into FFD0_n's RAM at
/// DMATD0 + 4n, reads out of FFU0_n's at DMATU0 + 4n; 16- or 32-bit.
pub const DMATD0: u32 = CIM + 0x08;
pub const DMATU0: u32 = CIM + 0x18;
/// SSI pin mode (§48.3.70): which SSIF channels share clock/WS pins.
pub const SSIPMD: u32 = CIM + 0x5c;
/// SRC0..3 and MIX route selects (§48.3.72-73) reset to 0x76543210.
const SRCRSEL0: u32 = CIM + 0x64;
const MIXRSEL: u32 = CIM + 0x74;
const ROUTE_RESET: u32 = 0x7654_3210;
/// SSIPMD's implemented fields: pin-mode pairs at bits 0-1, 2-3, 8-9,
/// 10-11, 14-15 and the clock-input selects at 16-21.
const PIN_MASK: u32 = 0x003f_df1f;

const fn ipc(n: u32) -> u32 {
    n * 0x100
}
const fn opc(n: u32) -> u32 {
    0x400 + n * 0x100
}
const fn ffd(n: u32) -> u32 {
    0x800 + n * 0x100
}
const fn ffu(n: u32) -> u32 {
    0xc00 + n * 0x100
}
/// 2SRC0_m's register p: SRCIR/SADIR/.../SEVCR 0x34 apart, SRCIRR after
/// both at +0x68.
const fn src(m: u32, p: u32) -> u32 {
    0x1000 + m * 0x100 + p * 0x34
}
const fn dvu(n: u32) -> u32 {
    0x1200 + n * 0x100
}
const MIX: u32 = 0x1600;

/// Every initialization register (table 48.2: reset 0x00000001, bit 0
/// INIT): IPCIR, OPCIR, FFDIR, FFUIR and DVUIR for four channels each,
/// SRCIR0/SRCIR1/SRCIRR for two 2SRC blocks, and MIXIR.
pub const INIT_REGISTERS: [u32; 27] = {
    let mut r = [0; 27];
    let mut i = 0;
    let mut n = 0;
    while n < 4 {
        r[i] = ipc(n);
        r[i + 1] = opc(n);
        r[i + 2] = ffd(n);
        r[i + 3] = ffu(n);
        r[i + 4] = dvu(n);
        i += 5;
        n += 1;
    }
    let mut m = 0;
    while m < 2 {
        r[i] = src(m, 0);
        r[i + 1] = src(m, 1);
        r[i + 2] = src(m, 0) + 0x68;
        i += 3;
        m += 1;
    }
    r[i] = MIX;
    r
};

const fn is_init(off: u32) -> bool {
    let mut i = 0;
    while i < INIT_REGISTERS.len() {
        if INIT_REGISTERS[i] == off {
            return true;
        }
        i += 1;
    }
    false
}

/// A register the model only ever reads as 0: the read-only status
/// registers (SC2SRp, DVUSR, MIXSR), and the event-clear registers (DEVCR,
/// UEVCR, SEVCRp, VEVCR: a flag reads 1 once raised and 0 clears it,
/// §48.3.11) of a unit that never raises one.
fn is_flag(off: u32) -> bool {
    let (block, o) = (off & !0xff, off & 0xff);
    match block {
        0x800..=0xb00 => o == 0x1c,
        0xc00..=0xf00 => o == 0x18,
        0x1000 | 0x1100 => matches!(o, 0x20 | 0x30 | 0x54 | 0x64),
        0x1200..=0x1500 => matches!(o, 0x48 | 0x54),
        MIX => o == 0x28,
        _ => false,
    }
}

const fn is_dma_port(off: u32) -> bool {
    off >= DMATD0 && off < DMATU0 + 16
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 3))]
pub struct Scux {
    regs: RegFile<{ SIZE as usize }>,
}

impl Scux {
    pub fn new() -> Self {
        let mut s = Self { regs: RegFile::new() };
        s.reset();
        s.regs.set(SWRSR, 4, 1);
        s
    }

    /// Table 48.2's reset column, SWRSR aside (its writer decides that).
    fn reset(&mut self) {
        // In place: `Devices` lives in a static and 6 KiB through the
        // stack is a cost the hypervisor's trap path does not need.
        self.regs.bytes.fill(0);
        for off in INIT_REGISTERS {
            self.regs.set(off, 4, 1);
        }
        let mut off = SRCRSEL0;
        while off <= MIXRSEL {
            self.regs.set(off, 4, ROUTE_RESET);
            off += 4;
        }
    }

    fn operating(&self) -> bool {
        self.regs.get(SWRSR, 4) != 0
    }

    /// A pin-mode write the manual prohibits: encoding 11 in any pair, or
    /// the six-channel groupings and alternate clock inputs the SSIF model
    /// has no wires for.
    fn pin_mode_rejected(value: u32) -> bool {
        [0, 2, 8, 10, 14].into_iter().any(|bit| value >> bit & 3 == 3) || value & 0x003f_1010 != 0
    }
}

impl Default for Scux {
    fn default() -> Self {
        Self::new()
    }
}

impl Device for Scux {
    fn name(&self) -> &'static str {
        "scux"
    }

    fn read(&mut self, _: &Ctx, off: u32, size: u8) -> u32 {
        // Every register is 32 bits wide except the DMA ports, which also
        // take 16-bit accesses (table 48.2).
        if size != 4 && !(size == 2 && is_dma_port(off)) {
            return 0;
        }
        if is_flag(off) || is_dma_port(off) {
            return 0;
        }
        self.regs.get(off, size)
    }

    fn write(&mut self, _: &Ctx, off: u32, size: u8, value: u32) {
        if size != 4 && !(size == 2 && is_dma_port(off)) {
            return;
        }
        if off == SWRSR {
            if value & 1 == 0 {
                self.reset();
            }
            self.regs.set(SWRSR, 4, value & 1);
            return;
        }
        // §48.3.63: with SWRSR 0 the other registers are held in reset.
        if !self.operating() || is_flag(off) || is_dma_port(off) {
            return;
        }
        match off {
            SSIPMD => {
                if !Self::pin_mode_rejected(value) {
                    self.regs.set(off, 4, value & PIN_MASK);
                }
            }
            DMACR => self.regs.set(off, 4, value & 0xff),
            _ if is_init(off) => self.regs.set(off, 4, value & 1),
            _ => self.regs.set(off, 4, value),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const T: Ctx = Ctx { now_ns: 0 };

    #[test]
    fn reset_values_follow_table_48_2() {
        let mut s = Scux::new();
        assert_eq!(s.read(&T, SWRSR, 4), 1);
        for off in INIT_REGISTERS {
            assert_eq!(s.read(&T, off, 4), 1, "initialization register at {off:#x}");
        }
        for off in (SRCRSEL0..=MIXRSEL).step_by(4) {
            assert_eq!(s.read(&T, off, 4), ROUTE_RESET, "route select at {off:#x}");
        }
        for off in [DMACR, SSIPMD, ipc(0) + 4, ffd(1) + 0x10, src(1, 1) + 0x10, dvu(2) + 0x24] {
            assert_eq!(s.read(&T, off, 4), 0, "{off:#x}");
        }
    }

    #[test]
    fn software_reset_is_level_controlled_and_reinitialises_the_unit() {
        let mut s = Scux::new();
        for v in [0, 1, 0xffff_fffe, u32::MAX] {
            s.write(&T, SWRSR, 4, v);
            assert_eq!(s.read(&T, SWRSR, 4), v & 1);
        }
        s.write(&T, ffd(2), 4, 0);
        s.write(&T, src(0, 1) + 0x10, 4, 0x20_0000);
        s.write(&T, SRCRSEL0, 4, 0x0123_4567);
        s.write(&T, SWRSR, 4, 0);
        assert_eq!(s.read(&T, ffd(2), 4), 1, "back in reset");
        assert_eq!(s.read(&T, src(0, 1) + 0x10, 4), 0);
        assert_eq!(s.read(&T, SRCRSEL0, 4), ROUTE_RESET);
        // Held there: nothing else accepts a write until SWRSR is 1 again.
        s.write(&T, ffd(2), 4, 0);
        s.write(&T, DMACR, 4, 0x11);
        assert_eq!(s.read(&T, ffd(2), 4), 1);
        assert_eq!(s.read(&T, DMACR, 4), 0);
        s.write(&T, SWRSR, 4, 1);
        s.write(&T, ffd(2), 4, 0);
        s.write(&T, DMACR, 4, 0x11);
        assert_eq!(s.read(&T, ffd(2), 4), 0);
        assert_eq!(s.read(&T, DMACR, 4), 0x11);
        // Only 32-bit accesses reach the ordinary registers.
        s.write(&T, DMACR, 2, 0x22);
        assert_eq!(s.read(&T, DMACR, 4), 0x11);
        assert_eq!(s.read(&T, DMACR, 2), 0);
        assert_eq!(s.read(&T, SWRSR, 1), 0);
    }

    #[test]
    fn pin_modes_read_back_and_reset_clears_configuration() {
        let mut s = Scux::new();
        assert_eq!(s.read(&T, SSIPMD, 4), 0);
        let pins = (1 << 14) | (2 << 10) | (1 << 8) | (2 << 2) | 1;
        s.write(&T, SSIPMD, 4, pins | 0xffc0_20e0);
        assert_eq!(s.read(&T, SSIPMD, 4), pins);
        s.write(&T, SSIPMD, 4, 3);
        s.write(&T, SSIPMD, 4, 1 << 16);
        assert_eq!(s.read(&T, SSIPMD, 4), pins, "prohibited encodings are not taken");
        s.write(&T, SWRSR, 4, 0);
        assert_eq!(s.read(&T, SSIPMD, 4), 0);
        s.write(&T, SSIPMD, 4, pins);
        assert_eq!(s.read(&T, SSIPMD, 4), 0);
        s.write(&T, SWRSR, 4, 1);
        s.write(&T, SSIPMD, 4, pins);
        assert_eq!(s.read(&T, SSIPMD, 4), pins);
    }

    #[test]
    fn status_and_event_registers_never_raise_a_flag() {
        let mut s = Scux::new();
        let flags = [ffd(0) + 0x1c, ffd(3) + 0x1c, ffu(0) + 0x18, ffu(3) + 0x18, src(0, 0) + 0x30, src(0, 1) + 0x30, src(1, 0) + 0x20, src(1, 1) + 0x20, dvu(0) + 0x48, dvu(3) + 0x54, MIX + 0x28];
        for off in flags {
            assert!(is_flag(off), "{off:#x}");
            for v in [u32::MAX, 0] {
                s.write(&T, off, 4, v);
                assert_eq!(s.read(&T, off, 4), 0, "{off:#x} after writing {v:#x}");
            }
        }
        // Their neighbours are ordinary storage.
        for off in [ffd(0) + 0x14, ffu(0) + 0x10, src(0, 0) + 0x28, dvu(0) + 0x44] {
            assert!(!is_flag(off));
            s.write(&T, off, 4, 0x55);
            assert_eq!(s.read(&T, off, 4), 0x55);
        }
    }

    #[test]
    fn dma_ports_take_samples_and_yield_silence() {
        let mut s = Scux::new();
        for n in 0..4 {
            let (td, tu) = (DMATD0 + 4 * n, DMATU0 + 4 * n);
            s.write(&T, td, 2, 0x1234);
            s.write(&T, td, 4, 0x1234_5678);
            s.write(&T, tu, 2, 0x1234);
            assert_eq!(s.read(&T, td, 4), 0);
            assert_eq!(s.read(&T, tu, 2), 0);
            assert_eq!(s.read(&T, tu, 4), 0);
            assert_eq!(s.read(&T, tu, 1), 0);
        }
        s.write(&T, DMACR, 4, 0x11);
        assert_eq!(s.read(&T, DMACR, 4), 0x11, "the neighbouring control register is untouched");
    }

    /// The order and values of the companion firmware project's audio_accel.c `prepare()`
    /// and one `transfer()`, as offsets: every check it makes before
    /// adopting the engines holds, every write reads back, and a block
    /// goes in and comes out as zeros with no fault flag.
    #[test]
    fn hardware_src_adoption_sequence_reaches_ready() {
        let mut s = Scux::new();
        // Stock's boot: SWRSR 0, 1, SSIPMD 0x4501.
        s.write(&T, SWRSR, 4, 0);
        s.write(&T, SWRSR, 4, 1);
        s.write(&T, SSIPMD, 4, 0x4501);
        assert_eq!(s.read(&T, SWRSR, 4), 1);
        assert_eq!(s.read(&T, SSIPMD, 4), 0x4501);
        assert_eq!(s.read(&T, DMACR, 4), 0);
        let engine = |e: u32| src(e / 2, e % 2);
        for e in 0..4 {
            for off in [ipc(e), opc(e), ffd(e), ffu(e), engine(e)] {
                assert_eq!(s.read(&T, off, 4), 1, "idle engine {e}, {off:#x}");
            }
        }
        assert_eq!(s.read(&T, src(0, 0) + 0x68, 4), 1);
        assert_eq!(s.read(&T, src(1, 0) + 0x68, 4), 1);
        for e in 0..4 {
            let (f, u, b) = (ffd(e), ffu(e), engine(e));
            let ratio = [0x20_0000, 0x180_0000, 0x180_0000, 0xc0_0000][e as usize];
            let writes = [
                (f + 0xc, 2), (u + 0xc, 2), (ipc(e) + 4, 4), (opc(e) + 4, 4),
                (f + 4, 1), (u + 4, 1), (f + 8, if e < 2 { 8 } else { 6 }), (u + 8, if e < 2 { 8 } else { 6 }),
                (f + 0x14, 0), (u + 0x10, 0),
                (b + 4, 0x80001), (b + 8, 0), (b + 0xc, 0), (b + 0x10, ratio), (b + 0x14, 0x10111),
                (b + 0x18, ratio * 98 / 100), (b + 0x1c, 0), (b + 0x24, 0), (b + 0x28, 0),
                (f, 0), (f + 0x10, 1), (u, 0), (ipc(e), 0), (opc(e), 0), (b, 0),
            ];
            for (off, v) in writes {
                s.write(&T, off, 4, v);
                assert_eq!(s.read(&T, off, 4), v, "engine {e}, {off:#x}");
            }
        }
        s.write(&T, src(0, 0) + 0x68, 4, 0);
        s.write(&T, src(1, 0) + 0x68, 4, 0);
        assert_eq!(s.read(&T, src(0, 0) + 0x68, 4), 0);
        // One block through engine 1: samples in by 16-bit DMA writes,
        // silence out, and the fault bits the driver checks all clear.
        s.write(&T, DMACR, 4, 1 << 1 | 1 << 5);
        assert_eq!(s.read(&T, DMACR, 4), 0x22);
        for i in 0..384u32 {
            s.write(&T, DMATD0 + 4, 2, i * 37 & 0xffff);
        }
        for _ in 0..768 {
            assert_eq!(s.read(&T, DMATU0 + 4, 2), 0);
        }
        s.write(&T, DMACR, 4, 0);
        assert_eq!(s.read(&T, ffd(1) + 0x1c, 4) & 0xe000_0000, 0);
        assert_eq!(s.read(&T, ffu(1) + 0x18, 4) & 0xe000_0000, 0);
        assert_eq!(s.read(&T, engine(1) + 0x30, 4) & 0xc000_0000, 0);
    }
}
