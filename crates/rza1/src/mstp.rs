//! Module standby: which STBCR bit stops each modelled module's clock, and
//! what an access to a stopped module does (manual §55.2.2-55.2.13 for the
//! bits, §55.3.5 for the procedure, Table 5.5 note 5 and Table 58.3).
//!
//! What the manual says an access to a stopped module does, module by
//! module:
//!
//! - **OpenVG** (MSTP100, STBCR10 bit 0): "If this area is accessed while
//!   the OpenVG-compliant Renesas graphics processor is in module standby
//!   state, a slave error will occur" (Table 5.5 note 5, SLV5,
//!   0xE810_0000-0xE813_FFFF). A slave error is an external abort to the
//!   CPU, so this is the one case the manual settles: `Soc` records it as
//!   a slave error for the hypervisor's abort path, and the read gives 0
//!   and the write is dropped.
//! - **Every other module**: "do not attempt to access a module's
//!   registers while it is in the module standby state" (§55.3.5 (1)), and
//!   for MTU2, the SCIFs and the ADC "register access is enabled by
//!   clearing module standby mode" (§10.7.1, §15.9.1, §27.7.1). What the
//!   bus returns is not given. hv makes the access do nothing: reads give
//!   0 and writes are dropped, so an image that skips the ungating gets no
//!   working module rather than a working one, and the access is counted
//!   (`Soc::stopped_accesses`). Under `Soc::mstp_strict` it is a slave
//!   error as well, for gates that want the strictest reading.
//! - **Register states** (Table 58.3): every modelled module's registers
//!   are retained in module standby except MTU2's and the ADC's, which are
//!   initialised; `Soc` re-initialises those two when their bit goes from
//!   0 to 1.
//!
//! The DMAC, WDT, CPG, INTC/GIC, BSC, GPIO, the L2 cache and the
//! power-down registers have no MSTP bit (Table 58.3 "-" columns) and are
//! never gated.
//!
//! Reset values are the manual's initial values, except MSTP93 (SPIBSC0):
//! hv starts the CPU at the bootstrap in flash, after the boot ROM has read
//! it through SPIBSC0 in serial-flash boot mode, so that module runs. The
//! radio's own leave state agrees with this order of events: at the hand-
//! over STBCR3..12 read f5 01 fc 7e 2f fd 35 7e c8 f0 (ic9700-silicon.md),
//! every running module one E1.50 ungated itself.

use crate::map;

/// STBCR2's offset in the CPG window, then STBCR3..12 at 0x420..0x444 and
/// STBCR13 at 0x470 (manual table 55.2).
pub const STBCR2: u32 = 0x024;
pub const STBCR3: u32 = 0x420;
pub const STBCR13: u32 = 0x470;

/// The CPG offset of STBCRn, n = 2..13.
pub const fn stbcr(n: usize) -> u32 {
    match n {
        2 => STBCR2,
        13 => STBCR13,
        _ => STBCR3 + 4 * (n as u32 - 3),
    }
}

/// Whether CPG offset `o` (any byte of the word) is one of STBCR2..13.
pub const fn is_stbcr(o: u32) -> bool {
    let w = o & !3;
    w == STBCR2 || (w >= STBCR3 && w <= STBCR3 + 4 * 9) || w == STBCR13
}

/// The manual's initial values for STBCR2..13 (§55.2.2-55.2.13), index n,
/// with MSTP93 (SPIBSC0) clear (module comment).
pub const RESET: [u8; 14] = [0, 0, 0x6a, 0xfd, 0xff, 0xff, 0xfe, 0x3f, 0xff, 0xf7, 0xff, 0xff, 0xff, 0xff];

/// How one modelled device's window is gated.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Gate {
    /// No MSTP bit.
    None,
    /// Stopped while any bit of `mask` in STBCR`reg` is set (USB channel
    /// 1 needs MSTP71 and MSTP70 both clear, §55.4.3 note).
    Any { reg: u8, mask: u8 },
    /// Stopped only while every bit of `mask` is set: SDHI's two-bit
    /// field, where 11 halts the module and 10 keeps its card-detect block
    /// (§50, STBCR12), which hv treats as running.
    All { reg: u8, mask: u8 },
    /// One window, several channels `stride` apart: channel c's bit is
    /// `top - c` (OSTM0/1 = MSTP51/50, SSIF0..5 = MSTP115..110).
    Channels { reg: u8, top: u8, stride: u32 },
}

impl Gate {
    /// Stopped, for an access at `offset` into the window, given STBCRn.
    #[inline]
    pub fn stopped(self, stbcr: &[u8; 14], offset: u32) -> bool {
        match self {
            Gate::None => false,
            Gate::Any { reg, mask } => stbcr[reg as usize] & mask != 0,
            Gate::All { reg, mask } => stbcr[reg as usize] & mask == mask,
            Gate::Channels { reg, top, stride } => {
                let c = offset / stride;
                c <= top as u32 && stbcr[reg as usize] & (1 << (top as u32 - c)) != 0
            }
        }
    }
}

const fn any(reg: u8, bit: u8) -> Gate {
    Gate::Any { reg, mask: 1 << bit }
}

/// The gate for the device window at `base` (a `MAP` slot's base).
pub const fn gate_for(base: u32) -> Gate {
    let mut n = 0;
    while n < 8 {
        // SCIF0..7: MSTP47..40.
        if base == map::SCIF0_BASE + n * map::SCIF_STRIDE {
            return any(4, 7 - n as u8);
        }
        // RIIC0..3: MSTP97..94.
        if n < 4 && base == map::RIIC0_BASE + n * map::RIIC_STRIDE {
            return any(9, 7 - n as u8);
        }
        // RSPI0..4: MSTP107..103.
        if n < 5 && base == map::RSPI0_BASE + n * map::RSPI_STRIDE {
            return any(10, 7 - n as u8);
        }
        n += 1;
    }
    match base {
        map::SPIBSC0_BASE => any(9, 3),
        map::SPIBSC1_BASE => any(9, 2),
        map::OSTM0_BASE => Gate::Channels { reg: 5, top: 1, stride: crate::ostm::CHANNEL_STRIDE },
        map::MTU2_BASE => any(3, 3),
        map::ADC_BASE => any(6, 7),
        map::SSIF0_BASE => Gate::Channels { reg: 11, top: 5, stride: map::SSIF_STRIDE },
        map::USB0_BASE => any(7, 1),
        map::USB1_BASE => Gate::Any { reg: 7, mask: 0b11 },
        map::SDHI0_BASE => Gate::All { reg: 12, mask: 0b1100 },
        map::VDC50_BASE | crate::vdc5::CLUT_BASE => any(9, 1),
        map::OPENVG_BASE => any(10, 0),
        map::ETHER_BASE => any(7, 4),
        // SCUX: MSTP81 (scux.rs), the whole window.
        crate::scux::BASE => any(8, 1),
        _ => Gate::None,
    }
}

/// OpenVG's whole slave window (Table 5.5, SLV5 note 5): the tessellator
/// and FIFO pages and the 0xE812_0000 state window alike.
pub const OPENVG_SLV5: core::ops::Range<u32> = 0xe810_0000..0xe814_0000;
pub const OPENVG: Gate = Gate::Any { reg: 10, mask: 1 };
pub const MTU2: Gate = Gate::Any { reg: 3, mask: 1 << 3 };
pub const ADC: Gate = Gate::Any { reg: 6, mask: 1 << 7 };

/// STBREQn/STBACKn bit b's module, as its MSTP bit (STBCR register, bit),
/// manual §55.2.21-55.2.24. Bits with no module are None.
pub const HANDSHAKE: [[Option<(u8, u8)>; 8]; 2] = [
    // STBREQ1: CEU (MSTP66), -, EthernetAVB (MSTP82), JPEG (MSTP61), -,
    // CoreSight (MSTP20), -, -.
    [Some((6, 6)), None, Some((8, 2)), Some((6, 1)), None, Some((2, 0)), None, None],
    // STBREQ2: OpenVG (MSTP100), IMR-LSD (MSTP85), IMR1 (MSTP86), IMR0
    // (MSTP87), VDC5 ch1 (MSTP90), VDC5 ch0 (MSTP91), ETHER (MSTP74),
    // MLB (MSTP83).
    [Some((10, 0)), Some((8, 5)), Some((8, 6)), Some((8, 7)), Some((9, 0)), Some((9, 1)), Some((7, 4)), Some((8, 3))],
];

/// Per STBREQ register, the bits whose module's clock runs (MSTP = 0).
pub fn handshake_running(stbcr: &[u8; 14]) -> [u8; 2] {
    let mut out = [0u8; 2];
    for (r, row) in HANDSHAKE.iter().enumerate() {
        for (b, m) in row.iter().enumerate() {
            if let Some((reg, bit)) = *m
                && stbcr[reg as usize] & (1 << bit) == 0 {
                out[r] |= 1 << b;
            }
        }
    }
    out
}
