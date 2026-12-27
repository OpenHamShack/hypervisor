//! Where the registers are.
//!
//! **Hardware facts** (LICENSES/v3d42-hardware-facts.txt): the offsets
//! and bits below were taken from the Linux v3d driver's register
//! header at tag v6.12 on 13 November 2026, as a deliberate
//! facts-only extraction; nothing of that driver's code is here. Mesa (MIT) names
//! the same registers in its simulator back end, and the VideoCore IV
//! guide (public) had the CLE's CTnCS/CTnEA/CTnCA, BFC and RFC at
//! these offsets already - the clear of 12 November ran on those alone.
//!
//! **Where the blocks are:** legacy 0x7EC0_0000 (hub) and 0x7EC0_4000
//! (core 0), from the firmware's device tree blob (hardware facts,
//! recorded in LICENSES/mesa-v3d-MIT.txt) - the Zero's address,
//! which read 0xdeadbeef until the block's bridge (BRIDGE below) was
//! opened. The scan walks 4 KB pages looking for a core's "V3D"
//! (`ident::MAGIC`) and the hub's "VHUB" (`ident::HUB_MAGIC`, in the
//! hub's third word). Read-only, so a wrong guess costs nothing.

/// Legacy address of the Zero's V3D and the 4.2's: hub at +0, core 0
/// at +0x4000. Behind its bridge it reads 0xdeadbeef.
pub const LEGACY_BASE: usize = 0x7EC0_0000;
pub const CORE0: usize = 0x4000;
/// The V3D's bus bridge (the PM node's third range in the blob):
/// 0x20 bytes at 0x7EC1_1000. Its third and fourth words read 7 with
/// the block unreachable; clearing bit 0 of each, with the PM
/// family's 0x5A password, is acknowledged (they read 4) and the block
/// answers (12 November). Nothing permitted names the words; this is
/// what was seen.
pub const BRIDGE: usize = 0x7EC1_1000;
pub const BRIDGE_WORDS: usize = 0x20 / 4;
pub const BRIDGE_CTRL: [usize; 2] = [0x08, 0x0C];
pub const BRIDGE_PASSWORD: u32 = 0x5A00_0000;
/// How far the first scan walks: 64 pages covers both blocks.
pub const SCAN_PAGES: usize = 64;
pub const PAGE: usize = 0x1000;

/// Hub registers, from the hub's base (the "VHUB" word is IDENT0, at
/// +8: `driver::Hit::ident_at` points there and the identity words are
/// read relative to it, so `ident_at - IDENT0` is the hub's base).
pub mod hub {
    pub const AXICFG: usize = 0x000;
    pub const UIFCFG: usize = 0x004;
    pub const IDENT0: usize = 0x008;
    pub const IDENT1: usize = 0x00C;
    pub const IDENT2: usize = 0x010;
    pub const IDENT3: usize = 0x014;
    pub const INT_STS: usize = 0x050;
    pub const INT_CLR: usize = 0x058;
    pub const INT_MSK_SET: usize = 0x060;
    pub const INT_MSK_CLR: usize = 0x064;
    /// INT bits: MMU write violation, page-table invalid, cap exceeded.
    pub const INT_MMU_WRV: u32 = 1 << 5;
    pub const INT_MMU_PTI: u32 = 1 << 4;
    pub const INT_MMU_CAP: u32 = 1 << 3;
    /// The MMU's cache of translations.
    pub const MMUC_CONTROL: usize = 0x1000;
    pub const MMUC_ENABLE: u32 = 1 << 0;
    pub const MMUC_FLUSH: u32 = 1 << 1;
    pub const MMUC_FLUSHING: u32 = 1 << 2;
    /// The MMU proper.
    pub const MMU_CTL: usize = 0x1200;
    pub const MMU_CTL_ENABLE: u32 = 1 << 0;
    pub const MMU_CTL_TLB_CLEAR: u32 = 1 << 2;
    pub const MMU_CTL_TLB_CLEARING: u32 = 1 << 7;
    pub const MMU_CTL_WRITE_VIOLATION_ABORT: u32 = 1 << 11;
    pub const MMU_CTL_WRITE_VIOLATION: u32 = 1 << 12;
    pub const MMU_CTL_PT_INVALID_ENABLE: u32 = 1 << 16;
    pub const MMU_CTL_PT_INVALID_ABORT: u32 = 1 << 19;
    pub const MMU_CTL_PT_INVALID: u32 = 1 << 20;
    pub const MMU_CTL_CAP_EXCEEDED_ABORT: u32 = 1 << 26;
    pub const MMU_CTL_CAP_EXCEEDED: u32 = 1 << 27;
    /// Physical address of the page table, >> 12.
    pub const MMU_PT_PA_BASE: usize = 0x1204;
    pub const MMU_HIT: usize = 0x1208;
    pub const MMU_MISSES: usize = 0x120C;
    pub const MMU_STALLS: usize = 0x1210;
    pub const MMU_ADDR_CAP: usize = 0x1214;
    pub const MMU_SHOOT_DOWN: usize = 0x1218;
    pub const MMU_VIO_ID: usize = 0x122C;
    /// The page (>> 12) faulting accesses are sent to, with bit 31 set.
    pub const MMU_ILLEGAL_ADDR: usize = 0x1230;
    pub const MMU_ILLEGAL_ADDR_ENABLE: u32 = 1 << 31;
    pub const MMU_VIO_ADDR: usize = 0x1234;
    /// PA width 11:8, VA width 7:4, version 3:0.
    pub const MMU_DEBUG_INFO: usize = 0x1238;
    /// The region a read-only dump covers.
    pub const DUMP_WORDS: usize = 0x100 / 4;
}

/// Core registers, from the core's base.
pub mod core {
    pub const IDENT0: usize = 0x000;
    pub const IDENT1: usize = 0x004;
    pub const IDENT2: usize = 0x008;
    pub const MISCCFG: usize = 0x018;
    /// L2 cache control: enable bit 0, disable 1, clear 2.
    pub const L2CACTL: usize = 0x020;
    pub const L2CACTL_ENABLE: u32 = 1 << 0;
    pub const L2CACTL_CLEAR: u32 = 1 << 2;
    /// Slice caches: a 4-bit field each for the instruction, uniform,
    /// texture-data and texture-vertex caches; 0xF in each clears all.
    pub const SLCACTL: usize = 0x024;
    pub const SLCACTL_ALL: u32 = 0x0F0F_0F0F;
    /// L2T (texture) cache: flush bit 0 with the mode in 2:1 (flush 0,
    /// clear 1, clean 2) over the address range in L2TFLSTA..L2TFLEND;
    /// bit 8 flushes the TMU write combiner.
    pub const L2TCACTL: usize = 0x030;
    pub const L2TCACTL_FLUSH: u32 = 1 << 0;
    pub const L2TCACTL_MODE_FLUSH: u32 = 0 << 1;
    pub const L2TCACTL_MODE_CLEAN: u32 = 2 << 1;
    pub const L2TCACTL_TMUWCF: u32 = 1 << 8;
    pub const L2TFLSTA: usize = 0x034;
    pub const L2TFLEND: usize = 0x038;
    pub const INT_STS: usize = 0x050;
    pub const INT_CLR: usize = 0x058;
    pub const INT_MSK_SET: usize = 0x060;
    pub const INT_MSK_CLR: usize = 0x064;
    pub const INT_FRDONE: u32 = 1 << 0;
    pub const INT_FLDONE: u32 = 1 << 1;
    pub const INT_OUTOMEM: u32 = 1 << 2;
    /// Control thread 0 (binning) and 1 (rendering): status, end
    /// address, current address. Writing the end address with the
    /// current address set starts the thread, as on 2.1 (the clear of
    /// 12 November ran that way).
    pub const CT0CS: usize = 0x100;
    pub const CT1CS: usize = 0x104;
    pub const CT0EA: usize = 0x108;
    pub const CT1EA: usize = 0x10C;
    pub const CT0CA: usize = 0x110;
    pub const CT1CA: usize = 0x114;
    pub const PCS: usize = 0x130;
    pub const BFC: usize = 0x134;
    pub const RFC: usize = 0x138;
    /// CTnCS: bit 15 resets the thread, bit 5 says it is running (2.1).
    pub const CS_RESET: u32 = 1 << 15;
    pub const CS_RUNNING: u32 = 1 << 5;
    /// 4.2's queue: the binner's tile state address (with bit 1 set),
    /// each thread's queued list start and end, and the binner's tile
    /// allocation address and size.
    pub const CT0QTS: usize = 0x15C;
    pub const CT0QTS_ENABLE: u32 = 1 << 1;
    pub const CT0QBA: usize = 0x160;
    pub const CT1QBA: usize = 0x164;
    pub const CT0QEA: usize = 0x168;
    pub const CT1QEA: usize = 0x16C;
    pub const CT0QMA: usize = 0x170;
    pub const CT0QMS: usize = 0x174;
    /// The binner's pool: where it is (BPCA) and what is left (BPCS),
    /// read back after a bin; and its overflow block, address and size.
    pub const BPCA: usize = 0x300;
    pub const BPCS: usize = 0x304;
    pub const BPOA: usize = 0x308;
    pub const BPOS: usize = 0x30C;
    pub const ERR_STAT: usize = 0xF20;
    /// The region a read-only dump covers.
    pub const DUMP_WORDS: usize = 0xF40 / 4;
}
