//! Backplane and CM3 boot. Register layouts and the 43430 SRAM bank quirk
//! were checked against Infineon WHD; provenance is in LICENSES/wifi-whd.txt.
use crate::{
    Result,
    sdio::{Host, Sdio},
};
use alloc::vec::Vec;

const CC: u32 = 0x1800_0000;
const CLK: u32 = 0x1000e;
#[derive(Clone, Copy, Debug, Default)]
pub struct Core {
    pub id: u16,
    pub revision: u8,
    pub base: u32,
    pub wrapper: u32,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Firmware {
    Cyw43436,
    Cyw43436s, #[cfg(feature = "cr4")] Cyw43456,
    /// The Pi 4 Model B's CYW43455 (0x4345 revision 6): the same CR4
    /// silicon family as the CYW43456 and driven by the same path (9front's
    /// ether4330.c lists both revisions of 0x4345 with no other
    /// difference); only the firmware, NVRAM and CLM blob differ.
    #[cfg(feature = "cr4")]
    Cyw43455,
}
impl Firmware {
    pub fn stem(self) -> &'static str {
        match self {
            Self::Cyw43436 => "brcmfmac43436-sdio",
            Self::Cyw43436s => "brcmfmac43436s-sdio", #[cfg(feature = "cr4")] Self::Cyw43456 => "brcmfmac43456-sdio",
            #[cfg(feature = "cr4")]
            Self::Cyw43455 => "cyfmac43455-sdio",
        }
    }
}

pub struct Chip<H> {
    pub bus: Sdio<H>,
    window: Option<u32>,
    pub id: u16,
    pub revision: u8,
    pub cores: Vec<Core>,
    pub ram_size: u32, #[cfg(feature = "cr4")] pub ram_base: u32,
    pub sdio_base: u32,
    pub shared: u32,
    pub flow_stopped: bool,
    /// Bytes at the top of RAM the firmware keeps for save/restore. The
    /// shared-memory pointer is then published below them, not in the last
    /// word (see `boot`).
    pub save_restore: u32,
    /// What `boot` last saw at the end of its wait: chipcommon sr_control1,
    /// the last word of RAM, the word below the save/restore area. Only
    /// for reporting a failed boot; the board is the only test of it.
    pub boot_seen: [u32; 3],
    /// Milliseconds from starting the CM3 to the shared pointer appearing.
    pub boot_ms: u32,
}
impl<H: Host> Chip<H> {
    pub fn probe(host: H) -> Result<Self> {
        let mut s = Self {
            bus: Sdio::new(host),
            window: None,
            id: 0,
            revision: 0,
            cores: Vec::new(),
            ram_size: 0, #[cfg(feature = "cr4")] ram_base: 0,
            sdio_base: 0,
            shared: 0,
            flow_stopped: false,
            save_restore: 0,
            boot_seen: [0; 3],
            boot_ms: 0,
        };
        s.bus.enumerate()?;
        s.bus.write8(1, CLK, 0x28)?;
        s.bus.wait8(1, CLK, 0x40, 0x40, "wifi: ALP clock timeout")?;
        s.bus.write8(1, CLK, 0x21)?;
        s.bus.write8(1, 0x1000f, 0)?;
        let id = s.read32(CC)?;
        s.id = id as u16;
        s.revision = (id >> 16 & 15) as u8;
        s.firmware()?;
        if id >> 28 != 1 {
            return Err("wifi: unsupported backplane type");
        }
        s.enumerate_cores()?; #[cfg(feature = "cr4")] if s.id == CR4_CHIP { return s.probe_cr4(); }
        let arm = s.core(0x82a)?;
        let ram = s.core(0x80e)?;
        s.sdio_base = s.core(0x829)?.base;
        s.reset(arm, 0x20)?;
        // The radio must stay stopped while its CM3 and SRAM are changed.
        if let Ok(wlan) = s.core(0x812) {
            s.disable(wlan)?;
        }
        s.reset(ram, 0)?;
        let info = s.read32(ram.base)?;
        let banks = (info >> 4) & 15;
        if banks == 0 || ram.revision < 8 {
            return Err("wifi: unsupported SRAM geometry");
        }
        for bank in 0..banks {
            s.write32(ram.base + 0x10, bank)?;
            s.ram_size = s
                .ram_size
                .checked_add(((s.read32(ram.base + 0x40)? & 0x7f) + 1) * 8192)
                .ok_or("wifi: SRAM overflow")?;
        }
        if !(256 * 1024..=1024 * 1024).contains(&s.ram_size) {
            return Err("wifi: implausible SRAM size");
        }
        // WHD documents this bank's retention setting for 43430/43439.
        s.write32(ram.base + 0x10, 3)?;
        s.write32(ram.base + 0x44, 0)?;
        Ok(s)
    }
    pub fn firmware(&self) -> Result<Firmware> {
        match (self.id, self.revision) {
            (43430, 1) => Ok(Firmware::Cyw43436s),
            (43430, 2) | (43436, 0) => Ok(Firmware::Cyw43436), #[cfg(feature = "cr4")] (CR4_CHIP, 9) => Ok(Firmware::Cyw43456),
            #[cfg(feature = "cr4")]
            (CR4_CHIP, 6) => Ok(Firmware::Cyw43455),
            _ => Err("wifi: unsupported chip ID/revision"),
        }
    }
    pub fn core(&self, id: u16) -> Result<Core> {
        self.cores
            .iter()
            .find(|c| c.id == id)
            .copied()
            .ok_or("wifi: required core absent")
    }
    fn enumerate_cores(&mut self) -> Result<()> {
        let erom = self.read32(CC + 0xfc)?;
        if erom & 0xfff != 0 || !(0x1800_0000..0x1900_0000).contains(&erom) {
            return Err("wifi: invalid EROM pointer");
        }
        let mut current: Option<Core> = None;
        let mut cib = false;
        let mut n = 0;
        while n < 1024 {
            let d = self.read32(erom + n * 4)?;
            n += 1;
            if d & 1 == 0 {
                continue;
            }
            if cib {
                if d & 0xf != 1 {
                    return Err("wifi: bad EROM component");
                }
                current.as_mut().unwrap().revision = (d >> 24) as u8;
                cib = false;
            } else if d & 0xf == 0xf {
                if let Some(c) = current {
                    self.cores.push(c);
                }
                return Ok(());
            } else if d & 0xf == 1 {
                if let Some(c) = current.take() {
                    self.cores.push(c);
                }
                if self.cores.len() >= 32 {
                    return Err("wifi: too many cores");
                }
                current = Some(Core {
                    id: ((d >> 8) & 0xfff) as u16,
                    ..Core::default()
                });
                cib = true;
            } else if d & 0x7 == 5 {
                // An address descriptor can be followed by continuation
                // words: the high half of a 64-bit address (bit 3), and,
                // when the size field (bits 4-5) is 3, a size word and
                // possibly its own high half. Those words have no valid
                // bit of their own, so they must be consumed here or a
                // size that happens to be odd reads as a new descriptor.
                // The first version refused every size but 4 KiB; the
                // CYW43436 on the real board describes 8 KiB and larger
                // regions too, and bring-up stopped there.
                let wide = d & 0x8 != 0;
                if wide {
                    n += 1;
                }
                if d & 0x30 == 0x30 {
                    let size = self.read32(erom + n * 4)?;
                    n += 1;
                    if size & 0x8 != 0 {
                        n += 1;
                    }
                }
                // A region above 4 GiB is not a register block this
                // driver can reach through the 32-bit backplane window.
                if let (Some(c), false) = (current.as_mut(), wide) {
                    match (d >> 6) & 3 {
                        0 if c.base == 0 => c.base = d & 0xffff_f000,
                        2 | 3 if c.wrapper == 0 => c.wrapper = d & 0xffff_f000,
                        _ => {}
                    }
                }
            }
        }
        Err("wifi: unterminated EROM")
    }
    fn window(&mut self, addr: u32) -> Result<u32> {
        let w = addr & !0x7fff;
        if self.window != Some(w) {
            self.window = None;
            for i in 0..3 {
                self.bus.write8(1, 0x1000a + i, (w >> (8 + i * 8)) as u8)?;
            }
            self.window = Some(w);
        }
        Ok(addr & 0x7fff)
    }
    pub fn read32(&mut self, addr: u32) -> Result<u32> {
        if addr & 3 != 0 {
            return Err("wifi: unaligned backplane register");
        }
        let a = self.window(addr)? | 0x8000;
        let mut b = [0; 4];
        self.bus.read(1, a, true, &mut b)?;
        Ok(u32::from_le_bytes(b))
    }
    pub fn write32(&mut self, addr: u32, value: u32) -> Result<()> {
        if addr & 3 != 0 {
            return Err("wifi: unaligned backplane register");
        }
        let a = self.window(addr)? | 0x8000;
        self.bus.write(1, a, true, &value.to_le_bytes())
    }
    pub fn write_ram(&mut self, mut addr: u32, mut bytes: &[u8]) -> Result<()> {
        while !bytes.is_empty() {
            let a = self.window(addr)?;
            let n = bytes.len().min(0x8000 - a as usize).min(2048);
            self.bus.write(1, a, true, &bytes[..n])?;
            bytes = &bytes[n..];
            addr += n as u32;
        }
        Ok(())
    }
    fn disable(&mut self, c: Core) -> Result<()> {
        if c.wrapper == 0 {
            return Err("wifi: core wrapper absent");
        }
        let end = self.bus.host.now_ms() + 100;
        while self.read32(c.wrapper + 0x804)? != 0 {
            if self.bus.host.now_ms() >= end {
                return Err("wifi: core busy resetting");
            }
            self.bus.host.delay_ms(1);
        }
        self.write32(c.wrapper + 0x800, 1)?;
        self.bus.host.delay_ms(1);
        if self.read32(c.wrapper + 0x800)? & 1 == 0 {
            return Err("wifi: core reset not asserted");
        }
        Ok(())
    }
    fn reset(&mut self, c: Core, flags: u32) -> Result<()> {
        self.disable(c)?;
        self.write32(c.wrapper + 0x408, flags | 3)?;
        self.write32(c.wrapper + 0x800, 0)?;
        self.bus.host.delay_ms(1);
        if self.read32(c.wrapper + 0x800)? & 1 != 0 {
            return Err("wifi: core reset not released");
        }
        self.write32(c.wrapper + 0x408, flags | 1)
    }
    pub fn boot(&mut self, firmware: &[u8], nvram: &[u8]) -> Result<()> { #[cfg(feature = "cr4")] if self.ram_base != 0 { return self.boot_cr4(firmware, nvram); }
        let vars = nvram_pack(nvram)?;
        let start = self
            .ram_size
            .checked_sub(vars.len() as u32 + 4)
            .ok_or("wifi: NVRAM too big")?;
        if firmware.len() < 4 || firmware.len() > start as usize {
            return Err("wifi: firmware does not fit RAM");
        }
        // A 43430-family chip running with save/restore keeps the top
        // 64 KiB of RAM for saved state and publishes its shared pointer
        // at the last word below that area, not at the very end of RAM.
        // Whether it does is only known once the firmware runs: chipcommon
        // sr_control1 read 0 before download on the real CYW43436 and
        // 0x1f8 after, so the wait below decides, as Linux's brcmfmac does
        // (it too assumes 64 KiB for this chip). The word is cleared first
        // so a stale value cannot pass for a pointer; the firmware must
        // then fit below it.
        let below = self.ram_size - 64 * 1024 - 4;
        let family = self.id == 43430;
        if family && firmware.len() > below as usize {
            return Err("wifi: firmware overlaps save/restore RAM");
        }
        self.write32(self.ram_size - 4, 0)?;
        self.write_ram(0, firmware)?;
        if family {
            self.write32(below, 0)?;
        }
        self.write_ram(start, &vars)?;
        let words = vars.len() as u32 / 4;
        let token = words | (!words & 0xffff) << 16;
        self.write32(self.ram_size - 4, token)?;
        self.write32(self.sdio_base + 0x20, u32::MAX)?;
        self.write32(self.sdio_base + 0x48, 4 << 16)?;
        self.write32(self.sdio_base + 0x24, 0xf0)?;
        // CM3 boots from its ROM reset vector; unlike CR4, no reset vector
        // is patched from the first firmware word.
        self.reset(self.core(0x82a)?, 0)?;
        self.bus.write8(1, CLK, 0x10)?;
        self.bus
            .wait8(1, CLK, 0x80, 0x80, "wifi: HT clock timeout")?;
        self.bus.write8(1, CLK, 0x12)?;
        self.bus.enable(2)?;
        // Generous: a failure here costs only a retry, and `boot_ms`
        // records how long the firmware really took.
        let started = self.bus.host.now_ms();
        let end = started + 10_000;
        loop {
            let mut ptr = self.read32(self.ram_size - 4)?;
            if family && (ptr == 0 || ptr == token) && self.read32(CC + 0x508)? != 0 {
                ptr = self.read32(below)?;
                if ptr != 0 {
                    self.save_restore = 64 * 1024;
                }
            }
            if ptr != 0 && ptr != token {
                if ptr & 3 != 0 || ptr > self.ram_size - 32 {
                    return Err("wifi: invalid shared pointer");
                }
                let flags = self.read32(ptr)?;
                if !(1..=3).contains(&(flags & 0xff)) || flags & 0x600 != 0 {
                    return Err("wifi: shared version/trap");
                }
                self.shared = ptr;
                self.boot_ms = (self.bus.host.now_ms() - started) as u32;
                break;
            }
            if self.bus.host.now_ms() >= end {
                self.boot_seen = [
                    self.read32(CC + 0x508)?,
                    self.read32(self.ram_size - 4)?,
                    self.read32(self.ram_size - 64 * 1024 - 4)?,
                ];
                return Err("wifi: firmware shared-memory timeout");
            }
            self.bus.host.delay_ms(1);
        }
        Ok(())
    }
    pub fn frame_pending(&mut self) -> Result<bool> {
        let status = self.read32(self.sdio_base + 0x20)?;
        self.flow_stopped = status & 0x10 != 0;
        if status & 0x20 != 0 {
            self.write32(self.sdio_base + 0x20, 0x20)?;
        }
        if status & 0x80 != 0 {
            let mailbox = self.read32(self.sdio_base + 0x4c)?;
            self.write32(self.sdio_base + 0x40, 2)?;
            self.write32(self.sdio_base + 0x20, 0x80)?;
            if mailbox & 1 != 0 {
                return Err("wifi: firmware halted");
            }
            if mailbox >> 16 != 0 && mailbox >> 16 != 4 {
                return Err("wifi: SDPCM version mismatch");
            }
        }
        if status & 0x40 != 0 {
            self.write32(self.sdio_base + 0x20, 0x40)?;
            return Ok(true);
        }
        Ok(false)
    }
}

/// Firmware wants NUL-separated key=value strings, padded to words, and a
/// word-count/complement trailer at the last word of RAM (written by boot).
pub fn nvram_pack(text: &[u8]) -> Result<Vec<u8>> {
    let text = core::str::from_utf8(text).map_err(|_| "wifi: NVRAM is not text")?;
    let mut out = Vec::new();
    for line in text.lines() {
        let line = line.split('#').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        if !line.contains('=') || line.bytes().any(|b| b == 0 || !b.is_ascii()) {
            return Err("wifi: invalid NVRAM entry");
        }
        out.extend_from_slice(line.as_bytes());
        out.push(0);
    }
    if out.is_empty() || out.len() > 16384 {
        return Err("wifi: invalid NVRAM size");
    }
    out.push(0);
    out.resize(out.len().next_multiple_of(4), 0);
    Ok(out)
}

// The Pi 400's CYW43456 (the cr4 feature). Everything above is the
// CYW43436's path and is left exactly as it was, line for line, so the
// Zero's image is unchanged; `probe` and `boot` hand a CR4 chip to the
// functions here on the line where they would otherwise go on.
//
// What differs, from 9front's ether4330.c (MIT, LICENSES/wifi-9front.txt),
// which drives the same chip (0x4345 revision 9, with these same three
// Raspberry Pi files) - facts only, the code is our own:
// - the ARM is a Cortex-R4 (core 0x83e) with its own tightly coupled RAM
//   and no SOCSRAM core; the RAM's banks are counted in the CR4's own
//   registers (capability +0x04: two four-bit bank counts; bank index
//   +0x40; bank info +0x44, (bits 5:0 + 1) x 8 KiB each, as SOCSRAM's);
// - that RAM starts at 0x198000 on the backplane, not 0, so every RAM
//   address - the download, the NVRAM, the length token and the shared
//   pointer in the last word - is offset by it;
// - the core is held halted (wrapper I/O control bit 5, CPUHALT) rather
//   than in reset while its RAM is written, and does not start from a ROM
//   vector: the firmware's first word, its reset instruction, is written
//   to backplane address 0 before the halt is released.
// WHD (Apache-2.0) names the same halt bit and the reset-vector write for
// its own CR4 chips, so the two sources agree; the base is 9front's alone,
// and the board is the check (`wifi: chip ...` on serial, and the read-back
// of RAM's first word after the download).

/// The chip ID register's low half on a CYW43455/43456 (0x4345 = 17221).
#[cfg(feature = "cr4")]
pub const CR4_CHIP: u16 = 0x4345;
#[cfg(feature = "cr4")]
const CR4_CORE: u16 = 0x83e;
#[cfg(feature = "cr4")]
const CR4_HALT: u32 = 0x20;
#[cfg(feature = "cr4")]
pub const CR4_RAM_BASE: u32 = 0x19_8000;

#[cfg(feature = "cr4")]
impl<H: Host> Chip<H> {
    fn probe_cr4(mut self) -> Result<Self> {
        let arm = self.core(CR4_CORE)?;
        self.sdio_base = self.core(0x829)?.base;
        // Out of reset but halted: its bank registers answer only then,
        // and it must not run whatever its RAM holds from before.
        self.reset(arm, CR4_HALT)?;
        if let Ok(wlan) = self.core(0x812) {
            self.disable(wlan)?;
        }
        let cap = self.read32(arm.base + 0x04)?;
        let banks = (cap & 15) + ((cap >> 4) & 15);
        if banks == 0 {
            return Err("wifi: CR4 reports no RAM banks");
        }
        for bank in 0..banks {
            self.write32(arm.base + 0x40, bank)?;
            self.ram_size += ((self.read32(arm.base + 0x44)? & 0x3f) + 1) * 8192;
        }
        if !(256 * 1024..=2048 * 1024).contains(&self.ram_size) {
            return Err("wifi: implausible CR4 RAM size");
        }
        self.ram_base = CR4_RAM_BASE;
        Ok(self)
    }

    fn boot_cr4(&mut self, firmware: &[u8], nvram: &[u8]) -> Result<()> {
        let vars = nvram_pack(nvram)?;
        let base = self.ram_base;
        let top = base + self.ram_size;
        let start = self
            .ram_size
            .checked_sub(vars.len() as u32 + 4)
            .ok_or("wifi: NVRAM too big")?;
        if firmware.len() < 4 || firmware.len() > start as usize {
            return Err("wifi: firmware does not fit RAM");
        }
        let arm = self.core(CR4_CORE)?;
        // Cleared first, so a pointer left by an earlier boot cannot pass
        // for this one's.
        self.write32(top - 4, 0)?;
        self.write_ram(base, firmware)?;
        // One read back of the start: a wrong RAM base would take the
        // writes somewhere else, and this says so here, not as a timeout.
        let first = u32::from_le_bytes(firmware[..4].try_into().unwrap());
        if self.read32(base)? != first {
            return Err("wifi: CR4 RAM did not keep the firmware (RAM base?)");
        }
        self.write_ram(base + start, &vars)?;
        let words = vars.len() as u32 / 4;
        let token = words | (!words & 0xffff) << 16;
        self.write32(top - 4, token)?;
        self.write32(self.sdio_base + 0x20, u32::MAX)?;
        self.write32(self.sdio_base + 0x48, 4 << 16)?;
        self.write32(self.sdio_base + 0x24, 0xf0)?;
        // WHD writes and reads back the same word for its CR4 chips.
        self.write32(0, first)?;
        if self.read32(0)? != first {
            return Err("wifi: CR4 reset vector did not take");
        }
        self.reset(arm, 0)?;
        self.bus.write8(1, CLK, 0x10)?;
        self.bus.wait8(1, CLK, 0x80, 0x80, "wifi: HT clock timeout")?;
        self.bus.write8(1, CLK, 0x12)?;
        self.bus.enable(2)?;
        let started = self.bus.host.now_ms();
        let end = started + 10_000;
        loop {
            let ptr = self.read32(top - 4)?;
            if ptr != 0 && ptr != token {
                if ptr & 3 != 0 || ptr < base || ptr > top - 32 {
                    self.boot_seen = [0, ptr, 0];
                    return Err("wifi: invalid shared pointer");
                }
                let flags = self.read32(ptr)?;
                if !(1..=3).contains(&(flags & 0xff)) || flags & 0x600 != 0 {
                    return Err("wifi: shared version/trap");
                }
                self.shared = ptr;
                self.boot_ms = (self.bus.host.now_ms() - started) as u32;
                return Ok(());
            }
            if self.bus.host.now_ms() >= end {
                self.boot_seen = [0, ptr, 0];
                return Err("wifi: firmware shared-memory timeout");
            }
            self.bus.host.delay_ms(1);
        }
    }
}
