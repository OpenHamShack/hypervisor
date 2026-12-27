//! C6745 host-test bus. Register facts: SPRS377F tables 3-5, 6-5..7,
//! 6-12..14; SPRUH91D chapters 7, 16, 20, 24, 27 and 28; SPRU041J
//! section 4.3 (PWRDEMU). No board firmware tables.
use crate::{
    configuration::{Configuration, ConfigurationPins},
    execute::{Bus, BusError},
    spi::Spi,
};

pub const L2_BYTES: usize = 256 * 1024;
pub const L1_BYTES: usize = 32 * 1024;
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Range {
    pub start: u32,
    pub end: u32,
}
/// One caller-clocked McASP slot, before serial formatting. Only serializers
/// selected by `active` carry words. These are internal digital signals.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TransmitSlot {
    pub active: u16,
    pub words: [u32; 16],
}
/// Simultaneous input words at the unformatted serial slot boundary.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ReceiveSlot {
    pub active: u16,
    pub words: [u32; 16],
}
/// Caller-owned RAM, little endian. Unmapped/reserved peripherals trap.
/// EDMA and McASP have no automatic sample source: input is supplied explicitly.
pub struct Machine<'a> {
    l2: &'a mut [u8],
    l1p: &'a mut [u8],
    l1d: &'a mut [u8],
    opaque: [Option<Range>; 16],
    pub intc: InterruptController,
    mcasp: [McAsp; 2],
    edma: Edma,
    pll: [u32; 0x70],
    pll_go: u8,
    emu_cycles: u64,
    emu_enabled: bool,
    emu_high: u32,
    syscfg: [u32; 100],
    unlocked: bool,
    psc: [Psc; 2],
    gpio: [[u32; 10]; 5],
    gpio_enable: u32,
    spi: [Spi<'a>; 2],
    configuration: Option<Configuration<'a>>,
    timers: [Timer; 2],
}
impl<'a> Machine<'a> {
    pub fn new(l2: &'a mut [u8], l1p: &'a mut [u8], l1d: &'a mut [u8]) -> Result<Self, BusError> {
        if l2.len() != L2_BYTES || l1p.len() != L1_BYTES || l1d.len() != L1_BYTES {
            return Err(BusError::Device(0x00800000));
        }
        Ok(Self {
            l2,
            l1p,
            l1d,
            opaque: [None; 16],
            intc: InterruptController::default(),
            mcasp: [McAsp::default(); 2],
            edma: Edma::default(),
            pll: [0; 0x70],
            pll_go: 0,
            emu_cycles: 0,
            emu_enabled: false,
            emu_high: 0,
            syscfg: [0; 100],
            unlocked: false,
            psc: [Psc::default(); 2],
            gpio: [[u32::MAX, 0, 0, 0, 0, 0, 0, 0, 0, 0]; 5],
            gpio_enable: 0,
            spi: core::array::from_fn(|_| Spi::default()),
            configuration: None,
            timers: [Timer::default(); 2],
        })
    }
    /// Exclusions apply to data and instruction access, including DMA and aliases.
    pub fn exclude(&mut self, range: Range) -> Result<(), BusError> {
        let start = canonical(range.start);
        let end = start
            .checked_add(
                range
                    .end
                    .checked_sub(range.start)
                    .ok_or(BusError::Device(range.start))?,
            )
            .ok_or(BusError::Device(range.start))?;
        if start == end {
            return Err(BusError::Device(range.start));
        }
        let slot = self
            .opaque
            .iter_mut()
            .find(|s| s.is_none())
            .ok_or(BusError::Device(range.start))?;
        *slot = Some(Range { start, end });
        Ok(())
    }
    pub fn load_section(&mut self, address: u32, bytes: &[u8]) -> Result<(), BusError> {
        self.check(address, bytes.len())?;
        let (ram, off) = self.ram_mut(address)?;
        ram.get_mut(
            off..off
                .checked_add(bytes.len())
                .ok_or(BusError::Unmapped(address))?,
        )
        .ok_or(BusError::Unmapped(address))?
        .copy_from_slice(bytes);
        Ok(())
    }
    fn check(&self, address: u32, n: usize) -> Result<(), BusError> {
        let a = canonical(address);
        let end = a
            .checked_add(u32::try_from(n).map_err(|_| BusError::Unmapped(address))?)
            .ok_or(BusError::Unmapped(address))?;
        if self
            .opaque
            .iter()
            .flatten()
            .any(|r| a < r.end && r.start < end)
        {
            return Err(BusError::Opaque(address));
        }
        Ok(())
    }
    fn ram(&self, address: u32) -> Result<(&[u8], usize), BusError> {
        let a = canonical(address);
        match a {
            0x00800000..=0x0083ffff => Ok((self.l2, (a - 0x00800000) as usize)),
            0x00e00000..=0x00e07fff => Ok((self.l1p, (a - 0x00e00000) as usize)),
            0x00f00000..=0x00f07fff => Ok((self.l1d, (a - 0x00f00000) as usize)),
            _ => Err(BusError::Unmapped(address)),
        }
    }
    fn ram_mut(&mut self, address: u32) -> Result<(&mut [u8], usize), BusError> {
        let a = canonical(address);
        match a {
            0x00800000..=0x0083ffff => Ok((self.l2, (a - 0x00800000) as usize)),
            0x00e00000..=0x00e07fff => Ok((self.l1p, (a - 0x00e00000) as usize)),
            0x00f00000..=0x00f07fff => Ok((self.l1d, (a - 0x00f00000) as usize)),
            _ => Err(BusError::Unmapped(address)),
        }
    }
    /// Supply one completed serial word. No RF/transmitter interface exists.
    pub fn receive_word(
        &mut self,
        port: usize,
        serializer: usize,
        word: u32,
    ) -> Result<(), BusError> {
        let m = self
            .mcasp
            .get_mut(port)
            .ok_or(BusError::Device(0x01d00000))?;
        if serializer >= if port == 0 { 16 } else { 12 }
            || m.regs[0x180 / 4 + serializer] & 3 != 2
            || m.regs[0x44 / 4] & 4 == 0
        {
            return Err(BusError::Device(0x01d00000 + port as u32 * 0x4000));
        }
        if m.ready & (1 << serializer) != 0 {
            m.regs[0x80 / 4] |= 1;
        }
        m.rx[serializer] = word;
        m.ready |= 1 << serializer;
        self.receive_data_event(port)
    }
    /// Clock all receive serializers together. Reject a missing/unconnected
    /// lane before changing buffers; a complete slot produces one DMA request.
    /// Like `transmit_slot`, this requires the caller's external clock.
    pub fn receive_slot(
        &mut self,
        port: usize,
        frame_start: bool,
        slot: &ReceiveSlot,
    ) -> Result<(), BusError> {
        let address = 0x01d00000 + port.min(2) as u32 * 0x4000;
        let m = self.mcasp.get_mut(port).ok_or(BusError::Device(address))?;
        if slot.active == 0
            || slot.active != m.active(2)
            || (port == 1 && slot.active & 0xf000 != 0)
            || m.regs[0x44 / 4] & 31 != 31
        {
            return Err(BusError::Device(address));
        }
        if m.ready & slot.active != 0 {
            m.regs[0x80 / 4] |= 1; // ROVRN: unread holding register overwritten.
        }
        for n in 0..16 {
            if slot.active & (1 << n) != 0 {
                m.rx[n] = slot.words[n];
            }
        }
        m.ready |= slot.active;
        if frame_start {
            m.regs[0x80 / 4] |= 1 << 6;
            if m.regs[0x7c / 4] & (1 << 6) != 0 {
                self.intc.set_event(61)?;
            }
        }
        self.receive_data_event(port)
    }
    fn receive_data_event(&mut self, port: usize) -> Result<(), BusError> {
        let m = &mut self.mcasp[port];
        if m.ready & m.active(2) == m.active(2) {
            m.regs[0x80 / 4] |= 1 << 5;
            if m.regs[0x7c / 4] & (1 << 5) != 0 {
                self.intc.set_event(61)?;
            }
            self.dma_event(port * 2)?;
        }
        Ok(())
    }
    /// Clock one active slot on all transmit serializers together. The caller
    /// supplies the clock/frame boundary; CPU time alone never shifts data.
    /// Snapshot XBUF before its empty event can refill it through EDMA. This
    /// preserves the hardware buffering between the guest ISR and the peer.
    /// Bit clocks, formatting, inactive slots and frame lengths are caller-owned.
    pub fn transmit_slot(
        &mut self,
        port: usize,
        frame_start: bool,
    ) -> Result<TransmitSlot, BusError> {
        let address = 0x01d00000 + port.min(2) as u32 * 0x4000;
        let m = self.mcasp.get_mut(port).ok_or(BusError::Device(address))?;
        let active = m.active(1);
        if active == 0 || m.regs[0x44 / 4] & 0x1f00 != 0x1f00 {
            return Err(BusError::Device(address));
        }
        if m.tx_empty & active != 0 {
            m.regs[0xc0 / 4] |= 1; // XUNDRN; unsupported output is not invented.
            return Err(BusError::Device(address + 0xc0));
        }
        let slot = TransmitSlot {
            active,
            words: m.tx,
        };
        m.tx_empty = active;
        m.regs[0xc0 / 4] |= (1 << 5) | if frame_start { 1 << 6 } else { 0 };
        // AXINT exists when XBUF empties, before logical EDMA completion
        // clears XDATA. Preserve that causal edge even with immediate DMA.
        if m.regs[0xbc / 4] & (1 << 5) != 0 {
            self.intc.set_event(61)?;
        }
        self.dma_event(port * 2 + 1)?;
        Ok(slot)
    }
    /// One actual peripheral/software event advances PaRAM, never a PC hook.
    pub fn dma_event(&mut self, channel: usize) -> Result<(), BusError> {
        if channel >= 32 {
            return Err(BusError::Device(0x01c00000));
        }
        self.edma.er |= 1 << channel;
        if self.edma.eer & (1 << channel) == 0 {
            return Ok(());
        }
        self.transfer(channel)
    }
    fn transfer(&mut self, channel: usize) -> Result<(), BusError> {
        let mut p = self.edma.param[channel];
        let opt = p[0];
        // FIFO addressing, chaining and early completion need TC-level models.
        if opt & ((1 << 0) | (1 << 1) | (1 << 11) | (3 << 22)) != 0 {
            return Err(BusError::Device(0x01c04000 + channel as u32 * 32));
        }
        if opt >> 12 & 63 >= 32 {
            return Err(BusError::Device(0x01c04000 + channel as u32 * 32));
        }
        let acnt = p[2] & 0xffff;
        let bcnt = p[2] >> 16;
        let ccnt = p[7] & 0xffff;
        if acnt == 0 || bcnt == 0 || ccnt == 0 {
            return Err(BusError::Device(0x01c04000 + channel as u32 * 32));
        }
        let arrays = if opt & 4 != 0 { bcnt } else { 1 };
        if acnt as u64 * arrays as u64 > 65536 {
            return Err(BusError::Device(0x01c04000 + channel as u32 * 32));
        }
        let mut src = p[1];
        let mut dst = p[3];
        for _ in 0..arrays {
            // Word-sized accesses retain McASP data-port semantics.
            let mut n = 0;
            while n < acnt {
                let size = if acnt - n >= 4 && (src.wrapping_add(n) | dst.wrapping_add(n)) & 3 == 0
                {
                    4
                } else {
                    1
                };
                // McASP arrays are port transactions: one word per active
                // serializer through the same DMA data port (SPRUH91D
                // 24.0.21.3.2). They are not linear peripheral-register copies.
                let source = if matches!(src, 0x01d02000 | 0x01d06000) {
                    src
                } else {
                    src.wrapping_add(n)
                };
                let destination = if matches!(dst, 0x01d02000 | 0x01d06000) {
                    dst
                } else {
                    dst.wrapping_add(n)
                };
                let v = self.load(source, size as u8)?;
                self.store(destination, size as u8, v)?;
                n += size;
            }
            src = src.wrapping_add(p[4] as i16 as i32 as u32);
            dst = dst.wrapping_add((p[4] >> 16) as i16 as i32 as u32);
        }
        self.edma.er &= !(1 << channel);
        let remaining_b = bcnt - arrays;
        let remaining_c = ccnt - u32::from(remaining_b == 0);
        p[1] = src;
        p[3] = dst;
        if remaining_b == 0 && remaining_c != 0 {
            // In A-sync, CIDX is applied to the beginning of the last array;
            // in AB-sync, to the beginning of the frame (SPRUH91D 16.2.4).
            let steps = if opt & 4 != 0 { arrays } else { 1 };
            p[1] = src
                .wrapping_sub((p[4] as i16 as i32).wrapping_mul(steps as i32) as u32)
                .wrapping_add(p[6] as i16 as i32 as u32);
            p[3] = dst
                .wrapping_sub(((p[4] >> 16) as i16 as i32).wrapping_mul(steps as i32) as u32)
                .wrapping_add((p[6] >> 16) as i16 as i32 as u32);
            p[2] = acnt | (if opt & 4 != 0 { bcnt } else { p[5] >> 16 }) << 16;
        } else {
            p[2] = acnt | remaining_b << 16;
        }
        p[7] = remaining_c;
        if remaining_c == 0 {
            if opt & (1 << 20) != 0 {
                self.edma.ipr |= 1 << ((opt >> 12) & 31);
            }
            let link = p[5] & 0xffff;
            if opt & 8 == 0 && link != 0xffff {
                // SPRUH91D 16.2.3.2.12: LINK ignores its upper two bits,
                // accepting both literal and PaRAM-relative addresses.
                let offset = link & 0x3fff;
                if offset >= self.edma.param.len() as u32 * 32 || offset & 31 != 0 {
                    return Err(BusError::Device(0x01c04000 + offset));
                }
                p = self.edma.param[(offset / 32) as usize];
            }
        } else if opt & (1 << 21) != 0 {
            self.edma.ipr |= 1 << ((opt >> 12) & 31);
        }
        self.edma.param[channel] = p;
        Ok(())
    }
    /// Attach a known opaque FPGA image to SPI0's flash-output/clock wires.
    /// No FPGA application logic, RF output or automatic sample source is added.
    pub fn attach_fpga_configuration(
        &mut self,
        pins: ConfigurationPins,
        expected: &'a [u8],
    ) -> Result<(), BusError> {
        if self.configuration.is_some() {
            return Err(BusError::Device(0x01e26000));
        }
        self.configuration = Some(Configuration::new(pins, expected)?);
        Ok(())
    }
    /// True only after reset and a complete matching opaque configuration.
    pub fn configuration_complete(&self) -> bool {
        self.configuration.as_ref().is_some_and(|c| c.done())
    }
    fn configuration_pins(&self, pair: usize, mut inputs: u32) -> u32 {
        if let Some(c) = &self.configuration {
            for (pin, high) in [(c.pins.nstatus, c.status()), (c.pins.done, c.done())] {
                if pin as usize / 32 == pair {
                    let bit = 1 << (pin % 32);
                    inputs = (inputs & !bit) | if high { bit } else { 0 };
                }
            }
        }
        inputs
    }
    fn gpio_read(&self, off: u32) -> Result<u32, BusError> {
        if off == 0 {
            return Ok(0x44830105);
        } // SPRUH91D table 20-3.
        if off == 8 {
            return Ok(self.gpio_enable);
        }
        if !(0x10..0xd8).contains(&off) {
            return Err(BusError::Unmapped(0x01e26000 + off));
        }
        let n = ((off - 0x10) / 0x28) as usize;
        let r = (((off - 0x10) % 0x28) / 4) as usize;
        Ok(match r {
            2 | 3 => self.gpio[n][1],
            4 => {
                (self.configuration_pins(n, self.gpio[n][4]) & self.gpio[n][0])
                    | (self.gpio[n][1] & !self.gpio[n][0])
            }
            6 => self.gpio[n][5],
            8 => self.gpio[n][7],
            _ => self.gpio[n][r],
        })
    }
    fn gpio_write(&mut self, off: u32, v: u32) -> Result<(), BusError> {
        self.gpio_read(off)?;
        if off == 0 {
            return Ok(());
        }
        if off == 8 {
            self.gpio_enable = v & 0x1ff;
            return Ok(());
        }
        let n = ((off - 0x10) / 0x28) as usize;
        let r = (((off - 0x10) % 0x28) / 4) as usize;
        let v = if n == 4 { v & 0xffff } else { v };
        match r {
            0 | 1 => self.gpio[n][r] = v,
            2 => self.gpio[n][1] |= v,
            3 => self.gpio[n][1] &= !v,
            5 => self.gpio[n][5] |= v,
            6 => self.gpio[n][5] &= !v,
            7 => self.gpio[n][7] |= v,
            8 => self.gpio[n][7] &= !v,
            9 => self.gpio[n][9] &= !v,
            _ => return Err(BusError::ReadOnly(0x01e26000 + off)),
        }
        if let Some(c) = &mut self.configuration {
            let pin = c.pins.nconfig as usize;
            let bit = 1 << (pin % 32);
            let g = &self.gpio[pin / 32];
            // nCONFIG has a board pull-up while the DSP pad is an input.
            c.nconfig(g[0] & bit != 0 || g[1] & bit != 0);
        }
        Ok(())
    }
    /// Attach an EN25QH32A array to one physical active-low chip select.
    pub fn attach_spi_flash(
        &mut self,
        port: usize,
        cs: u8,
        bytes: &'a [u8],
    ) -> Result<(), BusError> {
        self.spi
            .get_mut(port)
            .ok_or(BusError::Device(0x01c41000))?
            .attach_flash(cs, bytes)
    }
    fn read_mmio(&mut self, a: u32) -> Result<u32, BusError> {
        match a {
            0x01c41000..=0x01c41064 => self.spi[0].read(a - 0x01c41000),
            0x01e12000..=0x01e12064 => self.spi[1].read(a - 0x01e12000),
            0x01e26000..=0x01e260d8 => self.gpio_read(a - 0x01e26000),
            0x01c14038..=0x01c1418c => {
                let off = a - 0x01c14000;
                if !syscfg_register(off) {
                    return Err(BusError::Unmapped(a));
                }
                Ok(self.syscfg[(off / 4) as usize])
            }
            0x01c10000..=0x01c10fff => self.psc[0].read(a - 0x01c10000),
            0x01e27000..=0x01e27fff => self.psc[1].read(a - 0x01e27000),
            0x01800000..=0x0180010c => self.intc.read(a - 0x01800000),
            0x01c11000..=0x01c111f4 => {
                let off = a - 0x01c11000;
                if !pll_register(off) {
                    return Err(BusError::Unmapped(a));
                }
                if off == 0x1f0 {
                    self.emu_high = (self.emu_cycles >> 34) as u32;
                    return Ok((self.emu_cycles >> 2) as u32);
                }
                if off == 0x1f4 {
                    return Ok(self.emu_high);
                }
                Ok(if off == 0x13c {
                    u32::from(self.pll_go != 0)
                } else {
                    self.pll[(off / 4) as usize]
                })
            }
            0x01c20000..=0x01c20044 | 0x01c21000..=0x01c21044 => {
                self.timers[((a - 0x01c20000) / 0x1000) as usize].read(a & 0xfff)
            }
            0x01d00000..=0x01d002bc | 0x01d04000..=0x01d042bc => {
                self.mcasp[((a - 0x01d00000) / 0x4000) as usize].read(a & 0x3fff)
            }
            0x01d02000 | 0x01d06000 => self.mcasp[((a - 0x01d02000) / 0x4000) as usize].read_data(),
            0x01c00000..=0x01c07fff => self.edma.read(a - 0x01c00000),
            _ => Err(BusError::Unmapped(a)),
        }
    }
    fn write_mmio(&mut self, a: u32, v: u32) -> Result<(), BusError> {
        match a {
            0x01c41000..=0x01c41064 => {
                self.spi[0].write(a - 0x01c41000, v)?;
                if let Some(byte) = self.spi[0].read_byte.take()
                    && let Some(c) = &mut self.configuration {
                    c.byte(byte);
                }
                Ok(())
            }
            0x01e12000..=0x01e12064 => self.spi[1].write(a - 0x01e12000, v),
            0x01e26000..=0x01e260d8 => self.gpio_write(a - 0x01e26000, v),
            0x01c14038..=0x01c1418c => {
                let off = a - 0x01c14000;
                if !syscfg_register(off) {
                    return Err(BusError::Unmapped(a));
                }
                if off == 0x38 {
                    self.unlocked = false;
                    self.syscfg[0x38 / 4] = v;
                } else if off == 0x3c {
                    self.unlocked = self.syscfg[0x38 / 4] == 0x83e70b13 && v == 0x95a4f1e0;
                    self.syscfg[0x3c / 4] = v;
                } else if self.unlocked {
                    self.syscfg[(off / 4) as usize] = v;
                }
                Ok(())
            }
            0x01c10000..=0x01c10fff => self.psc[0].write(a - 0x01c10000, v),
            0x01e27000..=0x01e27fff => self.psc[1].write(a - 0x01e27000, v),
            0x01800000..=0x0180010c => self.intc.write(a - 0x01800000, v),
            0x01c11000..=0x01c111f4 => {
                let off = a - 0x01c11000;
                if !pll_register(off) {
                    return Err(BusError::Unmapped(a));
                }
                if matches!(off, 0 | 0xe4 | 0x13c | 0x14c | 0x150) {
                    return Err(BusError::ReadOnly(a));
                }
                if off == 0x1f0 {
                    self.emu_enabled = true;
                    return Ok(());
                }
                if off == 0x1f4 {
                    return Ok(());
                }
                if off == 0x138 {
                    if v & 1 != 0 {
                        self.pll_go = 2;
                    }
                } else {
                    self.pll[(off / 4) as usize] = v;
                }
                Ok(())
            }
            0x01c20000..=0x01c20044 | 0x01c21000..=0x01c21044 => {
                self.timers[((a - 0x01c20000) / 0x1000) as usize].write(a & 0xfff, v)
            }
            0x01d00000..=0x01d002bc | 0x01d04000..=0x01d042bc => {
                let port = ((a - 0x01d00000) / 0x4000) as usize;
                let m = &mut self.mcasp[port];
                let old = m.regs[0x44 / 4];
                m.write(a & 0x3fff, v)?;
                // XSRCLR release requests the initial buffer, without clocks.
                if old & 0x400 == 0 && m.regs[0x44 / 4] & 0x400 != 0 && m.active(1) != 0 {
                    if m.regs[0xbc / 4] & (1 << 5) != 0 {
                        self.intc.set_event(61)?;
                    }
                    self.dma_event(port * 2 + 1)?;
                }
                Ok(())
            }
            0x01d02000 | 0x01d06000 => {
                self.mcasp[((a - 0x01d02000) / 0x4000) as usize].write_data(v)
            }
            0x01c00000..=0x01c07fff => {
                let off = a - 0x01c00000;
                self.edma.write(off, v)?;
                let enabled_pending = matches!(off, 0x1030 | 0x2030 | 0x2230);
                if enabled_pending || matches!(off, 0x1010 | 0x2010 | 0x2210) {
                    for n in 0..32 {
                        let requests = if enabled_pending {
                            self.edma.er & self.edma.eer
                        } else {
                            v
                        };
                        if requests & (1 << n) != 0 {
                            self.transfer(n)?;
                        }
                    }
                }
                Ok(())
            }
            _ => Err(BusError::Unmapped(a)),
        }
    }
}
impl Bus for Machine<'_> {
    fn fetch(&self, a: u32) -> Result<u32, BusError> {
        if a & 3 != 0 {
            return Err(BusError::Alignment(a));
        }
        self.check(a, 4)?;
        let (ram, off) = self.ram(a)?;
        Ok(u32::from_le_bytes(
            ram.get(off..off + 4)
                .ok_or(BusError::Unmapped(a))?
                .try_into()
                .unwrap(),
        ))
    }
    fn fetch_packet(&self, address: u32) -> Result<[u32; 8], BusError> {
        if address & 31 != 0 {
            return Err(BusError::Alignment(address));
        }
        self.check(address, 32)?;
        let (ram, off) = self.ram(address)?;
        let bytes = ram.get(off..off + 32).ok_or(BusError::Unmapped(address))?;
        let mut words = [0; 8];
        for (w, b) in words.iter_mut().zip(bytes.chunks_exact(4)) {
            *w = u32::from_le_bytes(b.try_into().unwrap());
        }
        Ok(words)
    }
    fn load(&mut self, a: u32, bytes: u8) -> Result<u64, BusError> {
        if !matches!(bytes, 1 | 2 | 4 | 8) {
            return Err(BusError::Device(a));
        }
        self.check(a, bytes as usize)?;
        if let Ok((ram, off)) = self.ram(a) {
            let mut out = [0; 8];
            out[..bytes as usize].copy_from_slice(
                ram.get(off..off + bytes as usize)
                    .ok_or(BusError::Unmapped(a))?,
            );
            return Ok(u64::from_le_bytes(out));
        }
        if bytes != 4 || a & 3 != 0 {
            return Err(BusError::Alignment(a));
        }
        self.read_mmio(a).map(u64::from)
    }
    fn store(&mut self, a: u32, bytes: u8, v: u64) -> Result<(), BusError> {
        if !matches!(bytes, 1 | 2 | 4 | 8) {
            return Err(BusError::Device(a));
        }
        self.check(a, bytes as usize)?;
        if let Ok((ram, off)) = self.ram_mut(a) {
            ram.get_mut(off..off + bytes as usize)
                .ok_or(BusError::Unmapped(a))?
                .copy_from_slice(&v.to_le_bytes()[..bytes as usize]);
            return Ok(());
        }
        if bytes != 4 || a & 3 != 0 {
            return Err(BusError::Alignment(a));
        }
        self.write_mmio(a, v as u32)
    }
    fn tick(&mut self) -> Result<(), BusError> {
        self.intc.tick();
        self.pll_go = self.pll_go.saturating_sub(1);
        if self.emu_enabled {
            self.emu_cycles = self.emu_cycles.wrapping_add(1);
        }
        for p in &mut self.psc {
            p.tick();
        }
        for n in 0..2 {
            if self.timers[n].tick()? {
                self.intc.set_event(if n == 0 { 4 } else { 40 })?;
            }
        }
        let mcasp = self.mcasp.iter().any(|m| {
            m.regs[0x80 / 4] & m.regs[0x7c / 4] != 0 || m.regs[0xc0 / 4] & m.regs[0xbc / 4] != 0
        });
        self.intc.set_level(61, mcasp)?;
        Ok(())
    }
    fn interrupts(&self) -> u16 {
        self.intc.interrupts()
    }
}
pub fn canonical(a: u32) -> u32 {
    match a {
        0x11800000..=0x1183ffff | 0x11e00000..=0x11e07fff | 0x11f00000..=0x11f07fff => {
            a - 0x11000000
        }
        _ => a,
    }
}
fn pll_register(off: u32) -> bool {
    matches!(
        off,
        0x1f0
            | 0x1f4
            | 0
            | 0xe4
            | 0x100
            | 0x104
            | 0x110
            | 0x114
            | 0x118
            | 0x11c
            | 0x120
            | 0x124
            | 0x128
            | 0x138
            | 0x13c
            | 0x140
            | 0x144
            | 0x148
            | 0x14c
            | 0x150
            | 0x160
            | 0x164
            | 0x168
            | 0x16c
    )
}

#[derive(Default)]
pub struct InterruptController {
    flags: [u32; 4],
    mask: [u32; 4],
    mux: [u32; 3],
    levels: [u32; 4],
    pulses: [u32; 4],
    next_pulses: [u32; 4],
}
impl InterruptController {
    pub fn set_event(&mut self, n: u8) -> Result<(), BusError> {
        if n >= 128 {
            return Err(BusError::Device(0x01800000));
        }
        self.flags[n as usize / 32] |= 1 << (n % 32);
        self.next_pulses[n as usize / 32] |= 1 << (n % 32);
        Ok(())
    }
    /// A device event input, separate from the event combiner's sticky flags
    /// (SPRUFK5A 7.2.1-7.2.3). Direct INTMUX inputs follow this signal.
    pub fn set_level(&mut self, n: u8, asserted: bool) -> Result<(), BusError> {
        if n >= 128 {
            return Err(BusError::Device(0x01800000));
        }
        let index = n as usize / 32;
        let bit = 1 << (n % 32);
        if asserted {
            self.levels[index] |= bit;
            self.flags[index] |= bit;
        } else {
            self.levels[index] &= !bit;
        }
        Ok(())
    }
    fn tick(&mut self) {
        self.pulses = self.next_pulses;
        self.next_pulses = [0; 4];
    }
    pub fn interrupts(&self) -> u16 {
        let mut out = 0;
        for n in 0..12 {
            let event = (self.mux[n / 4] >> (n % 4 * 8) & 127) as usize;
            let set = if event < 4 {
                self.flags[event] & !self.mask[event] != 0
            } else {
                (self.levels[event / 32] | self.pulses[event / 32] | self.next_pulses[event / 32])
                    & (1 << (event % 32))
                    != 0
            };
            if set {
                out |= 1 << (n + 4);
            }
        }
        out
    }
    fn read(&self, off: u32) -> Result<u32, BusError> {
        Ok(match off {
            0..=0xc => self.flags[(off / 4) as usize],
            0x80..=0x8c => self.mask[((off - 0x80) / 4) as usize],
            0xa0..=0xac => {
                let n = ((off - 0xa0) / 4) as usize;
                self.flags[n] & !self.mask[n]
            }
            0x104..=0x10c => self.mux[((off - 0x104) / 4) as usize],
            _ => return Err(BusError::Unmapped(0x01800000 + off)),
        })
    }
    fn write(&mut self, off: u32, v: u32) -> Result<(), BusError> {
        match off {
            0x20..=0x2c => self.flags[((off - 0x20) / 4) as usize] |= v,
            0x40..=0x4c => self.flags[((off - 0x40) / 4) as usize] &= !v,
            0x80..=0x8c => self.mask[((off - 0x80) / 4) as usize] = v,
            0x104..=0x10c => self.mux[((off - 0x104) / 4) as usize] = v & 0x7f7f7f7f,
            _ => return Err(BusError::Unmapped(0x01800000 + off)),
        }
        Ok(())
    }
}
#[derive(Clone, Copy)]
struct McAsp {
    regs: [u32; 128],
    rx: [u32; 16],
    ready: u16,
    tx: [u32; 16],
    tx_empty: u16,
}
impl Default for McAsp {
    fn default() -> Self {
        Self {
            regs: [0; 128],
            rx: [0; 16],
            ready: 0,
            tx: [0; 16],
            tx_empty: 0,
        }
    }
}
impl McAsp {
    fn active(&self, mode: u32) -> u16 {
        self.regs[0x180 / 4..0x1c0 / 4]
            .iter()
            .enumerate()
            .fold(0, |mask, (n, r)| {
                mask | if r & 3 == mode { 1 << n } else { 0 }
            })
    }
    fn write_buffer(&mut self, n: usize, value: u32) {
        self.tx[n] = value;
        self.tx_empty &= !(1 << n);
        if self.tx_empty & self.active(1) == 0 {
            self.regs[0xc0 / 4] &= !(1 << 5);
        }
    }
    fn write_data(&mut self, value: u32) -> Result<(), BusError> {
        let waiting = self.tx_empty & self.active(1);
        if waiting == 0 {
            self.regs[0xc0 / 4] |= 1 << 7; // XDMAERR, no active buffer to service.
            return Err(BusError::Device(0x01d02000));
        }
        self.write_buffer(waiting.trailing_zeros() as usize, value);
        Ok(())
    }
    fn register(off: u32) -> bool {
        matches!(
            off,
            0 | 4 // REV and PWRDEMU (SPRU041J section 4.3).
                | 0x10
                | 0x14
                | 0x18
                | 0x1c
                | 0x20
                | 0x44
                | 0x48
                | 0x4c
                | 0x50
                | 0x60
                | 0x64
                | 0x68
                | 0x6c
                | 0x70
                | 0x74
                | 0x78
                | 0x7c
                | 0x80
                | 0x84
                | 0x88
                | 0x8c
                | 0xa0
                | 0xa4
                | 0xa8
                | 0xac
                | 0xb0
                | 0xb4
                | 0xb8
                | 0xbc
                | 0xc0
                | 0xc4
                | 0xc8
                | 0xcc
                | 0x180..=0x1bc
        )
    }
    fn read_data(&mut self) -> Result<u32, BusError> {
        if self.ready == 0 {
            return Err(BusError::Device(0x01d02000));
        }
        let n = self.ready.trailing_zeros() as usize;
        self.read(0x280 + n as u32 * 4)
    }
    fn read(&mut self, off: u32) -> Result<u32, BusError> {
        if (0x280..0x2c0).contains(&off) {
            let n = ((off - 0x280) / 4) as usize;
            self.ready &= !(1 << n);
            if self.ready == 0 {
                self.regs[0x80 / 4] &= !(1 << 5);
            }
            return Ok(self.rx[n]);
        }
        if !Self::register(off) {
            return Err(BusError::Unmapped(0x01d00000 + off));
        }
        Ok(match off {
            0x180..=0x1bc => {
                let n = (off - 0x180) / 4;
                let config = self.regs[(off / 4) as usize];
                config
                    | if config & 3 == 1 && self.tx_empty & (1 << n) != 0 {
                        1 << 4
                    } else {
                        0
                    }
                    | if config & 3 == 2 && self.ready & (1 << n) != 0 {
                        1 << 5
                    } else {
                        0
                    }
            }
            0x60 => self.regs[0x44 / 4] & 31,
            0xa0 => self.regs[0x44 / 4] & 0x1f00,
            _ => self.regs[(off / 4) as usize],
        })
    }
    fn write(&mut self, off: u32, v: u32) -> Result<(), BusError> {
        if (0x200..0x240).contains(&off) {
            self.write_buffer(((off - 0x200) / 4) as usize, v);
            return Ok(());
        }
        if (0x280..0x2c0).contains(&off) {
            // RBUF is a writable XRBUF alias (SPRUH91D 24.1.43).
            // Initializing the holding register does not receive a serial word.
            let n = ((off - 0x280) / 4) as usize;
            self.rx[n] = v;
            self.write_buffer(n, v);
            return Ok(());
        }
        if !Self::register(off) {
            return Err(BusError::Unmapped(0x01d00000 + off));
        }
        let old_control = self.regs[0x44 / 4];
        match off {
            0 | 0x84 | 0xc4 => return Ok(()),
            4 => self.regs[1] = v & 1, // PWRDEMU.FREE; no emulation-halt input.
            0x44 => self.regs[0x44 / 4] = v & 0x1f1f,
            0x60 => self.regs[0x44 / 4] = (self.regs[0x44 / 4] & !31) | (v & 31),
            0xa0 => self.regs[0x44 / 4] = (self.regs[0x44 / 4] & !0x1f00) | (v & 0x1f00),
            0x80 | 0xc0 => self.regs[(off / 4) as usize] &= !v,
            0x180..=0x1bc => self.regs[(off / 4) as usize] = v & 15,
            0x1c => self.regs[0x18 / 4] |= v,
            0x20 => self.regs[0x18 / 4] &= !v,
            _ => self.regs[(off / 4) as usize] = v,
        }
        let control = self.regs[0x44 / 4];
        if control & 0x400 == 0 {
            self.tx_empty = 0;
            self.regs[0xc0 / 4] &= !0x60;
        } else if old_control & 0x400 == 0 {
            self.tx_empty = self.active(1);
            if self.tx_empty != 0 {
                self.regs[0xc0 / 4] |= 1 << 5;
            }
        }
        if control & 4 == 0 {
            self.ready = 0;
            self.regs[0x80 / 4] &= !(1 << 5);
        }
        Ok(())
    }
}
#[derive(Clone, Copy, Default)]
struct Timer {
    regs: [u32; 18],
}
impl Timer {
    fn read(&self, off: u32) -> Result<u32, BusError> {
        if !matches!(
            off,
            0 | 4
                | 8
                | 0xc
                | 0x10
                | 0x14
                | 0x18
                | 0x1c
                | 0x20
                | 0x24
                | 0x28
                | 0x34
                | 0x38
                | 0x3c
                | 0x40
                | 0x44
        ) {
            return Err(BusError::Unmapped(0x01c20000 + off));
        }
        Ok(self.regs[(off / 4) as usize])
    }
    fn write(&mut self, off: u32, v: u32) -> Result<(), BusError> {
        self.read(off)?;
        if off == 0 {
            return Err(BusError::ReadOnly(0x01c20000));
        }
        if off == 0x44 {
            self.regs[17] = (self.regs[17] & 0x000a000a & !v) | (v & 0x00050005);
        } else {
            self.regs[(off / 4) as usize] = v;
        }
        Ok(())
    }
    fn tick(&mut self) -> Result<bool, BusError> {
        let enable = self.regs[8] >> 6 & 3;
        if self.regs[9] & 1 == 0 || enable == 0 {
            return Ok(false);
        }
        // Independent low 32-bit timer, internal clock. Other modes trap.
        if self.regs[9] >> 2 & 3 != 1 || self.regs[8] & (1 << 8) != 0 {
            return Err(BusError::Device(0x01c20020));
        }
        if self.regs[4] == self.regs[6] {
            self.regs[4] = 0;
            self.regs[17] |= 2;
            if enable == 1 {
                self.regs[8] &= !(3 << 6);
            }
            Ok(self.regs[17] & 1 != 0)
        } else {
            self.regs[4] = self.regs[4].wrapping_add(1);
            Ok(false)
        }
    }
}
struct Edma {
    param: [[u32; 8]; 128],
    er: u32,
    eer: u32,
    ipr: u32,
    ier: u32,
    drae: [u32; 2],
    misc: [u32; 24],
}
impl Default for Edma {
    fn default() -> Self {
        Self {
            param: [[0; 8]; 128],
            er: 0,
            eer: 0,
            ipr: 0,
            ier: 0,
            drae: [0; 2],
            misc: [0; 24],
        }
    }
}
impl Edma {
    fn normalized(off: u32) -> u32 {
        if (0x2000..0x2400).contains(&off) {
            0x1000 + (off & 0x1ff)
        } else {
            off
        }
    }
    fn read(&self, off: u32) -> Result<u32, BusError> {
        if (0x4000..0x5000).contains(&off) {
            return Ok(self.param[((off - 0x4000) / 32) as usize][((off / 4) & 7) as usize]);
        }
        Ok(match Self::normalized(off) {
            0x1000 => self.er,
            0x1020 => self.eer,
            0x1068 => self.ipr,
            0x1050 => self.ier,
            0x340 => self.drae[0],
            0x348 => self.drae[1],
            0x200..=0x21c => self.misc[((off - 0x200) / 4) as usize],
            0x240..=0x24c => self.misc[8 + ((off - 0x240) / 4) as usize],
            0x284 => self.misc[12],
            0x300 | 0x308 | 0x310 | 0x1004 | 0x1024 | 0x1040 | 0x1044 | 0x106c => 0,
            _ => return Err(BusError::Unmapped(0x01c00000 + off)),
        })
    }
    fn write(&mut self, off: u32, v: u32) -> Result<(), BusError> {
        if (0x4000..0x5000).contains(&off) {
            self.param[((off - 0x4000) / 32) as usize][((off / 4) & 7) as usize] = v;
            return Ok(());
        }
        match Self::normalized(off) {
            0x1008 | 0x1040 => self.er &= !v,
            0x1010 => self.er |= v,
            0x1028 => self.eer &= !v,
            0x1030 => self.eer |= v,
            0x1070 => self.ipr &= !v,
            0x1058 => self.ier &= !v,
            0x1060 => self.ier |= v,
            0x340 => self.drae[0] = v,
            0x348 => self.drae[1] = v,
            0x200..=0x21c => self.misc[((off - 0x200) / 4) as usize] = v,
            0x240..=0x24c => self.misc[8 + ((off - 0x240) / 4) as usize] = v,
            0x284 => self.misc[12] = v,
            0x1044 | 0x100c | 0x300 | 0x304 | 0x308 | 0x30c | 0x310 | 0x314 | 0x1034 | 0x102c
            | 0x1074 | 0x1078 => {
                if v != 0 && off & 4 != 0 {
                    return Err(BusError::Device(0x01c00000 + off));
                }
            }
            _ => return Err(BusError::Unmapped(0x01c00000 + off)),
        }
        Ok(())
    }
}

fn syscfg_register(off: u32) -> bool {
    matches!(
        off,
        0x38 | 0x3c | 0x120..=0x16c | 0x17c | 0x180 | 0x184 | 0x188 | 0x18c
    )
}
#[derive(Clone, Copy, Default)]
struct Psc {
    control: [u32; 32],
    state: [u32; 32],
    busy: u8,
}
impl Psc {
    fn read(&self, off: u32) -> Result<u32, BusError> {
        Ok(match off {
            0x128 => u32::from(self.busy != 0),
            0x800..=0x87c => self.state[((off - 0x800) / 4) as usize],
            0xa00..=0xa7c => self.control[((off - 0xa00) / 4) as usize],
            _ => return Err(BusError::Unmapped(0x01c10000 + off)),
        })
    }
    fn write(&mut self, off: u32, v: u32) -> Result<(), BusError> {
        match off {
            0x120 => {
                if v & 1 != 0 {
                    self.busy = 2;
                }
            }
            0xa00..=0xa7c => {
                if v & 31 > 3 {
                    return Err(BusError::Device(0x01c10000 + off));
                }
                self.control[((off - 0xa00) / 4) as usize] = v;
            }
            _ => return Err(BusError::Unmapped(0x01c10000 + off)),
        }
        Ok(())
    }
    fn tick(&mut self) {
        if self.busy != 0 {
            self.busy -= 1;
            if self.busy == 0 {
                for (s, c) in self.state.iter_mut().zip(self.control) {
                    *s = (*s & !0x111f) | (c & 0x111f);
                }
            }
        }
    }
}
