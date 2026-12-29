//! Main-CPU board, ported from icom-emu's MIT IC-7610 board models.
//! Main and SUB have independent instances; only CS2 is shared.
use crate::companion::{SCI_BASE, Sci};
use hv_core::i2c::I2cTarget;
use hv_core::mmio::{Ctx, Device, GuestMem, IrqSink};
use parts::eeprom24::Eeprom24;
use rza1::{Peers, Soc};
use crate::serial::{Port, Serial};

pub const CS1_BASE: u32 = 0x0400_0000;
pub const CS2_BASE: u32 = 0x0800_0000;
pub const CS2_SIZE: usize = 0x10000;
pub const FONT_BASE: u32 = 0x2086_9c58;
pub const FONT_SIZE: u32 = 0x204;
pub const CMD_BASE: u32 = 0xe800_e000;
pub const CMD_IRQ: u32 = 162;
pub const CMD_DELAY_NS: u64 = 50_000;
pub const ADC_IRQ: u32 = 170;
const PEER_NS: u64 = 100_000;
// Main 1.45: REMOTE is SCIF3; CP2102 CI-V is SCIF6 (unlinked).
// See notes/ic7610-serial.md for the firmware trace and physical link switch.
pub const CIV_SCIF: usize = 3;
pub const CIV_BASE: u32 = 0xe800_8800;
pub const CIV_ADDRESS: u8 = 0x98;
pub const CIV_BYTES: usize = crate::serial::BYTES;

/// Main's IC4211, a 16 KiB 24C128 on RIIC0.
/// EEPROM serial/address behaviour comes from the shared 24Cxx part.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Eeprom {
    chip: Eeprom24<16384>,
}
impl Eeprom {
    fn new(image: &[u8]) -> Self {
        let mut chip = Eeprom24::new(0x50, 64, 0);
        // Blank means blank. Picked images carry a private, firmware-generated
        // factory EEPR record. Saved EEPROMs always take precedence in picker.
        chip.load(image);
        Self { chip }
    }
    pub fn contents(&self) -> &[u8] {
        self.chip.contents()
    }
    pub fn take_dirty(&mut self) -> bool {
        self.chip.take_dirty()
    }
}
impl I2cTarget for Eeprom {
    fn start(&mut self, ns: u64, addr: u8, read: bool) -> bool {
        if addr != 0x50 {
            return false;
        }
        self.chip.start(ns, 0x50, read)
    }
    fn write(&mut self, b: u8) -> bool {
        self.chip.write(b)
    }
    fn read(&mut self, ack: bool) -> u8 {
        self.chip.read(ack)
    }
    fn stop(&mut self, ns: u64) {
        self.chip.stop(ns);
    }
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Parts {
    pub eeprom: Eeprom,
    pub power: bool,
    pub audio: crate::audio::Audio,
    pub rf_version: crate::rf_version::RfVersion,
    main: bool,
}
impl Peers for Parts {
    fn ssif(&mut self) -> Option<&mut dyn rza1::ssif::SsifPeer> { Some(&mut self.audio) }
    fn i2c(&mut self, channel: usize) -> Option<&mut dyn I2cTarget> {
        (self.main && channel == 0).then_some(&mut self.eeprom as &mut dyn I2cTarget)
    }
}

#[derive(Default, Debug)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct LinkStats {
    pub cs2_ready_reads: u64,
    pub cs2_handshake_writes: u64,
    pub paint_requests: u64,
    pub commands: u64,
    pub command_acks: u64,
    pub civ_to_cpu: u64,
    pub civ_from_cpu: u64,
    pub civ_lost: u64,
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 3))]
pub struct Board {
    pub soc: Soc,
    pub parts: Parts,
    pub stats: LinkStats,
    /// Capture the Main's exports even though the standalone peer reads
    /// as ready/empty, matching cs2_fpga.c. This is not a second CPU.
    pub mailbox: [u8; CS2_SIZE],
    sci: Sci,
    rf: crate::receive::Link,
    rf_disconnected: bool,
    rf_connected: bool,
    cs1_pos: usize,
    strobe: u8,
    cmd_due: Option<u64>,
    peer_due: u64,
    applied_power: bool,
    serial: [Serial; 2],
    serial_levels: [bool; 2],
    civ_address: u8,
    speaker: crate::receive::Speaker,
    display: bool,
    shared_cs2: bool,
    command_tick: Option<u64>,
}

impl Board {
    #[cfg(feature = "snapshot")]
    pub fn snapshot_ready(&self) -> Result<(), &'static str> {
        if self.parts.power || !self.sci.panel.snapshot_ready() {
            return Err("snapshot requires released panel controls");
        }
        if self.soc.dev.sdhi0.snapshot_has_card() {
            return Err("snapshot does not support attached guest SD media");
        }
        Ok(())
    }

    pub fn new(image: &[u8], _unix: i64, aux: &[&'static [u8]]) -> Self {
        let mut soc = Soc::new(crate::SOC);
        for (port, mask) in [(0, 0x90), (1, 0xc0), (2, 1)] {
            soc.dev.gpio.set_idle_high(port, mask);
        }
        // SCIF0/1 are clocked command handshakes, not CI-V in this model.
        for ch in [0, 1] {
            soc.dev.scif[ch].set_external_clock_hz(1_000_000);
        }
        soc.dev.scif[1].set_sync_rx_waits_for_data(true);
        soc.dev.scif[CIV_SCIF].set_echo(true);
        soc.dev.gpio.set_clock_pins(4, 1 << 5, crate::SOC.ssif_frame_hz);
        let mut sci = Sci::new();
        if let Some(profile) = aux.get(1).and_then(|data| data.get(8 << 20..(8 << 20) + crate::frontpanel::PROFILE_BYTES)) {
            sci.panel.configure(profile);
        }
        Self {
            soc,
            parts: Parts {
                eeprom: Eeprom::new(image),
                power: false,
                audio: crate::audio::Audio::new(),
                rf_version: crate::rf_version::RfVersion::default(),
                main: true,
            },
            stats: LinkStats::default(),
            mailbox: [0; CS2_SIZE],
            sci,
            rf: crate::receive::Link::new(),
            rf_disconnected: false,
            rf_connected: false,
            cs1_pos: 0,
            strobe: 0,
            cmd_due: None,
            peer_due: PEER_NS,
            applied_power: false,
            serial: core::array::from_fn(|_| Serial::new()),
            serial_levels: [true; 2],
            civ_address: 0,
            speaker: crate::receive::Speaker::new(),
            display: false,
            shared_cs2: false,
            command_tick: None,
        }
    }

    /// SUB owns its SoC, local timers, VDC5 and CS3. Main's provisional
    /// serial/settings/RAM companions must never run against SUB memory.
    pub fn new_display() -> Self {
        let mut b = Self::new(&[], 0, &[]);
        b.display = true;
        b.parts.main = false;
        b.shared_cs2 = true;
        // Unconnected transverter input is released. D2 1.45 0x20009e7c
        // exports P3_12 at CS2+0x60; Main 0x200a4584 treats a low level
        // as TRV active, adding the transverter offset to both LCD VFOs.
        b.soc.dev.gpio.set_idle_high(3, 1 << 12);
        b
    }

    pub fn use_shared_cs2(&mut self) {
        self.shared_cs2 = true;
        self.rf.scope.native = true;
    }

    pub fn is_display(&self) -> bool {
        self.display
    }

    /// Diagnostic A/B mode used by icom-emu's display machine. The real
    /// scheduler source remains this board's OSTM0, SPI 134. Never enable
    /// an interrupt on the firmware's behalf or change the CS2 strobe.
    pub fn set_command_tick(&mut self, enabled: bool, now_ns: u64) {
        self.command_tick = (enabled && self.display).then_some(now_ns + 1_000_000);
    }

    fn display_command(&mut self, mem: &mut dyn GuestMem) {
        // D2's IRQ497 handler (0x2000b504) reads +4c, clears +4d,
        // and dispatches commands 1/2. Main owns the command/strobe.
        let mut strobe = [0];
        let _ = mem.read(CS2_BASE + 0x4d, &mut strobe);
        self.soc.gic.set_level(497, strobe[0] != 0);
    }

    fn adc_irq(&mut self, ctx: &Ctx) {
        // D2 1.45 installs ADI 170 at 0x2005e8c0 and starts a scan
        // with ADCSR=0x60af. Its ISR 0x2005e724 imports the samples,
        // clears ADF and lets the foreground start the next conversion.
        // The shared ADC already completes conversions; this board must
        // connect ADF && ADIE to the interrupt controller as well.
        let csr = self.soc.dev.adc.read(ctx, 0x60, 2);
        self.soc.gic.set_level(ADC_IRQ, csr & 0xc000 == 0xc000);
    }

    /// Seed the read-only metrics backing for hosts that map RAM directly.
    /// The host must trap writes to this page and route them through Board.
    pub fn init_ram(mem: &mut dyn GuestMem) {
        for off in (0..FONT_SIZE).step_by(4) {
            let _ = mem.write(FONT_BASE + off, &font_read(off, 4).to_le_bytes());
        }
    }

    pub fn read(
        &mut self,
        ctx: &Ctx,
        addr: u32,
        size: u8,
        mem: &mut dyn GuestMem,
    ) -> Option<(u32, &'static str)> {
        if self.shared_cs2 && addr.wrapping_sub(CS2_BASE) < CS2_SIZE as u32 {
            let mut bytes = [0; 4];
            mem.read(addr, &mut bytes[..size.min(4) as usize]).ok()?;
            return Some((u32::from_le_bytes(bytes), "cs2-shared"));
        }
        if self.display {
            self.display_command(mem);
            return self.soc.read(ctx, addr, size, mem, &mut self.parts);
        }
        let off = addr.wrapping_sub(CS1_BASE);
        if off < 0x1000 {
            let v = match off {
                0x82 => u32::from(self.cs1_pos < 103),
                0x80 if self.cs1_pos < 103 => {
                    let hi = panel_byte(self.cs1_pos);
                    let lo = panel_byte(self.cs1_pos + 1);
                    self.cs1_pos += 2;
                    ((hi as u32) << 8) | lo as u32
                }
                _ => 0,
            };
            return Some((v, "cs1-subcpu"));
        }
        if addr.wrapping_sub(CS2_BASE) < CS2_SIZE as u32 {
            if addr == CS2_BASE + 0x54 {
                self.stats.cs2_ready_reads += 1;
                return Some((2, "cs2-peer"));
            }
            return Some((0, "cs2-peer"));
        }
        if addr.wrapping_sub(FONT_BASE) < FONT_SIZE {
            return Some((font_read(addr - FONT_BASE, size), "font-metrics"));
        }
        if addr.wrapping_sub(SCI_BASE) < 8 {
            return Some((
                self.sci.read(addr - SCI_BASE, ctx.now_ns, &mut self.soc.gic),
                "companion-sci",
            ));
        }
        if addr.wrapping_sub(CMD_BASE) < 0x100 {
            return Some((
                match addr - CMD_BASE {
                    3 => 0x40,
                    0x20 => self.strobe as u32,
                    _ => 0,
                },
                "cmd-fifo",
            ));
        }
        let r = self.soc.read(ctx, addr, size, mem, &mut self.parts);
        self.serial(ctx, mem);
        r
    }

    pub fn write(
        &mut self,
        ctx: &Ctx,
        addr: u32,
        size: u8,
        value: u32,
        mem: &mut dyn GuestMem,
    ) -> Option<&'static str> {
        if self.shared_cs2 && addr.wrapping_sub(CS2_BASE) < CS2_SIZE as u32 {
            mem.write(addr, &value.to_le_bytes()[..size.min(4) as usize])
                .ok()?;
            return Some("cs2-shared");
        }
        if self.display {
            self.display_command(mem);
            let r = self.soc.write(ctx, addr, size, value, mem, &mut self.parts);
            if addr.wrapping_sub(rza1::map::ADC_BASE + 0x60) < 2 { self.adc_irq(ctx); }
            return r;
        }
        if addr.wrapping_sub(CS1_BASE) < 0x1000 {
            if addr == CS1_BASE + 0xa {
                self.cs1_pos = 0;
            }
            return Some("cs1-subcpu");
        }
        let off = addr.wrapping_sub(CS2_BASE) as usize;
        if off < CS2_SIZE {
            for i in 0..size.min(4) as usize {
                if off + i < CS2_SIZE {
                    self.mailbox[off + i] = (value >> (8 * i)) as u8;
                }
            }
            if off == 0x48 || off == 0x54 {
                self.stats.cs2_handshake_writes += 1;
            }
            if off == 0xa20 && value != 0 {
                self.stats.paint_requests += 1;
            }
            return Some("cs2-peer");
        }
        // A host can protect the whole page while allowing its ordinary RAM
        // writes to continue. Only the reference's exact metric span is RO.
        if addr & !0xfff == FONT_BASE & !0xfff {
            for i in 0..size.min(4) {
                let a = addr + i as u32;
                if a.wrapping_sub(FONT_BASE) >= FONT_SIZE {
                    let _ = mem.write(a, &[(value >> (8 * i)) as u8]);
                }
            }
            return Some("font-metrics-page");
        }
        if addr.wrapping_sub(SCI_BASE) < 8 {
            self.sci
                .write(addr - SCI_BASE, value as u8, ctx.now_ns, &mut self.soc.gic);
            return Some("companion-sci");
        }
        if addr.wrapping_sub(CMD_BASE) < 0x100 {
            match (addr - CMD_BASE, value as u8) {
                (0, 0x48) => {
                    self.cmd_due = Some(ctx.now_ns + CMD_DELAY_NS);
                    self.stats.commands += 1;
                }
                (0, 8) => {
                    self.cmd_due = None;
                    self.soc.gic.set_level(CMD_IRQ, false);
                    self.stats.command_acks += 1;
                }
                (0x20, v) => self.strobe = v,
                _ => {}
            }
            return Some("cmd-fifo");
        }
        let r = self.soc.write(ctx, addr, size, value, mem, &mut self.parts);
        if addr.wrapping_sub(rza1::map::ADC_BASE + 0x60) < 2 { self.adc_irq(ctx); }
        self.serial(ctx, mem);
        r
    }

    fn serial(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem) {
        let mut address = [0];
        if mem.read(crate::serial::ADDRESS, &mut address).is_ok() {
            if self.civ_address != address[0] {
                self.civ_address = address[0];
                for serial in &mut self.serial { serial.session(); }
            }
        } else {
            self.civ_address = 0; // unavailable firmware state fails closed
        }
        let linked = self.usb_linked();
        let dev = &mut self.soc.dev;
        while let Some(byte) = dev.scif[CIV_SCIF].tx_take(ctx.now_ns) {
            self.stats.civ_from_cpu += 1;
            self.serial[0].capture(byte);
            if linked { self.serial[1].capture(byte); }
        }
        while let Some(byte) = dev.scif[Port::Usb.scif()].tx_take(ctx.now_ns) {
            if !linked { self.serial[1].capture(byte); }
        }
        let usb_active = self.serial[1].receiving();
        let (remote_pushed, remote_byte) = self.serial[0].step(
            &mut dev.scif[CIV_SCIF], ctx.now_ns, !linked || !usb_active);
        let remote_active = self.serial[0].receiving();
        let usb_scif = if linked { CIV_SCIF } else { Port::Usb.scif() };
        let (usb_pushed, usb_byte) = self.serial[1].step(
            &mut dev.scif[usb_scif], ctx.now_ns, !linked || !remote_active);
        if linked {
            if let Some(b) = remote_byte { self.serial[1].capture(b); }
            if let Some(b) = usb_byte { self.serial[0].capture(b); self.serial[1].capture(b); }
        }
        let mut edges = false;
        for port in Port::ALL {
            let high = if linked { self.serial[0].high && self.serial[1].high }
                else { self.serial[port.index()].high };
            if self.serial_levels[port.index()] != high {
                self.serial_levels[port.index()] = high;
                dev.gpio.set_pin(port.busy_port(), 7, high);
                dev.extirq.set_pin(port.irq(), high);
                edges = true;
            }
        }
        self.stats.civ_to_cpu += u64::from(remote_pushed) + u64::from(usb_pushed && linked);
        self.stats.civ_lost = self.serial[0].lost;
        for (channel, pushed) in [(CIV_SCIF, remote_pushed), (usb_scif, usb_pushed)] {
            if pushed { self.soc.touch(rza1::map::SCIF0_BASE + channel as u32 * rza1::map::SCIF_STRIDE,
                ctx, mem, &mut self.parts); }
        }
        if edges { self.soc.update_all(ctx, mem, &mut self.parts); }
        // SCIF0/1 stay RF companion command links. SCI serves the Front CPU.
        while self.soc.dev.scif[0].tx_take(ctx.now_ns).is_some() {}
        while let Some(b) = self.soc.dev.scif[1].tx_take(ctx.now_ns) {
            self.parts.rf_version.transmit(b);
        }
        while let Some(pin) = self.soc.dev.gpio.pop_change() {
            if let Some(bytes) = self.parts.rf_version.pin(pin.port, pin.bit, pin.high) {
                // Main clocks both RF receivers with SCIF1's dummy TX.
                // P2_8 selects SCIF1 RX; P2_10 selects SCIF0 RX, whose
                // external SCK must follow that transmitter, not an
                // independent 1 MHz clock. Main polls a word after 16 us
                // (BRR=7); at 1 MHz only two bytes arrived before it stopped
                // RX and discarded the short frame, leaving RF work busy.
                let channel = if pin.bit == 8 { 1 } else { 0 };
                if channel == 0 {
                    let byte_ns = self.soc.dev.scif[1].byte_time_ns();
                    self.soc.dev.scif[0].set_external_clock_hz(
                        (8_000_000_000 / byte_ns).min(u32::MAX as u64) as u32,
                    );
                }
                let rx = &mut self.soc.dev.scif[channel];
                rx.rx_discard(); // the FPGA reloads its shift register at sync
                for b in bytes { rx.rx_push(ctx.now_ns, b); }
            }
        }
    }

    pub fn run_due(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem) {
        self.soc.run_due(ctx, mem, &mut self.parts);
        if self.display {
            self.display_command(mem);
            if self.command_tick.is_some_and(|due| due <= ctx.now_ns) {
                // Set pending as ICDISPR would, not as a device pulse: the
                // GIC drops a pulse on an input the firmware left
                // level-sensitive, and this diagnostic stands in for
                // icom-emu's injected tick whatever D2 configured.
                self.soc.gic.dist_write(0x200 + 497 / 32 * 4, 4, 1 << (497 % 32));
                self.command_tick = Some(ctx.now_ns + 1_000_000);
            }
            if ctx.now_ns >= self.peer_due {
                self.peer_due = ctx.now_ns + 100_000;
            }
            // display_command drives the GIC directly; no peripheral was
            // changed behind Soc's back. run_due above already settled all
            // due devices. A full sweep here needlessly runs every device
            // at the 100 us mailbox polling rate, starving native D2 work.
            return;
        }
        self.sci.run_due(ctx.now_ns, &mut self.soc.gic);
        self.serial(ctx, mem);
        if self.cmd_due.is_some_and(|t| t <= ctx.now_ns) {
            self.cmd_due = None;
            self.soc.gic.set_level(CMD_IRQ, true); // held until opcode 8
        }
        if ctx.now_ns >= self.peer_due {
            self.peer_due = ctx.now_ns + PEER_NS;
            // Reference subcpu3.c's default provisional RAM stand-ins.
            // Preserve them explicitly; these are not real panel protocols.
            let mut op = [0];
            let _ = mem.read(0x2020_14f0, &mut op);
            if op[0] & 0x80 == 0 {
                let _ = mem.write(0x2020_14f0, &[op[0] | 0x10]);
            }
            let mut active = [0];
            let _ = mem.read(0x2020_02d5, &mut active);
            let _ = mem.write(0x2020_02d5, &[active[0] | 0x80]);
            for i in 0..6 {
                let _ = mem.write(0x2086_8832 + i * 0x14, &[1]);
            }
        }
        // Board code above only changes SCIF0/1 replies outside Soc. Other devices were settled by run_due;
        // repeating their work at every serial-byte deadline can keep EL2
        // busy before Main even finishes its trap benchmark under QEMU.
        for ch in [0, 1] {
            self.soc.touch(
                rza1::map::SCIF0_BASE + ch * rza1::map::SCIF_STRIDE,
                ctx,
                mem,
                &mut self.parts,
            );
        }
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        if self.display {
            return Some(
                self.soc
                    .next_event_ns()
                    .unwrap_or(u64::MAX)
                    .min(self.peer_due)
                    .min(self.command_tick.unwrap_or(u64::MAX)),
            );
        }
        [
            self.soc.next_event_ns(),
            self.sci.next_event_ns(),
            self.cmd_due,
            Some(self.peer_due),
            self.serial[0].next_event_ns(),
            self.serial[1].next_event_ns(),
        ]
        .into_iter()
        .flatten()
        .min()
    }
    pub fn irq_line(&self) -> bool {
        self.soc.irq_line()
    }
    pub fn take_reset_request(&mut self) -> bool {
        self.soc.dev.wdt.take_reset_request()
    }
    pub const FAST_ACCESS: bool = false;
    pub fn fast_candidate(_: u32) -> bool {
        false
    }
    pub fn fast_access(&mut self, _: u64, _: u32, _: bool, _: u32) -> Option<u32> {
        None
    }
    pub fn panel(&mut self) -> crate::fpctl::Panel<'_> {
        crate::fpctl::Panel {
            front: &mut self.sci.panel,
            power: &mut self.parts.power,
            main: !self.display,
        }
    }
    /// Private host profile; rejected profiles leave the previous panel intact.
    pub fn configure_front_panel(&mut self, profile: &[u8]) -> bool {
        !self.display && self.sci.panel.configure(profile)
    }
    pub fn front_panel_configured(&self) -> bool { !self.display && self.sci.panel.profile().is_some() }
    pub fn apply_lines(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem) {
        if self.applied_power != self.parts.power {
            self.applied_power = self.parts.power;
            self.soc.dev.gpio.set_pin(1, 6, !self.parts.power);
            // Main installs the POWER standby wake handler on IRQ5 (GIC 37).
            self.soc.dev.extirq.set_pin(5, !self.parts.power);
            self.soc.update_all(ctx, mem, &mut self.parts);
        }
    }
    /// P8_10 high physically links the USB bridge onto the REMOTE bus.
    pub fn usb_linked(&self) -> bool { self.soc.dev.gpio.out_level(8) & (1 << 10) != 0 }
    pub fn serial_room(&self, port: Port) -> usize { self.serial[port.index()].room() }
    pub fn serial_feed(&mut self, port: Port, data: &[u8]) -> usize {
        self.serial[port.index()].feed(data, self.civ_address)
    }
    pub fn serial_take(&mut self, port: Port) -> Option<u8> { self.serial[port.index()].take() }
    pub fn serial_session(&mut self, port: Port) { self.serial[port.index()].session(); }
    pub fn civ_room(&self) -> usize { self.serial_room(Port::Remote) }
    pub fn civ_feed(&mut self, data: &[u8]) -> usize { self.serial_feed(Port::Remote, data) }
    pub fn civ_take(&mut self) -> Option<u8> { self.serial_take(Port::Remote) }
    /// Post-mix speaker PCM at 48 kHz, on the owning guest core. A future
    /// SSIF/DSP peer feeds this same sink, rather than a second LAN producer.
    pub fn speaker_pcm(&mut self, pcm: &[i16]) {
        self.speaker.pcm(pcm);
    }
    /// Opt-in shared-chain adapter. Main-only boot never publishes invented
    /// scope rows; a live producer must own/acknowledge this mailbox itself.
    pub fn receive_adapter(
        &mut self,
        metadata: crate::receive::Metadata,
    ) -> crate::receive::legacy::Receive<'_> {
        crate::receive::legacy::Receive {
            mailbox: &mut self.mailbox,
            metadata,
            audio: &mut self.speaker,
        }
    }
    pub fn set_speaker(&mut self, sink: &'static dyn hv_core::pcm::PcmSink) { self.parts.audio.set_speaker(sink); self.speaker.set_sink(sink); }
    #[cfg(feature = "pchost")]
    pub fn set_host_speaker(&mut self, sink: std::sync::Arc<dyn hv_core::pcm::PcmSink + Send>) {
        self.speaker.set_host_speaker(sink);
    }
    /// Interleaved 48 kHz stereo USB AF, before speaker AF controls.
    pub fn set_usb_af(&mut self, sink: &'static dyn hv_core::pcm::PcmSink) { self.parts.audio.set_usb_af(sink); }
    pub fn listening(&self) -> bool { self.parts.audio.listening() }
    pub fn rf_connect(&mut self) {
        self.rf_connected = true;
        // A replacement can arrive before the deferred disconnect has
        // guest memory. Finish that cleanup before opening its new session.
        if !self.rf_disconnected { self.rf.connect(); }
    }
    pub fn rf_disconnect(&mut self) {
        // Disconnect cannot borrow guest memory through this endpoint;
        // clear the transport on the next tick on the owning core.
        self.parts.audio.off();
        self.rf_connected = false;
        self.rf_disconnected = true;
    }
    fn rf_reset(&mut self, mem: &mut dyn GuestMem) {
        if self.rf_disconnected {
            self.rf.disconnect(mem, &mut self.parts.audio);
            if self.rf_connected { self.rf.connect(); }
            self.rf_disconnected = false;
        }
    }
    pub fn rf_feed(&mut self, ctx: &Ctx, data: &[u8], mem: &mut dyn GuestMem) {
        self.rf_reset(mem);
        self.rf.refresh(mem, &mut self.parts.audio);
        self.rf.feed(ctx.now_ns, data, mem, &mut self.parts.audio);
        self.parts.rf_version.set_levels(self.rf.levels());
    }
    pub fn rf_tick(&mut self, ctx: &Ctx, mem: &mut dyn GuestMem, listening: bool) {
        self.rf_reset(mem);
        self.rf.tick(ctx.now_ns, mem, &mut self.parts.audio, listening);
        self.parts.rf_version.set_levels(self.rf.levels());
    }
    pub fn rf_out_take(&mut self) -> Option<u8> { self.rf.out_take() }
    pub fn rf_diagnostic(&self) -> crate::receive::Diagnostic { self.rf.diagnostic() }

}

fn panel_byte(i: usize) -> u8 {
    match i {
        0 => 0xfe,
        1 | 103.. => 0,
        102 => 0xfd,
        3 => 0x29,
        5 => 1,
        _ => ((i - 2) * 7 + 3) as u8,
    }
}
pub fn font_read(off: u32, size: u8) -> u32 {
    let byte = |o| {
        if o < 0x200 && o & 1 == 0 {
            10
        } else if o == 0x202 {
            0x40
        } else {
            0
        }
    };
    (0..size.min(4)).fold(0, |v, i| v | byte(off + i as u32) << (8 * i))
}
