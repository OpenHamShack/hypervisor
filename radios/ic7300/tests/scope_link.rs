//! The band-scope link end to end: the IC-7300 firmware's RSPI2 driver,
//! replayed register by register, against `Fpga` through `rza1::rspi` and
//! the DMAC, as the board will wire them.
//!
//! The driver's sequence is v1.42's (0x200b6444-0x200b6d60; icom-emu
//! notes/fpga-link.md), checked against QEMU's trace of its set-up and
//! first register frame. What this proves is the handshake the CPU relies
//! on: the header byte after `90 00` echoes the configuration it sent and
//! moves only when the FPGA has a new sweep, and a whole sweep arrives by
//! DMA at the link's real rate inside one chip-select.

use hv_core::mmio::testkit::{Irqs, Ram};
use hv_core::mmio::{Ctx, Device, Io};
use ic7300::fpga::{Fpga, FpgaConfig, SAMPLES};
use rza1::dmac::{DmaPort, Dmac, Dmars};
use rza1::map;
use rza1::rspi::Rspi;

const P1: u32 = 64_000_000;
const SPDR2: u32 = 0xe800_d804;
const SPRI2: u32 = 277;
const DMAINT1: u32 = map::DMAC_DMAINT0_IRQ + 1;
const DMAINT2: u32 = map::DMAC_DMAINT0_IRQ + 2;
/// Where the firmware puts a sweep, and the ROM byte (0x00) its TX
/// channel sends as dummy data.
const SWEEP_BUF: u32 = 0x2041_5a20;
const ZERO_BYTE: u32 = 0x2033_6004;

// RSPI register offsets, as the driver addresses them.
const SPCR: u32 = 0x00;
const SPSR: u32 = 0x03;
const SPDR: u32 = 0x04;
const SPBFCR: u32 = 0x20;

/// The DMA port: SPDR2 through the RSPI with the FPGA lent to it.
struct Port<'a> {
    rspi: &'a mut Rspi,
    fpga: &'a mut Fpga,
    now: u64,
}

impl DmaPort for Port<'_> {
    fn read(&mut self, _: u32, addr: u32, size: u8) -> Option<u32> {
        (addr == SPDR2).then(|| self.rspi.port(self.fpga).read(&Ctx { now_ns: self.now }, SPDR, size))
    }
    fn write(&mut self, _: u32, addr: u32, size: u8, v: u32) -> bool {
        if addr != SPDR2 {
            return false;
        }
        self.rspi.port(self.fpga).write(&Ctx { now_ns: self.now }, SPDR, size, v);
        true
    }
}

struct Board {
    rspi: Rspi,
    fpga: Fpga,
    dmac: Dmac,
    dmars: Dmars,
    irqs: Irqs,
    ram: Ram,
    now: u64,
    /// Bytes each DMA request moved, for the pacing check.
    rx_moved: u32,
}

impl Board {
    fn new() -> Board {
        let mut ram = Ram::new(0x2030_0000, 0x12_0000);
        ram.bytes[(ZERO_BYTE - 0x2030_0000) as usize] = 0;
        let mut dmac = Dmac::new();
        dmac.connect(map::dmars(map::RSPI0_DMA_MID, 2, map::DMA_RID_TX));
        dmac.connect(map::dmars(map::RSPI0_DMA_MID, 2, map::DMA_RID_RX));
        Board { rspi: Rspi::new(2, P1), fpga: Fpga::new(FpgaConfig::default()), dmac, dmars: Dmars::new(), irqs: Irqs::default(), ram, now: 0, rx_moved: 0 }
    }

    fn ctx(&self) -> Ctx {
        Ctx { now_ns: self.now }
    }

    fn rb(&mut self, off: u32) -> u32 {
        let c = self.ctx();
        let v = self.rspi.port(&mut self.fpga).read(&c, off, 1);
        self.sync();
        v
    }

    fn wb(&mut self, off: u32, v: u32) {
        let c = self.ctx();
        self.rspi.port(&mut self.fpga).write(&c, off, 1, v);
        self.sync();
    }

    fn dma(&mut self, ch: u32, off: u32, v: u32) {
        let c = self.ctx();
        self.dmac.write(&c, ch * 0x40 + off, 4, v);
        self.sync();
    }

    /// The glue's job after any change: the RSPI's lines to the GIC, and
    /// its DMA requests to the DMAC, until neither side can move.
    fn sync(&mut self) {
        let c = self.ctx();
        let now = self.now;
        self.rspi.port(&mut self.fpga).advance(now);
        // The DMAC decides how a newly enabled channel is paced in `run`:
        // a connected source makes it wait for requests.
        if self.dmac.next_run_ns().is_some_and(|t| t <= now) {
            let mut port = Port { rspi: &mut self.rspi, fpga: &mut self.fpga, now };
            self.dmac.run(&c, &mut self.irqs, &mut self.ram, &self.dmars, &mut port);
        }
        loop {
            let mut moved = 0;
            let tx = map::dmars(map::RSPI0_DMA_MID, 2, map::DMA_RID_TX);
            let rx = map::dmars(map::RSPI0_DMA_MID, 2, map::DMA_RID_RX);
            if self.rspi.dma_tx_request() {
                let mut port = Port { rspi: &mut self.rspi, fpga: &mut self.fpga, now: self.now };
                moved += self.dmac.request(tx, 1, &mut self.irqs, &mut self.ram, &self.dmars, &mut port);
            }
            if self.rspi.dma_rx_request() {
                let mut port = Port { rspi: &mut self.rspi, fpga: &mut self.fpga, now: self.now };
                let n = self.dmac.request(rx, 1, &mut self.irqs, &mut self.ram, &self.dmars, &mut port);
                self.rx_moved += n;
                moved += n;
            }
            if moved == 0 {
                break;
            }
        }
        let mut io = Io { irq: &mut self.irqs, mem: &mut self.ram };
        self.rspi.port(&mut self.fpga).update(&c, &mut io);
    }

    fn at(&mut self, ns: u64) {
        self.now = ns;
        self.sync();
    }

    fn pulse(&mut self, bit: u32) {
        let v = self.rb(SPBFCR);
        self.wb(SPBFCR, v | bit);
        let v = self.rb(SPBFCR);
        self.wb(SPBFCR, v & !bit);
    }

    /// 0x200b69f0.
    fn init(&mut self) {
        for (o, v) in [(0x00, 0), (0x00, 8), (0x02, 0x20), (0x0a, 1), (0x0b, 0x20), (0x0c, 0), (0x0d, 0), (0x0e, 0), (0x08, 0)] {
            self.wb(o, v);
        }
        let c = self.ctx();
        self.rspi.port(&mut self.fpga).write(&c, 0x10, 2, 0xe78c);
        for (o, v) in [(0x08, 0), (SPBFCR, 0xf0), (SPBFCR, 0x30), (0x01, 0), (SPCR, 8)] {
            self.wb(o, v);
        }
    }

    /// 0x200b6c50 and, at its TGI4D timeout, 0x200b6444.
    fn send_regs(&mut self, frame: &[u8]) {
        assert_ne!(self.rb(SPSR) & 0x40, 0, "TEND");
        self.pulse(0x80);
        self.wb(SPCR, 0x48);
        for &b in frame {
            self.wb(SPDR, b as u32);
        }
        // TGI4D, 5 us a byte on; then the driver polls TEND.
        let t = self.now + (frame.len() as u64) * 5_000;
        self.at(t);
        while self.rb(SPSR) & 0x40 == 0 {
            let t = self.rspi.next_event_ns().expect("a frame still shifting");
            self.at(t);
        }
        self.pulse(0x40);
        self.wb(SPCR, 8);
    }

    /// One pass of the sweep state machine (0x200b6d0c, the SPRI2 ISR at
    /// 0x200b6500, DMAINT1/2 at 0x200b64d4/0x200b64c0). Returns the header
    /// and whether a sweep was taken.
    fn sweep(&mut self, last_seq: u8, prev_nibble: &mut u8) -> (u8, bool) {
        assert_ne!(self.rb(SPSR) & 0x40, 0);
        self.wb(SPCR, 0xc8);
        self.wb(SPDR, 0x90);
        self.run_until(|b| b.irqs.high(SPRI2));
        self.pulse(0x40);
        self.wb(SPDR, 0x00);
        self.run_until(|b| b.irqs.high(SPRI2));
        let h = self.rb(SPDR) as u8;
        if h >> 4 != last_seq >> 4 || h & 0xf == *prev_nibble {
            self.wb(SPCR, 8);
            return (h, false);
        }
        *prev_nibble = h & 0xf;
        // DMA ch1: SPDR2 -> buffer, 8-bit, fixed source (CHCFG 0x00100261,
        // DMARS 0x12a); ch2: the zero byte -> SPDR2, both fixed, REQD
        // (0x0030026a, 0x129). SWRST, then SETEN, then SPCR 0xe8.
        let c = self.ctx();
        self.dmars.write(&c, 0, 4, 0x012a << 16);
        self.dmars.write(&c, 4, 4, 0x0129);
        for (ch, cfg, sa, da) in [(1, 0x0010_0261, SPDR2, SWEEP_BUF), (2, 0x0030_026a, ZERO_BYTE, SPDR2)] {
            self.dma(ch, 0x2c, cfg);
            self.dma(ch, 0x00, sa);
            self.dma(ch, 0x04, da);
            self.dma(ch, 0x08, SAMPLES as u32);
        }
        for ch in [1, 2] {
            self.dma(ch, 0x28, 1 << 3);
        }
        for ch in [1, 2] {
            self.dma(ch, 0x28, 1);
        }
        self.irqs.pulses.clear();
        self.wb(SPCR, 0xe8);
        self.run_until(|b| b.irqs.pulses.contains(&DMAINT1));
        assert!(self.irqs.pulses.contains(&DMAINT2), "TX ends first: its last byte left before RX's arrived");
        self.dma(1, 0x28, 0x62);
        self.dma(2, 0x28, 0x62);
        self.wb(SPCR, 8);
        (h, true)
    }

    /// Let guest time run, event by event, until `done`.
    fn run_until(&mut self, done: impl Fn(&Board) -> bool) {
        for _ in 0..10_000 {
            if done(self) {
                return;
            }
            let t = self.rspi.next_event_ns().expect("the link stalled");
            self.at(t);
        }
        panic!("no end");
    }

    fn samples(&self) -> &[u8] {
        let o = (SWEEP_BUF - 0x2030_0000) as usize;
        &self.ram.bytes[o..o + SAMPLES]
    }
}

/// The register image after `27 10 01` in USB: +1500 Hz, +/-25 kHz,
/// sequence 2 (as in fpga.rs).
const USB_25K: [u8; 8] = [0x00, 0x02, 0x00, 0x05, 0xdc, 0x01, 0xf4, 0x20];

#[test]
fn firmware_sweep_handshake_through_rspi2_and_dma() {
    let mut b = Board::new();
    b.init();
    b.send_regs(&USB_25K);
    assert!(b.fpga.take_regs_changed(), "clearing SPE ends the register frame");
    assert_eq!(b.fpga.frames, 1);
    assert_eq!(b.fpga.half_span_hz(), 25_000);
    assert_eq!(b.fpga.offset_hz(), 1500);

    let mut prev = 0xff;
    b.at(1_000_000);
    let t0 = b.now;
    let (h, took) = b.sweep(0x20, &mut prev);
    assert_eq!((h, took), (0x20, true), "sequence 2 echoed, sweep 0 is new");
    // 0x90, 0x00 and 475 bytes back to back, 5.531 us apart (the ISRs
    // take no guest time here): 2.6 ms, the link's share of a sweep.
    assert_eq!(b.now - t0, 4_500 + 476 * 5_531);
    assert_eq!(b.rx_moved, SAMPLES as u32, "one DMA request per byte, as SPRF at one byte asks");
    let s = b.samples().to_vec();
    assert!(s[..80].iter().all(|&v| (55..=65).contains(&v)), "the noise floor");
    let peak = s.iter().copied().max().unwrap();
    assert!(peak >= 165, "the 5 kHz carrier, {peak}");
    assert_eq!(b.fpga.served, 1);
    assert!(!b.fpga.take_regs_changed(), "no second notification when the sweep starts");

    // Asked again within the FPGA's 1/30 s: the same header, dropped.
    b.at(b.now + 5_000);
    let (h, took) = b.sweep(0x20, &mut prev);
    assert_eq!((h, took), (0x20, false));
    // A new sweep once the FPGA has one.
    b.at(1_000_000_000 / 30 + 1);
    let (h, took) = b.sweep(0x20, &mut prev);
    assert_eq!((h, took), (0x21, true));
    // A new configuration must not relabel the previous sweep's samples.
    b.send_regs(&[6, 0x30]);
    let (h, took) = b.sweep(0x30, &mut prev);
    assert_eq!(h, 0x21);
    assert!(!took, "stale configuration");
    assert_eq!(b.fpga.served, 2);
    b.at(2 * (1_000_000_000 / 30) + 1);
    let (h, took) = b.sweep(0x30, &mut prev);
    assert_eq!((h, took), (0x32, true));
    assert_eq!(b.fpga.served, 3);
    assert_eq!(b.fpga.reads, 5);
}
