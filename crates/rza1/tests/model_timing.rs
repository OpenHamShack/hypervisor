//! Synthetic bus transactions only: no firmware, identity tables or CPU engine.
//! Exercise the shared models across counter rates and GIC interface sizes.
use hv_core::guestclock::HostEpoch;
use hv_core::mmio::{Ctx, testkit::Ram};
use hv_core::vgic::{ListRegs, Lr, SPURIOUS};
use rza1::{NoPeers, Soc, SocParams, map};

const COUNTER_RATES: [u64; 3] = [19_200_000, 54_000_000, 62_500_000];
const PARAMS: SocParams = SocParams {
    ram_size: 10 << 20,
    flash_size: 16 << 20,
    flash_part: rza1::spibsc::FlashPart::IS25LP128,
    gic_irqs: 587,
    ssif_frame_hz: 96_000,
    lcd_frame_hz: 60,
    strict_dma_ren: true,
    strict_ssif_requests: true,
    scif_flag_lag: 0,
    module_stops: false,
};

// A register stand-in, not a QEMU/GIC CPU implementation. All interrupts in
// these scenarios have equal priority and are acknowledged without nesting.
struct Registers(Vec<Lr>);
impl ListRegs for Registers {
    fn count(&self) -> usize {
        self.0.len()
    }
    fn read(&mut self, n: usize) -> Lr {
        self.0[n]
    }
    fn write(&mut self, n: usize, lr: Lr) {
        self.0[n] = lr;
    }
    fn refill_when_drained(&mut self, _: bool) {}
}

struct Rig {
    soc: Soc,
    mem: Ram,
    epoch: HostEpoch,
    ctx: Ctx,
    registers: Option<Registers>,
}
impl Rig {
    fn new(freq: u64, lrs: usize) -> Self {
        let mut soc = Soc::new(PARAMS);
        soc.gic.dist_write(0, 4, 1);
        soc.gic.cpu_write(0, 4, 1);
        soc.gic.cpu_write(4, 4, 0xff);
        if lrs != 0 {
            soc.gic.use_list_regs(lrs);
        }
        Self {
            soc,
            mem: Ram::new(0, 0),
            epoch: HostEpoch::new(1234, freq),
            ctx: Ctx { now_ns: 0 },
            registers: (lrs != 0).then(|| Registers(vec![Lr::default(); lrs])),
        }
    }
    fn at(&mut self, ns: u64) {
        self.ctx.now_ns = self.epoch.ns(self.epoch.host_ticks(ns));
        // Rates are test inputs, not assumptions about a particular QEMU.
        assert!(self.ctx.now_ns >= ns);
        assert!(self.ctx.now_ns - ns <= 1_000_000_000u64.div_ceil(self.epoch.freq()));
    }
    fn enable(&mut self, id: u32, edge: bool) {
        let g = &mut self.soc.gic;
        if edge {
            let off = 0xc00 + id / 16 * 4;
            let old = g.dist_read(off, 4);
            g.dist_write(off, 4, old | 2 << ((id % 16) * 2));
        }
        g.dist_write(0x100 + id / 32 * 4, 4, 1 << (id % 32));
    }
    fn flush(&mut self) {
        if let Some(regs) = &mut self.registers {
            self.soc.gic.lr_flush(regs);
        }
    }
    fn write(&mut self, addr: u32, size: u8, value: u32) {
        assert!(
            self.soc
                .write(&self.ctx, addr, size, value, &mut self.mem, &mut NoPeers)
                .is_some()
        );
        self.flush();
    }
    fn read(&mut self, addr: u32, size: u8) -> u32 {
        let value = self
            .soc
            .read(&self.ctx, addr, size, &mut self.mem, &mut NoPeers)
            .unwrap()
            .0;
        self.flush();
        value
    }
    fn run(&mut self) {
        self.soc.run_due(&self.ctx, &mut self.mem, &mut NoPeers);
        self.flush();
    }
    fn ack(&mut self) -> u32 {
        self.flush();
        let Some(regs) = &mut self.registers else {
            return self.soc.gic.cpu_read(0xc, 4);
        };
        let best = regs
            .0
            .iter_mut()
            .filter(|lr| lr.pending && !lr.active)
            .min_by_key(|lr| (lr.prio, lr.id));
        let id = match best {
            Some(lr) => {
                lr.pending = false;
                lr.active = true;
                lr.id as u32
            }
            None => SPURIOUS,
        };
        self.soc.gic.lr_observe(regs);
        id
    }
    fn eoi(&mut self, id: u32) {
        if let Some(regs) = &mut self.registers {
            let lr = regs
                .0
                .iter_mut()
                .find(|lr| lr.id as u32 == id && lr.active)
                .unwrap();
            lr.active = false;
            self.soc.gic.lr_observe(regs);
        } else {
            self.soc.gic.cpu_write(0x10, 4, id);
        }
        self.flush();
    }
}

#[test]
fn delayed_timer_service_coalesces_across_clocks_and_gic_interfaces() {
    for freq in COUNTER_RATES {
        // 0 is the software CPU interface; include LR pressure with one slot.
        for lrs in [0, 1, 4, 16, 64] {
            let mut r = Rig::new(freq, lrs);
            r.enable(134, true);
            r.enable(154, false);
            r.write(map::OSTM0_BASE, 4, 31_999); // synthetic exact 1 ms
            r.write(map::OSTM0_BASE + 0x14, 1, 1);
            for (off, size, value) in [(0x218, 2, 8000), (0x208, 1, 1), (0x280, 1, 0x40)] {
                r.write(map::MTU2_BASE + off, size, value);
            }
            assert_eq!(r.soc.next_event_ns(), Some(250_000));
            r.at(200_000);
            r.run();
            assert_eq!(r.ack(), SPURIOUS);
            // Many timer matches elapse with no guest instructions or ISR.
            r.at(10_000_000);
            r.run();
            assert_eq!(r.read(map::OSTM0_BASE + 4, 4), 31_999);
            assert_eq!(r.ack(), 134, "freq={freq}, lrs={lrs}");
            r.eoi(134);
            assert_eq!(r.ack(), 154, "freq={freq}, lrs={lrs}");
            let status = r.read(map::MTU2_BASE + 0x22c, 1);
            assert_ne!(status & 1, 0);
            r.write(map::MTU2_BASE + 0x22c, 1, status & !1);
            r.eoi(154);
            r.run();
            assert_eq!(
                r.ack(),
                SPURIOUS,
                "missed matches must not replay as an IRQ storm"
            );
            r.at(11_000_000);
            r.run();
            assert_eq!(r.ack(), 134, "the next interval must still arrive");
        }
    }
}

#[test]
fn delayed_serial_service_keeps_the_fifo_limit_across_counter_rates() {
    for freq in COUNTER_RATES {
        let mut r = Rig::new(freq, 0);
        let base = map::SCIF0_BASE + 6 * map::SCIF_STRIDE;
        let irqs = r.soc.dev.scif[6].irqs();
        r.enable(irqs.bri, false);
        r.enable(irqs.rxi, false);
        r.write(base + 4, 1, 1); // synthetic 1 Mbit/s at P1=64 MHz
        r.write(base + 0x18, 2, 3 << 6); // receive trigger 14
        r.write(base + 8, 2, 0x50); // RE | RIE
        for byte in 0..17 {
            assert!(r.soc.dev.scif[6].rx_push(0, byte));
        }
        r.soc.touch(base, &r.ctx, &mut r.mem, &mut NoPeers);
        r.at(170_000);
        r.run();
        assert_eq!(r.read(base + 0x1c, 2) & 0x1f, 16);
        assert_eq!(r.read(base + 0x24, 2) & 1, 1, "a late CPU must see overrun");
        assert_eq!(r.ack(), irqs.bri);
        r.write(base + 0x24, 2, 0);
        r.eoi(irqs.bri);
        assert_eq!(r.ack(), irqs.rxi);
        for byte in 0..16 {
            assert_eq!(r.read(base + 0x14, 1), byte);
        }
        let flags = r.read(base + 0x10, 2);
        r.write(base + 0x10, 2, flags & !3);
        r.eoi(irqs.rxi);
        assert_eq!(r.ack(), SPURIOUS);
    }
}
