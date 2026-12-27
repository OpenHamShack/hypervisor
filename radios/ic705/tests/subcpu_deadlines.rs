//! Synthetic wire traffic through the production Board, SCIF3 and DMA15.
//! Payloads are deliberately unrelated to private command tables/firmware.
use hv_core::mmio::{Ctx, GuestMem, testkit::Ram};
use ic705::{
    board::Board,
    subcpu::{LEN, STRESS_ACK_NS, STRESS_REPLY_NS},
};
use rza1::{
    map,
    scif::{FSR_RDF, FSR_TEND},
};

const SCIF: u32 = map::SCIF0_BASE + 3 * map::SCIF_STRIDE;
const DMA: u32 = map::DMAC_BASE + 0x400 + 7 * 0x40;
const PPR: u32 = map::GPIO_BASE + 0x200;
const PSR7: u32 = map::GPIO_BASE + 0x11c;
const BYTE: u64 = 4_000;

struct Link {
    board: Board,
    ram: Ram,
    now: u64,
}
impl Link {
    fn new(seed: u64) -> Self {
        let mut s = Self {
            board: Board::new(&[], 0, &[]),
            ram: Ram::new(map::RAM_BASE, 4096),
            now: 0,
        };
        if seed != 0 {
            s.board.parts.sub.set_stress(seed);
        }
        // Make every status byte require escaping: exercise the longest reply.
        for (i, b) in s.board.parts.sub.status.iter_mut().enumerate() {
            *b = 0xfb + (i % 5) as u8;
        }
        s.write(SCIF, 2, 0x80);
        s.write(SCIF + 4, 1, 7);
        s.write(SCIF + 0x18, 2, 0x30);
        s.write(map::GPIO_BASE + 7 * 4, 2, 0x0800);
        s.write(map::GPIO_BASE + 0x300 + 7 * 4, 2, 0xf7ff);
        s
    }
    fn read(&mut self, addr: u32, size: u8) -> u32 {
        self.board
            .read(&Ctx { now_ns: self.now }, addr, size, &mut self.ram)
            .unwrap()
            .0
    }
    fn write(&mut self, addr: u32, size: u8, value: u32) {
        self.board
            .write(&Ctx { now_ns: self.now }, addr, size, value, &mut self.ram)
            .unwrap();
    }
    fn run(&mut self, until: u64) {
        let mut events = 0;
        while let Some(at) = self.board.next_event_ns().filter(|&at| at <= until) {
            self.now = self.now.max(at);
            self.board.run_due(&Ctx { now_ns: self.now }, &mut self.ram);
            events += 1;
            assert!(events < 10_000, "event loop made no progress");
        }
        self.now = until;
        self.board.run_due(&Ctx { now_ns: until }, &mut self.ram);
    }
    fn request(&mut self) {
        assert_ne!(
            self.read(PPR + 7 * 4, 2) & 0x200,
            0,
            "ready high before send"
        );
        let start = self.now;
        self.write(PSR7, 4, 0x0800_0000);
        while self.read(PPR + 7 * 4, 2) & 0x200 != 0 {
            assert!(self.now - start < 200_000, "acknowledge timed out");
            self.run(self.now + 1_000);
        }
        assert!(
            self.now - start <= STRESS_ACK_NS,
            "at least 4x handshake margin"
        );
    }
    fn send(&mut self, frame: &[u8], synchronous: bool) -> u64 {
        self.request();
        self.ram.write(map::RAM_BASE, frame).unwrap();
        self.write(
            map::DMARS_BASE + 28,
            4,
            map::dmars(map::SCIF0_DMA_MID, 3, map::DMA_RID_TX) << 16,
        );
        self.write(DMA + 0x28, 4, 0x62); // clear EN/END/TC from the prior transfer
        self.write(DMA, 4, map::RAM_BASE);
        self.write(DMA + 4, 4, SCIF + 0x0c);
        self.write(DMA + 8, 4, frame.len() as u32);
        self.write(DMA + 0x2c, 4, (1 << 21) | 7); // bytes, fixed FTDR, increment RAM
        let start = self.now;
        self.write(SCIF + 8, 2, 0xa0);
        self.write(DMA + 0x28, 4, 1);
        assert_eq!(self.read(SCIF + 0x10, 2) & FSR_TEND as u32, 0);
        if !synchronous {
            assert_eq!(
                self.now, start,
                "asynchronous acceptance does not wait for TX"
            );
        }
        let end = start + frame.len() as u64 * BYTE;
        self.run(end - 1);
        assert_eq!(
            self.read(SCIF + 0x10, 2) & FSR_TEND as u32,
            0,
            "not before the final bit"
        );
        self.run(end);
        assert_ne!(
            self.read(SCIF + 0x10, 2) & FSR_TEND as u32,
            0,
            "actual DMA/SCIF completion"
        );
        assert_eq!(
            self.read(DMA + 0x24, 4) & 0x30,
            0x20,
            "DMA END without bus error"
        );
        assert_eq!(
            self.read(SCIF + 0x1c, 2) & 0x1f,
            0,
            "no receive while transmitting"
        );
        // Delay the completion ISR beyond the old ready pulse. SCACK must
        // still be ready, and the next send must get its own acknowledgement.
        self.run(end + 300_000);
        assert_ne!(self.read(PPR + 7 * 4, 2) & 0x200, 0);
        self.write(SCIF + 8, 2, 0);
        self.write(PSR7, 4, 0x0800_0800);
        end
    }
    fn receive(&mut self, sent: u64) {
        while self.read(PPR + 5 * 4, 2) & 0x10 != 0 {
            assert!(self.now - sent < 2_000_000, "data ready timed out");
            self.run(self.now + 1_000);
        }
        assert!(
            self.now - sent <= STRESS_REPLY_NS,
            "at least 4x data-ready margin"
        );
        // The driver's MTU4 service re-enables RE/RIE after 50 us. It is
        // not an abort timer: the longest escaped frame spans that point.
        let started = self.now;
        let mtu = map::MTU2_BASE;
        self.write(mtu + 0x201, 1, 0); // channel 4 at P0 / 1
        self.write(mtu + 0x212, 2, 0); // TCNT4
        self.write(mtu + 0x228, 2, 1600); // TGRC4, 50 us at 32 MHz
        self.write(mtu + 0x209, 1, 4); // TGIEC4
        self.write(mtu + 0x280, 1, 0x80); // CST4
        let mut rearmed = false;
        self.write(SCIF + 8, 2, 0x50);
        let mut wire = Vec::new();
        loop {
            assert!(
                self.now - sent < 1_250_000,
                "snapshot must finish well before identity warm-up"
            );
            self.run(self.now + BYTE);
            if !rearmed && self.now >= started + 50_000 {
                let flags = self.read(mtu + 0x22d, 1);
                assert_ne!(flags & 4, 0, "the receive rearm really fired");
                self.write(mtu + 0x209, 1, 0); // service/disarm the callback
                self.write(mtu + 0x22d, 1, flags & !4);
                rearmed = true;
            }
            assert_eq!(self.read(SCIF + 0x1c, 2) & 0x1f, 1);
            self.write(SCIF + 8, 2, 0); // parser temporarily stops the clock
            wire.push(self.read(SCIF + 0x14, 1) as u8);
            let fsr = self.read(SCIF + 0x10, 2);
            self.write(SCIF + 0x10, 2, fsr & !(FSR_RDF as u32));
            if wire.last() == Some(&0xfe) {
                break;
            }
            self.write(SCIF + 8, 2, 0x50);
        }
        assert!(
            rearmed,
            "no stale RX rearm may survive into the next sender"
        );
        assert_eq!(&wire[..2], &[0xfc, 0]);
        let mut data = Vec::new();
        let mut bytes = wire[2..wire.len() - 1].iter().copied();
        while let Some(b) = bytes.next() {
            data.push(if b == 0xff {
                bytes.next().expect("complete escape") + 0xf0
            } else {
                b
            });
        }
        assert_eq!(
            data, self.board.parts.sub.status,
            "one terminator completes all versions, keys and sensors"
        );
        assert_eq!(data.len(), LEN);
        assert_eq!(self.read(SCIF + 0x24, 2) & 1, 0, "no overrun");
    }
}

fn control(offset: u8, count: usize) -> Vec<u8> {
    let mut wire = vec![0xfc, offset];
    for i in 0..count {
        // Synthetic escaped controls, never a real-radio command table.
        let b = [0x55, 0xfb, 0xfc, 0xfd, 0xfe, 0xff][i % 6];
        if b >= 0xfb {
            wire.extend([0xff, b - 0xf0]);
        } else {
            wire.push(b);
        }
    }
    wire.push(0xfe);
    wire
}
fn exchange(frame: &[u8], synchronous: bool, read: bool) {
    for seed in 0..=32 {
        let mut link = Link::new(seed);
        for _ in 0..2 {
            // back-to-back exchanges include delayed cleanup
            let sent = link.send(frame, synchronous);
            if read {
                link.receive(sent);
            }
        }
        assert_eq!(link.board.parts.sub.frames_from_cpu, 2);
    }
}

// Special payloads are opaque synthetic tokens: all four encoder cases use
// the same transport and none requires a caller-level status read.
#[test]
fn start_exchange() {
    exchange(&[0xfb, 1, 1, 0xfe], true, false);
}
#[test]
fn stop_exchange() {
    exchange(&[0xfb, 2, 2, 0xfe], true, false);
}
#[test]
fn third_special_exchange() {
    exchange(&[0xfb, 3, 3, 0xfe], true, false);
}
#[test]
fn temporary_setup_exchange() {
    exchange(&[0xfb, 4, 4, 0xfe], true, false);
}
#[test]
fn version_collection_exchange() {
    exchange(&control(0, 20), true, true);
}
#[test]
fn key_collection_exchange() {
    exchange(&control(1, 12), true, true);
}
#[test]
fn initial_requested_readings_exchange() {
    exchange(&control(2, 3), true, true);
}
#[test]
fn runtime_control_and_idle_receive_exchange() {
    exchange(&control(3, 10), false, true);
}
#[test]
fn periodic_requested_readings_exchange() {
    exchange(&control(4, 15), false, true);
}
#[test]
fn power_control_delta_exchange() {
    exchange(&control(1, 1), true, false);
}

#[test]
fn unsolicited_receive_rearms_before_an_immediate_command() {
    for seed in 0..=32 {
        let mut link = Link::new(seed);
        link.receive(0);
        let sent = link.send(&control(1, 8), false);
        link.receive(sent);
    }
}

#[test]
fn el2_display_work_does_not_consume_the_sub_handshake_window() {
    use hv_core::guestclock::GuestClock;
    let mut link = Link::new(1);
    let mut clock = GuestClock::new(1_000_000_000, 20_000_000);
    let mtu = map::MTU2_BASE;
    link.write(mtu + 0x300, 1, 2); // channel 0, P0 / 16 = 2 MHz
    link.write(mtu + 0x306, 2, 0);
    link.write(mtu + 0x308, 2, 400); // the original 200 us deadline
    link.write(mtu + 0x304, 1, 1);
    link.write(mtu + 0x280, 1, 1);
    link.write(PSR7, 4, 0x0800_0000);
    // Synthetic EL2 work longer than the entire handshake. Guest/device
    // time excludes it, as the existing hypervisor clock policy requires.
    let drawing = 2_000_000;
    assert_eq!(clock.charge(drawing), drawing);
    link.run(clock.ns(drawing));
    assert_eq!(link.read(mtu + 0x305, 1) & 1, 0);
    link.run(clock.ns(drawing + STRESS_ACK_NS));
    assert_eq!(link.read(PPR + 7 * 4, 2) & 0x200, 0, "acknowledged");
    assert_eq!(
        link.read(mtu + 0x305, 1) & 1,
        0,
        "deadline still has its full margin"
    );
    link.run(clock.ns(drawing + 200_000));
    assert_ne!(
        link.read(mtu + 0x305, 1) & 1,
        0,
        "deadline was not extended"
    );
}

/// Fifty fresh Boards and fifty stop/start exchanges on those same Boards.
/// Firmware acceptance is a separate QEMU test; these synthetic exchanges
/// isolate the production wire, snapshot and clock contracts without Icom data.
#[cfg(feature = "snapshot")]
#[test]
fn fifty_cold_and_warm_links_survive_snapshot_and_clock_jitter() {
    use hv_core::{guestclock::GuestClock, snapshot::{Result, State, Write}};
    struct Bytes(Vec<u8>);
    impl Write for Bytes {
        fn bytes(&mut self, b: &[u8]) -> Result<()> {
            self.0.extend_from_slice(b);
            Ok(())
        }
    }
    fn restore(link: &mut Link, host: u64) {
        let deadline = link.board.next_event_ns();
        let mut saved = Bytes(Vec::new());
        link.board.save(&mut saved).unwrap();
        let mut fresh = Box::new(Board::new(&[], 0, &[]));
        fresh.load(&mut &saved.0[..]).unwrap();
        let mut again = Bytes(Vec::new());
        fresh.save(&mut again).unwrap();
        assert_eq!(saved.0, again.0, "all partial wire/PRNG state retained");
        link.board = *fresh;
        assert_eq!(link.board.next_event_ns(), deadline);
        let mut clock = GuestClock::new(1_000_000_000, 20_000_000);
        clock.restore_at(host, link.now);
        assert_eq!(clock.ns(host), link.now);
        // Host work is longer than the firmware's handshake deadline.
        let work = 300_000 + host % 1_700_000;
        assert_eq!(clock.charge(work), work);
        assert_eq!(clock.ns(host + work), link.now);
        if let Some(due) = deadline {
            let counter = clock.host_ticks(due);
            assert!(clock.ns(counter) >= due);
        }
    }
    let mut cold = Vec::new();
    let mut warm = Vec::new();
    for seed in 1..=50 {
        let mut link = Link::new(seed);
        link.run(seed * 7_919);
        let at = link.now;
        // Restore with a request awaiting its independent acknowledgement.
        link.write(PSR7, 4, 0x0800_0000);
        link.run(at + seed % 499);
        restore(&mut link, seed * 13);
        link.run(at + STRESS_ACK_NS);
        assert_eq!(link.read(PPR + 28, 2) & 0x200, 0);
        link.write(PSR7, 4, 0x0800_0800);
        let sent = link.send(&[0xfb, 1, 1, 0xfe], true);
        link.receive(sent);
        cold.push(link.now - at);

        let at = link.now;
        link.send(&[0xfb, 2, 2, 0xfe], true);
        link.run(link.now + seed * 104_729);
        // Warm start retains the same peer and settings, with a partial
        // escaped command restored at a different host-counter origin.
        link.board.parts.sub.cpu_byte(link.now, 0xfc);
        link.board.parts.sub.cpu_byte(link.now, 1);
        link.board.parts.sub.cpu_byte(link.now, 0xff);
        restore(&mut link, 100_000_000_000 + seed);
        link.board.parts.sub.cpu_byte(link.now, 0x0b);
        link.board.parts.sub.cpu_byte(link.now, 0xfe);
        let sent = link.send(&[0xfb, 1, 1, 0xfe], true);
        restore(&mut link, seed);
        link.receive(sent);
        warm.push(link.now - at);
    }
    for (name, values) in [("cold", &mut cold), ("warm", &mut warm)] {
        values.sort_unstable();
        println!("SUB host {name}: 50/50 ns min={} p50={} p95={} max={}",
            values[0], values[24], values[47], values[49]);
    }
}
