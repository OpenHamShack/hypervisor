use hv_core::mmio::{Ctx, GuestMem};
use ic7610::board::*;

/// The Pi image's RF serial flash rides in AUXF slot 1 past the DISPLAY's
/// resources, and the FPGA answers Main with the record it opens with.
/// Synthetic flash; a slot without one leaves the digits erased.
#[test]
fn the_rf_fpga_answers_with_the_record_in_its_flash() {
    std::thread::Builder::new().stack_size(32 << 20).spawn(|| {
        let answer = |b: &mut Board| {
            for byte in 0xe000_0000u32.reverse_bits().to_le_bytes() { b.parts.rf_version.transmit(byte); }
            (0..3).map(|_| { b.parts.rf_version.pin(2, 8, true); b.parts.rf_version.pin(2, 8, false).unwrap() })
                .last().map(|w| u32::from_le_bytes(w).reverse_bits()).unwrap()
        };
        let mut slot = vec![0xff; RF_FLASH_IN_AUX1];
        slot.extend_from_slice(b"4561234\xff");
        let slot: &'static [u8] = Box::leak(slot.into_boxed_slice());
        let mut b = Board::new(&[], 0, &[&[], slot]);
        assert_eq!(answer(&mut b), 0xf034_3536);
        let mut b = Board::new(&[], 0, &[&[], &slot[..RF_FLASH_IN_AUX1]]);
        assert_eq!(answer(&mut b), 0xf0ff_ffff);
    }).unwrap().join().unwrap();
}

struct Ram(Vec<u8>);
impl GuestMem for Ram {
    fn read(&mut self, a: u32, b: &mut [u8]) -> Result<(), ()> {
        let off = a.wrapping_sub(0x20000000) as usize;
        b.copy_from_slice(self.0.get(off..off + b.len()).ok_or(())?);
        Ok(())
    }
    fn write(&mut self, a: u32, b: &[u8]) -> Result<(), ()> {
        let off = a.wrapping_sub(0x20000000) as usize;
        self.0
            .get_mut(off..off + b.len())
            .ok_or(())?
            .copy_from_slice(b);
        Ok(())
    }
}

#[test]
fn idle_remote_has_no_provisional_panel_frames_or_serial_wake() {
    std::thread::Builder::new().stack_size(32 << 20).spawn(|| {
        let mut b = Board::new(&[], 0, &[]);
        let mut ram = Ram(vec![0; 10 << 20]);
        assert_eq!(b.next_event_ns(), Some(100_000));
        let ctx = Ctx { now_ns: 20_000_000 };
        let scif = CIV_BASE;
        for (off, size, value) in [(0, 2, 0), (4, 1, 7), (8, 2, 0x10)] {
            b.write(&ctx, scif + off, size, value, &mut ram);
        }
        b.run_due(&ctx, &mut ram);
        assert_eq!(b.next_event_ns(), Some(20_100_000));
        assert_eq!(b.read(&ctx, scif + 0x1c, 2, &mut ram).unwrap().0 & 31, 0);
    }).unwrap().join().unwrap();
}

#[test]
fn display_adc_completion_reaches_its_native_handler_and_clears() {
    std::thread::Builder::new().stack_size(32 << 20).spawn(|| {
        let mut b = Board::new_display();
        let mut ram = Ram(vec![0; 10 << 20]);
        let ctx = Ctx { now_ns: 0 };
        assert_ne!(b.read(&ctx, 0xfcfe_320c, 2, &mut ram).unwrap().0 & (1 << 12), 0,
                   "released transverter input must not shift both displayed VFOs");
        b.soc.gic.dist_write(0, 4, 1);
        b.soc.gic.cpu_write(0, 4, 1);
        b.soc.gic.cpu_write(4, 4, 0xff);
        b.soc.gic.dist_write(0x100 + (ADC_IRQ / 32) * 4, 4, 1 << (ADC_IRQ % 32));
        let adc = rza1::map::ADC_BASE;
        b.write(&ctx, adc + 0x60, 2, 0x20af, &mut ram);
        assert!(!b.irq_line(), "ADF without ADIE cannot raise ADI");
        for _ in 0..2 {
            b.write(&ctx, adc + 0x60, 2, 0x60af, &mut ram);
            assert!(b.irq_line());
            assert_eq!(b.soc.gic.cpu_read(0xc, 4), ADC_IRQ);
            assert_eq!(b.read(&ctx, adc + 0xc, 2, &mut ram).unwrap().0 >> 6, 512);
            b.write(&ctx, adc + 0x60, 2, 0x40af, &mut ram);
            b.soc.gic.cpu_write(0x10, 4, ADC_IRQ);
            assert!(!b.irq_line(), "the ISR's ADF clear must release ADI");
        }
    }).unwrap().join().unwrap();
}

#[test]
fn sub_rf_word_arrives_on_scif0_before_the_native_read_deadline() {
    std::thread::Builder::new().stack_size(32 << 20).spawn(|| {
        let mut b = Board::new(&[], 0, &[]);
        let mut ram = Ram(vec![0; 10 << 20]);
        let at = |now_ns| Ctx { now_ns };
        let scif0 = rza1::map::SCIF0_BASE;
        let scif1 = scif0 + rza1::map::SCIF_STRIDE;
        // Main 1.45: SCIF1 generates a 2 MHz clock (BRR 7). The
        // second receiver uses that clock on SCIF0's external SCK.
        for (base, scr) in [(scif0, 0x12), (scif1, 0x20)] {
            for (off, size, value) in [(0, 2, 0x80), (4, 1, 7), (8, 2, scr)] {
                b.write(&at(0), base + off, size, value, &mut ram);
            }
        }
        // P2_10 output, then a complete RF read-frame sync pulse.
        b.write(&at(0), 0xfcfe_3308, 2, 0xfbff, &mut ram);
        b.write(&at(0), 0xfcfe_3108, 4, 0x0400_0400, &mut ram);
        b.write(&at(0), 0xfcfe_3108, 4, 0x0400_0000, &mut ram);
        for _ in 0..4 { b.write(&at(0), scif1 + 0xc, 1, 0xff, &mut ram); }
        b.run_due(&at(16_000), &mut ram);
        let read = |b: &mut Board, ram: &mut Ram, addr| b.read(&at(16_000), addr, 2, ram).unwrap().0;
        assert_eq!(read(&mut b, &mut ram, scif0 + 0x1c) & 0x1f, 4,
                   "IRQ159 must see a complete RF word, not discard a short frame");
        assert_eq!(read(&mut b, &mut ram, scif1 + 0x1c) & 0x1f, 0,
                   "the SUB reply belongs to SCIF0 RX");
        let mut wire = [0u8; 4];
        for byte in &mut wire { *byte = read(&mut b, &mut ram, scif0 + 0x14) as u8; }
        assert_eq!(u32::from_le_bytes(wire).reverse_bits(), 0x1000_0000);
        b.run_due(&at(200_000), &mut ram);
        assert_eq!(b.read(&at(200_000), scif0 + 0x1c, 2, &mut ram).unwrap().0 & 0x1f, 0,
                   "no unsolicited RF word without a new sync pulse");
    }).unwrap().join().unwrap();
}

/// Main's RSPI3 reaches the RF FPGA's scope port through the SoC's own
/// RSPI, for the receiver P5_4 names: the set-up and a range write as
/// Main 1.45 makes them (0x200a862c, 0x200a8944), by programmed I/O.
#[test]
fn rspi3_range_writes_reach_the_receiver_p5_4_selects() {
    std::thread::Builder::new().stack_size(32 << 20).spawn(|| {
        let mut b = Board::new(&[], 0, &[]);
        let mut ram = Ram(vec![0; 1 << 20]);
        let rspi3 = 0xe800_e000;
        let mut now = 0;
        let mut put = |b: &mut Board, ram: &mut Ram, addr: u32, size: u8, v: u32| {
            now += 20_000;
            b.write(&Ctx { now_ns: now }, addr, size, v, ram);
            b.run_due(&Ctx { now_ns: now }, ram);
        };
        for (off, v) in [(0, 0), (0, 8), (0xa, 1), (0xb, 0x20)] { put(&mut b, &mut ram, rspi3 + off, 1, v); }
        put(&mut b, &mut ram, rspi3 + 0x10, 2, 0xe78c);
        for (off, v) in [(0x20, 0xf0), (0x20, 0x30), (0, 8)] { put(&mut b, &mut ram, rspi3 + off, 1, v); }
        // P5_4 an output, as Main makes it; an input reads released (high).
        put(&mut b, &mut ram, 0xfcfe_3314, 2, 0xffef);
        for (rx, generation) in [(1u32, 0x40), (0, 0x20)] {
            put(&mut b, &mut ram, 0xfcfe_3114, 4, 0x0010_0000 | rx << 4);
            put(&mut b, &mut ram, rspi3, 1, 0x48);
            for v in [0, 0, 0, 0x05, 0xdc, 0x01, 0xf4, generation] { put(&mut b, &mut ram, rspi3 + 4, 1, v); }
            put(&mut b, &mut ram, rspi3, 1, 8);
        }
        assert_eq!(b.parts.rf_scope.control(1), [0, 0, 0x05, 0xdc, 0x01, 0xf4, 0x40, 0]);
        assert_eq!(b.parts.rf_scope.control(0)[6], 0x20);
        assert!(b.parts.rf_scope.running(0) && b.parts.rf_scope.running(1));
        assert_eq!(b.parts.rf_scope.writes, 2);
    }).unwrap().join().unwrap();
}

#[test]
fn firmware_visible_peer_handshakes() {
    std::thread::Builder::new()
        .stack_size(16 << 20)
        .spawn(|| {
            let mut b = Board::new(&[], 0, &[]);
            let mut ram = Ram(vec![0; 10 << 20]);
            let ctx = Ctx { now_ns: 0 };
            b.write(&ctx, CS2_BASE + 0x54, 1, 0, &mut ram);
            assert_eq!(b.read(&ctx, CS2_BASE + 0x54, 1, &mut ram).unwrap().0, 2);
            b.write(&ctx, CS2_BASE + 0xbe8, 4, 0x31323334, &mut ram);
            assert_eq!(&b.mailbox[0xbe8..0xbec], b"4321");
            assert_eq!(b.read(&ctx, CS2_BASE + 0xa20, 1, &mut ram).unwrap().0, 0);
            assert_eq!(
                b.read(&ctx, CS1_BASE + 0x80, 2, &mut ram).unwrap().0,
                0xfe00
            );
            for _ in 1..52 {
                b.read(&ctx, CS1_BASE + 0x80, 2, &mut ram);
            }
            assert_eq!(b.read(&ctx, CS1_BASE + 0x82, 2, &mut ram).unwrap().0, 0);
            b.write(&ctx, CS1_BASE + 0xa, 2, 0x1234, &mut ram);
            assert_eq!(b.read(&ctx, CS1_BASE + 0x82, 2, &mut ram).unwrap().0, 1);
            let ctx = Ctx { now_ns: 0 };
            // Font zeroing must not recreate the banner's infinite wrap.
            b.write(&ctx, FONT_BASE, 4, 0, &mut ram);
            assert_eq!(b.read(&ctx, FONT_BASE, 4, &mut ram).unwrap().0, 0x000a000a);
            assert_eq!(font_read(0x202, 2), 0x40);
            // An unconfigured Front CPU cannot manufacture an identity or
            // acknowledge an attempted MCU update. Paced configured SCI is
            // exercised through fpctl in tests/input.rs.
            b.write(&ctx, 0xe800b802, 1, 0x70, &mut ram);
            for v in [0xfe, 0xf0, 0xfd, 0xfe, 0, 2, 0xfd] {
                b.write(&ctx, 0xe800b803, 1, v, &mut ram);
            }
            assert_eq!(b.read(&ctx, 0xe800b804, 1, &mut ram).unwrap().0 & 0x40, 0);
            Board::init_ram(&mut ram);
            b.write(&ctx, FONT_BASE, 4, 0, &mut ram);
            b.write(&ctx, FONT_BASE & !0xfff, 4, 0x12345678, &mut ram);
            assert_eq!(&ram.0[0x869c58..0x869c5c], &0x000a000au32.to_le_bytes());
            assert_eq!(&ram.0[0x869000..0x869004], &0x12345678u32.to_le_bytes());
            use hv_core::i2c::I2cTarget;
            let ee = &mut b.parts.eeprom;
            assert!(!ee.start(0, 0x51, false));
            assert!(ee.start(0, 0x50, false));
            assert!(ee.write(0x3d));
            assert!(ee.write(0x80));
            assert!(ee.start(0, 0x50, true));
            assert_eq!(ee.read(false), 0, "blank has no invented operating flag");
            ee.stop(0);
            // Only POWER drives a pin. Transmit and all RF paths stay absent.
            use parts::fpctl::Radio;
            b.panel().key(0, 0, true);
            b.apply_lines(&ctx, &mut ram);
            assert_eq!(b.read(&ctx, 0xfcfe3204, 2, &mut ram).unwrap().0 & 0x40, 0);
            use hv_core::mmio::Device;
            assert_eq!(b.soc.dev.extirq.read(&ctx, 4, 1) & 0x60, 0x40, "POWER is IRQ6; IRQ5 is PDV");
            assert!(!b.panel().transmitting());
        })
        .unwrap()
        .join()
        .unwrap();
}

#[test]
fn paired_cs2_has_real_ownership_and_sub_has_local_irqs() {
    std::thread::Builder::new()
        .stack_size(32 << 20)
        .spawn(|| {
            struct Memory {
                ram: Ram,
                cs2: std::rc::Rc<std::cell::RefCell<Vec<u8>>>,
            }
            impl GuestMem for Memory {
                fn read(&mut self, a: u32, b: &mut [u8]) -> Result<(), ()> {
                    if let Some(off) = a.checked_sub(CS2_BASE).filter(|o| *o < CS2_SIZE as u32) {
                        b.copy_from_slice(
                            self.cs2
                                .borrow()
                                .get(off as usize..off as usize + b.len())
                                .ok_or(())?,
                        );
                        Ok(())
                    } else {
                        self.ram.read(a, b)
                    }
                }
                fn write(&mut self, a: u32, b: &[u8]) -> Result<(), ()> {
                    if let Some(off) = a.checked_sub(CS2_BASE).filter(|o| *o < CS2_SIZE as u32) {
                        self.cs2
                            .borrow_mut()
                            .get_mut(off as usize..off as usize + b.len())
                            .ok_or(())?
                            .copy_from_slice(b);
                        Ok(())
                    } else {
                        self.ram.write(a, b)
                    }
                }
            }
            let mailbox = std::rc::Rc::new(std::cell::RefCell::new(vec![0; CS2_SIZE]));
            let mut main_mem = Memory {
                ram: Ram(vec![0; 10 << 20]),
                cs2: mailbox.clone(),
            };
            let mut sub_mem = Memory {
                ram: Ram(vec![0x5a; 10 << 20]),
                cs2: mailbox,
            };
            let mut main = Board::new(&[], 0, &[]);
            main.use_shared_cs2();
            let mut sub = Board::new_display();
            let ctx = Ctx { now_ns: 0 };
            // No synthetic ready response: SUB owns readiness, Main owns paint.
            assert_eq!(
                main.read(&ctx, CS2_BASE + 0x54, 1, &mut main_mem)
                    .unwrap()
                    .0,
                0
            );
            sub.write(&ctx, CS2_BASE + 0x54, 1, 2, &mut sub_mem);
            assert_eq!(
                main.read(&ctx, CS2_BASE + 0x54, 1, &mut main_mem)
                    .unwrap()
                    .0,
                2
            );
            main.write(&ctx, CS2_BASE + 0xbe8, 4, 0x31323334, &mut main_mem);
            assert_eq!(
                sub.read(&ctx, CS2_BASE + 0xbe9, 2, &mut sub_mem).unwrap().0,
                0x3233
            );
            main.write(&ctx, CS2_BASE + 0xa20, 1, 2, &mut main_mem);
            assert_eq!(
                sub.read(&ctx, CS2_BASE + 0xa20, 1, &mut sub_mem).unwrap().0,
                2
            );
            sub.write(&ctx, CS2_BASE + 0xa20, 1, 0, &mut sub_mem);
            assert_eq!(
                main.read(&ctx, CS2_BASE + 0xa20, 1, &mut main_mem)
                    .unwrap()
                    .0,
                0
            );
            // The Main-only font workaround and permissive state seeding must
            // never write SUB RAM at the identical IPAs.
            // SUB's font span is ordinary CPU RAM; it is never an MMIO overlay.
            assert!(sub.read(&ctx, FONT_BASE, 4, &mut sub_mem).is_none());
            assert_eq!(sub_mem.ram.0[0x869c58], 0x5a);
            sub.soc.gic.dist_write(0, 4, 1);
            sub.soc.gic.cpu_write(0, 4, 1);
            sub.soc.gic.cpu_write(4, 4, 0xff);
            sub.soc
                .gic
                .dist_write(0x100 + (497 / 32) * 4, 4, 1 << (497 % 32));
            main.write(&ctx, CS2_BASE + 0x4c, 2, 0x0101, &mut main_mem);
            sub.run_due(&Ctx { now_ns: 1_000_000 }, &mut sub_mem);
            assert!(sub.irq_line());
            assert!(!main.irq_line());
            assert_eq!(sub.soc.gic.cpu_read(0xc, 4), 497);
            for addr in [0x202014f0, 0x202002d5, 0x208675f8, 0x20868832] {
                assert_eq!(sub_mem.ram.0[(addr - 0x20000000) as usize], 0x5a);
            }
            sub.write(&ctx, CS2_BASE + 0x4d, 1, 0, &mut sub_mem);
            sub.soc.gic.cpu_write(0x10, 4, 497);
            sub.run_due(&Ctx { now_ns: 1_100_000 }, &mut sub_mem);
            assert!(!sub.irq_line());
            assert_eq!(sub.next_event_ns(), Some(1_200_000));
            // D2's local periodic timer must still settle through run_due
            // without a full peripheral sweep at every mailbox poll.
            sub.soc.gic.dist_write(0x110, 4, 1 << (154 - 128));
            let timer_start = Ctx { now_ns: 1_100_000 };
            for (off, size, value) in [
                (0x200, 1, 0), // P0, no counter clear
                (0x210, 2, 0),
                (0x218, 2, 8000),
                (0x208, 1, 1),
                (0x280, 1, 0x40), // start channel 3
            ] {
                sub.write(
                    &timer_start,
                    rza1::map::MTU2_BASE + off,
                    size,
                    value,
                    &mut sub_mem,
                );
            }
            sub.run_due(&Ctx { now_ns: 1_349_999 }, &mut sub_mem);
            assert!(!sub.irq_line(), "MTU2 compare must not fire early");
            for (time, next_compare) in [(1_350_000, 16000), (1_600_000, 24000)] {
                let tick = Ctx { now_ns: time };
                sub.run_due(&tick, &mut sub_mem);
                assert!(sub.irq_line());
                assert!(!main.irq_line(), "D2's timer must stay on D2's GIC");
                assert_eq!(sub.soc.gic.cpu_read(0xc, 4), 154);
                // Main's MTU2 fix requires reading an asserted TSR flag
                // before a zero write is allowed to clear it.
                assert_ne!(sub.read(&tick, rza1::map::MTU2_BASE + 0x22c, 1, &mut sub_mem).unwrap().0 & 1, 0);
                sub.write(&tick, rza1::map::MTU2_BASE + 0x22c, 1, 0xfe, &mut sub_mem);
                sub.write(
                    &tick,
                    rza1::map::MTU2_BASE + 0x218,
                    2,
                    next_compare,
                    &mut sub_mem,
                );
                sub.soc.gic.cpu_write(0x10, 4, 154);
                assert!(!sub.irq_line(), "clearing TGFA must withdraw the level");
            }
            // D2 os_tick_init returns 0x86. Its GICD_ISENABLER4 bit 6
            // enables OSTM0; MTU2's bit 26 is a different producer IRQ.
            sub.write(&ctx, rza1::map::MTU2_BASE + 0x208, 1, 0, &mut sub_mem);
            // OSTM0/1 edge, as firmware sets ICDICFR8 (table 7.4): the GIC
            // drops a pulse on an input left level-sensitive.
            sub.soc.gic.dist_write(0xc20, 4, 0x5555_f555);
            main.soc.gic.dist_write(0xc20, 4, 0x5555_f555);
            sub.soc.gic.dist_write(0x110, 4, 1 << 6);
            main.soc.gic.dist_write(0, 4, 1);
            main.soc.gic.cpu_write(0, 4, 1);
            main.soc.gic.cpu_write(4, 4, 0xff);
            main.soc.gic.dist_write(0x110, 4, 1 << 7);
            let start = Ctx { now_ns: 2_000_000 };
            for (board, mem, channel) in [(&mut sub, &mut sub_mem, 0), (&mut main, &mut main_mem, 1)] {
                let base = rza1::map::OSTM0_BASE + channel * 0x400;
                for (off, size, value) in [(0x18, 1, 1), (0x20, 1, 0), (0, 4, 0x7d00), (0x14, 1, 1)] {
                    board.write(&start, base + off, size, value, mem);
                }
                assert_eq!(board.read(&start, base + 0x10, 1, mem).unwrap().0, 1);
            }
            // Late deadlines coalesce; each instance reaches only its GIC.
            for time in [3_000_032, 4_000_064] {
                sub.run_due(&Ctx { now_ns: time }, &mut sub_mem);
                assert_eq!(sub.soc.gic.cpu_read(0xc, 4), 134);
                assert!(!main.irq_line());
                sub.soc.gic.cpu_write(0x10, 4, 134);
                main.run_due(&Ctx { now_ns: time }, &mut main_mem);
                assert_eq!(main.soc.gic.cpu_read(0xc, 4), 135);
                main.soc.gic.cpu_write(0x10, 4, 135);
            }
            sub.set_command_tick(true, 5_000_000);
            sub.run_due(&Ctx { now_ns: 5_999_999 }, &mut sub_mem);
            assert_eq!(sub.soc.gic.dist_read(0x200 + 15 * 4, 4) & (1 << 17), 0);
            sub.run_due(&Ctx { now_ns: 6_000_000 }, &mut sub_mem);
            assert_ne!(sub.soc.gic.dist_read(0x200 + 15 * 4, 4) & (1 << 17), 0);
            sub.set_command_tick(false, 6_000_000);
        })
        .unwrap()
        .join()
        .unwrap();
}

#[test]
#[allow(clippy::drop_non_drop)] // `drop` ends the borrow where a reader expects it to end.
fn main_settings_survive_power_cycle_without_reseeding() {
    use hv_core::i2c::I2cTarget;
    use rza1::Peers;
    let mut main = Board::new(&[], 0, &[]);
    assert_eq!(main.parts.eeprom.contents().len(), 16384);
    assert!(main.parts.eeprom.contents().iter().all(|&b| b == 0));
    assert!(!main.parts.eeprom.take_dirty(), "only firmware writes make blank storage dirty");
    assert!(!main.parts.eeprom.take_dirty());
    assert!(main.parts.i2c(1).is_none());
    assert!(Board::new_display().parts.i2c(0).is_none());
    let ee = &mut main.parts.eeprom;
    assert!(!ee.start(0, 0x58, false));
    // Synthetic settings: a menu cleared to zero and a non-default VFO.
    for (addr, bytes) in [(0x184c, &[0u8; 7][..]), (0x1e24, &14_200_000u32.to_le_bytes()[..])] {
        assert!(ee.start(0, 0x50, false));
        assert!(ee.write((addr >> 8) as u8));
        assert!(ee.write(addr as u8));
        for &b in bytes { assert!(ee.write(b)); }
        ee.stop(0);
    }
    assert!(ee.take_dirty());
    let saved = ee.contents().to_vec();
    drop(main);
    let mut reboot = Board::new(&saved, 0, &[]);
    assert_eq!(reboot.parts.eeprom.contents(), &saved);
    assert!(!reboot.parts.eeprom.take_dirty());
    // Existing 32 KiB model saves migrate by retaining the physical part.
    let mut legacy = saved.clone();
    legacy.resize(32768, 0xa5);
    assert_eq!(Board::new(&legacy, 0, &[]).parts.eeprom.contents(), &saved);
}

#[test]
fn rf_replacement_before_the_next_tick_keeps_status_alive() {
    std::thread::Builder::new().stack_size(32 << 20).spawn(|| {
        let mut board = Board::new(&[], 0, &[]);
        let mut mem = Ram(vec![0; 10 << 20]);
        let take = |b: &mut Board| {
            let bytes = std::iter::from_fn(|| b.rf_out_take()).collect::<Vec<_>>();
            String::from_utf8(bytes).unwrap().split_inclusive('\n')
                .filter(|line| !line.starts_with("rx channel=")).collect::<String>().into_bytes()
        };
        board.rf_connect();
        board.rf_tick(&Ctx { now_ns: 1_000_000_000 }, &mut mem, true);
        assert_eq!(take(&mut board), b"status listening=1 scope=0\n");
        // netlink can observe gone+came together, before it has RF bytes.
        board.rf_disconnect();
        board.rf_connect();
        board.rf_tick(&Ctx { now_ns: 2_000_000_000 }, &mut mem, true);
        assert_eq!(take(&mut board), b"status listening=1 scope=0\n", "the new source still needs status before its first I/Q block");
        board.rf_disconnect();
        board.rf_tick(&Ctx { now_ns: 3_000_000_000 }, &mut mem, true);
        assert!(take(&mut board).is_empty(), "off must not reopen the source");
    }).unwrap().join().unwrap();
}

/// Main posts a command to SUB by writing the command word and then the
/// flag byte after it; the mailbox FPGA raises RZD_IRQI (SUB's IRQ2) with
/// that flag, which is how a SUB asleep in its power-off wakes for the
/// next power-on. Synthetic: no firmware, only the registers SUB itself
/// programs before it sleeps (IRQ2 on a rising edge, enabled in the GIC).
#[test]
fn a_posted_command_raises_subs_wake_line_once_per_command() {
    std::thread::Builder::new()
        .stack_size(32 << 20)
        .spawn(|| {
            struct Memory {
                ram: Ram,
                cs2: Vec<u8>,
            }
            impl GuestMem for Memory {
                fn read(&mut self, a: u32, b: &mut [u8]) -> Result<(), ()> {
                    match a.checked_sub(CS2_BASE).filter(|o| (*o as usize) < CS2_SIZE) {
                        Some(off) => Ok(b.copy_from_slice(&self.cs2[off as usize..][..b.len()])),
                        None => self.ram.read(a, b),
                    }
                }
                fn write(&mut self, a: u32, b: &[u8]) -> Result<(), ()> {
                    match a.checked_sub(CS2_BASE).filter(|o| (*o as usize) < CS2_SIZE) {
                        Some(off) => Ok(self.cs2[off as usize..][..b.len()].copy_from_slice(b)),
                        None => self.ram.write(a, b),
                    }
                }
            }
            const ICR1: u32 = 0xfcfe_f802;
            const IRQRR: u32 = 0xfcfe_f804;
            let mut mem = Memory { ram: Ram(vec![0; 10 << 20]), cs2: vec![0; CS2_SIZE] };
            let mut sub = Board::new_display();
            let at = |ns| Ctx { now_ns: ns };
            let pending = |sub: &mut Board, mem: &mut Memory, ns| {
                sub.read(&at(ns), IRQRR, 1, mem).unwrap().0 & 4 != 0
            };
            sub.soc.gic.dist_write(0, 4, 1);
            sub.soc.gic.cpu_write(0, 4, 1);
            sub.soc.gic.cpu_write(4, 4, 0xff);
            sub.soc.gic.dist_write(0x100 + 4, 4, 1 << (34 - 32));
            sub.write(&at(0), ICR1, 2, 0b10 << 4, &mut mem);
            sub.write(&at(0), IRQRR, 1, 0, &mut mem);
            sub.run_due(&at(1_000), &mut mem);
            assert!(!pending(&mut sub, &mut mem, 1_000), "nothing posted");
            assert!(!sub.irq_line());

            // Main's half of a post: the command word, then the flag.
            mem.cs2[0x4a] = 5;
            mem.cs2[0x4b] = 1;
            sub.run_due(&at(2_000), &mut mem);
            assert!(pending(&mut sub, &mut mem, 2_000));
            assert!(sub.irq_line());
            assert_eq!(sub.soc.gic.cpu_read(0xc, 4), 34);

            // SUB's handler clears the flag in IRQRR; the line stays high
            // until SUB takes the command, but an edge fires only once.
            sub.write(&at(3_000), IRQRR, 1, !4, &mut mem);
            sub.soc.gic.cpu_write(0x10, 4, 34);
            sub.run_due(&at(4_000), &mut mem);
            assert!(!pending(&mut sub, &mut mem, 4_000));
            assert!(!sub.irq_line());

            // SUB takes the command; Main's next post, seen after the board
            // has seen the flag clear, is a new edge.
            sub.write(&at(5_000), CS2_BASE + 0x4b, 1, 0, &mut mem);
            sub.run_due(&at(5_500), &mut mem);
            assert!(!pending(&mut sub, &mut mem, 5_500));
            mem.cs2[0x4b] = 1;
            sub.run_due(&at(6_000), &mut mem);
            assert!(pending(&mut sub, &mut mem, 6_000));
        })
        .unwrap()
        .join()
        .unwrap();
}

/// Main 1.45 sends a CI-V reply only once P4_11, the [REMOTE] jack's
/// busy sense, reads idle (high); left low, the send path backs off for
/// ever and the radio never answered (see CRXD_SENSE). Traffic on the
/// wire must not leave it low either.
#[test]
fn remote_busy_sense_reads_idle() {
    std::thread::Builder::new().stack_size(32 << 20).spawn(|| {
        let mut b = Board::new(&[], 0, &[]);
        let mut ram = Ram(vec![0; 10 << 20]);
        let ppr4 = rza1::map::GPIO_BASE + 0x200 + 4 * 4;
        let sense = |b: &mut Board, ram: &mut Ram, ns| {
            b.read(&Ctx { now_ns: ns }, ppr4, 2, ram).unwrap().0 & (1 << 11) != 0
        };
        assert!(sense(&mut b, &mut ram, 0), "idle bus reads busy at power-on");
        // Main's SCIF3 set-up: 8N1, receiver on; then a frame on the wire.
        for (off, size, value) in [(0, 2, 0), (4, 1, 7), (8, 2, 0x10)] {
            b.write(&Ctx { now_ns: 0 }, CIV_BASE + off, size, value, &mut ram);
        }
        assert_eq!(b.civ_feed(&[0xfe, 0xfe, 0x98, 0xe0, 0x03, 0xfd]), 6);
        let mut ns = 1_000_000;
        while ns < 20_000_000 {
            b.run_due(&Ctx { now_ns: ns }, &mut ram);
            ns += 20_000;
        }
        assert!(sense(&mut b, &mut ram, ns), "busy after a frame");
    }).unwrap().join().unwrap();
}

/// The Board passes every well-formed CI-V frame to Main's UART and lets
/// the firmware pick those for its address. It used to read the address
/// from where 1.45 keeps it, so in other releases (1.30) every frame was
/// dropped before the firmware saw it. Main's RAM here is all zero, as no
/// release's address would be, and a frame for a changed address arrives
/// too.
#[test]
fn civ_frames_reach_main_whatever_its_ram_holds() {
    std::thread::Builder::new().stack_size(32 << 20).spawn(|| {
        let mut b = Board::new(&[], 0, &[]);
        let mut ram = Ram(vec![0; 10 << 20]);
        for (off, size, value) in [(0, 2, 0), (4, 1, 7), (8, 2, 0x10)] {
            b.write(&Ctx { now_ns: 0 }, CIV_BASE + off, size, value, &mut ram);
        }
        let frames = [[0xfe, 0xfe, 0x98, 0xe0, 0x03, 0xfd], [0xfe, 0xfe, 0x42, 0xe0, 0x03, 0xfd]];
        for frame in &frames {
            assert_eq!(b.civ_feed(frame), 6);
        }
        let mut ns = 1_000_000;
        while ns < 40_000_000 {
            b.run_due(&Ctx { now_ns: ns }, &mut ram);
            ns += 20_000;
        }
        assert_eq!(b.stats.civ_to_cpu, 12);
    }).unwrap().join().unwrap();
}

/// Main's 250 us service tick (MTU2 channel 3, set up as the firmware sets
/// it up) gets the 8 ns clock's CPU work between ticks when the PC runs the
/// CPU slower, but only while the firmware has its Ethernet receiver on:
/// before that it keeps real time, so boot's tick-counted delays are not
/// stretched with it, and an ETHER reset puts it back. At 8 ns and faster
/// it is always real time, and a speed change while it counts moves the
/// next tick without a jump. Without the stretch Network Control's link
/// poller starved at 32 ns; with it from reset a fresh radio took 6-10
/// guest seconds longer to boot (`Board::set_main_work_clock`).
#[test]
fn mains_service_tick_follows_the_cpu_clock_once_the_network_is_up() {
    std::thread::Builder::new().stack_size(32 << 20).spawn(|| {
        use rza1::{map, mstp};
        const TIER_3: u32 = map::MTU2_BASE + 0x208;
        const TSR_3: u32 = map::MTU2_BASE + 0x22c;
        const TCNT_3: u32 = map::MTU2_BASE + 0x210;
        const TGRA_3: u32 = map::MTU2_BASE + 0x218;
        const TSTR: u32 = map::MTU2_BASE + 0x280;
        const ECMR: u32 = map::ETHER_BASE + 0x500;
        const ARSTR: u32 = map::ETHER_BASE + 0x1800;
        let mut ram = Ram(vec![0; 1 << 20]);
        let mut b = Board::new(&[], 0, &[]);
        let mut w = |b: &mut Board, now_ns, addr, size, v| { b.write(&Ctx { now_ns }, addr, size, v, &mut ram).unwrap(); };
        let r = |b: &mut Board, now_ns, addr, size| b.read(&Ctx { now_ns }, addr, size, &mut Ram(vec![])).unwrap().0;
        // Whether channel 3 has matched by `now_ns`; a match is cleared as
        // the firmware clears it, and the next compare set `counts` on.
        let tick = |b: &mut Board, w: &mut dyn FnMut(&mut Board, u64, u32, u8, u32), now_ns, next| {
            let hit = r(b, now_ns, TSR_3, 1) & 1 == 1;
            if hit {
                w(b, now_ns, TSR_3, 1, 0xfe);
                w(b, now_ns, TGRA_3, 2, next);
            }
            hit
        };
        b.set_main_work_clock(0, 32);
        w(&mut b, 0, map::CPG_BASE + mstp::STBCR3, 1, 0xf5);
        w(&mut b, 0, map::CPG_BASE + mstp::stbcr(7), 1, 0x2f);
        w(&mut b, 0, TGRA_3, 2, 8000);
        w(&mut b, 0, TIER_3, 1, 1);
        w(&mut b, 0, TSTR, 1, 0x40);
        // Booting, the receiver off: 8,000 counts of P0 are 250 us at 32 ns.
        assert!(!tick(&mut b, &mut w, 249_999, 16000));
        assert!(tick(&mut b, &mut w, 250_000, 16000));
        // The network task switches the receiver on (RE | TE): from here
        // the same counts span four times that.
        w(&mut b, 250_000, ECMR, 4, 0x60);
        assert!(!tick(&mut b, &mut w, 1_249_999, 24000));
        assert!(tick(&mut b, &mut w, 1_250_000, 24000));
        // The user picks the faithful 2 ns clock 1,000 counts later: the
        // other 7,000 take their physical 218.75 us.
        b.set_main_work_clock(1_375_000, 2);
        assert_eq!(r(&mut b, 1_375_000, TCNT_3, 2), 17000);
        assert!(!tick(&mut b, &mut w, 1_593_749, 32000));
        assert!(tick(&mut b, &mut w, 1_593_750, 32000));
        // Back to Fastest with the receiver still on: stretched again.
        b.set_main_work_clock(1_593_750, 32);
        assert!(!tick(&mut b, &mut w, 2_593_749, 40000));
        assert!(tick(&mut b, &mut w, 2_593_750, 40000));
        // ETHER's reset turns the receiver off, and the tick goes back to
        // real time until the stack is brought up again.
        w(&mut b, 2_593_750, ARSTR, 4, 1);
        assert!(!tick(&mut b, &mut w, 2_843_749, 48000));
        assert!(tick(&mut b, &mut w, 2_843_750, 48000));
        // SUB's board has no part in it.
        let mut sub = Board::new_display();
        sub.set_main_work_clock(0, 32);
        assert_eq!(sub.soc.dev.mtu2.work_clock(3), (1, 1));
    }).unwrap().join().unwrap();
}

/// CS2 as plain shared memory, as the PC host maps it for both CPUs.
struct Cs2(Vec<u8>);
impl GuestMem for Cs2 {
    fn read(&mut self, a: u32, b: &mut [u8]) -> Result<(), ()> {
        let off = a.wrapping_sub(CS2_BASE) as usize;
        b.copy_from_slice(self.0.get(off..off + b.len()).ok_or(())?);
        Ok(())
    }
    fn write(&mut self, a: u32, b: &[u8]) -> Result<(), ()> {
        let off = a.wrapping_sub(CS2_BASE) as usize;
        self.0.get_mut(off..off + b.len()).ok_or(())?.copy_from_slice(b);
        Ok(())
    }
}

/// Main's scan of the version diodes, as Main does it: each column driven
/// alone in the low byte of the column register (its high byte kept), the
/// three rows read back, one row byte each. On the PC host Main's writes
/// land in the shared memory itself, so they are written there too.
fn scan_version_diodes(b: &mut Board, mem: &mut dyn GuestMem) -> [u8; 3] {
    let ctx = Ctx { now_ns: 1_000_000 };
    let mut rows = [0u8; 3];
    for column in 0..8 {
        let drive = 0x8000 | 1u32 << column;
        b.write(&ctx, VERSION_STRAP_COLUMN, 2, drive, mem);
        let _ = mem.write(VERSION_STRAP_COLUMN, &(drive as u16).to_le_bytes());
        let read = b.read(&ctx, VERSION_STRAP_ROWS, 4, mem).unwrap().0;
        for (r, row) in rows.iter_mut().enumerate() {
            *row |= (((read >> r) & 1) as u8) << column;
        }
    }
    rows
}

/// A new radio (an erased EEPROM, 0xFF or 0x00) is a European one, read
/// back through the matrix the way Main reads it, on the Pi's board (Main
/// alone, CS2 its own) and on the PC's (CS2 shared memory). The rest of
/// the row register reads what the memory holds, as before.
#[test]
fn a_new_radio_has_a_european_radios_version_diodes() {
    std::thread::Builder::new().stack_size(32 << 20).spawn(|| {
        for blank in [0xffu8, 0x00] {
            let eeprom = vec![blank; 16384];
            let mut b = Board::new(&eeprom, 0, &[]);
            assert_eq!(scan_version_diodes(&mut b, &mut Cs2(vec![0; CS2_SIZE])), EUR_VERSION_STRAPS);

            let mut b = Board::new(&eeprom, 0, &[]);
            b.use_shared_cs2();
            let mut cs2 = Cs2(vec![0; CS2_SIZE]);
            cs2.0[0x2000..0x2002].copy_from_slice(&0xa5a8u16.to_le_bytes());
            assert_eq!(scan_version_diodes(&mut b, &mut cs2), EUR_VERSION_STRAPS);
            let ctx = Ctx { now_ns: 0 };
            let _ = cs2.write(VERSION_STRAP_COLUMN, &[0]);
            assert_eq!(b.read(&ctx, VERSION_STRAP_ROWS, 2, &mut cs2).unwrap().0, 0xa5a8, "no column, no rows");
        }
    }).unwrap().join().unwrap();
}

/// A radio already in use keeps the diodes its firmware recorded in the
/// EEPROM, Japanese (none) included, so its settings are never taken for
/// another radio's; a record that is not one (its fourth byte set) is
/// not trusted.
#[test]
fn a_radio_in_use_keeps_the_version_its_eeprom_recorded() {
    let used = |record: [u8; 4]| {
        let mut eeprom = vec![0xffu8; 16384];
        eeprom[0x40] = 0x12; // some setting written
        eeprom[VERSION_STRAPS_IN_EEPROM..VERSION_STRAPS_IN_EEPROM + 4].copy_from_slice(&record);
        version_straps_for(&eeprom)
    };
    assert_eq!(used([0, 0, 0, 0]), [0, 0, 0]);
    assert_eq!(used([0xc6, 0xf4, 0xc0, 0]), [0xc6, 0xf4, 0xc0]);
    assert_eq!(used([0xff; 4]), EUR_VERSION_STRAPS);
    assert_eq!(version_straps_for(&[]), EUR_VERSION_STRAPS);
    std::thread::Builder::new().stack_size(32 << 20).spawn(move || {
        let mut eeprom = vec![0xffu8; 16384];
        eeprom[VERSION_STRAPS_IN_EEPROM..VERSION_STRAPS_IN_EEPROM + 4].copy_from_slice(&[0, 0, 0, 0]);
        let mut b = Board::new(&eeprom, 0, &[]);
        assert_eq!(scan_version_diodes(&mut b, &mut Cs2(vec![0; CS2_SIZE])), [0, 0, 0]);
    }).unwrap().join().unwrap();
}
