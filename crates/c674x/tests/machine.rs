use c674x::{
    execute::{Bus, BusError},
    machine::*,
};
fn fixture(f: impl FnOnce(&mut Machine<'_>)) {
    let mut l2 = vec![0; L2_BYTES];
    let mut p = vec![0; L1_BYTES];
    let mut d = vec![0; L1_BYTES];
    let mut bus = Machine::new(&mut l2, &mut p, &mut d).unwrap();
    f(&mut bus);
}
#[test]
fn aliases_widths_boundaries_and_opaque_regions() {
    fixture(|b| {
        b.store(0x00800100, 8, 0x0102030405060708).unwrap();
        assert_eq!(b.load(0x11800100, 8).unwrap(), 0x0102030405060708);
        b.store(0x11f00000, 2, 0x1122).unwrap();
        assert_eq!(b.load(0x00f00000, 1).unwrap(), 0x22);
        assert!(b.load(0x0083fffe, 4).is_err());
        assert!(b.load(0x01d08000, 4).is_err());
        assert!(b.fetch(0x01d00000).is_err());
        b.exclude(Range {
            start: 0x11800104,
            end: 0x11800108,
        })
        .unwrap();
        assert!(matches!(b.load(0x00800100, 8), Err(BusError::Opaque(_))));
        assert!(b.fetch(0x00800104).is_err());
    });
}
#[test]
fn interrupt_mux_combining_masking_and_clear() {
    fixture(|b| {
        b.store(0x01800104, 4, 61 << 24).unwrap();
        b.store(0x01800024, 4, 1 << 29).unwrap();
        // Software flag setting drives the combiner; direct input stays low.
        assert_eq!(b.interrupts() & (1 << 7), 0);
        b.store(0x01800044, 4, 1 << 29).unwrap();
        assert_eq!(b.interrupts() & (1 << 7), 0);
        b.store(0x01800104, 4, 1 << 24).unwrap();
        b.store(0x01800024, 4, 1 << 29).unwrap();
        assert_ne!(b.interrupts() & (1 << 7), 0);
        b.store(0x01800084, 4, 1 << 29).unwrap();
        assert_eq!(b.interrupts() & (1 << 7), 0);
    });
}
#[test]
fn pll_go_completes_and_pinmux_requires_documented_keys() {
    fixture(|b| {
        b.store(0x01c11138, 4, 1).unwrap();
        assert_eq!(b.load(0x01c1113c, 4).unwrap(), 1);
        b.tick().unwrap();
        b.tick().unwrap();
        assert_eq!(b.load(0x01c1113c, 4).unwrap(), 0);
        b.store(0x01c14120, 4, 3).unwrap();
        assert_eq!(b.load(0x01c14120, 4).unwrap(), 0);
        // These are public TI SPRUH91D section 10.5.5 keys, not Icom values.
        b.store(0x01c14038, 4, 0x83e70b13).unwrap();
        b.store(0x01c1403c, 4, 0x95a4f1e0).unwrap();
        b.store(0x01c14120, 4, 3).unwrap();
        assert_eq!(b.load(0x01c14120, 4).unwrap(), 3);
    });
}
#[test]
fn timer_period_flag_and_w1c() {
    fixture(|b| {
        b.store(0x01c20018, 4, 2).unwrap();
        b.store(0x01c20024, 4, 5).unwrap();
        b.store(0x01c20044, 4, 1).unwrap();
        b.store(0x01c20020, 4, 2 << 6).unwrap();
        for _ in 0..3 {
            b.tick().unwrap();
        }
        assert_eq!(b.load(0x01c20010, 4).unwrap(), 0);
        assert_eq!(b.load(0x01c20044, 4).unwrap(), 3);
        b.store(0x01c20044, 4, 3).unwrap();
        assert_eq!(b.load(0x01c20044, 4).unwrap(), 1);
    });
}
#[test]
fn mcasp_receive_status_clear_and_combined_interrupt() {
    fixture(|b| {
        b.store(0x01d04188, 4, 2).unwrap();
        b.store(0x01d04060, 4, 31).unwrap();
        b.store(0x01d0407c, 4, 1 << 5).unwrap();
        b.store(0x01800104, 4, 61 << 24).unwrap();
        b.receive_word(1, 2, 0x12345678).unwrap();
        b.tick().unwrap();
        assert_ne!(b.interrupts() & (1 << 7), 0);
        assert_eq!(b.load(0x01d04080, 4).unwrap() & (1 << 5), 1 << 5);
        assert_eq!(b.load(0x01d04288, 4).unwrap(), 0x12345678);
        assert_eq!(b.load(0x01d04080, 4).unwrap() & (1 << 5), 0);
        b.store(0x01800044, 4, 1 << 29).unwrap();
        b.tick().unwrap();
        assert_eq!(b.interrupts() & (1 << 7), 0);
    });
}
#[test]
fn edma_a_sync_completion_and_link_reload() {
    fixture(|b| {
        b.store(0x00810000, 4, 17).unwrap();
        b.store(0x00810004, 4, 29).unwrap();
        // ACNT=4, BCNT=2, CCNT=1; increment source and dest each array.
        let param = [
            (1 << 20) | (5 << 12),
            0x00810000,
            4 | (2 << 16),
            0x00811000,
            4 | (4 << 16),
            0x4020,
            0,
            1,
        ];
        for (n, w) in param.into_iter().enumerate() {
            b.store(0x01c04000 + n as u32 * 4, 4, w as u64).unwrap();
        }
        b.store(0x01c04020, 4, 8).unwrap();
        b.store(0x01c01030, 4, 1).unwrap();
        b.dma_event(0).unwrap();
        assert_eq!(b.load(0x00811000, 4).unwrap(), 17);
        assert_eq!(b.load(0x01c01068, 4).unwrap(), 0);
        b.dma_event(0).unwrap();
        assert_eq!(b.load(0x00811004, 4).unwrap(), 29);
        assert_eq!(b.load(0x01c01068, 4).unwrap(), 1 << 5);
        assert_eq!(b.load(0x01c04000, 4).unwrap(), 8);
        b.store(0x01c01070, 4, 1 << 5).unwrap();
        assert_eq!(b.load(0x01c01068, 4).unwrap(), 0);
    });
}
#[test]
fn edma_events_do_not_invent_completion_or_samples() {
    fixture(|b| {
        b.dma_event(0).unwrap();
        assert_eq!(b.load(0x01c01068, 4).unwrap(), 0);
        assert_eq!(b.load(0x01c01000, 4).unwrap(), 1);
        // A previously latched event becomes serviceable on enable. Its
        // uninitialized descriptor is an error, not a fabricated completion.
        assert!(b.store(0x01c01030, 4, 1).is_err());
        assert!(b.load(0x01d02000, 4).is_err());
    });
}

#[test]
fn spi_configuration_and_enabled_transfer_require_a_slave() {
    fixture(|b| {
        b.store(0x01c41000, 4, 1).unwrap();
        b.store(0x01c41014, 4, 0xe01).unwrap();
        b.store(0x01c41050, 4, 8 | (3 << 8)).unwrap();
        assert_eq!(b.load(0x01c41050, 4).unwrap(), 8 | (3 << 8));
        assert_eq!(b.load(0x01c41040, 4).unwrap(), 1 << 31);
        b.store(0x01c41004, 4, 1 << 24).unwrap();
        assert!(matches!(
            b.store(0x01c4103c, 4, 0),
            Err(BusError::Device(_))
        ));
        b.store(0x01c14188, 4, 0).unwrap();
        assert_eq!(b.load(0x01c14188, 4).unwrap(), 0);
        assert!(b.intc.set_event(128).is_err());
    });
}

fn spi_byte(b: &mut Machine<'_>, byte: u8, hold: bool) -> Result<u32, BusError> {
    // Artificial transaction: only CS0 low, 8-bit format zero, optional CSHOLD.
    b.store(
        0x01c4103c,
        4,
        ((2 << 16) | ((hold as u32) << 28) | byte as u32) as u64,
    )?;
    b.load(0x01c41040, 4).map(|v| v as u32)
}
#[test]
fn spi_flash_read_wrap_hold_and_reset() {
    let mut flash = vec![0xff; c674x::spi::FLASH_BYTES];
    flash[0] = 0x35;
    flash[c674x::spi::FLASH_BYTES - 1] = 0x79;
    let mut l2 = vec![0; L2_BYTES];
    let mut p = vec![0; L1_BYTES];
    let mut d = vec![0; L1_BYTES];
    let mut b = Machine::new(&mut l2, &mut p, &mut d).unwrap();
    b.attach_spi_flash(0, 0, &flash).unwrap();
    b.store(0x01c41000, 4, 1).unwrap();
    b.store(0x01c41014, 4, 0xe01).unwrap();
    b.store(0x01c41050, 4, 8 | (3 << 8)).unwrap();
    b.store(0x01c41004, 4, (1 << 24) | 3).unwrap();
    assert_eq!(b.load(0x01c41044, 4).unwrap(), 0);
    for byte in [0x03, 0x3f, 0xff, 0xff] {
        spi_byte(&mut b, byte, true).unwrap();
    }
    assert_eq!(spi_byte(&mut b, 0, true).unwrap(), 0x79);
    assert_eq!(spi_byte(&mut b, 0, false).unwrap(), 0x35);
    assert_eq!(b.load(0x01c41044, 4).unwrap(), 0x35); // SPIEMU has no read side effect.
    assert_eq!(b.load(0x01c41040, 4).unwrap(), (1 << 31) | 0x35);
    assert_eq!(b.load(0x01c41010, 4).unwrap() & (1 << 8), 0);
    // Reset terminates a partial address and preserves the nonvolatile array.
    spi_byte(&mut b, 0x03, true).unwrap();
    spi_byte(&mut b, 0x12, true).unwrap();
    b.store(0x01c41000, 4, 0).unwrap();
    b.store(0x01c41000, 4, 1).unwrap();
    b.store(0x01c41014, 4, 0xe01).unwrap();
    b.store(0x01c41050, 4, 8 | (3 << 8)).unwrap();
    b.store(0x01c41004, 4, (1 << 24) | 3).unwrap();
    for byte in [0x0b, 0, 0, 0, 0] {
        spi_byte(&mut b, byte, true).unwrap();
    }
    assert_eq!(spi_byte(&mut b, 0, false).unwrap(), 0x35);
    // Unsupported erase/program commands cannot alter the caller's array.
    assert!(spi_byte(&mut b, 0x02, false).is_err());
}
#[test]
fn spi_flash_selection_buffer_and_format_are_not_fabricated() {
    let flash = vec![0xff; c674x::spi::FLASH_BYTES];
    let mut l2 = vec![0; L2_BYTES];
    let mut p = vec![0; L1_BYTES];
    let mut d = vec![0; L1_BYTES];
    let mut b = Machine::new(&mut l2, &mut p, &mut d).unwrap();
    assert!(b.attach_spi_flash(2, 0, &flash).is_err());
    assert!(b.attach_spi_flash(0, 2, &flash).is_err());
    assert!(b.attach_spi_flash(0, 0, &flash[..1024]).is_err());
    b.attach_spi_flash(0, 0, &flash).unwrap();
    b.store(0x01c41000, 4, 1).unwrap();
    b.store(0x01c41014, 4, 0xe01).unwrap();
    b.store(0x01c41050, 4, 8 | (3 << 8)).unwrap();
    b.store(0x01c41004, 4, (1 << 24) | 3).unwrap();
    assert!(b.store(0x01c4103c, 4, (1 << 16) | 0x03).is_err()); // CS0 inactive.
    spi_byte(&mut b, 0x03, true).unwrap();
    b.store(0x01c4103c, 4, (2 << 16) | (1 << 28)).unwrap();
    assert_eq!(b.load(0x01c41044, 4).unwrap(), 0xff);
    assert_ne!(b.load(0x01c41010, 4).unwrap() & (1 << 8), 0);
    b.store(0x01c41010, 4, 1 << 8).unwrap();
    assert_ne!(b.load(0x01c41040, 4).unwrap() & (1 << 31), 0);
    b.store(0x01c41050, 4, 16 | (3 << 8)).unwrap();
    assert!(spi_byte(&mut b, 0, true).is_err());
    b.store(0x01c41050, 4, (1 << 20) | 8 | (3 << 8)).unwrap();
    assert!(spi_byte(&mut b, 0, true).is_err());
}

#[test]
fn opaque_configuration_requires_reset_and_complete_matching_stream() {
    use c674x::configuration::ConfigurationPins;
    let mut flash = vec![0xff; c674x::spi::FLASH_BYTES];
    let expected = [0x91, 0xa2, 0xb3];
    flash[0x19..0x1c].copy_from_slice(&expected);
    let mut l2 = vec![0; L2_BYTES];
    let mut p = vec![0; L1_BYTES];
    let mut d = vec![0; L1_BYTES];
    let mut b = Machine::new(&mut l2, &mut p, &mut d).unwrap();
    let pins = ConfigurationPins {
        nconfig: 2,
        nstatus: 3,
        done: 5,
    };
    b.attach_spi_flash(0, 0, &flash).unwrap();
    b.attach_fpga_configuration(pins, &expected).unwrap();
    b.store(0x01c41000, 4, 1).unwrap();
    b.store(0x01c41014, 4, 0xe01).unwrap();
    b.store(0x01c41050, 4, 8 | (3 << 8)).unwrap();
    b.store(0x01c41004, 4, (1 << 24) | 3).unwrap();
    b.store(0x01e26010, 4, u32::MAX as u64 & !(1 << 2)).unwrap();
    assert_eq!(b.load(0x01e26020, 4).unwrap() & 0x28, 0); // nCONFIG low.
    b.store(0x01e26018, 4, 1 << 2).unwrap();
    assert_eq!(b.load(0x01e26020, 4).unwrap() & 0x28, 8); // nSTATUS only.
    for byte in [0x03, 0, 0, 0x19] {
        spi_byte(&mut b, byte, true).unwrap();
    }
    for _ in 0..2 {
        spi_byte(&mut b, 0, true).unwrap();
    }
    assert_eq!(b.load(0x01e26020, 4).unwrap() & 0x28, 8); // Truncation cannot complete.
    spi_byte(&mut b, 0, false).unwrap();
    assert_eq!(b.load(0x01e26020, 4).unwrap() & 0x28, 0x28);
    b.store(0x01e2601c, 4, 1 << 2).unwrap(); // Reset clears DONE.
    b.store(0x01e26018, 4, 1 << 2).unwrap();
    for byte in [0x03, 0, 0, 0x1a] {
        spi_byte(&mut b, byte, true).unwrap();
    }
    spi_byte(&mut b, 0, false).unwrap(); // Wrong stream holds nSTATUS and DONE low.
    assert_eq!(b.load(0x01e26020, 4).unwrap() & 0x28, 0);
}

#[test]
fn mcasp_emulation_control_and_buffer_writes_do_not_receive_samples() {
    fixture(|b| {
        b.store(0x01d00004, 4, u32::MAX as u64).unwrap();
        assert_eq!(b.load(0x01d00004, 4).unwrap(), 1); // SPRU041J PWRDEMU.FREE.
        b.store(0x01d0028c, 4, 0x1234).unwrap();
        assert_eq!(b.load(0x01d00080, 4).unwrap() & (1 << 5), 0);
        assert_eq!(b.load(0x01d0028c, 4).unwrap(), 0x1234); // Writable XRBUF alias.
        assert_eq!(b.load(0x01c01068, 4).unwrap(), 0);
        assert_eq!(b.interrupts(), 0);
    });
}

#[test]
fn mcasp_transmit_slot_snapshots_before_dma_refill_and_interrupt() {
    fixture(|b| {
        let base = 0x01d04000;
        b.store(base + 0x184, 4, 1).unwrap(); // One active transmit serializer.
        b.store(base + 0xbc, 4, 1 << 6).unwrap(); // Frame sync interrupt only.
        b.store(0x01800104, 4, 61 << 24).unwrap();
        b.store(0x00810000, 4, 0x12345678).unwrap();
        // Fixed source, one word, reload the same descriptor after each event.
        let p = [0, 0x00810000, 4 | 1 << 16, base + 0x2000, 0, 0x4080, 0, 1];
        for channel in [3, 4] {
            for (n, word) in p.into_iter().enumerate() {
                b.store(0x01c04000 + channel * 32 + n as u32 * 4, 4, word as u64)
                    .unwrap();
            }
        }
        // Serializer release creates an initial request while EDMA is disabled.
        b.store(base + 0xa0, 4, 0x1f00).unwrap();
        assert_ne!(b.load(base + 0x184, 4).unwrap() & 16, 0);
        assert_ne!(b.load(0x01c01000, 4).unwrap() & 8, 0);
        b.store(0x01c01030, 4, 8).unwrap();
        assert_eq!(b.load(base + 0x184, 4).unwrap() & 16, 0);
        for _ in 0..12 {
            b.tick().unwrap();
        }
        assert_eq!(b.load(base + 0xc0, 4).unwrap() & 0x60, 0);
        assert_eq!(b.interrupts() & (1 << 7), 0);
        // External clock moves the existing word, then DMA refills from RAM.
        b.store(0x00810000, 4, 0x87654321).unwrap();
        let slot = b.transmit_slot(1, true).unwrap();
        assert_eq!(slot.active, 2);
        assert_eq!(slot.words[1], 0x12345678);
        b.tick().unwrap();
        assert_ne!(b.interrupts() & (1 << 7), 0);
        b.store(base + 0xc0, 4, 1 << 6).unwrap();
        b.store(0x01800044, 4, 1 << 29).unwrap();
        assert_eq!(b.transmit_slot(1, false).unwrap().words[1], 0x87654321);
        b.tick().unwrap();
        assert_eq!(b.interrupts() & (1 << 7), 0);
    });
}

#[test]
fn mcasp_transmit_multiserializer_ready_reset_and_underrun() {
    fixture(|b| {
        for n in [1, 4] {
            b.store(0x01d00180 + n * 4, 4, 1).unwrap();
        }
        assert!(b.transmit_slot(0, true).is_err());
        b.store(0x01d000a0, 4, 0x1f00).unwrap();
        b.store(0x01d02000, 4, 11).unwrap();
        assert_ne!(b.load(0x01d000c0, 4).unwrap() & 32, 0);
        b.store(0x01d02000, 4, 29).unwrap();
        assert_eq!(b.load(0x01d000c0, 4).unwrap() & 32, 0);
        let slot = b.transmit_slot(0, true).unwrap();
        assert_eq!(slot.active, (1 << 1) | (1 << 4));
        assert_eq!((slot.words[1], slot.words[4]), (11, 29));
        b.store(0x01d000c0, 4, 32).unwrap(); // W1C does not fill XBUF.
        assert!(b.transmit_slot(0, false).is_err());
        assert_ne!(b.load(0x01d000c0, 4).unwrap() & 1, 0);
        b.store(0x01d000a0, 4, 0).unwrap();
        assert_eq!(b.load(0x01d00184, 4).unwrap() & 16, 0);
        assert!(b.transmit_slot(0, true).is_err());
        assert!(b.transmit_slot(2, true).is_err());
    });
}

#[test]
fn direct_event_inputs_are_independent_of_sticky_combiner_flags() {
    fixture(|b| {
        b.store(0x01800104, 4, 61 | (1 << 8)).unwrap(); // INT4 direct, INT5 combined.
        b.store(0x01800024, 4, 1 << 29).unwrap(); // EVTSET affects flags only.
        assert_eq!(b.interrupts() & 0x30, 0x20);
        b.intc.set_level(61, true).unwrap();
        assert_eq!(b.interrupts() & 0x30, 0x30);
        b.intc.set_level(61, false).unwrap();
        assert_eq!(b.interrupts() & 0x30, 0x20);
        assert_ne!(b.load(0x01800004, 4).unwrap() & (1 << 29), 0);
        b.store(0x01800044, 4, 1 << 29).unwrap();
        assert_eq!(b.interrupts() & 0x30, 0);
    });
}

#[test]
fn edma_multiword_array_services_one_mcasp_port_in_serializer_order() {
    fixture(|b| {
        for (n, value) in [17, 31, 53].into_iter().enumerate() {
            b.store(0x00810000 + n as u32 * 4, 4, value).unwrap();
        }
        for n in [1, 4, 7] {
            b.store(0x01d00180 + n * 4, 4, 1).unwrap();
        }
        let p = [
            (1 << 20) | 9 << 12,
            0x00810000,
            12 | 1 << 16,
            0x01d02000,
            24,
            0xffff,
            0,
            1,
        ];
        for (n, word) in p.into_iter().enumerate() {
            b.store(0x01c04020 + n as u32 * 4, 4, word as u64).unwrap();
        }
        b.store(0x01c01030, 4, 2).unwrap();
        // Initial XSRCLR event moves the entire multiword array through a
        // single device port; it does not touch DMA-port+4 or adjacent MMIO.
        b.store(0x01d000a0, 4, 0x1f00).unwrap();
        assert_eq!(b.load(0x01c01068, 4).unwrap(), 1 << 9);
        b.store(0x01c01028, 4, 2).unwrap();
        let slot = b.transmit_slot(0, true).unwrap();
        assert_eq!((slot.words[1], slot.words[4], slot.words[7]), (17, 31, 53));
        assert!(b.store(0x01d02004, 4, 0).is_err());
    });
}

#[test]
fn edma_multiword_receive_array_waits_for_all_serializers() {
    fixture(|b| {
        for n in [0, 3, 5] {
            b.store(0x01d00180 + n * 4, 4, 2).unwrap();
        }
        b.store(0x01d00060, 4, 31).unwrap();
        let p = [
            1 << 20,
            0x01d02000,
            12 | 1 << 16,
            0x00810000,
            24 << 16,
            0xffff,
            0,
            1,
        ];
        for (n, word) in p.into_iter().enumerate() {
            b.store(0x01c04000 + n as u32 * 4, 4, word as u64).unwrap();
        }
        b.store(0x01c01030, 4, 1).unwrap();
        b.receive_word(0, 5, 53).unwrap();
        b.receive_word(0, 0, 17).unwrap();
        assert_eq!(b.load(0x01c01068, 4).unwrap(), 0);
        b.receive_word(0, 3, 31).unwrap();
        assert_eq!(b.load(0x00810000, 4).unwrap(), 17);
        assert_eq!(b.load(0x00810004, 4).unwrap(), 31);
        assert_eq!(b.load(0x00810008, 4).unwrap(), 53);
        assert_eq!(b.load(0x01d00080, 4).unwrap() & 32, 0);
        assert_eq!(b.load(0x01c01068, 4).unwrap(), 1);
    });
}

#[test]
fn edma_link_uses_param_relative_address_and_ignores_upper_two_bits() {
    for link in [0x0060, 0x4060, 0x8060, 0xc060] {
        fixture(|b| {
            b.store(0x00810000, 4, 17).unwrap();
            let p = [1 << 20, 0x00810000, 4 | 1 << 16, 0x00811000, 0, link, 0, 1];
            for (n, word) in p.into_iter().enumerate() {
                b.store(0x01c04000 + n as u32 * 4, 4, word as u64).unwrap();
            }
            b.store(0x01c04060, 4, 8).unwrap();
            b.store(0x01c01030, 4, 1).unwrap();
            b.dma_event(0).unwrap();
            assert_eq!(b.load(0x00811000, 4).unwrap(), 17);
            assert_eq!(b.load(0x01c04000, 4).unwrap(), 8);
            assert_eq!(b.load(0x01c01068, 4).unwrap(), 1);
        });
    }
}

#[test]
fn mcasp_data_interrupt_edge_survives_immediate_dma_refill() {
    fixture(|b| {
        b.store(0x01d04184, 4, 1).unwrap();
        b.store(0x01d040bc, 4, 32).unwrap(); // XDATA, not frame-sync interrupt.
        b.store(0x01800104, 4, 61 << 24).unwrap();
        let p = [0, 0x00810000, 4 | 1 << 16, 0x01d06000, 0, 0x4080, 0, 1];
        for channel in [3, 4] {
            for (n, word) in p.into_iter().enumerate() {
                b.store(0x01c04000 + channel * 32 + n as u32 * 4, 4, word as u64)
                    .unwrap();
            }
        }
        b.store(0x01c01030, 4, 8).unwrap();
        b.store(0x01d040a0, 4, 0x1f00).unwrap();
        assert_eq!(b.load(0x01d040c0, 4).unwrap() & 32, 0);
        assert_ne!(b.interrupts() & 128, 0); // Initial buffer request edge.
        for _ in 0..3 {
            b.tick().unwrap();
        }
        assert_eq!(b.interrupts() & 128, 0);
        b.transmit_slot(1, false).unwrap();
        assert_eq!(b.load(0x01d040c0, 4).unwrap() & 32, 0);
        assert_ne!(b.interrupts() & 128, 0); // DMA must not erase AXINT.
        for _ in 0..3 {
            b.tick().unwrap();
        }
        assert_eq!(b.interrupts() & 128, 0);
    });
}

#[test]
fn mcasp_receive_slots_validate_before_latching_and_report_sync_and_overrun() {
    fixture(|b| {
        let mut slot = ReceiveSlot {
            active: 1 << 3,
            words: [0; 16],
        };
        slot.words[3] = 0x12345678;
        b.store(0x01d0018c, 4, 2).unwrap();
        assert!(b.receive_slot(0, true, &slot).is_err()); // still in reset
        b.store(0x01d00060, 4, 31).unwrap();
        b.store(0x01d0007c, 4, 1 << 6).unwrap();
        b.store(0x01800104, 4, 61 << 24).unwrap();
        slot.active |= 1 << 5; // unconfigured wire
        assert!(b.receive_slot(0, true, &slot).is_err());
        assert_eq!(b.load(0x01d00080, 4).unwrap(), 0);
        assert_eq!(b.load(0x01d0028c, 4).unwrap(), 0);
        slot.active = 1 << 3;
        b.receive_slot(0, true, &slot).unwrap();
        b.tick().unwrap();
        assert_ne!(b.interrupts() & 128, 0);
        assert_eq!(b.load(0x01d00080, 4).unwrap() & 0x61, 0x60);
        slot.words[3] = 0xabcdef00;
        b.receive_slot(0, false, &slot).unwrap();
        assert_eq!(b.load(0x01d00080, 4).unwrap() & 0x61, 0x61);
        assert_eq!(b.load(0x01d0028c, 4).unwrap(), 0xabcdef00);
        assert_eq!(b.load(0x01d00080, 4).unwrap() & 0x61, 0x41);
        b.store(0x01d00080, 4, 0x41).unwrap();
        b.tick().unwrap();
        assert_eq!(b.interrupts() & 128, 0);
        assert!(b.receive_slot(2, true, &slot).is_err());
        slot.active = 0;
        assert!(b.receive_slot(0, true, &slot).is_err());
    });
}
