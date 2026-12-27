use c55x::{
    board::DSP_NRESET,
    exec::{BootError, BootTable},
    peer::{Error, Peer, Progress, SLICE},
};

// Original synthetic boot table: vector + public TI IDLE instruction.
fn loader() -> Vec<u8> {
    [
        0x09aau16,
        0,
        0x400,
        4,
        1,
        1,
        0x352c,
        7 << 7,
        0x3534,
        1,
        0x3538,
        0x5a,
        2,
        0,
        0x7f80,
        0,
        0x400,
        2,
        0,
        0x200,
        0x7a00,
        0x000c,
        0,
    ]
    .iter()
    .flat_map(|word| word.to_be_bytes())
    .collect()
}

#[test]
fn prefix_keeps_strict_parser_and_excludes_flash_tail() {
    let table = loader();
    let mut flash = table.clone();
    flash.extend_from_slice(&[0xff; 100]);
    let (_, used) = BootTable::prefix(&flash).unwrap();
    assert_eq!(used, table.len());
    assert_eq!(BootTable::parse(&flash).err(), Some(BootError::Trailing));
    for end in 0..table.len() {
        assert!(BootTable::prefix(&table[..end]).is_err());
    }
    assert!(matches!(
        Peer::from_flash(&flash),
        Err(Error::ImageMismatch)
    ));
}

#[test]
fn held_reset_idle_zero_cost_and_transmit_refusal() {
    let table = loader();
    let mut peer = Peer::new(&table, &table).unwrap();
    assert_eq!(peer.run(u32::MAX), Ok(Progress::Reset));
    assert_eq!(peer.stats().steps, 0);
    peer.control(DSP_NRESET).unwrap();
    assert_eq!(peer.run(u32::MAX), Ok(Progress::Idle));
    assert_eq!(peer.stats().steps, 1);
    for _ in 0..100 {
        assert_eq!(peer.run(SLICE), Ok(Progress::Idle));
    }
    assert_eq!(peer.stats().steps, 1);
    assert_eq!(peer.transfer(0x10), Ok(0x5a));
    assert_eq!(peer.transfer(0x77), Err(Error::TransmitRefused));
    assert_eq!(peer.stats().clocks, 1); // TX opcode never reached the DSP.
    assert_eq!(peer.transfer(0xff), Err(Error::TransmitRefused));
    assert_eq!(peer.run(SLICE), Err(Error::TransmitRefused));
    peer.control(0).unwrap();
    peer.control(DSP_NRESET).unwrap();
    assert_eq!(peer.fault(), None);
    assert_eq!(peer.run(SLICE), Ok(Progress::Idle));
}

#[test]
fn i2s_state_reads_through_to_the_bus_for_both_ports_and_rejects_others() {
    // c5517-usage-survey task (14 Dec 2026): hv's dsplink_trace polls
    // Peer::i2s_state on every RSPI0 wire byte to tell whether the
    // executing DSP's I2S0/I2S2 registers ever change outside DV/DD.
    // No image-specific behaviour is needed to check the delegation
    // itself, so the same synthetic boot table as the other peer tests
    // is enough.
    let table = loader();
    let peer = Peer::new(&table, &table).unwrap();
    assert_eq!(peer.i2s_state(0), Some((0, 0, 0)));
    assert_eq!(peer.i2s_state(1), Some((0, 0, 0)));
    assert_eq!(peer.i2s_state(2), None);
}

#[test]
fn slices_yield_and_wire_exhaustion_is_sticky() {
    let mut table = loader();
    // B L7 -2 (self loop), from TI SPRU374G, replacing synthetic IDLE.
    let code = table.len() - 6;
    table[code..code + 4].copy_from_slice(&[0x4a, 0x7e, 0x4a, 0x7e]);
    let mut peer = Peer::new(&table, &table).unwrap();
    peer.control(DSP_NRESET).unwrap();
    assert_eq!(peer.run(u32::MAX), Ok(Progress::Yield));
    assert_eq!(peer.stats().steps, u64::from(SLICE));
    assert_eq!(peer.stats().max_slice, SLICE);
    assert_eq!(peer.transfer(0xff), Err(Error::WireBeforeReady));
    let packets = peer.stats().steps;
    assert_eq!(peer.run(1), Err(Error::WireBeforeReady));
    assert_eq!(peer.stats().steps, packets);
    assert_eq!(peer.flash_counts(), (0, 0, 0));
}

#[test]
fn bad_envelopes_stop_before_wire_and_voice_body_is_not_an_opcode() {
    let table = loader();
    for bytes in [&[1][..], &[0x31], &[0, 0xff, 2, 0x77], &[2, 0, 0]] {
        let mut peer = Peer::new(&table, &table).unwrap();
        peer.control(DSP_NRESET).unwrap();
        peer.run(SLICE).unwrap();
        let mut error = None;
        for &byte in bytes {
            if let Err(e) = peer.transfer(byte) {
                error = Some(e);
                break;
            }
        }
        assert_eq!(error, Some(Error::FramingRefused));
        assert_eq!(peer.run(1), Err(Error::FramingRefused));
    }
    let mut peer = Peer::new(&table, &table).unwrap();
    peer.control(DSP_NRESET).unwrap();
    peer.run(SLICE).unwrap();
    for byte in [3, 0x70, 0x77, 0xff] {
        peer.transfer(byte).unwrap();
    }
    assert_eq!(peer.fault(), None);
}
