//! Original PCM -> Board -> CPLD receive-wire regressions. No firmware.
//! Wire assignment: E1.50 200fbf44/200fbf88; model limits in ic9700-dxfmt.md.
use hv_core::mmio::{Ctx, testkit::Ram};
use ic9700::{audio::Config, board::{Board, CS1_BASE, CS2_BASE}};

fn rig() -> (Box<Board>, Ram) {
    let mut board = Box::new(Board::new(&[], 0, &[]));
    board.parts.audio.set_config(Config::SILENT);
    (board, Ram::new(0, 0))
}

fn write(board: &mut Board, mem: &mut Ram, addr: u32, value: u32) {
    let size = if (CS2_BASE..CS2_BASE + 16).contains(&addr) { 1 } else { 4 };
    board.write(&Ctx { now_ns: 0 }, addr, size, value, mem).unwrap();
}

fn modes(board: &mut Board, mem: &mut Ram, mode: [u8; 2], sequence: u32) {
    for (rx, mode) in mode.into_iter().enumerate() {
        let offset = rx as u32 * 0x100;
        write(board, mem, CS1_BASE + 0x400 + offset, 1 << 22);
        write(board, mem, CS1_BASE + 0x444 + offset, u32::from(mode) << 8);
    }
    write(board, mem, CS1_BASE + 0x73c, sequence);
}

fn tone(board: &mut Board, rx: usize, hz: u32) {
    let pcm: Vec<_> = (0..8000).map(|n|
        ((std::f64::consts::TAU * f64::from(hz) * f64::from(n) / 48_000.).sin() * 10_000.) as i16
    ).collect();
    board.parts.audio.rf_audio_for(rx, 48_000, &pcm);
}

fn pins(board: &mut Board, mem: &mut Ram, ns: u64) -> u32 {
    board.read(&Ctx { now_ns: ns }, CS2_BASE + 4, 1, mem).unwrap().0 & 12
}

#[test]
fn configuration_reset_reacquires_both_wires_even_when_mode_is_restored_before_poll() {
    let (mut board, mut mem) = rig();
    write(&mut board, &mut mem, CS2_BASE + 2, 1);
    write(&mut board, &mut mem, CS2_BASE + 12, 64);
    modes(&mut board, &mut mem, [4, 5], 1);
    tone(&mut board, 0, 2295); // normal space
    tone(&mut board, 1, 2125); // reverse space
    assert_eq!(pins(&mut board, &mut mem, 0), 12);
    assert_eq!(pins(&mut board, &mut mem, 20_000_000), 0);

    // No CPLD read while parameters are absent: mode-change detection in
    // Receiver::read alone cannot see this configuration reset.
    write(&mut board, &mut mem, CS2_BASE + 2, 0);
    write(&mut board, &mut mem, CS2_BASE + 2, 1);
    write(&mut board, &mut mem, CS2_BASE + 12, 64);
    modes(&mut board, &mut mem, [4, 5], 1);
    assert_eq!(pins(&mut board, &mut mem, 21_000_000), 12, "discard old space decisions");
    assert_eq!(pins(&mut board, &mut mem, 41_000_000), 0, "live sources reacquire");
    assert_eq!(board.parts.audio.rx_words, [0; 6], "no SSIF clocks needed");
    assert_eq!(board.parts.audio.speaker(), (0, 0));
    assert_eq!(board.parts.audio.tx_words, [0; 6]);
}

#[test]
fn wires_keep_receivers_polarities_source_loss_and_mode_gates_independent() {
    let (mut board, mut mem) = rig();
    for rx in 0..2 {
        board.parts.audio.set_af(rx, 0);
        board.parts.audio.set_gate(rx, false);
        tone(&mut board, rx, 2295);
    }
    modes(&mut board, &mut mem, [4, 5], 1);
    assert_eq!(pins(&mut board, &mut mem, 0), 12);
    assert_eq!(pins(&mut board, &mut mem, 20_000_000), 8);
    board.parts.audio.rf_off_for(0);
    assert_eq!(pins(&mut board, &mut mem, 21_000_000), 12);
    tone(&mut board, 0, 2295);
    assert_eq!(pins(&mut board, &mut mem, 22_000_000), 12);
    assert_eq!(pins(&mut board, &mut mem, 42_000_000), 8);
    modes(&mut board, &mut mem, [4, 4], 2);
    assert_eq!(pins(&mut board, &mut mem, 43_000_000), 8);
    assert_eq!(pins(&mut board, &mut mem, 63_000_000), 0);
    modes(&mut board, &mut mem, [12, 4], 3);
    assert_eq!(pins(&mut board, &mut mem, 64_000_000), 4, "FM cannot supply an RTD space");
    board.parts.audio.rf_off_for(1);
    assert_eq!(pins(&mut board, &mut mem, 65_000_000), 12);
    assert_eq!(board.parts.audio.rx_words, [0; 6]);
    assert_eq!(board.parts.audio.speaker(), (0, 0));
    assert_eq!(board.parts.audio.tx_words, [0; 6]);
}
