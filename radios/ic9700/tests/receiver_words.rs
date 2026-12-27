//! Synthetic, original protocol vectors only; no Icom images or captures.
use hv_core::mmio::{Ctx, testkit::Ram};
use ic9700::{board::Board, receiver_words as words};

fn send(b: &mut Board, bytes: &[u8]) {
    let now = u64::from(b.parts.sub.frames) * 2 * ic9700::subcpu::LOOP_NS;
    b.parts.sub.request(now, false);
    for &byte in bytes { b.parts.sub.cpu_byte(byte); }
    b.parts.sub.request(now, true);
    b.parts.sub.step(now + ic9700::subcpu::LOOP_NS);
}
fn rf(b: &mut Board, rx: usize, hz: u64) {
    let digits = format!("{hz:010}");
    let mut frame = vec![0xfc, (rx * 7) as u8];
    for pair in digits.as_bytes().chunks(2) { frame.push((pair[0] - b'0') * 16 + pair[1] - b'0'); }
    if rx == 1 { frame.push(0x10); } // SUB on
    frame.push(0xfe);
    send(b, &frame);
}
fn controls(b: &mut Board, rx: usize, mode: u32, passband: u32, sequence: u32) {
    let inputs = ic9700::adc_routing::allocation(core::array::from_fn(|r| words::rf_hz(&b.parts.sub, r)));
    for (r, input) in inputs.into_iter().enumerate() {
        b.parts.fpga.write(0x420 + r as u32 * 0x100,
            u32::from(input == Some(ic9700::adc_routing::Input::Rfb)) << 15);
    }
    b.parts.fpga.write(0x440 + rx as u32 * 0x100, passband);
    b.parts.fpga.write(0x444 + rx as u32 * 0x100, mode << 8);
    b.parts.fpga.write(0x73c, sequence);
}

#[test]
fn bcd_hz_all_bands_steps_and_independent_receivers() {
    let mut b = Board::new(&[], 0, &[]);
    b.soc.ungate_all();
    assert_eq!(words::rf_hz(&b.parts.sub, 0), None);
    let mut sequence = 0;
    for rx in 0..2 {
        for base in [145_234_567, 435_345_678, 1_296_456_789] {
            for step in [0, 1, 10, 1000, 100_000, 1_000_000] {
                let other = words::rf_hz(&b.parts.sub, 1-rx);
                rf(&mut b, rx, base + step);
                for (processing, mode, width) in [(0, 1, 2600), (12, 5, 15_000)] {
                    sequence = (sequence + 1) & 15;
                    let passband = if processing == 0 { (328 << 16) | 112 } // 200..2800 Hz
                                   else { 0x80000000 | (39 << 16) }; // 15 kHz
                    controls(&mut b, rx, processing, passband, sequence);
                    let unavailable = rx == 1 && other.is_some_and(|hz|
                        ic9700::adc_routing::allocation([Some(hz), Some(base + step)])[1].is_none());
                    assert_eq!(words::tuning(&b.parts, rx), Some(if unavailable { (0, 255) } else { (base + step, mode) }));
                    assert_eq!(words::resolved_if_width(&b.parts, rx), if unavailable { 0 } else { width });
                    assert_eq!(words::rf_hz(&b.parts.sub, 1-rx), other);
                }
            }
        }
    }
    assert_eq!(words::rf_hz(&b.parts.sub, 2), None);
}

#[test]
fn only_complete_frames_and_commits_drive_the_real_word_rf_feed() {
    let mut b = Board::new(&[], 0, &[]);
    b.soc.ungate_all();
    let mut ram = Ram::new(0, 0);
    b.rf_connect();
    b.parts.sub.request(0, false);
    for byte in [0xfc, 0, 0x01, 0x45, 0x23, 0x45, 0x67] { b.parts.sub.cpu_byte(byte); }
    assert_eq!(words::rf_hz(&b.parts.sub, 0), None);
    b.parts.sub.cpu_byte(0xfe);
    assert_eq!(words::rf_hz(&b.parts.sub, 0), None);
    b.parts.sub.request(0, true);
    assert_eq!(words::rf_hz(&b.parts.sub, 0), None, "foreground apply still pending");
    b.parts.sub.step(ic9700::subcpu::LOOP_NS);
    controls(&mut b, 0, 12, 0x80000000 | (29 << 16), 1);
    rf(&mut b, 1, 1_296_123_457);
    controls(&mut b, 1, 0, (328 << 16) | 112, 2);
    // Staged mode must not leak before a changed nibble.
    b.parts.fpga.write(0x444, 1 << 8);
    b.parts.fpga.write(0x73c, 2);
    b.rf_tick(&Ctx { now_ns: 100_000_000 }, &mut ram, true);
    let output: Vec<u8> = std::iter::from_fn(|| b.rf_out_take()).collect();
    let output = String::from_utf8(output).unwrap();
    assert!(output.contains("tune 0 145234567 5 145234567 48000 0 0\nif-filter 0 10000\n"), "{output}");
    assert!(output.contains("tune 1 1296123457 1 1296123457 48000 0 0\nif-filter 1 2600\n"), "{output}");
    b.parts.fpga.write(0x73c, 3);
    assert_eq!(words::tuning(&b.parts, 0).unwrap().1, 0);
    b.parts.fpga.configuration_reset();
    assert_eq!(words::mode(&b.parts.fpga, 0), None);
}

#[test]
fn invalid_frequency_and_unqualified_formats_do_not_invent_tuning() {
    let mut b = Board::new(&[], 0, &[]);
    b.soc.ungate_all();
    send(&mut b, &[0xfc, 0, 0x01, 0x4a, 0, 0, 0, 0xfe]);
    assert_eq!(words::rf_hz(&b.parts.sub, 0), None);
    rf(&mut b, 0, 145_000_001);
    controls(&mut b, 0, 99, 0xffffffff, 1);
    assert_eq!(words::mode(&b.parts.fpga, 0), None);
    #[cfg(not(feature = "guest-ohs"))]
    assert_eq!(words::tuning(&b.parts, 0), None, "unknown mode leaves stock CI-V fallback active");
    assert_eq!(words::if_width(&b.parts.fpga, 0), None);
    controls(&mut b, 0, 16, 0x80000000 | (39 << 16), 2);
    assert_eq!(words::mode(&b.parts.fpga, 0), Some(255), "missing codec cannot become analogue audio");
    controls(&mut b, 0, 12, 0x80000000, 3);
    assert_eq!(words::if_width(&b.parts.fpga, 0), None, "negative width is not valid");
}

#[test]
fn sub_frequency_starts_on_enable_and_survives_sub_off() {
    let mut b = Board::new(&[], 0, &[]);
    b.soc.ungate_all();
    send(&mut b, &[0xfc, 7, 4, 0x35, 0x12, 0x34, 0x56, 0xfe]);
    assert_eq!(words::rf_hz(&b.parts.sub, 1), None);
    send(&mut b, &[0xfc, 12, 0x10, 0xfe]);
    assert_eq!(words::rf_hz(&b.parts.sub, 1), Some(435_123_456));
    send(&mut b, &[0xfc, 12, 0, 0xfe]);
    assert_eq!(words::rf_hz(&b.parts.sub, 1), Some(435_123_456));
}

#[cfg(feature = "guest-ohs")]
#[test]
fn real_controls_override_ohs1_with_field_fallbacks() {
    use ic9700::guest_rx::*;
    let mut b = Board::new(&[], 0, &[]);
    b.soc.ungate_all();
    for (off, value) in [(MAIN_HZ, 435_000_001), (MAIN_MODE, 5), (MAIN_IF_WIDTH, 1234), (AF, 177)] {
        b.parts.fpga.write(off, value);
    }
    b.parts.fpga.write(0x73c, 1);
    assert_eq!(words::tuning(&b.parts, 0), Some((435_000_001, 5)));
    assert_eq!(words::resolved_if_width(&b.parts, 0), 1234);
    rf(&mut b, 0, 145_123_457);
    controls(&mut b, 0, 0, (328 << 16) | 112, 2);
    assert_eq!(words::tuning(&b.parts, 0), Some((145_123_457, 1)));
    assert_eq!(words::resolved_if_width(&b.parts, 0), 2600);
    assert_eq!(b.parts.fpga.guest_rx.af(0), 177);
    controls(&mut b, 0, 99, 0, 3);
    assert_eq!(words::tuning(&b.parts, 0), Some((145_123_457, 5)));
    assert_eq!(words::resolved_if_width(&b.parts, 0), 1234);
}

#[test]
fn guest_mmio_scif3_and_mailbox_tune_both_rf_receivers() {
    use ic9700::board::{CS1_BASE, CS2_BASE};
    use rza1::map;
    fn w(b: &mut Board, ram: &mut Ram, t: u64, addr: u32, size: u8, value: u32) {
        assert!(b.write(&Ctx { now_ns: t }, addr, size, value, ram).is_some());
    }
    fn run(b: &mut Board, ram: &mut Ram, t: &mut u64, until: u64) {
        while let Some(event) = b.next_event_ns().filter(|&event| event <= until) {
            *t = (*t).max(event);
            b.run_due(&Ctx { now_ns: *t }, ram);
        }
        *t = until;
        b.run_due(&Ctx { now_ns: *t }, ram);
    }
    let mut b = Board::new(&[], 0, &[]);
    b.soc.ungate_all();
    let mut ram = Ram::new(map::RAM_BASE, 0x1000);
    let mut t = 0;
    let scif = map::SCIF0_BASE + 3 * map::SCIF_STRIDE;
    let psr5 = map::GPIO_BASE + 0x100 + 20;
    for (addr, size, value) in [
        (CS2_BASE + 2, 1, 1), (CS2_BASE + 2, 1, 0), (CS2_BASE + 2, 1, 1),
        (CS2_BASE + 12, 1, 0x40), (CS2_BASE + 12, 1, 0),
        (scif, 2, 0x80), (scif + 4, 1, 7),
        (psr5, 4, 0x0068_0068), // request/send-now idle, NRST released
        (map::GPIO_BASE + 0x300 + 20, 2, 0x716),
        // Stock's port-5 mux, P5_3 on TxD3 for the request: PFC5, PFCAE5,
        // PIPC5, PMC5 (the board only delivers bytes the pins carry).
        (map::GPIO_BASE + 0x500 + 20, 2, 0x0300), (map::GPIO_BASE + 0xa00 + 20, 2, 0x011f),
        (map::GPIO_BASE + 0x4200 + 20, 2, 0x031f), (map::GPIO_BASE + 0x400 + 20, 2, 0x031f),
        (psr5, 4, 0x0020_0000), (scif + 8, 2, 0x20),
    ] { w(&mut b, &mut ram, t, addr, size, value); }
    let mut frame = vec![0xfc, 0];
    for (rx, hz) in [(0, 145_234_567u64), (1, 1_296_123_457)] {
        let digits = format!("{hz:010}");
        for pair in digits.as_bytes().chunks(2) { frame.push((pair[0] - b'0') * 16 + pair[1] - b'0'); }
        if rx == 0 { frame.extend([0, 0x78]); }
    }
    frame.extend([0x10, 0xfe]);
    for byte in frame {
        w(&mut b, &mut ram, t, scif + 12, 1, u32::from(byte));
        let end = t + b.soc.dev.scif[3].byte_time_ns();
        run(&mut b, &mut ram, &mut t, end);
    }
    w(&mut b, &mut ram, t, scif + 8, 2, 0);
    for (addr, value) in [(0x400, 0x0317), (0xa00, 0x0117), (0x4200, 0x0317)] {
        w(&mut b, &mut ram, t, map::GPIO_BASE + addr + 20, 2, value); // P5_3 back to the port
    }
    w(&mut b, &mut ram, t, psr5, 4, 0x0020_0020);
    let end = t + ic9700::subcpu::LOOP_NS;
    run(&mut b, &mut ram, &mut t, end);
    // Fetch the sub-CPU reply through the real receive side of SCIF3.
    w(&mut b, &mut ram, t, psr5, 4, 0x0008_0000);
    let mut reply = Vec::new();
    for _ in 0..200 {
        w(&mut b, &mut ram, t, scif + 8, 2, 0x10);
        let end = t + 10_000;
        run(&mut b, &mut ram, &mut t, end);
        w(&mut b, &mut ram, t, scif + 8, 2, 0);
        while b.read(&Ctx { now_ns: t }, scif + 0x1c, 2, &mut ram).unwrap().0 & 31 != 0 {
            reply.push(b.read(&Ctx { now_ns: t }, scif + 0x14, 1, &mut ram).unwrap().0 as u8);
        }
        let fsr = b.read(&Ctx { now_ns: t }, scif + 0x10, 2, &mut ram).unwrap().0;
        w(&mut b, &mut ram, t, scif + 0x10, 2, fsr & !3);
        if reply.last() == Some(&0xfe) { break; }
    }
    assert_eq!(reply.len(), 55);
    assert_eq!(reply.last(), Some(&0xfe));
    w(&mut b, &mut ram, t, psr5, 4, 0x0008_0008);
    for (off, value) in [
        (0x440, 0x80000000 | (29 << 16)), (0x444, 12 << 8),
        (0x540, (328 << 16) | 112), (0x544, 0),
        (0x520, 1 << 15), // 23 cm shares RFB while MAIN uses VHF/RFA.
        (0x800, 0x20), (0x804, 145_200_000), (0x808, 500),
        (0xc00, (1 << 30) | 0x20), (0xc04, 1_296_000_000), (0xc08, 500),
        (0x73c, 1),
    ] { w(&mut b, &mut ram, t, CS1_BASE + off, 4, value); }
    b.rf_connect();
    b.rf_tick(&Ctx { now_ns: t }, &mut ram, true);
    let output: Vec<u8> = std::iter::from_fn(|| b.rf_out_take()).collect();
    let output = String::from_utf8(output).unwrap();
    // Control 0x20: averaging 1, speed 0 (29 rows a second, measured).
    assert!(output.contains("tune 0 145234567 5 145200000 50000 1 29\nif-filter 0 10000\n"), "{output}");
    assert!(output.contains("tune 1 1296123457 1 1296000000 50000 1 29\nif-filter 1 2600\n"), "{output}");
}

#[test]
fn frequency_readback_tracks_applied_rf_requests_not_mailbox_or_scope_writes() {
    use ic9700::board::CS1_BASE;
    let mut b = Board::new(&[], 0, &[]);
    b.soc.ungate_all();
    let mut ram = Ram::new(0, 0);
    let ctx = Ctx { now_ns: 0 };
    let read = |b: &mut Board, off, size| b.read(&ctx, CS1_BASE + off, size, &mut ram).unwrap().0;
    let mut read = read;
    assert_eq!(read(&mut b, 0x720, 4), 0);
    assert_eq!(read(&mut b, 0x724, 4), 0);
    for (main, sub) in [(144_481_000, 435_123_456), (144_479_000, 1_296_123_457),
                        (145_550_000, 435_123_457), (145_450_000, 145_123_456)] {
        rf(&mut b, 0, main);
        rf(&mut b, 1, sub);
        for (off, hz) in [(0x720, main as u32), (0x724, sub as u32)] {
            b.parts.fpga.write(off, 123); // Never a substitute for RF tuning.
            b.parts.fpga.write(0x420, 999);
            b.parts.fpga.write(0x804, 100_000_000);
            b.parts.fpga.write(0x73c, 1);
            assert_eq!(read(&mut b, off, 4), hz);
            assert_eq!(read(&mut b, off + 1, 1), hz >> 8 & 255);
            assert_eq!(read(&mut b, off + 2, 2), hz >> 16);
        }
    }
    // Complete packet still waits for the RF controller's foreground pass.
    b.parts.sub.request(1_000_000_000, false);
    for byte in [0xfc, 2, 0x60, 0xfe] { b.parts.sub.cpu_byte(byte); }
    b.parts.sub.request(1_000_000_000, true);
    assert_eq!(read(&mut b, 0x720, 4), 145_450_000);
    b.parts.sub.step(1_000_000_000 + ic9700::subcpu::LOOP_NS);
    assert_eq!(read(&mut b, 0x720, 4), 145_600_000);
    send(&mut b, &[0xfc, 12, 0, 0xfe]);
    assert_eq!(read(&mut b, 0x724, 4), 145_123_456, "SUB-off retains its last LO readback");
    send(&mut b, &[0xfc, 0, 0x0a, 0xfe]);
    assert_eq!(read(&mut b, 0x720, 4), 0, "malformed BCD cannot become frequency");
}
