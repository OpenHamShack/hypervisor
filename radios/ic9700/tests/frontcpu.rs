#![cfg(feature = "frontcpu-real")]
use ic9700::{
    frontpanel::{Config, FrontPanel, ROM, model},
    rl78g14::Machine,
};
use parts::fpctl::Reply;

fn healthy(f: &FrontPanel) {
    assert!(
        !f.failed(),
        "{:?} access={:?} overflow={}",
        f.machine.cpu,
        f.machine.hw.bad_access,
        f.machine.hw.overflow
    );
}
fn advance(f: &mut FrontPanel, t: &mut u64, ms: u64) -> Vec<u8> {
    let end = *t + ms * 1_000_000;
    let mut out = vec![];
    while *t < end {
        *t += 250_000;
        f.step(*t);
        healthy(f);
        while let Some(b) = f.take_byte(*t) {
            out.push(b);
        }
    }
    out
}
fn frames(wire: &[u8]) -> Vec<Vec<u8>> {
    let mut frames = vec![];
    let mut frame = vec![];
    let mut escaped = false;
    for &b in wire {
        match b {
            0xfe => {
                frame.clear();
                escaped = false
            }
            0xfd => {
                frames.push(frame.clone());
                frame.clear()
            }
            0xff => escaped = true,
            _ => {
                frame.push(if escaped { 0xf0 | b } else { b });
                escaped = false
            }
        }
    }
    frames
}
fn send(f: &mut FrontPanel, t: u64, body: &[u8]) {
    f.cpu_write(t, 0xfe);
    for &b in body {
        if b >= 0xfd {
            f.cpu_write(t, 0xff);
            f.cpu_write(t, b & 15)
        } else {
            f.cpu_write(t, b)
        }
    }
    f.cpu_write(t, 0xfd);
}
fn boot() -> (FrontPanel, u64) {
    let mut f = FrontPanel::new(Config::default());
    let mut t = 0;
    advance(&mut f, &mut t, 50);
    send(&mut f, t, &[0xf0]);
    advance(&mut f, &mut t, 70);
    (f, t)
}

fn mic_call(m: &mut Machine, entry: u32) {
    m.cpu.sp = 0xfe00;
    m.cpu.push(&mut m.hw, 0xfffff, 4);
    m.cpu.pc = entry;
    for _ in 0..10_000 {
        if m.cpu.pc == 0xfffff || m.cpu.fault.is_some() { break; }
        m.cpu.step(&mut m.hw);
    }
    assert_eq!(m.cpu.fault, None);
    assert_eq!(m.cpu.pc, 0xfffff);
}

#[test]
fn mic_ladder_boundaries_and_two_decode_filter_are_stock_instructions() {
    for code in 0u8..=255 {
        let mut m = Machine::new(ROM, [255; 4096]);
        m.hw.ram[0x2ed] = code; // FF1EC word: ADCR is left aligned, code in high byte
        m.hw.ram[0x2d2..0x2d4].fill(255); // previous decode invalid
        m.hw.ram[0x3ef] = 0xff; // preserve GPIO bits and sentinel held keys
        m.hw.ram[0x402..0x40a].copy_from_slice(&[0x67,0x80,0x90,0xa7,0xaf,0xc3,0xca,0xdc]);
        mic_call(&mut m, 0x32ca);
        assert_eq!(m.report()[0x11], 255, "first decode only remembers code={code}");
        mic_call(&mut m, 0x32ca);
        let mic = match code { 0..=30 => 0x80, 31..=38 => 0xc0, 39..=77 => 0x40, _ => 0 };
        let ext = match code {
            0x67..=0x80 => 0x20, 0x90..=0xa7 => 0x10,
            0xaf..=0xc3 => 8, 0xca..=0xdc => 4,
            79..=229 => 0x3c, // invalid gap retains prior keypad bits
            _ => 0,
        };
        assert_eq!(m.report()[0x11], mic | ext | 3, "code={code}");
    }
}

#[test]
fn mic_ptt_input_is_qualified_by_send_output_and_two_timer_ticks() {
    let mut m = Machine::new(ROM, [255; 4096]);
    m.hw.sfr[0x23] = 2; // PM3: P31 input, P30 output
    m.hw.pins[3] = 2; // inverted Q491 collector: contact closed
    mic_call(&mut m, 0x2d84);
    assert_eq!(m.hw.sfr[3] & 1, 1, "SEND inactive releases Q492");
    m.hw.ram[0x446] = 1;
    mic_call(&mut m, 0x3e5b);
    assert_eq!(m.report()[0x10] & 1, 0);
    m.hw.ram[0x446] = 2;
    mic_call(&mut m, 0x3e5b); // arms acquisition
    mic_call(&mut m, 0x3e5b); // reads P31
    assert_eq!(m.report()[0x10] & 1, 1);
    m.hw.ram[0x400] = 1; // FF300 = front out-reg02 SEND
    mic_call(&mut m, 0x2d84);
    assert_eq!(m.hw.sfr[3] & 1, 0);
    mic_call(&mut m, 0x3e5b);
    assert_eq!(m.report()[0x10] & 1, 0, "SEND cannot feed back as mic PTT");
    assert_eq!(m.hw.ram[0x446], 0);
}

#[test]
fn startup_register_defaults_match_the_verified_protocol_fixture() {
    // The earlier private protocol probe calls3cd3 before sampling inputs.
    // Execute those same bytes with the new decoder, without function hooks.
    let mut m = Machine::new(ROM, [255; 4096]);
    m.cpu.sp = 0xfe00;
    m.cpu.push(&mut m.hw, 0xfffff, 4);
    m.cpu.pc = 0x3cd3;
    for _ in 0..100_000 {
        if m.cpu.pc == 0xfffff || m.cpu.fault.is_some() {
            break;
        }
        m.cpu.step(&mut m.hw);
    }
    assert_eq!(m.cpu.fault, None);
    assert_eq!(m.cpu.pc, 0xfffff);
    assert_eq!(
        m.report(),
        model::FrontPanel::new(Config::default()).report()
    );
}

#[test]
fn reset_boot_wire_matches_reference_for_same_sensor_state() {
    let mut f = FrontPanel::new(Config::default());
    let mut t = 0;
    let startup = frames(&advance(&mut f, &mut t, 50));
    assert!(startup.contains(&vec![0xf0]));
    send(&mut f, t, &[0xf0]);
    let wire = frames(&advance(&mut f, &mut t, 70));
    assert_eq!(wire[0], vec![0xf1]);
    let full = wire.iter().find(|v| v.len() == 33 && v[0] == 0).unwrap();
    // PC33cf publishes mic ADC in12; earlier bounded protocol fixtures only
    // called3cd3. Supply the same sensor state to the independent reference.
    let mut reference = model::FrontPanel::new(Config::default());
    let mut reply = Reply::new();
    assert_eq!(f.report()[0x12], 254);
    assert_eq!(
        reference.byte_verb(0, "w", &["12", "fe"], &mut reply),
        Some(Ok(()))
    );
    for b in [0xfe, 0xf0, 0xfd] {
        reference.cpu_write(0, b);
    }
    let mut reference_wire = vec![];
    for ms in 0..10 {
        while let Some(b) = reference.take_byte(ms * 1_000_000) {
            reference_wire.push(b);
        }
    }
    let expected = frames(&reference_wire);
    assert_eq!(
        full,
        expected
            .iter()
            .find(|v| v.len() == 33 && v[0] == 0)
            .unwrap()
    );
    assert_eq!(f.report()[0x0d..0x12], [0; 5]);
    assert!(f.machine.cpu.instructions > 10_000);
}

#[test]
fn keys_encoders_touch_and_leds_run_through_devices() {
    let (mut f, mut t) = boot();
    f.key(t, 0x0d, 4, true);
    let wire = frames(&advance(&mut f, &mut t, 30));
    assert_ne!(f.report()[0x0d] & 16, 0);
    assert!(
        wire.iter()
            .any(|r| r.first() == Some(&0x0d) && r[1] & 16 != 0)
    );
    f.key(t, 0x0d, 4, false);
    advance(&mut f, &mut t, 30);
    assert_eq!(f.report()[0x0d] & 16, 0);
    f.key(t, 0x0e, 0, true);
    advance(&mut f, &mut t, 30);
    assert_ne!(f.report()[0x0e] & 1, 0);
    f.key(t, 0x0e, 0, false);
    advance(&mut f, &mut t, 30);
    assert_eq!(f.report()[0x0e] & 1, 0);
    let before = u16::from_be_bytes([f.report()[24], f.report()[25]]);
    f.knob(t, 24, 3);
    advance(&mut f, &mut t, 30);
    assert_eq!(
        u16::from_be_bytes([f.report()[24], f.report()[25]]),
        before.wrapping_add(3)
    );
    let before = f.report()[27];
    f.knob(t, 27, 1);
    advance(&mut f, &mut t, 30);
    assert_eq!(f.report()[27], before.wrapping_add(1));
    send(&mut f, t, &[0, 1]);
    advance(&mut f, &mut t, 30);
    f.touch_raw(t, Some((2200, 1800)));
    let wire = frames(&advance(&mut f, &mut t, 200));
    assert_eq!(f.report()[19], 1);
    assert_eq!(f.report()[20..24], [0x08, 0x98, 0x07, 0x08]);
    assert!(
        wire.iter()
            .any(|r| r.first() == Some(&0x13) && r.len() == 6)
    );
    f.touch_raw(t, None);
    advance(&mut f, &mut t, 120);
    assert_eq!(f.report()[20..24], [0x27, 0x0f, 0x27, 0x0f]);
    send(&mut f, t, &[0, 0]);
    advance(&mut f, &mut t, 30);
    f.touch(t, Some((200, 100)));
    advance(&mut f, &mut t, 200);
    let p = f.report();
    let x = u16::from_be_bytes([p[20], p[21]]);
    let y = u16::from_be_bytes([p[22], p[23]]);
    assert!(
        (x as i32 - 200).abs() <= 3 && (y as i32 - 100).abs() <= 3,
        "pixel {x},{y}; input {:?}; acquired {:02x?}; calibration {:02x?}",
        f.machine.hw.touch,
        &f.machine.hw.ram[0x54e..0x556],
        &f.machine.hw.ram[0x560..0x570]
    );
    f.touch(t, None);
    advance(&mut f, &mut t, 120);
    send(&mut f, t, &[1, 7, 0, 123]);
    advance(&mut f, &mut t, 30);
    assert_eq!(f.machine.hw.sfr[1] & 0xe0, 0xe0);
    assert_ne!(f.machine.hw.sfr[0x5a], 0);
}

fn calibration(flash: [u8; 4096]) -> ([u8; 16], Machine) {
    let mut m = Machine::new(ROM, flash);
    m.run_until(45_000_000);
    assert_eq!(m.cpu.fault, None);
    assert_eq!(m.hw.bad_access, None);
    (m.hw.ram[0x560..0x570].try_into().unwrap(), m)
}
#[test]
fn byte_exact_data_flash_validity_and_reset() {
    let erased = [255; 4096];
    let (defaults, _) = calibration(erased);
    let corners = [3601u16, 3301, 401, 3299, 3599, 601, 399, 599];
    let mut flash = erased;
    for (i, n) in corners.iter().enumerate() {
        flash[i * 2..i * 2 + 2].copy_from_slice(&n.to_be_bytes());
    }
    flash[16..32].copy_from_slice(&ROM[0x2ac8..0x2ad8]);
    flash[3000] = 0x42;
    let (valid, m) = calibration(flash);
    assert_ne!(valid, defaults);
    assert_eq!(m.hw.flash, flash);
    let expected = [
        corners[4], corners[0], corners[6], corners[2], corners[3], corners[1], corners[7],
        corners[5],
    ];
    for i in 0..8 {
        assert_eq!(&valid[2 * i..2 * i + 2], &expected[i].to_le_bytes());
    }
    for i in 16..32 {
        let mut corrupt = flash;
        corrupt[i] ^= 1;
        assert_eq!(calibration(corrupt).0, defaults);
    }
    let mut invalid = flash;
    invalid[0..2].copy_from_slice(&2047u16.to_be_bytes());
    assert_eq!(calibration(invalid).0, defaults);
    let (mut f, mut t) = boot();
    f.machine.hw.flash = flash;
    f.set_reset(t, true);
    advance(&mut f, &mut t, 20);
    assert!(!f.has_byte(t));
    assert_eq!(f.machine.hw.flash, flash);
    f.set_reset(t, false);
    advance(&mut f, &mut t, 50);
    assert_eq!(&f.machine.hw.ram[0x560..0x570], &valid);
    assert_eq!(f.machine.hw.flash, flash);
}

fn begin_calibration_save(m: &mut Machine, corners: [u16; 8]) {
    for (i, v) in corners.iter().enumerate() {
        m.hw.ram[0x572 + 2 * i..0x574 + 2 * i].copy_from_slice(&v.to_le_bytes());
    }
    m.cpu.psw &= !128;
    m.cpu.sp = 0xfe00;
    m.cpu.push(&mut m.hw, 0x4afb, 4);
    m.cpu.pc = 0x47f5;
}

#[test]
fn calibration_save_executes_serializer_and_rom_byte_services() {
    let mut m = Machine::new(ROM, [255; 4096]);
    m.run_until(50_000_000);
    let corners = [3601u16, 3301, 401, 3299, 3599, 601, 399, 599];
    begin_calibration_save(&mut m, corners);
    for _ in 0..100_000 {
        if m.cpu.pc == 0x4afb || m.cpu.fault.is_some() {
            break;
        }
        m.step_instruction();
    }
    assert_eq!(m.cpu.fault, None);
    assert_eq!(m.hw.bad_access, None);
    assert_eq!(m.cpu.pc, 0x4afb);
    for (i, v) in corners.iter().enumerate() {
        assert_eq!(&m.hw.flash[i * 2..i * 2 + 2], &v.to_be_bytes());
    }
    assert_eq!(&m.hw.flash[16..32], &ROM[0x2ac8..0x2ad8]);
    assert!(m.hw.flash[32..].iter().all(|&b| b == 255));
    assert_ne!(calibration(m.hw.flash).0, calibration([255; 4096]).0);
}

#[test]
fn calibration_replacement_reboots_at_each_mutating_rom_service_boundary() {
    // Execute the real serializer/library wrappers (47f5/46e3/474a/4b68).
    // Reset between completed synchronous model services, never claim a
    // physical erase/program can be interrupted atomically at these points.
    let old_corners = [3601u16, 3301, 401, 3299, 3599, 601, 399, 599];
    let new_corners = [3701u16, 3401, 501, 3399, 3699, 701, 499, 699];
    let mut flash = [255; 4096];
    for (i, v) in old_corners.iter().enumerate() {
        flash[2 * i..2 * i + 2].copy_from_slice(&v.to_be_bytes());
    }
    flash[16..32].copy_from_slice(&ROM[0x2ac8..0x2ad8]);
    flash[1023] = 0x35; // erased with block 0, outside the record
    flash[1024] = 0x53; // next block, must survive replacement
    flash[3000] = 0x42;
    let (old, mut m) = calibration(flash);
    let defaults = calibration([255; 4096]).0;
    assert_ne!(old, defaults);
    begin_calibration_save(&mut m, new_corners);
    let mut boundaries = vec![];
    for _ in 0..100_000 {
        if m.cpu.pc == 0x4afb || m.cpu.fault.is_some() {
            break;
        }
        let operation = if m.cpu.pc == 0xefff8 && matches!(m.cpu.reg(2), 3 | 4) {
            Some((
                m.cpu.reg(2),
                u16::from_le_bytes(m.hw.ext[0x800..0x802].try_into().unwrap()),
                u16::from_le_bytes(m.hw.ext[0x806..0x808].try_into().unwrap()),
            ))
        } else {
            None
        };
        m.step_instruction();
        if let Some(operation) = operation {
            assert_eq!(m.cpu.reg(2), 0, "service {operation:?}");
            boundaries.push((operation, m.hw.flash));
        }
    }
    assert_eq!((m.cpu.fault, m.hw.bad_access), (None, None));
    assert_eq!(m.cpu.pc, 0x4afb);
    assert_eq!(
        boundaries.iter().map(|b| b.0).collect::<Vec<_>>(),
        [(3, 0x1000, 1024), (4, 0x1000, 16), (4, 0x1010, 16),]
    );
    let erased = boundaries[0].1;
    assert!(erased[..1024].iter().all(|&b| b == 255));
    assert_eq!(calibration(erased).0, defaults);
    let coordinates_only = boundaries[1].1;
    for (i, v) in new_corners.iter().enumerate() {
        assert_eq!(&coordinates_only[2 * i..2 * i + 2], &v.to_be_bytes());
    }
    assert_eq!(coordinates_only[16..32], [255; 16]);
    assert_eq!(calibration(coordinates_only).0, defaults);
    let committed = boundaries[2].1;
    assert_eq!(&committed[16..32], &ROM[0x2ac8..0x2ad8]);
    let restored = calibration(committed).0;
    assert_eq!(restored, m.hw.ram[0x560..0x570]);
    assert_ne!(restored, old);
    assert_ne!(restored, defaults);
    for (_, bytes) in &boundaries {
        assert_eq!(&bytes[1024..], &flash[1024..]);
    }
}

#[test]
fn front_update_refused_without_flash_or_firmware_mutation() {
    let (mut f, mut t) = boot();
    let before = f.machine.hw.flash;
    send(&mut f, t, &[0, 2]);
    advance(&mut f, &mut t, 30);
    assert_eq!(f.machine.refused_updates, 1);
    assert_ne!(f.ctl()[0], 2);
    assert_eq!(f.machine.hw.flash, before);
}

#[test]
fn normal_uart_all_payloads_and_reserved_transmit_bytes() {
    let (mut f, mut t) = boot();
    for value in 0..=255u8 {
        send(&mut f, t, &[3, value]);
        advance(&mut f, &mut t, 5);
        assert_eq!(f.ctl()[3], value);
    }
    send(&mut f, t, &[0, 1]);
    advance(&mut f, &mut t, 30);
    for low in 0xfd..=0xffu8 {
        let raw = (0x0a00 | low as u16, 0x0600 | low as u16);
        f.touch_raw(t, Some(raw));
        let wire = advance(&mut f, &mut t, 200);
        assert!(wire.windows(2).any(|v| v == [0xff, low & 15]));
        assert_eq!(f.report()[20..24], [0x0a, low, 0x06, low]);
        f.touch_raw(t, None);
        advance(&mut f, &mut t, 120);
    }
}

#[test]
fn pots_return_to_the_requested_minimum_after_full_scale() {
    let (mut f, mut t) = boot();
    for value in [250, 251, 252, 253, 254, 255, 1, 200, 128, 100, 50, 2, 1] {
        f.pot(t, 0x1c, value);
        advance(&mut f, &mut t, 200);
        assert_eq!(
            f.report()[0x1c],
            value.min(254),
            "request {value}, ADC {:?}",
            &f.machine.hw.adc[4..8]
        );
    }
}

#[cfg(feature = "snapshot")]
#[test]
fn snapshot_retains_flash_cpu_devices_and_partial_ingress() {
    use hv_core::snapshot::{Result, State, Write};
    struct Bytes(Vec<u8>);
    impl Write for Bytes {
        fn bytes(&mut self, b: &[u8]) -> Result<()> {
            self.0.extend_from_slice(b);
            Ok(())
        }
    }
    let (mut a, mut t) = boot();
    a.machine.hw.flash[3000] = 0x42;
    for b in [0xfe, 3, 0xff] {
        a.cpu_write(t, b);
    }
    let mut saved = Bytes(vec![]);
    a.save(&mut saved).unwrap();
    let mut b = FrontPanel::new(Config::default());
    b.load(&mut &saved.0[..]).unwrap();
    for v in [0x0f, 0xfd] {
        a.cpu_write(t, v);
        b.cpu_write(t, v);
    }
    let mut u = t;
    assert_eq!(advance(&mut a, &mut t, 30), advance(&mut b, &mut u, 30));
    assert_eq!(a.report(), b.report());
    assert_eq!(a.ctl()[3], 255);
    assert_eq!(a.machine.hw.flash, b.machine.hw.flash);
    assert_eq!(b.machine.hw.flash[3000], 0x42);
}
