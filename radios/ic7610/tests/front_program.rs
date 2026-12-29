//! The Front CPU program as a real Main flash carries it (private; given as
//! `ICOM7610_FLASH`, a 16 MiB flash.bin). lzss.rs's own tests prove the
//! header search on invented images; this proves it on Icom's: one program
//! is found, quickly, and it runs on the RX210 model and talks to Main.
//!
//! Checked on releases 1.10, 1.30, 1.41, 1.42, 1.44 and 1.45 (29 Dec 2026):
//! each finds the same program the earlier fixed-offset reader decoded
//! (notes/ic7610-front-cpu.md, "Where the program lives").
use ic7610::{frontcpu::FrontCpu, lzss, rx210};
use std::time::{Duration, Instant};

#[test]
#[ignore = "requires ICOM7610_FLASH (a private Main flash.bin)"]
fn the_front_program_is_found_in_a_real_flash_and_runs() {
    let path = std::env::var_os("ICOM7610_FLASH").expect("ICOM7610_FLASH");
    let flash = std::fs::read(path).unwrap();
    let start = Instant::now();
    let program = lzss::front_program(&flash).unwrap();
    let took = start.elapsed();
    eprintln!("found in {took:?}");
    // The app searches once at start-up, twice counting its own check.
    assert!(took < Duration::from_secs(1), "header search took {took:?}");
    assert_eq!(program.len(), lzss::PROGRAM_BYTES);
    // Running it with nothing connected, it calls Main: the same short
    // frame again and again on TXD1 until Main answers (notes, "The chip
    // as the program uses it").
    let mut mcu = rx210::Mcu::new(rx210::Floating, &program);
    mcu.run_until(200_000_000);
    assert!(mcu.fault.is_none(), "{:?}", mcu.fault);
    let sent: Vec<u8> = mcu.hw.tx.iter().map(|(_, b)| *b).collect();
    assert!(sent.len() >= 6, "sent {sent:02x?}");
    assert_eq!(sent[..3], sent[3..6]);
}

const MS: u64 = 1_000_000;

/// The program's touch reports to Main, `FE 16 mode XH XL YH YL FD`
/// (notes, "Touch"), as (mode, x, y), with the rest of its traffic skipped.
fn touch_reports(f: &mut FrontCpu, now: u64) -> Vec<(u8, u16, u16)> {
    let mut sent = Vec::new();
    while let Some((_, b)) = f.take_tx(now) {
        sent.push(b);
    }
    sent.windows(8)
        .filter(|w| w[..2] == [0xfe, 0x16] && w[7] == 0xfd)
        .map(|w| (w[2], u16::from_be_bytes([w[3], w[4]]), u16::from_be_bytes([w[5], w[6]])))
        .collect()
}

/// Press at `at` for 300 ms and lift, returning what the program reported
/// with the pen down, and the time after it settles.
fn press(f: &mut FrontCpu, t: u64, at: (i32, i32)) -> (Vec<(u8, u16, u16)>, u64) {
    f.touch(t, Some(at));
    f.run_until(t + 300 * MS);
    let down = touch_reports(f, t + 300 * MS);
    f.touch(t + 300 * MS, None);
    f.run_until(t + 1_800 * MS);
    touch_reports(f, t + 1_800 * MS);
    (down, t + 1_800 * MS)
}

/// SET > Others > Touch Screen Calibration, driven the way Main drives it:
/// Main puts the program in calibration mode, the user touches four dots,
/// and the program stores what it read in its data flash through the FCU.
/// After a power cycle it reads the record back and uses it. Touching each
/// dot 16 pixels right of and below where it is drawn gives a calibration
/// that puts every later touch 16 pixels up and left of the finger, which
/// is what shows the record is the one in use.
#[test]
#[ignore = "requires ICOM7610_FLASH (a private Main flash.bin)"]
fn a_touch_calibration_is_stored_and_used_after_a_power_cycle() {
    let path = std::env::var_os("ICOM7610_FLASH").expect("ICOM7610_FLASH");
    let program = lzss::front_program(&std::fs::read(path).unwrap()).unwrap();
    let mut f = FrontCpu::new(&program);
    f.lines(0, true, true);
    let mut t = 300 * MS;
    f.run_until(t);
    touch_reports(&mut f, t);
    // Erased data flash: the built-in calibration, which the model's
    // nominal panel matches.
    let (down, next) = press(&mut f, t, (400, 240));
    assert!(down.iter().any(|&(_, x, y)| x.abs_diff(400) <= 1 && y.abs_diff(240) <= 1), "{down:?}");
    t = next;
    // Main's calibration-mode command; the program answers in kind.
    for b in [0xfe, 0x00, 0x01, 0xfd] {
        t += f.byte_ns();
        f.receive(t, b);
    }
    t += 50 * MS;
    f.run_until(t);
    assert!(touch_reports(&mut f, t).iter().all(|r| r.0 == 1), "not in calibration mode");
    // Main draws the dots 46 pixels in from each corner (seen on 1.45).
    for dot in [(54, 58), (745, 58), (54, 421), (745, 421)] {
        let (down, next) = press(&mut f, t, (dot.0 + 16, dot.1 + 16));
        assert!(down.iter().any(|r| r.0 == 1), "dot {dot:?}: {down:?}");
        t = next;
    }
    t += 1_000 * MS;
    f.run_until(t);
    assert!(f.mcu.hw.fcu.writes > 0, "nothing programmed");
    assert!(f.mcu.data_flash()[..32].iter().any(|&b| b != 0xff));
    assert_eq!(f.mcu.hw.fcu.rom_pe, 0, "asked for ROM programming");
    // Power off and on: the program reads the record at start-up.
    f.lines(t, false, true);
    t += 100 * MS;
    f.lines(t, true, true);
    t += 300 * MS;
    f.run_until(t);
    touch_reports(&mut f, t);
    let (down, _) = press(&mut f, t, (400, 240));
    assert!(down.iter().any(|&(_, x, y)| x.abs_diff(384) <= 2 && y.abs_diff(224) <= 2), "{down:?}");
}
