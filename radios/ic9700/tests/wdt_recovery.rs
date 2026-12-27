//! Original vectors: MAIN reset retains the powered external board.
use hv_core::mmio::{Ctx, Device, GuestMem, testkit::Ram};
use ic9700::board::{Board, CS1_BASE};
use rza1::spi::SpiTarget;

#[test]
fn main_reset_keeps_external_parts_ram_and_wovf() {
    let mut b = Board::new(&[], 1_800_000_000, &[]);
    let mut ram = Ram::new(0x0c5fffc0, 32);
    let ctx = Ctx { now_ns: 10_000_000_000 };
    ram.write(0x0c5fffc0, b"no-init counter").unwrap();
    b.write(&ctx, CS1_BASE + 0x420, 4, 0x1234, &mut ram);
    b.parts.cpld.write(2, 1);
    b.parts.cpld.write(12, 0x40);
    b.parts.cpld.serial.requested16 = 0x2687;
    b.parts.dsp.set_reset(false);
    let first_dsp_byte = b.parts.dsp.transfer(ctx.now_ns, 0xff);
    assert_eq!(first_dsp_byte, 22);
    let w = &mut b.soc.dev.wdt;
    w.write(&ctx, 4, 2, 0x5a5f);
    w.write(&ctx, 2, 2, 0x5afe);
    w.write(&ctx, 0, 2, 0xa57f);
    w.read(&Ctx { now_ns: ctx.now_ns + 1_024_000 }, 0, 1);
    assert!(b.take_reset_request());
    b.main_watchdog_reset();
    assert_eq!(b.soc.dev.wdt.read(&ctx, 4, 1), 0xdf);
    assert_eq!(b.soc.dev.wdt.read(&ctx, 0, 1), 0x18);
    assert_eq!(b.parts.cpld.configs, 1);
    assert_eq!(b.parts.cpld.serial.requested16, 0x2687);
    assert_eq!(b.read(&ctx, CS1_BASE + 0x420, 4, &mut ram).unwrap().0, 0x1234);
    assert_eq!(b.parts.dsp.transfer(ctx.now_ns, 0xff), 0, "pending DSP frame survives (not the idle 0xff)");
    let mut word = [0; 15];
    ram.read(0x0c5fffc0, &mut word).unwrap();
    assert_eq!(&word, b"no-init counter");
}

#[cfg(not(feature = "subcpu-real"))]
#[test]
fn main_reset_does_not_cure_a_latched_sub_or_discard_a_partial_request() {
    let mut b = Board::new(&[], 0, &[]);
    b.parts.sub.request(10_000_000_000, false);
    for v in [0xfc, 0x06] { b.parts.sub.cpu_byte(v); }
    b.main_watchdog_reset();
    // No cold peer, no synthetic FB01, no reset of the pending transaction.
    for v in [0x20, 0xfe] { b.parts.sub.cpu_byte(v); }
    b.parts.sub.request(10_001_000_000, true);
    assert_eq!(b.parts.sub.frames, 1);
    b.parts.sub.request(10_002_000_000, false);
    for v in [0xfb, 2, 0xfe] { b.parts.sub.cpu_byte(v); }
    b.parts.sub.request(10_003_000_000, true);
    assert!(b.parts.sub.locked());
    b.main_watchdog_reset();
    assert!(b.parts.sub.locked(), "MAIN WDT must not repair a SUB bootloader lockout");
}
