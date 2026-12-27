#![cfg(feature = "fpga-trace")]
use hv_core::mmio::{Ctx, testkit::Ram};
use ic9700::{board::{Board, CS1_BASE, CS2_BASE}, regrank};

#[test]
fn census_has_first_context_per_direction_and_no_register_payloads() {
    let mut b = Board::new(&[], 0, &[]);
    let mut ram = Ram::new(0, 0);
    let ctx = Ctx { now_ns: 0 };
    for (addr, size, pc, phase) in [(CS1_BASE + 0x400, 4, 0x20001234, 1),
        (CS1_BASE + 0x401, 1, 0x20005678, 4), (CS2_BASE + 4, 1, 0x20009876, 2)] {
        b.write(&ctx, addr, size, 0xdeadcafe, &mut ram).unwrap();
        regrank::context(&mut b, pc, addr, size, true, phase);
    }
    b.read(&ctx, CS1_BASE + 0x400, 2, &mut ram).unwrap();
    regrank::context(&mut b, 0x2000abcd, CS1_BASE + 0x400, 2, false, 3);
    let mut out = vec![0; regrank::BYTES];
    assert_eq!(regrank::dump(&b, 100, 42, 4, &mut out), out.len());
    assert_eq!(&out[..8], b"IHRK\x02\0\x10\0");
    let row = |index: usize, direction: usize| &out[32 + (index * 2 + direction) * 16..][..16];
    assert_eq!(row(0x100, 1), &[0, 4, 0, 4, 2, 0, 0, 0, 0x34, 0x12, 0, 0x20, 1, 4, 1, 1]);
    assert_eq!(&row(0x100, 0)[12..], &[3, 2, 0, 1]);
    assert_eq!(&row(1026, 1)[12..], &[2, 1, 1, 1]);
    assert_eq!(row(1027, 0), &[6, 0, 0, 8, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
    assert!(!out.windows(4).any(|w| w == 0xdeadcafeu32.to_le_bytes()));
    b.parts.fpga.configuration_reset();
    let f = b.parts.fpga.accesses.first[0x100][1];
    assert_eq!((f.pc, f.width, f.phase), (0x20001234, 4, 1));
    b.parts.fpga.accesses.counts[0x100].writes = u32::MAX;
    b.parts.fpga.write(0x400, 0);
    assert_eq!(b.parts.fpga.accesses.counts[0x100].writes, u32::MAX);
}
