//! Host behaviour for the exact buffer used by the exclusive RAM observer.
#[path = "../../../hv/src/dstargate_buffer.rs"]
mod buffer;
use buffer::{Capture, Row, relevant};

#[test]
fn preserves_order_and_counts_only_adjacent_identical_stores() {
    let mut c = Capture::<4>::new();
    let a = Row::store(0, 0x08000000, 1, 0x33);
    let b = Row::store(0, 0x04000444, 4, 0x1000);
    c.push(a); c.push(a); c.push(b); c.push(a);
    assert_eq!(c.len, 3);
    assert_eq!(c.rows[0].count, 2);
    assert_eq!(c.rows[1], b);
    assert_eq!(c.rows[2], a);
}

#[test]
fn overflow_latches_until_an_explicit_new_capture() {
    let mut c = Capture::<1>::new();
    c.push(Row::store(0, 0x04000404, 4, 0x38000));
    c.push(Row::store(0, 0x04000680, 4, 1));
    assert!(c.overflow);
    assert_eq!(c.len, 1);
    c.clear();
    assert!(!c.overflow);
    assert_eq!(c.len, 0);
}

#[test]
fn wire_frames_and_dma_origin_cannot_coalesce_with_cpu_stores() {
    let mut c = Capture::<4>::new();
    let cpu = Row::store(0, 0x04000680, 4, 1);
    c.push(cpu);
    c.push(Row::store(1, cpu.address, cpu.size, 1));
    let frame = Row::bytes(2, &[3, 0x77, 0, 0xff]).unwrap();
    c.push(frame); c.push(frame);
    assert_eq!(c.len, 3);
    assert_eq!(c.rows[2].count, 2);
    assert_eq!(c.rows[2].data[..4], [3, 0x77, 0, 0xff]);
    assert!(Row::bytes(2, &[0; 49]).is_none());
}

#[test]
fn observation_covers_unaligned_overlapping_sinks_and_all_ssif_channels() {
    for address in [0x04000680, 0x04000683, 0x08000000, 0xe8200128,
                    0xe820b000, 0xe820d824, 0xfcfe1018, 0xfcfe3128] {
        assert!(relevant(address, 1), "{address:x}");
    }
    assert!(relevant(0x03ffffff, 4));
    assert!(relevant(0xe820afff, 4));
    assert!(!relevant(0x20000000, 4));
    assert!(!relevant(0xe800c804, 1)); // MOSI observer owns SPI data
}
