#![cfg(feature = "fpga-real")]
//! Original bus stimuli: no firmware or coefficient fixtures.
use ic9700::fpga_real::{Machine, Register};
use nios2::{Bus, Fault};

#[test]
fn all_memory_ends_accept_the_last_lane_and_fault_past_it() {
    for mut m in [Machine::system(), Machine::dsp()] {
        let base = m.cpu.pc;
        let len = if base == 0x01000000 { 0x40000 } else { 0x20000 };
        for (start, len) in [(base, len), (base | 0x80000000, len),
                            (0x81180000, 0x400), (0x800c0000, 0x800)] {
            let end = start + len;
            m.hw.write(end - 4, 4, 0x12345678).unwrap();
            m.hw.write(end - 1, 1, 0xab).unwrap();
            m.hw.write(end - 2, 2, 0xcdef).unwrap();
            assert_eq!(m.hw.read(end - 4, 4), Ok(0xcdef5678));
            assert_eq!(m.hw.read(end - 1, 1), Ok(0xcd));
            assert_eq!(m.hw.read(end, 1), Err(Fault::Bus(end)));
            assert_eq!(m.hw.write(end, 1, 1), Err(Fault::Bus(end)));
            // These used to index beyond the mailbox arrays and panic.
            assert_eq!(m.hw.read(end - 1, 4), Err(Fault::Alignment(end - 1)));
            assert_eq!(m.hw.write(end - 1, 4, 0), Err(Fault::Alignment(end - 1)));
            assert_eq!(m.hw.read(end - 4, 4), Ok(0xcdef5678));
        }
        assert_eq!(m.hw.writes, 0, "faulting accesses never enter the fabric stream");
    }
}

#[test]
fn invalid_widths_and_unmapped_stores_have_no_fabric_effect() {
    let mut m = Machine::system();
    for a in [0x811803ff, 0x800c07ff, 0x81500000, 0x8008ffff, u32::MAX] {
        for n in [0, 3, 5, 255] {
            assert_eq!(m.hw.read(a, n), Err(Fault::Bus(a)));
            assert_eq!(m.hw.write(a, n, u32::MAX), Err(Fault::Bus(a)));
        }
    }
    for a in [0, 0x81302000, 0x81405000, 0x81510000, 0x80090000] {
        assert_eq!(m.hw.write(a, 4, u32::MAX), Err(Fault::Bus(a)));
    }
    assert_eq!((m.hw.writes, m.hw.stream_n, m.hw.ports_refused, m.hw.tx_refused), (0, 0, 0, 0));
    m.hw.visit_writes(|_, _| panic!("faulting store entered the address census"));
}

#[test]
fn partial_register_stores_and_read_only_status_use_little_endian_lanes() {
    let mut m = Machine::dsp();
    // Receiver, DSP engine/lookup storage and inert peripheral controls.
    for a in [0x81500014, 0x81508014, 0x80080000, 0x80081000, 0x010c1180] {
        m.hw.write(a, 4, 0x12345678).unwrap();
        m.hw.write(a + 1, 1, 0xab).unwrap();
        assert_eq!(m.hw.read(a, 4), Ok(0x1234ab78));
        m.hw.write(a + 2, 2, 0xcdef).unwrap();
        assert_eq!(m.hw.read(a, 4), Ok(0xcdefab78));
        for lane in 0..4 {
            assert_eq!(m.hw.read(a + lane, 1), Ok((0xcdefab78 >> (8 * lane)) & 255));
        }
    }
    assert_eq!(m.hw.receive[0].control, 0xcdefab78);
    assert_eq!(m.hw.receive[1].control, 0xcdefab78);
    // The DSP's read-only ready word must agree at every read width.
    let a = 0x0014105c;
    assert_eq!(m.hw.read(a, 4), Ok(0xffff0000));
    assert_eq!(m.hw.read(a + 2, 2), Ok(0xffff));
    assert_eq!(m.hw.read(a + 3, 1), Ok(0xff));
}

#[test]
fn saturated_history_keeps_consuming_and_censusing_registers() {
    let mut m = Machine::system();
    for i in 0..300 { m.hw.write(0x81501868, 4, i).unwrap(); }
    m.hw.write(0x81508008, 1, 12).unwrap();
    assert_eq!((m.hw.stream_n, m.hw.stream_dropped), (256, 45));
    assert_eq!(m.hw.receive[0].passband_writes, 300);
    assert_eq!(m.hw.receive[1].demod, 12);
    let mut seen = Vec::new();
    m.hw.visit_writes(|a, r| seen.push((a, r)));
    assert_eq!(seen, [(0x81501868, Register::Passband { rx: 0, offset: 0x1868 }),
                      (0x81508008, Register::Demod { rx: 1 })]);
}
