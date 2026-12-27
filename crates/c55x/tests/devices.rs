//! Public manual semantics with synthetic data; no firmware fixtures.
use c55x::exec::{BootError, BootTable, Bus, BusError, Event, Memory, Ram, Trace};
use c55x::peripherals::C5517;

#[derive(Default)]
struct RecordingBus {
    operations: Vec<(bool, u16, u16)>,
    ticks: u32,
}
impl Bus for RecordingBus {
    fn read(&mut self, p: u16) -> Result<u16, BusError> {
        self.operations.push((false, p, 0));
        Ok(0)
    }
    fn write(&mut self, p: u16, v: u16) -> Result<(), BusError> {
        self.operations.push((true, p, v));
        Ok(())
    }
    fn tick(&mut self, n: u32) {
        self.ticks += n;
    }
}
fn words(w: &[u16]) -> Vec<u8> {
    w.iter().flat_map(|v| v.to_be_bytes()).collect()
}

#[test]
fn unified_ram_is_byte_fetched_and_word_addressed() {
    let mut bytes = vec![0; Ram::BYTES];
    let mut ram = Ram::new(&mut bytes).unwrap();
    ram.load(0x400, &[0x12, 0x34, 0x56, 0x78]).unwrap();
    assert_eq!(ram.word(0x200).unwrap(), 0x1234);
    assert_eq!(ram.read_byte(0x401).unwrap(), 0x34);
    assert_eq!(ram.read_byte(Ram::BYTES as u32), Err(BusError::Unmapped));
    assert_eq!(
        ram.load(Ram::BYTES as u32 - 1, &[1, 2]),
        Err(BusError::Unmapped)
    );
    assert_eq!(ram.read_byte(Ram::BYTES as u32 - 1).unwrap(), 0);
}

#[test]
fn boot_table_validates_then_loads_words_once_and_handles_delay_records() {
    // SPRABP1A: FFFF is a delay marker, not an I/O port.
    let bytes = words(&[
        0x09aa, 0, 0x400, 2, 0x1c00, 0x55, 0xffff, 19, 2, 0, 0x200, 0x1234, 0x5678, 0x2020, 1, 0,
        0x202, 0xabcd, 0,
    ]);
    let boot = BootTable::parse(&bytes).unwrap();
    assert_eq!(boot.entry, 0x400);
    let mut storage = vec![0; Ram::BYTES];
    let mut ram = Ram::new(&mut storage).unwrap();
    let mut bus = RecordingBus::default();
    boot.load(&mut ram, &mut bus).unwrap();
    assert_eq!(bus.operations, [(true, 0x1c00, 0x55)]);
    assert_eq!(bus.ticks, 19);
    assert_eq!(ram.word(0x200).unwrap(), 0x1234);
    assert_eq!(ram.word(0x201).unwrap(), 0x5678);
    assert_eq!(ram.word(0x202).unwrap(), 0xabcd);
    for n in 0..bytes.len() {
        assert!(BootTable::parse(&bytes[..n]).is_err());
    }
}

#[test]
fn malformed_or_unmapped_boot_tables_cannot_partially_load_ram() {
    let overlap = words(&[0x09aa, 0, 0x400, 0, 2, 0, 0x200, 1, 2, 1, 0, 0x201, 3, 0]);
    assert_eq!(BootTable::parse(&overlap).err(), Some(BootError::Overlap));
    let mut trailing = words(&[0x09aa, 0, 0x400, 0, 0]);
    trailing.push(1);
    assert_eq!(BootTable::parse(&trailing).err(), Some(BootError::Trailing));
    let invalid = words(&[
        0x09aa, 0, 0x400, 1, 0x1c00, 1, 1, 0, 0x200, 1, 1, 0x80, 0, 2, 0,
    ]);
    assert_eq!(BootTable::parse(&invalid).err(), Some(BootError::Address));
    let outside_ram = words(&[
        0x09aa, 0, 0x400, 1, 0x1c00, 1, 1, 0, 0x200, 1, 1, 3, 0, 2, 0,
    ]);
    let boot = BootTable::parse(&outside_ram).unwrap();
    let mut bytes = vec![0; Ram::BYTES];
    let mut ram = Ram::new(&mut bytes).unwrap();
    let mut bus = RecordingBus::default();
    assert_eq!(
        boot.load(&mut ram, &mut bus),
        Err(BootError::Bus(BusError::Unmapped))
    );
    assert!(bus.operations.is_empty());
    assert_eq!(ram.word(0x200).unwrap(), 0);
}

#[test]
fn rejected_io_is_logged_with_a_hard_bound() {
    let mut b = C5517::<2>::default();
    assert_eq!(b.read(0xdead), Err(BusError::Unmapped));
    assert_eq!(b.write(0xbeef, 7), Err(BusError::Unmapped));
    assert_eq!(b.read(0xfeed), Err(BusError::Unmapped));
    let events = b.unknown_accesses().collect::<Vec<_>>();
    assert_eq!(events.len(), 2);
    assert_eq!(events[0].port, 0xdead);
    assert!(!events[0].write);
    assert_eq!(b.unknown_dropped(), 1);
}

#[test]
fn clearing_mcspi_upper_status_does_not_require_an_active_fifo_event() {
    let mut b = C5517::<4>::default();
    b.write(0x352c, 7 << 7).unwrap();
    b.write(0x3534, 1).unwrap();
    b.mcspi.clock(0x52).unwrap();
    let pending = b.read(0x3518).unwrap();
    for clear in [2, 0xffff] {
        b.write(0x3519, clear).unwrap();
        assert_eq!(b.read(0x3519).unwrap(), 0);
        assert_eq!(b.read(0x3518).unwrap(), pending);
    }
    // Enabling an unmodelled FIFO interrupt still fails explicitly.
    assert_eq!(b.write(0x351d, 2), Err(BusError::Unsupported));
}

#[test]
fn pll_and_gpio_use_c5517_ports() {
    let mut b = C5517::<2>::default();
    assert_eq!(b.read(0x1c22).unwrap(), 0xe000); // SPRUH16B PCR reset.
    b.write(0x1c22, 0).unwrap();
    b.write(0x1c1f, 1).unwrap();
    assert_eq!(b.read(0x1c1f).unwrap() & 0x11, 0x11);
    b.write(0x1c00, 0x40).unwrap();
    assert_eq!(b.read(0x1c00).unwrap(), 0x40);
    b.write(0x1c0a, 0x8000).unwrap();
    assert!(b.request());
    b.gpio_input(1, 0xa55a).unwrap();
    assert_eq!(b.read(0x1c09).unwrap(), 0xa55a);
    assert!(b.request());
    b.write(0x1c0a, 0).unwrap();
    assert!(!b.request());
    b.write(0x1c0e, 1).unwrap();
    b.gpio_input(0, 1).unwrap();
    assert_eq!(b.interrupts() & (1 << 21), 1 << 21);
    b.write(0x1c10, 1).unwrap();
    assert_eq!(b.interrupts() & (1 << 21), 0);
}

#[test]
fn mcspi_requires_master_clocks_and_firmware_supplied_tx_data() {
    let mut b = C5517::<4>::default();
    assert_eq!(b.read(0x3500).unwrap(), 0x2b);
    assert_eq!(b.mcspi.clock(1), Err(BusError::NotReady));
    b.write(0x352c, 7 << 7).unwrap();
    b.write(0x3534, 1).unwrap();
    b.write(0x351c, 5).unwrap();
    b.write(0x1c3d, 1).unwrap();
    b.write(0x3538, 0x5a).unwrap();
    assert_eq!(b.mcspi.clock(0xa5).unwrap(), 0x5a);
    b.tick(1);
    assert_eq!(b.interrupts() & (1 << 9), 1 << 9);
    assert_eq!(b.read(0x3530).unwrap() & 3, 3);
    assert_eq!(b.read(0x353c).unwrap(), 0xa5);
    assert_eq!(b.read(0x3530).unwrap() & 1, 0);
    b.write(0x3518, 5).unwrap();
    b.write(0x1c15, 1).unwrap();
    b.tick(1);
    assert_eq!(b.interrupts() & (1 << 9), 0);
    b.mcspi.clock(2).unwrap();
    b.mcspi.clock(3).unwrap();
    assert_ne!(b.read(0x3518).unwrap() & 8, 0);
    b.write(0x3510, 2).unwrap();
    assert!(!b.mcspi.ready());
    assert_eq!(b.read(0x3514).unwrap(), 1);
    assert_eq!(b.write(0x352d, 0x800), Err(BusError::Unsupported));
}

#[test]
fn timer_counts_prescaled_ticks_and_aggregates_interrupts() {
    let mut b = C5517::<4>::default();
    b.write(0x1812, 3).unwrap();
    b.write(0x1813, 0).unwrap();
    b.write(0x1810, 0x8001).unwrap();
    b.tick(5);
    assert_eq!(b.read(0x1814).unwrap(), 1);
    assert_eq!(b.interrupts() & (1 << 4), 0);
    b.tick(1);
    assert_eq!(b.read(0x1814).unwrap(), 0);
    assert_eq!(b.interrupts() & (1 << 4), 1 << 4);
    assert_eq!(b.read(0x1810).unwrap() & 1, 0);
    b.write(0x1c14, 1).unwrap();
    assert_eq!(b.interrupts() & (1 << 4), 0);
    b.write(0x1810, 0x8003).unwrap();
    b.tick(14);
    assert_eq!(b.read(0x1814).unwrap(), 2);
    assert_ne!(b.interrupts() & (1 << 4), 0);
}

#[test]
fn trace_is_bounded_and_clearable() {
    // Trace filling is exercised through a synthetic program, not its private
    // storage API; all emitted event data is public form identity or addresses.
    use c55x::exec::{Cpu, StackMode};
    let mut storage = vec![0x20; Ram::BYTES];
    let mut m = Ram::new(&mut storage).unwrap();
    let mut c = Cpu::new(0x200, StackMode::DualFast);
    let mut b = C5517::<0>::default();
    let mut t = Trace::<2>::default();
    for _ in 0..5 {
        c.step(&mut m, &mut b, &mut t).unwrap();
    }
    assert_eq!(t.events().count(), 2);
    assert_eq!(t.dropped(), 3);
    assert!(matches!(
        t.events().next(),
        Some(Event::Instruction {
            pc: 0x200,
            syntax: "NOP"
        })
    ));
    t.clear();
    assert_eq!(t.events().count(), 0);
    assert_eq!(t.dropped(), 0);
}

#[test]
fn idle_applies_the_configured_clock_domains() {
    let mut b = C5517::<0>::default();
    b.write(1, 0x20e).unwrap(); // FFT only; CPU keeps running.
    assert!(!b.idle());
    assert_eq!(b.read(2).unwrap(), 0x200);
    b.write(1, 0x20f).unwrap();
    assert!(b.idle());
    assert_eq!(b.read(2).unwrap(), 0x201);
    assert_eq!(b.write(2, 0), Err(BusError::ReadOnly));
}

#[test]
fn spi_master_waits_for_an_external_target_and_tracks_frame_boundaries() {
    let mut b = C5517::<0>::default();
    b.write(0x3001, 0x8000).unwrap();
    b.write(0x3004, 1).unwrap(); // Two characters in one CS assertion.
    b.write(0x3008, 0x1234).unwrap();
    b.write(0x3009, 0xa5ff).unwrap();
    b.write(0x3005, (7 << 3) | 2).unwrap();
    assert_eq!(b.read(0x3006).unwrap(), 1);
    assert_eq!(b.spi.complete(0), Err(BusError::NotReady));
    let x = b.spi.take_transfer().unwrap();
    assert!(x.first);
    assert_eq!(
        (x.select, x.bits, x.output, x.last),
        (0, 8, 0xa5ff1234, false)
    );
    assert_eq!(b.write(0x3008, 0), Err(BusError::NotReady));
    b.spi.complete(0xffab).unwrap();
    assert_eq!(b.read(0x3008).unwrap(), 0xab);
    assert_eq!(b.read(0x3006).unwrap(), 2);
    assert_eq!(b.read(0x3006).unwrap(), 0);
    assert_eq!(
        b.write(0x3005, 0x1000 | (7 << 3) | 1),
        Err(BusError::Unsupported)
    );
    b.write(0x3005, (7 << 3) | 1).unwrap();
    let x = b.spi.take_transfer().unwrap();
    assert!(!x.first);
    assert!(x.last);
    b.spi.complete(0x42).unwrap();
    assert_eq!(b.read(0x3006).unwrap(), 6);
    assert_eq!(b.read(0x3007).unwrap(), 1);
    assert_eq!(b.spi.complete(0), Err(BusError::NotReady));
    b.write(0x3001, 0x4000).unwrap();
    assert_eq!(b.read(0x3001).unwrap(), 0);
    assert_eq!(b.read(0x3006).unwrap(), 0);
}

#[test]
fn pll_reset_clock_gates_and_stop_registers_follow_field_types() {
    let mut b = C5517::<8>::default();
    assert_eq!(b.read(0x1c00).unwrap(), 0x103f);
    for port in [0x1c02, 0x1c03, 0x1c04, 0x1c05, 0x1c3a, 0x1c3b, 1, 2] {
        assert_eq!(b.read(port).unwrap(), 0);
    }
    b.write(0x1c20, 0x1234).unwrap();
    b.write(0x1c21, 0x803f).unwrap();
    b.write(0x1c22, 0x4000).unwrap();
    assert_eq!(b.read(0x1c20).unwrap(), 0);
    assert_eq!(b.read(0x1c21).unwrap(), 0);
    b.write(0x1c03, 0xffff).unwrap();
    assert_eq!(b.read(0x1c03).unwrap(), 0xff);
    for (port, acknowledgements) in [(0x1c3a, 0x8aa), (0x1c3b, 0x16)] {
        b.write(port, acknowledgements).unwrap();
        assert_eq!(b.read(port).unwrap(), 0);
        assert_eq!(b.read(port).unwrap(), 0);
    }
    assert_eq!(b.write(0x1c3a, 1), Err(BusError::Unsupported));
    b.write(0x1c03, 0).unwrap();
    assert_eq!(b.write(0x1c02, 0x8000), Err(BusError::Unsupported));
    b.write(0x1812, 3).unwrap();
    b.write(0x1813, 0).unwrap();
    b.write(0x1810, 0x8001).unwrap();
    b.write(0x1c02, 1 << 10).unwrap();
    b.tick(100);
    assert_eq!(b.read(0x1814).unwrap(), 3);
    b.write(0x1c02, 0).unwrap();
    b.tick(6);
    assert_eq!(b.interrupts() & (1 << 4), 1 << 4);
}
