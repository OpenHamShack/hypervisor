use sharc::{
    Mode, Space,
    execute::{Bus, Fault},
    machine::{IOP_WORDS, Machine, RAM_SHORTS},
};
#[test]
fn physical_aliases_short_normal_instruction_and_long() {
    let mut ram = vec![0; RAM_SHORTS];
    let mut io = vec![0; IOP_WORDS];
    let mut m = Machine::new(&mut ram, &mut io).unwrap();
    m.write_width(0x92000, 32, 0x12345678).unwrap();
    assert_eq!(m.read_width(0x124000, 16), Ok(0x5678));
    assert_eq!(m.read_width(0x124001, 16), Ok(0x1234));
    m.write_width(0x8c000, 48, 0x0f0000000005).unwrap();
    assert_eq!(m.read_width(0x92000, 32), Ok(5));
    assert_eq!(m.fetch(0x8c000).unwrap().mode(), Mode::Isa);
    m.write_width(0x49000, 64, 0x123456789abcdef0).unwrap();
    assert_eq!(m.read_width(0x92000, 32), Ok(0x9abcdef0));
    assert_eq!(m.read_width(0x92001, 32), Ok(0x12345678));
    assert!(m.read_width(0x90000, 32).is_err());
    assert!(m.read_width(0x133fff, 32).is_err());
    m.write(Space::Dm, 0x30024, 1 << 9).unwrap();
    assert_eq!(m.data_width(0x8c000), 48);
    assert_eq!(m.data_width(0xb2000), 32);
}
#[test]
fn visa_fetch_straddles_words_and_observes_self_modification() {
    let mut ram = vec![0; RAM_SHORTS];
    let mut io = vec![0; IOP_WORDS];
    let mut m = Machine::new(&mut ram, &mut io).unwrap();
    m.write_width(0x124001, 16, 0x0f00).unwrap();
    m.write_width(0x124002, 16, 0x1234).unwrap();
    m.write_width(0x124003, 16, 0x5678).unwrap();
    assert_eq!(
        m.fetch(0x124001).unwrap().immediate_load(),
        Some((0, 0x12345678, 32))
    );
    m.write_width(0x124003, 16, 0x1111).unwrap();
    assert_eq!(
        m.fetch(0x124001).unwrap().immediate_load(),
        Some((0, 0x12341111, 32))
    );
}
#[test]
fn sport_dma_uses_external_requests_counts_chains_and_interrupts() {
    let mut ram = vec![0; RAM_SHORTS];
    let mut io = vec![0; IOP_WORDS];
    let mut m = Machine::new(&mut ram, &mut io).unwrap();
    // Synthetic self-chained SPORT4 A TCB: internal index, modifier, count, CP.
    for (i, v) in [0x32000, 1, 2, 0x32010 | (1 << 19)].into_iter().enumerate() {
        m.write_width(0xb2010 - i as u32, 32, v).unwrap();
    }
    m.write(Space::Dm, 0x800, 1 | (1 << 18) | (1 << 19))
        .unwrap();
    m.write(Space::Dm, 0x843, 0x32010 | (1 << 19)).unwrap();
    assert_eq!(m.register(0x842), Some(2));
    assert_eq!(m.tick(), Ok(0));
    m.sport_word(4, 0, 11).unwrap();
    assert_eq!(m.register(0x842), Some(1));
    assert_eq!(m.tick(), Ok(0));
    m.sport_word(4, 0, 22).unwrap();
    assert_eq!(m.read_width(0xb2000, 32), Ok(11));
    assert_eq!(m.read_width(0xb2001, 32), Ok(22));
    assert_eq!(m.register(0x842), Some(2));
    assert_eq!(m.tick(), Ok(1 << 19));
    assert_eq!(m.tick(), Ok(0));
    m.write(Space::Dm, 0x800, 0).unwrap();
    m.sport_word(4, 0, 33).unwrap();
    assert_eq!(m.read_width(0xb2000, 32), Ok(11));
}
#[test]
fn invalid_storage_and_unmapped_io_fail() {
    let mut ram = vec![0; RAM_SHORTS];
    let mut io = vec![0; IOP_WORDS];
    assert!(Machine::new(&mut ram[..1], &mut io).is_none());
    let mut m = Machine::new(&mut ram, &mut io).unwrap();
    assert_eq!(
        m.read(Space::Dm, 0x6000),
        Err(Fault::Bus {
            space: Space::Dm,
            address: 0x6000
        })
    );
}
