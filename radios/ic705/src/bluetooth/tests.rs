extern crate std;
use super::*;
use hv_core::mmio::{GuestMem, testkit::Ram};
use std::vec::Vec;

// Original arbitrary selectors. These deliberately differ from the radio's
// private protocol: neither tests nor fixtures contain extracted wire bytes.
pub(crate) fn synthetic(mem: &mut dyn GuestMem) -> Bindings {
    let locations = [
        (0x2001_6e28, 0x40),
        (0x2001_6e1c, 0x31),
        (0x2001_6dd8, 0x32),
        (0x2001_6d88, 0x42),
        (0x2001_6d44, 0x44),
        (0x2001_6a28, 0x45),
        (0x2001_697c, 0x46),
        (0x2001_68f4, 0x47),
        (0x2001_686c, 0x49),
        (0x2001_67ec, 0x4a),
        (0x2001_673c, 0x4b),
        (0x2001_6938, 0x4c),
        (0x2001_6390, 0x4d),
        (0x2001_61c8, 0x4e),
    ];
    for (at, value) in locations {
        mem.write(at, &(0xe3a0_3000u32 | value).to_le_bytes())
            .unwrap();
    }
    mem.write(0x2001_58a8, &0xe350_0020u32.to_le_bytes())
        .unwrap();
    Bindings::load(mem).unwrap()
}

fn module() -> (Bluetooth, Bindings) {
    let mut mem = Ram::new(0x2001_0000, 0x10000);
    let b = synthetic(&mut mem);
    let mut m = Bluetooth::new();
    m.bind(&mut mem);
    m.pins(0, true, true);
    m.step(BOOT_NS);
    drain(&mut m, BOOT_NS);
    (m, b)
}

fn drain(m: &mut Bluetooth, at: u64) -> Vec<u8> {
    core::iter::from_fn(|| m.take(at)).collect()
}
fn command(m: &mut Bluetooth, b: Bindings, at: u64, op: u8, data: &[u8]) {
    // Same framing rule as the public CI-V delimiter convention; raw vendor
    // command numbers remain supplied by Bindings rather than a fixture.
    for v in [START, START, b.tag, op] {
        m.cpu_byte(at, v);
    }
    for &v in data {
        if v >= 0xfa {
            m.cpu_byte(at, ESCAPE);
            m.cpu_byte(at, v & 15);
        } else {
            m.cpu_byte(at, v);
        }
    }
    m.cpu_byte(at, END);
}
fn reply(b: Bindings, op: u8, data: &[u8]) -> Vec<u8> {
    let mut out = std::vec![START, b.tag, op];
    out.extend_from_slice(data);
    out.push(END);
    out
}

#[test]
fn bluetooth_init_identity_empty_pairs_and_no_idle_wakeups() {
    let (mut m, b) = module();
    let mut now = BOOT_NS;
    for (op, data, expected) in [
        (b.init, &[][..], &[][..]),
        (b.configure, &[1, 0, 1, 0], &[]),
        (b.enable, &[1], &[1]),
        (b.version, &[], VERSION),
        (b.counts, &[], &[0, 0]),
        (b.pairs, &[], &[0, 0]),
        (b.link, &[0], &[1, 0]),
        (b.link, &[1], &[1, 1]),
    ] {
        command(&mut m, b, now, op, data);
        assert_eq!(m.take(now), None, "replies wait for their deadline");
        assert_eq!(m.next_event_ns(true), Some(now + REPLY_NS));
        now += REPLY_NS;
        assert_eq!(drain(&mut m, now), reply(b, op, expected));
    }
    command(&mut m, b, now, b.data_mode, &[1]);
    command(&mut m, b, now, b.profile_mask, &[0]);
    assert_eq!(
        m.take(u64::MAX),
        None,
        "policy setters never fabricate data"
    );
    command(&mut m, b, now, b.info, &[]);
    let info = drain(&mut m, now + REPLY_NS);
    assert_eq!(&info[3..9], ADDRESS);
    assert!(info.windows(DEFAULT_NAME.len()).any(|w| w == DEFAULT_NAME));
    assert_eq!(m.next_event_ns(true), None);
    m.step(100_000_000_000);
    assert_eq!(m.take(u64::MAX), None);
    assert_eq!((m.malformed, m.unsupported, m.dropped), (0, 0, 0));
}

#[test]
fn bluetooth_search_completes_empty_and_stop_cancels_old_completion() {
    let (mut m, b) = module();
    command(&mut m, b, BOOT_NS, b.search, &[0]);
    assert_eq!(m.next_event_ns(true), Some(BOOT_NS + SEARCH_NS));
    m.step(BOOT_NS + SEARCH_NS - 1);
    assert_eq!(m.take(u64::MAX), None);
    m.step(BOOT_NS + SEARCH_NS);
    assert_eq!(drain(&mut m, u64::MAX), reply(b, b.search_end, &[0]));
    for mode in [0, 1] {
        command(&mut m, b, BOOT_NS, b.search, &[mode]);
        command(&mut m, b, BOOT_NS, b.stop, &[]);
        assert_eq!(drain(&mut m, u64::MAX), reply(b, b.search_end, &[0]));
        m.step(u64::MAX);
        assert_eq!(m.take(u64::MAX), None);
    }
    assert_eq!(m.searches, 3);
    assert_eq!(m.next_event_ns(true), None);
}

#[test]
fn bluetooth_reset_drops_partial_frames_and_pending_searches() {
    let (mut m, b) = module();
    command(&mut m, b, BOOT_NS, b.search, &[0]);
    command(&mut m, b, BOOT_NS, b.version, &[]);
    m.cpu_byte(BOOT_NS, START);
    m.cpu_byte(BOOT_NS, b.tag);
    m.pins(BOOT_NS, true, false);
    assert!(!m.ready());
    assert_eq!(m.next_event_ns(true), None);
    assert_eq!(m.take(u64::MAX), None);
    m.cpu_byte(BOOT_NS, b.version);
    m.cpu_byte(BOOT_NS, END);
    m.pins(2 * BOOT_NS, true, true);
    m.step(3 * BOOT_NS);
    let boot = drain(&mut m, u64::MAX);
    assert_eq!(&boot[..5], &reply(b, b.ready, &[0]));
    assert_eq!(boot.iter().filter(|&&v| v == END).count(), 2);
    m.step(u64::MAX);
    assert_eq!(m.take(u64::MAX), None);
}

#[test]
fn bluetooth_fragmentation_escape_overflow_and_unknown_commands() {
    let (mut m, b) = module();
    command(&mut m, b, BOOT_NS, b.name, &[0xfa, 0xfd, 0xfe, 0xff]);
    assert_eq!(drain(&mut m, u64::MAX), reply(b, b.name, &[0, 0]));
    command(&mut m, b, BOOT_NS, b.info, &[]);
    let info = drain(&mut m, u64::MAX);
    assert!(
        info.windows(8)
            .any(|w| w == [0xff, 10, 0xff, 13, 0xff, 14, 0xff, 15])
    );
    for v in [START, b.tag, b.version, ESCAPE, END] {
        m.cpu_byte(0, v);
    }
    m.cpu_byte(0, START);
    for _ in 0..CAP + 20 {
        m.cpu_byte(0, 0);
    }
    m.cpu_byte(0, END);
    command(&mut m, b, 0, b.info, &[1]); // known command, invalid length
    command(&mut m, b, 0, 0x70, &[]); // unknown; no generic success
    assert_eq!(m.take(u64::MAX), None);
    assert_eq!(m.malformed, 2);
    assert_eq!(m.unsupported, 2);
    command(&mut m, b, 0, b.version, &[]);
    assert_eq!(drain(&mut m, u64::MAX), reply(b, b.version, VERSION));
    // A stalled receiver holds bounded whole replies, never a suffix.
    for _ in 0..DEPTH + 1 {
        command(&mut m, b, 0, b.version, &[]);
    }
    assert_eq!(m.dropped, 1);
    assert_eq!(m.next_event_ns(false), None);
    assert_eq!(drain(&mut m, u64::MAX).len(), DEPTH * (VERSION.len() + 4));
}

#[test]
fn bluetooth_unknown_firmware_is_silent_without_a_timer_storm() {
    let mut m = Bluetooth::new();
    let mut mem = Ram::new(0x2001_0000, 0x10000);
    m.bind(&mut mem);
    m.pins(0, true, true);
    assert!(!m.ready());
    assert_eq!(m.next_event_ns(true), None);
    let _ = synthetic(&mut mem);
    // Corrupt an instruction class, retaining a plausible immediate.
    mem.write(0x2001_6938, &0u32.to_le_bytes()).unwrap();
    assert!(Bindings::load(&mut mem).is_none());
}
