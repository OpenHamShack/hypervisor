use tx_guard::{GuestTxKind as K, GuestTxObserver, GUEST_TX_KINDS};
#[test]
fn every_kind_saturates_and_has_one_first_event_with_original_pc_and_time() {
    for kind in GUEST_TX_KINDS {
        let mut o = GuestTxObserver::new();
        o.context(0x20005000, 1234);
        o.observe(kind, 1);
        o.context(0x20006000, 5678);
        o.observe(kind, u32::MAX);
        o.observe(kind, 2);
        assert_eq!(o.count(kind), u32::MAX);
        let event = o.take_event().unwrap();
        assert_eq!(event.kind, kind);
        assert_eq!((event.origin.pc, event.origin.ns), (0x20005000, 1234));
        let line = event.to_string();
        assert!(line.contains(kind.name()) && line.contains("pc=20005000 ns=1234"));
        assert!(o.take_event().is_none());
    }
}
#[test]
fn reports_are_read_only_and_the_guard_has_no_arm_clear_or_disable_command() {
    let mut o = GuestTxObserver::new();
    o.observe(K::DrMod, 3);
    let mut a = String::new();
    tx_guard::log(&mut a).unwrap();
    tx_guard::guest_tx_log(&mut a).unwrap();
    assert!(a.contains("guest-transmit=") && a.contains("dr-mod=") && a.contains("modulation=0"));
    assert!(tx_guard::panel("tx", &["status"], None));
    for verb in ["arm", "enable", "disable", "off", "clear"] {
        assert!(!tx_guard::panel("tx", &[verb], None));
    }
}
#[test]
fn legacy_safety_report_remains_numeric_key_value_fields() {
    let mut s = String::new();
    tx_guard::log(&mut s).unwrap();
    for field in s.split_ascii_whitespace() {
        let (name, value) = field.split_once('=').unwrap();
        assert!(!name.is_empty());
        value.parse::<u32>().unwrap();
    }
}
#[test]
fn front16_changes_are_reported_beside_the_kinds_and_are_not_refusals() {
    use tx_guard::Front16Change as C;
    let mut o = GuestTxObserver::new();
    o.note_front16(C::ModeOnly);
    o.note_front16(C::Other);
    o.note_front16(C::Other);
    assert_eq!((o.front16(C::ModeOnly), o.front16(C::Other)), (1, 2));
    assert_eq!(o.count(K::Front16), 0, "a classification is not a refusal");
    assert!(o.take_event().is_none());
    let mut s = String::new();
    tx_guard::guest_tx_log(&mut s).unwrap();
    for name in ["front16-mode-only=", "front16-other="] { assert!(s.contains(name), "{s}"); }
    let mut s = String::new();
    tx_guard::log(&mut s).unwrap();
    assert!(s.contains("front16-other="));
}
