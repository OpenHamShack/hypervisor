#![allow(dead_code)] // support/xhci_model.rs has more than any one test uses
include!("support/xhci_model.rs");
use vl805::{
    key_input::{Input, Kind},
    tree,
};
#[test]
fn keyboard_enumerates_and_reports_without_any_output_or_serial_controls() {
    let f = Fake::new();
    let mut memory = Box::new(Memory::new());
    let mut x = Xhci::new(&f, &NoCache, &f, BASE, &mut memory).unwrap();
    x.start().unwrap();
    let w = tree::walk(&mut x, &mut String::new(), &|d| d.class != 9).unwrap();
    let d = *w.found.iter().flatten().next().unwrap();
    let interface = Input::inspect(&mut x, d).unwrap().unwrap();
    assert_eq!(interface.kind, Kind::Keyboard);
    let mut i = Input::attach_interface(&mut x, d, interface).unwrap();
    let mut report = [0; 64];
    f.press(&[0x11, 0, 0, 0, 0, 0, 0, 0]);
    let n = i.poll(&mut x, &mut report).unwrap().unwrap();
    assert_eq!(
        vl805::key_input::keyboard(&report[..n], 0xe0, 0xe4),
        Some([true; 2])
    );
    assert!(
        x.interrupt_out_start(d.slot, 2, &[1]).is_err(),
        "OUT endpoint must not exist"
    );
    for s in &f.st.borrow().keyboard.requests {
        assert!(
            s.device_to_host()
                || (s.request_type, s.request) == (0, 9)
                || (s.request_type, s.request, s.value) == (0x21, 11, 0),
            "unexpected key device control: {s:?}"
        );
    }
}
#[cfg(feature = "usb-gps")]
#[test]
fn cdc_status_key_has_no_data_output_dtr_rts_or_line_coding_requests() {
    let f = Fake::cdc(0x1234);
    let mut memory = Box::new(Memory::new());
    let mut x = Xhci::new(&f, &NoCache, &f, BASE, &mut memory).unwrap();
    x.start().unwrap();
    let w = tree::walk(&mut x, &mut String::new(), &|d| d.class != 9).unwrap();
    let d = *w.found.iter().flatten().next().unwrap();
    let interface = Input::inspect(&mut x, d).unwrap().unwrap();
    assert_eq!(interface.kind, Kind::Serial);
    let mut input = Input::attach_interface(&mut x, d, interface).unwrap();
    let pending = {
        let mut st = f.st.borrow_mut();
        let at = st.pending_in.iter().position(|p| p.1 == 7).unwrap();
        st.reports
            .push_back(vec![0xa1, 0x20, 0, 0, 0, 0, 2, 0, 3, 0]);
        st.pending_in.remove(at)
    };
    f.complete_in(pending.0, pending.1, pending.2, pending.3, pending.4);
    let mut report = [0; 64];
    let n = input.poll(&mut x, &mut report).unwrap().unwrap();
    assert_eq!(
        vl805::key_input::serial(&report[..n], 0, 0, 1),
        Some([true; 2])
    );
    assert!(x.interrupt_out_start(d.slot, 4, &[1]).is_err());
    for (s, data) in &f.st.borrow().cdc.as_ref().unwrap().requests {
        assert!(s.device_to_host() || (s.request_type, s.request) == (0, 9));
        assert!(data.is_empty());
    }
}
