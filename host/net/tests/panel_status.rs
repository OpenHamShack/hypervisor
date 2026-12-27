//! Public, synthetic output states only. No firmware or device connections.
#[test]
fn panel_status_is_read_only_versioned_and_matches_the_render_snapshot() {
    use bcm2710_net::ctl::{self, Cmd};
    use input::share::Leds;
    let cmd = ctl::parse(b"panel status").unwrap();
    assert_eq!(cmd, Cmd::Panel("status"));
    assert!(!ctl::writes(&cmd));
    assert_eq!(ctl::parse(b"panel status 1").unwrap(), Cmd::Panel("status 1"));
    assert_eq!(ctl::parse(b"panel leds 5").unwrap(), Cmd::Panel("leds 5"));
    for (state, expected) in [(Leds::UNKNOWN, "unknown panel-v=1 leds=00 leds-known=00"),
        (Leds::ic7300(0), "ic7300 panel-v=1 leds=00 leds-known=07"),
        (Leds::ic7300(3), "ic7300 panel-v=1 leds=03 leds-known=07"),
        (Leds::ic7300(5), "ic7300 panel-v=1 leds=05 leds-known=07")] {
        let state = if state.known == 7 {
            let mut fp=ic7300::frontpanel::FrontPanel::new(Default::default());
            for byte in [0xfe,1,state.on,0xfd] { fp.cpu_write(0,byte); }
            fp.leds()
        } else { state };
        input::share::PANEL.publish_leds(state);
        let mut reply = String::new();
        ctl::panel_status(&mut reply).unwrap();
        assert_eq!(reply, format!("ok radio={expected}\n"));
    }
    input::share::PANEL.publish_leds(Leds::UNKNOWN);
}
