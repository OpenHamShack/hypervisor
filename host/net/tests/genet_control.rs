//! Execute the actual control-port parser and dispatcher against the real
//! GENET driver and its register/DMA/PHY model. No network transmission.
#![cfg(feature = "usb-eth")]
include!("../../genet/tests/support/genet_model.rs");
use bcm2710_net::{
    ctl,
    genet_ctl::{Command, Session},
};
fn command(line: &[u8]) -> Command {
    match ctl::parse(line).unwrap() {
        ctl::Cmd::Genet(c) => c,
        _ => panic!("GENET command"),
    }
}
fn reply(r: bcm2710_net::genet_ctl::Reply) -> String {
    String::from_utf8(r.bytes[..r.len].to_vec()).unwrap()
}
#[test]
fn status_delay_speed_and_paced_test_only_touch_supplied_genet() {
    let fake = Fake::new();
    let other = Fake::new();
    let other_before = other.st.borrow().log.clone();
    let mut mem = memory();
    let mut g = genet::Genet::new(&fake, &fake, &fake, BASE, &mut mem, MAC).unwrap();
    fake.plug(Partner::GIGABIT);
    g.poll_link().unwrap();
    let mut session = Session::new();
    let addr = Some(([192, 168, 7, 20], 24, [192, 168, 7, 1]));
    fake.st.borrow_mut().regs.insert(0xc00, 0x12345678);
    let status = reply(
        session
            .execute(Some(&mut g), command(b"genet status"), addr, 0)
            .unwrap(),
    );
    for text in [
        "link=up",
        "speed=1000",
        "duplex=full",
        if cfg!(feature = "pi4") { "delay=no-id" } else { "delay=mac-id" },
        "anar=",
        "anlpar=",
        "gbcr=",
        "gbsr=",
        "rx_errors=",
        "seen=0",
        "sent=0",
        "mib_c00_d7c=12345678",
    ] {
        assert!(status.contains(text), "{status}");
    }
    for (line, mode) in [
        (b"genet delay no-id".as_slice(), genet::Delay::NoIdMode),
        (b"genet delay mac-id".as_slice(), genet::Delay::MacIdMode),
    ] {
        assert!(
            reply(
                session
                    .execute(Some(&mut g), command(line), addr, 0)
                    .unwrap()
            )
            .starts_with("ok delay=")
        );
        assert_eq!(g.delay(), mode);
        assert_eq!(
            g.link(),
            genet::Link::Up {
                mbps: 1000,
                full: true
            }
        );
        assert_eq!(
            fake.reg(reg::EXT_RGMII_OOB_CTRL) & bit::OOB_ID_MODE_DISABLE != 0,
            mode == genet::Delay::NoIdMode
        );
        assert_ne!(fake.reg(reg::UMAC_CMD) & (bit::CMD_RXEN | bit::CMD_TXEN), 0);
    }
    for (line, speed) in [
        (b"genet speed 100".as_slice(), 100),
        (b"genet speed 1000".as_slice(), 1000),
        (b"genet speed auto".as_slice(), 1000),
    ] {
        let restarts = fake.st.borrow().phy.an_restarts;
        assert!(
            reply(
                session
                    .execute(Some(&mut g), command(line), addr, 0)
                    .unwrap()
            )
            .contains("autoneg=restarted")
        );
        assert_eq!(fake.st.borrow().phy.an_restarts, restarts + 1);
        // The model's restart takes several status reads (an_down_reads),
        // as a real PHY's does.
        let link = (0..8)
            .map(|_| g.poll_link().unwrap())
            .find(|l| *l != genet::Link::Down);
        assert_eq!(
            link,
            Some(genet::Link::Up {
                mbps: speed,
                full: true
            })
        );
    }
    let test = command(b"genet test 3");
    for now in [0, 1000, 2000] {
        assert!(session.execute(Some(&mut g), test, addr, now).is_none());
    }
    assert_eq!(fake.st.borrow().wire.len(), 3);
    let mut arp = [0; 60];
    arp[..6].copy_from_slice(&MAC);
    arp[12..22].copy_from_slice(&[8, 6, 0, 1, 8, 0, 6, 4, 0, 2]);
    arp[28..32].copy_from_slice(&addr.unwrap().2);
    arp[38..42].copy_from_slice(&addr.unwrap().0);
    assert!(fake.deliver(&arp));
    let mut out = [0; 2048];
    let n = g.recv(&mut out).unwrap();
    session.observe(&out[..n]);
    let result = reply(
        session
            .execute(Some(&mut g), test, addr, 2_003_000)
            .unwrap(),
    );
    assert_eq!(
        result,
        "ok requested=3 sent=3 replies=1 seen=1 rx_errors=0\n"
    );
    assert_eq!(
        other.st.borrow().log,
        other_before,
        "no other interface/driver was touched"
    );
    assert!(
        reply(
            session
                .execute(Some(&mut g), command(b"genet test 1"), None, 0)
                .unwrap()
        )
        .starts_with("err GENET needs")
    );
    assert!(
        reply(
            session
                .execute(
                    None::<&mut genet::Genet<'_, Fake, Fake, Fake>>,
                    command(b"genet status"),
                    addr,
                    0
                )
                .unwrap()
        )
        .contains("GENET is off")
    );
}
#[test]
fn invalid_experiments_are_rejected_before_touching_hardware() {
    for line in [
        b"genet delay phy".as_slice(),
        b"genet speed 10",
        b"genet speed 100 extra",
        b"genet test 4097",
        b"genet test -1",
        b"genet status extra",
    ] {
        assert!(ctl::parse(line).is_err());
    }
}

#[test]
fn network_commands_are_bounded_and_future_layouts_are_reserved() {
    use bcm2710_net::roles::{Command as N, Layout};
    for (line, command) in [
        ("net roles", N::Roles), ("net layout single", N::Layout(Layout::Single)),
        ("net layout split", N::Layout(Layout::Split)), ("net radio link down", N::Link(false)),
        ("net radio link up", N::Link(true)), ("net radio speed 10", N::Speed(10)),
        ("net radio speed 100", N::Speed(100)), ("net radio speed auto", N::Speed(0)),
    ] { assert_eq!(ctl::parse(line.as_bytes()), Ok(ctl::Cmd::Net(command))); }
    for line in ["net roles extra", "net layout wifi-radio", "net radio link off", "net radio speed 1000", "net radio speed", "net layout"] {
        assert!(ctl::parse(line.as_bytes()).is_err(), "{line}");
    }
}
