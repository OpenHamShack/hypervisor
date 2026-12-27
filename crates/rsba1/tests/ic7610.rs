mod common;
use common::*;
use rsba1::{Config, Radio, SERIAL, Server};

fn setup() -> (Server, Client) {
    let mut s = Server::with_radio(
        Config::new("user", "pass", 0x13572468).unwrap(),
        Radio::Ic7610,
    );
    let mut c = Client::new(42, 0);
    c.name = *b"IC-7610";
    c.start(&mut s, 0);
    (s, c)
}
fn frame(body: &[u8]) -> Vec<u8> {
    [vec![0xfe, 0xfe, 0x98, 0xe0], body.to_vec(), vec![0xfd]].concat()
}

#[test]
fn identity_grant_and_login_changes_keep_the_7610_profile() {
    let (mut s, mut c) = setup();
    assert_eq!(Radio::Ic7610.civ_address(), 0x98);
    assert_eq!(Radio::Ic7610.receivers(), 2);
    assert!(Radio::Ic7610.scope());
    assert_eq!(&c.id, b"icom-hv-7610-civ");
    assert_eq!(&c.capabilities[82..89], b"IC-7610");
    assert_eq!(c.capabilities[65], 1, "one radio, containing two receivers");
    // Same login record and SID on either profile; changing it revokes sessions
    // without reverting the model to the default 7300.
    let config = Config::new("user", "pass", 0x13572468).unwrap();
    s.configure(Config::from_record(&config.record(), 0x13572468).unwrap());
    assert!(!s.serial_open());
    c = Client::new(42, 0);
    c.name = *b"IC-7610";
    c.start(&mut s, 1);
    assert_eq!(&c.id, b"icom-hv-7610-civ");
}

#[test]
fn another_models_opaque_id_cannot_open_7610_streams() {
    let mut s = Server::with_radio(
        Config::new("user", "pass", 0x13572468).unwrap(),
        Radio::Ic7610,
    );
    let mut c = Client::new(42, 0);
    c.authenticate(&mut s, 0);
    let mut p = c.control(144, 3);
    p[32..48].copy_from_slice(b"icom-hv-7300-civ");
    p[96..112].copy_from_slice(&USER);
    p[112..116].copy_from_slice(&[1, 0, 4, 4]);
    p[116..120].copy_from_slice(&48000u32.to_be_bytes());
    p[124..128].copy_from_slice(&50002u32.to_be_bytes());
    p[128..132].copy_from_slice(&50003u32.to_be_bytes());
    c.send(&mut s, 0, &p, 1);
    assert!(take(&mut s).is_empty());
    assert!(!s.serial_open());
    assert!(!s.audio_open());
}

#[test]
fn main_sub_commands_remain_ordered_and_every_envelope_now_reaches_the_radio() {
    let (mut s, mut c) = setup();
    for body in [
        &[7, 0xd0][..],
        &[3],
        &[7, 0xd1],
        &[5, 0, 0, 0x20, 0x14, 0],
        &[0x29, 0, 3],
        &[0x29, 1, 4],
        &[0x19, 0],
        &[0x27, 0, 0],
        &[0x27, 0, 1],
        &[0x27, 0x10, 0],
        &[0x27, 0x11, 1],
        &[0x27, 0x10, 0, 1],
        &[0x27, 0x11, 1, 1],
        // TX gate removed (21 Dec 2026): these former RX-allowlist
        // refusals - unknown d2 subcommand, PTT set bare and inside a
        // MAIN/SUB envelope, an unknown 0x16 command - now reach civ() like
        // any other well-formed command; there is no RF output to key.
        &[7, 0xd2],
        &[0x29],
        &[0x29, 2, 3],
        &[0x29, 0, 0x29, 1, 3],
        &[0x29, 1, 0x1c, 0, 1],
        &[0x1c, 0, 1],
        &[0x16, 0x46, 1],
        &[0x27, 0, 2],
        &[0x27, 0x11, 2, 1],
        &[0x27, 0x11, 1, 2],
    ] {
        let f = frame(body);
        // A fragmented selection must not execute until its terminator.
        let p = c.serial(None, &f[..5]);
        c.send(&mut s, 1, &p, 1);
        assert!(civ(&mut s).is_empty());
        let p = c.serial(None, &f[5..]);
        c.send(&mut s, 1, &p, 1);
        assert_eq!(civ(&mut s), f);
        // Repeated UDP delivery never repeats a MAIN/SUB selection.
        c.send(&mut s, 1, &p, 1);
        assert!(civ(&mut s).is_empty());
    }
    let p = c.serial(None, READ); // wrong model's node is never forwarded
    c.send(&mut s, 1, &p, 3);
    assert!(civ(&mut s).is_empty());
}

#[test]
fn both_scope_receivers_survive_long_serial_continuations() {
    let (mut s, _) = setup();
    let mut expected = Vec::new();
    for receiver in [0, 1] {
        expected.extend([0xfe, 0xfe, 0xe0, 0x98, 0x27, 0, receiver]);
        expected.extend((0..689).map(|n| (n % 128) as u8));
        expected.push(0xfd);
    }
    expected.extend([0xfe, 0xfe, 0xe0, 0x98, 3, 0, 0, 0x10, 0x14, 0, 0xfd]);
    let mut actual = Vec::new();
    for part in expected.chunks(100) {
        assert_eq!(s.write_civ(part), part.len());
        s.poll(1);
        actual.extend(
            take(&mut s)
                .iter()
                .filter(|d| d.port == SERIAL && d.data().len() > 21)
                .flat_map(|d| d.data()[21..].iter().copied()),
        );
    }
    assert_eq!(actual, expected);
}

#[test]
fn dual_receiver_extensions_now_reach_the_radio_on_the_7300_too() {
    // TX gate removed: tx_guard::civ validates CI-V framing only, not which
    // commands a particular model's firmware supports - that is the
    // firmware's own business (it would NG an unsupported command itself).
    let mut s = server();
    let mut c = Client::new(42, 0);
    c.start(&mut s, 0);
    for body in [
        &[7, 0xd0][..],
        &[7, 0xd1],
        &[0x29, 1, 3],
        &[0x27, 0x11, 1, 1],
    ] {
        let mut f = frame(body);
        f[2] = 0x94;
        let p = c.serial(None, &f);
        c.send(&mut s, 1, &p, 1);
        assert_eq!(civ(&mut s), f);
    }
}
