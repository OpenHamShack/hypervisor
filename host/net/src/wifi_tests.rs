use crate::{
    ctl::{self, Cmd, WifiCmd},
    wifi_config::{self, Config, Profile},
    wifi_dhcp::Server,
    wifi_manager::{Action, Control, Policy, strongest},
};
use cyw43::station::{Network, Security, State};

// Invented credentials, never imported from a developer's network.
const KEY: &[u8] = b"invented-station-29";
const AP_KEY: &[u8] = b"invented-recovery-38";
fn profile(ssid: &[u8]) -> Profile {
    Profile::new(*b"GB", ssid, KEY).unwrap()
}
fn config() -> Config {
    let mut c = Config::new(AP_KEY).unwrap();
    c.builtin(profile(b"Home"));
    c.add(profile(b"Radio club")).unwrap();
    c
}
fn heard(ssid: &[u8], rssi: i16) -> Network {
    Network {
        ssid: ssid.to_vec(),
        bssid: [2, 0, 0, 0, 0, 1],
        channel: 1,
        rssi,
        security: Security::Wpa2,
    }
}
fn cmd(line: &[u8]) -> WifiCmd<'_> {
    let Cmd::Wifi(c) = ctl::parse(line).unwrap() else {
        panic!("not Wi-Fi")
    };
    c
}

#[test]
fn list_roundtrip_validates_lengths_countries_checksums_and_eight_entry_limit() {
    let mut c = config();
    for n in 2..8 {
        c.add(profile(format!("Network {n}").as_bytes())).unwrap();
    }
    assert!(c.add(profile(b"ninth")).is_err());
    c.add(Profile::new(*b"US", b"Home", b"replacement-fake-7").unwrap())
        .unwrap();
    assert_eq!(c.networks.len(), 8);
    let bytes = c.encode();
    assert_eq!(Config::decode(&bytes).unwrap().encode(), bytes);
    for n in 0..bytes.len() {
        assert!(Config::decode(&bytes[..n]).is_err());
    }
    let mut damaged = bytes.clone();
    damaged[20] ^= 1;
    assert!(Config::decode(&damaged).is_err());
    let mut too_many = bytes.clone();
    too_many[8] = 9;
    assert!(Config::decode(&too_many).is_err());
    for (country, ssid, key) in [
        (*b"gb", &b"ok"[..], KEY),
        (*b"GB", &b""[..], KEY),
        (*b"GB", &[b'x'; 33][..], KEY),
        (*b"GB", &b"ok"[..], &b"short"[..]),
        (*b"GB", &b"ok"[..], &b"bad\nline999"[..]),
    ] {
        assert!(Profile::new(country, ssid, key).is_err());
    }
    assert!(Profile::new(*b"GB", &[0xff, b' ', b'\n'], b"").is_ok());
    assert!(Config::new(b"").is_err());
    let p = profile(b"Radio club");
    let b = p.encode();
    for n in 0..b.len() {
        assert!(Profile::decode(&b[..n]).is_err());
    }
    let mut trailing = b.clone();
    trailing.push(0);
    assert!(Profile::decode(&trailing).is_err());
}

#[test]
fn priority_only_chooses_saved_compatible_networks_then_falls_through() {
    let c = config();
    let mut nets = vec![
        heard(b"Home", -70),
        heard(b"Radio club", -30),
        heard(b"Neighbour", -10),
    ];
    assert_eq!(strongest(&c, &nets, 0), Some(0));
    assert_eq!(strongest(&c, &nets, 1), Some(1));
    assert_eq!(strongest(&c, &nets, 3), None);
    nets[1].security = Security::Unsupported;
    assert_eq!(strongest(&c, &nets, 0), Some(0));
    nets[0].security = Security::Open;
    assert_eq!(strongest(&c, &nets, 0), None);
}

#[test]
fn scans_at_start_recovers_at_thirty_seconds_and_joins_out_of_ap() {
    let cfg = config();
    let mut p = Policy::new(100);
    assert_eq!(
        p.step(100, State::Idle, false, &cfg, &[]),
        Some(Action::Scan)
    );
    assert_eq!(p.step(1000, State::Idle, true, &cfg, &[]), None);
    p.scanned();
    assert_eq!(
        p.step(30_099, State::Idle, false, &cfg, &[]),
        Some(Action::Scan)
    );
    assert_eq!(
        p.step(30_100, State::Idle, true, &cfg, &[]),
        Some(Action::StartAp)
    );
    assert!(p.ap);
    p.scanned();
    let nets = [heard(b"Home", -65), heard(b"Radio club", -35)];
    assert_eq!(
        p.step(31_000, State::Idle, false, &cfg, &nets),
        Some(Action::Join(0))
    );
    assert_eq!(p.step(32_000, State::Joining, false, &cfg, &nets), None);
    assert_eq!(
        p.step(33_000, State::Failed, false, &cfg, &nets),
        Some(Action::Join(1))
    );
    assert!(p.ap, "AP stays through failed authentication");
    assert_eq!(
        p.step(34_000, State::Linked, false, &cfg, &nets),
        Some(Action::StopAp)
    );
    assert!(!p.ap);
    assert_eq!(
        p.step(35_000, State::Lost, false, &cfg, &nets),
        Some(Action::Scan)
    );
    assert_eq!(
        p.step(65_000, State::Lost, true, &cfg, &[]),
        Some(Action::StartAp)
    );
}

#[test]
fn a_slow_join_does_not_hold_recovery_hostage_and_external_owner_can_suspend_policy() {
    let cfg = config();
    let mut p = Policy::new(0);
    assert_eq!(
        p.step(30_000, State::Joining, false, &cfg, &[]),
        Some(Action::StartAp)
    );
    p.external_owner = true;
    assert_eq!(p.step(90_000, State::Linked, false, &cfg, &[]), None);
    assert!(p.ap);
    p.external_owner = false;
    assert_eq!(
        p.step(90_001, State::Linked, false, &cfg, &[]),
        Some(Action::StopAp)
    );
}

#[test]
fn add_and_forget_through_control_parser_persist_and_never_reply_with_a_key() {
    let mut service = Control::new(config(), Some(b"Home".to_vec()));
    let mut disk = service.config.encode();
    let body = Profile::new(*b"US", b"Club with spaces", KEY)
        .unwrap()
        .encode();
    let header = format!("wifi add {}", body.len());
    assert!(!header.contains(core::str::from_utf8(KEY).unwrap()));
    let mut replies = Vec::new();
    replies.push(service.execute(cmd(header.as_bytes()), &body, |c| {
        disk = c.encode();
        Ok(())
    }));
    service.config = Config::decode(&disk).unwrap();
    replies.push(service.execute(cmd(b"wifi list"), &[], |_| panic!("read must not save")));
    assert!(
        replies
            .last()
            .unwrap()
            .contains(&wifi_config::hex(b"Club with spaces"))
    );
    service.heard.push(heard(b"Club with spaces", -44));
    for line in [&b"wifi status"[..], b"wifi scan", b"wifi scan results"] {
        replies.push(service.execute(cmd(line), &[], |_| panic!("read must not save")));
    }
    replies.push(
        service.execute(cmd(b"wifi forget Club with spaces"), &[], |c| {
            disk = c.encode();
            Ok(())
        }),
    );
    assert!(
        !Config::decode(&disk)
            .unwrap()
            .networks
            .iter()
            .any(|p| p.credential.ssid == b"Club with spaces")
    );
    replies.push(service.execute(cmd(b"wifi forget hex:486f6d65"), &[], |c| {
        disk = c.encode();
        Ok(())
    }));
    let mut reboot = Config::decode(&disk).unwrap();
    reboot.builtin(profile(b"Home"));
    assert!(
        !reboot.networks.iter().any(|p| p.credential.ssid == b"Home"),
        "forget survives the image default on reboot"
    );
    let old = service.config.encode();
    replies.push(service.execute(cmd(header.as_bytes()), &body, |_| Err("card unavailable")));
    assert_eq!(
        service.config.encode(),
        old,
        "failed persistence is atomic to the running service"
    );
    replies.push(service.execute(
        cmd(format!("wifi ap-key {}", AP_KEY.len()).as_bytes()),
        AP_KEY,
        |_| Ok(()),
    ));
    for action in [
        Action::Scan,
        Action::Join(0),
        Action::StartAp,
        Action::StopAp,
    ] {
        if let Some(log) = crate::wifi_manager::action_log(action) {
            replies.push(log.into());
        }
    }
    for r in replies {
        for secret in [KEY, AP_KEY] {
            assert!(!r.as_bytes().windows(secret.len()).any(|b| b == secret));
        }
    }
    assert!(ctl::parse(b"wifi add 99 invented-on-command-line").is_err());
    assert!(ctl::parse(b"wifi status extra").is_err());
}

fn dhcp(kind: u8, mac: u8, requested: Option<[u8; 4]>) -> Vec<u8> {
    let mut b = vec![0; 240];
    b[..3].copy_from_slice(&[1, 1, 6]);
    b[4..8].copy_from_slice(&[1, 2, 3, 4]);
    b[28..34].copy_from_slice(&[2, 0, 0, 0, 0, mac]);
    b[236..240].copy_from_slice(&[99, 130, 83, 99]);
    b.extend([53, 1, kind]);
    if let Some(a) = requested {
        b.extend([50, 4]);
        b.extend(a);
    }
    b.push(255);
    b
}
#[test]
fn recovery_dhcp_offers_acks_renews_naks_and_bounds_its_leases() {
    let mut server = Server::new();
    let offer = server.reply(&dhcp(1, 1, None), 0).unwrap();
    assert_eq!(&offer[4..8], &[1, 2, 3, 4]);
    assert_eq!(&offer[16..20], &[192, 168, 4, 100]);
    assert_eq!(offer[242], 2);
    let ack = server
        .reply(&dhcp(3, 1, Some([192, 168, 4, 100])), 100)
        .unwrap();
    assert_eq!(ack[242], 5);
    let nak = server.reply(&dhcp(3, 1, Some([10, 0, 0, 2])), 200).unwrap();
    assert_eq!(nak[242], 6);
    for i in 2..=8 {
        let r = server.reply(&dhcp(1, i, None), 200).unwrap();
        assert_eq!(r[19], 99 + i);
    }
    assert!(server.reply(&dhcp(1, 9, None), 200).is_none());
    assert!(server.reply(&dhcp(7, 2, None), 300).is_none());
    assert!(server.reply(&dhcp(1, 9, None), 301).is_some());
    assert!(server.reply(&dhcp(1, 10, None), 3_700_000).is_some());
    for n in 0..240 {
        assert!(server.reply(&dhcp(1, 1, None)[..n], 0).is_none());
    }
    let mut malformed = dhcp(1, 1, None);
    malformed.pop();
    malformed.extend([50, 255]);
    assert!(server.reply(&malformed, 0).is_none());
}

#[test]
fn priority_command_is_persisted_before_selection_and_never_echoes_keys() {
    let mut control=Control::new(config(),None);
    let mut stored=Vec::new();
    let reply=control.execute(cmd(b"wifi priority 1 0"),&[],|c|{stored=c.encode();Ok(())});
    assert_eq!(reply,"ok saved\n");assert!(!reply.contains(core::str::from_utf8(KEY).unwrap()));
    let mut saved=Config::decode(&stored).unwrap();saved.builtin(profile(b"Home"));assert_eq!(saved.networks[0].credential.ssid,b"Radio club");
    let nets=[heard(b"Home",-10),heard(b"Radio club",-80)];assert_eq!(strongest(&saved,&nets,0),Some(0));
    let before=control.config.encode();assert!(control.execute(cmd(b"wifi priority 0 1"),&[],|_|Err("card unavailable")).starts_with("err"));assert_eq!(control.config.encode(),before);
}
