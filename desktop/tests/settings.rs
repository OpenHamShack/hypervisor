use icom_hv_desktop::{client::Client, settings};
use std::{
    io::{BufRead, BufReader, Write},
    net::TcpListener,
    thread,
};
#[test]
fn every_connection_authenticates_and_peer_echo_is_redacted() {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    let task = thread::spawn(move || {
        for i in 0..2 {
            let (s, _) = listener.accept().unwrap();
            let mut s = BufReader::new(s);
            let mut line = String::new();
            s.read_line(&mut line).unwrap();
            assert_eq!(line, "auth invented-42\n");
            if i == 0 {
                s.get_mut().write_all(b"ok authenticated\n").unwrap();
                line.clear();
                s.read_line(&mut line).unwrap();
                assert_eq!(line, "settings get\n");
                s.get_mut()
                    .write_all(b"ok volume=20 access=pin tx=disabled\n")
                    .unwrap();
            } else {
                s.get_mut().write_all(b"err auth invented-42\n").unwrap();
            }
        }
    });
    let c = Client::with_ports(addr, addr, addr).with_pin("invented-42".into());
    assert_eq!(c.host_settings().unwrap().get("volume"), "20");
    let e = c.host_settings().err().unwrap().to_string();
    assert!(!e.contains("invented"));
    task.join().unwrap();
}
#[test]
fn pins_are_stored_per_pi_with_restricted_permissions() {
    let path = std::env::temp_dir()
        .join(format!("ihv-pin-test-{}", std::process::id()))
        .join("access");
    let a = "10.44.0.1".parse().unwrap();
    let b = "10.44.0.2".parse().unwrap();
    settings::save_pin(&path, a, "invented alpha").unwrap();
    settings::save_pin(&path, b, "invented beta").unwrap();
    assert_eq!(settings::load_pin(&path, a), "invented alpha");
    assert_eq!(settings::load_pin(&path, b), "invented beta");
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        assert_eq!(
            std::fs::metadata(&path).unwrap().permissions().mode() & 0o777,
            0o600
        );
    }
    settings::save_pin(&path, a, "").unwrap();
    assert_eq!(settings::load_pin(&path, a), "");
    assert_eq!(settings::load_pin(&path, b), "invented beta");
    std::fs::remove_dir_all(path.parent().unwrap()).unwrap();
}
#[test]
fn reset_confirmation_uses_one_authenticated_connection() {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    let task = thread::spawn(move || {
        let (s, _) = listener.accept().unwrap();
        let mut s = BufReader::new(s);
        for (command, response) in [
            ("system reset\n", "ok confirm\n"),
            ("system reset confirm\n", "ok reset\n"),
        ] {
            let mut line = String::new();
            s.read_line(&mut line).unwrap();
            assert_eq!(line, command);
            s.get_mut().write_all(response.as_bytes()).unwrap();
        }
    });
    assert!(
        Client::with_ports(addr, addr, addr)
            .host_command("system reset confirm")
            .unwrap()
            .starts_with("ok")
    );
    task.join().unwrap();
}

#[test]
fn civ_connection_authenticates_before_announcing_connection_or_receiving_data() {
    use icom_hv_desktop::civ_link::{Event, Link};
    use std::time::Duration;
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    let task = thread::spawn(move || {
        let (s, _) = listener.accept().unwrap();
        let mut s = BufReader::new(s);
        let mut line = String::new();
        s.read_line(&mut line).unwrap();
        assert_eq!(line, "auth invented-42\n");
        s.get_mut().write_all(b"ok authenticated\nfixture").unwrap();
    });
    let link = Link::at_with_pin(addr, None, "invented-42".into());
    assert!(matches!(
        link.events.recv_timeout(Duration::from_secs(2)).unwrap(),
        Event::Connected
    ));
    let mut data = Vec::new();
    while data.len() < 7 {
        if let Event::Received(b) = link.events.recv_timeout(Duration::from_secs(2)).unwrap() {
            data.extend(b);
        }
    }
    assert_eq!(data, b"fixture");
    drop(link);
    task.join().unwrap();
}
#[test]
fn binary_debug_preamble_does_not_consume_protocol_bytes() {
    use std::{io::Read, net::TcpStream};
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    let task = thread::spawn(move || {
        let (s, _) = listener.accept().unwrap();
        let mut s = BufReader::new(s);
        let mut line = String::new();
        s.read_line(&mut line).unwrap();
        assert_eq!(line, "auth invented-42\n");
        s.get_mut()
            .write_all(b"ok authenticated\n$fixture")
            .unwrap();
    });
    let mut s = TcpStream::connect(addr).unwrap();
    icom_hv_desktop::client::authenticate_io(&mut s, "invented-42").unwrap();
    let mut bytes = [0; 8];
    s.read_exact(&mut bytes).unwrap();
    assert_eq!(&bytes, b"$fixture");
    task.join().unwrap();
}

#[test]
fn token_authenticates_panel_before_any_info_request() {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    let unused_ctl = TcpListener::bind("127.0.0.1:0").unwrap();
    let task = thread::spawn(move || {
        let (s, _) = listener.accept().unwrap();
        let mut s = BufReader::new(s);
        let mut line = String::new();
        s.read_line(&mut line).unwrap();
        assert_eq!(line, "auth invented-42\n");
        s.get_mut().write_all(b"ok authenticated\n").unwrap();
        line.clear();
        s.read_line(&mut line).unwrap();
        assert_eq!(line, "enc MAIN_DIAL 1\n");
        s.get_mut().write_all(b"ok\n").unwrap();
    });
    Client::with_ports(unused_ctl.local_addr().unwrap(), addr, addr)
        .with_pin("invented-42".into())
        .turn("ic7300", "MAIN_DIAL", 1).unwrap();
    task.join().unwrap();
}

#[test]
fn token_setting_response_never_displays_an_echoed_secret() {
    for response in ["ok saved invented-42\n", "err invented-42\n"] {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let addr = listener.local_addr().unwrap();
        let task = thread::spawn(move || {
            let (s, _) = listener.accept().unwrap();
            let mut s = BufReader::new(s);
            let mut line = String::new();
            s.read_line(&mut line).unwrap();
            assert_eq!(line, "access token invented-42\n");
            s.get_mut().write_all(response.as_bytes()).unwrap();
        });
        let result = Client::with_ports(addr, addr, addr).host_command("access token invented-42");
        assert!(!format!("{result:?}").contains("invented"));
        task.join().unwrap();
    }
}

#[test]
fn token_environment_precedence() {
    // A child process isolates environment changes from concurrent tests.
    if let Ok(expected) = std::env::var("IHV_TEST_TOKEN_EXPECTED") {
        assert_eq!(settings::environment_token(), expected);
        return;
    }
    for (token, pin, expected) in [
        (None, None, ""),
        (None, Some("legacy"), "legacy"),
        (Some("invented-42"), Some("legacy"), "invented-42"),
        (Some(""), Some("legacy"), ""),
    ] {
        let mut child = std::process::Command::new(std::env::current_exe().unwrap());
        child.args(["--exact", "token_environment_precedence"])
            .env_remove("ICOM_HV_TOKEN").env_remove("ICOM_HV_PIN")
            .env("IHV_TEST_TOKEN_EXPECTED", expected);
        if let Some(t) = token { child.env("ICOM_HV_TOKEN", t); }
        if let Some(p) = pin { child.env("ICOM_HV_PIN", p); }
        assert!(child.output().unwrap().status.success());
    }
}
