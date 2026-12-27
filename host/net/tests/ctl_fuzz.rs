//! Bounded, reproducible mutation fuzzing. No sockets, devices or global
//! command execution: even accepted crash/boot/RF-like text is only parsed.
use bcm2710_net::ctl::{self, Cmd, Which};
#[path = "../../../tools/test_support/prng.rs"]
mod prng;

fn exercise(bytes: &[u8]) {
    if let Ok(cmd) = ctl::parse(bytes) {
        let _ = ctl::writes(&cmd);
        #[cfg(feature = "pi400")]
        if let Cmd::Put { path, .. } | Cmd::CardRemove { path } = cmd {
            let path = std::str::from_utf8(path).unwrap();
            let _ = bcm2710_net::radios::parse_path(path);
        }
        if let Cmd::Rsba1User { user, len } = cmd {
            let mut request = bcm2710_net::login::LoginRequest::new(user, len).unwrap();
            for part in bytes.chunks(3) { request.feed(part); }
            let _ = request.finish(|_, _| Ok(()));
        }
        #[cfg(feature = "pi400")]
        if let Cmd::Host(line) = cmd {
            let mut s = bcm2710_net::settings::Settings::default();
            if bcm2710_net::settings::change(&mut s, line).is_ok() {
                assert!(s.validate().is_ok());
                let b = s.encode().unwrap();
                assert!(bcm2710_net::settings::Settings::decode(&b).unwrap() == s);
                let _ = bcm2710_net::settings::public(&s);
            }
        }
    }
    #[cfg(feature = "pidebug")]
    {
        let _ = bcm2710_net::debug::config_validate(bytes);
        if let Ok(s) = std::str::from_utf8(bytes) {
            let _ = bcm2710_net::debug::parse(s);
        }
    }
}

fn run(bytes: &[u8]) {
    assert!(
        std::panic::catch_unwind(|| exercise(bytes)).is_ok(),
        "input: {bytes:?}"
    );
}

fn enabled(group: &str) -> bool {
    match group {
        "base" => true,
        "usb-eth" => cfg!(feature = "usb-eth"),
        "usb-audio" => cfg!(feature = "usb-audio"),
        "pidebug" => cfg!(feature = "pidebug"),
        "fwtrace" => cfg!(feature = "fwtrace"),
        _ => panic!("unknown seed group"),
    }
}

#[test]
fn all_command_forms_and_mutations() {
    for row in include_str!("data/ctl-corpus.txt")
        .lines()
        .filter(|s| !s.starts_with('#'))
    {
        let (group, seed) = row.split_once('|').unwrap();
        if !enabled(group) {
            continue;
        }
        assert!(ctl::parse(seed.as_bytes()).is_ok(), "seed: {seed}");
        run(seed.as_bytes());
        // Every byte boundary, including splitting UTF-8 and missing operands.
        for at in 0..=seed.len() {
            run(&seed.as_bytes()[..at]);
            for byte in [0, b'\n', b'\r', b'\t', b' ', b'/', 0x7f, 0xff] {
                let mut b = seed.as_bytes().to_vec();
                b.insert(at, byte);
                run(&b);
            }
            if at < seed.len() {
                let mut b = seed.as_bytes().to_vec();
                b.remove(at);
                run(&b);
            }
        }
        let words: Vec<_> = seed.split_ascii_whitespace().collect();
        for at in 0..words.len() {
            for token in [
                "",
                "-1",
                "+1",
                "0",
                "4294967296",
                "18446744073709551615",
                "18446744073709551616",
                "0xffffffff",
                "../config.txt",
                "é",
                "🦀",
            ] {
                let mut w = words.clone();
                w[at] = token;
                run(w.join(" ").as_bytes());
            }
        }
        run(format!("{seed} extra").as_bytes());
        run(format!("{seed} {}", "X".repeat(ctl::LINE_MAX)).as_bytes());
    }
    // Uniform noise complements near-valid grammar mutations.
    #[allow(clippy::unusual_byte_groupings)] // the seed spells the radio's model number
    let mut rng = 0x7130_5f02_abcdef01u64;
    for _ in 0..4096 {
        prng::next(&mut rng);
        let mut bytes = vec![0; rng as usize % (ctl::LINE_MAX + 2)];
        for b in &mut bytes {
            prng::next(&mut rng);
            *b = rng as u8;
        }
        run(&bytes);
    }
}

#[test]
fn refused_numbers_names_and_framing() {
    for line in [
        "sd insert 4294967296",
        "sd insert 4294967297",
        "pick ../config.txt",
        "pick invented",
        "info\ninfo",
        "info\0",
        "read ram -1 1",
        "read ram 0 -1",
        "read ram 18446744073709551616 1",
        "crash",
        "tasks",
        "debug crash",
        "read tasks 0 1",
    ] {
        if cfg!(feature = "rtos") && line == "tasks" {
            assert!(ctl::parse(line.as_bytes()).is_ok());
            continue;
        }
        assert!(ctl::parse(line.as_bytes()).is_err(), "{line}");
    }
    assert_eq!(
        ctl::parse(b"sd insert 4294967295"),
        Ok(Cmd::SdInsert { blocks: u32::MAX })
    );
    assert!(ctl::parse(b"info\r").is_ok());
    #[cfg(feature = "pidebug")]
    assert!(
        bcm2710_net::debug::parse(&format!("{}debug sample 0 on", "config add ".repeat(10000)))
            .is_err()
    );
}

#[test]
fn diagnostic_read_limits_and_out_of_range_offsets() {
    for (which, cap) in [
        (Which::Lcd, ctl::LCD_READ_MAX),
        (Which::Log, ctl::LOG_READ_MAX),
        (Which::Ram, ctl::RAM_READ_MAX),
    ] {
        assert_eq!(ctl::read_address(which, 4096, cap + 2, 1, cap), Ok(4097));
        assert!(ctl::read_address(which, 4096, cap + 2, 0, cap + 1).is_err());
    }
    for which in [
        Which::Lcd,
        Which::Log,
        Which::Ram,
        Which::Flash,
        Which::Eeprom,
        Which::Sd,
    ] {
        for off in [0, 1, 127, 128, 129, usize::MAX / 2, usize::MAX] {
            for len in [0, 1, 127, 128, 129, usize::MAX / 2, usize::MAX] {
                let got = ctl::read_address(which, 4096, 128, off, len);
                assert_eq!(got.is_ok(), off <= 128 && len <= 128 - off.min(128));
            }
        }
        assert!(ctl::read_address(which, 0, 128, 0, 1).is_err());
        assert!(ctl::read_address(which, usize::MAX, 128, 1, 1).is_err());
        assert!(ctl::read_address(which, usize::MAX - 1, 128, 0, 2).is_err());
    }
}

#[test]
fn command_fast_paths_reject_embedded_control_characters() {
    for command in ["tasks", "regs", "trace start", "settings", "auth token"] {
        for control in ['\n', '\0', '\x7f'] {
            assert!(ctl::parse(format!("{command} {control}").as_bytes()).is_err());
        }
    }
}
