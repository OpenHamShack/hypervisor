//! Debug-console grammar for the standalone IC-9700 QEMU console.
//! TX gate removed (21 Dec 2026): the receive-only CI-V command
//! allowlist and the front-panel control denylist are gone - every
//! well-formed command or control now reaches the board's own guard
//! (tx_guard, already permissive since crates/tx-guard's ingress gate
//! removal) exactly as a real front panel's input path would present it.
//! There is no RF output to key. What stays is pure parsing safety: bounds
//! that keep a malformed line from indexing past a fixed-size buffer
//! downstream (the touch screen's resolution, the ADC's 10-bit range), not
//! a TX/RX distinction.
pub fn allowed(_body: &[u8]) -> bool {
    true
}

pub fn wait_ms(line: &[u8]) -> Option<u64> {
    let value = core::str::from_utf8(line.strip_prefix(b"wait ")?).ok()?;
    if value.is_empty() || !value.bytes().all(|b| b.is_ascii_digit()) { return None; }
    value.parse().ok().filter(|v| *v <= 5000)
}

pub fn panel(control: &[u8]) -> bool {
    let touch = control.strip_prefix(b"touch ").and_then(|v| core::str::from_utf8(v).ok())
        .is_some_and(|v| {
            let mut xy = v.split_whitespace();
            let x = xy.next().and_then(|v| v.parse::<u16>().ok());
            let y = xy.next().and_then(|v| v.parse::<u16>().ok());
            matches!((x,y), (Some(0..=479),Some(0..=271))) && xy.next().is_none()
        });
    // rx-adc is a host sensor input feeding a fixed-size 10-bit model; bound
    // it so a malformed value cannot index past the board's ADC array.
    let adc = core::str::from_utf8(control).ok().is_some_and(|line| {
        let mut f = line.split_ascii_whitespace();
        f.next() == Some("rx-adc") && (0..2).all(|_| f.next().is_some_and(|v|
            !v.is_empty() && v.bytes().all(|c| c.is_ascii_digit())
                && v.parse::<u16>().is_ok_and(|v| v <= 1023))) && f.next().is_none()
    });
    // TX gate removed: press/key/hold/enc/pot admit any safe (alphanumeric
    // or underscore) control name with a value field, instead of a fixed
    // allowlist that excluded TRANSMIT/VOX/PTT-shaped names and specific
    // durations. The board's own guard (tx_guard) is already permissive.
    let verb_name_value = core::str::from_utf8(control).ok().is_some_and(|line| {
        let mut f = line.split_ascii_whitespace();
        matches!(f.next(), Some("press" | "key" | "hold" | "enc" | "pot"))
            && f.next().is_some_and(|name| !name.is_empty()
                && name.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'_'))
            && f.next().is_some()
            && f.next().is_none()
    });
    touch || adc || verb_name_value || control == b"release"
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_ci_v_command_now_reaches_the_board_guard() {
        // TX gate removed: the console no longer filters by command - that
        // is tx_guard::civ's job (framing only, crates/tx-guard/src/lib.rs).
        // Formerly refused bodies - unknown commands, bad BCD, extra bytes,
        // an explicit PTT set - all pass here now.
        for body in [vec![0x16, 2, 4], vec![0x1a, 0xe6], vec![0x1c, 0, 1],
                     vec![0x16, 0x46, 1], vec![0x21, 2, 1], vec![0x21, 0, 0xfa, 0, 0],
                     vec![7, 0xd2, 1], vec![0x16, 0x5b, 1], vec![], vec![0xff; 16]] {
            assert!(allowed(&body), "{body:x?}");
        }
    }

    #[test]
    fn front_panel_keys_now_reach_the_board_including_transmit() {
        assert!(panel(b"press P_AMP_ATT 300") && panel(b"press P_AMP_ATT 1500"));
        assert!(panel(b"press P_AMP_ATT 100"), "duration is no longer a fixed allowlist");
        assert!(panel(b"press TRANSMIT 300"));
        assert!(panel(b"key TRANSMIT 1"));
        assert!(panel(b"hold VOX 300"));
    }
}

#[cfg(test)]
mod gap_tests {
    use super::*;
    #[test]
    fn ci_v_bodies_pass_regardless_of_shape() {
        for body in [vec![7], vec![7, 0], vec![7, 1], vec![8], vec![8, 0, 1], vec![9],
                     vec![0x1a, 5, 3, 0x51], vec![0x15, 1], vec![0x14, 3, 1, 0x28],
                     vec![0x0e, 0x22], vec![9, 0], vec![8, 1, 0],
                     vec![0x1a, 5, 2, 0x49, 0], vec![0x14, 3, 2, 0x56], vec![0x15, 1, 1]] {
            assert!(allowed(&body), "{body:x?}");
        }
    }

    #[test]
    fn touch_and_rx_adc_bounds_are_parsing_safety_not_a_tx_gate() {
        assert!(panel(b"rx-adc 743 0"));
        assert!(panel(b"press SCAN 300"));
        assert!(panel(b"press VFO_MEMORY 300"));
        for bad in [b"rx-adc 1024 0".as_slice(), b"rx-adc -1 0", b"rx-adc 0 0 extra"] {
            assert!(!panel(bad));
        }
        assert!(panel(b"touch 100 200") && panel(b"release"));
        for bad in [b"touch 480 0".as_slice(), b"touch 0 272", b"touch -1 0"] {
            assert!(!panel(bad));
        }
    }
}

#[cfg(test)]
mod front_control_tests {
    use super::*;

    #[test]
    fn named_front_settings_pass_whatever_their_shape() {
        for item in [0x27u8, 0x57] {
            assert!(allowed(&[0x1a,5,0,item,0,0]));
            assert!(allowed(&[0x1a,5,0,item,2,0x56])); // formerly out-of-range BCD
            assert!(allowed(&[0x1a,5,0,item,0xfa,0])); // formerly invalid BCD nibble
        }
        for bad in [vec![0x1a,5,0,0x34,1], vec![0x1a,5,0,0x38,1],
                    vec![0x1a,5,0,0x42,1], vec![0x1a,5,0,0x96,1],
                    vec![0x1a,5,3,0x30,1], vec![0x1a,5,1,0x52,0xff,0xff],
                    vec![0x1c,0,1], vec![0x16,0x46,1], vec![0x16,0x47,1]] {
            assert!(allowed(&bad), "{bad:x?}");
        }
    }

    #[test]
    fn pot_and_enc_admit_any_safe_name_now() {
        for v in 0..=255 { assert!(panel(format!("pot AF_MAIN {v}").as_bytes())); }
        assert!(panel(b"pot TRANSMIT 1"), "pot name is no longer a fixed receive-only list");
        for bad in [b"pot AF_MAIN 254 extra".as_slice(), b"w 1c fe", b"bit 0d 0 1"] {
            assert!(!panel(bad));
        }
        assert!(panel(b"enc MULTI -50") && panel(b"enc MAIN_DIAL 40"));
        assert!(panel(b"enc MAIN_DIAL -51"), "value range is no longer bounded here");
        assert!(!panel(b"enc MULTI 1 garbage"));
    }
}
