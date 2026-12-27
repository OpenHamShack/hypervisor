//! RX guard for the native firmware server. Wire layouts come from our
//! MIT kappanhang-based rsba1 crate, not another emulator or client.
//! Login, sequencing, discovery and retransmissions remain firmware-owned.
//! TX gate removed (21 Dec 2026): every well-framed CI-V command -
//! keying included - passes through unchanged now; there is no RF output
//! to key. A malformed or fragmented serial payload is dropped like any
//! other unrecognized input, instead of drawing a fabricated NG reply.

/// Inspect a native data packet in a MAX_DATA-sized scratch buffer.
/// Complete CI-V frames pass unchanged. A malformed or fragmented serial
/// payload is dropped - never pass a partial command to the firmware's
/// parser. Client audio payloads are discarded.
pub(crate) fn guard(packet: &mut [u8], len: usize) -> Option<usize> {
    if len > packet.len() || len < 16 { return None; }
    // NTP responses are a separate receive-only protocol, not an RS-BA1
    // wrapper. Their timestamp octets can coincide with serial/audio tags.
    if len == 48 && packet[0] & 7 == 4 { return Some(len); }
    let kind = u16::from_le_bytes([packet[4], packet[5]]);
    let declared = u32::from_le_bytes(packet[..4].try_into().ok()?) as usize;
    if kind == 1 && (len - 16).is_multiple_of(4) && (declared == len || declared == 24) {
        return Some(len);
    }
    if matches!(kind, 3 | 5 | 6) && len == 16 && declared == len { return Some(len); }
    if kind == 7 && len == 21 && (declared == len || declared == 0) { return Some(len); }
    if kind != 0 || declared != len { return None; }
    if len == 16 { return Some(len); }
    if matches!(len, 64 | 128 | 144) && packet[20] == 1
        && packet[16..20] == ((len - 16) as u32).to_be_bytes()
        && matches!((len, packet[21]), (64, 1 | 2 | 4 | 5) | (128, 0) | (144, 3)) {
        return Some(len);
    }
    if len == 22 && packet[16..19] == [0xc0, 1, 0] && matches!(packet[21], 0 | 4 | 5) {
        return Some(len);
    }
    match packet[16] {
        0x80 => None,
        0xc1 => {
            let valid = len >= 22
                && packet[17] as usize == len - 21
                && packet[18] == 0;
            if !valid { return None; }
            let mut rest = &packet[21..len];
            while !rest.is_empty() {
                let Some(end) = rest.iter().position(|&b| b == 0xfd) else {
                    return None;
                };
                let frame = &rest[..=end];
                if frame.len() > rsba1::MAX_CIV || !rsba1::receive_civ(frame, 0xa4) {
                    return None;
                }
                rest = &rest[end + 1..];
            }
            Some(len)
        }
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn serial(payload: &[u8]) -> ([u8; 1500], usize) {
        let mut p = [0; 1500];
        let n = 21 + payload.len();
        p[..4].copy_from_slice(&(n as u32).to_le_bytes());
        p[6..16].copy_from_slice(&[9, 0, 1, 2, 3, 4, 5, 6, 7, 8]);
        p[16..21].copy_from_slice(&[0xc1, payload.len() as u8, 0, 0, 7]);
        p[21..n].copy_from_slice(payload);
        (p, n)
    }

    #[test]
    fn native_rx_passes_unchanged_including_former_tx_commands_and_drops_malformed_ones() {
        let read = [0xfe, 0xfe, 0xa4, 0xe0, 3, 0xfd];
        let (mut p, n) = serial(&read.repeat(2));
        let before = p;
        assert_eq!(guard(&mut p, n), Some(n));
        assert_eq!(p, before);
        // TX gate removed: formerly disallowed commands - PTT set, unknown
        // 0x17/0x16 commands, a MAIN/SUB-wrapped PTT set - now pass through
        // unchanged like any other well-framed command.
        for body in [&[0x1c, 0, 1][..], &[0x1c, 1, 1], &[0x17, 0x41], &[0x16, 0x46, 1], &[0x29, 0, 0x1c, 0, 1]] {
            let mut payload = std::vec![0xfe, 0xfe, 0xa4, 0xe1];
            payload.extend(body); payload.push(0xfd);
            let (mut p, n) = serial(&payload);
            let before = p;
            assert_eq!(guard(&mut p, n), Some(n));
            assert_eq!(p, before);
        }
        // A malformed or fragmented payload is dropped - never refused with
        // a fabricated NG reply; that was never the TX gate.
        for payload in [&[0xfe, 0xfe, 0xa4, 0xe0, 0x1c][..], &[0, 1, 0xfd], &[0xc0], &[]] {
            let (mut p, n) = serial(payload);
            assert_eq!(guard(&mut p, n), None);
        }
        let (mut p, n) = serial(&read);
        p[17] = 1;
        assert_eq!(guard(&mut p, n), None, "the declared length byte still must match");
        let (mut p, n) = serial(&read);
        p[16] = 0x80;
        assert_eq!(guard(&mut p, n), None);
        p[..4].copy_from_slice(&16u32.to_le_bytes());
        assert_eq!(guard(&mut p, 16), Some(16), "audio handshake/idle still passes");
        // NTP also has zero bytes at 4/5, and its reference timestamp can
        // start with either native marker. It is not an RS-BA1 wrapper.
        let mut ntp = [0; 1500]; ntp[0] = 0x24;
        for marker in [0x80, 0xc1] {
            ntp[16] = marker;
            let before = ntp;
            assert_eq!(guard(&mut ntp, 48), Some(48));
            assert_eq!(ntp, before);
        }
    }
}

#[cfg(test)]
mod safety_tests {
    use super::*;
    #[test]
    fn unknown_native_payloads_still_fail_closed_but_a_tx_stream_grant_passes() {
        let mut packet = [0; 1500];
        packet[..4].copy_from_slice(&144u32.to_le_bytes());
        packet[16..20].copy_from_slice(&128u32.to_be_bytes());
        packet[20] = 1;
        packet[21] = 3;
        assert_eq!(guard(&mut packet, 144), Some(144));
        // TX gate removed: the 144-byte stream's TX codec byte (packet[113])
        // no longer gates admission - there is no RF output to drive.
        packet[113] = 1;
        assert_eq!(guard(&mut packet, 144), Some(144));
        packet[113] = 0;
        // An unsupported audio sub-format is still refused - that was
        // never the TX gate, it is the packet's own declared shape.
        packet[21] = 0xff;
        assert_eq!(guard(&mut packet, 144), None);
        packet[..4].copy_from_slice(&48u32.to_le_bytes());
        assert_eq!(guard(&mut packet, 48), None);
    }
}
