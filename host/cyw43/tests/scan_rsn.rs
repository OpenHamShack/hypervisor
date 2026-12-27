//! A neighbour's RSN IE is whatever it broadcasts. One malformed or short
//! one used to fail the whole scan (and the kernel then reset the radio),
//! so Settings could not join anything while it was in range (review N6).
use cyw43::station::{Security, scan_results};

/// Firmware scan results (version 109) with one BSS record per entry.
fn results(aps: &[(&[u8], &[u8])]) -> Vec<u8> {
    let mut b = vec![0; 12];
    b[4..8].copy_from_slice(&109u32.to_le_bytes());
    b[8..12].copy_from_slice(&(aps.len() as u32).to_le_bytes());
    for (i, (ssid, ies)) in aps.iter().enumerate() {
        let mut r = vec![0; 128 + ies.len()];
        let len = r.len() as u32;
        r[..4].copy_from_slice(&109u32.to_le_bytes());
        r[4..8].copy_from_slice(&len.to_le_bytes());
        r[8..14].copy_from_slice(&[2, 3, 4, 5, 6, i as u8]);
        r[16] = 0x10; // privacy
        r[18] = ssid.len() as u8;
        r[19..19 + ssid.len()].copy_from_slice(ssid);
        r[72..74].copy_from_slice(&6u16.to_le_bytes());
        r[78..80].copy_from_slice(&(-40 - i as i16).to_le_bytes());
        r[116..118].copy_from_slice(&128u16.to_le_bytes());
        r[120..124].copy_from_slice(&(ies.len() as u32).to_le_bytes());
        r[128..].copy_from_slice(ies);
        b.extend_from_slice(&r);
    }
    let total = b.len() as u32;
    b[..4].copy_from_slice(&total.to_le_bytes());
    b
}

const GOOD: &[u8] = &[48, 20, 1, 0, 0, 15, 172, 4, 1, 0, 0, 15, 172, 4, 1, 0, 0, 15, 172, 2, 0, 0];

#[test]
fn a_neighbours_bad_rsn_ie_marks_only_that_network_unsupported() {
    let bad: [&[u8]; 4] = [
        // Spec-legal: stops after the group cipher.
        &[48, 6, 1, 0, 0, 15, 172, 4],
        // A pairwise count of 0xffff.
        &[48, 8, 1, 0, 0, 15, 172, 4, 0xff, 0xff],
        // An IE whose length runs past the end.
        &[48, 40, 1, 0, 0, 15, 172, 4],
        // An AKM count that runs past the IE.
        &[48, 14, 1, 0, 0, 15, 172, 4, 1, 0, 0, 15, 172, 4, 9, 0],
    ];
    for ies in bad {
        let nets = scan_results(&results(&[(b"Home", GOOD), (b"Next door", ies)])).expect("the scan as a whole stands");
        let find = |s: &[u8]| nets.iter().find(|n| n.ssid == s).map(|n| n.security);
        assert_eq!(find(b"Home"), Some(Security::Wpa2), "{ies:?}");
        assert_eq!(find(b"Next door"), Some(Security::Unsupported), "{ies:?}");
    }
}

#[test]
fn a_well_formed_wpa2_psk_network_is_still_joinable() {
    let nets = scan_results(&results(&[(b"Home", GOOD)])).unwrap();
    assert_eq!(nets[0].security, Security::Wpa2);
}
