//! The Pi 400's host supplicant (hostsup.rs) against the frame sequences
//! the board's access point sends, written out as the board's log showed
//! them (15 Nov, AP 28:87:ba:0c:38:12): the first handshake with replay
//! counters 1 and 2, then every few minutes the firmware re-associated by
//! itself and the AP began again at counter 1 - which the supplicant
//! refused as a replay until the AP deauthenticated the console. The
//! access point's side here is written from 802.11-2020 12.7.6 and 12.7.7
//! with the published primitives only (PRF, HMAC-SHA1, key wrap), so it
//! does not share the supplicant's state machine; the passphrase and SSID
//! are J.4.2's, not the board's network.
#![cfg(feature = "cr4")]
use cyw43::hostsup::{Key, RSN_IE, Supplicant, hmac_sha1, pmk, prf, wrap};

const STA: [u8; 6] = [0xd8, 0x3a, 0xdd, 0x03, 0xc7, 0xc9];
const AP: [u8; 6] = [0x28, 0x87, 0xba, 0x0c, 0x38, 0x12];
const AP_5G: [u8; 6] = [0x28, 0x87, 0xba, 0x0c, 0x38, 0x13];
// Key information as the board's AP sent it (the log's "info" values):
// message 1 0x008a, message 3 0x13ca; group message 1 as 802.11 builds it.
const MSG1: u16 = 0x008a;
const MSG3: u16 = 0x13ca;
const GROUP1: u16 = 0x1382;

/// The access point's half of one association.
struct Ap {
    addr: [u8; 6],
    pmk: [u8; 32],
    anonce: [u8; 32],
    ptk: Option<[u8; 48]>,
    gtk: [u8; 16],
    gtk_id: u8,
}
impl Ap {
    fn new(addr: [u8; 6], anonce: u8) -> Self {
        Self { addr, pmk: pmk(b"password", b"IEEE"), anonce: [anonce; 32], ptk: None, gtk: [0x47; 16], gtk_id: 1 }
    }
    fn frame(&self, info: u16, replay: u64, nonce: &[u8; 32], data: &[u8], kck: Option<&[u8]>) -> Vec<u8> {
        let mut e = vec![0u8; 99 + data.len()];
        e[0] = 2;
        e[1] = 3;
        e[2..4].copy_from_slice(&((95 + data.len()) as u16).to_be_bytes());
        e[4] = 2;
        e[5..7].copy_from_slice(&info.to_be_bytes());
        e[7..9].copy_from_slice(&16u16.to_be_bytes());
        e[9..17].copy_from_slice(&replay.to_be_bytes());
        e[17..49].copy_from_slice(nonce);
        e[97..99].copy_from_slice(&(data.len() as u16).to_be_bytes());
        e[99..].copy_from_slice(data);
        if let Some(kck) = kck {
            let mic = hmac_sha1(kck, &e);
            e[81..97].copy_from_slice(&mic[..16]);
        }
        let mut f = STA.to_vec();
        f.extend_from_slice(&self.addr);
        f.extend_from_slice(&[0x88, 0x8e]);
        f.extend_from_slice(&e);
        f
    }
    fn msg1(&self, replay: u64) -> Vec<u8> {
        self.frame(MSG1, replay, &self.anonce, &[], None)
    }
    /// Check message 2 as the AP does and keep the PTK it implies.
    fn take_msg2(&mut self, f: &[u8], replay: u64) {
        let e = check(f, self.addr, replay);
        let snonce: [u8; 32] = e[17..49].try_into().unwrap();
        let mut b = Vec::new();
        b.extend_from_slice(&STA.min(self.addr));
        b.extend_from_slice(&STA.max(self.addr));
        b.extend_from_slice(&snonce.min(self.anonce));
        b.extend_from_slice(&snonce.max(self.anonce));
        let mut ptk = [0; 48];
        prf(&self.pmk, b"Pairwise key expansion", &b, &mut ptk);
        assert!(mic_ok(e, &ptk), "message 2's MIC");
        assert_eq!(&e[99..], RSN_IE.as_slice(), "message 2 carries association's RSN element");
        self.ptk = Some(ptk);
    }
    fn kd(&self) -> Vec<u8> {
        let mut kd = vec![0xdd, 22, 0x00, 0x0f, 0xac, 1, self.gtk_id, 0];
        kd.extend_from_slice(&self.gtk);
        kd.extend_from_slice(&[0xdd, 0]);
        while kd.len() % 8 != 0 {
            kd.push(0);
        }
        wrap(self.ptk.unwrap()[16..32].try_into().unwrap(), &kd)
    }
    fn msg3(&self, replay: u64) -> Vec<u8> {
        let ptk = self.ptk.unwrap();
        self.frame(MSG3, replay, &self.anonce, &self.kd(), Some(&ptk[..16]))
    }
    fn group1(&self, replay: u64) -> Vec<u8> {
        let ptk = self.ptk.unwrap();
        self.frame(GROUP1, replay, &[0; 32], &self.kd(), Some(&ptk[..16]))
    }
    fn tk(&self) -> Key {
        Key { pairwise: true, index: 0, key: self.ptk.unwrap()[32..48].try_into().unwrap() }
    }
    fn gtk(&self) -> Key {
        Key { pairwise: false, index: self.gtk_id as u32, key: self.gtk }
    }
}
/// A reply's EAPOL body, after checking it goes from the station to `to`
/// with the replay counter of the frame it answers.
fn check(f: &[u8], to: [u8; 6], replay: u64) -> &[u8] {
    assert_eq!(f[..6], to, "reply addressed to the AP that asked");
    assert_eq!(f[6..12], STA);
    let e = &f[14..];
    assert_eq!(u64::from_be_bytes(e[9..17].try_into().unwrap()), replay, "reply echoes the replay counter");
    e
}
fn mic_ok(e: &[u8], ptk: &[u8; 48]) -> bool {
    let mut z = e.to_vec();
    z[81..97].fill(0);
    hmac_sha1(&ptk[..16], &z)[..16] == e[81..97]
}
fn station() -> Supplicant {
    let mut s = Supplicant::new(STA, [9; 32]);
    s.start(b"IEEE", b"password");
    s
}
/// A whole 4-way handshake at counters n and n+1; returns the keys.
fn handshake(s: &mut Supplicant, ap: &mut Ap, n: u64) -> Vec<Key> {
    let r = s.receive(&ap.msg1(n));
    ap.take_msg2(r.frame.as_ref().expect("message 1 answered"), n);
    assert!(r.keys.is_empty() && !r.done);
    let r = s.receive(&ap.msg3(n + 1));
    let e = check(r.frame.as_ref().expect("message 3 answered"), ap.addr, n + 1);
    assert!(mic_ok(e, &ap.ptk.unwrap()), "message 4's MIC, under the new PTK");
    assert!(r.done);
    r.keys
}

#[test]
fn group_rekey_installs_the_new_key_once() {
    let (mut s, mut ap) = (station(), Ap::new(AP, 0x41));
    assert_eq!(handshake(&mut s, &mut ap, 1), vec![ap.tk(), ap.gtk()]);
    ap.gtk = [0x55; 16];
    ap.gtk_id = 2;
    let r = s.receive(&ap.group1(3));
    let e = check(r.frame.as_ref().expect("group message 1 answered"), AP, 3);
    assert!(mic_ok(e, &ap.ptk.unwrap()));
    // Group message 2: MIC and Secure, not pairwise, no key data.
    assert_eq!(u16::from_be_bytes([e[5], e[6]]), 0x0302);
    assert_eq!(r.keys, vec![ap.gtk()]);
    assert!(!r.done);
    // The same frame again is a replay: dropped.
    let r = s.receive(&ap.group1(3));
    assert!(r.frame.is_none());
    assert_eq!(s.last_refusal, "replayed counter");
    // Our message 2 lost, the AP repeats the key at the next counter: it
    // is acknowledged, but not reinstalled.
    let r = s.receive(&ap.group1(4));
    assert!(r.frame.is_some() && r.keys.is_empty());
    // A later rekey is installed as before.
    ap.gtk = [0x66; 16];
    ap.gtk_id = 1;
    assert_eq!(s.receive(&ap.group1(5)).keys, vec![ap.gtk()]);
}

#[test]
fn ptk_rekey_keeps_the_old_keys_until_message_3() {
    let (mut s, mut ap) = (station(), Ap::new(AP, 0x41));
    handshake(&mut s, &mut ap, 1);
    let old = ap.ptk;
    // A new message 1 within the association: a PTK rekey.
    let mut rekey = Ap::new(AP, 0x42);
    let r = s.receive(&rekey.msg1(3));
    rekey.take_msg2(r.frame.as_ref().unwrap(), 3);
    assert_ne!(rekey.ptk, old);
    // Until message 3 proves the new PTK, a group rekey still uses the old
    // one: a message 1 must not be able to change the keys in use.
    ap.gtk = [0x55; 16];
    ap.gtk_id = 2;
    assert_eq!(s.receive(&ap.group1(4)).keys, vec![ap.gtk()]);
    rekey.gtk = ap.gtk;
    rekey.gtk_id = 2;
    let r = s.receive(&rekey.msg3(5));
    let e = check(r.frame.as_ref().unwrap(), AP, 5);
    assert!(mic_ok(e, &rekey.ptk.unwrap()));
    // The new TK; the GTK is the one already installed, so not again.
    assert_eq!(r.keys, vec![rekey.tk()]);
    assert!(r.done);
    // From now on the new PTK is the one in use.
    rekey.gtk = [0x77; 16];
    rekey.gtk_id = 1;
    assert_eq!(s.receive(&rekey.group1(6)).keys, vec![rekey.gtk()]);
    assert!(s.receive(&ap.group1(7)).frame.is_none(), "the old PTK no longer verifies");
    assert_eq!(s.last_refusal, "MIC does not match");
}

#[test]
fn retransmitted_messages_are_answered() {
    let (mut s, mut ap) = (station(), Ap::new(AP, 0x41));
    // Message 1 twice (our message 2 lost): the second is answered with
    // the same SNonce, so the PTK the AP derives from either holds.
    let first = s.receive(&ap.msg1(1)).frame.unwrap();
    let again = s.receive(&ap.msg1(2)).frame.unwrap();
    assert_eq!(first[14 + 17..14 + 49], again[14 + 17..14 + 49]);
    ap.take_msg2(&again, 2);
    let r = s.receive(&ap.msg3(3));
    assert_eq!(r.keys, vec![ap.tk(), ap.gtk()]);
    // Message 3 again at the next counter (our message 4 lost): message 4
    // again, under the same PTK, with nothing reinstalled.
    let r = s.receive(&ap.msg3(4));
    let e = check(r.frame.as_ref().expect("retransmitted message 3 answered"), AP, 4);
    assert!(mic_ok(e, &ap.ptk.unwrap()));
    assert!(r.keys.is_empty() && !r.done);
    // The very same frame twice is a replay.
    assert!(s.receive(&ap.msg3(4)).frame.is_none());
    assert_eq!(s.last_refusal, "replayed counter");
}

#[test]
fn reassociation_starts_afresh() {
    let (mut s, mut ap) = (station(), Ap::new(AP, 0x41));
    handshake(&mut s, &mut ap, 1);
    ap.gtk = [0x55; 16];
    ap.gtk_id = 2;
    s.receive(&ap.group1(3));
    // The board: the firmware re-associated by itself, and the AP began
    // the new association's handshake at counter 1. Before `associated`
    // existed this was what happened, four times, until the AP gave up.
    let mut next = Ap::new(AP, 0x51);
    assert!(s.receive(&next.msg1(1)).frame.is_none());
    assert_eq!(s.last_refusal, "replayed counter");
    // With the association reported (station.rs does on every link-up
    // event), the same frames complete a handshake.
    s.associated();
    assert_eq!(handshake(&mut s, &mut next, 1), vec![next.tk(), next.gtk()]);
    // A roam to the AP's other radio (the board once linked to ...:13 on
    // channel 42) is a new association too, with its own address.
    s.associated();
    let mut other = Ap::new(AP_5G, 0x61);
    assert_eq!(handshake(&mut s, &mut other, 1), vec![other.tk(), other.gtk()]);
    // Frames from the AP left behind no longer verify.
    assert!(s.receive(&next.group1(3)).frame.is_none());
    assert_eq!(s.last_refusal, "from another access point");
}

#[test]
fn forged_message_1_cannot_lock_the_ap_out() {
    // Message 1 has no MIC, so anyone can send one. One with a huge
    // counter must not raise the counter the real AP is held to.
    let (mut s, mut ap) = (station(), Ap::new(AP, 0x41));
    handshake(&mut s, &mut ap, 1);
    let forger = Ap::new(AP, 0x99);
    assert!(s.receive(&forger.msg1(1 << 40)).frame.is_some());
    ap.gtk = [0x55; 16];
    ap.gtk_id = 2;
    assert_eq!(s.receive(&ap.group1(3)).keys, vec![ap.gtk()]);
}
