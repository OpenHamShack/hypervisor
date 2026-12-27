//! The stream controller's lit keys: whether NB, NR, NOTCH, SPLIT and the
//! rest are on, read from the radio itself over CI-V (23 Nov: the
//! state must be the radio's, since it also changes from the touchscreen,
//! the menus and CI-V clients, so it is not guessed from our presses).
//!
//! **Where.** Core 0, between the network's CI-V client and the radio's
//! CI-V port (hv netlink.rs): the radio's CI-V is a byte stream there, and
//! asking it is what any CI-V client does. [`Mux`] sits in that stream:
//!
//! - **To the radio**, the client's bytes go in whole frames (`FE FE ...
//!   FD`), and one of our reads goes only between them, so a client's
//!   command is never cut in two. A client's half-frame that stalls for
//!   [`STALL_MS`] is let through as it is, so a broken client cannot stop
//!   the reads, nor the reads the client.
//! - **From the radio**, frames addressed to us ([`ME`]) are taken and
//!   never reach the client; everything else goes through untouched, in
//!   order. A client sees exactly what it would without us, only later by
//!   at most one of our frames on the wire.
//! - **The reads** are those of the page shown (input::deck PAGE), one at
//!   a time, the next sent [`EVERY_MS`] after the last was answered or
//!   given up on ([`TIMEOUT_MS`]); six keys of at most two reads each come
//!   round about four times a second. The states go to deck::STATE for
//!   core 3, which redraws a face only when its state changed.
//!
//! The controller address is [`ME`], not the usual 0xE0, so the radio's
//! replies to a client and to us can be told apart by address alone.

use crate::deck::{Key, Lit, Query, combine};

/// Our controller address on the radio's CI-V.
pub const ME: u8 = 0xe9;
/// A client's half-frame older than this is let through as it stands.
pub const STALL_MS: u64 = 50;
/// The gap between one read's answer and the next read.
pub const EVERY_MS: u64 = 30;
/// A read not answered in this long is given up (the state unknown).
pub const TIMEOUT_MS: u64 = 300;
/// After any frame to the radio, nothing more goes until the radio has
/// sent a frame back or this long has passed: one frame on the line at a
/// time, as on a real CI-V bus. Without it, the client's frames were lost
/// beside our reads on the Pi 4 (12 answers to 20 frequency reads): the
/// radio does not take a command while it is still answering the last.
pub const TURN_MS: u64 = 40;

const CLIENT: usize = 512;
const FRAME: usize = 64;

pub struct Mux {
    client: [u8; CLIENT],
    clen: usize,
    /// When the client's oldest byte still waiting came in.
    client_since: u64,
    frame: [u8; FRAME],
    flen: usize,
    frame_at: u64,
    page: u8,
    /// The read in flight: which key, which of its reads, and when.
    out: Option<(usize, usize, u64)>,
    /// The next read to send: key, read.
    next: (usize, usize),
    next_at: u64,
    /// Per key, per read: the answer (None: not yet, or refused).
    seen: [[Option<u8>; 2]; 6],
    /// A frame went to the radio and it has not answered: until when to
    /// wait for it.
    turn_until: Option<u64>,
    receiver: bool,
    receiver_next: u8,
    receiver_at: u64,
    receiver_out: Option<(u8, Option<u8>, u64)>,
}

impl Default for Mux {
    fn default() -> Self {
        Self::new()
    }
}

impl Mux {
    pub const fn new() -> Mux {
        Mux { client: [0; CLIENT], clen: 0, client_since: 0, frame: [0; FRAME], flen: 0, frame_at: 0, page: 255, out: None, next: (0, 0), next_at: 0, seen: [[None; 2]; 6], turn_until: None, receiver: false, receiver_next: 0, receiver_at: 0, receiver_out: None }
    }

    /// Receive-only frequency/mode polls share the same whole-frame and
    /// turnaround rules as deck reads. Enabled only during file playback.
    pub fn receiver_reads(&mut self, enabled: bool) {
        self.receiver = enabled;
    }

    /// Room for the client's bytes.
    pub fn client_room(&self) -> usize {
        CLIENT - self.clen
    }

    /// The client's bytes, as many as there is room for; how many.
    pub fn from_client(&mut self, b: &[u8], now_ms: u64) -> usize {
        let n = b.len().min(self.client_room());
        if self.clen == 0 && n > 0 {
            self.client_since = now_ms;
        }
        self.client[self.clen..self.clen + n].copy_from_slice(&b[..n]);
        self.clen += n;
        n
    }

    /// The length of what of the client's bytes may go now: up to the end
    /// of its first whole frame, or everything if it has stalled.
    fn client_ready(&self, now_ms: u64) -> usize {
        if self.clen > 0 && now_ms.saturating_sub(self.client_since) >= STALL_MS {
            return self.clen;
        }
        self.client[..self.clen].iter().position(|&b| b == 0xfd).map_or(0, |i| i + 1)
    }

    /// Bytes for the radio, at most `out.len()`: the client's whole
    /// frames first; when none are waiting, our next read if it is due.
    /// `keys` is the page shown, `page` its number, `civ` the radio's
    /// address.
    pub fn to_radio(&mut self, now_ms: u64, keys: &[Key; 6], page: u8, civ: u8, out: &mut [u8]) -> usize {
        if page != self.page {
            self.page = page;
            self.seen = [[None; 2]; 6];
            self.next = (0, 0);
            self.out = None;
        }
        if let Some((_, _, at)) = self.out
            && now_ms.saturating_sub(at) >= TIMEOUT_MS {
            self.out = None;
            self.next_at = now_ms;
        }
        if self.receiver_out.is_some_and(|(_, _, at)| now_ms.saturating_sub(at) >= TIMEOUT_MS) {
            self.receiver_out = None;
        }
        // The radio's turn: it is answering, or has yet to.
        if self.flen > 0 || self.turn_until.is_some_and(|t| now_ms < t) {
            return 0;
        }
        self.turn_until = None;
        let ready = self.client_ready(now_ms).min(out.len());
        if ready > 0 {
            if self.client[ready - 1] == 0xfd {
                self.turn_until = Some(now_ms + TURN_MS);
            }
            out[..ready].copy_from_slice(&self.client[..ready]);
            self.client.copy_within(ready..self.clen, 0);
            self.clen -= ready;
            self.client_since = now_ms;
            return ready;
        }
        // Our read only on a quiet line: nothing of the client's waiting,
        // nothing of ours in flight, and it is due.
        if self.clen > 0 || self.out.is_some() || self.receiver_out.is_some() || now_ms < self.next_at {
            return 0;
        }
        if self.receiver && now_ms >= self.receiver_at && out.len() >= 6 {
            // 9700 03/04 follow the selected band; bracket them with
            // read-only selection queries. 25/26 are MAIN A/B VFOs.
            let dual = civ == 0xa2;
            let cmd = if dual { [0x07, 0x03, 0x04, 0x07][self.receiver_next as usize % 4] }
                else { 0x03 + (self.receiver_next & 1) };
            let sub = (dual && cmd == 0x07).then_some(0xd2);
            let n = if sub.is_some() { 7 } else { 6 };
            if out.len() < n { return 0; }
            out[..5].copy_from_slice(&[0xfe, 0xfe, civ, ME, cmd]);
            if let Some(rx) = sub { out[5] = rx; }
            out[n-1] = 0xfd;
            self.receiver_next = (self.receiver_next + 1) % if dual { 4 } else { 2 };
            self.receiver_at = now_ms + 100;
            self.receiver_out = Some((cmd, sub, now_ms));
            self.turn_until = Some(now_ms + TURN_MS);
            return n;
        }
        let Some((k, r)) = self.next_read(keys) else { return 0 };
        let q = keys[k].state[r];
        let f = frame(civ, q);
        let n = if q.sub.is_some() { 7 } else { 6 };
        if out.len() < n {
            return 0;
        }
        out[..n].copy_from_slice(&f[..n]);
        self.out = Some((k, r, now_ms));
        self.turn_until = Some(now_ms + TURN_MS);
        n
    }

    /// The read after `next`, wrapping; None if the page has no lit keys.
    fn next_read(&mut self, keys: &[Key; 6]) -> Option<(usize, usize)> {
        let (mut k, mut r) = self.next;
        for _ in 0..13 {
            if k < 6 && r < keys[k].state.len().min(2) {
                self.next = (k, r + 1);
                return Some((k, r));
            }
            (k, r) = if k + 1 < 6 { (k + 1, 0) } else { (0, 0) };
        }
        None
    }

    /// Release a stalled radio half-frame verbatim. The caller reserves
    /// FRAME bytes in the client's output, as for `from_radio`. A missing
    /// FD must not keep every future request waiting for the radio forever.
    pub fn flush_stalled(&mut self, now_ms: u64, forward: &mut impl FnMut(u8)) {
        if self.flen > 0 && now_ms.saturating_sub(self.frame_at) >= STALL_MS {
            for &b in &self.frame[..self.flen] { forward(b); }
            self.flen = 0;
        }
    }

    /// One byte from the radio. What is not ours goes to `forward`; a
    /// key whose state an answer changed goes to `publish` (key, state).
    pub fn from_radio(&mut self, b: u8, now_ms: u64, keys: &[Key; 6], civ: u8, forward: &mut impl FnMut(u8), publish: &mut impl FnMut(usize, Option<Lit>)) {
        if self.flen == 0 && b != 0xfe {
            forward(b);
            return;
        }
        if self.flen == FRAME {
            // Not a frame after all: let it through as it came.
            for &x in &self.frame[..self.flen] {
                forward(x);
            }
            self.flen = 0;
        }
        self.frame[self.flen] = b;
        self.flen += 1;
        self.frame_at = now_ms;
        if b != 0xfd {
            return;
        }
        let n = self.flen;
        self.flen = 0;
        // A whole frame from the radio: the line is ours again.
        self.turn_until = None;
        let f = self.frame;
        let f = &f[..n];
        if n < 5 || f[1] != 0xfe || f[2] != ME {
            for &x in f {
                forward(x);
            }
            return;
        }
        if let Some((cmd, sub, _)) = self.receiver_out {
            if f[3] == civ && (f.get(4) == Some(&0xfa) ||
                f.get(4) == Some(&cmd) && sub.is_none_or(|rx| f.get(5) == Some(&rx))) {
                self.receiver_out = None;
                self.next_at = now_ms + EVERY_MS;
            }
            return;
        }
        // Ours: an answer, or an NG to the read in flight.
        let Some((k, r, _)) = self.out else { return };
        let q = keys[k].state.get(r).copied();
        let answer = match (q, &f[4..n - 1]) {
            _ if f[3] != civ => return,
            (_, [0xfa]) => None,
            (Some(q), body) => match (q.sub, body) {
                (None, [c, v, ..]) if *c == q.cmd => Some(*v),
                (Some(s), [c, sb, v, ..]) if *c == q.cmd && *sb == s => Some(*v),
                _ => return, // not the answer to the read in flight
            },
            (None, _) => return,
        };
        self.out = None;
        self.next_at = now_ms + EVERY_MS;
        let before = combine(&keys[k], &self.seen[k]);
        self.seen[k][r] = answer;
        let after = combine(&keys[k], &self.seen[k]);
        if after != before {
            publish(k, after);
        }
    }
}

/// A read's frame: `FE FE civ ME cmd [sub] FD`.
pub fn frame(civ: u8, q: Query) -> [u8; 7] {
    match q.sub {
        Some(s) => [0xfe, 0xfe, civ, ME, q.cmd, s, 0xfd],
        None => [0xfe, 0xfe, civ, ME, q.cmd, 0xfd, 0],
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::deck::{IC7300, IC705};
    use std::vec::Vec;

    const R: u8 = 0x94;

    struct Rig {
        m: Mux,
        to_client: Vec<u8>,
        states: Vec<(usize, Option<Lit>)>,
    }
    impl Rig {
        fn new() -> Rig {
            Rig { m: Mux::new(), to_client: Vec::new(), states: Vec::new() }
        }
        fn radio_says(&mut self, bytes: &[u8], now: u64, page: u8) {
            let keys = &IC7300.pages[page as usize];
            for &b in bytes {
                let (c, s) = (&mut self.to_client, &mut self.states);
                self.m.from_radio(b, now, keys, R, &mut |x| c.push(x), &mut |k, v| s.push((k, v)));
            }
        }
        fn to_radio(&mut self, now: u64, page: u8) -> Vec<u8> {
            let mut out = [0u8; 64];
            let n = self.m.to_radio(now, &IC7300.pages[page as usize], page, R, &mut out);
            out[..n].to_vec()
        }
    }

    fn answer(cmd: &[u8], v: u8) -> Vec<u8> {
        let mut f = vec![0xfe, 0xfe, ME, R];
        f.extend_from_slice(cmd);
        f.push(v);
        f.push(0xfd);
        f
    }

    #[test]
    fn reads_go_round_the_pages_lit_keys_and_answers_light_them() {
        let mut g = Rig::new();
        // Page 2 (index 1): NOTCH (two reads), NB, NR; the rest have none.
        let mut sent = Vec::new();
        let mut now = 0;
        for _ in 0..4 {
            let f = g.to_radio(now, 1);
            assert_eq!(g.to_radio(now, 1), Vec::<u8>::new(), "one read in flight at a time");
            sent.push(f.clone());
            g.radio_says(&answer(&f[4..f.len() - 1], (f[5] == 0x22) as u8), now + 5, 1);
            now += EVERY_MS + 5;
        }
        assert_eq!(sent, [
            vec![0xfe, 0xfe, R, ME, 0x16, 0x41, 0xfd],
            vec![0xfe, 0xfe, R, ME, 0x16, 0x48, 0xfd],
            vec![0xfe, 0xfe, R, ME, 0x16, 0x22, 0xfd],
            vec![0xfe, 0xfe, R, ME, 0x16, 0x40, 0xfd],
        ]);
        // NOTCH off once both its reads said off; NB on; NR off.
        assert_eq!(g.states, [(0, Some(Lit::Off)), (1, Some(Lit::On)), (2, Some(Lit::Off))]);
        assert!(g.to_client.is_empty(), "our answers never reach the client");
        // Round again: an unchanged answer publishes nothing.
        let f = g.to_radio(now, 1);
        assert_eq!(f[5], 0x41);
        g.radio_says(&answer(&[0x16, 0x41], 0), now, 1);
        assert_eq!(g.states.len(), 3);
    }

    #[test]
    fn a_read_waits_for_the_gap_and_a_lost_answer_times_out() {
        let mut g = Rig::new();
        let f = g.to_radio(0, 0);
        assert_eq!(f, [0xfe, 0xfe, R, ME, 0x16, 0x02, 0xfd], "P.AMP/ATT's preamp read");
        assert!(g.to_radio(TIMEOUT_MS - 1, 0).is_empty());
        let f = g.to_radio(TIMEOUT_MS, 0);
        assert_eq!(f, [0xfe, 0xfe, R, ME, 0x11, 0xfd], "the attenuator's, after the first timed out");
        // The attenuator at 20 dB lights the key; an answer then waits
        // EVERY_MS before the next read.
        g.radio_says(&[0xfe, 0xfe, ME, R, 0x11, 0x20, 0xfd], TIMEOUT_MS + 1, 0);
        assert_eq!(g.states, [(5, Some(Lit::Att))]);
        assert!(g.to_radio(TIMEOUT_MS + EVERY_MS, 0).is_empty());
        assert!(!g.to_radio(TIMEOUT_MS + 1 + EVERY_MS, 0).is_empty());
    }

    #[test]
    fn a_clients_frames_go_whole_and_ours_only_between_them() {
        let mut g = Rig::new();
        // Half a client frame: nothing goes, not even our read.
        assert_eq!(g.m.from_client(&[0xfe, 0xfe, R, 0xe0], 0), 4);
        assert!(g.to_radio(0, 1).is_empty());
        // The rest, and a second whole frame: one frame goes, alone.
        g.m.from_client(&[0x03, 0xfd, 0xfe, 0xfe, R, 0xe0, 0x04, 0xfd, 0xfe, 0xfe], 10);
        assert_eq!(g.to_radio(10, 1), [0xfe, 0xfe, R, 0xe0, 0x03, 0xfd]);
        // Nothing more until the radio has answered it.
        assert!(g.to_radio(11, 1).is_empty());
        g.radio_says(&[0xfe, 0xfe, 0xe0, R, 0x03, 0x00, 0xfd], 12, 1);
        assert_eq!(g.to_radio(12, 1), [0xfe, 0xfe, R, 0xe0, 0x04, 0xfd]);
        // No answer: the line is free again after TURN_MS.
        assert!(g.to_radio(12 + TURN_MS - 1, 1).is_empty());
        // A stalled half-frame is let through after STALL_MS.
        assert_eq!(g.to_radio(12 + TURN_MS.max(STALL_MS), 1), [0xfe, 0xfe]);
        // A quiet line: our read, then nothing (the radio's turn) until it
        // answers.
        assert_eq!(g.to_radio(12 + TURN_MS.max(STALL_MS), 1)[4..6], [0x16, 0x41]);
        g.m.from_client(&[0xfe, 0xfe, R, 0xe0, 0x03, 0xfd], 70);
        assert!(g.to_radio(70, 1).is_empty(), "the client waits for our answer");
        g.radio_says(&answer(&[0x16, 0x41], 0), 71, 1);
        assert_eq!(g.to_radio(71, 1), [0xfe, 0xfe, R, 0xe0, 0x03, 0xfd]);
    }

    #[test]
    fn the_radios_frames_to_others_pass_untouched_and_in_order() {
        let mut g = Rig::new();
        let f = g.to_radio(0, 2);
        assert_eq!(f[4], 0x0f, "SPLIT's read");
        let mut stream = vec![0x00];
        let to_client = [0xfe, 0xfe, 0xe0, R, 0x03, 0x00, 0x00, 0x10, 0x14, 0x00, 0xfd];
        let transceive = [0xfe, 0xfe, 0x00, R, 0x00, 0x00, 0x00, 0x10, 0x14, 0x00, 0xfd];
        stream.extend_from_slice(&to_client);
        stream.extend(answer(&[0x0f], 1));
        stream.extend_from_slice(&transceive);
        g.radio_says(&stream, 1, 2);
        let mut want = vec![0x00];
        want.extend_from_slice(&to_client);
        want.extend_from_slice(&transceive);
        assert_eq!(g.to_client, want);
        assert_eq!(g.states, [(2, Some(Lit::On))]);
    }

    #[test]
    fn a_refusal_or_another_radio_or_a_stale_answer_lights_nothing() {
        let mut g = Rig::new();
        g.to_radio(0, 1);
        // Another radio's address: ignored, still in flight.
        g.radio_says(&[0xfe, 0xfe, ME, 0x88, 0x16, 0x41, 0x01, 0xfd], 1, 1);
        // An answer to some other read: ignored too.
        g.radio_says(&answer(&[0x16, 0x22], 1), 2, 1);
        assert!(g.states.is_empty() && g.to_radio(3, 1).is_empty());
        // NG: the read is done, its state unknown.
        g.radio_says(&[0xfe, 0xfe, ME, R, 0xfa, 0xfd], 4, 1);
        assert!(g.states.is_empty());
        assert!(!g.to_radio(4 + EVERY_MS, 1).is_empty());
        // A page change forgets what was read and starts the page over.
        let f = g.to_radio(4 + EVERY_MS + TIMEOUT_MS, 2);
        assert_eq!(f[4], 0x0f);
    }

    #[test]
    fn combining_a_keys_reads() {
        let notch = &IC7300.pages[1][0];
        assert_eq!(combine(notch, &[Some(0), Some(1)]), Some(Lit::On), "manual notch on");
        assert_eq!(combine(notch, &[Some(0), Some(0)]), Some(Lit::Off));
        assert_eq!(combine(notch, &[Some(0), None]), None, "not all known");
        assert_eq!(combine(notch, &[Some(1), None]), Some(Lit::On), "one on is enough");
        let nb = &IC7300.pages[1][1];
        assert_eq!(combine(nb, &[Some(0), None]), Some(Lit::Off));
        assert_eq!(combine(&IC7300.pages[0][0], &[None, None]), None, "MENU: not an on/off key");
    }

    #[test]
    fn the_preamp_and_attenuator_key_has_a_state_each() {
        let k = &IC7300.pages[0][5];
        assert_eq!(k.name, "P_AMP_ATT");
        // [preamp 16 02, attenuator 11]
        assert_eq!(combine(k, &[Some(0), Some(0)]), Some(Lit::Off));
        assert_eq!(combine(k, &[Some(1), Some(0)]), Some(Lit::Preamp1));
        assert_eq!(combine(k, &[Some(2), Some(0)]), Some(Lit::Preamp2));
        assert_eq!(combine(k, &[Some(2), Some(0x20)]), Some(Lit::Att), "ATT wins whatever the preamp says");
        assert_eq!(combine(k, &[None, Some(0x20)]), Some(Lit::Att));
        assert_eq!(combine(k, &[Some(1), None]), None, "not yet known that ATT is off");
        assert_eq!(crate::deck::label_for(k, Some(Lit::Preamp2)), "P.AMP\n2");
        assert_eq!(crate::deck::label_for(k, Some(Lit::Att)), "ATT");
        assert_eq!(crate::deck::label_for(k, Some(Lit::Off)), "P.AMP\nATT");
        assert_eq!(crate::deck::label_for(k, None), "P.AMP\nATT");
        // Four looks told apart, and off is the plain key.
        let papers = [Lit::Off, Lit::Preamp1, Lit::Preamp2, Lit::Att].map(Lit::paper);
        assert_eq!(papers[0], crate::deck::PLAIN);
        for i in 0..4 {
            for j in i + 1..4 {
                let d = |c: u32, s: u32| ((c >> s) & 255) as i32;
                let far = [0, 8, 16].iter().map(|&s| (d(papers[i], s) - d(papers[j], s)).abs()).max().unwrap();
                assert!(far >= 0x50, "{:#x} and {:#x}", papers[i], papers[j]);
            }
        }
    }

    #[test]
    fn the_9700s_preamp_key_reads_its_preamp_and_attenuator() {
        let k = &crate::deck::IC9700.pages[0][5];
        assert_eq!(combine(k, &[Some(1), Some(0)]), Some(Lit::Preamp1));
        assert_eq!(combine(k, &[Some(0), Some(0x10)]), Some(Lit::Att), "its 10 dB attenuator");
    }

    #[test]
    fn a_page_with_no_lit_keys_reads_nothing() {
        let mut m = Mux::new();
        let mut out = [0u8; 16];
        assert_eq!(m.to_radio(0, &IC705.pages[2], 2, 0xa4, &mut out), 0);
    }

    #[test]
    fn the_state_word_carries_its_page() {
        use crate::deck::{state_of, state_word};
        for l in [Lit::Off, Lit::On, Lit::Preamp1, Lit::Preamp2, Lit::Att] {
            assert_eq!(state_of(state_word(1, Some(l)), 1), Some(l));
            assert_eq!(state_of(state_word(1, Some(l)), 2), None, "another page's");
        }
        assert_eq!(state_of(state_word(0, None), 0), None);
    }
}

/// State observed from the radio's own replies/broadcasts. Commands sent
/// *to* the radio cannot change it; invalid BCD and other radios are ignored.
#[derive(Clone, Copy, Default)]
pub struct ReceiverTuning { pub hz: Option<u64>, pub mode: Option<u8> }
pub struct Tuning {
    frame: [u8; 64], len: usize,
    pub hz: Option<u64>, pub mode: Option<u8>,
    /// 9700 samples accepted between matching 07 D2 selection reads.
    pub receivers: [ReceiverTuning; 2],
    selection: Option<u8>,
    pending: ReceiverTuning,
}
impl Tuning {
    pub const fn new() -> Self { Self { frame: [0;64], len: 0, hz: None, mode: None,
        receivers: [ReceiverTuning { hz: None, mode: None }; 2],
        selection: None, pending: ReceiverTuning { hz: None, mode: None } } }
    pub fn feed(&mut self, b: u8, civ: u8) {
        if self.len == 0 && b != 0xfe { return; }
        if self.len == self.frame.len() { self.len = 0; return; }
        self.frame[self.len] = b; self.len += 1;
        if b != 0xfd { return; }
        let n = self.len; self.len = 0;
        let f = &self.frame[..n];
        if n < 6 || f[..2] != [0xfe,0xfe] || f[3] != civ { return; }
        if civ == 0xa2 {
            // Only our polls form a bracket. Client replies/broadcasts
            // may refer to another instant or selection.
            if f[2] != ME { return; }
            match &f[4..n-1] {
                [0x07, 0xd2, rx @ 0..=1] => {
                    if self.selection == Some(*rx) {
                        let r = &mut self.receivers[*rx as usize];
                        if let Some(hz) = self.pending.hz { r.hz = Some(hz); }
                        if let Some(mode) = self.pending.mode { r.mode = Some(mode); }
                        if *rx == 0 { self.hz = r.hz; self.mode = r.mode; }
                    }
                    self.selection = Some(*rx);
                    self.pending = ReceiverTuning::default();
                }
                [0x03, bcd @ ..] if bcd.len() == 5 && self.selection.is_some() => {
                    self.pending.hz = decode_hz(bcd);
                }
                [0x04, mode, ..] if (n == 7 || n == 8) && self.selection.is_some() => {
                    self.pending.mode = Some(*mode);
                }
                // An NG invalidates the bracket, including a failed selection read.
                [0xfa] => { self.selection = None; self.pending = ReceiverTuning::default(); }
                _ => {}
            }
            return;
        }
        match f[4] {
            0x00 | 0x03 if n == 11 => {
                if let Some(hz) = decode_hz(&f[5..10]) { self.hz = Some(hz); }
            }
            0x01 | 0x04 if n == 7 || n == 8 => { self.mode = Some(f[5]); }
            _ => {}
        }
    }
}
fn decode_hz(bcd: &[u8]) -> Option<u64> {
    let mut hz = 0u64;
    let mut scale = 1;
    for &b in bcd {
        if b & 15 > 9 || b >> 4 > 9 { return None; }
        hz += ((b >> 4)*10 + (b & 15)) as u64 * scale;
        scale *= 100;
    }
    Some(hz)
}
impl Default for Tuning { fn default() -> Self { Self::new() } }

#[cfg(test)]
mod receiver_tests {
    use super::*;
    use crate::deck::IC7300;
    #[test]
    fn radio_replies_broadcasts_and_invalid_bcd() {
        let mut t=Tuning::new();
        for &b in &[0xfe,0xfe,0xe9,0x94,0x03,0x00,0x50,0x04,0x14,0x00,0xfd] {t.feed(b,0x94);}
        assert_eq!(t.hz,Some(14045000));
        for &b in &[0xfe,0xfe,0x00,0x94,0x01,0x03,0x01,0xfd] {t.feed(b,0x94);}
        assert_eq!(t.mode,Some(3));
        for &b in &[0xfe,0xfe,0xe9,0x94,0x03,0xff,0,0,0,0,0xfd] {t.feed(b,0x94);}
        assert_eq!(t.hz,Some(14045000));
        for &b in &[0xfe,0xfe,0x94,0xe0,0x05,0,0,0,0,0,0xfd] {t.feed(b,0x94);}
        assert_eq!(t.hz,Some(14045000),"outgoing requests are not tuning state");
    }
    #[test]
    fn receiver_queries_use_mux_and_do_not_leak_to_clients() {
        let mut m=Mux::new();let mut out=[0;64];let keys=&IC7300.pages[0];m.receiver_reads(true);
        assert_eq!(m.to_radio(0,keys,0,0x94,&mut out),6);assert_eq!(&out[..6],&[0xfe,0xfe,0x94,ME,3,0xfd]);
        let mut forwarded=std::vec::Vec::new();let mut t=Tuning::new();
        for &b in &[0xfe,0xfe,ME,0x94,3,0,0x50,4,0x14,0,0xfd] {t.feed(b,0x94);m.from_radio(b,1,keys,0x94,&mut |b|forwarded.push(b),&mut |_,_|{});}
        assert_eq!(t.hz,Some(14045000));assert!(forwarded.is_empty());
        // Queue a complete client frame: its whole frame wins the next turn.
        m.from_client(&[0xfe,0xfe,0x94,0xe0,4,0xfd],2);
        assert_eq!(m.to_radio(2,keys,0,0x94,&mut out),6);assert_eq!(out[3],0xe0);
        assert_eq!(m.to_radio(3,keys,0,0x94,&mut out),0);
        assert_eq!(m.to_radio(110,keys,0,0x94,&mut out),6);assert_eq!(out[4],4);
    }
    #[test]
    fn ic9700_selection_brackets_keep_sub_band_changes_out_of_main() {
        let mut t = Tuning::new();
        fn reply(t: &mut Tuning, body: &[u8]) {
            for &b in [0xfe, 0xfe, ME, 0xa2].iter().chain(body).chain([0xfd].iter()) { t.feed(b, 0xa2); }
        }
        reply(&mut t, &[0x07,0xd2,0]);
        reply(&mut t, &[0x03,0,0,0x50,0x45,0x01]);
        reply(&mut t, &[0x04,5,1]);
        reply(&mut t, &[0x07,0xd2,0]);
        assert_eq!((t.hz,t.mode), (Some(145_500_000),Some(5)));
        reply(&mut t, &[0x07,0xd2,1]);
        reply(&mut t, &[0x03,0,0,0x10,0x35,0x04]);
        reply(&mut t, &[0x04,1,1]);
        reply(&mut t, &[0x07,0xd2,1]);
        reply(&mut t, &[0x03,0,0,0x10,0x96,0x12]);
        reply(&mut t, &[0x07,0xd2,1]);
        assert_eq!(t.receivers[1].hz, Some(1_296_100_000));
        assert_eq!(t.hz, Some(145_500_000));
        // Selection moved during a sample: discard it, including its mode.
        reply(&mut t, &[0x03,0,0,0,0,0]);
        reply(&mut t, &[0x04,3,1]);
        reply(&mut t, &[0x07,0xd2,0]);
        assert_eq!((t.hz,t.mode), (Some(145_500_000),Some(5)));
        // MAIN A/B command 25 must never be mistaken for receiver selection.
        reply(&mut t, &[0x25,1,0,0,0,0,0]);
        assert_eq!(t.receivers[1].hz, Some(1_296_100_000));
        reply(&mut t, &[0xfa]);
        reply(&mut t, &[0x03,0,0,0,0,0]);
        reply(&mut t, &[0x07,0xd2,0]);
        assert_eq!(t.hz, Some(145_500_000));
    }

    #[test]
    fn ic9700_poll_cycle_never_selects_a_control_band() {
        let mut m = Mux::new();
        m.receiver_reads(true);
        let mut out = [0;64];
        let keys = &crate::deck::IC9700.pages[0];
        for (i, body) in [&[7,0xd2][..], &[3], &[4], &[7,0xd2]].into_iter().enumerate() {
            let now = i as u64 * 400;
            let n = m.to_radio(now, keys, 0, 0xa2, &mut out);
            assert_eq!(&out[..4], &[0xfe,0xfe,0xa2,ME]);
            assert_eq!(&out[4..n-1], body);
            assert_eq!(out[n-1], 0xfd);
            for b in [0xfe,0xfe,ME,0xa2,0xfa,0xfd] {
                m.from_radio(b, now+1, keys, 0xa2, &mut |_| panic!("private reply leaked"), &mut |_,_| {});
            }
        }
    }
}
