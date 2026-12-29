//! The emulator's own CI-V controller: where the radio is tuned, read from
//! the firmware the way any CI-V program reads it, for the Receiver panel
//! (src/receiver) to point the KiwiSDR, rtl_tcp or recording at.
//!
//! **Why CI-V, not the model's state.** Every radio here knows its own
//! frequency and mode, and answers 03 and 04 with them on every release,
//! where the boards' copies of "the dial" differ per radio (the 7300's DSP
//! word carries the IF offset, the 7610's lives at a 1.45 address). One
//! read that works the same for all four is also the one that is right
//! whenever the radio is.
//!
//! **Without disturbing the user's programs.** The reads use their own
//! controller address, [`ME`] (input::civ's, so the two never meet), and
//! go onto the bus only between clients' whole frames, as a second program
//! on a real CI-V line would. What the radio sends to [`ME`], and anything
//! it echoes from [`ME`] ("USB Echo Back"), is taken off the wire before
//! the clients' copy is made, so wfview or WSJT-X sees exactly the bytes
//! it would without us. Frames are held only while being collected: a
//! client hears a frame at most one guest slice later than it would have.
//!
//! The reads run only while a receiver is connected (`Hub::set_asking`):
//! with none, nothing extra is ever on the bus and nothing is held back.
//! Transceive broadcasts (00 and 01, which the radios send on every dial
//! turn) are listened to as well, so a spun dial is followed straight
//! away rather than at the next read.

pub use input::civ::ME;

/// Between one answered read and the next.
const EVERY_NS: u64 = 200_000_000;
/// A read not answered in this long is given up (the radio busy, or off).
const TIMEOUT_NS: u64 = 500_000_000;
/// No CI-V frame is this long (the scope waveform, the longest, is under
/// 100 bytes); bytes beyond it were never a frame and go to the clients.
const FRAME_MAX: usize = 512;

#[derive(Default)]
pub struct Asker {
    /// The radio's CI-V address; 0 until the hub is made for a radio.
    civ: u8,
    on: bool,
    /// The frame being collected from the radio's output.
    frame: Vec<u8>,
    /// The read in flight, if any: frequency (false) or mode (true), and
    /// when it was sent.
    out: Option<(bool, u64)>,
    next: bool,
    next_at: u64,
    pub hz: Option<u64>,
    pub mode: Option<u8>,
}

impl Asker {
    pub fn new(civ: u8) -> Asker {
        Asker { civ, ..Asker::default() }
    }

    pub fn set_on(&mut self, on: bool) {
        if !on {
            self.out = None;
            self.hz = None;
            self.mode = None;
        }
        self.on = on && self.civ != 0;
    }

    /// The radio's frequency and CI-V mode, once both have been heard.
    pub fn tuned(&self) -> Option<(u64, u8)> {
        Some((self.hz?, self.mode?))
    }

    /// A read to put on the bus now, if one is due. Called only when no
    /// client's frame is waiting for the radio.
    pub fn due(&mut self, now_ns: u64) -> Option<[u8; 6]> {
        if !self.on {
            return None;
        }
        if let Some((_, at)) = self.out {
            if now_ns.saturating_sub(at) < TIMEOUT_NS {
                return None;
            }
            self.out = None;
        }
        if now_ns < self.next_at {
            return None;
        }
        let mode = self.next;
        self.next = !mode;
        self.out = Some((mode, now_ns));
        self.next_at = now_ns + EVERY_NS;
        Some([0xfe, 0xfe, self.civ, ME, if mode { 0x04 } else { 0x03 }, 0xfd])
    }

    /// The radio's output for this slice: what the clients should hear goes
    /// into `out`; ours is taken.
    pub fn filter(&mut self, bytes: &[u8], out: &mut Vec<u8>) {
        if !self.on {
            out.append(&mut self.frame);
            out.extend_from_slice(bytes);
            return;
        }
        for &b in bytes {
            if self.frame.is_empty() {
                if b == 0xfe {
                    self.frame.push(b);
                } else {
                    out.push(b);
                }
                continue;
            }
            self.frame.push(b);
            if b == 0xfd {
                let frame = std::mem::take(&mut self.frame);
                if !self.hear(&frame) {
                    out.extend_from_slice(&frame);
                }
            } else if self.frame.len() >= FRAME_MAX {
                out.append(&mut self.frame);
            }
        }
    }

    /// Learn from one whole frame; true if it was ours (not for clients).
    fn hear(&mut self, f: &[u8]) -> bool {
        // FE FE <to> <from> <cmd> ... FD, the preamble possibly doubled.
        let start = f.iter().position(|&b| b != 0xfe).unwrap_or(f.len());
        let body = &f[start..f.len() - 1];
        let [to, from, cmd, data @ ..] = body else { return false };
        let ours = *to == ME || *from == ME;
        if *from == self.civ && (*to == ME || *to == 0x00) {
            match (cmd, data) {
                (0x00 | 0x03, [bcd @ ..]) if bcd.len() == 5 => {
                    if let Some(hz) = bcd_hz(bcd) {
                        self.hz = Some(hz);
                    }
                }
                (0x01 | 0x04, [mode, ..]) if data.len() <= 2 => self.mode = Some(*mode),
                _ => {}
            }
            if *to == ME {
                self.out = None;
            }
        }
        ours
    }
}

fn bcd_hz(bcd: &[u8]) -> Option<u64> {
    let mut hz = 0;
    for &b in bcd.iter().rev() {
        if b & 15 > 9 || b >> 4 > 9 {
            return None;
        }
        hz = hz * 100 + u64::from(b >> 4) * 10 + u64::from(b & 15);
    }
    Some(hz)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frequency(to: u8, hz: u64) -> Vec<u8> {
        let mut f = vec![0xfe, 0xfe, to, 0xa4, if to == 0 { 0x00 } else { 0x03 }];
        let mut v = hz;
        for _ in 0..5 {
            f.push(((v / 10 % 10) << 4 | v % 10) as u8);
            v /= 100;
        }
        f.push(0xfd);
        f
    }

    /// Our reads go out in turn, wait for their answer and are taken off
    /// the clients' copy; a client's own exchange, a broadcast and stray
    /// bytes pass through untouched, split across slices anywhere.
    #[test]
    fn reads_are_ours_alone_and_everything_else_passes() {
        let mut a = Asker::new(0xa4);
        assert_eq!(a.due(0), None, "nothing until a receiver is connected");
        a.set_on(true);
        assert_eq!(a.due(0), Some([0xfe, 0xfe, 0xa4, ME, 0x03, 0xfd]));
        assert_eq!(a.due(1_000_000_000 / 10), None, "one read at a time");

        let client = frequency(0xe0, 7_074_000);
        let ours = frequency(ME, 14_074_000);
        let broadcast = frequency(0x00, 14_075_500);
        let mut wire = vec![0x55];
        wire.extend(&client);
        wire.extend(&ours);
        let mut heard = Vec::new();
        let (first, second) = wire.split_at(9);
        a.filter(first, &mut heard);
        a.filter(second, &mut heard);
        let mut want = vec![0x55];
        want.extend(&client);
        assert_eq!(heard, want);
        assert_eq!(a.hz, Some(14_074_000), "a client's answer is not ours to learn from");

        assert_eq!(a.due(150_000_000), None, "not before the gap");
        assert_eq!(a.due(200_000_000), Some([0xfe, 0xfe, 0xa4, ME, 0x04, 0xfd]));
        let mut heard = Vec::new();
        a.filter(&[0xfe, 0xfe, ME, 0xa4, 0x04, 0x01, 0x02, 0xfd], &mut heard);
        a.filter(&broadcast, &mut heard);
        assert_eq!(heard, broadcast, "the broadcast still reaches the clients");
        assert_eq!(a.tuned(), Some((14_075_500, 0x01)));

        // Echoed back by "USB Echo Back": ours too.
        let mut heard = Vec::new();
        a.filter(&[0xfe, 0xfe, 0xa4, ME, 0x03, 0xfd], &mut heard);
        assert!(heard.is_empty());
    }

    /// An unanswered read is given up rather than stopping the reads, and
    /// switching off hands back a half-collected frame and forgets the
    /// radio's state.
    #[test]
    fn a_silent_radio_and_switching_off() {
        let mut a = Asker::new(0x94);
        a.set_on(true);
        assert!(a.due(0).is_some());
        assert_eq!(a.due(400_000_000), None);
        assert!(a.due(500_000_000).is_some());
        let mut heard = Vec::new();
        a.filter(&[0xfe, 0xfe, 0xe0], &mut heard);
        assert!(heard.is_empty());
        a.hz = Some(1);
        a.set_on(false);
        a.filter(&[0x94], &mut heard);
        assert_eq!(heard, [0xfe, 0xfe, 0xe0, 0x94]);
        assert_eq!(a.tuned(), None);
        assert_eq!(a.due(10_000_000_000), None);
    }
}
