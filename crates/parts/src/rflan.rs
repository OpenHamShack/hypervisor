//! Ethernet ingress for QEMU's virtual LAN cable, carried on the RF
//! stream (rflink.rs framing) because QEMU's raspi4b has only two UARTs
//! and no NIC: the PL011 is RF and the mini UART is the guest's SCIF0.
//!
//! The host side (tools/qemu_lan.py) sends each received Ethernet frame,
//! without preamble or FCS, as an RF frame of type `E`, receiver 0:
//! `RF E \0 <u32 le length> <frame>`. Egress already has its own line on
//! the return channel (`rflink::ethernet_line`).
//!
//! `EtherDemux` sits in front of `RfLink::feed`: it lifts `E` frames out
//! and passes every other byte through unchanged and in order, so the RF
//! parser sees exactly the stream it would have seen without the cable.
//! It follows frame lengths the same way RfLink does (including RfLink's
//! slide-by-one-byte resync on a header that is not "RF"), so a payload
//! byte that happens to read "RFE" is never mistaken for a frame start.
//! Only builds with the `qemu-lan` feature put this in the path; the Pi
//! has a real NIC and RF never carries Ethernet there.

use crate::rflink::MAX_PAYLOAD;

pub const TYPE: u8 = b'E';
/// Largest frame accepted (1500 MTU + header + one VLAN tag, with room).
pub const FRAME_MAX: usize = 1536;
/// Ethernet header: anything shorter is not a frame.
pub const FRAME_MIN: usize = 14;

pub struct EtherDemux {
    hdr: [u8; 8],
    hlen: usize,
    /// Payload bytes still to come in the current frame.
    left: u32,
    /// Whether the current frame is ours (`Some(capture?)`) or RF's (`None`).
    ether: Option<bool>,
    frame: [u8; FRAME_MAX],
    flen: usize,
    pub frames: u64,
    pub dropped: u64,
}

impl Default for EtherDemux {
    fn default() -> Self { Self::new() }
}

impl EtherDemux {
    pub const fn new() -> Self {
        Self { hdr: [0; 8], hlen: 0, left: 0, ether: None, frame: [0; FRAME_MAX], flen: 0, frames: 0, dropped: 0 }
    }

    /// A new connection: any partial frame belongs to the old one.
    pub fn reset(&mut self) {
        self.hlen = 0;
        self.left = 0;
        self.ether = None;
        self.flen = 0;
    }

    /// Splits `data`: RF bytes are copied to `out` (which must hold
    /// `data.len() + 8`, the header held back from an earlier call) and
    /// their count returned; each complete Ethernet frame goes to `eth`.
    pub fn push(&mut self, data: &[u8], out: &mut [u8], eth: &mut dyn FnMut(&[u8])) -> usize {
        assert!(out.len() >= data.len() + 8);
        let mut n = 0;
        let mut i = 0;
        while i < data.len() {
            if self.left > 0 {
                let take = (self.left as usize).min(data.len() - i);
                let chunk = &data[i..i + take];
                match self.ether {
                    None => {
                        out[n..n + take].copy_from_slice(chunk);
                        n += take;
                    }
                    Some(true) => {
                        self.frame[self.flen..self.flen + take].copy_from_slice(chunk);
                        self.flen += take;
                    }
                    Some(false) => {}
                }
                i += take;
                self.left -= take as u32;
                if self.left == 0 {
                    self.end(eth);
                }
                continue;
            }
            self.hdr[self.hlen] = data[i];
            self.hlen += 1;
            i += 1;
            if self.hlen < 8 {
                continue;
            }
            let len = u32::from_le_bytes([self.hdr[4], self.hdr[5], self.hdr[6], self.hdr[7]]);
            if &self.hdr[..2] != b"RF" || len > MAX_PAYLOAD {
                // RfLink slides one byte on this header; so do we, and it
                // sees the byte we let go.
                out[n] = self.hdr[0];
                n += 1;
                self.hdr.copy_within(1.., 0);
                self.hlen = 7;
                continue;
            }
            self.hlen = 0;
            if self.hdr[2] == TYPE {
                let fits = self.hdr[3] == 0 && (FRAME_MIN..=FRAME_MAX).contains(&(len as usize));
                self.ether = Some(fits);
                self.flen = 0;
                if !fits {
                    self.dropped += 1;
                }
            } else {
                self.ether = None;
                out[n..n + 8].copy_from_slice(&self.hdr);
                n += 8;
            }
            self.left = len;
            if len == 0 {
                self.end(eth);
            }
        }
        n
    }

    fn end(&mut self, eth: &mut dyn FnMut(&[u8])) {
        if self.ether == Some(true) {
            self.frames += 1;
            eth(&self.frame[..self.flen]);
        }
        self.ether = None;
        self.flen = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;
    use std::vec::Vec;

    fn rf(t: u8, rx: u8, payload: &[u8]) -> Vec<u8> {
        let mut v = Vec::from(&b"RF"[..]);
        v.push(t);
        v.push(rx);
        v.extend((payload.len() as u32).to_le_bytes());
        v.extend(payload);
        v
    }

    fn run(d: &mut EtherDemux, stream: &[u8], piece: usize) -> (Vec<u8>, Vec<Vec<u8>>) {
        let mut rf_out = Vec::new();
        let mut frames = Vec::new();
        for chunk in stream.chunks(piece) {
            let mut out = std::vec![0; chunk.len() + 8];
            let n = d.push(chunk, &mut out, &mut |f| frames.push(f.to_vec()));
            rf_out.extend(&out[..n]);
        }
        (rf_out, frames)
    }

    #[test]
    fn lifts_frames_and_leaves_rf_byte_identical_in_any_split() {
        let eth1: Vec<u8> = (0..60u8).collect();
        // A payload that contains a fake "RFE" header must stay RF payload.
        let mut tricky = rf(b'E', 0, &[0; 20]);
        tricky.extend([1, 2, 3]);
        let a = rf(b'A', 0, &tricky);
        let eth2: Vec<u8> = (0..1514).map(|i| (i * 7) as u8).collect();
        let s = rf(b'S', 1, &[9; 40]);
        let mut stream = Vec::new();
        stream.extend(&a);
        stream.extend(rf(TYPE, 0, &eth1));
        stream.extend(&s);
        stream.extend(rf(TYPE, 0, &eth2));
        stream.extend(rf(b'O', 0, &[]));
        let mut want_rf = a.clone();
        want_rf.extend(&s);
        want_rf.extend(rf(b'O', 0, &[]));
        for piece in [1, 2, 3, 7, 8, 9, 64, 4096] {
            let mut d = EtherDemux::new();
            let (got_rf, frames) = run(&mut d, &stream, piece);
            assert_eq!(got_rf, want_rf, "piece {piece}");
            assert_eq!(frames, [eth1.clone(), eth2.clone()], "piece {piece}");
            assert_eq!((d.frames, d.dropped), (2, 0));
        }
    }

    #[test]
    fn garbage_slides_through_to_rflink_and_resyncs() {
        let eth: Vec<u8> = (0..14u8).collect();
        let mut stream = Vec::from(&b"xyzRQ"[..]);
        stream.extend(rf(TYPE, 0, &eth));
        let (got_rf, frames) = run(&mut EtherDemux::new(), &stream, 3);
        assert_eq!(got_rf, b"xyzRQ");
        assert_eq!(frames, [eth]);
    }

    #[test]
    fn bad_ether_frames_are_consumed_not_delivered_or_passed_to_rf() {
        let mut stream = rf(TYPE, 0, &[1; 10]); // runt
        stream.extend(rf(TYPE, 1, &[2; 60])); // not receiver 0
        stream.extend(rf(TYPE, 0, &[3; FRAME_MAX + 1])); // giant
        stream.extend(rf(b'L', 0, &[4; 4]));
        let mut d = EtherDemux::new();
        let (got_rf, frames) = run(&mut d, &stream, 5);
        assert_eq!(got_rf, rf(b'L', 0, &[4; 4]));
        assert!(frames.is_empty());
        assert_eq!((d.frames, d.dropped), (0, 3));
    }

    #[test]
    fn reset_drops_a_partial_frame() {
        let full = rf(TYPE, 0, &[5; 60]);
        let mut d = EtherDemux::new();
        let (_, frames) = run(&mut d, &full[..30], 30);
        assert!(frames.is_empty());
        d.reset();
        let (got_rf, frames) = run(&mut d, &full, 11);
        assert!(got_rf.is_empty());
        assert_eq!(frames.len(), 1);
    }
}
