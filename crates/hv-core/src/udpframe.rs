//! Datagrams between a guest's network processor model (core 0) and the
//! host's UDP sockets (the network core), as frames in a byte ring.
//!
//! The IC-705's WLAN module carries UDP for the firmware's own sockets
//! (radios/ic705 wlan). The model owns the socket API the firmware sees;
//! the host owns real sockets on the Pi's addresses. Between them only
//! these frames move, through a pair of `bytering`s, so neither side knows
//! the other's types and the hypervisor in the middle copies bytes.
//!
//! A frame is a 12-byte header and its data:
//!
//! | Bytes | |
//! |---|---|
//! | 0 | kind |
//! | 1 | 0 |
//! | 2-3 | data length (LE) |
//! | 4-5 | the guest's local port (LE) |
//! | 6-9 | the peer's IPv4 address, as written (192.0.2.208 is c0 00 02 d0) |
//! | 10-11 | the peer's port (LE) |
//!
//! A frame is pushed whole or not at all (`fits`), and a ring publishes a
//! push at once, so the reader always finds whole frames.

pub const HEADER: usize = 12;
/// Data in one frame: an Ethernet MTU's UDP payload.
pub const MAX_DATA: usize = 1472;
pub const MAX: usize = HEADER + MAX_DATA;

/// Guest to host: open a socket on `port` on every address the host has.
pub const BIND: u8 = 1;
/// Guest to host: close it.
pub const UNBIND: u8 = 2;
/// Guest to host: send the data from `port` to the peer.
pub const SEND: u8 = 3;
/// Host to guest: the data arrived on `port` from the peer.
pub const RECV: u8 = 4;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    pub kind: u8,
    pub len: u16,
    pub port: u16,
    pub peer: [u8; 4],
    pub peer_port: u16,
}

impl Header {
    pub fn encode(&self) -> [u8; HEADER] {
        let mut h = [0u8; HEADER];
        h[0] = self.kind;
        h[2..4].copy_from_slice(&self.len.to_le_bytes());
        h[4..6].copy_from_slice(&self.port.to_le_bytes());
        h[6..10].copy_from_slice(&self.peer);
        h[10..12].copy_from_slice(&self.peer_port.to_le_bytes());
        h
    }

    pub fn decode(h: &[u8]) -> Option<Header> {
        if h.len() < HEADER || h[1] != 0 {
            return None;
        }
        let len = u16::from_le_bytes([h[2], h[3]]);
        (len as usize <= MAX_DATA).then(|| Header {
            kind: h[0],
            len,
            port: u16::from_le_bytes([h[4], h[5]]),
            peer: [h[6], h[7], h[8], h[9]],
            peer_port: u16::from_le_bytes([h[10], h[11]]),
        })
    }
}

/// Write a frame into `out`; its length, or 0 if it does not fit.
pub fn put(out: &mut [u8], h: Header, data: &[u8]) -> usize {
    let n = HEADER + data.len();
    if data.len() > MAX_DATA || out.len() < n {
        return 0;
    }
    let h = Header { len: data.len() as u16, ..h };
    out[..HEADER].copy_from_slice(&h.encode());
    out[HEADER..n].copy_from_slice(data);
    n
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_frame_round_trips() {
        let h = Header { kind: SEND, len: 0, port: 50001, peer: [192, 168, 1, 208], peer_port: 49152 };
        let mut b = [0u8; 64];
        let n = put(&mut b, h, b"hello");
        assert_eq!(n, HEADER + 5);
        let d = Header::decode(&b[..n]).unwrap();
        assert_eq!(d, Header { len: 5, ..h });
        assert_eq!(&b[HEADER..n], b"hello");
        assert_eq!(put(&mut b[..10], h, b"x"), 0, "no room");
        b[1] = 1;
        assert_eq!(Header::decode(&b), None, "not a frame");
    }
}
