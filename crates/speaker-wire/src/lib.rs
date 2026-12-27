//! Receive-only speaker framing. All integers and PCM are little endian.
//! Each packet: IHA1, rate:u32, sequence:u32, channels:u8, format:u8 (=1,
//! s16le), samples per channel:u16 (=960), then interleaved PCM. Sequence
//! advances for every 20 ms produced, including packets discarded by the Pi.
#![no_std]
pub const RATE: u32 = 48_000;
pub const SAMPLES: usize = 960;
pub const HEADER: usize = 16;
pub const MAX_PACKET: usize = HEADER + SAMPLES * 4;
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header {
    pub sequence: u32,
    pub channels: u8,
}
impl Header {
    pub fn encode(self) -> [u8; HEADER] {
        let mut b = [0; HEADER];
        b[..4].copy_from_slice(b"IHA1");
        b[4..8].copy_from_slice(&RATE.to_le_bytes());
        b[8..12].copy_from_slice(&self.sequence.to_le_bytes());
        b[12] = self.channels;
        b[13] = 1;
        b[14..16].copy_from_slice(&(SAMPLES as u16).to_le_bytes());
        b
    }
    pub fn parse(b: &[u8; HEADER]) -> Option<Self> {
        if &b[..4] != b"IHA1"
            || u32::from_le_bytes(b[4..8].try_into().ok()?) != RATE
            || !(1..=2).contains(&b[12])
            || b[13] != 1
            || u16::from_le_bytes(b[14..16].try_into().ok()?) as usize != SAMPLES
        {
            return None;
        }
        Some(Self {
            sequence: u32::from_le_bytes(b[8..12].try_into().ok()?),
            channels: b[12],
        })
    }
    pub fn pcm_bytes(self) -> usize {
        SAMPLES * self.channels as usize * 2
    }
}
#[derive(Clone, Copy)]
pub struct Frame {
    pub header: Header,
    pub pcm: [i16; SAMPLES * 2],
}
impl Frame {
    pub const EMPTY: Self = Self {
        header: Header {
            sequence: 0,
            channels: 1,
        },
        pcm: [0; SAMPLES * 2],
    };
    pub fn encode(&self, out: &mut [u8; MAX_PACKET]) -> usize {
        out[..HEADER].copy_from_slice(&self.header.encode());
        for (s, b) in self.pcm[..SAMPLES * self.header.channels as usize]
            .iter()
            .zip(out[HEADER..].chunks_exact_mut(2))
        {
            b.copy_from_slice(&s.to_le_bytes());
        }
        HEADER + self.header.pcm_bytes()
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn header_roundtrip_and_invalid_fields() {
        for channels in [1, 2] {
            let h = Header {
                sequence: u32::MAX,
                channels,
            };
            assert_eq!(Header::parse(&h.encode()), Some(h));
            for i in [0, 4, 12, 13, 14, 15] {
                let mut b = h.encode();
                b[i] = 255;
                assert_eq!(Header::parse(&b), None);
            }
        }
        let mut f = Frame::EMPTY;
        f.pcm[0] = -1234;
        let mut b = [0; MAX_PACKET];
        assert_eq!(f.encode(&mut b), HEADER + SAMPLES * 2);
        assert_eq!(&b[HEADER..HEADER + 2], &(-1234i16).to_le_bytes());
    }
}
