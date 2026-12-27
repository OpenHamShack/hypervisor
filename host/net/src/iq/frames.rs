//! Shared chain outputs carried by the existing core-3 -> core-0 RF link.
use super::frame;
use parts::{
    iq::{Adapter, Calibration},
    rflink::RfSink,
};

pub(super) struct Frames {
    pub send: bool,
    pub calibration: Calibration,
}
impl Adapter for Frames {
    fn calibration(&self) -> Calibration {
        self.calibration
    }
}
impl RfSink for Frames {
    fn iq(&mut self, rate: u32, centre: i64, dial: i64, iq: &[[i16; 2]]) {
        if !self.send { return; }
        let mut b = [0u8; 20 + 256 * 4];
        for chunk in iq.chunks(256) {
            b[..4].copy_from_slice(&rate.to_le_bytes());
            b[4..12].copy_from_slice(&centre.to_le_bytes());
            b[12..20].copy_from_slice(&dial.to_le_bytes());
            for (out, sample) in b[20..].chunks_exact_mut(4).zip(chunk) {
                out[..2].copy_from_slice(&sample[0].to_le_bytes());
                out[2..].copy_from_slice(&sample[1].to_le_bytes());
            }
            frame(b'I', &b[..20 + chunk.len() * 4]);
        }
    }
    fn if_audio(&mut self, pcm: &[i16]) {
        if !self.send { return; }
        let mut body = [0; 8 + 64 * 2];
        let n = parts::rflink::if_payload(pcm, &mut body).unwrap();
        frame(b'F', &body[..n]);
    }
    fn audio(&mut self, rate: u32, pcm: &[i16]) {
        self.samples(b'A', rate, pcm);
    }
    fn discriminator(&mut self, rate: u32, pcm: &[i16]) {
        self.samples(b'D', rate, pcm);
    }
    fn level(&mut self, dbm10: i32) {
        if self.send { frame(b'L', &dbm10.to_le_bytes()); }
    }
    fn vfo(&mut self, hz: i64) {
        if self.send { frame(b'V', &(hz as f64).to_le_bytes()); }
    }
    fn reference(&mut self, dbm10: i32) {
        if self.send { frame(b'R', &(dbm10 as f64 / 10.0).to_le_bytes()); }
    }
    fn spectrum(&mut self, _: u64, start: i64, step: i64, levels: &[i16]) {
        self.spectrum_frame(start, step, levels);
    }
    fn off(&mut self) {
        if self.send { frame(b'O', &[]); }
    }
}
impl Frames {
    pub(super) fn samples(&mut self, typ: u8, rate: u32, pcm: &[i16]) {
        if !self.send {
            return;
        }
        let mut b = [0u8; 2052];
        assert!(pcm.len() <= 1024);
        b[..4].copy_from_slice(&rate.to_le_bytes());
        for (out, v) in b[4..].chunks_exact_mut(2).zip(pcm) {
            out.copy_from_slice(&v.to_le_bytes());
        }
        frame(typ, &b[..4 + pcm.len() * 2]);
    }
    fn spectrum_frame(&mut self, start: i64, step: i64, levels: &[i16]) {
        if !self.send {
            return;
        }
        let mut b = [0u8; 20 + 4096 * 2];
        assert!(levels.len() <= 4096);
        b[..8].copy_from_slice(&(start as f64 / 1000.0).to_le_bytes());
        b[8..16].copy_from_slice(&(step as f64 / 1000.0).to_le_bytes());
        b[16..20].copy_from_slice(&(levels.len() as u32).to_le_bytes());
        for (out, v) in b[20..].chunks_exact_mut(2).zip(levels) {
            out.copy_from_slice(&v.to_le_bytes());
        }
        frame(b'S', &b[..20 + levels.len() * 2]);
    }
}
