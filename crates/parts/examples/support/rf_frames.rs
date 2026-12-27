use parts::{iq::{Adapter, Calibration}, rflink::RfSink};
pub struct Frames {
    pub rx: u8,
    pub rows: bool,
    pub bytes: Vec<u8>,
}
impl Frames {
    fn frame(&mut self, typ: u8, body: &[u8]) {
        self.bytes.extend_from_slice(&[b'R', b'F', typ, self.rx]);
        self.bytes
            .extend_from_slice(&(body.len() as u32).to_le_bytes());
        self.bytes.extend_from_slice(body);
    }
}
impl Adapter for Frames {
    fn calibration(&self) -> Calibration {
        Calibration::RELATIVE
    }
}
impl RfSink for Frames {
    fn audio(&mut self, rate: u32, samples: &[i16]) {
        let mut body = rate.to_le_bytes().to_vec();
        for s in samples {
            body.extend_from_slice(&s.to_le_bytes());
        }
        self.frame(b'A', &body);
    }
    fn discriminator(&mut self, rate: u32, pcm: &[i16]) {
        let mut body = rate.to_le_bytes().to_vec();
        for v in pcm { body.extend_from_slice(&v.to_le_bytes()); }
        self.frame(b'D', &body);
    }
    fn if_audio(&mut self, pcm: &[i16]) {
        let mut body = vec![0; 8 + pcm.len() * 2];
        parts::rflink::if_payload(pcm, &mut body).unwrap();
        self.frame(b'F', &body);
    }
    fn level(&mut self, dbm10: i32) {
        self.frame(b'L', &dbm10.to_le_bytes());
    }
    fn spectrum(&mut self, _: u64, start: i64, step: i64, bins: &[i16]) {
        if !self.rows {
            return;
        }
        let mut body = Vec::with_capacity(20 + bins.len() * 2);
        body.extend_from_slice(&(start as f64 / 1000.).to_le_bytes());
        body.extend_from_slice(&(step as f64 / 1000.).to_le_bytes());
        body.extend_from_slice(&(bins.len() as u32).to_le_bytes());
        for v in bins {
            body.extend_from_slice(&v.to_le_bytes());
        }
        self.frame(b'S', &body);
    }
    fn off(&mut self) {
        self.frame(b'O', &[]);
    }
}
