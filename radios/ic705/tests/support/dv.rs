//! Synthetic source -> production channel filter/discriminator -> RF wire.
use parts::{
    iq::{Adapter, Calibration, Chain, Mode},
    rflink::RfSink,
};

#[path = "../../../../crates/parts/tests/support/dstar.rs"]
pub mod fixture;

struct Wire(Vec<Vec<u8>>);
impl RfSink for Wire {
    fn audio(&mut self, _: u32, _: &[i16]) {
        panic!("DV leaked into analog audio");
    }
    fn discriminator(&mut self, rate: u32, pcm: &[i16]) {
        let mut frame = b"RFD\0".to_vec();
        frame.extend((4 + pcm.len() as u32 * 2).to_le_bytes());
        frame.extend(rate.to_le_bytes());
        for sample in pcm {
            frame.extend(sample.to_le_bytes());
        }
        self.0.push(frame);
    }
    fn vfo(&mut self, hz: i64) {
        let mut frame = b"RFV\0\x08\0\0\0".to_vec();
        frame.extend((hz as f64).to_le_bytes());
        self.0.push(frame);
    }
    fn off(&mut self) {}
}
impl Adapter for Wire {
    fn calibration(&self) -> Calibration {
        Calibration::RELATIVE
    }
}

pub fn wire(iq: &[[i32; 2]]) -> Vec<Vec<u8>> {
    let mut chain = Chain::<512>::new(fixture::RATE, fixture::CENTRE);
    chain.tune(fixture::CENTRE, Mode::Dv);
    let mut wire = Wire(Vec::new());
    for chunk in iq.chunks(480) {
        chain.process(chunk, &mut wire);
    }
    wire.0
}
