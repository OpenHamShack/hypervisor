#![cfg(feature = "snapshot")]
use hv_core::{
    i2c::{I2cPair, I2cTarget},
    snapshot::{Result, State, Write},
};
use parts::{
    eeprom24::Eeprom24,
    iq::{Chain, Mode},
};
struct Bytes(Vec<u8>);
impl Write for Bytes {
    fn bytes(&mut self, b: &[u8]) -> Result<()> {
        self.0.extend_from_slice(b);
        Ok(())
    }
}
fn encode(v: &impl State) -> Vec<u8> {
    let mut w = Bytes(vec![]);
    v.save(&mut w).unwrap();
    w.0
}

#[test]
fn selected_eeprom_bus_resumes_inside_its_address_phase() {
    fn bus() -> I2cPair<Eeprom24<4096>, Eeprom24<4096>> {
        I2cPair::new(Eeprom24::new(0x50, 32, 0), Eeprom24::new(0x51, 32, 0))
    }
    let mut a = bus();
    assert!(a.start(100, 0x51, false));
    a.write(1);
    let saved = encode(&a);
    let mut b = bus();
    b.load(&mut &saved[..]).unwrap();
    for v in [&mut a, &mut b] {
        v.write(7);
        v.write(0xa5);
        v.stop(500);
    }
    assert_eq!(encode(&a), encode(&b));
    assert_eq!(b.b.contents()[263], 0xa5);
    assert_eq!(b.a.contents()[263], 0);
}

#[test]
fn resampler_demodulator_and_partial_fft_continue_bit_exactly() {
    let mut a = Box::new(Chain::<2048, 689>::new(192_000, 10_000_000));
    a.tune(10_001_000, Mode::Fm);
    let sample = |n: i32| [n.wrapping_mul(7919) & 0x7fff, n.wrapping_mul(103) & 0x7fff];
    for n in 0..731 {
        a.push(sample(n));
    }
    let saved = encode(&*a);
    let mut b = Box::new(Chain::<2048, 689>::new(192_000, 0));
    b.load(&mut &saved[..]).unwrap();
    for n in 731..5000 {
        assert_eq!(a.push(sample(n)), b.push(sample(n)));
    }
    let mut x = [0; 2048];
    let mut y = [0; 2048];
    assert_eq!(a.sweep(&mut x), b.sweep(&mut y));
    assert_eq!(x, y);
    assert_eq!(encode(&*a), encode(&*b));
}

#[test]
fn if_filter_nco_and_partial_pcm_continue_bit_exactly() {
    use parts::{iq::IfFilter, rflink::RfSink};
    #[derive(Default)]
    struct Sink(Vec<i16>);
    impl RfSink for Sink {
        fn audio(&mut self, _: u32, _: &[i16]) {}
        fn if_audio(&mut self, pcm: &[i16]) { self.0.extend_from_slice(pcm); }
        fn off(&mut self) {}
    }
    let mut a = Box::new(Chain::<512>::new(44_100, 145_500_000));
    a.tune(145_501_000, Mode::Usb);
    a.set_if_filter(Some(IfFilter::modelled(Mode::Usb, 2400)));
    let sample = |n: i32| [(n * 7919) % 32767, (n * 103) % 32767];
    let mut sink = Sink::default();
    for n in 0..731 { a.receive_if(sample(n), &mut sink); }
    let saved = encode(&*a);
    let mut b = Box::new(Chain::<512>::new(44_100, 0));
    b.load(&mut &saved[..]).unwrap();
    let (mut x, mut y) = (Sink::default(), Sink::default());
    for n in 731..5000 {
        a.receive_if(sample(n), &mut x);
        b.receive_if(sample(n), &mut y);
    }
    a.finish_if(&mut x); b.finish_if(&mut y);
    assert_eq!(x.0, y.0);
    assert_eq!(encode(&*a), encode(&*b));
}
