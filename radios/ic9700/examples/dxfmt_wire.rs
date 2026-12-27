//! Local stdio peer for private E1.50 receive slices. No firmware included.
use hv_core::mmio::{Ctx, testkit::Ram};
use ic9700::{audio::Config, board::Board};
use parts::iq::{Adapter, Calibration, Chain, Mode};
use parts::rflink::RfSink;
use rza1::ssif::SsifPeer;
use std::io::{self, BufRead, Write};
struct Output<'a>(&'a mut Board, usize);
impl Adapter for Output<'_> {
    fn calibration(&self) -> Calibration { Calibration::RELATIVE }
}
impl RfSink for Output<'_> {
    fn audio(&mut self, rate: u32, pcm: &[i16]) { self.0.parts.audio.rf_audio_for(self.1, rate, pcm); }
    fn level(&mut self, value: i32) { self.0.parts.fpga.set_level(self.1, value); }
    fn off(&mut self) { self.0.parts.audio.rf_off_for(self.1); }
}
fn main() {
    std::thread::Builder::new().stack_size(32 << 20).spawn(run).unwrap().join().unwrap();
}
fn run() {
    let mut b = Box::new(Board::new(&[], 0, &[]));
    b.parts.audio.set_config(Config::SILENT);
    let mut chains = core::array::from_fn::<_, 2, _>(|_| Box::new(Chain::<512,475>::new(48_000, 0)));
    let mut ram = Ram::new(0x20000000, 0x1000);
    let mut now = 0;
    for line in io::stdin().lock().lines() {
        let line = line.unwrap();
        let mut p = line.split_whitespace();
        let cmd = p.next().unwrap();
        let mut n = || u64::from_str_radix(p.next().unwrap(), 16).unwrap();
        let ctx = Ctx { now_ns: now };
        let v = match cmd {
            "reset" => {
                b = Box::new(Board::new(&[], 0, &[])); b.parts.audio.set_config(Config::SILENT);
                chains = core::array::from_fn(|_| Box::new(Chain::new(48_000, 0))); now = 0; 0
            }
            "time" => { now = n(); b.run_due(&Ctx { now_ns: now }, &mut ram); 0 }
            "read" => { let addr = n() as u32; let size = n() as u8;
                b.read(&ctx, addr, size, &mut ram).unwrap().0 }
            "write" => { let addr = n() as u32; let size = n() as u8; let v = n() as u32;
                b.write(&ctx, addr, size, v, &mut ram).unwrap(); 0 }
            "iq" => {
                let rx = n() as usize; let mode = Mode::civ(n() as u8);
                assert!(rx < 2); chains[rx].tune(0, mode);
                let words: Vec<i32> = p.map(|w| u16::from_str_radix(w,16).unwrap() as i16 as i32).collect();
                assert!(words.len() % 2 == 0 && words.len() <= 16384);
                for w in words.chunks_exact(2) { chains[rx].receive([w[0],w[1]], &mut Output(&mut b,rx)); }
                chains[rx].finish(&mut Output(&mut b,rx)); 0
            }
            "fmt" => {
                let mut words = [0u32;144]; b.parts.audio.rx_block(5,0,2,&mut words);
                for w in words { print!("{w:08x} "); }
                println!(); io::stdout().flush().unwrap(); continue;
            }
            "off" => { b.parts.audio.rf_off(); 0 }
            _ => panic!("unknown command"),
        };
        println!("{v:x}"); io::stdout().flush().unwrap();
    }
}
