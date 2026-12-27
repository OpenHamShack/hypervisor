//! Host-only private-firmware test peer. Original audio in, board MMIO out.
//! No socket, firmware image, text injection or transmitter.
use hv_core::mmio::{Ctx, testkit::Ram};
use ic7300::{board::Board, dsp_audio::Config};
use std::io::{self, BufRead, Write};
fn main() {
    let mut board = Box::new(Board::new(&[], 0, &[]));
    board.parts.dsp.audio.set_config(Config::SILENT);
    let mut ram = Ram::new(0x20000000, 0x1000);
    let mut now = 0;
    for line in io::stdin().lock().lines() {
        let line = line.unwrap();
        let mut p = line.split_whitespace();
        let command = p.next().expect("command");
        let mut n = || u64::from_str_radix(p.next().expect("argument"), 16).unwrap();
        let ctx = Ctx { now_ns: now };
        let value = match command {
            "time" => {
                now = n();
                board.run_due(&Ctx { now_ns: now }, &mut ram);
                0
            }
            "read" => {
                let a = n() as u32;
                let size = n() as u8;
                board.read(&ctx, a, size, &mut ram).expect("mapped MMIO").0
            }
            "write" => {
                let a = n() as u32;
                let size = n() as u8;
                let v = n() as u32;
                board
                    .write(&ctx, a, size, v, &mut ram)
                    .expect("mapped MMIO");
                0
            }
            "command" => {
                board.parts.dsp.command(n() as u32);
                board.parts.dsp.next_word();
                board.parts.dsp.next_word();
                0
            }
            "audio" => {
                let rate = n() as u32;
                let mut payload = rate.to_le_bytes().to_vec();
                for word in p {
                    payload.extend((u16::from_str_radix(word, 16).unwrap() as i16).to_le_bytes());
                }
                let mut data = vec![b'R', b'F', b'A', 0];
                data.extend((payload.len() as u32).to_le_bytes());
                data.extend(payload);
                board.rf_feed(&ctx, &data, &mut ram);
                0
            }
            "reset" => {
                board = Box::new(Board::new(&[], 0, &[]));
                board.parts.dsp.audio.set_config(Config::SILENT);
                now = 0;
                0
            }
            "off" => {
                board.parts.dsp.audio.rf_off();
                0
            }
            _ => panic!("unknown command"),
        };
        println!("{value:x}");
        io::stdout().flush().unwrap();
    }
}
