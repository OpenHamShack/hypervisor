//! The IC-9700 scope rows a guest would DMA from CS1 +0x840, for an I/Q
//! file, on the host: the same Chain that `tools/rf_feed.py --source file:`
//! runs (crates/parts/examples/ohs_rf_file.rs) feeding the same
//! `receive::Receive` adapter and `fpga::Scope` that hv runs, so the bytes
//! are the model's own, not a re-derivation of its mapping.
//!
//!   cargo run --release -p ic9700 --example scope_rows -- \
//!       IQ.ci16 RATE CENTRE_HZ CONTROL OUT.rows [SECONDS]
//!
//! CONTROL is the unit's control word as the guest writes it: 0x20 is
//! stock E1.50's (speed 0, 29 rows/s, averaging 1), 0x28 the hand-over software's
//! (speed 1, 8 rows/s, averaging 1). The scope is MAIN's unit at a 200 kHz
//! span centred on CENTRE_HZ, MAIN tuned there in FM. OUT.rows holds one
//! record per published row: u64 source nanoseconds (LE), then the 475
//! bytes. Every row the model publishes is taken at once (the guest's
//! request advanced immediately), so this is the densest row stream a
//! guest could read; a slower reader sees a subset, never other values.
//!
//! Why on the host rather than scraped from a QEMU run: the guest reads
//! these bytes with DMA and keeps no copy a console can print, and the
//! A/B question is first of all "are the signal's bins there at all".
use ic9700::{audio::{Config, FpgaAudio}, fpga::{Fpga, BINS}, receive::{self, Receive}};
use parts::iq::{Chain, IfFilter, Mode, Tuning};
use std::{env, error::Error, fs, io::Write};

struct Sink<'a> { rx: Receive<'a>, now: u64, rows: Vec<(u64, [u8; BINS])> }
impl parts::iq::Adapter for Sink<'_> {
    fn calibration(&self) -> parts::iq::Calibration { receive::CALIBRATION }
}
impl parts::rflink::RfSink for Sink<'_> {
    fn audio(&mut self, _: u32, _: &[i16]) {}
    fn level(&mut self, _: i32) {}
    fn spectrum(&mut self, now: u64, start: i64, step: i64, levels: &[i16]) {
        self.now = now;
        self.rx.spectrum_for(0, now, start, step, levels);
        let scope = &mut self.rx.1.scopes[0];
        let mut row = [0u8; BINS];
        if scope.read_bytes(0, &mut row, true) && scope.rows as usize > self.rows.len() {
            self.rows.push((now, row));
            // Advance the request tag as a reader does, so the next row publishes.
            let tags = scope.regs[3];
            scope.write(3, (tags & !0xf) | ((tags + 1) & 0xf));
        }
    }
    fn off(&mut self) {}
}

fn main() -> Result<(), Box<dyn Error>> {
    let a: Vec<String> = env::args().skip(1).collect();
    if !(5..=6).contains(&a.len()) {
        return Err("scope_rows IQ.ci16 RATE CENTRE_HZ CONTROL OUT.rows [SECONDS]".into());
    }
    let rate: u32 = a[1].parse()?;
    let centre: i64 = a[2].parse()?;
    let control = u32::from_str_radix(a[3].trim_start_matches("0x"), 16)?;
    let raw = fs::read(&a[0])?;
    let mut samples: Vec<[i32; 2]> = raw.chunks_exact(4)
        .map(|b| [i16::from_le_bytes([b[0], b[1]]) as i32, i16::from_le_bytes([b[2], b[3]]) as i32])
        .collect();
    if let Some(s) = a.get(5) {
        let n = (s.parse::<f64>()? * rate as f64) as usize;
        let one = samples.clone();
        while samples.len() < n { samples.extend_from_slice(&one); }
        samples.truncate(n);
    }
    let mut fpga = Fpga::new("3.27");
    fpga.set_rf_tuned([Some(centre as u64), None]);
    for (reg, value) in [control, centre as u32, 200_000 / 100, 0x201].into_iter().enumerate() {
        fpga.scopes[0].write(reg, value);
    }
    let mut audio = FpgaAudio::new(Config::SILENT);
    let tuning = Tuning { hz: centre, mode: Mode::Fm, scope: receive::tuning(&fpga, centre, Mode::Fm).scope };
    let mut chain = Chain::<2048, 1024>::new(rate, centre);
    chain.configure(tuning);
    chain.set_if_filter(Some(IfFilter::modelled(Mode::Fm, 15_000)));
    let mut sink = Sink { rx: Receive(&mut audio, &mut fpga), now: 0, rows: Vec::new() };
    for block in samples.chunks(rate as usize / 100) {
        chain.process(block, &mut sink);
    }
    let mut out = fs::File::create(&a[4])?;
    for (now, row) in &sink.rows {
        out.write_all(&now.to_le_bytes())?;
        out.write_all(row)?;
    }
    eprintln!("scope_rows: {} rows, control {control:#x}, avg shift {}, {} rows/s",
        sink.rows.len(), tuning.scope.average_shift, tuning.scope.rows_per_second);
    Ok(())
}
