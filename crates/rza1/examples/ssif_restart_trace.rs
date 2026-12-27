//! Receive-only synthetic ch9 store/DMA trace. No firmware or host devices.
//! cargo run -p rza1 --example ssif_restart_trace --target x86_64-unknown-linux-gnu
use hv_core::mmio::{Ctx, testkit::Ram};
use rza1::{Soc, SocParams, map, ssif::SsifPeer};

#[derive(Default)]
struct Sink { words: u64 }
impl SsifPeer for Sink {
    fn rx_word(&mut self, _: usize, _: u32) -> u32 { 0 }
    fn tx_word(&mut self, ch: usize, _: u32, _: u32) {
        assert_eq!(ch, 3, "DR_PLY only");
        self.words += 1;
    }
    fn tx_block(&mut self, ch: usize, _: u32, _: u32, words: &[u32]) {
        assert_eq!(ch, 3);
        self.words += words.len() as u64;
    }
}
impl rza1::Peers for Sink {
    fn ssif(&mut self) -> Option<&mut dyn SsifPeer> { Some(self) }
}
fn main() {
    // Match the IC-9700's strict REN behavior; only SSIF3 is touched.
    let mut soc = Soc::new(SocParams { ram_size: 10 << 20, flash_size: 8 << 20,
        flash_part: rza1::spibsc::FlashPart::EN25Q64, gic_irqs: 587,
        ssif_frame_hz: 96_000, lcd_frame_hz: 60, strict_dma_ren: true,
        strict_ssif_requests: true, scif_flag_lag: 0, module_stops: false });
    let mut ram = Ram::new(map::RAM_BASE, 0x10000);
    let mut sink = Sink::default();
    let ch = map::DMAC_BASE + 0x440;
    let ss = map::SSIF0_BASE + 3 * map::SSIF_STRIDE;
    let write = |soc: &mut Soc, ram: &mut Ram, sink: &mut Sink, ns, a, v| {
        soc.write(&Ctx { now_ns: ns }, a, 4, v, ram, sink);
    };
    write(&mut soc, &mut ram, &mut sink, 0, ss + 0x10, 0xcc);
    write(&mut soc, &mut ram, &mut sink, 0, ss, 0x3c2b0033);
    // Emulate a hand-over gap with TEN left on and DMA stopped.
    let start = 2_000_000_000;
    write(&mut soc, &mut ram, &mut sink, start, map::DMARS_BASE + 16, 0x00ed_00ee);
    for (off, v) in [(0, map::RAM_BASE), (4, ss + 0x18), (8, 0x6000),
                     (12, map::RAM_BASE + 0x6000), (16, ss + 0x18), (20, 0x6000),
                     (0x2c, 0x61222269), (0x28, 1)] {
        println!("store ns={start} addr={:08x} value={v:08x}", ch + off);
        write(&mut soc, &mut ram, &mut sink, start, ch + off, v);
    }
    println!("after SETEN: stat={:08x} words={} ren_ends={}", soc.dmac.chstat(9), sink.words, soc.dmac.ren_ends);
    let mut halves = 0;
    let mut restarts = 0;
    for tick in 0..240_000u64 { // 120 s at a 500 us poll
        let ns = start + tick * 500_000;
        let ctx = Ctx { now_ns: ns };
        let st = soc.read(&ctx, ch + 0x24, 4, &mut ram, &mut sink).unwrap().0;
        if st & 1 == 0 {
            restarts += 1;
            if restarts <= 2 { println!("stopped ns={ns} stat={st:08x} words={} ren_ends={}", sink.words, soc.dmac.ren_ends); }
            write(&mut soc, &mut ram, &mut sink, ns, ch + 0x28, 8);
            write(&mut soc, &mut ram, &mut sink, ns, ch + 0x2c, 0x61222269);
            write(&mut soc, &mut ram, &mut sink, ns, ch + 0x28, 1);
        } else if st & 0x40 != 0 {
            halves += 1;
            write(&mut soc, &mut ram, &mut sink, ns, ch + 0x28, 0x60);
            let cfg = soc.read(&ctx, ch + 0x2c, 4, &mut ram, &mut sink).unwrap().0;
            write(&mut soc, &mut ram, &mut sink, ns, ch + 0x2c, cfg | 0x41000000);
        }
    }
    println!("120s halves={halves} restarts={restarts} words={} ren_ends={} overruns={}", sink.words, soc.dmac.ren_ends, soc.dmac.overruns);
}
