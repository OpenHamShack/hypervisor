//! Synthetic deadline maintenance via public register accesses; no firmware.
use hv_core::mmio::{Ctx, GuestMem};
use rza1::{Soc, SocParams, NoPeers, map};
use std::{hint::black_box, time::Instant};
struct NoMem;
impl GuestMem for NoMem {
    fn read(&mut self, _: u32, _: &mut [u8]) -> Result<(), ()> { Err(()) }
    fn write(&mut self, _: u32, _: &[u8]) -> Result<(), ()> { Err(()) }
}
fn main() {
    for timer in [false, true] {
        let mut soc = Soc::new(SocParams { ram_size: 10 << 20, flash_size: 8 << 20, flash_part: rza1::spibsc::FlashPart::EN25Q64,
            gic_irqs: 587, ssif_frame_hz: 96_000, lcd_frame_hz: 60, strict_dma_ren: true, strict_ssif_requests: true, scif_flag_lag: 0, module_stops: false });
        let ctx = Ctx::default(); let mut mem = NoMem;
        if timer {
            for (off, size, value) in [(0, 4, 32_000), (0x20, 1, 2), (0x14, 1, 1)] {
                soc.write(&ctx, map::OSTM0_BASE + off, size, value, &mut mem, &mut NoPeers);
            }
        }
        let mut times = Vec::new();
        for _ in 0..7 {
            let start = Instant::now();
            for i in 0..2_000_000 {
                black_box(soc.write(&ctx, black_box(map::GPIO_BASE + 0x120), 4, black_box(i), &mut mem, &mut NoPeers));
            }
            times.push(start.elapsed().as_nanos() as f64 / 2_000_000.0);
        }
        times.sort_by(f64::total_cmp);
        println!("gpio timer={timer}: {:.3} ns/access", times[3]);
    }
}
