//! Synthetic continuous DMA sets. Run the same source on each revision.
use hv_core::mmio::{Ctx, Device, GuestMem, IrqSink};
use rza1::dmac::{Dmac, Dmars, DmaPort};
use std::{hint::black_box, time::Instant};

struct Memory([u8; 4096]);
impl GuestMem for Memory {
    fn read(&mut self, addr: u32, out: &mut [u8]) -> Result<(), ()> {
        let range = self.0.get(addr as usize..addr as usize + out.len()).ok_or(())?;
        out.copy_from_slice(range); Ok(())
    }
    fn write(&mut self, addr: u32, data: &[u8]) -> Result<(), ()> {
        self.0.get_mut(addr as usize..addr as usize + data.len()).ok_or(())?.copy_from_slice(data); Ok(())
    }
}
struct Port;
impl DmaPort for Port {
    fn read(&mut self, _: u32, _: u32, _: u8) -> Option<u32> { Some(black_box(0x12345678)) }
    fn write(&mut self, _: u32, _: u32, _: u8, value: u32) -> bool { black_box(value); true }
    fn read_many(&mut self, _: u32, _: u32, _: u8, out: &mut [u32]) -> bool {
        out.fill(black_box(0x12345678)); true
    }
    fn write_many(&mut self, _: u32, _: u32, _: u8, data: &[u32]) -> bool { black_box(data); true }
}
struct Irqs;
impl IrqSink for Irqs {
    fn set_level(&mut self, _: u32, _: bool) {}
    fn pulse(&mut self, _: u32) {}
}
fn main() {
    for rx in [true, false] {
        let ctx = Ctx::default();
        let mut d = Dmac::new(); let dmars = Dmars::new();
        let mut mem = Memory([0x5a; 4096]); let mut port = Port; let mut irq = Irqs;
        d.connect(0);
        for (off, value) in [(0, if rx { 0x10000 } else { 0 }), (4, if rx { 0 } else { 0x10000 }),
            (8, 144 * 4), (0x2c, (1 << 30) | (1 << 24) | (if rx { 1 << 20 } else { 1 << 21 }) | (2 << 12) | (2 << 16)), (0x28, 1)] {
            d.write(&ctx, off, 4, value);
        }
        d.run(&ctx, &mut irq, &mut mem, &dmars, &mut port);
        let mut times = Vec::new();
        for _ in 0..7 {
            let start = Instant::now();
            for _ in 0..1_000_000 {
                black_box(d.request(0, black_box(144), &mut irq, black_box(&mut mem), &dmars, black_box(&mut port)));
            }
            times.push(start.elapsed().as_nanos() as f64 / 1_000_000.0);
        }
        times.sort_by(f64::total_cmp);
        println!("dma rx={rx}: {:.3} ns/set", times[3]);
    }
}
