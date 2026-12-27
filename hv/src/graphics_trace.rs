//! QEMU-only graphics evidence. Observe stores before the production model;
//! no firmware patches, framebuffer writes, input routes or engine shortcuts.
use super::*;

#[path = "modechange_buffer.rs"]
#[allow(dead_code)]
mod buffer;
use buffer::{Buffer, Store};

static mut BUFFER: Buffer<131072> = Buffer::new();
static mut ENABLED: bool = false;

pub fn write(ns: u64, pc: u32, address: u32, size: u8, value: u32) {
    if !matches!(address, 0xe810_2000..=0xe810_40ff | 0xe812_0000..=0xe812_8fff
        | 0xfcff_7400..=0xfcff_7fff | 0xfcff_9400..=0xfcff_9fff) { return; }
    // The standalone QEMU console and devices have one owner core.
    unsafe {
        if ENABLED {
            assert!((&mut *(&raw mut BUFFER)).push(Store { ns, pc, address, size, value }),
                "graphics trace overflow");
        }
    }
}

pub fn enable(vm: &mut Vm, on: bool) {
    vm.clock.pause(now());
    unsafe {
        ENABLED = on;
        if !on {
            (&mut *(&raw mut BUFFER)).drain(|id, r| {
                println!("graphics-write: {id} {} {:08x} {:08x} {} {:08x}",
                    r.ns, r.pc, r.address, r.size, r.value);
            });
        }
    }
    for layer in vm.board.soc.dev.vdc5.scanout().layers.iter().flatten() {
        println!("graphics-layer: {} {:08x} {} {} {} {:?} {:?}",
            layer.plane, layer.addr, layer.stride, layer.width, layer.height,
            layer.format, layer.sel);
    }
    println!("graphics: {}", if on { "on" } else { "off" });
    vm.clock.resume(now());
    arm_timer(vm);
}
