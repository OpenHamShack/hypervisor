//! Private host bridge for an executing C5517. Caller owns the read-only SPI
//! backing for the lifetime of the handle. No canned requests or replies.
use c55x::{
    board::{DSP_NRESET, Ic9700},
    exec::{BootTable, Bus, Cpu, Memory, Ram, Trace},
    peripherals::C5517,
    spi::flash::Flash,
};
use std::slice;

struct Peer {
    cpu: Cpu,
    storage: Vec<u8>,
    bus: C5517<64>,
    flash: Flash<'static>,
    loader: Vec<u8>,
    reset: bool,
    control: u8,
    failed: bool,
    idle_entries: u32,
    clocks: u32,
}
impl Peer {
    fn reload(&mut self) -> Result<(), String> {
        self.storage.fill(0);
        self.bus = C5517::default();
        let boot = BootTable::parse(&self.loader).map_err(|e| format!("loader: {e:?}"))?;
        let mut ram = Ram::new(&mut self.storage).unwrap();
        boot.load(&mut ram, &mut self.bus)
            .map_err(|e| format!("ROM load: {e:?}"))?;
        let vector = (0..4)
            .try_fold(0u32, |v, n| {
                ram.read_byte(0xff00 + n).map(|b| (v << 8) | u32::from(b))
            })
            .map_err(|e| format!("reset vector: {e:?}"))?;
        self.cpu = Cpu::from_vector(vector).map_err(|e| format!("CPU reset: {e:?}"))?;
        Ic9700::dsp_control(&mut self.bus, self.control);
        Ok(())
    }
    fn settle(&mut self) -> Result<(), String> {
        if self.reset {
            return Ok(());
        }
        let mut ram = Ram::new(&mut self.storage).unwrap();
        let mut trace = Trace::<0>::default();
        // Same functional cooperative-loop rendezvous as the capture replay.
        // This bound is a failure, never a source of pin or protocol events.
        for n in 0..5_000_000 {
            if (n != 0 && self.cpu.pc == 0x1826b)
                || (self.cpu.is_idle() && self.bus.interrupts() == 0)
            {
                return Ok(());
            }
            if c55x::exec::opaque(self.cpu.pc) {
                return Err(format!(
                    "opaque entry {:#x}; stopped before execution",
                    self.cpu.pc
                ));
            }
            let was_idle = self.cpu.is_idle();
            self.cpu
                .step(&mut ram, &mut self.bus, &mut trace)
                .map_err(|e| format!("packet {}: {e:?}", self.cpu.packets))?;
            if !was_idle && self.cpu.is_idle() {
                self.idle_entries += 1;
            }
            if let Some(t) = self.bus.spi.take_transfer() {
                let input = self
                    .flash
                    .transfer(&t)
                    .map_err(|e| format!("SPI backing: {e:?}"))?;
                self.bus
                    .spi
                    .complete(input)
                    .map_err(|e| format!("SPI completion: {e:?}"))?;
            }
            if let Some(request) = self.bus.sar.take_conversion() {
                let sample = Ic9700::default()
                    .sar_sample(request)
                    .map_err(|e| format!("SAR input: {e:?}"))?;
                self.bus
                    .sar
                    .complete(sample)
                    .map_err(|e| format!("SAR completion: {e:?}"))?;
            }
            self.flash.tick(1);
        }
        Err(format!(
            "no rendezvous within packet bound at {:#x}",
            self.cpu.pc
        ))
    }
    fn event(&mut self, kind: u8, data: u64) -> Result<u32, String> {
        match kind {
            0 => {
                self.control = data as u8;
                let reset = self.control & DSP_NRESET == 0;
                if reset && !self.reset {
                    self.reload()?;
                }
                self.reset = reset;
                Ic9700::dsp_control(&mut self.bus, self.control);
                self.settle()?;
                Ok(0)
            }
            1 => {
                self.settle()?;
                Ok(u32::from(!self.reset && self.bus.request()))
            }
            2 => {
                if self.reset {
                    return Ok(0xff);
                }
                self.settle()?;
                let input = self.bus.mcspi.clock(data as u32 & 255).map_err(|e| {
                    format!(
                        "ARM clock at {:#x}, packet {}: {e:?}",
                        self.cpu.pc, self.cpu.packets
                    )
                })?;
                self.clocks += 1;
                Ok(input)
            }
            3 => Ok(self.cpu.pc),
            4 => Ok(self.cpu.packets as u32),
            5 => Ok(self.idle_entries),
            6 => Ok(self.clocks),
            7 => Ok(u32::from(self.cpu.is_idle())),
            _ => Err("unknown peer event".into()),
        }
    }
}

/// Safety: pointers must name readable input spans; flash must remain live
/// and immutable until dsp_free. The loader is copied, never the main image.
#[unsafe(no_mangle)]
unsafe extern "C" fn dsp_new(
    loader: *const u8,
    loader_len: usize,
    flash: *const u8,
    flash_len: usize,
) -> usize {
    let result = (|| {
        let loader = unsafe { slice::from_raw_parts(loader, loader_len) }.to_vec();
        let backing = unsafe { slice::from_raw_parts(flash, flash_len) };
        let mut p = Box::new(Peer {
            cpu: Cpu::new(0, c55x::exec::StackMode::DualFast),
            storage: vec![0; Ram::BYTES],
            bus: C5517::default(),
            flash: Flash::new(backing, 0).map_err(|e| format!("flash: {e:?}"))?,
            loader,
            reset: true,
            control: 0,
            failed: false,
            idle_entries: 0,
            clocks: 0,
        });
        p.reload()?;
        Ok::<_, String>(Box::into_raw(p) as usize)
    })();
    result.unwrap_or_else(|e| {
        eprintln!("C5517 init: {e}");
        0
    })
}
#[unsafe(no_mangle)]
unsafe extern "C" fn dsp_free(handle: usize) {
    unsafe {
        drop(Box::from_raw(handle as *mut Peer));
    }
}
#[unsafe(no_mangle)]
unsafe extern "C" fn dsp_event(handle: usize, kind: u8, data: u64) -> u32 {
    let p = unsafe { &mut *(handle as *mut Peer) };
    if p.failed {
        return 1 << 31;
    }
    p.event(kind, data).unwrap_or_else(|e| {
        eprintln!("C5517 peer stopped: {e}");
        p.failed = true;
        1 << 31
    })
}
