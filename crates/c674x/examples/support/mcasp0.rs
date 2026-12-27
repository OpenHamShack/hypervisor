//! Functional external sample clock for the private DSP harness. Not a board
//! oscillator/PLL model: cadence is in interpreter cycles, independently of PCs.
use c674x::{
    execute::{Bus, BusError},
    ic7300::{FpgaStream, SampleClock, TRANSMIT_LANES},
    machine::{Machine, ReceiveSlot},
};

// A bounded external-clock test cadence, not a measured DSP/FPGA clock ratio.
pub const LEGACY_CORE_HZ: u32 = c674x::ic7300::FRAME_HZ * 2 * 2048;
pub struct BootBus<'a> {
    pub machine: Machine<'a>,
    stream: Option<FpgaStream>,
    slots: Option<[ReceiveSlot; 2]>,
    right: bool,
    clock: SampleClock,
    pub core_hz: u32,
    pub pll: Option<super::super::image::clock::Clock>,
    pub capture: Option<super::comparison::Comparison>,
    pub sample_frames: u64,
    pub status_entries: u16,
    /// Private speech acceptance keeps a short comparison window in memory.
    pub speech_samples: Vec<i16>,
    pub speech_frames: Vec<u64>,
    pub speech_decode: bool,
}
impl<'a> BootBus<'a> {
    pub fn new(
        machine: Machine<'a>,
        stream: Option<FpgaStream>,
        core_hz: u32,
    ) -> Result<Self, String> {
        Ok(Self {
            machine,
            stream,
            slots: None,
            right: false,
            clock: SampleClock::new(core_hz).ok_or("core frequency below slot rate")?,
            core_hz,
            pll: None,
            capture: None,
            sample_frames: 0,
            status_entries: 0,
            speech_samples: Vec::new(),
            speech_frames: Vec::new(),
            speech_decode: false,
        })
    }
    pub fn at_frame_boundary(&self) -> bool {
        !self.right
    }
    pub fn start_comparison(&mut self, capture: &[u32]) -> Result<(), String> {
        self.capture = Some(super::comparison::Comparison::new(capture)?);
        Ok(())
    }
}
impl Bus for BootBus<'_> {
    fn fetch(&self, address: u32) -> Result<u32, BusError> {
        self.machine.fetch(address)
    }
    fn fetch_packet(&self, address: u32) -> Result<[u32; 8], BusError> {
        self.machine.fetch_packet(address)
    }
    fn load(&mut self, address: u32, bytes: u8) -> Result<u64, BusError> {
        self.machine.load(address, bytes)
    }
    fn store(&mut self, address: u32, bytes: u8, value: u64) -> Result<(), BusError> {
        self.machine.store(address, bytes, value)?;
        if matches!(
            address,
            0x01c11100 | 0x01c11110 | 0x01c11114 | 0x01c11118 | 0x01c11128
        )
            && let Some(pll) = &mut self.pll {
            pll.observe(address, value as u32);
            let hz = pll.frequency().map_err(|_| BusError::Device(address))?;
            if hz != self.core_hz {
                if self.sample_frames != 0 {
                    return Err(BusError::Device(address));
                }
                self.clock = SampleClock::new(hz).ok_or(BusError::Device(address))?;
                self.core_hz = hz;
            }
        }
        // Observe guest stores only, after samples start. Startup zeroing and
        // DMA writes cannot satisfy live-status coverage.
        let a = c674x::machine::canonical(address);
        if self.speech_decode && a == 0x0081a8f8 && bytes == 4 {
            self.speech_samples.push(value as i16);
            self.speech_frames.push(self.sample_frames);
            self.speech_decode = false;
        }
        if self.sample_frames != 0 && bytes == 1 && (0x0081ec68..0x0081ec78).contains(&a) {
            self.status_entries |= 1 << (a - 0x0081ec68);
        }
        Ok(())
    }
    fn interrupts(&self) -> u16 {
        self.machine.interrupts()
    }
    fn tick(&mut self) -> Result<(), BusError> {
        self.machine.tick()?;
        if self.stream.is_none() || !self.machine.configuration_complete() {
            return Ok(());
        }
        if !self.clock.tick() {
            return Ok(());
        }
        // FPGA DONE does not release the DSP serializers. Wait for the guest's
        // complete receive/transmit reset release and both sample DMA channels.
        if self.machine.load(0x01d00044, 4)? & 0x1f1f != 0x1f1f
            || self.machine.load(0x01c01020, 4)? & 3 != 3
        {
            self.slots = None;
            self.right = false;
            return Ok(());
        }
        if !self.right {
            let input = self.capture.as_mut().map(|c| c.input()).unwrap_or_default();
            self.slots = Some(self.stream.as_mut().unwrap().frame(input));
        }
        let output = self.machine.transmit_slot(0, !self.right)?;
        if output.active != TRANSMIT_LANES {
            return Err(BusError::Device(0x01d00180));
        }
        if let Some(capture) = &mut self.capture {
            capture.output(usize::from(self.right), &output);
        }
        self.machine.receive_slot(
            0,
            !self.right,
            &self.slots.as_ref().unwrap()[usize::from(self.right)],
        )?;
        if self.right {
            self.sample_frames += 1;
        }
        self.right = !self.right;
        Ok(())
    }
}
