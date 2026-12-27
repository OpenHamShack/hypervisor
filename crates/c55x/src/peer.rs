//! Allocation-free IC-9700 control peer. Owns RAM, borrows immutable NOR.
//! Functional loop rendezvous from notes/c55x-idle3.md, not cycle timing.
//! No I2S sample source or output, host callbacks, or canned DSP replies.
use crate::{
    board::{DSP_NRESET, Ic9700},
    exec::{BootError, BootTable, Bus, BusError, Cpu, Fault, Memory, Ram, StackMode, Trace},
    peripherals::C5517,
    spi::flash::Flash,
};

/// Maximum packets per synchronous Board callback. Exhausting a poll slice
/// yields; exhausting a wire slice stops rather than returning invented data.
pub const SLICE: u32 = 4096;
const MAIN_LOOP: u32 = 0x1826b;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    ImageMismatch,
    Boot(BootError),
    Bus(BusError),
    Cpu(Fault),
    WireBeforeReady,
    TransmitRefused,
    FramingRefused,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Progress {
    Reset,
    Idle,
    Boundary,
    Yield,
}

/// Metadata only. No samples, RAM contents or licensed instructions.
#[derive(Clone, Copy, Debug, Default)]
pub struct Stats {
    pub steps: u64,
    pub slices: u64,
    pub yields: u64,
    pub idle_entries: u64,
    pub clocks: u64,
    pub max_slice: u32,
}

/// E1.50 receive-ring metadata, never voice/data contents. Sources:
/// notes/ic9700-dsp-commands.md, 0x9335 -> 0x132d3 / 0x1318b.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ReceiveQueue {
    pub enabled: bool,
    pub producer: u16,
    pub consumer: u16,
}

pub struct Peer<'a> {
    cpu: Cpu,
    storage: [u8; Ram::BYTES],
    bus: C5517<0>,
    flash: Flash<'a>,
    backing: &'a [u8],
    loader: &'a [u8],
    control: u8,
    reset: bool,
    fault: Option<Error>,
    stats: Stats,
    frame_left: u8,
    opcode_next: bool,
    booting: bool,
}
impl<'a> Peer<'a> {
    /// IC331 begins with the second-stage boot table (SM 10-2/3;
    /// notes/ic9700-ic331.md). Main is copied only by the executing loader.
    pub fn from_flash(backing: &'a [u8]) -> Result<Self, Error> {
        // V: E1.50 supplied big.bin, DSP partition [0, 0x40000).
        // Functional rendezvous MAIN_LOOP is image-specific. Do not apply
        // it to an unidentified image. CRC is an identity check, not security.
        let partition = backing.get(..0x40000).ok_or(Error::ImageMismatch)?;
        let mut crc = !0u32;
        for &byte in partition {
            crc ^= u32::from(byte);
            for _ in 0..8 {
                crc = (crc >> 1) ^ (0xedb88320 & 0u32.wrapping_sub(crc & 1));
            }
        }
        if !crc != 0x345bce6a {
            return Err(Error::ImageMismatch);
        }
        let (_, used) = BootTable::prefix(backing).map_err(Error::Boot)?;
        Self::new(&backing[..used], backing)
    }
    pub fn new(loader: &'a [u8], backing: &'a [u8]) -> Result<Self, Error> {
        let mut peer = Self {
            cpu: Cpu::new(0, StackMode::DualFast),
            storage: [0; Ram::BYTES],
            bus: C5517::default(),
            flash: Flash::new(backing, 0).map_err(Error::Bus)?,
            backing,
            loader,
            control: 0,
            reset: true,
            fault: None,
            stats: Stats::default(),
            frame_left: 0,
            opcode_next: false,
            booting: true,
        };
        peer.reload()?;
        Ok(peer)
    }
    fn reload(&mut self) -> Result<(), Error> {
        self.storage.fill(0);
        self.bus = C5517::default();
        // No overlay: guest flash modification cannot change backing storage.
        self.flash = Flash::new(self.backing, 0).map_err(Error::Bus)?;
        let boot = BootTable::parse(self.loader).map_err(Error::Boot)?;
        let mut ram = Ram::new(&mut self.storage).map_err(Error::Bus)?;
        crate::regcat::instruction(crate::regcat::BOOT);
        boot.load(&mut ram, &mut self.bus).map_err(Error::Boot)?;
        let mut vector = 0;
        for n in 0..4 {
            vector = (vector << 8) | u32::from(ram.read_byte(0xff00 + n).map_err(Error::Bus)?);
        }
        self.cpu = Cpu::from_vector(vector).map_err(|kind| Error::Cpu(Fault { pc: 0, kind }))?;
        Ic9700::dsp_control(&mut self.bus, self.control);
        self.frame_left = 0;
        self.opcode_next = false;
        self.booting = true;
        Ok(())
    }
    fn latch<T>(&mut self, result: Result<T, Error>) -> Result<T, Error> {
        if let Err(error) = result {
            self.fault = Some(error);
        }
        result
    }
    /// Reset is the only way to recover a stopped peer; PD alone never clears
    /// an error. Held reset performs no interpreter work.
    pub fn control(&mut self, value: u8) -> Result<(), Error> {
        self.control = value;
        let reset = value & DSP_NRESET == 0;
        if reset && !self.reset {
            let result = self.reload();
            self.fault = None;
            self.latch(result)?;
        }
        self.reset = reset;
        Ic9700::dsp_control(&mut self.bus, value);
        self.fault.map_or(Ok(()), Err)
    }
    pub fn fault(&self) -> Option<Error> {
        self.fault
    }
    pub fn booting(&self) -> bool {
        self.booting
    }
    pub fn stats(&self) -> Stats {
        self.stats
    }
    pub fn pc(&self) -> u32 {
        self.cpu.pc
    }
    pub fn is_idle(&self) -> bool {
        self.cpu.is_idle()
    }
    pub fn request(&self) -> bool {
        !self.reset && self.fault.is_none() && self.bus.request()
    }
    pub fn flash_counts(&self) -> (u64, u64, u64) {
        (self.flash.reads, self.flash.programs, self.flash.erases)
    }
    /// Read-only firmware metadata for the identified IC-9700 image. This
    /// neither advances the DSP nor establishes frame/audio acceptance.
    pub fn receive_queues(&self) -> [ReceiveQueue; 2] {
        let word = |address: usize| {
            u16::from_be_bytes([self.storage[2 * address], self.storage[2 * address + 1]])
        };
        [(0x41a8, 0x39ad, 0x39ae), (0x41a9, 0x3927, 0x3928)].map(|(enable, producer, consumer)| {
            ReceiveQueue {
                enabled: word(enable) != 0,
                producer: word(producer),
                consumer: word(consumer),
            }
        })
    }
    pub fn run(&mut self, limit: u32) -> Result<Progress, Error> {
        if let Some(error) = self.fault {
            return Err(error);
        }
        if self.reset {
            return Ok(Progress::Reset);
        }
        let result = self.run_inner(limit.min(SLICE));
        self.latch(result)
    }
    fn run_inner(&mut self, limit: u32) -> Result<Progress, Error> {
        self.stats.slices += 1;
        let mut ram = Ram::new(&mut self.storage).map_err(Error::Bus)?;
        let mut trace = Trace::<0>::default();
        for n in 0..limit {
            // Once sleeping with no interrupt, repeated polls execute zero
            // packets. Device time is functional, not elapsed ARM time.
            if self.cpu.is_idle() && self.bus.interrupts() == 0 {
                return Ok(Progress::Idle);
            }
            if n != 0 && self.cpu.pc == MAIN_LOOP {
                self.booting = false;
                return Ok(Progress::Boundary);
            }
            let was_idle = self.cpu.is_idle();
            crate::regcat::instruction(self.cpu.pc);
            self.cpu
                .step(&mut ram, &mut self.bus, &mut trace)
                .map_err(Error::Cpu)?;
            self.stats.steps += 1;
            self.stats.max_slice = self.stats.max_slice.max(n + 1);
            if !was_idle && self.cpu.is_idle() {
                self.stats.idle_entries += 1;
            }
            if let Some(t) = self.bus.spi.take_transfer() {
                let input = self.flash.transfer(&t).map_err(Error::Bus)?;
                self.bus.spi.complete(input).map_err(Error::Bus)?;
            }
            if let Some(request) = self.bus.sar.take_conversion() {
                let sample = Ic9700::default().sar_sample(request).map_err(Error::Bus)?;
                self.bus.sar.complete(sample).map_err(Error::Bus)?;
            }
            self.flash.tick(1);
        }
        self.stats.yields += 1;
        Ok(Progress::Yield)
    }
    /// Host observation only: the I2S0 (n=0) or I2S2 (n=1) control/rate/
    /// mask registers the executing firmware has written, or `None` for an
    /// out-of-range `n`. See `C5517::i2s_state`; still no sample path.
    pub fn i2s_state(&self, n: usize) -> Option<(u16, u16, u16)> {
        self.bus.i2s_state(n)
    }
    /// RSPI wire byte; never synthesize a reply on a fault or scheduling miss.
    /// Command 0x77 is the modem-bound TX queue (DSP 0x933f -> 0x13928);
    /// stop before delivering its opcode. No I2S output is connected.
    pub fn transfer(&mut self, mosi: u8) -> Result<u8, Error> {
        if let Some(error) = self.fault {
            return Err(error);
        }
        if self.reset {
            return Ok(0xff);
        }
        if self.opcode_next && mosi == 0x77 {
            return self.latch(Err(Error::TransmitRefused));
        }
        // Limit this Board binding to the normal ARM request envelope.
        // Reject malformed input before it can desynchronize this TX filter
        // from the firmware's discard-until-idle parser. Larger PCM input
        // needs a separately qualified interface, never a guard bypass.
        if (self.frame_left == 0 && mosi != 0xff && !(2..=0x30).contains(&mosi))
            || (self.frame_left == 1 && mosi != 0xff)
        {
            return self.latch(Err(Error::FramingRefused));
        }
        if self.run(SLICE)? == Progress::Yield {
            return self.latch(Err(Error::WireBeforeReady));
        }
        let result = self
            .bus
            .mcspi
            .clock(u32::from(mosi))
            .map(|v| v as u8)
            .map_err(Error::Bus);
        let miso = self.latch(result)?;
        if self.frame_left == 0 {
            if (2..=0xfe).contains(&mosi) {
                self.frame_left = mosi;
                self.opcode_next = true;
            }
        } else {
            self.frame_left -= 1;
            self.opcode_next = false;
        }
        self.stats.clocks += 1;
        Ok(miso)
    }
}
