//! The CPLD on CS2 (IC301, a Lattice MachXO): a small register file between
//! the CPU, the FPGA's configuration pins, the DV DSP's request line and the
//! strobes of the port-10 serial bus.
//!
//! Written from what the firmware does to it in icom-emu's QEMU (the trace
//! in private/ic9700/ref) and from icom-docs' peripheral map ("CS2 ...
//! +0x2 nCONFIG, +0x8 nSTATUS/CONF_DONE/INIT_DONE, +0xc data phase, DV-DSP
//! request +0xa bit 1, port-10 bus chip select +0xe"). An 8-bit device on
//! the low lane of a 16-bit bus, so its registers are at even offsets and
//! the firmware uses byte accesses only.
//!
//! The FPGA's configuration, as the firmware runs it (main @0x20101060):
//!
//! ```text
//! +2 |= 1        nCONFIG released        +8 reads 0x10: nSTATUS high
//! +2 &= ~1       nCONFIG pulled low      +8 reads 0x00: nSTATUS low
//! +2 |= 1        released again          +8 reads 0x10
//! +c = 0x40      data phase: IC331 streams the bitstream through the CPLD
//!                (SPIBSC1 sends the READ)  +8 reads 0x38: CONF_DONE, final-ready
//! +c = 0
//! ```
//!
//! So +8 is nSTATUS (bit 4) following nCONFIG, and CONF_DONE and final-ready
//! (bits 5 and 3) set from the start of the data phase until nCONFIG is
//! pulled low again. The stream takes no time here; QEMU's took none
//! either (the firmware's 30-tick give-up is never near).
//!
//! Every other register reads back what was written, except +4 and +6,
//! which are external input banks (Board adds receive RTTY decisions on +4
//! bits 2/3; remaining inputs have no identified producer), and
//! +a, whose bit 1 is the DV DSP's request (`dvdsp`). Board applies +0
//! bit 5 to the frame peer's reset (I: active low), and falling nCONFIG
//! clears modelled FPGA protocol state. +0 bit 3 drives DSP_PD, high for
//! sleep permission and falling to wake GPIO16 / INT0 (c55x-idle3.md).
//! +e selects decoded control/level words
//! (see `cpld_serial`). No synthesizer-lock input is inferred from RF level.

/// Optional host transport witness. Not a guest MMIO loader: stock uses the
/// legacy instantaneous handshake below. No flash access or snapshot state.
pub mod ram_config;

pub const SIZE: u32 = 0x10;

const CTRL: usize = 0x0;
const CONFIG: usize = 0x2;
const STATUS: usize = 0x8;
const REQUEST: usize = 0xa;
const PHASE: usize = 0xc;
const BOARD_INPUTS: usize = 0x4;
const QUALIFIED_INPUTS: usize = 0x6;

const NCONFIG: u8 = 1 << 0;
const NSTATUS: u8 = 1 << 4;
const CONF_DONE: u8 = 1 << 5;
// Physical source U: dedicated FPGA INIT_DONE is not connected in MAIN11.
const FINAL_READY: u8 = 1 << 3;
const DATA_PHASE: u8 = 1 << 6;
/// The DV DSP's request line in +a.
pub const DSP_REQUEST: u8 = 1 << 1;
/// +a bit 2: reads 1 on the radio whatever the mode. Its net is unknown
/// (cs2-cpld.md: "Ca[2:7] no identified separate consumer"), so it is a
/// constant here, not a modelled input. Evidence, OHS's +0xa sampler on
/// silicon, 14 Dec 2026 (~/.config/ohs/dstar-c3da6f86-20261214.log,
/// dstar-gate-c3da6f86-20261214.log): 2 m FM, 5,392 reads, every one 0x04;
/// 70 cm DV in a later session, 84,426 and 126,103 reads, bit 2 set in all,
/// bit 1 high once. hv read 0 here until 15 Dec 2026. Stock E1.50 tests
/// only bits 0 and 1 (ARM 2020e2cc, 20210e50), and boots unchanged.
pub const REQUEST_STATIC: u8 = 1 << 2;
/// I: main raises this before awaiting the DSP's boot status.
pub const DSP_NRESET: u8 = 1 << 5;
/// DSP_PD: high permits sleep, falling edge wakes GPIO16 / INT0.
pub const DSP_PD: u8 = 1 << 3;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 3))]
pub struct Cpld {
    #[cfg(feature = "tx-trace")]
    pub trace_send: bool,
    regs: [u8; 8],
    pub serial: crate::cpld_serial::Serial,
    /// The bitstream has gone in: CONF_DONE and the synthetic final-ready bit.
    configured: bool,
    /// Configurations completed, for the report.
    pub configs: u32,
    pub accesses: crate::fpga::access::Accesses<8>,
    /// External input, not guest-written storage. I: both jacks absent by
    /// default (raw C8[2:1]=11), from ARM 200ff900's internal-speaker row.
    /// Physical pin permutation/inversion remains U; expose raw A/B only.
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    speaker_inputs: u8,
}

impl Default for Cpld {
    fn default() -> Self {
        Self::new()
    }
}

impl Cpld {
    pub const fn new() -> Cpld {
        Cpld { #[cfg(feature = "tx-trace")] trace_send: false, serial: crate::cpld_serial::Serial::new(), regs: [0; 8], configured: false, configs: 0, accesses: crate::fpga::access::Accesses::new(), speaker_inputs: 6 }
    }

    /// The byte last written at `off` (hv's f9aleave hook, TEST ONLY): what a
    /// read returns for every register but the four input ones, unaudited.
    pub fn written(&self, off: u32) -> u8 { self.regs[(off as usize & 0xe) / 2] }

    /// A byte read at `off`; `dsp_request` is the DV DSP's line now.
    pub fn read(&mut self, off: u32, dsp_request: bool) -> u8 {
        let off = off as usize & 0xe;
        self.accesses.record(off / 2, false, off != STATUS);
        match off {
            STATUS => {
                let mut v = self.speaker_inputs;
                if self.regs[CONFIG / 2] & NCONFIG != 0 {
                    v |= NSTATUS;
                }
                if self.configured {
                    v |= CONF_DONE | FINAL_READY;
                }
                v
            }
            // Bit 0 is a separate DV-qualified input with a firmware
            // timeout, not the serial bus's ready bit or the DSP request.
            // No decoded DV producer exists: retain its inactive default.
            REQUEST => REQUEST_STATIC | if dsp_request { DSP_REQUEST } else { 0 },
            // +4: bit 1 sampled after +0 bit 4 changes; bits 2/3 are
            // sampled serial inputs, bit 0 is separately mode-qualified.
            // +6: bits 4/5 qualify/hold two pairs of selector inputs.
            // No physical net assignment proves any of these is PLL lock.
            BOARD_INPUTS => {
                #[cfg(feature = "tx-trace")]
                { return (self.trace_send as u8) << 1; }
                #[cfg(not(feature = "tx-trace"))]
                { 0 }
            },
            QUALIFIED_INPUTS => 0,
            _ => self.regs[off / 2],
        }
    }

    pub fn write(&mut self, off: u32, v: u8) {
        let off = off as usize & 0xe;
        self.accesses.record(off / 2, true, off != STATUS);
        self.regs[off / 2] = v;
        if off == 0xe { self.serial.select(v); }
        match off {
            CONFIG if v & NCONFIG == 0 => self.configured = false,
            PHASE if v & DATA_PHASE != 0 && self.regs[CONFIG / 2] & NCONFIG != 0 => {
                if !self.configured {
                    self.configs += 1;
                }
                self.configured = true;
            }
            _ => {}
        }
    }

    /// +0, for the report: the DV DSP's reset and DV bits as last written.
    pub fn ctrl(&self) -> u8 {
        self.regs[CTRL / 2]
    }

    /// Synthetic raw jack feedback, independent of configuration/status.
    pub fn set_speaker_inputs(&mut self, a: bool, b: bool) {
        self.speaker_inputs = (u8::from(a) << 1) | (u8::from(b) << 2);
    }

    /// +2 as last written (C2: nCONFIG, C2[2], the 4094 output enables),
    /// for read-only diagnostics. Unlike `read`, it records no access.
    pub fn config(&self) -> u8 {
        self.regs[CONFIG / 2]
    }

    pub fn nconfig(&self) -> bool {
        self.regs[CONFIG / 2] & NCONFIG != 0
    }

    /// Logical ownership of the borrowed IC331 configuration stream.
    /// MAIN 20101060 enables bit 6, then clears it after CONF_DONE.
    /// Exact electrical arbitration inside IC301 remains unmodelled.
    pub fn configuration_stream(&self) -> bool {
        self.nconfig() && self.regs[PHASE / 2] & DATA_PHASE != 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The configuration exactly as QEMU's trace has it (0.2948 s).
    #[test]
    fn fpga_configuration_handshake() {
        let mut c = Cpld::new();
        for (o, v) in [(0x0, 0x10), (0x2, 0x10), (0x8, 0), (0xc, 0)] {
            c.write(o, v);
        }
        c.write(0x2, 0x18);
        c.write(0x2, 0x19);
        assert_eq!(c.read(0x8, false) & !6, 0x10, "nSTATUS high with nCONFIG released");
        c.write(0x2, 0x18);
        assert_eq!(c.read(0x8, false) & !6, 0x00, "nCONFIG low pulls nSTATUS low");
        c.write(0x2, 0x19);
        assert_eq!(c.read(0x8, false) & !6, 0x10);
        c.write(0xc, 0x40);
        assert_eq!(c.read(0x8, false) & !6, 0x38, "CONF_DONE and model final-ready");
        assert_eq!(c.read(0xc, false), 0x40);
        c.write(0xc, 0);
        assert_eq!(c.read(0x8, false) & !6, 0x38, "stays configured");
        assert_eq!(c.configs, 1);
    }

    #[test]
    fn registers_read_back_and_the_request_line() {
        let mut c = Cpld::new();
        c.write(0x0, 0x3b);
        c.write(0x4, 0x55);
        assert_eq!((c.read(0x0, false), c.read(0x4, false), c.read(0x6, false)), (0x3b, 0, 0));
        assert_eq!(c.read(0xa, true), REQUEST_STATIC | DSP_REQUEST);
        assert_eq!(c.read(0xa, false), REQUEST_STATIC, "bit 2 reads 1 on silicon");
    }
}
