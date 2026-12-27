//! Bounded RAM configuration transport model (task 792).
//!
//! This models clock ownership, straps, reset and completion, not Cyclone V
//! CRC decoding, CPLD gates or an ARM driver. External AS admission explicitly
//! assumes hardware isolation and characterized timing/alignment. No flash
//! object is accepted, no MMIO command installs it, and Cpld's existing
//! snapshot/state/default behavior is unchanged. See cs2-cpld.md task 792.

/// MAIN11: CP7903/CF20 grounds MSEL1 despite R7903; only bit4 is high.
/// The drawn board uses passive serial, fast POR.
pub const BOARD_MSEL: u8 = 0b10000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Transport {
    ArmSpibscSingleMaster,
    /// Hypothetical optimization: expanded dual-output data on IO1/P2.1.
    /// Standard one-lane SPIBSC output on IO0/P2.0 cannot supply DATA0.
    ArmSpibscDualMaster,
    ArmSpiSlave,
    /// GPIO on P2.1/P2.4 with independently validated CPLD/flash isolation.
    PassiveSerialMaster,
    ExternalAsResponder,
    ExternalJtag,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ClockOwner {
    Arm,
    Fpga,
    ExternalJtag,
}

/// Independent prerequisites, never inferred from Cc[6:7]. Both default false.
#[derive(Clone, Copy, Debug, Default)]
pub struct Qualifications {
    pub flash_isolated: bool,
    pub timing_and_alignment: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Refusal {
    InvalidStraps,
    SchemeMismatch,
    NoSlaveOnBoardPins,
    WrongDataPin,
    FlashNotIsolated,
    TimingUnqualified,
    EmptyImage,
    InReset,
    WrongClockOwner,
    ImageIncomplete,
    ImageRejected,
    AlreadyComplete,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Status {
    pub nstatus: bool,
    pub conf_done: bool,
    // C8[3]'s physical source is unresolved. Do not synthesize INIT_DONE.
}

/// Image bytes are supplied by the caller; tests use original synthetic data.
/// `valid_image` at completion is an explicit oracle, not a CRC/security check.
pub struct RamConfiguration<'a> {
    image: &'a [u8],
    byte: usize,
    bit: u8,
    lsb_first: bool,
    clock: ClockOwner,
    released: bool,
    rejected: bool,
    complete: bool,
}

impl<'a> RamConfiguration<'a> {
    pub fn begin(
        msel: u8,
        transport: Transport,
        qualifications: Qualifications,
        image: &'a [u8],
    ) -> Result<Self, Refusal> {
        // Cyclone V Table 93. Width/compression/security in FPP fixtures are
        // irrelevant here: no FPP data transport is offered by this model.
        let valid_straps = matches!(
            msel,
            0b00000
                | 0b00100
                | 0b00001
                | 0b00101
                | 0b00010
                | 0b00110
                | 0b10100
                | 0b11000
                | 0b10101
                | 0b11001
                | 0b10110
                | 0b11010
                | 0b10000
                | 0b10001
                | 0b10010
                | 0b10011
        );
        if !valid_straps {
            return Err(Refusal::InvalidStraps);
        }
        let active_serial = matches!(msel, 0b10010 | 0b10011);
        let passive_serial = matches!(msel, 0b10000 | 0b10001);
        let clock = match transport {
            Transport::ArmSpibscSingleMaster => return Err(Refusal::WrongDataPin),
            // On the drawn PS board an ARM master is possible. AS straps
            // would instead make FPGA DCLK an output and cause contention.
            Transport::ArmSpibscDualMaster | Transport::PassiveSerialMaster => {
                if !passive_serial {
                    return Err(Refusal::SchemeMismatch);
                }
                ClockOwner::Arm
            }
            Transport::ArmSpiSlave => return Err(Refusal::NoSlaveOnBoardPins),
            Transport::ExternalAsResponder => {
                if !active_serial {
                    return Err(Refusal::SchemeMismatch);
                }
                ClockOwner::Fpga
            }
            // JTAG is independent of the choice among valid MSEL settings.
            Transport::ExternalJtag => ClockOwner::ExternalJtag,
        };
        if !qualifications.flash_isolated {
            return Err(Refusal::FlashNotIsolated);
        }
        if !qualifications.timing_and_alignment {
            return Err(Refusal::TimingUnqualified);
        }
        if image.is_empty() {
            return Err(Refusal::EmptyImage);
        }
        Ok(Self {
            image,
            byte: 0,
            bit: 0,
            lsb_first: false,
            clock,
            released: false,
            rejected: false,
            complete: false,
        })
    }

    /// Quartus RBF byte convention: LSB first. `begin` instead accepts the
    /// stored-flash convention, whose bytes are already reversed for SPI.
    pub fn begin_rbf(
        msel: u8,
        transport: Transport,
        qualifications: Qualifications,
        image: &'a [u8],
    ) -> Result<Self, Refusal> {
        let mut load = Self::begin(msel, transport, qualifications, image)?;
        load.lsb_first = true;
        Ok(load)
    }

    /// A falling nCONFIG discards volatile progress, with no persistent side
    /// effect. Caller may then choose the ordinary IC331 boot sequence.
    pub fn assert_nconfig(&mut self) {
        self.byte = 0;
        self.bit = 0;
        self.released = false;
        self.rejected = false;
        self.complete = false;
    }

    pub fn release_nconfig(&mut self) {
        self.released = true;
    }

    pub fn status(&self) -> Status {
        Status {
            nstatus: self.released && !self.rejected,
            conf_done: self.released && self.complete,
        }
    }

    /// One qualified *data* clock; AS command/blanking alignment is an explicit
    /// prerequisite. JTAG framing is abstract too. Stored-flash bytes shift
    /// MSB first; `begin_rbf` shifts unmodified Quartus RBF bytes LSB first.
    pub fn clock_bit(&mut self, owner: ClockOwner) -> Result<Option<bool>, Refusal> {
        if !self.released {
            return Err(Refusal::InReset);
        }
        if self.rejected {
            return Err(Refusal::ImageRejected);
        }
        if self.complete {
            return Err(Refusal::AlreadyComplete);
        }
        if owner != self.clock {
            self.rejected = true;
            return Err(Refusal::WrongClockOwner);
        }
        if self.byte == self.image.len() {
            return Ok(None); // no completion without the explicit oracle
        }
        let mask = if self.lsb_first {
            1 << self.bit
        } else {
            0x80 >> self.bit
        };
        let value = self.image[self.byte] & mask != 0;
        self.bit += 1;
        if self.bit == 8 {
            self.bit = 0;
            self.byte += 1;
        }
        Ok(Some(value))
    }

    pub fn finish(&mut self, valid_image: bool) -> Result<(), Refusal> {
        if !self.released {
            return Err(Refusal::InReset);
        }
        if self.rejected {
            return Err(Refusal::ImageRejected);
        }
        if self.complete {
            return Err(Refusal::AlreadyComplete);
        }
        if self.byte != self.image.len() || self.bit != 0 {
            return Err(Refusal::ImageIncomplete);
        }
        if !valid_image {
            self.rejected = true;
            return Err(Refusal::ImageRejected);
        }
        self.complete = true;
        Ok(())
    }
}
