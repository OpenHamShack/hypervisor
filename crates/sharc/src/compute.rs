//! Chapter 12 compute-field decomposition. Operation selectors and modifier
//! bits are preserved: no host floating-point operation is performed.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Unit {
    Alu,
    Multiplier,
    Shifter,
    Reserved,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Compute {
    Single {
        unit: Unit,
        opcode: u8,
        result: u8,
        x: u8,
        y: u8,
    },
    DualAlu {
        float: bool,
        add: u8,
        subtract: u8,
        x: u8,
        y: u8,
    },
    MultiplyAlu {
        opcode: u8,
        multiply: u8,
        alu: u8,
        mx: u8,
        my: u8,
        ax: u8,
        ay: u8,
    },
    MultiplyDualAlu {
        float: bool,
        multiply: u8,
        add: u8,
        subtract: u8,
        mx: u8,
        my: u8,
        ax: u8,
        ay: u8,
    },
    /// Table 12-10's operand field; preserved without guessing accumulator
    /// aliases from the ordinary multiplier register layout.
    MrTransfer {
        encoded: u32,
    },
    Short {
        opcode: u8,
        result: u8,
        input: u8,
    },
    ShiftImmediate {
        opcode: u8,
        result: u8,
        input: u8,
        immediate: u16,
    },
}

impl Compute {
    pub const fn full(bits: u32) -> Self {
        let bits = bits & 0x7f_ffff;
        let r = ((bits >> 8) & 15) as u8;
        let x = ((bits >> 4) & 15) as u8;
        let y = (bits & 15) as u8;
        if bits & (1 << 22) == 0 {
            if bits >> 16 == 0x07 || bits >> 16 == 0x0f {
                return Self::DualAlu {
                    float: bits & (1 << 19) != 0,
                    subtract: ((bits >> 12) & 15) as u8,
                    add: r,
                    x,
                    y,
                };
            }
            return Self::Single {
                unit: match (bits >> 20) & 3 {
                    0 => Unit::Alu,
                    1 => Unit::Multiplier,
                    2 => Unit::Shifter,
                    _ => Unit::Reserved,
                },
                opcode: ((bits >> 12) & 255) as u8,
                result: r,
                x,
                y,
            };
        }
        // The MR transfer occupies the 100000 prefix of the multifunction
        // space (table 12-10), not the single multiplier's zero opcode.
        if bits >> 17 == 0x20 {
            return Self::MrTransfer {
                encoded: bits & 0x1ffff,
            };
        }
        let multiply = ((bits >> 12) & 15) as u8;
        let mx = ((bits >> 6) & 3) as u8;
        let my = 4 + ((bits >> 4) & 3) as u8;
        let ax = 8 + ((bits >> 2) & 3) as u8;
        let ay = 12 + (bits & 3) as u8;
        if bits & (1 << 21) != 0 {
            Self::MultiplyDualAlu {
                float: bits & (1 << 20) != 0,
                subtract: ((bits >> 16) & 15) as u8,
                multiply,
                add: r,
                mx,
                my,
                ax,
                ay,
            }
        } else {
            Self::MultiplyAlu {
                opcode: ((bits >> 16) & 63) as u8,
                multiply,
                alu: r,
                mx,
                my,
                ax,
                ay,
            }
        }
    }

    pub const fn short(bits: u16) -> Self {
        Self::Short {
            opcode: ((bits >> 8) & 15) as u8,
            result: ((bits >> 4) & 15) as u8,
            input: (bits & 15) as u8,
        }
    }

    pub const fn immediate(bits: u32, extension: u8) -> Self {
        Self::ShiftImmediate {
            opcode: ((bits >> 16) & 63) as u8,
            result: ((bits >> 4) & 15) as u8,
            input: (bits & 15) as u8,
            immediate: (((extension & 15) as u16) << 8) | ((bits >> 8) & 255) as u16,
        }
    }
}
