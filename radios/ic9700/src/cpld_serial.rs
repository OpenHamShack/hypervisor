//! Port-10 serial transport recovered from E1.50 0x20102468/0x201024cc.
//! P10.13 is data, .12 rising clocks MSB first, .15 rising latches a word.
//! Select 2: eight control bits; 1: sixteen control bits; 4: twelve bits,
//! reversed one-based channel nibble and an eight-bit level. Device part
//! numbers and RF calibration remain unknown; none is an established NCO.

#[derive(Clone, Copy, Default)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct SerialRow {
    pub count: u32,
    pub value: u32,
    pub bits: u8,
    pub select: u8,
}

pub const ROWS: usize = 16;

/// Select-1 bits 7:6, the pair the hand-over hook's one approved port-10 write
/// may change (see `Serial::hand_over`). E1.50 sets them per mode class,
/// which is why they were first called "mode bits", but the board map
/// (IC2801 Q8/Q7) shows they drive NASBS and AMS, which pick the AM and
/// non-AM ALC networks: transmit-side controls, not a receive mode
/// select. Bit 5 next to them is ASQLS, the ACC squelch output, not an AF
/// mute. The name is kept because tx_guard's ModeOnly class follows it.
pub const FRONT16_MODE: u16 = 0x00c0;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 3))]
pub struct Serial {
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    pub tx: tx_guard::GuestTxObserver,
    pins: u16,
    value: u32,
    bits: u8,
    select: u8,
    mixed: bool,
    /// Requested words, retained for transport diagnostics only.
    pub requested8: u8,
    pub requested16: u16,
    /// The last select-1 word latched by anyone, Icom or the guest after it:
    /// the baseline the next one is classified against. `None` until one is.
    previous16: Option<u16>,
    /// Set at the hand-over. Before it the words are E1.50's and
    /// only move the baseline; after it each is classified as well.
    handed_over: bool,
    /// Effective front-end outputs. The emulator has no RF, so the latched
    /// word applies here in full (it is counted, not refused).
    pub control8: u8,
    pub control16: u16,
    pub levels: [u8; 12],
    #[cfg(feature = "fpga-trace")]
    pub rows: [SerialRow; ROWS],
}

impl Serial {
    pub const fn new() -> Self {
        Self { tx: tx_guard::GuestTxObserver::new(), requested8: 0, requested16: 0, previous16: None, handed_over: false, pins: 0xffff, value: 0, bits: 0, select: 0, mixed: false,
            control8: 0, control16: 0, levels: [0; 12],
            #[cfg(feature = "fpga-trace")]
            rows: [SerialRow { count: 0, value: 0, bits: 0, select: 0 }; ROWS],
        }
    }

    /// The hand-over hook has taken the CPU from E1.50 (Board::icom_handed_over).
    /// From now on each select-1 word is also classified against the one
    /// before it, the first against E1.50's last. This only adds evidence:
    /// A guest started without E1.50 never hands over, so its words are not
    /// classified. The classification adds evidence only; the word applies
    /// (the emulator has no RF) and is counted, whatever bits 7:6 request.
    pub fn hand_over(&mut self) { self.handed_over = true; }

    /// Receive-model observation only. Bits 9/10 request schematic RFA/RFB
    /// enabled, irrespective of MAIN/SUB identity. No physical latch output.
    /// I: active-high policy from E1.50 0x200fef94; circuitry is omitted in SM10-10.
    pub fn receive_paths(&self) -> Option<u8> {
        self.previous16.map(|_| ((self.requested16 >> 9) & 3) as u8)
    }

    /// Read-only speaker observation: only SPAS/SPBS/AFOS/ISPAS/ISPBS are
    /// exposed to the receive model, independently of the applied word.
    pub fn speaker_select1(&self) -> Option<u16> {
        self.previous16.map(|_| self.requested16 & 0x1f)
    }

    pub fn select(&mut self, select: u8) {
        #[cfg(feature = "fpga-trace")]
        crate::control_trace::emit("select", &[select]);
        if self.bits != 0 && select != self.select { self.mixed = true; }
        self.select = select;
    }

    pub fn pin(&mut self, bit: u8, high: bool) {
        let mask = 1u16 << bit;
        let rising = high && self.pins & mask == 0;
        self.pins = (self.pins & !mask) | if high { mask } else { 0 };
        if !rising { return; }
        if bit == 12 {
            self.value = (self.value << 1) | ((self.pins >> 13) & 1) as u32;
            self.bits = self.bits.saturating_add(1);
        } else if bit == 15 && self.bits != 0 {
            #[cfg(any(feature = "fpga-trace", feature = "ohs-store-log", feature = "tx-path"))]
            {
                let v = self.value.to_le_bytes();
                crate::control_trace::emit("serial", &[self.select, self.bits, self.mixed as u8, v[0], v[1], v[2], v[3]]);
            }
            self.latch();
            self.value = 0;
            self.bits = 0;
            self.mixed = false;
        }
    }

    /// The emulator has no RF, so a latched word applies to the effective
    /// front-end outputs (control8/control16/levels) rather than being
    /// refused; the observer still counts the TX-capable words as a firmware
    /// test-bed signal. The select-1 ModeOnly/Other classification, used by a
    /// receive-only mode-change check, is unchanged.
    fn latch(&mut self) {
        let mut row = 14; // Unknown selection/width, never guessed as a PLL.
        if self.mixed || self.bits > 32 {
            row = 15;
        } else {
            match (self.select, self.bits) {
                (2, 8) => {
                    self.requested8 = self.value as u8;
                    self.control8 = self.requested8;
                    self.tx.observe(tx_guard::GuestTxKind::Front8, 1);
                    row = 0;
                }
                (1, 16) => {
                    let word = self.value as u16;
                    if self.handed_over {
                        let change = match self.previous16 {
                            Some(p) if (word ^ p) & !FRONT16_MODE == 0 => tx_guard::Front16Change::ModeOnly,
                            _ => tx_guard::Front16Change::Other,
                        };
                        self.tx.note_front16(change);
                    }
                    self.previous16 = Some(word);
                    self.requested16 = word;
                    self.control16 = word;
                    self.tx.observe(tx_guard::GuestTxKind::Front16, 1);
                    row = 1;
                }
                (4, 12) => {
                    let address = ((self.value >> 8) as u8).reverse_bits() >> 4;
                    if (1..=12).contains(&address) {
                        let ch = (address - 1) as usize;
                        match ch {
                            6 => self.tx.observe(tx_guard::GuestTxKind::Dac6, 1),
                            7 => self.tx.observe(tx_guard::GuestTxKind::Dac7, 1),
                            _ => {}
                        }
                        self.levels[ch] = self.value as u8;
                        row = address as usize + 1;
                    } else { row = 15; }
                }
                _ => {}
            }
        }
        #[cfg(feature = "fpga-trace")]
        {
            let r = &mut self.rows[row];
            r.count = r.count.saturating_add(1);
            r.value = self.value;
            r.bits = self.bits;
            r.select = self.select;
        }
        #[cfg(not(feature = "fpga-trace"))]
        let _ = row;
    }
}
