//! Identity portion of the RF FPGA's SCIF1 word protocol, derived from
//! Main 1.45: query 0x2009eae8, format 0x2009e304, check 0x20044a38.
//! Error 0 -> Main message 0x57 -> D2 message 0x32 (wrong FPGA version).
//! This is not the RSPI3 scope/config link or a CI-V frame transport.

#[derive(Default)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct RfVersion {
    tx: [u8; 4],
    len: usize,
    pending: Option<(u8, u32)>,
    high: u16,
    levels: [u16; 2],
    measurement_valid: bool,
    pub queries: u64,
    pub first_query: u32,
    pub first_reply: u32,
    pub words: u64,
    pub reads: u64,
    pub last_word: u32,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn identity_waits_for_two_discarded_read_frames() {
        let mut rf = RfVersion::default();
        assert_eq!(rf.pin(2, 8, false), None);
        for b in 0xe000_0000u32.reverse_bits().to_le_bytes() { rf.transmit(b); }
        for expected in [0x1000_0000u32, 0x1000_0000, 0xf033_3338, 0x1000_0000] {
            assert_eq!(rf.pin(2, 8, true), None);
            let got = u32::from_le_bytes(rf.pin(2, 8, false).unwrap()).reverse_bits();
            assert_eq!(got, expected);
        }
        assert_eq!((rf.queries, rf.first_query, rf.first_reply), (1, 0xe000_0000, 0xf033_3338));
    }

    #[test]
    fn sub_read_does_not_consume_the_main_identity() {
        let mut rf = RfVersion::default();
        for b in 0xe000_0000u32.reverse_bits().to_le_bytes() { rf.transmit(b); }
        for _ in 0..4 {
            rf.pin(2, 10, true);
            assert_eq!(u32::from_le_bytes(rf.pin(2, 10, false).unwrap()).reverse_bits(), 0x1000_0000);
        }
        for expected in [0x1000_0000, 0x1000_0000, 0xf033_3338] {
            rf.pin(2, 8, true);
            assert_eq!(u32::from_le_bytes(rf.pin(2, 8, false).unwrap()).reverse_bits(), expected);
        }
    }

    #[test]
    fn each_rf_word_carries_its_source_measurement_and_off_clears_it() {
        let mut rf = RfVersion::default();
        rf.set_levels([379, 700]);
        for (pin, raw) in [(8, 379), (10, 700)] {
            rf.pin(2, pin, true);
            assert_eq!(u32::from_le_bytes(rf.pin(2, pin, false).unwrap()).reverse_bits(),
                       0x1400_0000 | raw << 16);
        }
        rf.set_levels([0; 2]);
        rf.pin(2, 8, true);
        assert_eq!(u32::from_le_bytes(rf.pin(2, 8, false).unwrap()).reverse_bits(), 0x1400_0000);
    }
}

impl RfVersion {
    pub fn set_levels(&mut self, levels: [u16; 2]) {
        self.levels = levels.map(|v| v.min(1023));
        self.measurement_valid = true;
    }
    pub fn transmit(&mut self, byte: u8) {
        self.tx[self.len] = byte;
        self.len += 1;
        if self.len != 4 { return; }
        self.len = 0;
        let word = u32::from_le_bytes(self.tx).reverse_bits();
        self.words += 1;
        self.last_word = word;
        if word & !1 == 0xe000_0000 {
            self.queries += 1;
            if self.queries == 1 { self.first_query = word; }
            // Only the program identity is checked here. Main compares
            // the first four formatted bytes to its literal "3.38".
            // The second query reads the build field, which is unmodelled.
            let reply = if word & 1 == 0 { 0xf033_3338 } else { 0xf030_3030 };
            // Main discards two words before searching for class F.
            self.pending = Some((2, reply));
        }
    }

    /// P2_8/P2_10 falling edges finish the CPU's RF read-frame sync.
    /// A released pin at boot is not a frame; require a preceding rise.
    pub fn pin(&mut self, port: u8, bit: u8, high: bool) -> Option<[u8; 4]> {
        if port != 2 || !matches!(bit, 8 | 10) { return None; }
        let mask = 1 << bit;
        let was_high = self.high & mask != 0;
        if high { self.high |= mask; } else { self.high &= !mask; }
        if high || !was_high { return None; }
        self.reads += 1;
        // Identity queries address the Main receiver (P2_8 / SCIF1).
        // A SUB read (P2_10 / SCIF0) must not spend that pending answer.
        let word = match if bit == 8 { self.pending } else { None } {
            Some((0, reply)) => {
                self.pending = None;
                if self.first_reply == 0 { self.first_reply = reply; }
                reply
            }
            Some((left, reply)) => {
                self.pending = Some((left - 1, reply));
                0x1000_0000
            }
            None => 0x1000_0000,
        };
        // Class 1's bits 25:16 are the native ten-bit measurement at
        // record +6 (parser 0x2009f248). A zero idle word otherwise
        // overwrites the source measurement on every accepted RF read.
        // Type 1 in bits 27:26 also marks record +0x41 valid; without
        // it Main 0x200a4780 skips measurement processing altogether.
        let word = if word >> 28 == 1 && self.measurement_valid {
            word | 0x0400_0000 | ((self.levels[usize::from(bit == 10)] as u32) << 16)
        } else { word };
        Some(word.reverse_bits().to_le_bytes())
    }
}
