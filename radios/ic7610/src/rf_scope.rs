//! The RF FPGA's scope port: Main's RSPI3, as the FPGA (IC8901) answers it.
//!
//! Written from icom-docs ic7610/firmware-implementation.md ("RSPI3 range
//! writes", section 5 "Acquisition") and from what Main 1.45 and 1.30 were
//! seen to put on the wire here, 29 Dec 2026. Main selects the receiver on
//! P5_4 before each selection (the board passes it on, `set_receiver`);
//! a selection is one SPE period, and is one of two things:
//!
//! - **A range write**: an offset byte, then that many control bytes from
//!   it on, into the receiver's eight (`control`). Byte 0 says whether its
//!   scope runs (`03` off), bytes 1-5 its window, byte 6's high bits a
//!   generation Main steps on every change of geometry.
//! - **A scope request**: `90`, one dummy byte whose answer is a header,
//!   then 689 bytes Main's DMA reads: one sweep's magnitudes. Main takes the
//!   row only if the header's high nibble is the generation it last wrote
//!   in byte 6 and its low nibble differs from the last row's; otherwise it
//!   ends the selection and asks again about 1.5 ms later.
//!
//! So that check is the FPGA saying whether a new sweep is ready, and this
//! model answers with one only when the receiver has offered a row
//! (`offer`): its header carries the receiver's generation and the next
//! tag. With nothing new it answers `ff`, which no generation can match
//! (byte 6 steps by 0x20 from 0, so its high nibble is even; **inferred**,
//! the bits below b5 have only been seen clear). What a real FPGA answers
//! between sweeps is not known; a repeated tag would be refused the same
//! way, but before the first sweep Main has no tag to compare.
//!
//! Until 29 Dec 2026 the board answered RSPI3 with a stub (a status byte
//! and a completion interrupt after SPCR 48), and the finished row was
//! written straight into Main 1.45's acquisition record, as if this
//! exchange had happened. Every other release kept the scope empty, since
//! the record lives elsewhere in them, and even on 1.45 the rows were drawn
//! while Main had its scope switched off and would never have asked.
//!
//! Rows are the FPGA's raw magnitudes; Main itself adds the reference
//! level and clamps to 0..200 (its normaliser).
//!
//! A sweep covers the window Main wrote (`window`), not one read from
//! Main's RAM: bytes 1-3 are the offset of its middle from the dial (+1500
//! Hz in USB, where the passband sits) and bytes 4-5 its half-width. Main
//! moves the row back onto the dial itself. The geometry 1.45's RAM gave
//! (settings.rs) is the row after that move, and centring sweeps on it put
//! every signal 1.5 kHz off once Main read rows raw from here.
use crate::receive::BINS;
use rza1::spi::SpiTarget;

/// The first byte of a scope request.
pub const REQUEST: u8 = 0x90;
/// What a request is answered with while no new sweep is ready.
pub const NOTHING_NEW: u8 = 0xff;

#[derive(Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
enum Frame {
    /// Nothing clocked yet in this selection.
    Start,
    /// A range write, at this control byte next.
    Write(u8),
    /// A request, answered with this many of the row's bytes so far
    /// (`None` before the header).
    Request(Option<usize>),
    /// A request refused, or a row that has been read to its end.
    Idle,
}

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct RfScope {
    control: [[u8; 8]; 2],
    rows: [[u8; BINS]; 2],
    pending: [bool; 2],
    /// The low nibble of each receiver's last header.
    tag: [u8; 2],
    rx: usize,
    frame: Frame,
    /// The row being read out, and whose.
    reading: usize,
    /// Range-write selections, requests, and rows Main was given.
    pub writes: u64,
    pub requests: u64,
    pub rows_read: u64,
}

impl Default for RfScope {
    fn default() -> Self {
        Self {
            control: [[0; 8]; 2],
            rows: [[0; BINS]; 2],
            pending: [false; 2],
            tag: [0; 2],
            rx: 0,
            frame: Frame::Start,
            reading: 0,
            writes: 0,
            requests: 0,
            rows_read: 0,
        }
    }
}

impl RfScope {
    /// P5_4: which receiver the next selection is for.
    pub fn set_receiver(&mut self, rx: usize) {
        self.rx = rx & 1;
    }
    /// A finished sweep for `rx`, replacing one Main has not taken yet.
    pub fn offer(&mut self, rx: usize, row: &[u8; BINS]) {
        self.rows[rx] = *row;
        self.pending[rx] = true;
    }
    /// The receiver's control bytes as Main last wrote them.
    pub fn control(&self, rx: usize) -> [u8; 8] {
        self.control[rx]
    }
    /// Whether Main has the receiver's scope running (control byte 0's
    /// low bits clear).
    pub fn running(&self, rx: usize) -> bool {
        self.control[rx][0] & 3 == 0
    }
    /// The window Main asked `rx`'s sweeps to cover, from control bytes
    /// 1-5: an offset from the dial in Hz (24 bits, two's complement) and
    /// the half-width in 50 Hz units, as (offset, full width). None until
    /// Main has written one.
    pub fn window(&self, rx: usize) -> Option<(i64, u32)> {
        let c = &self.control[rx];
        let half = u32::from(u16::from_be_bytes([c[4], c[5]])) * 50;
        if half == 0 {
            return None;
        }
        let offset = (i32::from_be_bytes([c[1], c[2], c[3], 0]) >> 8) as i64;
        Some((offset, half * 2))
    }
    fn header(&mut self) -> u8 {
        let rx = self.rx;
        if !self.pending[rx] {
            self.frame = Frame::Idle;
            return NOTHING_NEW;
        }
        self.pending[rx] = false;
        self.tag[rx] = (self.tag[rx] + 1) & 0xf;
        self.reading = rx;
        self.rows_read += 1;
        self.frame = Frame::Request(Some(0));
        (self.control[rx][6] & 0xf0) | self.tag[rx]
    }
}

impl SpiTarget for RfScope {
    fn select(&mut self, _now_ns: u64, _ssl: u8) {
        self.frame = Frame::Start;
    }
    fn deselect(&mut self, _now_ns: u64) {
        self.frame = Frame::Start;
    }
    fn transfer(&mut self, _now_ns: u64, mosi: u8) -> u8 {
        match self.frame {
            Frame::Start if mosi == REQUEST => {
                self.requests += 1;
                self.frame = Frame::Request(None);
                0
            }
            Frame::Start => {
                self.writes += 1;
                self.frame = Frame::Write(mosi);
                0
            }
            Frame::Write(at) => {
                if let Some(b) = self.control[self.rx].get_mut(at as usize) {
                    *b = mosi;
                }
                self.frame = Frame::Write(at.saturating_add(1));
                0
            }
            Frame::Request(None) => self.header(),
            Frame::Request(Some(n)) if n < BINS => {
                self.frame = Frame::Request(Some(n + 1));
                self.rows[self.reading][n]
            }
            Frame::Request(Some(_)) | Frame::Idle => NOTHING_NEW,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(s: &mut RfScope, rx: usize, bytes: &[u8]) -> Vec<u8> {
        s.set_receiver(rx);
        s.select(0, 0);
        let out = bytes.iter().map(|&b| s.transfer(0, b)).collect();
        s.deselect(0);
        out
    }
    /// A request as Main 1.45 makes it: 90, a dummy for the header, then
    /// (if it accepts) the row by DMA.
    fn request(s: &mut RfScope, rx: usize) -> (u8, Vec<u8>) {
        s.set_receiver(rx);
        s.select(0, 0);
        s.transfer(0, REQUEST);
        let header = s.transfer(0, 0);
        let row = (0..BINS).map(|_| s.transfer(0, 0)).collect();
        s.deselect(0);
        (header, row)
    }

    #[test]
    fn a_range_write_lands_in_the_selected_receivers_control_bytes() {
        let mut s = RfScope::default();
        // Main 1.45 at boot: both scopes off.
        for rx in 0..2 {
            frame(&mut s, rx, &[0, 3, 0, 0, 0, 0, 0, 0, 1]);
        }
        assert!(!s.running(0) && !s.running(1));
        // CI-V 27 10 01: MAIN's scope on, +1500 Hz, +/-25 kHz, generation 1.
        frame(&mut s, 0, &[0, 0x06, 0, 0x05, 0xdc, 0x01, 0xf4, 0x20]);
        assert_eq!(s.control(0), [0x06, 0, 0x05, 0xdc, 0x01, 0xf4, 0x20, 1]);
        assert_eq!(s.control(1), [3, 0, 0, 0, 0, 0, 0, 1]);
        // A write from an offset touches only the bytes it names.
        frame(&mut s, 0, &[6, 0x40]);
        assert_eq!(s.control(0)[5..], [0xf4, 0x40, 1]);
        assert_eq!(s.writes, 4);
    }

    #[test]
    fn a_request_gets_a_row_only_when_a_new_sweep_is_ready() {
        let mut s = RfScope::default();
        frame(&mut s, 1, &[0, 0, 0, 0, 0, 0, 0, 0x40]);
        assert_eq!(request(&mut s, 1).0, NOTHING_NEW, "no sweep yet");

        let row: [u8; BINS] = core::array::from_fn(|k| (k % 201) as u8);
        s.offer(1, &row);
        assert_eq!(request(&mut s, 0).0, NOTHING_NEW, "the other receiver has none");
        let (header, got) = request(&mut s, 1);
        assert_eq!(header, 0x41, "the generation Main wrote, and a new tag");
        assert_eq!(got, row);
        assert_eq!(request(&mut s, 1).0, NOTHING_NEW, "the same sweep is not given twice");

        // The next sweep, after a geometry change: the new generation and
        // the next tag, so Main's "differs from the last" check passes.
        frame(&mut s, 1, &[6, 0x60]);
        s.offer(1, &row);
        assert_eq!(request(&mut s, 1).0, 0x62);
        assert_eq!(s.rows_read, 2);
    }

    #[test]
    fn the_window_is_the_offset_and_half_width_main_wrote() {
        let mut s = RfScope::default();
        assert_eq!(s.window(0), None, "nothing written yet");
        // USB: +1500 Hz, +/-25 kHz (500 x 50 Hz).
        frame(&mut s, 0, &[1, 0x00, 0x05, 0xdc, 0x01, 0xf4]);
        assert_eq!(s.window(0), Some((1500, 50_000)));
        // LSB's offset is below the dial: 24-bit two's complement.
        frame(&mut s, 1, &[1, 0xff, 0xfa, 0x24, 0x00, 0x64]);
        assert_eq!(s.window(1), Some((-1500, 10_000)));
    }

    #[test]
    fn nothing_new_never_passes_mains_generation_check() {
        // Byte 6's generation is b7:5, so its high nibble is even.
        for generation in 0..8u8 {
            assert_ne!(NOTHING_NEW >> 4, (generation << 5) >> 4);
        }
    }
}
