//! `SpiTarget`: what sits on an SPI master's wires, seen from the master.
//!
//! The SoC crate never names a radio's part (notes/porting.md), so an SPI
//! controller model talks to whatever the board attaches through this
//! trait, and the board's parts (the IC-7300's FPGA on RSPI2) implement
//! it. It is the whole contract between the two:
//!
//! - `select(now, ssl)` when slave-select line `ssl` (SSL0-3) becomes
//!   active: a transfer begins. A board with several parts on one channel
//!   demultiplexes on `ssl`.
//! - `transfer(now, mosi) -> miso`, one byte each way, in the order the
//!   bytes cross the wire, each as it would be clocked MSB first. A
//!   controller sending wider frames, or LSB first, presents them so.
//! - `deselect(now)` when the active line is released.
//!
//! Times are guest nanoseconds, for a part whose answers depend on time
//! (the FPGA's sweep counter).

pub trait SpiTarget {
    fn select(&mut self, now_ns: u64, ssl: u8);
    fn deselect(&mut self, now_ns: u64);
    fn transfer(&mut self, now_ns: u64, mosi: u8) -> u8;
    /// The controller's enable (RSPI SPCR.SPE) set or cleared. Not a wire,
    /// but for a far end whose framing the firmware makes with it: the
    /// IC-705's IF DSP link sends each word as one SPE period with SSL
    /// dropping after every byte. Most targets ignore it.
    fn enable(&mut self, _now_ns: u64, _on: bool) {}
}

/// Nothing attached: MISO reads 0.
pub struct NoTarget;

impl SpiTarget for NoTarget {
    fn select(&mut self, _: u64, _: u8) {}
    fn deselect(&mut self, _: u64) {}
    fn transfer(&mut self, _: u64, _: u8) -> u8 {
        0
    }
}
