//! MDIO, the management bus between an Ethernet MAC and its PHY (IEEE
//! 802.3 clause 22), as wires: what a MAC model's management pins put on
//! MDC and MDIO, and what level comes back.
//!
//! Wires rather than register reads because that is all the RZ/A1H's
//! ETHER gives the CPU: its PIR register is three output bits and one
//! input bit, and the firmware bit-bangs whole management frames through
//! it. A controller with a register-level MDIO engine would drive the same
//! trait bit by bit, so one PHY model serves both.
//!
//! Here, and not in a SoC or parts crate, for the reason `i2c` is: the SoC
//! crate's MAC calls it and the parts crate's PHY implements it, and
//! neither may depend on the other.

/// What hangs on MDC/MDIO (a PHY, or several on one bus), seen from the
/// station management side.
pub trait MdioTarget {
    /// The station's pins after any change: MDC's level, and MDIO as the
    /// station drives it, or None while it has released the line to read.
    /// Returns the level on MDIO, which the station reads back: the PHY's
    /// while it drives, else the station's, else the bus's pull-up (1).
    ///
    /// Called at least on every MDC edge; a call that changes nothing is
    /// harmless. The PHY samples MDIO on MDC's rising edge and changes its
    /// own output in response to that edge (802.3 22.3.4), so a level read
    /// after a rising edge already shows the PHY's next bit.
    fn drive(&mut self, now_ns: u64, mdc: bool, mdio: Option<bool>) -> bool;
}

/// Nothing fitted: MDIO is the pull-up alone, so every read frame comes
/// back as 0xffff, which is how a station recognises an empty address.
pub struct NoTarget;

impl MdioTarget for NoTarget {
    fn drive(&mut self, _: u64, _: bool, mdio: Option<bool>) -> bool {
        mdio.unwrap_or(true)
    }
}
