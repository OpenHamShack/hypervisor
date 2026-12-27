//! The module standby handshake: STBREQ1/2 and STBACK1/2 (manual
//! §55.2.21-55.2.24, procedure §55.3.5).
//!
//! Ported from icom-emu hw/rza1/stbc.c, where each acknowledgement simply
//! followed its request. Before stopping a bus master software sets its
//! STBREQ bit and waits for the matching STBACK, then sets the master's
//! MSTP bit; to restart it clears MSTP, then STBREQ, and waits for STBACK
//! to clear. The IC-7300 does the first when it shuts the graphics stack
//! down at power-off (FUN_2007ebd0 from eglTerminate: STBREQ2 bit 0, then a
//! poll of STBACK2 bit 0); E1.50 on the IC-9700 does both for OpenVG
//! (0x201819cc) and VDC5, and left OpenVG with STBCR10=0x01, STBREQ2=
//! STBACK2=0x01 at the hand-over.
//!
//! What the manual says, and the model does:
//! - "The CPU or peripheral module returns a standby acknowledgement on
//!   receipt of a request ... if it is ready for standby." A master is
//!   ready when it has nothing in progress: the SoC tells this model which
//!   are (`ready`), OpenVG only with its queue drained and no operation
//!   running; the masters hv models as atomic (VDC5's scan-out, E-DMAC)
//!   and the ones it does not model at all are always ready.
//! - "When the MSTP bit for the corresponding module is 1, writing 1 to
//!   the STBRQ bit has no effect" (STBREQ note 1), and STBACK bits "are set
//!   to 1 when a standby acknowledgement is transmitted from the module
//!   while the MSTP bit ... is set to 0" (STBACK note 1). So with the clock
//!   stopped a request cannot be raised and the acknowledgement holds what
//!   it was: the leave state's STBACK2=0x01 under MSTP100=1.
//!   The rest of the power-down block stays with the CPG.

use hv_core::mmio::{Ctx, Device};

/// STBREQ1 at +0 through STBACK2 at +0x14.
pub const SIZE: u32 = 0x18;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct Stbc {
    req: [u8; 2],
    ack: [u8; 2],
    /// Per register, the bits whose module's clock runs (MSTP = 0) and
    /// whose master is ready to stop: the SoC keeps these current.
    pub running: [u8; 2],
    pub ready: [u8; 2],
    /// TEST ONLY (test_stimulus.rs): guest time from which STBACK2 bit 0
    /// (OpenVG) may follow its request.
    #[cfg(feature = "test-openvg-no-ack")]
    openvg_ack_at: u64,
}

impl Stbc {
    pub const fn new() -> Stbc {
        Stbc { req: [0; 2], ack: [0; 2], running: [0xff; 2], ready: [0xff; 2], #[cfg(feature = "test-openvg-no-ack")] openvg_ack_at: 0 }
    }

    /// Bring the acknowledgements up to date with requests, readiness and
    /// the clocks.
    fn refresh(&mut self, _now: u64) {
        for r in 0..2 {
            #[allow(unused_mut)]
            let mut ready = self.ready[r];
            #[cfg(feature = "test-openvg-no-ack")]
            if r == 1 && _now < self.openvg_ack_at {
                ready &= !1;
            }
            let live = self.running[r];
            // A request withdrawn is acknowledged at once: nothing has to
            // finish for a module to be told it may run.
            let want = self.req[r] & ready;
            self.ack[r] = (self.ack[r] & !live) | (want & live);
        }
    }
}

impl Default for Stbc {
    fn default() -> Self {
        Self::new()
    }
}

impl Device for Stbc {
    fn name(&self) -> &'static str {
        "stbc"
    }

    fn read(&mut self, ctx: &Ctx, offset: u32, _size: u8) -> u32 {
        self.refresh(ctx.now_ns);
        match offset {
            0x00 => self.req[0] as u32,
            0x04 => self.req[1] as u32,
            0x10 => self.ack[0] as u32,
            0x14 => self.ack[1] as u32,
            _ => 0,
        }
    }

    fn write(&mut self, _ctx: &Ctx, offset: u32, _size: u8, value: u32) {
        if offset == 0 || offset == 4 {
            let r = offset as usize / 4;
            #[cfg(feature = "test-openvg-no-ack")]
            if r == 1 && value & 1 != 0 && self.req[1] & 1 == 0 {
                self.openvg_ack_at = crate::test_stimulus::until(_ctx.now_ns, crate::test_stimulus::OPENVG_ACK_MS);
            }
            // A 1 has no effect on a stopped module's bit (STBREQ note 1).
            let held = self.req[r] & !self.running[r];
            self.req[r] = value as u8 & (self.running[r] | held);
        }
        self.refresh(_ctx.now_ns);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[allow(dead_code)]
    const T: Ctx = Ctx { now_ns: 0 };

    #[cfg(feature = "test-openvg-no-ack")]
    #[test]
    fn a_test_build_withholds_the_openvg_ack() {
        let mut s = Stbc::new();
        s.write(&Ctx { now_ns: 1_000 }, 0x04, 1, 1);
        assert_eq!(s.read(&Ctx { now_ns: 1_000 }, 0x14, 1) & 1, 0, "no ack yet");
        match crate::test_stimulus::OPENVG_ACK_MS {
            Some(ms) => assert_eq!(s.read(&Ctx { now_ns: 1_000 + ms * 1_000_000 }, 0x14, 1) & 1, 1, "acked on schedule"),
            None => assert_eq!(s.read(&Ctx { now_ns: u64::MAX - 1 }, 0x14, 1) & 1, 0, "never"),
        }
    }

    #[cfg(not(feature = "test-openvg-no-ack"))]
    #[test]
    fn an_idle_running_master_acknowledges_at_once() {
        let mut s = Stbc::new();
        // FUN_2007ebd0: STBREQ2 |= 1, then poll STBACK2 bit 0.
        let v = s.read(&T, 0x04, 1) | 1;
        s.write(&T, 0x04, 1, v);
        assert_eq!(s.read(&T, 0x14, 1) & 1, 1);
        assert_eq!(s.read(&T, 0x10, 1), 0, "STBACK1 untouched");
        s.write(&T, 0x14, 1, 0);
        assert_eq!(s.read(&T, 0x14, 1), 1, "STBACK is read-only");
    }

    #[cfg(not(feature = "test-openvg-no-ack"))]
    #[test]
    fn a_busy_master_acknowledges_only_once_idle() {
        let mut s = Stbc::new();
        s.ready[1] &= !1; // OpenVG has work queued
        s.write(&T, 0x04, 1, 1);
        assert_eq!(s.read(&T, 0x14, 1) & 1, 0, "busy: no ack");
        s.ready[1] |= 1;
        assert_eq!(s.read(&T, 0x14, 1) & 1, 1, "drained: ack");
    }

    #[cfg(not(feature = "test-openvg-no-ack"))]
    #[test]
    fn stops_and_restarts_in_the_manuals_order() {
        let mut s = Stbc::new();
        // Stop: request, ack, then MSTP100 = 1 (the SoC clears running).
        s.write(&T, 0x04, 1, 1);
        assert_eq!(s.read(&T, 0x14, 1), 1);
        s.running[1] &= !1;
        assert_eq!(s.read(&T, 0x14, 1), 1, "held under the stopped clock: the leave state's STBACK2=0x01");
        // A request to a stopped module cannot be raised.
        s.write(&T, 0x04, 1, 0);
        assert_eq!(s.read(&T, 0x04, 1), 0);
        s.write(&T, 0x04, 1, 1);
        assert_eq!(s.read(&T, 0x04, 1), 0, "STBREQ note 1: writing 1 has no effect");
        assert_eq!(s.read(&T, 0x14, 1), 1, "and the ack does not move while stopped");
        // Restart (0x201819cc): MSTP100 = 0, clear the request, wait for
        // STBACK2 bit 0 to clear.
        s.running[1] |= 1;
        assert_eq!(s.read(&T, 0x14, 1), 0);
    }
}
