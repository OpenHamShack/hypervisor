//! Cable lifecycle, enabled only by the IC-705. Keep the default USB
//! implementation and its panic source locations unchanged for other radios.
use super::{Ctl, Usb, VBINT, VALID, CTRT, PID, CCPL};

impl Ctl {
    /// End the wire session without erasing the driver's register setup.
    /// No old transfer, completion or transaction count may survive reset.
    pub(super) fn clear_session(&mut self) {
        self.latched &= !(VALID | CTRT);
        self.ctsq = 0;
        self.usbaddr = 0;
        self.setup = [0; 4];
        self.brdysts = 0;
        self.nrdysts = 0;
        self.bempsts = 0;
        self.dcpctr &= !(PID | CCPL);
        self.dcp_tx.clear(true);
        self.dcp_rx.clear(false);
        for p in &mut self.pipes {
            p.ctr &= !PID;
            p.count = 0;
            let tx = p.tx();
            p.buf.clear(tx);
        }
    }
}

impl Usb {
    /// Change the physical cable. Call `Soc::touch` or `update` afterwards
    /// to publish the interrupt and schedule the host's next action.
    pub fn set_vbus(&mut self, on: bool) {
        if self.ctl.vbus == on { return; }
        self.ctl.vbus = on;
        self.ctl.latched |= VBINT;
        if !on {
            self.ctl.detach();
            if let Some(h) = self.host.as_mut() { h.disconnect(); }
        }
        // Invalidate an old debounce, enumeration or pacing deadline even
        // when both cable edges happen before the next scheduled update.
        self.wake = None;
        self.ctl.kick = true;
    }
}
