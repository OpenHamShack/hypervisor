//! RX-only USB function, independent of a board and of the guest firmware.
#![no_std]
pub mod descriptors;
mod device;
pub mod dwc2;
pub use device::{Controller, Device, Event, Setup};

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use hv_core::{
    bytering::ByteRing,
    pcm::{PcmSink, Ring},
};

/// Single guest producer/consumer and single USB producer/consumer.
/// Keep the owning cores fixed for the lifetime of this object.
pub struct Bridge {
    pub to_guest: ByteRing<1024>,
    pub from_guest: ByteRing<1024>,
    pub audio: Ring<4096>,
    session: AtomicU32,
    start: AtomicU32,
    capture: AtomicBool,
}
impl Default for Bridge {
    fn default() -> Self {
        Self::new()
    }
}
impl Bridge {
    pub const fn new() -> Self {
        Self {
            to_guest: ByteRing::new(),
            from_guest: ByteRing::new(),
            audio: Ring::new(),
            session: AtomicU32::new(0),
            start: AtomicU32::new(0),
            capture: AtomicBool::new(false),
        }
    }
    pub fn active(&self) -> bool {
        self.session.load(Ordering::Acquire) & 1 != 0
    }
    /// Guest side. A new session drops old ingress, never a producer's index.
    pub fn change(&self, seen: &mut u32) -> bool {
        let now = self.session.load(Ordering::Acquire);
        if now == *seen {
            return false;
        }
        self.to_guest.skip_to(self.start.load(Ordering::Relaxed));
        *seen = now;
        true
    }
    fn connection(&self, active: bool) {
        self.capture.store(false, Ordering::Release);
        self.audio.skip(self.audio.len());
        self.from_guest.clear();
        self.start.store(self.to_guest.mark(), Ordering::Relaxed);
        let n = self.session.load(Ordering::Relaxed);
        // Always change generation, including an unconfigured reset.
        self.session
            .store((n.wrapping_add(2) & !1) | active as u32, Ordering::Release);
    }
    fn capture(&self, on: bool) {
        self.capture.store(false, Ordering::Release);
        self.audio.skip(self.audio.len());
        self.capture.store(on, Ordering::Release);
    }
}
impl PcmSink for Bridge {
    fn push(&self, pcm: &[i16]) -> usize {
        if self.capture.load(Ordering::Acquire) {
            self.audio.push(pcm)
        } else {
            pcm.len()
        }
    }
}

/// A bounded CI-V ingress parser. No transmit commands, opaque passthrough,
/// memory writes, cloning, break or modem-control signals reach the guest.
/// Public CI-V commands: 03/04 read frequency/mode, 05/06 tune frequency/mode,
/// 19 00 read transceiver ID. All other frames are silently discarded.
struct RxCiv {
    frame: [u8; 64],
    len: usize,
    overflow: bool,
}
impl RxCiv {
    const fn new() -> Self {
        Self {
            frame: [0; 64],
            len: 0,
            overflow: false,
        }
    }
    fn feed(&mut self, bytes: &[u8], address: u8, out: &ByteRing<1024>) {
        for &b in bytes {
            if self.len < self.frame.len() && !self.overflow {
                self.frame[self.len] = b;
                self.len += 1;
            } else {
                self.overflow = true;
            }
            if b == 0xfd {
                let f = &self.frame[..self.len];
                if !self.overflow && safe_civ(f, address) && out.free() >= f.len() {
                    out.push(f);
                }
                self.len = 0;
                self.overflow = false;
            }
        }
    }
}
fn safe_civ(f: &[u8], address: u8) -> bool {
    tx_guard::civ(f, address)
}

#[cfg(test)]
extern crate std;
#[cfg(test)]
mod tests;
