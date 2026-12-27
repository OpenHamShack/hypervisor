//! USB hubs: power the ports, watch them, reset a port when something
//! arrives and report its speed, so the host can enumerate it.
//!
//! After the sibling kernel's kernel/src/usb (mod.rs `hub`, `attach`, and
//! hubport.rs's per-port back-off; same owner), polled by GET_PORT_STATUS
//! every quarter second rather than through the hub's status-change
//! endpoint, which needs an interrupt poll of its own for no gain at this
//! rate. Board 1 has no hub today (the adapter is on the root port); a
//! mouse or touchscreen beside it will need one, which is why this is here.
//!
//! Each port enumerates on its own: one that fails costs only itself, and
//! is tried again after a back-off, as the sibling kernel learnt to do after a hub
//! full of devices brought the whole bus down with one bad port.

use crate::{Bus, Endpoint, Error, Speed, time};

/// Ports used on one hub (real hub chips have up to 7; bigger hubs are
/// hubs inside hubs).
const MAX_PORTS: usize = 15;
/// Status reads in a row that fail before the hub is called gone.
const GONE_AFTER: u32 = 4;

#[derive(Clone, Copy, Debug)]
pub struct Hub {
    pub ep0: Endpoint,
    pub depth: u8,
    ports: u8,
    /// The child address on each port (0: none).
    child: [u8; MAX_PORTS],
    /// Failed enumerations on each port, for its back-off, and when it
    /// may be tried again.
    failures: [u8; MAX_PORTS],
    retry_at: [u64; MAX_PORTS],
    misses: u32,
}

/// What a poll found: at most one port's change, so one slow device
/// delays only itself and the next poll sees the rest.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    Nothing,
    /// Port `port` has been reset with a device of `speed` on it, now at
    /// address 0, ready to enumerate.
    Attached { port: u8, speed: Speed },
    /// The device at `child` on `port` has gone.
    Detached { port: u8, child: u8 },
    /// The hub itself stopped answering.
    Gone,
}

const PORT_CONNECTION: u16 = 0;
const PORT_RESET: u16 = 4;
const PORT_POWER: u16 = 8;
const C_PORT_CONNECTION: u16 = 16;
const C_PORT_ENABLE: u16 = 17;
const C_PORT_RESET: u16 = 20;

impl Hub {
    /// A hub has been configured: read its descriptor and power its ports.
    pub fn start(bus: &mut Bus, ep0: Endpoint, depth: u8) -> Result<Hub, Error> {
        let mut hd = [0u8; 9];
        if bus.control(&ep0, 0xA0, 6, 0x29 << 8, 0, &mut hd)? < 7 {
            return Err(Error::Transaction);
        }
        let ports = hd[2].min(MAX_PORTS as u8);
        for p in 1..=ports {
            // A hub that gangs its ports' power may refuse this per port;
            // the port's status says what happened.
            let _ = bus.control(&ep0, 0x23, 3, PORT_POWER, p as u16, &mut []);
        }
        // bPwrOn2PwrGood is in 2 ms units; and a settle on top.
        time::delay_us((hd[5] as u64 * 2_000).max(20_000) + 100_000);
        Ok(Hub { ep0, depth, ports, child: [0; MAX_PORTS], failures: [0; MAX_PORTS], retry_at: [0; MAX_PORTS], misses: 0 })
    }

    fn status(&self, bus: &mut Bus, port: u8) -> Result<(u16, u16), Error> {
        let mut st = [0u8; 4];
        if bus.control(&self.ep0, 0xA3, 0, 0, port as u16, &mut st)? != 4 {
            return Err(Error::Transaction);
        }
        Ok((u16::from_le_bytes([st[0], st[1]]), u16::from_le_bytes([st[2], st[3]])))
    }

    fn clear(&self, bus: &mut Bus, port: u8, feature: u16) {
        let _ = bus.control(&self.ep0, 0x23, 1, feature, port as u16, &mut []);
    }

    pub fn poll(&mut self, bus: &mut Bus) -> Event {
        let now = time::micros();
        for p in 1..=self.ports {
            let i = p as usize - 1;
            let (status, change) = match self.status(bus, p) {
                Ok(s) => {
                    self.misses = 0;
                    s
                }
                Err(_) => {
                    self.misses += 1;
                    return if self.misses >= GONE_AFTER { Event::Gone } else { Event::Nothing };
                }
            };
            if change & (1 << PORT_CONNECTION) != 0 {
                self.clear(bus, p, C_PORT_CONNECTION);
            }
            let connected = status & (1 << PORT_CONNECTION) != 0;
            if self.child[i] != 0 && (!connected || change & (1 << PORT_CONNECTION) != 0) {
                let child = core::mem::replace(&mut self.child[i], 0);
                return Event::Detached { port: p, child };
            }
            if connected && self.child[i] == 0 && now >= self.retry_at[i] {
                return match self.reset(bus, p) {
                    Ok(speed) => Event::Attached { port: p, speed },
                    Err(_) => {
                        self.failed(p);
                        Event::Nothing
                    }
                };
            }
            if !connected {
                self.failures[i] = 0;
                self.retry_at[i] = 0;
            }
        }
        Event::Nothing
    }

    /// Reset a port and wait for it to come up enabled; the device's speed.
    fn reset(&self, bus: &mut Bus, p: u8) -> Result<Speed, Error> {
        bus.control(&self.ep0, 0x23, 3, PORT_RESET, p as u16, &mut [])?;
        let mut st = (0, 0);
        for _ in 0..50 {
            time::delay_us(10_000);
            st = self.status(bus, p)?;
            if st.1 & (1 << (C_PORT_RESET - 16)) != 0 {
                break;
            }
        }
        for f in [C_PORT_CONNECTION, C_PORT_ENABLE, C_PORT_RESET] {
            self.clear(bus, p, f);
        }
        if st.0 & 2 == 0 {
            return Err(Error::NoDevice);
        }
        time::delay_us(20_000);
        Ok(if st.0 & (1 << 9) != 0 {
            Speed::Low
        } else if st.0 & (1 << 10) != 0 {
            Speed::High
        } else {
            Speed::Full
        })
    }

    /// The device on `port` enumerated as `addr`.
    pub fn adopt(&mut self, port: u8, addr: u8) {
        let i = port as usize - 1;
        self.child[i] = addr;
        self.failures[i] = 0;
    }

    /// The device on `port` did not enumerate: back off, half a second
    /// doubling to half a minute.
    pub fn failed(&mut self, port: u8) {
        let i = port as usize - 1;
        let n = self.failures[i].min(6);
        self.failures[i] = self.failures[i].saturating_add(1);
        self.retry_at[i] = time::micros() + (500_000u64 << n).min(30_000_000);
    }

    /// `addr` has been forgotten: if it was a child here, its port is free.
    pub fn orphan(&mut self, addr: u8) {
        for c in self.child.iter_mut() {
            if *c == addr {
                *c = 0;
            }
        }
    }
}
