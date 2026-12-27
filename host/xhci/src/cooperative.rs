//! Additional queued transfers for USB Ethernet (xHCI 1.2 4.11.2/4.11.7).
//! Dedicated 64 KB aligned buffers allow bulk RX, TX, and the stick's
//! synchronous transfers to coexist. No routine here waits on hardware.
use super::*;

#[derive(Clone, Copy)]
pub(super) struct ControlPending {
    #[cfg(feature = "usb-audio")]
    doorbell_pending: bool,
    pub(super) data: Option<u64>,
    pub(super) status: u64,
    len: usize,
    got: usize,
    input: bool,
    started: u64,
}
impl<B: Bus, D: Dma, C: Clock> Xhci<'_, B, D, C> {
    /// A diagnostic EP0 failure must be fenced before its buffer/ring can
    /// be reused. These commands are polled by Player; none waits here.
    #[cfg(feature = "usb-audio")]
    pub fn audio_control_recovery(&mut self, slot: u8, stage: u8) -> super::isoch::Command {
        let target = (slot as u32) << 24 | 1 << 16;
        match stage {
            0 => self.command_start([0, 0, 0, trb::control(trb::STOP_ENDPOINT) | target]),
            1 => self.command_start([0, 0, 0, trb::control(trb::RESET_ENDPOINT) | target]),
            _ => {
                let len = self.audio_control_ring_len(slot);
                let state = &mut self.rings[slot as usize][0];
                if state.enqueue == len - 1 {
                    state.enqueue = 0;
                    state.cycle = !state.cycle;
                }
                let ring = addr(self.mem.slots[slot as usize - 1].rings[0].0.as_ptr());
                let deq = (ring + state.enqueue as u64 * 16) | state.cycle as u64;
                self.command_start([deq as u32, (deq >> 32) as u32, 0, trb::control(trb::SET_TR_DEQUEUE) | target])
            }
        }
    }
    #[cfg(feature = "usb-audio")]
    pub fn audio_control_recovered(&mut self, slot: u8) {
        // Set TR Dequeue completed: no old EP0 TD can still own DMA.
        for _ in 0..EVENT_TRBS {
            if self.ready_event(|e| e.ty == trb::TRANSFER_EVENT && e.slot() == slot && e.endpoint_id() == 1).is_none() { break; }
        }
        self.control_pending[slot as usize] = None;
    }
    pub fn control_start(&mut self, slot: u8, setup: Setup, data: &[u8]) -> Result<(), Error> {
        if slot == 0 || slot as usize > SLOTS || self.control_pending[slot as usize].is_some() {
            return Err(Error::Unsupported("control endpoint busy or invalid slot"));
        }
        let len = setup.length as usize;
        if len > DATA_BYTES || len > data.len() {
            return Err(Error::Unsupported("control buffer length"));
        }
        #[cfg(feature = "usb-audio")]
        let ring_len = self.audio_control_ring_len(slot);
        #[cfg(not(feature = "usb-audio"))]
        let ring_len = RING_TRBS;
        let input = setup.device_to_host();
        let sm = &mut self.mem.slots[slot as usize - 1];
        if !input {
            sm.data[..len].copy_from_slice(&data[..len]);
        }
        let buf = sm.data.as_mut_ptr() as usize;
        self.dma.clean(buf, DATA_BYTES);
        if input {
            self.dma.invalidate(buf, DATA_BYTES);
        }
        let ring = sm.rings[0].0.as_mut_ptr();
        let mut state = self.rings[slot as usize][0];
        let sb = setup.bytes();
        let trt = if len == 0 {
            trb::TRT_NO_DATA
        } else if input {
            trb::TRT_IN
        } else {
            trb::TRT_OUT
        };
        self.push(
            ring,
            ring_len,
            &mut state,
            [
                u32::from_le_bytes(sb[..4].try_into().unwrap()),
                u32::from_le_bytes(sb[4..].try_into().unwrap()),
                8,
                trb::control(trb::SETUP) | trb::IMMEDIATE_DATA | trt,
            ],
        );
        let dt = if len == 0 {
            None
        } else {
            Some(self.push(
                ring,
                ring_len,
                &mut state,
                [
                    buf as u32,
                    (buf as u64 >> 32) as u32,
                    len as u32,
                    trb::control(trb::DATA)
                        | trb::INTERRUPT_ON_COMPLETION
                        | trb::INTERRUPT_ON_SHORT
                        | if input { trb::DIR_IN } else { 0 },
                ],
            ))
        };
        let status = self.push(
            ring,
            ring_len,
            &mut state,
            [
                0,
                0,
                0,
                trb::control(trb::STATUS)
                    | trb::INTERRUPT_ON_COMPLETION
                    | if len == 0 || !input { trb::DIR_IN } else { 0 },
            ],
        );
        self.rings[slot as usize][0] = state;
        self.control_pending[slot as usize] = Some(ControlPending {
            #[cfg(feature = "usb-audio")]
            doorbell_pending: false,
            data: dt,
            status,
            len,
            got: len,
            input,
            started: self.clock.micros(),
        });
        #[cfg(feature = "usb-audio")]
        if self.iso.tt_guard && self.bus.read(self.rt + reg::MFINDEX) & 7 == 7 {
            let context = self.output_slot_context(slot);
            // Only 64-byte FS EP0 behind a TT is vulnerable to the
            // described late non-periodic handshake. Never spin here.
            if (context[0] >> 20) & 15 == Speed::Full as u32
                && context[2] & 255 != 0
                && self.output_endpoint_context(slot, 1)[1] >> 16 == 64
            {
                self.control_pending[slot as usize].as_mut().unwrap().doorbell_pending = true;
                return Ok(());
            }
        }
        self.doorbell(slot, 1);
        Ok(())
    }
    pub(super) fn ready_event(&mut self, matches: impl Fn(&Event) -> bool) -> Option<Event> {
        if let Some(e) = self.take_stashed(&matches) {
            return Some(e);
        }
        // Bound a pass even if a device fills the event ring continuously.
        for _ in 0..EVENT_TRBS {
            let e = self.next_event()?;
            if matches(&e) {
                return Some(e);
            }
            self.stash(e);
        }
        None
    }
    pub fn control_poll(&mut self, slot: u8, out: &mut [u8]) -> Option<Result<usize, Error>> {
        let mut p = *self.control_pending.get(slot as usize)?.as_ref()?;
        #[cfg(feature = "usb-audio")]
        if p.doorbell_pending {
            if self.bus.read(self.rt + reg::MFINDEX) & 7 == 7 { return None; }
            p.doorbell_pending = false;
            self.control_pending[slot as usize] = Some(p);
            self.doorbell(slot, 1);
        }
        if let Some(dt) = p.data {
            if let Some(e) = self.ready_event(|e| e.ty == trb::TRANSFER_EVENT && e.param == dt) {
                if !matches!(e.code(), code::SUCCESS | code::SHORT_PACKET) {
                    return Some(Err(Error::from_code(e.code())));
                }
                p.got = p.len.saturating_sub(e.residual() as usize);
                p.data = None;
                self.control_pending[slot as usize] = Some(p);
            } else {
                return (self.clock.micros() - p.started >= TRANSFER_TIMEOUT_US)
                    .then_some(Err(Error::Timeout("queued control data")));
            }
        }
        if let Some(e) = self.ready_event(|e| e.ty == trb::TRANSFER_EVENT && e.param == p.status) {
            if !matches!(e.code(), code::SUCCESS | code::SHORT_PACKET) {
                return Some(Err(Error::from_code(e.code())));
            }
            self.control_pending[slot as usize] = None;
            if p.input {
                if out.len() < p.got {
                    return Some(Err(Error::Unsupported("short control destination")));
                }
                let buf = self.mem.slots[slot as usize - 1].data.as_ptr();
                self.dma.invalidate(buf as usize, DATA_BYTES);
                for (k, b) in out[..p.got].iter_mut().enumerate() {
                    *b = unsafe { read_volatile(buf.add(k)) };
                }
            }
            Some(Ok(p.got))
        } else {
            (self.clock.micros() - p.started >= TRANSFER_TIMEOUT_US)
                .then_some(Err(Error::Timeout("queued control status")))
        }
    }
    /// One pending bulk transfer per direction for the Ethernet adapter.
    /// `data` lends only its length for IN; OUT bytes are copied before return.
    #[cfg(feature = "usb-eth")] pub fn bulk_in_start(&mut self, slot: u8, dci: u8, len: usize) -> Result<(), Error> {
        if dci & 1 == 0 {
            return Err(Error::Unsupported("not bulk IN"));
        }
        self.queued_bulk(slot, dci, &[], len)
    }
    #[cfg(feature = "usb-eth")] pub fn bulk_start(&mut self, slot: u8, dci: u8, data: &[u8]) -> Result<(), Error> {
        self.queued_bulk(slot, dci, data, data.len())
    }
    #[cfg(feature = "usb-eth")] fn queued_bulk(&mut self, slot: u8, dci: u8, data: &[u8], len: usize) -> Result<(), Error> {
        let index = self
            .ring_of(slot, dci)
            .ok_or(Error::Unsupported("bulk endpoint not configured"))?;
        if len > BULK_BYTES
            || self
                .pending
                .iter()
                .flatten()
                .any(|p| p.slot == slot && p.dci == dci)
        {
            return Err(Error::Unsupported("bulk buffer length or endpoint busy"));
        }
        let free = self
            .pending
            .iter()
            .position(Option::is_none)
            .ok_or(Error::Unsupported("pending table full"))?;
        let input = dci & 1 != 0;
        let direction = if input { 0 } else { 1 };
        if self.bulk_owner[direction].is_some() {
            return Err(Error::Unsupported("Ethernet DMA buffer busy"));
        }
        let b = &mut self.mem.eth_bulk[direction].0;
        if !input {
            b[..len].copy_from_slice(data);
        }
        let buf = b.as_mut_ptr() as usize;
        self.dma.clean(buf, len.max(1));
        if input {
            self.dma.invalidate(buf, len.max(1));
        }
        let ring = self.mem.slots[slot as usize - 1].rings[index]
            .0
            .as_mut_ptr();
        let mut state = self.rings[slot as usize][index];
        let t = self.push(
            ring,
            RING_TRBS,
            &mut state,
            [
                buf as u32,
                (buf as u64 >> 32) as u32,
                len as u32,
                trb::control(trb::NORMAL)
                    | trb::INTERRUPT_ON_COMPLETION
                    | if input { trb::INTERRUPT_ON_SHORT } else { 0 },
            ],
        );
        self.rings[slot as usize][index] = state;
        self.pending[free] = Some(PendingIn {
            slot,
            dci,
            trb: t,
            len,
        });
        self.bulk_owner[direction] = Some((slot, dci));
        self.doorbell(slot, dci);
        Ok(())
    }
    #[cfg(feature = "usb-eth")] pub fn bulk_poll(&mut self, slot: u8, dci: u8, out: &mut [u8]) -> Option<Result<usize, Error>> {
        let at = self
            .pending
            .iter()
            .position(|p| p.is_some_and(|p| p.slot == slot && p.dci == dci))?;
        let p = self.pending[at]?;
        let e = self.ready_event(|e| e.ty == trb::TRANSFER_EVENT && e.param == p.trb)?;
        self.pending[at] = None;
        self.bulk_owner[if dci & 1 != 0 { 0 } else { 1 }] = None;
        if !matches!(e.code(), code::SUCCESS | code::SHORT_PACKET) {
            return Some(Err(Error::from_code(e.code())));
        }
        let n = p.len.saturating_sub(e.residual() as usize);
        if dci & 1 != 0 {
            if n > out.len() {
                return Some(Err(Error::Unsupported("short bulk destination")));
            }
            let buf = self.mem.eth_bulk[0].0.as_ptr();
            self.dma.invalidate(buf as usize, n.max(1));
            for (k, b) in out[..n].iter_mut().enumerate() {
                *b = unsafe { read_volatile(buf.add(k)) };
            }
        }
        Some(Ok(n))
    }
}

impl<B: Bus, D: Dma, C: Clock> Xhci<'_, B, D, C> {
    pub fn hub_depth(&mut self, slot: u8) -> u32 {
        let route = self.output_slot_context(slot)[0] & 0xfffff;
        (32 - route.leading_zeros()).div_ceil(4)
    }
    pub fn child_route(&mut self, parent: Option<(u8, u8)>) -> Result<u32, Error> {
        let Some((slot, port)) = parent else {
            return Ok(0);
        };
        let route = self.output_slot_context(slot)[0] & 0xfffff;
        let shift = (32 - route.leading_zeros()).div_ceil(4) * 4;
        if shift >= 20 {
            return Err(Error::Unsupported("USB hub depth exceeds route string"));
        }
        Ok(route | (port.min(15) as u32) << shift)
    }
    pub fn tt_parent(&mut self, parent: Option<(u8, u8)>, speed: Speed) -> Option<(u8, u8)> {
        if !matches!(speed, Speed::Full | Speed::Low) {
            return None;
        }
        let (slot, port) = parent?;
        let context = self.output_slot_context(slot);
        if (context[0] >> 20) & 15 == Speed::High as u32 {
            Some((slot, port))
        } else {
            let tt = context[2];
            (tt & 255 != 0).then_some((tt as u8, (tt >> 8) as u8))
        }
    }
}

impl<B: Bus, D: Dma, C: Clock> Xhci<'_, B, D, C> {
    /// Disable Slot may race transfer events. Discard them *after* its
    /// completion, before a reused ring can have the same TRB addresses.
    pub(super) fn discard_slot_events(&mut self, slot: u8) {
        for entry in &mut self.stash {
            if entry.is_some_and(|e| e.ty == trb::TRANSFER_EVENT && e.slot() == slot) {
                *entry = None;
            }
        }
    }
}
