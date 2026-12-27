//! Queued isochronous TDs and commands. xHCI 1.2 §§4.11.2.5,
//! 4.14.2, 6.2.3, 6.4.1.3. FreeBSD xhci.c (BSD-2-Clause) was a
//! reference; see LICENSES/USB-audio-BSD-2-Clause.txt. No waiting here.
use super::*;
use crate::audio::Options;

pub const ISO_BYTES: usize = 1024;
pub const ISO_DEPTH: usize = RING_TRBS - 1;
const PIPES: usize = 2; // speaker OUT and, if advertised, clock feedback IN

#[repr(C, align(1024))]
pub struct IsoMemory(pub [[[u8; ISO_BYTES]; ISO_DEPTH]; PIPES]);

#[derive(Clone, Copy)]
struct Td {
    address: u64,
    len: usize,
    since: u64,
    cycle: bool,
    frame: u16,
}
/// Signed, modulo-2048 completion frame minus TD Frame ID. Poll latency
/// is included: these are observations at event consumption, not bus timestamps.
#[cfg(feature = "usb-audio-diag")]
#[derive(Clone, Copy, Debug, Default)]
pub struct Diagnostics {
    pub completions: u32,
    pub asap: u32,
    /// <-1, -1, 0, 1, 2..7, 8..31, >=32 frames.
    pub frames: [u32; 7],
}
#[cfg(feature = "usb-audio-diag")]
impl Diagnostics {
    pub fn record(&mut self, now: u16, frame: u16) {
        let delta = ((now.wrapping_sub(frame).wrapping_add(1024) & 2047) as i16) - 1024;
        let bucket = match delta {
            ..=-2 => 0,
            -1 => 1,
            0 => 2,
            1 => 3,
            2..=7 => 4,
            8..=31 => 5,
            _ => 6,
        };
        self.completions = self.completions.wrapping_add(1);
        self.frames[bucket] = self.frames[bucket].wrapping_add(1);
    }
}
#[derive(Clone, Copy)]
struct Pipe {
    slot: u8,
    dci: u8,
    ring: usize,
    mps: u16,
    period: u16,
    next: u16,
    scheduled: bool,
    ring_len: usize,
    link_cycle: bool,
    options: Options,
    pending: [Option<Td>; ISO_DEPTH],
    #[cfg(feature = "usb-audio-diag")]
    diagnostics: Diagnostics,
}
impl Pipe {
    const EMPTY: Self = Self {
        slot: 0,
        dci: 0,
        ring: 0,
        mps: 0,
        period: 1,
        next: 0,
        scheduled: false,
        ring_len: RING_TRBS,
        link_cycle: true,
        options: Options::DEFAULT,
        pending: [None; ISO_DEPTH],
        #[cfg(feature = "usb-audio-diag")]
        diagnostics: Diagnostics {
            completions: 0,
            asap: 0,
            frames: [0; 7],
        },
    };
}
#[derive(Clone, Copy)]
pub(super) struct IsoState {
    pipes: [Pipe; PIPES],
    controls: [Options; SLOTS + 1],
    pub(super) tt_guard: bool,
}
impl IsoState {
    pub(super) const fn new() -> Self {
        Self {
            pipes: [Pipe::EMPTY; PIPES],
            controls: [Options::DEFAULT; SLOTS + 1],
            tt_guard: false,
        }
    }
    pub(super) fn endpoints(&self) -> [(u8, u8); PIPES] {
        core::array::from_fn(|i| (self.pipes[i].slot, self.pipes[i].dci))
    }
}

/// A command's ticket. Other endpoints and commands keep progressing
/// between start and poll. At most one outstanding ticket per caller.
#[derive(Clone, Copy, Debug)]
pub struct Command {
    address: u64,
    since: u64,
}

impl<B: Bus, D: Dma, C: Clock> Xhci<'_, B, D, C> {
    pub fn port_power_begin(&mut self, port: u8) {
        self.port_write(port, reg::PORT_POWER);
    }
    pub fn port_reset_begin(&mut self, port: u8) {
        self.port_write(port, reg::PORT_RESET);
    }
    pub fn port_reset_poll(&mut self, port: u8) -> Option<Result<Speed, Error>> {
        let sc = self.port_status(port);
        if sc & reg::PORT_CONNECTED == 0 {
            return Some(Err(Error::NoDevice));
        }
        if sc & reg::PORT_RESET != 0 || sc & (reg::PORT_RESET_CHANGE | reg::PORT_ENABLED) == 0 {
            return None;
        }
        self.port_ack(port);
        Some(if sc & reg::PORT_ENABLED == 0 {
            Err(Error::NoDevice)
        } else {
            Speed::from_id((sc >> reg::PORT_SPEED_SHIFT) & 15)
                .ok_or(Error::Unsupported("port speed"))
        })
    }
    pub fn command_start(&mut self, words: [u32; 4]) -> Command {
        let ring = self.mem.cmd.as_mut_ptr();
        let mut state = self.cmd;
        let address = self.push(ring, CMD_TRBS, &mut state, words);
        self.cmd = state;
        let ticket = Command {
            address,
            since: self.clock.micros(),
        };
        self.doorbell(0, 0);
        ticket
    }
    pub fn command_poll(&mut self, c: Command) -> Option<Result<Event, Error>> {
        if let Some(e) =
            self.ready_event(|e| e.ty == trb::COMMAND_COMPLETION && e.param == c.address)
        {
            Some(if e.code() == code::SUCCESS {
                Ok(e)
            } else {
                Err(Error::from_code(e.code()))
            })
        } else {
            (self.clock.micros().wrapping_sub(c.since) >= COMMAND_TIMEOUT_US)
                .then_some(Err(Error::Timeout("queued command")))
        }
    }
    pub fn enable_slot_start(&mut self) -> Command {
        self.command_start([0, 0, 0, trb::control(trb::ENABLE_SLOT)])
    }
    pub fn enable_slot_finish(&mut self, e: Event) -> Result<u8, Error> {
        let slot = e.slot();
        if slot == 0 || slot as usize > SLOTS {
            return Err(Error::Unsupported("slot outside memory"));
        }
        self.forget_slot(slot);
        self.rings[slot as usize] = [RingState::fresh(); 1 + INT_EPS];
        Ok(slot)
    }
    pub fn disable_slot_start(&mut self, slot: u8) -> Command {
        self.command_start([
            0,
            0,
            0,
            trb::control(trb::DISABLE_SLOT) | (slot as u32) << 24,
        ])
    }
    /// Call only after Disable Slot completed: DMA buffers remain owned
    /// by the controller until then, even after physical disconnection.
    pub fn forget_slot(&mut self, slot: u8) {
        if slot == 0 || slot as usize > SLOTS {
            return;
        }
        self.iso.controls[slot as usize] = Options::DEFAULT;
        for p in &mut self.iso.pipes {
            if p.slot == slot {
                *p = Pipe::EMPTY;
            }
        }
        self.pending
            .iter_mut()
            .filter(|p| p.is_some_and(|p| p.slot == slot))
            .for_each(|p| *p = None);
        self.control_pending[slot as usize] = None;
        #[cfg(feature = "usb-eth")]
        for owner in &mut self.bulk_owner {
            if owner.is_some_and(|(s, _)| s == slot) {
                *owner = None;
            }
        }
        self.endpoints[slot as usize] = [0; INT_EPS];
        self.discard_slot_events(slot);
        for entry in &mut self.stash {
            if entry.is_some_and(|e| e.ty == trb::COMMAND_COMPLETION && e.slot() == slot) {
                *entry = None;
            }
        }
        self.mem.dcbaa[slot as usize] = 0;
        self.dma
            .clean(self.mem.dcbaa.as_ptr() as usize + slot as usize * 8, 8);
    }

    /// Prepare Address Device without its synchronous wait. The input
    /// context belongs to this command until its ticket completes.
    pub fn address_start(&mut self, slot: u8, d: DeviceSetup) -> Command {
        let cw = self.ctx_words();
        let sm = &mut self.mem.slots[slot as usize - 1];
        sm.input.fill(0);
        sm.output.fill(0);
        sm.rings[0] = Ring([Trb::default(); RING_TRBS]);
        sm.input[1] = 3;
        sm.input[cw] = d.route | (d.speed as u32) << 20 | 1 << 27;
        sm.input[cw + 1] = (d.root_port as u32) << 16;
        if let Some((hub, port)) = d.parent {
            sm.input[cw + 2] = hub as u32 | (port as u32) << 8;
        }
        let at = 2 * cw;
        let ring = addr(sm.rings[0].0.as_ptr());
        sm.input[at + 1] = 3 << 1 | ep_type::CONTROL << 3 | (d.mps0 as u32) << 16;
        sm.input[at + 2] = ring as u32 | 1;
        sm.input[at + 3] = (ring >> 32) as u32;
        sm.input[at + 4] = 8;
        let input = addr(sm.input.as_ptr());
        self.mem.dcbaa[slot as usize] = addr(sm.output.as_ptr());
        self.dma.clean(
            sm as *const SlotMemory as usize,
            core::mem::size_of::<SlotMemory>(),
        );
        self.dma
            .clean(self.mem.dcbaa.as_ptr() as usize + slot as usize * 8, 8);
        self.command_start([
            input as u32,
            (input >> 32) as u32,
            0,
            trb::control(trb::ADDRESS_DEVICE) | (slot as u32) << 24,
        ])
    }
    pub fn mps0_start(&mut self, slot: u8, mps: u16) -> Command {
        let cw = self.ctx_words();
        let ep = self.output_endpoint_context(slot, 1);
        let sm = &mut self.mem.slots[slot as usize - 1];
        sm.input.fill(0);
        sm.input[1] = 2;
        sm.input[2 * cw..2 * cw + 8].copy_from_slice(&ep);
        sm.input[2 * cw] = 0;
        sm.input[2 * cw + 1] = (ep[1] & 0xffff) | (mps as u32) << 16;
        let input = addr(sm.input.as_ptr());
        self.dma
            .clean(input as usize, core::mem::size_of_val(&sm.input));
        self.command_start([
            input as u32,
            (input >> 32) as u32,
            0,
            trb::control(trb::EVALUATE_CONTEXT) | (slot as u32) << 24,
        ])
    }
    pub fn device_address(&mut self, slot: u8) -> u8 {
        self.output_slot_context(slot)[3] as u8
    }

    pub fn hub_start(&mut self, slot: u8, h: HubSetup) -> Command {
        let cw = self.ctx_words();
        let context = self.output_slot_context(slot);
        let sm = &mut self.mem.slots[slot as usize - 1];
        sm.input.fill(0);
        sm.input[1] = 1;
        sm.input[cw..cw + 8].copy_from_slice(&context);
        sm.input[cw + 3] = 0;
        sm.input[cw] |= 1 << 26 | (h.multi_tt as u32) << 25;
        sm.input[cw + 1] = (context[1] & 0x00ff_ffff) | (h.ports as u32) << 24;
        sm.input[cw + 2] = (context[2] & !(3 << 16)) | (h.tt_think_time as u32) << 16;
        let input = addr(sm.input.as_ptr());
        self.dma
            .clean(input as usize, core::mem::size_of_val(&sm.input));
        self.command_start([
            input as u32,
            (input >> 32) as u32,
            0,
            trb::control(trb::CONFIGURE_ENDPOINT) | (slot as u32) << 24,
        ])
    }

    /// Called after discovery's EP0 descriptor TDs, before player setup.
    /// EP0 is idle and has not reached the shortened segment's tail yet.
    pub fn audio_prepare(&mut self, slot: u8, options: Options) -> Result<(), Error> {
        if slot == 0 || slot as usize > SLOTS || !options.valid() {
            return Err(Error::Unsupported("audio options or slot"));
        }
        if options.cache_guard && self.rings[slot as usize][0].enqueue >= RING_TRBS - 5 {
            return Err(Error::Unsupported("audio EP0 past guard boundary"));
        }
        self.iso.controls[slot as usize] = options;
        Ok(())
    }
    pub fn audio_tt_guard(&mut self, on: bool) {
        self.iso.tt_guard = on;
    }
    pub(super) fn audio_control_ring_len(&self, slot: u8) -> usize {
        if self.iso.controls[slot as usize].cache_guard {
            RING_TRBS - 4
        } else {
            RING_TRBS
        }
    }
    fn isoch_link(&self, slot: u8, ri: usize, len: usize, cycle: bool) {
        let ring = self.mem.slots[slot as usize - 1].rings[ri].0.as_ptr() as *mut Trb;
        let base = addr(ring);
        self.write_trb(
            unsafe { ring.add(len - 1) },
            [
                base as u32,
                (base >> 32) as u32,
                0,
                trb::control(trb::LINK) | trb::TOGGLE_CYCLE | cycle as u32,
            ],
        );
    }
    /// One USB2 packet per service interval; full-speed bInterval uses
    /// exponents for isochronous endpoints, unlike interrupt endpoints.
    /// The speaker uses pipe 0; pipe 1 is exclusively clock feedback.
    pub fn isoch_configure_start(
        &mut self,
        pipe: usize,
        slot: u8,
        ep: EndpointSetup,
    ) -> Result<Command, Error> {
        if pipe >= PIPES
            || slot == 0
            || slot as usize > SLOTS
            || ep.number == 0
            || ep.number > 15
            || !(3..=6).contains(&ep.interval)
            || ep.mps == 0
            || ep.mps as usize > ISO_BYTES
            || self.iso.pipes[pipe].slot != 0
        {
            return Err(Error::Unsupported("isochronous endpoint or pipe"));
        }
        let dci = ep.number * 2 + ep.input as u8;
        let ri = self.endpoints[slot as usize]
            .iter()
            .position(|&d| d == 0)
            .ok_or(Error::Unsupported("no transfer ring"))?
            + 1;
        let cw = self.ctx_words();
        let context = self.output_slot_context(slot);
        let sm = &mut self.mem.slots[slot as usize - 1];
        sm.input.fill(0);
        sm.input[1] = 1 | 1 << dci;
        sm.input[cw..cw + 8].copy_from_slice(&context);
        sm.input[cw + 3] = 0;
        sm.input[cw] =
            (context[0] & !(31 << 27)) | (((context[0] >> 27) & 31).max(dci as u32) << 27);
        sm.rings[ri] = Ring([Trb::default(); RING_TRBS]);
        let ring = addr(sm.rings[ri].0.as_ptr());
        let at = (dci as usize + 1) * cw;
        sm.input[at] = (ep.interval as u32) << 16;
        // Isoch has CErr=0, MaxBurst=0, Mult=0. Max ESIT Payload is
        // the endpoint's maximum packet, not today's fractional packet.
        sm.input[at + 1] = (if ep.input { 5 } else { 1 }) << 3 | (ep.mps as u32) << 16;
        sm.input[at + 2] = ring as u32 | 1;
        sm.input[at + 3] = (ring >> 32) as u32;
        sm.input[at + 4] = ep.mps as u32 | (ep.mps as u32) << 16;
        let input = addr(sm.input.as_ptr());
        self.dma
            .clean(input as usize, core::mem::size_of_val(&sm.input));
        self.dma.clean(ring as usize, RING_TRBS * 16);
        self.rings[slot as usize][ri] = RingState::fresh();
        self.endpoints[slot as usize][ri - 1] = dci;
        let options = self.iso.controls[slot as usize];
        let ring_len = if options.cache_guard {
            RING_TRBS - 4
        } else {
            RING_TRBS
        };
        if options.link_prewrite {
            self.isoch_link(slot, ri, ring_len, true);
        }
        self.iso.pipes[pipe] = Pipe {
            options,
            ring_len,
            slot,
            dci,
            ring: ri,
            mps: ep.mps,
            period: 1 << (ep.interval - 3),
            ..Pipe::EMPTY
        };
        Ok(self.command_start([
            input as u32,
            (input >> 32) as u32,
            0,
            trb::control(trb::CONFIGURE_ENDPOINT) | (slot as u32) << 24,
        ]))
    }

    pub fn isoch_pending(&self, pipe: usize) -> usize {
        self.iso.pipes[pipe].pending.iter().flatten().count()
    }
    /// Count future service frames still owned by the controller. Events
    /// may be polled late, so expired TDs are not queued audio time.
    pub fn isoch_queued_frames(&self, pipe: usize) -> usize {
        let now = self.frame_number();
        self.iso.pipes[pipe]
            .pending
            .iter()
            .flatten()
            .filter(|td| {
                let delta = td.frame.wrapping_sub(now) & 2047;
                delta != 0 && delta < 1024
            })
            .count()
    }
    fn isoch_lead(&self) -> u16 {
        let ist = self.bus.read(self.base + reg::HCSPARAMS2) & 15;
        (if ist & 8 != 0 {
            ist & 7
        } else {
            (ist & 7).div_ceil(8)
        }) as u16
            + 2
    }
    fn isoch_frame(&self, pipe: usize, now: u16, lead: u16) -> u16 {
        let p = &self.iso.pipes[pipe];
        let delta = p.next.wrapping_sub(now) & 2047;
        if !p.scheduled || delta < lead || delta > 1024 {
            now.wrapping_add(lead).wrapping_add(p.period - 1) & !(p.period - 1) & 2047
        } else {
            p.next
        }
    }
    /// Bound the *time* queued, independently of completion count. A burst
    /// of early completions must not advance PCM or reuse future Frame IDs.
    /// Keep the cursor even when every TD has completed; only a genuinely
    /// late poll rebases it beyond IST. `depth` counts service intervals.
    pub fn isoch_queue_ready(&self, pipe: usize, depth: usize) -> bool {
        if !self.isoch_has_room(pipe) || self.isoch_pending(pipe) >= depth {
            return false;
        }
        let now = self.frame_number();
        let lead = self.isoch_lead();
        let frame = self.isoch_frame(pipe, now, lead);
        (frame.wrapping_sub(now) & 2047) < lead + depth as u16 * self.iso.pipes[pipe].period
    }
    #[cfg(feature = "usb-audio-diag")]
    pub fn isoch_diagnostics(&self, pipe: usize) -> Diagnostics {
        self.iso.pipes[pipe].diagnostics
    }
    /// Read the controller-owned output context, invalidating DMA first.
    #[cfg(feature = "usb-audio-diag")]
    pub fn isoch_endpoint_state(&mut self, pipe: usize) -> u8 {
        let p = self.iso.pipes[pipe];
        (self.output_endpoint_context(p.slot, p.dci)[0] & 7) as u8
    }
    pub fn isoch_has_room(&self, pipe: usize) -> bool {
        let p = &self.iso.pipes[pipe];
        let enqueue = self.rings[p.slot as usize][p.ring].enqueue;
        let i = if enqueue == p.ring_len - 1 {
            0
        } else {
            enqueue
        };
        p.slot != 0
            && p.pending[i].is_none()
            && (!p.options.link_prewrite
                || self.isoch_pending(pipe) < if p.options.cache_guard { 20 } else { 24 })
    }
    /// Copy before publishing. Every TD has its own 1 KB DMA buffer,
    /// aligned so neither cache lines nor 64 KB boundaries are shared.
    /// Explicit Frame IDs include IST and two frames of scheduling slack.
    pub fn isoch_start(
        &mut self,
        pipe: usize,
        data: &[u8],
        input_len: usize,
    ) -> Result<u16, Error> {
        self.isoch_start_observed(pipe, data, input_len, None)
    }
    pub fn isoch_start_observed(
        &mut self, pipe: usize, data: &[u8], input_len: usize,
        tap: Option<&crate::audio_tap::PacketTap>,
    ) -> Result<u16, Error> {
        if pipe >= PIPES || !self.isoch_has_room(pipe) {
            return Err(Error::Unsupported("isochronous ring full"));
        }
        let p = self.iso.pipes[pipe];
        let input = p.dci & 1 != 0;
        let len = if input { input_len } else { data.len() };
        if len > p.mps as usize {
            return Err(Error::Unsupported("isochronous packet size"));
        }
        let now = self.frame_number();
        let frame = self.isoch_frame(pipe, now, self.isoch_lead());
        let mut rs = self.rings[p.slot as usize][p.ring];
        let i = if rs.enqueue == p.ring_len - 1 {
            0
        } else {
            rs.enqueue
        };
        let b = &mut self.mem.isoch.0[pipe][i];
        if !input {
            b[..len].copy_from_slice(data);
        }
        let buf = b.as_mut_ptr() as usize;
        self.dma.clean(buf, ISO_BYTES);
        if input {
            self.dma.invalidate(buf, ISO_BYTES);
        }
        if !input {
            if let Some(tap) = tap.filter(|tap| tap.pending()) {
                // Force the CPU read back to RAM, then snapshot this exact
                // allocation before its TRB/doorbell hands ownership to DMA.
                self.dma.invalidate(buf, ISO_BYTES);
                tap.record(&b[..len], frame, p.slot, p.dci);
            }
        }
        let ring = self.mem.slots[p.slot as usize - 1].rings[p.ring]
            .0
            .as_mut_ptr();
        if p.options.link_prewrite && rs.enqueue == p.ring_len - 1 {
            // The link was published before any TD approached the tail.
            rs.enqueue = 0;
            rs.cycle = !rs.cycle;
        }
        let t = self.push(
            ring,
            p.ring_len,
            &mut rs,
            [
                buf as u32,
                (buf as u64 >> 32) as u32,
                len as u32,
                trb::control(trb::ISOCH)
                    | trb::INTERRUPT_ON_COMPLETION
                    | if input { trb::INTERRUPT_ON_SHORT } else { 0 }
                    | (frame as u32) << 20,
            ],
        );
        self.rings[p.slot as usize][p.ring] = rs;
        self.iso.pipes[pipe].pending[i] = Some(Td {
            address: t,
            len,
            since: self.clock.micros(),
            cycle: rs.cycle,
            frame,
        });
        self.iso.pipes[pipe].next = frame.wrapping_add(p.period) & 2047;
        self.iso.pipes[pipe].scheduled = true;
        self.doorbell(p.slot, p.dci);
        Ok(frame)
    }
    /// Ring Underrun (14) has no TD pointer and does not halt an isoch
    /// endpoint. Missed Service (23) retires its TD. Both are recoverable
    /// by posting future frames; neither needs Reset Endpoint.
    pub fn isoch_poll(&mut self, pipe: usize, out: &mut [u8]) -> Option<Result<usize, Error>> {
        let p = self.iso.pipes[pipe];
        if p.slot == 0 {
            return None;
        }
        let e = self.ready_event(|e| {
            e.ty == trb::TRANSFER_EVENT && e.slot() == p.slot && e.endpoint_id() == p.dci
        });
        let Some(e) = e else {
            let now = self.clock.micros();
            return p
                .pending
                .iter()
                .flatten()
                .any(|t| now.wrapping_sub(t.since) > 1_000_000)
                .then_some(Err(Error::Timeout("isochronous completion")));
        };
        if e.code() == 14 || e.code() == 15 {
            return Some(Err(Error::Code(e.code())));
        }
        let Some(i) = p
            .pending
            .iter()
            .position(|t| t.is_some_and(|t| t.address == e.param))
        else {
            return Some(Err(Error::Unsupported("unexpected isochronous completion")));
        };
        let td = self.iso.pipes[pipe].pending[i].take().unwrap();
        if p.options.link_prewrite && td.cycle != p.link_cycle {
            // A completion in the new lap proves the old link was consumed.
            // Queue depth leaves at least seven slots before this lap's link.
            self.isoch_link(p.slot, p.ring, p.ring_len, td.cycle);
            self.iso.pipes[pipe].link_cycle = td.cycle;
        }
        #[cfg(feature = "usb-audio-diag")]
        {
            let now = self.frame_number();
            self.iso.pipes[pipe].diagnostics.record(now, td.frame);
        }
        if !matches!(e.code(), code::SUCCESS | code::SHORT_PACKET) {
            return Some(Err(Error::from_code(e.code())));
        }
        let n = td.len.saturating_sub(e.residual() as usize);
        if p.dci & 1 != 0 {
            if out.len() < n {
                return Some(Err(Error::Unsupported("feedback destination")));
            }
            let b = &self.mem.isoch.0[pipe][i];
            self.dma.invalidate(b.as_ptr() as usize, ISO_BYTES);
            for k in 0..n {
                out[k] = unsafe { read_volatile(&b[k]) };
            }
        }
        Some(Ok(n))
    }
}
