//! SDPCM framing and BCDC control. A single owner serialises control
//! requests; receive pumping continues while an ioctl waits, so credits,
//! link events and Ethernet frames cannot deadlock the response.
use crate::{Result, chip::Chip, sdio::Host};
use alloc::{collections::VecDeque, vec, vec::Vec};
pub const MAX_FRAME: usize = 8192;
/// The most of an ioctl request (header and data) sent to the firmware.
pub const MAX_REQUEST: usize = 1518;
pub fn le16(b: &[u8], at: usize) -> Result<u16> {
    Ok(u16::from_le_bytes(
        b.get(at..at + 2)
            .ok_or("wifi: short u16")?
            .try_into()
            .unwrap(),
    ))
}
pub fn le32(b: &[u8], at: usize) -> Result<u32> {
    Ok(u32::from_le_bytes(
        b.get(at..at + 4)
            .ok_or("wifi: short u32")?
            .try_into()
            .unwrap(),
    ))
}
pub fn be32(b: &[u8], at: usize) -> Result<u32> {
    Ok(u32::from_be_bytes(
        b.get(at..at + 4)
            .ok_or("wifi: short event")?
            .try_into()
            .unwrap(),
    ))
}
pub fn put32(b: &mut [u8], at: usize, v: u32) {
    b[at..at + 4].copy_from_slice(&v.to_le_bytes());
}
#[derive(Clone, Debug)]
pub struct Event {
    pub interface: u8,
    pub kind: u32,
    pub status: u32,
    pub reason: u32,
    pub flags: u16,
    pub data: Vec<u8>,
}
impl Event {
    pub fn parse(b: &[u8]) -> Result<Self> {
        // Ethernet, vendor header, then wl_event_msg (all network order).
        if b.len() < 72
            || b[12..14] != [0x88, 0x6c]
            || b[14..16] != [0x80, 1]
            || b[19..22] != [0, 0x10, 0x18]
            || b[22..24] != [0, 1]
        {
            return Err("wifi: invalid event envelope");
        }
        let m = &b[24..];
        if m[..2] != [0, 2] || m[46] > 1 {
            return Err("wifi: unsupported event interface/version");
        }
        let n = be32(m, 20)? as usize;
        Ok(Self {
            interface: m[46],
            kind: be32(m, 4)?,
            status: be32(m, 8)?,
            reason: be32(m, 12)?,
            flags: u16::from_be_bytes([m[2], m[3]]),
            data: m
                .get(48..48 + n)
                .ok_or("wifi: truncated event payload")?
                .to_vec(),
        })
    }
}

pub struct Protocol<H> {
    pub chip: Chip<H>,
    seq: u8,
    credit: u8,
    flow: u8,
    rx_seq: Option<u8>,
    id: u16,
    response: Option<Vec<u8>>,
    events: VecDeque<Event>,
    frames: VecDeque<(u8, Vec<u8>)>,
    /// Ethernet currently exposed to the host: STA 0 or recovery AP 1.
    data_interface: u8,
    pub dropped: u32,
    /// Length of the last received data frame too short or long for
    /// Ethernet (counted in `dropped`).
    pub last_bad_len: u32,
    /// The last ioctl sent and frames read since, for reporting a failure
    /// on the board (an error is a static string and cannot carry them).
    pub last_ioctl: u32,
    /// The iovar name of the last get/set variable, and the firmware's
    /// error code from the last rejected ioctl (BCME_*, negative).
    pub last_var: alloc::string::String,
    pub last_error: i32,
    pub frames_read: u32,
    /// A frame indication was seen and the FIFO is not yet drained.
    draining: bool,
}
impl<H: Host> Protocol<H> {
    pub fn new(chip: Chip<H>) -> Self {
        Self {
            chip,
            seq: 0,
            credit: 1,
            flow: 0,
            rx_seq: None,
            id: 0,
            response: None,
            events: VecDeque::new(),
            frames: VecDeque::new(),
            data_interface: 0,
            dropped: 0,
            last_bad_len: 0,
            draining: false,
            last_ioctl: 0,
            last_var: alloc::string::String::new(),
            last_error: 0,
            frames_read: 0,
        }
    }
    pub fn now_ms(&self) -> u64 {
        self.chip.bus.host.now_ms()
    }
    pub fn can_send(&self) -> bool {
        let d = self.credit.wrapping_sub(self.seq);
        d > 0 && d < 128 && self.flow & 1 == 0 && !self.chip.flow_stopped
    }
    fn send(&mut self, channel: u8, payload: &[u8]) -> Result<()> {
        let d = self.credit.wrapping_sub(self.seq);
        if d == 0 || d >= 128 || self.chip.flow_stopped || (channel == 2 && self.flow & 1 != 0) {
            return Err("wifi: no transmit credit");
        }
        let offset = if channel == 2 { 14 } else { 12 };
        let n = offset + payload.len();
        if n > MAX_FRAME {
            return Err("wifi: oversized transmit");
        }
        // One CMD53 transaction for a packet: block padding belongs to
        // the transport, and is excluded from SDPCM's length/complement.
        let padded = n.next_multiple_of(if n > 512 { 512 } else { 4 });
        let mut b = vec![0; padded];
        b[..2].copy_from_slice(&(n as u16).to_le_bytes());
        b[2..4].copy_from_slice(&(!(n as u16)).to_le_bytes());
        b[4] = self.seq;
        b[5] = channel;
        b[7] = offset as u8;
        b[offset..n].copy_from_slice(payload);
        self.chip.bus.write(2, 0, false, &b)?;
        self.seq = self.seq.wrapping_add(1);
        Ok(())
    }
    pub fn send_ethernet(&mut self, b: &[u8]) -> Result<()> {
        self.send_ethernet_on(self.data_interface, b)
    }
    pub fn select_interface(&mut self, interface: u8) {
        self.data_interface = interface;
        self.frames.clear();
    }
    pub fn send_ethernet_on(&mut self, interface: u8, b: &[u8]) -> Result<()> {
        if !(14..=1514).contains(&b.len()) {
            return Err("wifi: invalid Ethernet length");
        }
        let mut payload = vec![0x20, 0, interface & 15, 0];
        payload.extend_from_slice(b);
        self.send(2, &payload)
    }
    pub fn receive_ethernet(&mut self) -> Option<Vec<u8>> {
        while let Some((interface, frame)) = self.frames.pop_front() {
            if interface == self.data_interface { return Some(frame); }
        }
        None
    }
    pub fn event(&mut self) -> Option<Event> {
        self.events.pop_front()
    }
    pub fn poll(&mut self) -> Result<bool> {
        // One frame indication can stand for many frames: the firmware
        // raises it once and does not raise it again while the host has
        // frames left to read. So after an indication, keep reading until
        // the FIFO returns an all-zero header, as Linux's brcmfmac does.
        // Reading one frame per indication worked for the model and for
        // the handful of control replies at start-up, but on the board a
        // scan queues dozens of events and the next ioctl reply sat behind
        // them until it timed out. The status register is still read every
        // call, for flow control and the mailbox.
        let pending = self.chip.frame_pending()?;
        if !pending && !self.draining {
            return Ok(false);
        }
        self.draining = true;
        let mut header = [0; 12];
        self.chip.bus.read(2, 0, false, &mut header)?;
        let n = le16(&header, 0)? as usize;
        if n == 0 && le16(&header, 2)? == 0 {
            self.draining = false;
            return Ok(false);
        }
        if !(12..=MAX_FRAME).contains(&n) || (n as u16) ^ le16(&header, 2)? != 0xffff {
            return Err("wifi: invalid SDPCM length");
        }
        let mut frame = vec![0; (n - 12).next_multiple_of(4) + 12];
        frame[..12].copy_from_slice(&header);
        if n > 12 {
            self.chip.bus.read(2, 0, false, &mut frame[12..])?;
        }
        frame.truncate(n);
        self.frames_read = self.frames_read.wrapping_add(1);
        self.accept(&frame)?;
        Ok(true)
    }
    fn accept(&mut self, b: &[u8]) -> Result<()> {
        let off = b[7] as usize;
        if off < 12 || off > b.len() {
            return Err("wifi: invalid SDPCM offset");
        }
        if self.rx_seq.is_some_and(|s| s != b[4]) {
            return Err("wifi: SDPCM sequence gap");
        }
        self.rx_seq = Some(b[4].wrapping_add(1));
        self.flow = b[8];
        self.credit = b[9];
        let payload = &b[off..];
        if payload.is_empty() {
            return Ok(());
        }
        match b[5] & 15 {
            0 => {
                if self.response.is_some() {
                    return Err("wifi: unexpected control response");
                }
                self.response = Some(payload.to_vec());
            }
            1 | 2 => {
                if payload.len() < 4 || payload[0] >> 4 != 2 || payload[2] & 15 > 1 {
                    return Err("wifi: invalid BDC header");
                }
                let offset = 4 + payload[3] as usize * 4;
                let body = payload.get(offset..).ok_or("wifi: invalid BDC offset")?;
                if b[5] & 15 == 1 {
                    let ev = Event::parse(body)?;
                    // Losing a link event leaves an interface using a stale
                    // DHCP lease. Overflow is fatal and forces reinitialisation.
                    if self.events.len() == 64 {
                        return Err("wifi: event queue overflow");
                    }
                    self.events.push_back(ev);
                } else if (14..=1514).contains(&body.len()) {
                    // STA EAPOL must still reach the host supplicant while
                    // the recovery AP serves Ethernet on the other BSS.
                    let eapol = payload[2]&15 == 0 && body[12..14] == [0x88,0x8e];
                    if payload[2]&15 != self.data_interface && !eapol { return Ok(()); }
                    if self.frames.len() < 32 {
                        self.frames.push_back((payload[2]&15, body.to_vec()));
                    } else {
                        self.dropped += 1;
                    }
                } else if body.is_empty() {
                    // The board's firmware sends data frames with no body
                    // every so often (seen within seconds of every link);
                    // they carry nothing, so they are not counted as drops.
                } else {
                    // Dropped, not fatal: on board 2 the first second of
                    // traffic brought one, and treating it as a framing
                    // error reloaded the radio and lost the new lease.
                    // The BDC/SDPCM framing around it was intact; only
                    // the frame is unusable.
                    self.dropped += 1;
                    self.last_bad_len = body.len() as u32;
                }
            }
            _ => return Err("wifi: unsupported SDPCM channel (glom)"),
        }
        Ok(())
    }
    pub fn ioctl(
        &mut self,
        command: u32,
        set: bool,
        data: &[u8],
        capacity: usize,
    ) -> Result<Vec<u8>> {
        self.ioctl_on(0, command, set, data, capacity)
    }
    pub fn ioctl_on(&mut self, interface: u8, command: u32, set: bool, data: &[u8], capacity: usize) -> Result<Vec<u8>> {
        if capacity > MAX_FRAME - 28 || data.len() > capacity {
            return Err("wifi: ioctl size");
        }
        let deadline = self.now_ms() + 3000;
        loop {
            let d = self.credit.wrapping_sub(self.seq);
            if d != 0 && d < 128 && !self.chip.flow_stopped {
                break;
            }
            self.poll()?;
            if self.now_ms() >= deadline {
                return Err("wifi: control credit timeout");
            }
            self.chip.bus.host.delay_ms(1);
        }
        self.id = self.id.wrapping_add(1);
        self.last_ioctl = command;
        let mut payload = vec![0; 16 + capacity];
        put32(&mut payload, 0, command);
        put32(&mut payload, 4, capacity as u32);
        put32(
            &mut payload,
            8,
            (self.id as u32) << 16 | ((interface as u32 & 15) << 12) | if set { 2 } else { 0 },
        );
        payload[16..16 + data.len()].copy_from_slice(data);
        // The header asks for `capacity` bytes back, but no more than one
        // Ethernet frame's worth of request goes down: the firmware's
        // control receive buffer is that size and it silently dropped the
        // 7.9 KB scan-results query this once sent whole, so the reply
        // never came. Linux's BCDC caps the transmitted request the same
        // way (BRCMF_TX_IOCTL_MAX_MSG_SIZE). A set must therefore fit:
        // the CLM download already sends small chunks.
        if 16 + data.len() > MAX_REQUEST {
            return Err("wifi: ioctl request too long");
        }
        payload.truncate(MAX_REQUEST);
        self.send(0, &payload)?;
        loop {
            self.poll()?;
            if let Some(r) = self.response.take() {
                if le32(&r, 8)? >> 16 != self.id as u32 {
                    continue;
                }
                if le32(&r, 0)? != command {
                    return Err("wifi: ioctl command mismatch");
                }
                if le32(&r, 8)? & 1 != 0 || le32(&r, 12)? != 0 {
                    self.last_error = le32(&r, 12)? as i32;
                    return Err("wifi: firmware rejected ioctl");
                }
                let n = le32(&r, 4)? as usize;
                if n > capacity {
                    return Err("wifi: oversized ioctl response");
                }
                return r
                    .get(16..16 + n)
                    .map(|v| v.to_vec())
                    .ok_or("wifi: short ioctl response");
            }
            if self.now_ms() >= deadline {
                return Err("wifi: ioctl timeout");
            }
            self.chip.bus.host.delay_ms(1);
        }
    }
    pub fn set_u32(&mut self, command: u32, value: u32) -> Result<()> {
        self.ioctl(command, true, &value.to_le_bytes(), 4)
            .map(|_| ())
    }
    pub fn set_var(&mut self, name: &str, value: &[u8]) -> Result<()> {
        self.set_var_on(0, name, value)
    }
    pub fn set_var_on(&mut self, interface: u8, name: &str, value: &[u8]) -> Result<()> {
        self.last_var = name.into();
        let mut b = name.as_bytes().to_vec();
        b.push(0);
        b.extend_from_slice(value);
        self.ioctl_on(interface, 263, true, &b, b.len()).map(|_| ())
    }
    pub fn set_bss(&mut self, name: &str, index: u32, value: &[u8]) -> Result<()> {
        let mut b = index.to_le_bytes().to_vec();
        b.extend_from_slice(value);
        self.set_var(&alloc::format!("bsscfg:{name}"), &b)
    }
    pub fn get_var(&mut self, name: &str, capacity: usize) -> Result<Vec<u8>> {
        self.last_var = name.into();
        let mut b = name.as_bytes().to_vec();
        b.push(0);
        self.ioctl(262, false, &b, capacity)
    }
    pub fn clm(&mut self, blob: &[u8]) -> Result<()> {
        if blob.is_empty() {
            return Err("wifi: missing CLM");
        }
        for (i, data) in blob.chunks(1024).enumerate() {
            let last = (i + 1) * 1024 >= blob.len();
            let mut b = vec![0; 12 + data.len()];
            b[..2].copy_from_slice(
                &(0x1000u16 | if i == 0 { 2 } else { 0 } | if last { 4 } else { 0 }).to_le_bytes(),
            );
            b[2..4].copy_from_slice(&2u16.to_le_bytes());
            put32(&mut b, 4, data.len() as u32);
            b[12..].copy_from_slice(data);
            self.set_var("clmload", &b)?;
        }
        let status = self.get_var("clmload_status", 32)?;
        if le32(&status, 0)? != 0 {
            return Err("wifi: CLM rejected");
        }
        Ok(())
    }
}

// The host supplicant's EAPOL frames (hostsup.rs, the Pi 400's CYW43456):
// taken out of the receive queue by the station before the kernel drains
// it for the network stack, so key frames never reach smoltcp.
#[cfg(feature = "cr4")]
impl<H: Host> Protocol<H> {
    pub fn take_eapol(&mut self) -> Option<Vec<u8>> {
        let i = self.frames.iter().position(|(interface, f)| *interface == 0 && crate::hostsup::Supplicant::is_eapol(f))?;
        self.frames.remove(i).map(|(_, f)| f)
    }
}
