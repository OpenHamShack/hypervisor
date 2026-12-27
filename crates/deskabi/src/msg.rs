//! The control protocol's messages: their encoding and the ops.
//!
//! Each message travels in a control ring as `len u32` and then `len`
//! bytes (`Ring::push_msg`). All integers little endian.
//!
//! **Request** (an app to hv), a 56-byte head then the payload:
//!
//! ```text
//! +0  seq u32          the client's, echoed in the response
//! +4  op u16
//! +6  flags u16        per op (F_MMIO)
//! +8  args [u64; 4]    per op
//! +40 buf_off u32      a range of this channel's scratch share: bulk
//! +44 buf_len u32      data in (WRITE) or out (READ, TLV results)
//! +48 payload_len u32  must equal len - 56
//! +52 reserved u32     zero
//! +56 payload          at most MAX_PAYLOAD bytes
//! ```
//!
//! **Response** (hv to the app), a 32-byte head then the data:
//!
//! ```text
//! +0  seq u32          the request's
//! +4  op u16           the request's
//! +6  status u16       [`Status`]
//! +8  args [u64; 2]    per op; args[0] is the bytes produced, for ops
//!                      with variable output
//! +24 data_len u32     must equal len - 32
//! +28 flags u32        R_TRUNCATED, R_SCRATCH
//! +32 data             at most MAX_PAYLOAD bytes
//! ```
//!
//! **Output.** An op with variable output (READ, GET_SYSREGS, DEVICES,
//! INSPECT) writes it to the request's scratch range when `buf_len` is
//! non-zero (and sets R_SCRATCH), otherwise inline in the response's data,
//! up to MAX_PAYLOAD. A TLV result that did not fit is cut at a record
//! boundary and R_TRUNCATED set; a READ that does not fit is refused
//! (TOO_BIG), never cut.

pub const REQ_HEAD: usize = 56;
pub const RESP_HEAD: usize = 32;
pub const MAX_PAYLOAD: usize = 4096;
pub const MAX_REQ: usize = REQ_HEAD + MAX_PAYLOAD;
pub const MAX_RESP: usize = RESP_HEAD + MAX_PAYLOAD;

/// Request flag: READ may touch MMIO (it can change a device: gdb.md's
/// `mmio on` rule). Only honoured while paused.
pub const F_MMIO: u16 = 1;

/// Response flags.
pub const R_TRUNCATED: u32 = 1;
pub const R_SCRATCH: u32 = 2;

/// The ops. Arguments are `args[0..4]`; results `args[0..2]` of the
/// response. "Paused" means the op is refused with BAD_STATE unless the
/// guest is paused. "Lease" means only the debug lease's holder may.
pub mod op {
    /// a0: the client's ABI_VERSION. -> a0: hv's ABI_VERSION, a1: the
    /// channel. VERSION if they differ. Any state.
    pub const HELLO: u16 = 0x00;

    // Run.
    /// -> a0: state. The guest's clock stops (paused time is added to its
    /// base, as gdb.rs's halt does). A STOPPED(PAUSE) event follows.
    pub const PAUSE: u16 = 0x01;
    pub const RESUME: u16 = 0x02;
    /// a0: instructions (>= 1). Paused. STOPPED(STEP) follows when done.
    pub const STEP: u16 = 0x03;
    /// a0: [`super::Reset`].
    pub const RESET: u16 = 0x04;
    /// The EEPROM is saved to its region first; then hv parks.
    pub const STOP: u16 = 0x05;

    // State.
    /// Paused. -> data: [`super::Regs`] (328 bytes).
    pub const GET_REGS: u16 = 0x10;
    /// Paused. payload: Regs.
    pub const SET_REGS: u16 = 0x11;
    /// Paused. -> fields TLV: banked registers, SPSRs, SCTLR, TTBRs,
    /// DACR, VBAR, the fault registers, FPEXC.
    pub const GET_SYSREGS: u16 = 0x12;

    // Memory.
    /// a0: address, a1: length, a2: [`super::Space`]. -> the bytes. MMIO
    /// only paused and with F_MMIO.
    pub const READ: u16 = 0x20;
    /// a0: address, a1: Space (VA or PA). Paused. Data from the payload,
    /// or from the scratch range when buf_len is non-zero. A write to
    /// flash patches this run's copy in RAM.
    pub const WRITE: u16 = 0x21;
    /// a0: VA. -> a0: PA, a1: attributes ([`super::attr`]). Any state.
    pub const TRANSLATE: u16 = 0x22;

    // Debug: the A72's breakpoints and watchpoints, one owner at a time.
    /// Lease. a0: n, a1: address, a2: [`super::BpKind`].
    pub const SET_BP: u16 = 0x30;
    /// Lease. a0: n.
    pub const CLR_BP: u16 = 0x31;
    /// Lease. a0: n, a1: address, a2: length, a3: access (1 read, 2
    /// write, 3 both).
    pub const SET_WP: u16 = 0x32;
    pub const CLR_WP: u16 = 0x33;
    /// a0: 1 take, 0 give back. -> a0: breakpoints, a1: watchpoints;
    /// NOT_OWNER (a0: the holder) if someone else holds it. Giving back
    /// clears every breakpoint and watchpoint the holder set.
    pub const LEASE: u16 = 0x34;

    // Trace.
    /// payload: a [`crate::TraceFilter`] TLV. An empty payload is off.
    pub const TRACE_SET: u16 = 0x40;
    /// a0: a value, recorded as a MARK record.
    pub const TRACE_MARK: u16 = 0x41;

    // Inspect.
    /// -> fields TLV: a U32 per device, its name the device's and its
    /// value the id INSPECT takes (and trace records carry).
    pub const DEVICES: u16 = 0x50;
    /// a0: device id. -> fields TLV.
    pub const INSPECT: u16 = 0x51;

    // Firmware.
    /// The SD image is already in its region (the kernel's LOAD).
    pub const SD_INSERT: u16 = 0x60;
    pub const SD_EJECT: u16 = 0x61;
    /// Write the EEPROM back to its region now; -> a0: its generation.
    pub const EEPROM_SNAPSHOT: u16 = 0x62;

    // Snapshot: reserved for phase 5 (work package A7). Answered
    // UNSUPPORTED until then; the numbers are taken.
    pub const SNAP_SAVE: u16 = 0x70;
    pub const SNAP_RESTORE: u16 = 0x71;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u16)]
pub enum Status {
    Ok = 0,
    /// Not an op hv knows, or one it has not implemented yet.
    Unsupported = 1,
    /// The message itself was malformed.
    BadRequest = 2,
    /// An argument out of range: a breakpoint number, a space, a scratch
    /// range outside the channel's share, an unknown device.
    BadArg = 3,
    /// Not in this state (most often: not paused).
    BadState = 4,
    /// The debug lease is someone else's.
    NotOwner = 5,
    /// Memory not reachable: unmapped, a failed walk.
    Fault = 6,
    /// The output would not fit.
    TooBig = 7,
    /// HELLO from a client of another ABI version.
    Version = 8,
    /// The target failed for its own reason.
    Failed = 9,
}

impl Status {
    pub fn from_u16(v: u16) -> Status {
        match v {
            0 => Status::Ok,
            1 => Status::Unsupported,
            2 => Status::BadRequest,
            3 => Status::BadArg,
            4 => Status::BadState,
            5 => Status::NotOwner,
            6 => Status::Fault,
            7 => Status::TooBig,
            8 => Status::Version,
            _ => Status::Failed,
        }
    }
}

/// READ and WRITE's address space.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u64)]
pub enum Space {
    /// Through the guest's stage-1 tables (`gdbstub::walk`), as it is now.
    Va = 0,
    /// Guest physical: RAM and flash.
    Pa = 1,
    /// Guest physical, through the device models (READ only).
    Mmio = 2,
}

impl Space {
    pub fn from_u64(v: u64) -> Option<Space> {
        Some(match v {
            0 => Space::Va,
            1 => Space::Pa,
            2 => Space::Mmio,
            _ => return None,
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u64)]
pub enum Reset {
    /// The guest's chip reset: the SoC restarts from its reset vector,
    /// memory kept (imageswap's fwup path).
    Chip = 0,
    /// As from power on: RAM cleared, devices rebuilt.
    Cold = 1,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u64)]
pub enum BpKind {
    Arm = 0,
    Thumb = 1,
}

/// TRANSLATE's attribute bits.
pub mod attr {
    pub const READ: u64 = 1;
    pub const WRITE: u64 = 2;
    pub const EXEC: u64 = 4;
    /// Normal memory, cacheable (inner write-back). Its absence on an LCD
    /// plane is risk R2.
    pub const CACHEABLE: u64 = 8;
    pub const DEVICE: u64 = 16;
}

/// Who holds the debug registers. As u32 in the header and LEASE events:
/// 0 nobody, 1 + n channel n, 0x100 GDB on its link.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Lease {
    #[default]
    Free,
    Channel(u8),
    Gdb,
}

impl Lease {
    pub fn to_u32(self) -> u32 {
        match self {
            Lease::Free => 0,
            Lease::Channel(n) => 1 + n as u32,
            Lease::Gdb => 0x100,
        }
    }

    pub fn from_u32(v: u32) -> Lease {
        match v {
            0 => Lease::Free,
            0x100 => Lease::Gdb,
            n if n <= 0xff + 1 => Lease::Channel((n - 1) as u8),
            _ => Lease::Free,
        }
    }
}

/// The guest's registers, as GDB sees an ARMv7 core with VFPv3-D32
/// (gdbstub's `Regs`): r0-r15 as the current mode sees them, CPSR, d0-d31,
/// FPSCR. 328 bytes, in that order, each little endian.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Regs {
    pub r: [u32; 16],
    pub cpsr: u32,
    pub d: [u64; 32],
    pub fpscr: u32,
}

pub const REGS_SIZE: usize = 16 * 4 + 4 + 32 * 8 + 4;

impl Regs {
    pub fn encode(&self) -> [u8; REGS_SIZE] {
        let mut b = [0u8; REGS_SIZE];
        let mut at = 0;
        let mut put = |v: &[u8]| {
            b[at..at + v.len()].copy_from_slice(v);
            at += v.len();
        };
        for r in &self.r {
            put(&r.to_le_bytes());
        }
        put(&self.cpsr.to_le_bytes());
        for d in &self.d {
            put(&d.to_le_bytes());
        }
        put(&self.fpscr.to_le_bytes());
        b
    }

    pub fn decode(b: &[u8]) -> Option<Regs> {
        if b.len() != REGS_SIZE {
            return None;
        }
        let u32_at = |at: usize| u32::from_le_bytes(b[at..at + 4].try_into().unwrap());
        let mut r = Regs::default();
        for (k, x) in r.r.iter_mut().enumerate() {
            *x = u32_at(4 * k);
        }
        r.cpsr = u32_at(64);
        for (k, x) in r.d.iter_mut().enumerate() {
            *x = u64::from_le_bytes(b[68 + 8 * k..76 + 8 * k].try_into().unwrap());
        }
        r.fpscr = u32_at(324);
        Some(r)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CodecError {
    /// Shorter than its head, or a length that disagrees with it.
    Length,
    /// A payload over MAX_PAYLOAD, or an output buffer too small.
    TooBig,
    /// A reserved field not zero.
    Reserved,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Request<'a> {
    pub seq: u32,
    pub op: u16,
    pub flags: u16,
    pub args: [u64; 4],
    pub buf_off: u32,
    pub buf_len: u32,
    pub payload: &'a [u8],
}

impl<'a> Request<'a> {
    pub fn new(op: u16, args: [u64; 4]) -> Request<'a> {
        Request { op, args, ..Request::default() }
    }

    pub fn encoded_len(&self) -> usize {
        REQ_HEAD + self.payload.len()
    }

    pub fn encode(&self, out: &mut [u8]) -> Result<usize, CodecError> {
        if self.payload.len() > MAX_PAYLOAD {
            return Err(CodecError::TooBig);
        }
        let n = self.encoded_len();
        if out.len() < n {
            return Err(CodecError::TooBig);
        }
        out[0..4].copy_from_slice(&self.seq.to_le_bytes());
        out[4..6].copy_from_slice(&self.op.to_le_bytes());
        out[6..8].copy_from_slice(&self.flags.to_le_bytes());
        for (k, a) in self.args.iter().enumerate() {
            out[8 + 8 * k..16 + 8 * k].copy_from_slice(&a.to_le_bytes());
        }
        out[40..44].copy_from_slice(&self.buf_off.to_le_bytes());
        out[44..48].copy_from_slice(&self.buf_len.to_le_bytes());
        out[48..52].copy_from_slice(&(self.payload.len() as u32).to_le_bytes());
        out[52..56].fill(0);
        out[56..n].copy_from_slice(self.payload);
        Ok(n)
    }

    pub fn decode(b: &'a [u8]) -> Result<Request<'a>, CodecError> {
        if b.len() < REQ_HEAD {
            return Err(CodecError::Length);
        }
        let u32_at = |at: usize| u32::from_le_bytes(b[at..at + 4].try_into().unwrap());
        let plen = u32_at(48) as usize;
        if plen > MAX_PAYLOAD {
            return Err(CodecError::TooBig);
        }
        if b.len() != REQ_HEAD + plen {
            return Err(CodecError::Length);
        }
        if u32_at(52) != 0 {
            return Err(CodecError::Reserved);
        }
        let mut args = [0u64; 4];
        for (k, a) in args.iter_mut().enumerate() {
            *a = u64::from_le_bytes(b[8 + 8 * k..16 + 8 * k].try_into().unwrap());
        }
        Ok(Request {
            seq: u32_at(0),
            op: u16::from_le_bytes([b[4], b[5]]),
            flags: u16::from_le_bytes([b[6], b[7]]),
            args,
            buf_off: u32_at(40),
            buf_len: u32_at(44),
            payload: &b[REQ_HEAD..],
        })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Response<'a> {
    pub seq: u32,
    pub op: u16,
    pub status: Status,
    pub args: [u64; 2],
    pub flags: u32,
    pub data: &'a [u8],
}

impl<'a> Response<'a> {
    /// Writes the head in front of `data_len` bytes the caller has
    /// already put at `out[RESP_HEAD..]`, so the server builds output in
    /// place without a copy.
    pub fn encode_head(
        out: &mut [u8],
        seq: u32,
        op: u16,
        status: Status,
        args: [u64; 2],
        flags: u32,
        data_len: usize,
    ) -> usize {
        out[0..4].copy_from_slice(&seq.to_le_bytes());
        out[4..6].copy_from_slice(&op.to_le_bytes());
        out[6..8].copy_from_slice(&(status as u16).to_le_bytes());
        out[8..16].copy_from_slice(&args[0].to_le_bytes());
        out[16..24].copy_from_slice(&args[1].to_le_bytes());
        out[24..28].copy_from_slice(&(data_len as u32).to_le_bytes());
        out[28..32].copy_from_slice(&flags.to_le_bytes());
        RESP_HEAD + data_len
    }

    pub fn encode(&self, out: &mut [u8]) -> Result<usize, CodecError> {
        if self.data.len() > MAX_PAYLOAD || out.len() < RESP_HEAD + self.data.len() {
            return Err(CodecError::TooBig);
        }
        out[RESP_HEAD..RESP_HEAD + self.data.len()].copy_from_slice(self.data);
        Ok(Self::encode_head(out, self.seq, self.op, self.status, self.args, self.flags, self.data.len()))
    }

    pub fn decode(b: &'a [u8]) -> Result<Response<'a>, CodecError> {
        if b.len() < RESP_HEAD {
            return Err(CodecError::Length);
        }
        let dlen = u32::from_le_bytes(b[24..28].try_into().unwrap()) as usize;
        if dlen > MAX_PAYLOAD {
            return Err(CodecError::TooBig);
        }
        if b.len() != RESP_HEAD + dlen {
            return Err(CodecError::Length);
        }
        Ok(Response {
            seq: u32::from_le_bytes(b[0..4].try_into().unwrap()),
            op: u16::from_le_bytes([b[4], b[5]]),
            status: Status::from_u16(u16::from_le_bytes([b[6], b[7]])),
            args: [
                u64::from_le_bytes(b[8..16].try_into().unwrap()),
                u64::from_le_bytes(b[16..24].try_into().unwrap()),
            ],
            flags: u32::from_le_bytes(b[28..32].try_into().unwrap()),
            data: &b[RESP_HEAD..],
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_request_is_its_documented_bytes() {
        let r = Request {
            seq: 0x0102_0304,
            op: op::READ,
            flags: F_MMIO,
            args: [0x2000_0000, 64, Space::Pa as u64, 0],
            buf_off: 0x100,
            buf_len: 64,
            payload: b"xy",
        };
        let mut b = [0u8; MAX_REQ];
        let n = r.encode(&mut b).unwrap();
        assert_eq!(n, 58);
        assert_eq!(&b[..8], &[4, 3, 2, 1, 0x20, 0, 1, 0]);
        assert_eq!(&b[8..16], &0x2000_0000u64.to_le_bytes());
        assert_eq!(&b[40..56], &[0, 1, 0, 0, 64, 0, 0, 0, 2, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(Request::decode(&b[..n]), Ok(r));
    }

    #[test]
    fn malformed_requests_and_responses_are_refused() {
        let mut b = [0u8; MAX_REQ + 8];
        let n = Request::new(op::PAUSE, [0; 4]).encode(&mut b).unwrap();
        assert_eq!(Request::decode(&b[..n - 1]), Err(CodecError::Length));
        assert_eq!(Request::decode(&b[..n + 1]), Err(CodecError::Length));
        b[52] = 1;
        assert_eq!(Request::decode(&b[..n]), Err(CodecError::Reserved));
        b[52] = 0;
        b[48..52].copy_from_slice(&(MAX_PAYLOAD as u32 + 1).to_le_bytes());
        assert_eq!(Request::decode(&b), Err(CodecError::TooBig));
        let big = [0u8; MAX_PAYLOAD + 1];
        let r = Request { payload: &big, ..Request::default() };
        assert_eq!(r.encode(&mut b), Err(CodecError::TooBig));

        let resp = Response { seq: 9, op: op::GET_REGS, status: Status::BadState, args: [1, 2], flags: 0, data: b"abc" };
        let mut o = [0u8; 64];
        let n = resp.encode(&mut o).unwrap();
        assert_eq!(Response::decode(&o[..n]), Ok(resp));
        assert_eq!(Response::decode(&o[..n - 1]), Err(CodecError::Length));
        assert_eq!(Response::decode(&o[..10]), Err(CodecError::Length));
    }

    #[test]
    fn registers_and_leases_round_trip() {
        let mut r = Regs { cpsr: 0x6000_01d3, fpscr: 0x0300_0000, ..Regs::default() };
        for k in 0..16 {
            r.r[k] = 0x1111_1111 * k as u32;
        }
        for k in 0..32 {
            r.d[k] = 0x0101_0101_0101_0101 * k as u64;
        }
        let b = r.encode();
        assert_eq!(&b[60..64], &r.r[15].to_le_bytes(), "pc at 60");
        assert_eq!(&b[64..68], &r.cpsr.to_le_bytes(), "cpsr at 64");
        assert_eq!(Regs::decode(&b), Some(r));
        assert_eq!(Regs::decode(&b[1..]), None);
        for l in [Lease::Free, Lease::Channel(0), Lease::Channel(7), Lease::Gdb] {
            assert_eq!(Lease::from_u32(l.to_u32()), l);
        }
    }
}
