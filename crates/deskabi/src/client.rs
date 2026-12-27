//! The app's side of one control channel.
//!
//! No allocation and no waiting of its own: [`Client::call`] takes an
//! `idle` function, which a Desk app makes "sleep on the slot's futex until
//! SGI 8 or a timeout" and a host test makes "yield, or give up after N".

use crate::layout::CHANNELS;
use crate::msg::*;
use crate::window::Window;
use crate::ABI_VERSION;
use core::sync::atomic::Ordering::Acquire;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ClientError {
    /// hv has not yet acknowledged this channel's epoch.
    NotReady,
    /// The request ring has no room: try again after a response.
    Full,
    /// `idle` gave up before the response came.
    TimedOut,
    Codec(CodecError),
    /// A response hv's side could not have sent (bad framing).
    Malformed,
}

pub struct Client<'w> {
    win: &'w Window,
    ch: usize,
    epoch: u32,
    seq: u32,
    started: bool,
    req: [u8; MAX_REQ],
}

impl<'w> Client<'w> {
    /// `epoch` is what the kernel's `open_channel` returned for `ch`.
    pub fn new(win: &'w Window, ch: usize, epoch: u32) -> Client<'w> {
        assert!(ch < CHANNELS);
        Client { win, ch, epoch, seq: 0, started: false, req: [0; MAX_REQ] }
    }

    pub fn channel(&self) -> usize {
        self.ch
    }

    /// Whether hv has taken the channel over for this owner. Once it has,
    /// drop any responses meant for the last owner: hv sends none of
    /// those after this point.
    pub fn start(&mut self) -> bool {
        if !self.started && self.win.channel(self.ch).served.load(Acquire) == self.epoch {
            self.win.responses(self.ch).clear();
            self.started = true;
        }
        self.started
    }

    /// This channel's share of the scratch buffer.
    pub fn scratch(&self) -> (*mut u8, usize) {
        self.win.scratch(self.ch)
    }

    /// Copy `data` into the scratch share at `off` (for WRITE from scratch).
    pub fn put_scratch(&self, off: usize, data: &[u8]) -> bool {
        let (p, n) = self.scratch();
        if off + data.len() > n {
            return false;
        }
        unsafe { core::ptr::copy_nonoverlapping(data.as_ptr(), p.add(off), data.len()) };
        true
    }

    /// Copy out of the scratch share (after a response with R_SCRATCH).
    pub fn get_scratch(&self, off: usize, out: &mut [u8]) -> bool {
        let (p, n) = self.scratch();
        if off + out.len() > n {
            return false;
        }
        unsafe { core::ptr::copy_nonoverlapping(p.add(off), out.as_mut_ptr(), out.len()) };
        true
    }

    /// Queue a request; its sequence number (the client's own, filled in).
    pub fn send(&mut self, mut r: Request) -> Result<u32, ClientError> {
        if !self.start() {
            return Err(ClientError::NotReady);
        }
        self.seq = self.seq.wrapping_add(1);
        r.seq = self.seq;
        let n = r.encode(&mut self.req).map_err(ClientError::Codec)?;
        if !self.win.requests(self.ch).push_msg(&self.req[..n]) {
            self.seq = self.seq.wrapping_sub(1);
            return Err(ClientError::Full);
        }
        Ok(r.seq)
    }

    /// The next response, if one has arrived.
    pub fn recv<'b>(&mut self, out: &'b mut [u8]) -> Result<Option<Response<'b>>, ClientError> {
        match self.win.responses(self.ch).pop_msg(out) {
            Ok(Some(n)) => Response::decode(&out[..n]).map(Some).map_err(ClientError::Codec),
            Ok(None) => Ok(None),
            Err(_) => Err(ClientError::Malformed),
        }
    }

    /// Send and wait for this request's response, skipping any older ones
    /// still queued. `idle` runs between looks and returns false to give
    /// up.
    pub fn call<'b>(
        &mut self,
        r: Request,
        out: &'b mut [u8; MAX_RESP],
        idle: &mut dyn FnMut() -> bool,
    ) -> Result<Response<'b>, ClientError> {
        let seq = loop {
            match self.send(r) {
                Ok(s) => break s,
                Err(ClientError::NotReady | ClientError::Full) if idle() => continue,
                Err(ClientError::NotReady | ClientError::Full) => return Err(ClientError::TimedOut),
                Err(e) => return Err(e),
            }
        };
        // Decoded once found, after the loop, so the borrow of `out` is
        // taken only for the response returned.
        let n = loop {
            match self.win.responses(self.ch).pop_msg(&mut out[..]) {
                Ok(Some(n)) if n >= 4 && u32::from_le_bytes(out[..4].try_into().unwrap()) == seq => break n,
                Ok(Some(_)) => continue,
                Ok(None) => {
                    if !idle() {
                        return Err(ClientError::TimedOut);
                    }
                }
                Err(_) => return Err(ClientError::Malformed),
            }
        };
        Response::decode(&out[..n]).map_err(ClientError::Codec)
    }

    /// HELLO: check that hv speaks this ABI. Ok(hv's version).
    pub fn hello(&mut self, idle: &mut dyn FnMut() -> bool) -> Result<Result<u32, u32>, ClientError> {
        let mut out = [0u8; MAX_RESP];
        let r = self.call(Request::new(op::HELLO, [ABI_VERSION as u64, 0, 0, 0]), &mut out, idle)?;
        Ok(if r.status == Status::Ok { Ok(r.args[0] as u32) } else { Err(r.args[0] as u32) })
    }
}
