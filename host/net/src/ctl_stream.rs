//! Control socket framing, independent of board addresses and card I/O.
//! Completion is the only point at which an upload may be persisted.
use smoltcp::socket::tcp;

pub struct Line {
    pub bytes: [u8; crate::ctl::LINE_MAX],
    len: usize,
    overflow: bool,
}
impl Line {
    pub const fn new() -> Self {
        Self {
            bytes: [0; crate::ctl::LINE_MAX],
            len: 0,
            overflow: false,
        }
    }
    pub fn clear(&mut self) {
        self.bytes.fill(0);
        self.len = 0;
        self.overflow = false;
    }
    /// Overlong input is discarded through its newline, never executed as
    /// a truncated command or as another command's suffix.
    pub fn push(&mut self, byte: u8) -> Option<Result<usize, &'static str>> {
        if byte == b'\n' {
            let result = if self.overflow {
                Err("command too long")
            } else {
                Ok(self.len)
            };
            self.len = 0;
            self.overflow = false;
            Some(result)
        } else {
            if self.len < self.bytes.len() {
                self.bytes[self.len] = byte;
                self.len += 1;
            } else {
                self.overflow = true;
            }
            None
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Progress {
    Pending,
    Complete,
    Closed,
}

#[derive(Clone, Copy)]
pub struct Upload {
    len: usize,
    crc: u32,
    received: usize,
    sum: u32,
}
impl Upload {
    /// Callers first bound len against their staging region's capacity.
    pub fn new(len: usize, crc: u32) -> Self {
        Self {
            len,
            crc,
            received: 0,
            sum: 0,
        }
    }
    pub fn len(&self) -> usize {
        self.len
    }
    pub fn crc(&self) -> u32 {
        self.crc
    }
    pub fn receive(
        &mut self,
        socket: &mut tcp::Socket<'_>,
        staging: &mut [u8],
    ) -> Result<Progress, &'static str> {
        if staging.len() != self.len {
            return Err("upload buffer length");
        }
        if self.received < self.len {
            let end = self.received + (self.len - self.received).min(4096);
            let n = socket
                .recv_slice(&mut staging[self.received..end])
                .unwrap_or(0);
            if n == 0 {
                return Ok(if socket.may_recv() {
                    Progress::Pending
                } else {
                    Progress::Closed
                });
            }
            self.sum = hv_core::crc32::update(self.sum, &staging[self.received..self.received + n]);
            self.received += n;
        }
        if self.received != self.len {
            return Ok(Progress::Pending);
        }
        if self.sum != self.crc {
            return Err("upload CRC mismatch");
        }
        Ok(Progress::Complete)
    }
}

/// Drain only the declared body, leaving a pipelined command intact. A FIN
/// during a refused upload must release the control port too.
pub fn drain(socket: &mut tcp::Socket<'_>, left: &mut usize) -> Progress {
    if *left == 0 {
        return Progress::Complete;
    }
    let mut bytes = [0; 512];
    let n = socket
        .recv_slice(&mut bytes[..(*left).min(512)])
        .unwrap_or(0);
    *left -= n;
    if *left == 0 {
        Progress::Complete
    } else if n == 0 && !socket.may_recv() {
        Progress::Closed
    } else {
        Progress::Pending
    }
}
