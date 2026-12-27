//! Pointer TCP transport, shared with host streaming tests. Lines only update
//! the emulated pointer word; a departing client releases it.
use crate::links::POINTER_PORT;
use smoltcp::{iface::SocketHandle, socket::tcp};

pub struct Service {
    auth: crate::access::Guard,
    #[allow(dead_code)] // the owning socket; nothing on the host side reads it yet
    pub(crate) handle: smoltcp::iface::SocketHandle,
    pub(crate) client: bool,
    line: input::share::PointerLines,
    pub(crate) word: input::share::PointerWord,
    lines: u32,
}

impl Service {
    pub fn new(handle: SocketHandle) -> Self {
        Self {
            handle,
            client: false,
            auth: crate::access::Guard::new(),
            line: input::share::PointerLines::new(),
            word: input::share::PointerWord::default(),
            lines: 0,
        }
    }
    pub fn word(&self) -> input::share::PointerWord {
        self.word
    }
    pub fn lines(&self) -> u32 {
        self.lines
    }
    pub fn step_socket(&mut self, s: &mut tcp::Socket<'_>, now_ms: u64) {
        if !s.is_open() {
            let _ = s.listen(POINTER_PORT);
        }
        let up = crate::tcp_close::accepted(s);
        if up && !self.client {
            self.client = true;
            self.auth = crate::access::Guard::new();
            self.line = input::share::PointerLines::new();
        }
        if self.client && !s.is_active() {
            self.client = false;
            self.word.down = false;
            self.word.present = false;
            if self.auth.used() {
                input::share::POINTER.publish(&self.word);
            }
        }
        if !self.client {
            return;
        }
        if !self.auth.step(s, now_ms) {
            if self.word.down {
                self.word.down = false;
                input::share::POINTER.publish(&self.word);
            }
            crate::tcp_close::finish(s, true);
            return;
        }
        let mut buf = [0u8; 512];
        while s.can_recv() {
            let n = s.recv_slice(&mut buf).unwrap_or(0);
            if n == 0 {
                break;
            }
            for &b in &buf[..n] {
                if let Some(w) = self.line.byte(&self.word, b) {
                    self.word = w;
                    input::share::POINTER.publish(&w);
                    self.lines = self.lines.wrapping_add(1);
                }
            }
        }
        crate::tcp_close::finish(s, true);
    }
}
