//! One receive-only panel command from the control port to the guest owner.
//! An abandoned running input retains its slot until its key/touch release.
use core::sync::atomic::{AtomicU8, AtomicUsize, Ordering};
use crate::ctl::Text;

const IDLE: u8 = 0;
const PENDING: u8 = 1;
const RUNNING: u8 = 2;
const DONE: u8 = 3;
const ABANDONED: u8 = 4;
const WRITING: u8 = 5;
pub const REPLY_MAX: usize = 2048;

pub struct Request {
    state: AtomicU8,
    command: Text,
    reply: [AtomicU8; REPLY_MAX],
    len: AtomicUsize,
}
pub static CONTROL: Request = Request::new();

impl Request {
    /// Guest-owner timer path. Its parser must be constructed receive_only.
    pub fn service(&self, fp: &mut parts::fpctl::Fpctl, now: u64, panel: &mut dyn parts::fpctl::Radio) {
        let mut reply = |text: &str| self.complete(text);
        if !fp.waiting() {
            let mut line = [0; 64];
            if let Some(len) = self.take(&mut line) {
                line[len] = b'\n';
                fp.input(now, panel, &line[..len + 1], &mut reply);
            }
        }
        fp.step(now, panel, &mut reply);
    }
    pub const fn new() -> Self {
        Self { state: AtomicU8::new(IDLE), command: Text::new(),
            reply: [const { AtomicU8::new(0) }; REPLY_MAX], len: AtomicUsize::new(0) }
    }
    pub fn submit(&self, command: &str) -> Result<(), &'static str> {
        if command.is_empty() || command.len() > 63 || command.bytes().any(|b| !(32..=126).contains(&b)) {
            return Err("invalid panel command");
        }
        self.state.compare_exchange(IDLE, WRITING, Ordering::AcqRel, Ordering::Acquire)
            .map_err(|_| "a panel input is still completing")?;
        self.command.set(command.as_bytes());
        self.state.store(PENDING, Ordering::Release);
        Ok(())
    }
    pub fn take(&self, command: &mut [u8; 64]) -> Option<usize> {
        self.state.compare_exchange(PENDING, RUNNING, Ordering::AcqRel, Ordering::Acquire).ok()?;
        Some(self.command.get(command))
    }
    pub fn complete(&self, reply: &str) {
        let bytes = if reply.len() < REPLY_MAX { reply.as_bytes() } else { b"err panel reply too long" };
        for (out, byte) in self.reply.iter().zip(bytes) { out.store(*byte, Ordering::Relaxed); }
        self.len.store(bytes.len(), Ordering::Relaxed);
        if self.state.compare_exchange(RUNNING, DONE, Ordering::Release, Ordering::Acquire).is_err() {
            // Only the owner completes; ABANDONED cannot be reused before this.
            self.state.store(IDLE, Ordering::Release);
        }
    }
    pub fn response(&self, out: &mut [u8; REPLY_MAX]) -> Option<usize> {
        if self.state.load(Ordering::Acquire) != DONE { return None; }
        let len = self.len.load(Ordering::Relaxed);
        for (out, byte) in out.iter_mut().zip(&self.reply).take(len) { *out = byte.load(Ordering::Relaxed); }
        self.state.store(IDLE, Ordering::Release);
        Some(len)
    }
    pub fn abandon(&self) {
        let mut old = self.state.load(Ordering::Acquire);
        loop {
            let next = match old { PENDING | DONE => IDLE, RUNNING => ABANDONED, _ => return };
            match self.state.compare_exchange(old, next, Ordering::AcqRel, Ordering::Acquire) {
                Ok(_) => return, Err(now) => old = now,
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use parts::fpctl::{Fpctl, Radio, Tables};
    static TABLES: Tables = Tables { radio: "fake", keys: &["MENU", "TRANSMIT"],
        encoders: &[], pots: &[], aliases: &[], power: None, transmit: Some(1) };
    #[derive(Default)]
    struct Panel { down: [bool;2] }
    impl Radio for Panel {
        fn tables(&self) -> &'static Tables { &TABLES }
        fn key(&mut self, _:u64, id:usize, down:bool) { self.down[id]=down; }
        fn key_down(&self, id:usize) -> bool { self.down[id] }
        fn turn(&mut self, _:u64, _:usize, _:i32) {}
        fn pot(&mut self, _:u64, _:usize, _:u8) {}
        fn touch(&mut self, _:u64, _:Option<(i32,i32)>) {}
        fn touching(&self) -> Option<(u16,u16)> { None }
        fn power_led(&self) -> bool { true }
        fn ptt(&self) -> bool { false }
        fn transmitting(&self) -> bool { false }
    }
    #[test]
    fn owner_path_releases_abandoned_hold_and_now_admits_transmit() {
        let q=Request::new(); let mut fp=Fpctl::receive_only(); let mut panel=Panel::default();
        q.submit("hold MENU").unwrap(); q.service(&mut fp,0,&mut panel);
        assert!(panel.down[0]); q.abandon();
        assert!(q.submit("status").is_err());
        q.service(&mut fp,2_000_000_000,&mut panel);
        assert!(!panel.down[0]);
        // TX gate removed (21 Dec 2026): ptt/press/key TRANSMIT now
        // reach the mock panel like any other control - there is no RF
        // output to key. "ptt" is still reply-only (never pursues an OFF
        // state by pressing the toggle itself), so it never touches
        // `down[1]`; "press"/"key" do, same as any other key.
        for (text, expect_down) in [("ptt 1", false), ("press TRANSMIT", true), ("key TRANSMIT 1", true)] {
            q.submit(text).unwrap(); q.service(&mut fp,3_000_000_000,&mut panel);
            let mut bytes=[0;REPLY_MAX]; let len=q.response(&mut bytes).unwrap();
            assert_eq!(core::str::from_utf8(&bytes[..len]).unwrap(), "ok");
            assert_eq!(panel.down[1], expect_down, "{text}");
        }
    }
    #[test]
    fn abandoned_inputs_release_before_the_slot_is_reused() {
        let q = Request::new();
        q.submit("hold POWER").unwrap();
        assert!(q.submit("status").is_err());
        assert_eq!(q.take(&mut [0;64]), Some(10));
        q.abandon();
        assert!(q.submit("status").is_err());
        q.complete("ok");
        q.submit("status").unwrap();
        q.take(&mut [0;64]).unwrap();
        q.complete("ok power-led=1");
        let mut out=[0;REPLY_MAX];
        let len=q.response(&mut out).unwrap();
        assert_eq!(&out[..len], b"ok power-led=1");
        q.submit("press MENU").unwrap();
        q.abandon();
        assert_eq!(q.take(&mut [0;64]), None);
        q.submit("status").unwrap();
    }
}
