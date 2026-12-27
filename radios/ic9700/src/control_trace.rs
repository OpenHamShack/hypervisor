//! Optional, synchronous request observation. No buffers or routing state in
//! device sinks; the standalone capture owner must consume each borrowed row.
use core::sync::atomic::{AtomicPtr, Ordering};

pub type Observer = fn(&str, &[u8]);
static OBSERVER: AtomicPtr<()> = AtomicPtr::new(core::ptr::null_mut());

/// Install before guest execution. Diagnostic binding, never guest state.
pub fn install(observer: Observer) {
    OBSERVER.store(observer as *mut (), Ordering::Release);
}
pub fn emit(kind: &str, bytes: &[u8]) {
    #[cfg(feature = "tx-path")]
    crate::tx_path::wire(kind, bytes);
    let p = OBSERVER.load(Ordering::Acquire);
    if !p.is_null() {
        // Only install() writes this pointer, with exactly this signature.
        let observer: Observer = unsafe { core::mem::transmute(p) };
        observer(kind, bytes);
    }
}

/// MAIN's bytes to the front unit (SCIF4) as whole wire frames, FE..FD with
/// the FF 0D/0E/0F escapes left in: the red TX lamp is front out-register 01
/// bit 2 (`FE 01 05 FD` at key-up, `FE 01 01 FD` at unkey; notes/ic9700-
/// preamp-att.md), and until 8 Dec 2026 no trace showed this link at all, so
/// whether a build lights the lamp could only be argued from E1.50's code.
///
/// Whole frames rather than bytes: E1.50 sends a frame only when a register
/// changes (2007bd0c), so they are rare, and one line per frame is what a
/// reader compares against the CS1/CS2 stores around it. The payload is the
/// guest time the FD left the SCIF (8 bytes LE) then the frame: hv's
/// observers otherwise stamp a row with the time of the last guest access,
/// and the FD is usually taken at a timer event, after it.
///
/// Bytes before the first FE (none in practice: main always opens with FE)
/// are not a frame and are dropped. An FE inside a frame restarts it, as the
/// front's own receiver does (RL78 39b9). A frame longer than any main can
/// send (type + 16 data, every byte escaped, is 36) is reported as
/// "front-overflow" rather than cut, so a reader knows bytes were lost.
#[cfg(feature = "front-trace")]
pub mod front {
    pub const MAX: usize = 40;
    pub struct Frames { buf: [u8; MAX], n: usize, open: bool }
    impl Frames {
        pub const fn new() -> Self { Frames { buf: [0; MAX], n: 0, open: false } }
        /// One byte main transmitted; the frame when this byte completes one.
        pub fn push(&mut self, b: u8) -> Option<Result<&[u8], ()>> {
            if b == 0xfe { self.open = true; self.n = 0; }
            if !self.open { return None; }
            if self.n == MAX { self.open = false; return Some(Err(())); }
            self.buf[self.n] = b; self.n += 1;
            if b != 0xfd { return None; }
            self.open = false;
            Some(Ok(&self.buf[..self.n]))
        }
    }
    static mut FRAMES: Frames = Frames::new();
    /// From Board::service's SCIF4 transmit loop, one call per byte.
    pub fn byte(now_ns: u64, b: u8) {
        // hv runs the board on one CPU; nothing else touches FRAMES.
        let frames = unsafe { &mut *(&raw mut FRAMES) };
        match frames.push(b) {
            Some(Ok(frame)) => {
                let mut p = [0u8; 8 + MAX];
                p[..8].copy_from_slice(&now_ns.to_le_bytes());
                p[8..8 + frame.len()].copy_from_slice(frame);
                super::emit("front", &p[..8 + frame.len()]);
            }
            Some(Err(())) => super::emit("front-overflow", &[]),
            None => {}
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;
        fn feed(f: &mut Frames, bytes: &[u8]) -> std::vec::Vec<Result<std::vec::Vec<u8>, ()>> {
            let mut out = std::vec::Vec::new();
            for &b in bytes { if let Some(r) = f.push(b) { out.push(r.map(|s| s.to_vec())); } }
            out
        }
        #[test]
        fn frames_are_cut_at_fd_and_restart_at_fe() {
            let mut f = Frames::new();
            // Key-up lamp frame, then an escaped backlight value (0xff), with
            // stray bytes before the first FE and a frame broken by a new FE.
            let got = feed(&mut f, &[0x00, 0x01, 0xfe, 0x01, 0x05, 0xfd, 0xfe, 0x03, 0xff, 0x0f, 0xfd,
                                     0xfe, 0x01, 0xfe, 0x01, 0x01, 0xfd]);
            assert_eq!(got, [Ok(vec![0xfe, 0x01, 0x05, 0xfd]), Ok(vec![0xfe, 0x03, 0xff, 0x0f, 0xfd]),
                             Ok(vec![0xfe, 0x01, 0x01, 0xfd])]);
        }
        #[test]
        fn an_overlong_frame_is_reported_not_cut() {
            let mut f = Frames::new();
            let mut bytes = vec![0xfe]; bytes.extend([0x01; MAX]); bytes.push(0xfd);
            assert_eq!(feed(&mut f, &bytes), [Err(())]);
            assert_eq!(feed(&mut f, &[0xfe, 0x01, 0x01, 0xfd]), [Ok(vec![0xfe, 0x01, 0x01, 0xfd])]);
        }
    }
}
