//! A control-port pick is answered only after core 0 accepts or refuses it.
use crate::ctl::Text;
use core::sync::atomic::{AtomicU8, AtomicU32, Ordering};
use input::tiles::Radio;

const WAITING: u8 = 0;
const STAGING: u8 = 1;
const WRITING: u8 = 2;
const DONE: u8 = 3;

pub struct Request {
    name: Text,
    sequence: AtomicU32,
    done: AtomicU32,
    reply: Text,
    released: AtomicU32,
    phase: AtomicU8,
    abandoned: AtomicU32,
}

pub static CONTROL: Request = Request::new();

impl Request {
    pub const fn new() -> Self {
        Self {
            name: Text::new(),
            sequence: AtomicU32::new(0),
            done: AtomicU32::new(0),
            reply: Text::new(),
            released: AtomicU32::new(0),
            phase: AtomicU8::new(DONE),
            abandoned: AtomicU32::new(0),
        }
    }

    /// Only core 3 submits; at most one request across its network interfaces.
    pub fn submit(&self, name: &[u8]) -> Result<u32, &'static str> {
        let seq = self.sequence.load(Ordering::Acquire);
        if self.released.load(Ordering::Acquire) != seq {
            return Err("a pick is already pending");
        }
        self.name.set(name);
        let next = seq.wrapping_add(1);
        self.sequence.store(next, Ordering::Release);
        self.phase.store(WAITING, Ordering::Release);
        Ok(next)
    }

    /// Core 0 consumes each pending request once. Completed/expired ones are skipped.
    pub fn take(&self, seen: &mut u32, name: &mut [u8; 64]) -> Option<(u32, usize)> {
        let seq = self.sequence.load(Ordering::Acquire);
        if seq == *seen || self.phase.load(Ordering::Acquire) != WAITING {
            return None;
        }
        *seen = seq;
        Some((seq, self.name.get(name)))
    }

    /// Reserve a launch before publishing LAUNCH. Expired picks cannot start later.
    pub fn accept(&self, seq: u32) -> bool {
        seq == self.sequence.load(Ordering::Acquire)
            && self
                .phase
                .compare_exchange(WAITING, STAGING, Ordering::AcqRel, Ordering::Acquire)
                .is_ok()
    }

    /// Refusal, return-to-picker acceptance, or timeout, while still awaiting core 0.
    pub fn complete(&self, seq: u32, result: Result<(), &'static str>) {
        if seq != self.sequence.load(Ordering::Acquire)
            || self
                .phase
                .compare_exchange(WAITING, WRITING, Ordering::AcqRel, Ordering::Acquire)
                .is_err()
        {
            return;
        }
        self.publish(seq, result);
    }

    /// Core 3 has staged the selected image, or found why it cannot be staged.
    pub fn launched(&self, result: Result<(), &'static str>) {
        if self
            .phase
            .compare_exchange(STAGING, WRITING, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
        {
            self.publish(self.sequence.load(Ordering::Acquire), result);
        }
    }

    fn publish(&self, seq: u32, result: Result<(), &'static str>) {
        let mut name = [0; 64];
        let n = self.name.get(&mut name);
        let (head, body, tail): (&[u8], &[u8], &[u8]) = match result {
            Ok(()) => (b"ok pick ", &name[..n], b" requested"),
            Err(e) => (b"err ", e.as_bytes(), b""),
        };
        let mut reply = [0; 64];
        let mut len = 0;
        for bytes in [head, body, tail] {
            let n = bytes.len().min(reply.len() - len);
            reply[len..len + n].copy_from_slice(&bytes[..n]);
            len += n;
        }
        self.reply.set(&reply[..len]);
        self.done.store(seq, Ordering::Release);
        self.phase.store(DONE, Ordering::Release);
        if self.abandoned.load(Ordering::Acquire) == seq {
            self.released.store(seq, Ordering::Release);
        }
    }

    /// A disconnected client must not keep later picks locked after staging fails.
    pub fn abandon(&self, seq: u32) {
        if self.sequence.load(Ordering::Acquire) != seq {
            return;
        }
        self.abandoned.store(seq, Ordering::Release);
        self.complete(seq, Err("pick client disconnected"));
        let _ = self.response(seq, &mut [0; 64]);
    }

    pub fn response(&self, seq: u32, out: &mut [u8; 64]) -> Option<usize> {
        if self.done.load(Ordering::Acquire) != seq {
            return None;
        }
        if self.phase.load(Ordering::Acquire) != DONE {
            return None;
        }
        let n = self.reply.get(out);
        self.released.store(seq, Ordering::Release);
        Some(n)
    }
}

/// The same decision for the screen and headless picker. Card bits are tile indices.
pub fn choose(
    name: &str,
    ready: bool,
    on_card: u32,
    unreadable: bool,
    radios: &[Radio],
) -> Result<usize, &'static str> {
    let i = radios
        .iter()
        .position(|r| r.name == name)
        .ok_or("unknown radio; choose a radio tile")?;
    if !radios[i].ported {
        return Err("radio tile is not ported");
    }
    if unreadable {
        return Err("the card's radios folder is unreadable");
    }
    if on_card & (1 << i) == 0 {
        return Err("radio image is not on the card");
    }
    if !ready {
        return Err("the picker is busy; try again");
    }
    Ok(i)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn refusals_return_the_reason_and_never_select_a_tile() {
        let radios = [
            Radio {
                name: "ported",
                label: "",
                note: "",
                ported: true,
            },
            Radio {
                name: "future",
                label: "",
                note: "",
                ported: false,
            },
        ];
        assert_eq!(choose("ported", true, 1, false, &radios), Ok(0));
        assert_eq!(
            choose("future", true, 3, false, &radios),
            Err("radio tile is not ported")
        );
        assert_eq!(
            choose("ported", true, 0, false, &radios),
            Err("radio image is not on the card")
        );
        assert_eq!(
            choose("ported", false, 1, false, &radios),
            Err("the picker is busy; try again")
        );
        assert_eq!(
            choose("ported", true, 1, true, &radios),
            Err("the card's radios folder is unreadable")
        );
        assert!(choose("bogus", true, 3, false, &radios).is_err());
    }

    #[test]
    fn reply_waits_for_the_consumers_decision() {
        let request = Request::new();
        let (mut seen, mut buf) = (0, [0; 64]);
        let seq = request.submit(b"ic7610").unwrap();
        assert_eq!(request.response(seq, &mut buf), None);
        assert!(request.submit(b"ic705").is_err());
        let (got, n) = request.take(&mut seen, &mut buf).unwrap();
        assert_eq!(&buf[..n], b"ic7610");
        assert_eq!(got, seq);
        assert_eq!(request.take(&mut seen, &mut buf), None);
        request.complete(seq, Err("radio tile is not ported"));
        let n = request.response(seq, &mut buf).unwrap();
        assert_eq!(&buf[..n], b"err radio tile is not ported");
        let next = request.submit(b"ic705").unwrap();
        request.complete(next, Ok(()));
        let n = request.response(next, &mut buf).unwrap();
        assert_eq!(&buf[..n], b"ok pick ic705 requested");
        assert_eq!(request.take(&mut seen, &mut buf), None);
    }

    #[test]
    fn launch_reply_waits_for_staging_and_reports_its_failure() {
        for result in [Ok(()), Err("image CRC wrong")] {
            let request = Request::new();
            let seq = request.submit(b"ic705").unwrap();
            assert!(request.accept(seq));
            assert_eq!(request.response(seq, &mut [0; 64]), None);
            request.complete(seq, Err("timeout")); // a launch already owns the request
            assert_eq!(request.response(seq, &mut [0; 64]), None);
            request.launched(result);
            assert!(request.submit(b"ic7300").is_err()); // reply has not been collected
            let mut buf = [0; 64];
            let n = request.response(seq, &mut buf).unwrap();
            let expected = match result {
                Ok(()) => "ok pick ic705 requested",
                Err(_) => "err image CRC wrong",
            };
            assert_eq!(&buf[..n], expected.as_bytes());
        }
    }

    #[test]
    fn disconnect_releases_a_failed_launch_for_the_next_client() {
        let request = Request::new();
        let seq = request.submit(b"ic705").unwrap();
        assert!(request.accept(seq));
        request.abandon(seq);
        assert!(request.submit(b"ic7300").is_err());
        request.launched(Err("image CRC wrong"));
        assert!(request.submit(b"ic7300").is_ok());
    }

    #[test]
    fn expired_requests_are_not_later_picked() {
        let request = Request::new();
        let seq = request.submit(b"ic705").unwrap();
        request.complete(seq, Err("the picker did not answer"));
        assert_eq!(request.take(&mut 0, &mut [0; 64]), None);
        assert!(!request.accept(seq));
        request.complete(seq, Ok(()));
        let mut buf = [0; 64];
        let n = request.response(seq, &mut buf).unwrap();
        assert_eq!(&buf[..n], b"err the picker did not answer");
    }
}
