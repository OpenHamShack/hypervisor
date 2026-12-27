//! Versioned, little-endian streaming state, independent of Rust layout.
//! Restore into fresh bindings; never decode a pointer or function address.
pub use sha2::{Digest, Sha256};
pub use snapshot_derive::State;
pub type Result<T> = core::result::Result<T, &'static str>;
pub trait Write {
    fn bytes(&mut self, b: &[u8]) -> Result<()>;
}
pub trait Read {
    fn bytes(&mut self, b: &mut [u8]) -> Result<()>;
}
pub trait State: Sized {
    fn save(&self, w: &mut dyn Write) -> Result<()>;
    fn load(&mut self, r: &mut dyn Read) -> Result<()> {
        *self = Self::read(r)?;
        Ok(())
    }
    fn read(r: &mut dyn Read) -> Result<Self>;
}
pub fn version(r: &mut dyn Read, expected: u32) -> Result<()> {
    if u32::read(r)? == expected {
        Ok(())
    } else {
        Err("snapshot model version differs")
    }
}
macro_rules! numbers { ($($t:ty),*) => {$(impl State for $t {
    fn save(&self,w:&mut dyn Write)->Result<()> {w.bytes(&self.to_le_bytes())}
    fn read(r:&mut dyn Read)->Result<Self> {let mut b=[0;core::mem::size_of::<Self>()];r.bytes(&mut b)?;Ok(Self::from_le_bytes(b))}
})*}; }
numbers!(u8, u16, u32, u64, u128, i8, i16, i32, i64, f32, f64);
impl State for usize {
    fn save(&self, w: &mut dyn Write) -> Result<()> {
        (*self as u64).save(w)
    }
    fn read(r: &mut dyn Read) -> Result<Self> {
        u64::read(r)?
            .try_into()
            .map_err(|_| "snapshot integer overflow")
    }
}
impl State for bool {
    fn save(&self, w: &mut dyn Write) -> Result<()> {
        (*self as u8).save(w)
    }
    fn read(r: &mut dyn Read) -> Result<Self> {
        match u8::read(r)? {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err("invalid snapshot boolean"),
        }
    }
}
impl<T: State, const N: usize> State for [T; N] {
    fn save(&self, w: &mut dyn Write) -> Result<()> {
        for v in self {
            v.save(w)?;
        }
        Ok(())
    }
    fn load(&mut self, r: &mut dyn Read) -> Result<()> {
        for v in self {
            v.load(r)?;
        }
        Ok(())
    }
    fn read(r: &mut dyn Read) -> Result<Self> {
        // Array construction for small enum/Option payloads only. Large
        // models use load() into caller-owned, already constructed storage.
        let mut a: [core::mem::MaybeUninit<T>; N] = [const { core::mem::MaybeUninit::uninit() }; N];
        for i in 0..N {
            match T::read(r) {
                Ok(v) => {
                    a[i].write(v);
                }
                Err(e) => {
                    for v in &mut a[..i] {
                        unsafe { v.assume_init_drop() };
                    }
                    return Err(e);
                }
            }
        }
        Ok(unsafe { core::ptr::read(a.as_ptr().cast::<[T; N]>()) })
    }
}
impl<T: State> State for Option<T> {
    fn save(&self, w: &mut dyn Write) -> Result<()> {
        self.is_some().save(w)?;
        if let Some(v) = self {
            v.save(w)?;
        }
        Ok(())
    }
    fn load(&mut self, r: &mut dyn Read) -> Result<()> {
        if bool::read(r)? {
            if let Some(v) = self {
                v.load(r)?;
            } else {
                *self = Some(T::read(r)?);
            }
        } else {
            *self = None;
        }
        Ok(())
    }
    fn read(r: &mut dyn Read) -> Result<Self> {
        if bool::read(r)? {
            Ok(Some(T::read(r)?))
        } else {
            Ok(None)
        }
    }
}
macro_rules! tuple {($($t:ident:$n:tt),*)=>{impl<$($t:State),*> State for ($($t,)*) {
    fn save(&self,w:&mut dyn Write)->Result<()> {$(self.$n.save(w)?;)* Ok(())}
    fn load(&mut self,r:&mut dyn Read)->Result<()> {$(self.$n.load(r)?;)* Ok(())}
    fn read(r:&mut dyn Read)->Result<Self> {Ok(($($t::read(r)?,)*))}
}};}
tuple!(A:0,B:1);
tuple!(A:0,B:1,C:2);
tuple!(A:0,B:1,C:2,D:3);

impl Write for &mut [u8] {
    fn bytes(&mut self, b: &[u8]) -> Result<()> {
        let out = core::mem::take(self);
        if out.len() < b.len() {
            return Err("short snapshot output");
        }
        let (a, z) = out.split_at_mut(b.len());
        a.copy_from_slice(b);
        *self = z;
        Ok(())
    }
}
impl Read for &[u8] {
    fn bytes(&mut self, b: &mut [u8]) -> Result<()> {
        if self.len() < b.len() {
            return Err("short snapshot input");
        }
        let (a, z) = self.split_at(b.len());
        b.copy_from_slice(a);
        *self = z;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[derive(State, Debug, PartialEq)]
    #[snapshot(version = 7)]
    enum Transfer {
        Idle,
        Waiting { byte: u8, due: u64 },
        Moving(u32),
    }
    #[test]
    fn tags_versions_and_truncation_are_checked() {
        let s = Transfer::Waiting {
            byte: 0xa5,
            due: 123456789,
        };
        let mut b = [0; 64];
        let mut w = &mut b[..];
        s.save(&mut w).unwrap();
        let len = 64 - w.len();
        assert_eq!(Transfer::read(&mut &b[..len]).unwrap(), s);
        for n in 0..len {
            assert!(Transfer::read(&mut &b[..n]).is_err());
        }
        let mut bad = b;
        bad[0] = 8;
        assert!(Transfer::read(&mut &bad[..len]).is_err());
        bad = b;
        bad[4] = 0xff;
        assert!(Transfer::read(&mut &bad[..len]).is_err());
        assert!(bool::read(&mut &[2][..]).is_err());
    }
}

/// One coordinator and one peer. Tickets prevent a late acknowledgement
/// after a cancelled request from satisfying a subsequent pause. A peer
/// publishes its CPU state before acknowledge(); the coordinator must drop
/// every borrow of peer models before release(). No worker owns model
/// references while parked. Acquire/release also protects the common epoch.
pub struct Rendezvous {
    sequence: core::sync::atomic::AtomicU64,
    request: core::sync::atomic::AtomicU64,
    ack: core::sync::atomic::AtomicU64,
}
impl Default for Rendezvous {
    fn default() -> Self {
        Self::new()
    }
}
impl Rendezvous {
    pub const fn new() -> Self {
        use core::sync::atomic::AtomicU64;
        Self {
            sequence: AtomicU64::new(0),
            request: AtomicU64::new(0),
            ack: AtomicU64::new(0),
        }
    }
    pub fn begin(&self) -> u64 {
        use core::sync::atomic::Ordering::*;
        let ticket = self.sequence.fetch_add(1, Relaxed) + 1;
        self.request.store(ticket, Release);
        ticket
    }
    pub fn requested(&self) -> Option<u64> {
        let n = self.request.load(core::sync::atomic::Ordering::Acquire);
        (n != 0).then_some(n)
    }
    pub fn acknowledge(&self, ticket: u64) {
        self.ack
            .store(ticket, core::sync::atomic::Ordering::Release);
    }
    pub fn parked(&self, ticket: u64) -> bool {
        self.ack.load(core::sync::atomic::Ordering::Acquire) == ticket
    }
    pub fn waiting(&self, ticket: u64) -> bool {
        self.requested() == Some(ticket)
    }
    pub fn release(&self, ticket: u64) {
        use core::sync::atomic::Ordering::*;
        let _ = self.request.compare_exchange(ticket, 0, Release, Relaxed);
    }
}

#[cfg(test)]
mod rendezvous_tests {
    use super::*;
    #[test]
    fn late_peer_after_timeout_cannot_acknowledge_a_new_pause() {
        let r = Rendezvous::new();
        let old = r.begin();
        assert!(!r.parked(old));
        r.release(old);
        let next = r.begin();
        r.acknowledge(old);
        assert!(!r.waiting(old));
        assert!(!r.parked(next));
        r.release(old);
        assert!(r.waiting(next));
        r.acknowledge(next);
        assert!(r.parked(next));
        r.release(next);
        assert!(r.requested().is_none());
    }
}
