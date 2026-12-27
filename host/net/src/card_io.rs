//! Scoped network service points during synchronous card transactions.
//!
//! The caller defers card work until it holds no socket/device references,
//! then lends the network to this hook. Service only between complete SD
//! commands, never inside command/data waits. An empty slice services transport; a nonempty slice also
//! receives upload bytes. The hook must never enter card code. This keeps
//! one owner of EMMC2 and avoids nested FAT transactions or socket borrows.
use core::cell::Cell;
pub type Result = core::result::Result<usize, &'static str>;
#[derive(Clone, Copy)]
struct Hook {
    data: *mut (),
    call: unsafe fn(*mut (), &mut [u8]) -> Result,
}
struct Slot {
    hook: Cell<Option<Hook>>,
    inside: Cell<bool>,
}
impl Slot {
    const fn new() -> Self {
        Self {
            hook: Cell::new(None),
            inside: Cell::new(false),
        }
    }
}
#[cfg(target_os = "none")]
unsafe impl Sync for Slot {} // Only core 3 may enter a scope or call it.
#[cfg(target_os = "none")]
static SLOT: Slot = Slot::new();
#[cfg(not(target_os = "none"))]
extern crate std;
#[cfg(not(target_os = "none"))]
std::thread_local! { static SLOT: Slot = const { Slot::new() }; }
fn slot<R>(f: impl FnOnce(&Slot) -> R) -> R {
    #[cfg(target_os = "none")]
    {
        f(&SLOT)
    }
    #[cfg(not(target_os = "none"))]
    {
        SLOT.with(f)
    }
}
/// # Safety
/// On the board, call only on core 3. The callback must service only network
/// state, and must not access any card state borrowed by `work`. Network
/// references must live exclusively inside the callback for the whole scope.
pub unsafe fn with<R>(mut pump: impl FnMut(&mut [u8]) -> Result, work: impl FnOnce() -> R) -> R {
    unsafe fn invoke<F: FnMut(&mut [u8]) -> Result>(p: *mut (), bytes: &mut [u8]) -> Result {
        unsafe { (&mut *p.cast::<F>())(bytes) }
    }
    fn hook<F: FnMut(&mut [u8]) -> Result>(f: &mut F) -> Hook {
        Hook {
            data: (f as *mut F).cast(),
            call: invoke::<F>,
        }
    }
    struct Guard;
    impl Drop for Guard {
        fn drop(&mut self) {
            slot(|s| s.hook.set(None));
        }
    }
    slot(|s| {
        assert!(s.hook.get().is_none(), "nested card I/O scope");
        s.hook.set(Some(hook(&mut pump)));
    });
    let _guard = Guard;
    work()
}
pub fn receive(bytes: &mut [u8]) -> Result {
    slot(|s| {
        let Some(h) = s.hook.get() else { return Ok(0) };
        if s.inside.replace(true) {
            return Ok(0);
        }
        struct Guard<'a>(&'a Cell<bool>);
        impl Drop for Guard<'_> {
            fn drop(&mut self) {
                self.0.set(false);
            }
        }
        let _guard = Guard(&s.inside);
        unsafe { (h.call)(h.data, bytes) }
    })
}
pub fn service() {
    let _ = receive(&mut []);
}
