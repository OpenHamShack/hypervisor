//! The heap for installing to the Pi's own card: zboot's slot code and the
//! FAT code under it are `alloc` code (whole files in a `Vec`, a sector
//! cache in `Box`es), and hv has no heap of its own anywhere else.
//!
//! Reusable card heap. Network service points can keep Wi-Fi allocations
//! alive across a card operation, and a reply can overlap the next operation.
//! A bump allocator that waits for *all* allocations to die cannot reclaim
//! those operations. Use the same coalescing free list as the frame heap.
//! Core 3 alone owns both heaps, including during cooperative card I/O.

use core::alloc::{GlobalAlloc, Layout};
use core::cell::UnsafeCell;

struct Arena {
    heap: UnsafeCell<crate::heap::Heap>,
    ready: UnsafeCell<bool>,
}
unsafe impl Sync for Arena {}
#[cfg_attr(all(target_os = "none", not(feature = "wifi")), global_allocator)]
static ARENA: Arena = Arena {
    heap: UnsafeCell::new(crate::heap::Heap::empty()), ready: UnsafeCell::new(false),
};

unsafe impl GlobalAlloc for Arena {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        let heap = unsafe { &mut *self.heap.get() };
        if !unsafe { *self.ready.get() } {
            let region = bcm2711::memmap::INSTALL_HEAP;
            unsafe { heap.init(region.start, region.end - region.start); *self.ready.get() = true; }
        }
        // Store the original block before the aligned result, including for
        // DMA buffers whose alignment exceeds the free list's 16 bytes.
        let align = l.align().max(core::mem::size_of::<usize>());
        let Some(size) = l.size().checked_add(align) else { return core::ptr::null_mut() };
        if size.checked_add(31).is_none() { return core::ptr::null_mut(); }
        let p = heap.alloc(size, 16);
        if p.is_null() { return p; }
        let at = (p as usize + align) & !(align - 1);
        unsafe { ((at - core::mem::size_of::<usize>()) as *mut usize).write(p as usize); }
        at as *mut u8
    }
    unsafe fn dealloc(&self, p: *mut u8, _l: Layout) {
        let base = unsafe { (p as *mut usize).sub(1).read() };
        unsafe { (&mut *self.heap.get()).free(base as *mut u8); }
    }
}

/// Peak live bytes since boot; freeing a block makes it reusable immediately.
pub fn used() -> usize { unsafe { (&*ARENA.heap.get()).peak } }

/// Live, free and largest free block, for diagnosing failed installs.
pub fn availability() -> (usize, usize, usize) {
    if !unsafe { *ARENA.ready.get() } {
        let n = bcm2711::memmap::INSTALL_HEAP.len();
        return (0, n, n);
    }
    let h = unsafe { &*ARENA.heap.get() };
    let (free, largest) = h.free_bytes();
    (h.used, free, largest)
}

/// With Wi-Fi in the same build there are two heaps on core 3, and one
/// global allocator routes between them (merged 23 Nov, when card install
/// and Wi-Fi met). Large blocks - whole files read or written by the
/// card code, never the driver's (its largest is 8 KB) - and anything
/// wanting more than 16-byte alignment come here; everything else goes to
/// the Wi-Fi heap (heap.rs), which frees properly. A block is freed by
/// whichever heap's range holds it.
#[cfg(feature = "wifi")]
mod route {
    use super::ARENA;
    use core::alloc::{GlobalAlloc, Layout};

    const LARGE: usize = 64 << 10;

    struct Route;

    #[cfg_attr(target_os = "none", global_allocator)]
    static ROUTE: Route = Route;

    unsafe impl GlobalAlloc for Route {
        unsafe fn alloc(&self, l: Layout) -> *mut u8 {
            if l.size() >= LARGE || l.align() > 16 {
                unsafe { ARENA.alloc(l) }
            } else {
                crate::heap::alloc(l)
            }
        }
        unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
            if bcm2711::memmap::INSTALL_HEAP.contains(&(p as usize)) {
                unsafe { ARENA.dealloc(p, l) }
            } else {
                crate::heap::dealloc(p, l)
            }
        }
    }
}
