//! A heap for the Wi-Fi driver on core 3 (the `wifi` feature).
//!
//! hv has never had an allocator: everything is a static, sized once.
//! host/cyw43, the sibling kernel's driver ported unchanged, allocates as a kernel
//! driver does - a Vec per frame, queues of frames and events, scan
//! results - and rewriting it to fixed buffers would fork it from the
//! driver that has been joining the build host's network for a week. So the build
//! that links it gets this: one fixed arena in .bss, first fit over an
//! address-ordered free list, neighbours merged on free.
//!
//! **Bounds.** What the driver holds at once is bounded by its own
//! queues: at most 32 received frames (each under 1.6 KB), 64 events, one
//! ioctl reply of at most 8 KB, a scan's 7.9 KB and its 32 networks. That
//! is under 200 KB; the arena is 1 MB, so fragmentation has room. The
//! firmware image itself is never copied: it is read in place from the
//! payload (pack_image.py's WIFF record).
//!
//! **Cores.** Only core 3 allocates, but a global allocator must be Sync,
//! so a spin lock guards it; it is never contended.
//!
//! **Alignment.** Every block is 16-aligned with a 16-byte header; no type
//! the driver allocates wants more. A request for more fails (null), which
//! the alloc crate turns into a panic, rather than being met wrongly.
//! Out of memory is the same panic: it would mean a queue bound above was
//! broken, which is a bug to see, not to absorb.

use core::ptr::null_mut;

const HEADER: usize = 16;
const ALIGN: usize = 16;
/// The smallest remainder worth splitting off as a free block.
const MIN_SPLIT: usize = 2 * HEADER;

/// Free blocks start with (size, next): `size` counts the header, `next`
/// is the next free block's address or 0. A used block keeps only its
/// size in the header.
pub struct Heap {
    free: usize,
    pub used: usize,
    pub peak: usize,
}

impl Heap {
    pub const fn empty() -> Heap {
        Heap { free: 0, used: 0, peak: 0 }
    }

    /// Hand the heap `len` bytes at `base`.
    ///
    /// # Safety
    /// The memory must be unused by anything else, and live as long as
    /// the heap.
    pub unsafe fn init(&mut self, base: usize, len: usize) {
        let start = base.next_multiple_of(ALIGN);
        let size = (base + len - start) & !(ALIGN - 1);
        unsafe { put(start, size, 0) };
        self.free = start;
    }

    /// A block of `size` bytes aligned to `align`, or null.
    pub fn alloc(&mut self, size: usize, align: usize) -> *mut u8 {
        if align > ALIGN {
            return null_mut();
        }
        let need = HEADER + size.max(1).next_multiple_of(ALIGN);
        let (mut prev, mut b) = (0usize, self.free);
        while b != 0 {
            let (bsize, next) = unsafe { get(b) };
            if bsize >= need {
                let rest = bsize - need;
                let taken = if rest >= MIN_SPLIT {
                    unsafe { put(b + need, rest, next) };
                    self.link(prev, b + need);
                    need
                } else {
                    self.link(prev, next);
                    bsize
                };
                unsafe { put(b, taken, 0) };
                self.used += taken;
                self.peak = self.peak.max(self.used);
                return (b + HEADER) as *mut u8;
            }
            prev = b;
            b = next;
        }
        null_mut()
    }

    /// Give back a block from `alloc`.
    ///
    /// # Safety
    /// `p` must have come from this heap's `alloc` and not been freed.
    pub unsafe fn free(&mut self, p: *mut u8) {
        let b = p as usize - HEADER;
        let (size, _) = unsafe { get(b) };
        self.used -= size;
        // The free block before and after `b`, by address.
        let (mut prev, mut next) = (0usize, self.free);
        while next != 0 && next < b {
            prev = next;
            next = unsafe { get(next).1 };
        }
        let (mut start, mut size) = (b, size);
        let mut after = next;
        if next != 0 && b + size == next {
            let (nsize, nnext) = unsafe { get(next) };
            size += nsize;
            after = nnext;
        }
        if prev != 0 {
            let (psize, _) = unsafe { get(prev) };
            if prev + psize == b {
                start = prev;
                size += psize;
                unsafe { put(start, size, after) };
                return;
            }
        }
        unsafe { put(start, size, after) };
        self.link(prev, start);
    }

    fn link(&mut self, prev: usize, to: usize) {
        if prev == 0 {
            self.free = to;
        } else {
            let (size, _) = unsafe { get(prev) };
            unsafe { put(prev, size, to) };
        }
    }

    /// Free bytes, and the largest free block (headers included).
    #[cfg_attr(not(test), allow(dead_code))]
    pub fn free_bytes(&self) -> (usize, usize) {
        let (mut total, mut largest, mut b) = (0, 0, self.free);
        while b != 0 {
            let (s, n) = unsafe { get(b) };
            total += s;
            largest = largest.max(s);
            b = n;
        }
        (total, largest)
    }
}

unsafe fn get(b: usize) -> (usize, usize) {
    unsafe { ((b as *const usize).read(), (b as *const usize).add(1).read()) }
}

unsafe fn put(b: usize, size: usize, next: usize) {
    unsafe {
        (b as *mut usize).write(size);
        (b as *mut usize).add(1).write(next);
    }
}

#[cfg(all(target_arch = "aarch64", feature = "wifi"))]
mod global {
    use super::Heap;
    use core::alloc::{GlobalAlloc, Layout};
    use core::sync::atomic::{AtomicBool, Ordering};

    const BYTES: usize = 1 << 20;

    #[repr(C, align(16))]
    struct Arena([u8; BYTES]);
    static mut ARENA: Arena = Arena([0; BYTES]);
    static mut HEAP: Heap = Heap::empty();
    static LOCK: AtomicBool = AtomicBool::new(false);
    static READY: AtomicBool = AtomicBool::new(false);

    struct Core3;

    fn with<R>(f: impl FnOnce(&mut Heap) -> R) -> R {
        while LOCK.compare_exchange_weak(false, true, Ordering::Acquire, Ordering::Relaxed).is_err() {
            core::hint::spin_loop();
        }
        let h = unsafe { &mut *(&raw mut HEAP) };
        if !READY.load(Ordering::Relaxed) {
            unsafe { h.init((&raw mut ARENA) as usize, BYTES) };
            READY.store(true, Ordering::Relaxed);
        }
        let r = f(h);
        LOCK.store(false, Ordering::Release);
        r
    }

    unsafe impl GlobalAlloc for Core3 {
        unsafe fn alloc(&self, l: Layout) -> *mut u8 {
            with(|h| h.alloc(l.size(), l.align()))
        }
        unsafe fn dealloc(&self, p: *mut u8, _l: Layout) {
            with(|h| unsafe { h.free(p) })
        }
    }

    /// Not the global allocator itself: with card install in the same
    /// build, arena.rs routes small allocations here and large ones to
    /// its own install heap (arena.rs says why).
    pub(crate) fn alloc(l: Layout) -> *mut u8 {
        unsafe { Core3.alloc(l) }
    }
    pub(crate) fn dealloc(p: *mut u8, l: Layout) {
        unsafe { Core3.dealloc(p, l) }
    }

    pub fn availability() -> (usize, usize, usize) {
        with(|h| { let (free, largest) = h.free_bytes(); (h.used, free, largest) })
    }

    /// (bytes in use, the most ever in use), for the log.
    pub fn usage() -> (usize, usize) {
        with(|h| (h.used, h.peak))
    }
}

#[cfg(all(target_arch = "aarch64", feature = "wifi"))]
pub use global::{usage, availability};
#[cfg(all(target_arch = "aarch64", feature = "wifi"))]
pub(crate) use global::{alloc, dealloc};

#[cfg(test)]
mod tests {
    use super::*;

    fn heap(buf: &mut Vec<u128>) -> Heap {
        let mut h = Heap::empty();
        unsafe { h.init(buf.as_mut_ptr() as usize, buf.len() * 16) };
        h
    }

    #[test]
    fn blocks_are_aligned_distinct_and_writable() {
        let mut buf = vec![0u128; 4096];
        let mut h = heap(&mut buf);
        let mut ptrs = Vec::new();
        for n in [1, 7, 16, 100, 1500, 3] {
            let p = h.alloc(n, 8);
            assert!(!p.is_null());
            assert_eq!(p as usize % 16, 0);
            unsafe { core::ptr::write_bytes(p, n as u8, n) };
            ptrs.push((p, n));
        }
        for &(p, n) in &ptrs {
            let s = unsafe { core::slice::from_raw_parts(p, n) };
            assert!(s.iter().all(|&b| b == n as u8), "block {n} overwritten");
        }
    }

    #[test]
    fn freeing_everything_merges_back_into_one_block() {
        let mut buf = vec![0u128; 4096];
        let mut h = heap(&mut buf);
        let (whole, _) = h.free_bytes();
        // Freed in an order that exercises merging before, after and both.
        let p: Vec<_> = (0..8).map(|i| h.alloc(100 + i * 50, 16)).collect();
        for i in [1, 3, 2, 0, 7, 5, 6, 4] {
            unsafe { h.free(p[i]) };
        }
        assert_eq!(h.free_bytes(), (whole, whole));
        assert_eq!(h.used, 0);
    }

    #[test]
    fn a_freed_block_is_reused_and_exhaustion_is_null() {
        let mut buf = vec![0u128; 64]; // 1 KB
        let mut h = heap(&mut buf);
        let a = h.alloc(600, 8);
        assert!(!a.is_null());
        assert!(h.alloc(600, 8).is_null());
        unsafe { h.free(a) };
        assert_eq!(h.alloc(600, 8), a);
    }

    #[test]
    fn over_aligned_requests_fail_rather_than_misalign() {
        let mut buf = vec![0u128; 64];
        let mut h = heap(&mut buf);
        assert!(h.alloc(8, 64).is_null());
    }

    #[test]
    fn churn_like_frames_does_not_leak() {
        // A frame queue's pattern: up to 32 live, freed oldest first, sizes
        // varying, for many rounds.
        let mut buf = vec![0u128; 1 << 16]; // 1 MB
        let mut h = heap(&mut buf);
        let (whole, _) = h.free_bytes();
        let mut live = std::collections::VecDeque::new();
        let mut x = 12345u32;
        for _ in 0..20_000 {
            x = x.wrapping_mul(1_103_515_245).wrapping_add(12_345);
            let n = 60 + (x >> 8) as usize % 1500;
            let p = h.alloc(n, 1);
            assert!(!p.is_null());
            live.push_back(p);
            if live.len() > 32 || x & 1 == 0 {
                unsafe { h.free(live.pop_front().unwrap()) };
            }
        }
        while let Some(p) = live.pop_front() {
            unsafe { h.free(p) };
        }
        assert_eq!(h.free_bytes(), (whole, whole));
    }
}

#[cfg(test)]
mod overlap_tests {
    use super::*;
    #[test]
    fn repeated_large_card_buffers_reuse_space_with_a_live_network_buffer() {
        let mut memory = vec![0u128; 1 << 17];
        let mut h = Heap::empty();
        unsafe { h.init(memory.as_mut_ptr() as usize, memory.len() * 16); }
        let pinned = h.alloc(65536, 16);
        assert!(!pinned.is_null());
        let baseline = h.used;
        for _ in 0..40 {
            let image = h.alloc(1024 * 1024, 16);
            assert!(!image.is_null());
            unsafe { h.free(image); }
            assert_eq!(h.used, baseline);
        }
        unsafe { h.free(pinned); }
        assert_eq!(h.used, 0);
    }
}
