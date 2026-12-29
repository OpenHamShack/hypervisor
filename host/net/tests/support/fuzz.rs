//! Deterministic, bounded host fuzzing; no dependency or runtime entropy.
#![allow(dead_code)]
use std::{
    alloc::{GlobalAlloc, Layout, System},
    cell::Cell,
};

mod prng;

pub struct Rng(u64);
impl Rng {
    pub fn new(seed: u64) -> Self {
        assert_ne!(seed, 0);
        Self(seed)
    }
    pub fn next(&mut self) -> u64 {
        prng::next(&mut self.0)
    }
    pub fn below(&mut self, bound: usize) -> usize {
        (self.next() % bound as u64) as usize
    }
    pub fn fill(&mut self, bytes: &mut [u8]) {
        for b in bytes {
            *b = self.next() as u8;
        }
    }
    pub fn chunks(&mut self, bytes: &[u8], mut feed: impl FnMut(&[u8])) {
        let mut at = 0;
        while at < bytes.len() {
            let end = (at + 1 + self.below(97)).min(bytes.len());
            feed(&bytes[at..end]);
            at = end;
        }
    }
}

// Count only the current test thread, so concurrently running tests do not
// affect the assertion. Test corpus construction happens outside the guard.
thread_local! {
    static COUNTING: Cell<bool> = const { Cell::new(false) };
    static ALLOCS: Cell<usize> = const { Cell::new(0) };
}
struct Counting;
fn allocated() {
    if COUNTING.try_with(Cell::get).unwrap_or(false) {
        let _ = ALLOCS.try_with(|n| n.set(n.get() + 1));
    }
}
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        allocated();
        unsafe { System.alloc(l) }
    }
    unsafe fn alloc_zeroed(&self, l: Layout) -> *mut u8 {
        allocated();
        unsafe { System.alloc_zeroed(l) }
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        allocated();
        unsafe { System.realloc(p, l, n) }
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        unsafe { System.dealloc(p, l) }
    }
}
#[global_allocator]
static ALLOCATOR: Counting = Counting;
pub fn no_alloc<T>(f: impl FnOnce() -> T) -> T {
    struct Reset;
    impl Drop for Reset {
        fn drop(&mut self) {
            COUNTING.with(|c| c.set(false));
        }
    }
    ALLOCS.with(|n| n.set(0));
    COUNTING.with(|c| assert!(!c.replace(true)));
    let reset = Reset;
    let result = f();
    drop(reset);
    assert_eq!(ALLOCS.with(Cell::get), 0, "parser allocated");
    result
}
