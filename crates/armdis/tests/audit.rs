use armdis::{Decoder, Mode, decode};
use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::hint::black_box;

thread_local! {
    // Scope counting to this test thread: the parallel test harness may
    // allocate while the decoder benchmark is in progress.
    static COUNTING: Cell<bool> = const { Cell::new(false) };
    static ALLOCATIONS: Cell<usize> = const { Cell::new(0) };
}
struct CountingAllocator;
fn count() {
    let _ = COUNTING.try_with(|on| {
        if on.get() {
            ALLOCATIONS.with(|n| n.set(n.get() + 1));
        }
    });
}
unsafe impl GlobalAlloc for CountingAllocator {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        count();
        unsafe { System.alloc(l) }
    }
    unsafe fn alloc_zeroed(&self, l: Layout) -> *mut u8 {
        count();
        unsafe { System.alloc_zeroed(l) }
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        count();
        unsafe { System.realloc(p, l, n) }
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        unsafe { System.dealloc(p, l) }
    }
}
#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

#[test]
fn a5_1_every_arm_top_level_row() {
    // DDI 0406C.d A5.1 Table A5-1: cond, op1=bits27:25, op=bit4.
    // Expand x fields as well as sampling each row, so both integer and
    // floating-point coprocessor dispatch paths are exercised.
    for (w, row) in [
        (0xe0800001u32, "00x: data processing, op1=000"),
        (0xe2800001, "00x: data processing, op1=001"),
        (0xe5900004, "010: immediate memory"),
        (0xe7900001, "011/op0: register memory"),
        (0xe6bf0f31, "011/op1: media"),
        (0xe8900003, "10x: block transfer, op1=100"),
        (0xea000000, "10x: branch, op1=101"),
        (0xed910100, "11x: coprocessor load, op1=110"),
        (0xee110f10, "11x: coprocessor register, op1=111"),
        (0xef000000, "11x: supervisor call"),
        (0xee300a81, "11x: VFP"),
        (0xf2020844, "cond1111: NEON"),
        (0xf422070f, "cond1111: NEON structure"),
        (0xf57ff05f, "cond1111: unconditional system"),
    ] {
        let i = decode(&w.to_le_bytes(), 0, Mode::Arm);
        assert!(!i.undefined, "{row}: {w:08x} {}", i.text);
        assert_eq!(i.len, 4);
    }
}

#[test]
fn a6_2_every_thumb16_top_level_row() {
    // A6.2 Table A6-1, opcode=bits15:10. Prefix rows are completed with
    // a second halfword, because the table explicitly assigns them to T32.
    for (h, second, len, row) in [
        (0x0048u16, 0, 2, "00xxxx shift/add/sub/mov/cmp"),
        (0x4008, 0, 2, "010000 data processing"),
        (0x4608, 0, 2, "010001 special/branch exchange"),
        (0x4800, 0, 2, "01001x literal load"),
        (0x5008, 0, 2, "0101xx register memory"),
        (0x6008, 0, 2, "011xxx immediate word/byte memory"),
        (0x8008, 0, 2, "1000xx halfword memory"),
        (0x9000, 0, 2, "1001xx SP memory"),
        (0xa000, 0, 2, "10100x ADR"),
        (0xa800, 0, 2, "10101x ADD SP"),
        (0xbf00, 0, 2, "1011xx miscellaneous"),
        (0xc003, 0, 2, "11000x store multiple"),
        (0xc803, 0, 2, "11001x load multiple"),
        (0xd000, 0, 2, "1101xx conditional branch/SVC"),
        (0xdf00, 0, 2, "1101xx SVC suballocation"),
        (0xe000, 0, 2, "11100x branch"),
        (0xe92d, 0x4010, 4, "11101x T32 prefix"),
        (0xf000, 0xb800, 4, "11110x T32 prefix"),
        (0xf8d0, 0x1000, 4, "11111x T32 prefix"),
    ] {
        let b = [h as u8, (h >> 8) as u8, second as u8, (second >> 8) as u8];
        let i = decode(&b, 0, Mode::Thumb);
        assert!(!i.undefined, "{row}: {}", i.text);
        assert_eq!(i.len, len);
    }
}

#[test]
fn a6_3_every_thumb32_top_level_row() {
    // A6.3 Table A6-9: op1=bits28:27, op2=bits26:20, op=bit15.
    for (w, undefined, row) in [
        (0xe92d4010u32, false, "01/00xx0xx: multiple"),
        (0xe9d00102, false, "01/00xx1xx: dual/exclusive/table"),
        (0xea010002, false, "01/01xxxxx: shifted register"),
        (0xee300a81, false, "01/1xxxxxx: VFP/coprocessor/SIMD"),
        (0xf0010001, false, "10/x0xxxxx/op0: modified immediate"),
        (0xf2010001, false, "10/x1xxxxx/op0: plain immediate"),
        (0xf000b800, false, "10/-/op1: branch/control"),
        (0xf8c01000, false, "11/000xxx0: store"),
        (0xf8901000, false, "11/00xx001: byte/hint"),
        (0xf8b01000, false, "11/00xx011: halfword/hint"),
        (0xf8d01000, false, "11/00xx101: word"),
        (0xf8f01000, true, "11/00xx111: UNDEFINED"),
        (0xf922070f, false, "11/001xxx0: SIMD structure"),
        (0xfa01f002, false, "11/010xxxx: register"),
        (0xfb01f002, false, "11/0110xxx: multiply"),
        (0xfb820103, false, "11/0111xxx: long multiply/divide"),
        (0xff020844, false, "11/1xxxxxx: coprocessor/SIMD"),
    ] {
        let b = [(w >> 16) as u8, (w >> 24) as u8, w as u8, (w >> 8) as u8];
        let i = decode(&b, 0, Mode::Thumb);
        assert_eq!(i.undefined, undefined, "{row}: {w:08x} {}", i.text);
        assert_eq!(i.len, 4);
    }
}

#[test]
fn one_million_decodes_allocate_nothing() {
    let arm = [
        0xee300a81u32,
        0xeeb70b00,
        0xf2020844,
        0xf4a20ffd,
        0xed2d0a20,
        0xe5901004,
        0xea000000,
        0xffff_ffff,
    ];
    let thumb = [
        0xee300a81u32,
        0xeeb70b00,
        0xef020844,
        0xf9a20ffd,
        0xed2d0a20,
        0xf8d01004,
        0xf000b800,
        0xffff_ffff,
    ];
    let mut decoder = Decoder::new(Mode::Thumb);
    ALLOCATIONS.with(|n| n.set(0));
    COUNTING.with(|on| on.set(true));
    let mut checksum = 0usize;
    for index in 0..1_000_000 {
        let a = black_box(arm[index & 7]);
        let w = black_box(thumb[index & 7]);
        let i = if index & 1 == 0 {
            decode(&a.to_le_bytes(), black_box(index as u32), Mode::Arm)
        } else {
            let b = [(w >> 16) as u8, (w >> 24) as u8, w as u8, (w >> 8) as u8];
            decoder.decode(&b, black_box(index as u32))
        };
        checksum = checksum.wrapping_add(black_box(i).text.as_str().len());
    }
    COUNTING.with(|on| on.set(false));
    assert_ne!(checksum, 0);
    assert_eq!(ALLOCATIONS.with(Cell::get), 0);
}
