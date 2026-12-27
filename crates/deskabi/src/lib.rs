//! The desk ABI: the shared window between the sibling kernel (its kernel and the
//! radio's Desk apps, at EL1) and hv on a radio core (EL2). One definition,
//! compiled by both sides: icom-hv is the master copy, and the sibling
//! kernel project vendors it under `libs/icom/deskabi` with `tools/icom-sync`. The design is
//! notes/desk-radios.md section 3; notes/deskabi.md is the walk-through for
//! someone writing the kernel side. This comment is the reference.
//!
//! `no_std`, no dependencies, no allocation. Every multi-byte value is
//! **little endian** (the crate refuses to build for anything else), and
//! every shared structure is described below by byte offset, so a reader
//! with only this text can lay it out.
//!
//! # Version
//!
//! [`ABI_VERSION`] is 2 (2 added the park's exit codes, `State::Lost` and
//! `fault::NO_ACK`: [`park`]). Both hv's image header and the window's header
//! carry it; the kernel refuses to load an image whose version differs
//! ([`ImageHeader::parse`]), hv refuses a window whose version differs
//! ([`Window::hv_enter`], which leaves `state` = Faulted and `fault_kind` =
//! 1 in the window), and HELLO lets a Desk app check too. There is no
//! "compatible" range: equal or refused, by name. Nothing half works.
//!
//! **When to bump it.** Bump it in the same commit as any change that one
//! side could observe and the other was built without:
//! - any offset, size, field, or field meaning in the header, the image
//!   header, a ring's control lines, a seqlock view, a record (event,
//!   trace, tap), or a message head;
//! - the layout table's region list or order, or the counts the ABI fixes
//!   (8 channels, 4 links, 8 taps);
//! - any op number, argument, result, status code, flag or rule (which
//!   ops need a pause, the lease, what goes to scratch);
//! - any event kind, stop reason, trace kind, fault kind, guest region
//!   kind or state value, added or changed;
//! - a ring's discipline (who produces, what a full ring does).
//!
//! Do **not** bump it for:
//! - new field TLV tags or new field names in INSPECT, DEVICES and
//!   GET_SYSREGS output (readers skip unknown tags; that is what TLV is for);
//! - new stats names (the stats table is self-describing);
//! - different capacities in the layout table (it is data, checked at
//!   attach);
//! - anything inside one side that the window does not carry.
//!
//! The frozen fields never move in any version, so mismatches are always
//! detectable: window `magic` at 0x00, `abi` 0x08, `state` 0x40, `hv_abi`
//! 0x44, `fault_kind` 0x50; image `magic` at 8 and `abi` at 16.
//!
//! # Memory
//!
//! Per slot (slot s at 0x8000_0000 + s x 0x2000_0000): the hv image at +0
//! (32 MB), **the window at +0x200_0000 (16 MB)**, **the trace records at
//! +0x300_0000 (64 MB, 2^21 records)**, then guest RAM, flash and the rest
//! (notes/desk-radios.md section 2). Both sides map the window and the
//! trace Normal write-back, inner shareable, with the same MAIR encoding:
//! the cluster keeps them coherent and no cache maintenance is needed while
//! running. Apps get the window read-write and the trace read-only.
//!
//! # The hv image header (64 bytes at the image's first byte)
//!
//! | Off | Field | |
//! | --- | --- | --- |
//! | 0 | code [u32; 2] | branch over the header to the entry (the park jumps to byte 0) |
//! | 8 | magic | "IHVSLOT\0" |
//! | 16 | abi u32 | |
//! | 20 | header_size u32 | 64 |
//! | 24 | slot u32 | linked for this slot; 0xffff_ffff any |
//! | 28 | flags u32 | 0 |
//! | 32 | load_size u64 | bytes of the file copied to the slot base |
//! | 40 | mem_size u64 | bytes occupied running, at most 32 MB |
//! | 48 | radio [u8; 16] | NUL padded |
//!
//! # The window header (4096 bytes at window offset 0)
//!
//! W = who writes: K kernel, H hv. All fields are naturally aligned.
//!
//! | Off | Field | W | |
//! | --- | --- | --- | --- |
//! | 0x000 | magic u64 | K | "IHVDESK\0"; written last by `format` |
//! | 0x008 | abi u32 | K | |
//! | 0x00c | header_size u32 | K | 4096 |
//! | 0x010 | window_size u32 | K | |
//! | 0x014 | slot u32 | K | |
//! | 0x018 | radio [u8; 16] | K | NUL padded |
//! | 0x040 | state u32 | K, then H; K for Lost | [`State`]: 0 Parked, 1 Loading, 2 Running, 3 Paused, 4 Stopping, 5 Faulted, 6 Lost (the kernel gave the slot up: [`park`]) |
//! | 0x044 | hv_abi u32 | H | hv's version, written first thing at entry |
//! | 0x048 | heartbeat u64 | H | housekeeping ticks; stalls for 1 s = not responding |
//! | 0x050 | fault_kind u32 | H; K for 6 | `header::fault`: 1 ABI, 2 layout, 3 panic, 4 EL2 exception, 5 guest, 6 no acknowledgement from the park (the kernel) |
//! | 0x058 | fault_pc u64 | H | |
//! | 0x060 | fault_detail u64 | H | |
//! | 0x068 | eeprom_gen u64 | H | bumped each time the EEPROM image is written back |
//! | 0x070 | lease u32 | H | 0 free, 1 + n channel n, 0x100 GDB |
//! | 0x074 | debug_caps u32 | H | breakpoints, watchpoints << 8 |
//! | 0x080 | eeprom_saved u64 | K | the generation saved to the file |
//! | 0x0c0 | trace control line (64) | H | head u64, claim u64, cap u32 (see Flight rings) |
//! | 0x100 | slot_base u64 | K | config, written before START, read once by hv |
//! | 0x108 | runs_s u32 | K | 0 runs for ever |
//! | 0x10c | config_flags u32 | K | 0 |
//! | 0x110 | wall_ns u64 | K | UTC ns at counter value wall_cnt |
//! | 0x118 | wall_cnt u64 | K | |
//! | 0x120 | cnt_hz u64 | K | |
//! | 0x128 | trace_off u64 | K | trace records' offset from the slot base |
//! | 0x130 | trace_records u32 | K | a power of two |
//! | 0x140 | regions [8 x 24] | K | kind u32, id u32, off u64 (from slot base), len u64; kinds in `header::guest_region` |
//! | 0x200 | table [16 x 16] | K | the layout: off, stride, count, cap (u32 each); rows 13-15 zero |
//! | 0x300 | channels [8 x 8] | K, H | epoch u32 (K), served u32 (H) |
//! | 0x340 | tap_names [8 x 16] | H | NUL padded |
//!
//! Everything else in the page is reserved and zero.
//!
//! # The layout table (the standard one; [`Layout::standard`])
//!
//! Region i's item k is at `off + k x stride`. Rings: `cap` data bytes after
//! 128 bytes of control. The kernel may write other capacities; hv and apps
//! accept any table that passes [`Layout::check`], and copy it once.
//!
//! | Row | Region | off | stride | count | cap |
//! | --- | --- | --- | --- | --- | --- |
//! | 0 | Live seqlock | 0x1000 | 0x1000 | 1 | - |
//! | 1 | Stats seqlock | 0x2000 | 0x1000 | 1 | - |
//! | 2 | Lcd seqlock | 0x3000 | 0x1000 | 1 | - |
//! | 3 | Panel seqlock | 0x4000 | 0x1000 | 1 | - |
//! | 4 | Events (flight) | 0x5000 | 0x21000 | 1 | 4096 records |
//! | 5 | Log ring | 0x26000 | 0x11000 | 1 | 64 KB |
//! | 6 | Control requests | 0x37000 | 0x11000 | 8 | 64 KB |
//! | 7 | Control responses | 0xbf000 | 0x11000 | 8 | 64 KB |
//! | 8 | Links in (to hv) | 0x147000 | 0x41000 | 4 | 256 KB |
//! | 9 | Links out (from hv) | 0x24b000 | 0x11000 | 4 | 64 KB |
//! | 10 | Taps | 0x28f000 | 0x41000 | 8 | 256 KB |
//! | 11 | Speaker | 0x497000 | 0x21000 | 1 | 128 KB |
//! | 12 | Scratch | 0x4b8000 | 0x100000 | 1 | 1 MB, 128 KB per channel |
//!
//! The regions end at 0x5b8000; the rest of the 16 MB is free for later.
//! Links in index order: 0 fpctl, 1 CI-V (tcp 7300), 2 RF (7301), 3 GDB
//! (7304).
//!
//! # Rings ([`ring`])
//!
//! Single producer, single consumer. Control: +0 head u32, +4 dropped u32,
//! +8 aux u64 (producer's line); +64 tail u32, +72 aux u64 (consumer's
//! line); data at +128. Free-running indices, slot = index & (cap - 1),
//! fill = head - tail. Write data, then store head with release; read data
//! after loading head with acquire, then store tail with release. **hv
//! never waits**: a full ring drops (and counts in `dropped`) what hv
//! produces; requests and responses are never dropped, they wait for room.
//!
//! | Ring | Producer | Unit | aux |
//! | --- | --- | --- | --- |
//! | log | hv | bytes of text | - |
//! | control req/resp | app / hv | messages: len u32 then bytes | - |
//! | link in | kernel or app | bytes | producer aux: session << 32 \| mark |
//! | link out | hv | bytes | - |
//! | tap | hv | 16-byte records (`TapRecord`) | consumer aux: 1 = listening |
//! | speaker | hv | i16 samples | producer aux: rate \| channels << 32 (48000, 1) |
//!
//! A new client on a link: the kernel calls `new_session` on the in-ring
//! (hv skips older bytes) and clears the out-ring.
//!
//! # Flight rings ([`flight`]): events and trace
//!
//! One producer that never waits, any number of readers with their own
//! cursors. Control line: head u64 (records written), claim u64 (records
//! begun), cap u32. Records of 32 bytes in slot n & (cap - 1); bytes 8-11
//! of each are its number n as u32. A reader copies record n, fences, and
//! rereads claim: if claim > n + cap, the copy may be torn and it was
//! overtaken. Event format in [`event`], trace format in [`trace`].
//!
//! # Seqlocks ([`seqlock`])
//!
//! seq u32 (+0), reserved u32, then the view's u64 words. hv: seq odd,
//! words, seq even. Readers retry while odd or changed, and give up
//! ([`Torn`]) rather than hang on a wedged core. Views: [`Live`] (12
//! words), [`Stats`] (258), [`Lcd`] (14), [`Panel`] (5).
//!
//! # Control protocol ([`msg`], [`server`])
//!
//! One channel per client; the kernel hands channel n to an app by bumping
//! `channels[n].epoch`; the app sends nothing until hv copies it to
//! `served`, and then ignores any response already queued. hv serves the
//! rings at each housekeeping tick (and soon after SGI 9). Message heads,
//! ops and statuses are in [`msg`]; the rules every op obeys (paused-only,
//! the debug lease, MMIO only on request, scratch bounds) are enforced in
//! [`Server`], over a [`RadioTarget`]. [`fake::FakeRadio`] is a pretend
//! radio behind the same trait, for host tests on both sides.
//!
//! # TLV ([`tlv`])
//!
//! tag u16, len u16, value; unknown tags skipped. Named fields for
//! inspection, filters for TRACE_SET.
//!
//! # Doorbells
//!
//! SGI [`park::SGI_TO_RADIO`] (9) Desk to hv (wakes a WFI; hv serves the
//! rings). SGI [`park::SGI_TO_DESK`] (8) hv to core 0 when the events ring
//! gains records, at most once a millisecond; the kernel wakes the slot's
//! waiters. Neither carries data: everything is in the window. Both are
//! sent to one named core, never broadcast.
//!
//! # The slot map ([`slot`])
//!
//! Where a slot sits in physical memory, and where its parts (the image,
//! the window, the trace, the guest's regions) sit inside it: the one
//! definition the kernel places slots from and hv's build is linked for.

#![cfg_attr(not(test), no_std)]

pub mod client;
pub mod event;
pub mod fake;
pub mod flight;
pub mod header;
pub mod layout;
pub mod msg;
pub mod park;
pub mod ring;
pub mod seqlock;
pub mod server;
pub mod slot;
pub mod tlv;
pub mod trace;
pub mod window;

pub use client::{Client, ClientError};
pub use event::{Event, StopReason};
pub use flight::{Flight, Read};
pub use header::{AbiError, Config, Header, ImageHeader, State};
pub use layout::{Layout, Link, Region};
pub use msg::{Lease, Regs, Request, Response, Space, Status, op};
pub use ring::Ring;
pub use seqlock::{Lcd, Live, Panel, Plane, Seq, Stats, Torn};
pub use server::{RadioTarget, Server, TargetEvent, Translation};
pub use trace::{TraceFilter, TraceRecord};
pub use window::{Init, Window};

pub const ABI_VERSION: u32 = 2;

#[cfg(not(target_endian = "little"))]
compile_error!("the desk ABI is little endian");

#[cfg(test)]
mod tests;
