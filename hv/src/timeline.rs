//! IC-9700 boot timeline in guest time: from the chip's reset (power-on or
//! the last WDT restart) to the main image, the first picture and the first
//! receive audio. boottimes.rs records host wall time for the card's boot
//! page; this is the radio's own clock, the number a fast-boot design (the
//! V1 SD loader, 24 Dec 2026) is judged by and a number that does not move
//! with the host's load. Observes only.
//!
//! "First receive audio" is two moments, because the radio can be ready to
//! play before there is anything to hear: `rx_stream` is the first word the
//! FPGA's DR_AF stream (SSIF0) hands the CPU, the receive chain running end
//! to end; `speaker` is the first moment MAIN or SUB has its audio gate open
//! with a nonzero AF level, the earliest a station could be heard.
use super::*;
use core::sync::atomic::{AtomicU64, Ordering::Relaxed};

const NONE: u64 = u64::MAX;
static BOOT: AtomicU64 = AtomicU64::new(0);
static MAIN: AtomicU64 = AtomicU64::new(NONE);
static PICTURE: AtomicU64 = AtomicU64::new(NONE);
static RX_STREAM: AtomicU64 = AtomicU64::new(NONE);
static SPEAKER: AtomicU64 = AtomicU64::new(NONE);

/// A chip reset at guest time `ns`: the timeline starts again.
pub fn restart(ns: u64) {
    BOOT.store(ns, Relaxed);
    for m in [&MAIN, &PICTURE, &RX_STREAM, &SPEAKER] { m.store(NONE, Relaxed); }
}

fn first(m: &AtomicU64, ns: u64) {
    if m.load(Relaxed) == NONE { m.store(ns, Relaxed); }
}
pub fn main_image(ns: u64) { first(&MAIN, ns); }
pub fn picture(ns: u64) { first(&PICTURE, ns); }

/// From the housekeeping tick.
pub fn audio(ns: u64, a: &crate::radio::audio::FpgaAudio) {
    if RX_STREAM.load(Relaxed) == NONE && a.rx_words[0] != 0 { RX_STREAM.store(ns, Relaxed); }
    if SPEAKER.load(Relaxed) == NONE
        && [crate::radio::audio::MAIN, crate::radio::audio::SUB].iter().any(|&rx| a.gate(rx) && a.af(rx) != 0) {
        SPEAKER.store(ns, Relaxed);
    }
}

pub fn report() {
    let boot = BOOT.load(Relaxed);
    let ms = |m: &AtomicU64| match m.load(Relaxed) {
        NONE => -1i64,
        ns => (ns.saturating_sub(boot) / 1_000_000) as i64,
    };
    println!("icom-hv: boot-timeline (guest ms from reset, -1 never): main image {}, first picture {}, receive audio stream {}, speaker open {}",
             ms(&MAIN), ms(&PICTURE), ms(&RX_STREAM), ms(&SPEAKER));
}
