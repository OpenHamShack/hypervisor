//! Host-only bridge: Unicorn executes instructions; the production Rust
//! Board handles every device access and DMA against the same memory.
use hv_core::mmio::{Ctx, GuestMem};
use hv_core::pcm::Ring;
use ic705::board::Board;
use ic705::receive::{POINTS, Receive};
use parts::iq::{Chain, Mode, ScopeConfig, Tuning};
use std::slice;
#[path = "../../../crates/parts/tests/support/dstar.rs"]
mod dv_fixture;

struct Memory {
    ram: *mut u8,
    flash: *mut u8,
}
impl Memory {
    fn at(&self, a: u32, n: usize, write: bool) -> Result<*mut u8, ()> {
        for (base, size, p, ro) in [
            (0x20000000, 10 << 20, self.ram, false),
            (0x18000000, 16 << 20, self.flash, true),
        ] {
            if let Some(off) = a.checked_sub(base) {
                if off as usize + n <= size && (!ro || !write) {
                    return Ok(unsafe { p.add(off as usize) });
                }
            }
        }
        Err(())
    }
}
impl GuestMem for Memory {
    fn read(&mut self, a: u32, out: &mut [u8]) -> Result<(), ()> {
        unsafe {
            out.copy_from_slice(slice::from_raw_parts(
                self.at(a, out.len(), false)?,
                out.len(),
            ))
        };
        Ok(())
    }
    fn write(&mut self, a: u32, data: &[u8]) -> Result<(), ()> {
        unsafe {
            slice::from_raw_parts_mut(self.at(a, data.len(), true)?, data.len())
                .copy_from_slice(data)
        };
        Ok(())
    }
}
#[path = "firmware_host/native.rs"]
mod native;

struct Host {
    clock: native::Clock,
    cpu: Option<native::Api>,
    regions: Vec<Box<native::Region>>,
    board: Board,
    mem: Memory,
    chain: Chain<2048, POINTS>,
    sample: u64,
    input_at: u64,
    enabled: bool,
    dv_input: Option<(Vec<[i32; 2]>, usize)>,
    tuning: input::civ::Tuning,
    speaker: &'static Ring<131072>,
}

#[unsafe(no_mangle)]
extern "C" fn model_new(ram: *mut u8, flash: *mut u8, aux: *mut u8) -> *mut Host {
    new_host(ram, flash, aux, &[])
}

/// A CPU restart keeps the board's nonvolatile settings, including RX history.
/// The caller supplies an actual previous EEPROM capture, never seeded RX data.
#[unsafe(no_mangle)]
unsafe extern "C" fn model_new_with_eeprom(
    ram: *mut u8,
    flash: *mut u8,
    aux: *mut u8,
    eeprom: *const u8,
    len: usize,
) -> *mut Host {
    new_host(ram, flash, aux, unsafe {
        slice::from_raw_parts(eeprom, len)
    })
}

fn new_host(ram: *mut u8, flash: *mut u8, aux: *mut u8, eeprom: &[u8]) -> *mut Host {
    let speaker = Box::leak(Box::new(Ring::new()));
    let mut board = Board::new(
        eeprom,
        1_795_355_158,
        &[unsafe { slice::from_raw_parts(aux, 2 << 20) }],
    );
    board.set_speaker(speaker);
    Box::into_raw(Box::new(Host {
        clock: native::Clock::default(),
        cpu: None,
        regions: Vec::new(),
        chain: Chain::new(48_000, 14_100_000),
        sample: 0,
        input_at: 0,
        enabled: false,
        dv_input: None,
        tuning: input::civ::Tuning::new(),
        speaker,
        board,
        mem: Memory { ram, flash },
    }))
}

/// Read the physical EEPROM halves in device order, without mutating the guest.
#[unsafe(no_mangle)]
unsafe extern "C" fn model_eeprom(h: *mut Host, out: *mut u8, len: usize) -> usize {
    let eeprom = &unsafe { &*h }.board.parts.eeprom;
    let needed = ic705::board::EEPROM_BYTES;
    if len >= needed {
        let out = unsafe { slice::from_raw_parts_mut(out, needed) };
        for (dst, half) in out.chunks_mut(parts::eeprom_set::HALF).zip(&eeprom.half) {
            dst.copy_from_slice(half.contents());
        }
    }
    needed
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_free(h: *mut Host) {
    unsafe { drop(Box::from_raw(h)) };
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_read(h: *mut Host, ns: u64, addr: u32, size: u8) -> u32 {
    let h = unsafe { &mut *h };
    h.board
        .read(&Ctx { now_ns: ns }, addr, size, &mut h.mem)
        .map_or(0, |r| r.0)
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_write(h: *mut Host, ns: u64, addr: u32, size: u8, value: u32) {
    let h = unsafe { &mut *h };
    h.board
        .write(&Ctx { now_ns: ns }, addr, size, value, &mut h.mem);
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_tick(h: *mut Host, ns: u64) -> bool {
    let h = unsafe { &mut *h };
    if h.enabled && ns >= h.input_at {
        h.input_at = ns + 10_000_000;
        let hz = h
            .tuning
            .hz
            .unwrap_or(h.board.parts.ifdsp.frequency.unwrap_or(14_100_000) as u64);
        let d = &h.board.parts.ifdsp;
        h.chain.configure(Tuning {
            hz: hz as i64,
            mode: Mode::civ(h.tuning.mode.unwrap_or(1)),
            scope: ScopeConfig::new(
                hz as i64 + d.scope_offset as i64,
                ((d.scope_word >> 8) & 1023).max(1) * 1000,
            ),
        });
        let p = &mut h.board.parts;
        let mut adapter = Receive {
            dsp: &mut p.ifdsp,
            dv: &mut p.dv,
            audio: &mut p.audio,
        };
        adapter.calibration_from(&mut h.mem);
        for _ in 0..480 {
            let a = std::f64::consts::TAU * h.sample as f64 / 48000.0;
            let raw = if let Some((iq, pos)) = h.dv_input.as_mut() {
                let sample = iq.get(*pos).copied().unwrap_or([0, 0]);
                *pos += 1;
                sample
            } else {
                [
                    (4000.0 * ((a * 750.0).cos() + 0.6 * (a * 2250.0).cos())) as i32,
                    (4000.0 * ((a * 750.0).sin() + 0.6 * (a * 2250.0).sin())) as i32,
                ]
            };
            h.chain.receive(raw, &mut adapter);
            h.sample += 1;
        }
        h.chain.finish(&mut adapter);
        if h.dv_input
            .as_ref()
            .is_some_and(|(iq, pos)| *pos >= iq.len())
        {
            // Same adapter boundary as an RF disconnect; never insert an end
            // pattern into the deliberately truncated loss fixture.
            parts::rflink::RfSink::off(&mut adapter);
            h.enabled = false;
        }
    }
    h.board.run_due(&Ctx { now_ns: ns }, &mut h.mem);
    h.clock.irq = u32::from(h.board.irq_line());
    h.clock.next_ns = h.board.next_event_ns().unwrap_or(u64::MAX);
    h.board.irq_line()
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_next(h: *mut Host) -> u64 {
    unsafe { &mut *h }.board.next_event_ns().unwrap_or(u64::MAX)
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_irq(h: *mut Host) -> bool {
    unsafe { &mut *h }.board.irq_line()
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_civ(h: *mut Host, p: *const u8, n: usize) -> usize {
    unsafe { &mut *h }
        .board
        .civ_feed(unsafe { slice::from_raw_parts(p, n) })
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_civ_take(h: *mut Host) -> i32 {
    let h = unsafe { &mut *h };
    h.board.civ_take().map_or(-1, |b| {
        h.tuning.feed(b, 0xa4);
        b as i32
    })
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_enable(h: *mut Host) {
    unsafe { &mut *h }.enabled = true;
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_pcm(h: *mut Host, p: *mut i16, n: usize) -> usize {
    unsafe { &mut *h }
        .speaker
        .pop(unsafe { slice::from_raw_parts_mut(p, n) })
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_stat(h: *mut Host, which: u32) -> u64 {
    let h = unsafe { &mut *h };
    let p = &h.board.parts;
    match which {
        0 => p.ifdsp.frequency.unwrap_or(0) as u64,
        1 => p.audio.speaker().0,
        2 => p.ifdsp.level as u64,
        3 => p.audio.scope.rows,
        4 => p.ifdsp.af_word as u64,
        5 => p.ifdsp.rx_word as u64,
        6 => p.ifdsp.scope_word as u64,
        7 => h.sample,
        8 => h.tuning.hz.unwrap_or(0),
        9 => h.tuning.mode.unwrap_or(0xff) as u64,
        10 => p.dv.rx_headers,
        11 => p.dv.rx_frames,
        12 => p.dv.rx_ends,
        13 => p.dv.dropped,
        14 => {
            p.dv.operating
                .iter()
                .enumerate()
                .fold(0, |v, (i, b)| v | ((*b as u64) << (8 * i)))
        }
        15 => u64::from(p.dv.receiver.active()),
        16 => u64::from(
            h.dv_input
                .as_ref()
                .is_some_and(|(iq, pos)| *pos >= iq.len()),
        ),
        20 => h.board.soc.dev.vdc5.scanout().layers[2].map_or(0, |l| l.addr as u64),
        21 => h.board.soc.dev.vdc5.scanout().layers[2].map_or(0, |l| l.stride as u64),
        30 => p.ifdsp.commands,
        31 => p.ifdsp.polls,
        32 => p.ifdsp.replies,
        33 => p.flash.clocked,
        34 => p.flash.reads,
        35 => u64::from(p.flash.releases),
        36 => u64::from(p.flash.pauses),
        37 => u64::from(p.flash.dsp_running()),
        38 => u64::from(p.flash.conf_done()),
        _ => 0,
    }
}
#[unsafe(no_mangle)]
unsafe extern "C" fn model_scope_key(h: *mut Host, ns: u64, down: bool) {
    let h = unsafe { &mut *h };
    h.board.parts.sub.key(ns, 8, down);
}

/// Host fixture enters through the same I/Q Chain as file playback.
#[unsafe(no_mangle)]
unsafe extern "C" fn model_dv_enable(h: *mut Host) {
    unsafe { model_dv_start(h, false) };
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_dv_start(h: *mut Host, loss: bool) {
    let h = unsafe { &mut *h };
    h.dv_input = Some((dv_fixture::acceptance_iq(loss), 0));
    h.chain = Chain::new(dv_fixture::RATE, dv_fixture::CENTRE);
    h.input_at = 0;
    h.enabled = true;
}

/// Native receive acceptance uses only these non-keying panel controls.
#[unsafe(no_mangle)]
unsafe extern "C" fn model_panel_key(h: *mut Host, ns: u64, key: u8, down: bool) -> bool {
    if !matches!(key, 3 | 8 | 9 | 10) {
        return false;
    }
    unsafe { &mut *h }
        .board
        .parts
        .sub
        .key(ns, usize::from(key), down);
    true
}

#[unsafe(no_mangle)]
unsafe extern "C" fn model_touch(h: *mut Host, ns: u64, x: i32, y: i32, down: bool) {
    unsafe { &mut *h }
        .board
        .parts
        .touch
        .set(ns, down.then_some((x, y)));
}
