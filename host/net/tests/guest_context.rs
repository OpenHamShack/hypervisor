//! Production clock and SDR bridges with two host-installed contexts.
//! TPIDR_EL2 itself is not executed here; the selector is thread-local.
#![cfg(feature = "usb-gps")]
use core::cell::{Cell, RefCell, UnsafeCell};
use core::sync::atomic::Ordering;
use hv_core::{
    guest::GuestRam,
    guestclock::GuestClock,
    mmio::{BusMap, Ctx, GuestMem},
};
use ic7300::board::Board;
use parts::iq::{Calibration, Chain, Mode};

#[path = "../src/iq/frames.rs"]
mod frames;
#[path = "../../../hv/src/netlink_gps.rs"]
mod gps_bridge;
#[path = "../../../hv/src/netclock.rs"]
mod netclock;

struct Vm {
    board: Box<Board>,
    freq: u64,
    clock: GuestClock,
}
struct Guest {
    netclock: UnsafeCell<netclock::State>,
    gps: UnsafeCell<gps_bridge::State>,
    vm: UnsafeCell<Vm>,
    memory: GuestRam<'static>,
    speaker: hv_core::pcm::Ring<4096>,
}
thread_local! {
    static CURRENT: Cell<*const Guest> = const { Cell::new(core::ptr::null()) };
    static FRAMES: RefCell<Vec<u8>> = const { RefCell::new(Vec::new()) };
}
fn guest() -> &'static Guest {
    CURRENT.with(|p| {
        assert!(!p.get().is_null());
        unsafe { &*p.get() }
    })
}
fn install(g: &'static Guest) {
    CURRENT.with(|p| p.set(g));
}
fn guest_ns(vm: &Vm, t: u64) -> u64 {
    vm.clock.ns(t)
}
mod uart {
    pub fn print_line(_: core::fmt::Arguments<'_>) {}
}
fn frame(kind: u8, bytes: &[u8]) {
    FRAMES.with_borrow_mut(|out| {
        out.extend_from_slice(&[b'R', b'F', kind, 0]);
        out.extend_from_slice(&(bytes.len() as u32).to_le_bytes());
        out.extend_from_slice(bytes);
    });
}
fn new_guest(entry: u64) -> &'static Guest {
    let ram = Box::leak(vec![0; 4096].into_boxed_slice());
    let memory = unsafe {
        GuestRam::new(
            BusMap {
                ram: (ic7300::SMETER_CAL & !4095, 4096, ram.as_mut_ptr() as u64),
                flash: (rza1::map::FLASH0_BASE, 0, 0),
                ext: &[],
                ext_pa: 0,
                ext_align: hv_core::stage2::BLOCK,
            },
            &[],
        )
    };
    let mut clock = GuestClock::new(54_000_000, 54_000_000);
    clock.t_entry = entry;
    let g = Box::leak(Box::new(Guest {
        netclock: UnsafeCell::new(netclock::State::new()),
        gps: UnsafeCell::new(gps_bridge::State::new()),
        vm: UnsafeCell::new(Vm {
            board: Box::new(Board::new(&[], 0, &[])),
            freq: 54_000_000,
            clock,
        }),
        memory,
        speaker: hv_core::pcm::Ring::new(),
    }));
    unsafe { &mut *g.vm.get() }.board.set_speaker(&g.speaker);
    g
}
fn tick(t: u64) {
    netclock::tick(unsafe { &mut *guest().vm.get() }, t);
}
fn cal(g: &Guest) -> [u8; 6] {
    let mut value = [0; 6];
    let mut mem = g.memory;
    mem.read(ic7300::SMETER_CAL, &mut value).unwrap();
    value
}

#[test]
fn gps_clock_offsets_and_mtu_read_write_hazard_follow_installed_guest() {
    use bcm2710_net::{
        gps::{Clock, Snapshot},
        sntp::{WALL_OFFSET_US, WALL_SETS},
    };
    let (a, b) = (new_guest(0), new_guest(27_000_000));
    let unix = 1_795_564_800i64;
    let snap = Snapshot {
        connected: true,
        fix: true,
        utc_us: Some(unix * 1_000_000),
        time_at_us: 1_000_000,
        ..Snapshot::EMPTY
    };
    let wall = Clock::new().gps(1_000_000, &snap).unwrap();
    WALL_OFFSET_US.store((wall - 1_000_000) as u64, Ordering::Relaxed);
    WALL_SETS.store(1, Ordering::Release);
    for g in [a, b] {
        install(g);
        tick(54_000_000);
        let vm = unsafe { &mut *g.vm.get() };
        assert_eq!(vm.board.rtc().unix_time(vm.clock.ns(54_000_000)), unix);
    }
    // The radio sets its own local offset. Only this context retains it.
    install(a);
    let vm = unsafe { &mut *a.vm.get() };
    vm.board.rtc().set_unix_ns(
        vm.clock.ns(54_000_000),
        (unix + 3600) as i128 * 1_000_000_000,
    );
    vm.board.rtc().writes += 1;
    tick(54_000_000);
    WALL_SETS.store(2, Ordering::Release);
    for (g, offset) in [(b, 0), (a, 3600)] {
        install(g);
        tick(108_000_000);
        let vm = unsafe { &mut *g.vm.get() };
        assert_eq!(
            vm.board.rtc().unix_time(vm.clock.ns(108_000_000)),
            unix + 1 + offset
        );
    }
    // GPS work between an MTU2 TSR read and write cannot erase a new flag.
    install(a);
    let mut mem = guest().memory;
    let base = rza1::map::MTU2_BASE;
    let tsr = {
        let vm = unsafe { &mut *a.vm.get() };
        for (off, size, value) in [
            (0x200, 1, 0),
            (0x218, 2, 8000),
            (0x21a, 2, 8010),
            (0x208, 1, 3),
            (0x280, 1, 0x40),
        ] {
            vm.board
                .write(&Ctx { now_ns: 0 }, base + off, size, value, &mut mem);
        }
        vm.board
            .read(&Ctx { now_ns: 250_100 }, base + 0x22c, 1, &mut mem)
            .unwrap()
            .0
    };
    assert_eq!(tsr & 3, 1);
    WALL_SETS.store(3, Ordering::Release);
    tick(108_000_000);
    let vm = unsafe { &mut *a.vm.get() };
    vm.board.write(
        &Ctx { now_ns: 251_100 },
        base + 0x22c,
        1,
        tsr & !1,
        &mut mem,
    );
    assert_eq!(
        vm.board
            .read(&Ctx { now_ns: 251_100 }, base + 0x22c, 1, &mut mem)
            .unwrap()
            .0
            & 3,
        2
    );
    let other = unsafe { &mut *b.vm.get() };
    assert_eq!(
        other
            .board
            .read(
                &Ctx { now_ns: 251_100 },
                base + 0x22c,
                1,
                &mut b.memory.clone()
            )
            .unwrap()
            .0
            & 3,
        0
    );
}

#[test]
fn gps_snapshot_cursors_are_owned_and_restart_replays_the_current_fix() {
    use bcm2710_net::{
        gps::{Shared, Snapshot},
        links::Link,
    };
    let (a, b) = (new_guest(0), new_guest(0));
    let source = Shared::new();
    source.publish(Snapshot {
        connected: true,
        fix: true,
        used: 8,
        ..Snapshot::EMPTY
    });
    for g in [a, b] {
        install(g);
        let state = unsafe { &mut *guest().gps.get() };
        assert_eq!(state.snapshot(&source).unwrap().used, 8);
        assert!(state.snapshot(&source).is_none());
    }
    install(a);
    unsafe { *guest().gps.get() = gps_bridge::State::new() };
    assert_eq!(
        unsafe { &mut *guest().gps.get() }
            .snapshot(&source)
            .unwrap()
            .used,
        8
    );
    assert!(unsafe { &mut *b.gps.get() }.snapshot(&source).is_none());
    // The physical DATA endpoint still serves guest 0. Replug skips backlog.
    let raw = Link::new();
    raw.to_radio.push(b"stale");
    raw.connected();
    raw.to_radio.push(b"first");
    let mut out = [0; 16];
    let state = unsafe { &mut *guest().gps.get() };
    assert_eq!(state.raw(&raw, &mut out), 5);
    assert_eq!(&out[..5], b"first");
    raw.to_radio.push(b"old");
    raw.disconnected();
    raw.connected();
    raw.to_radio.push(b"new");
    assert_eq!(state.raw(&raw, &mut out), 3);
    assert_eq!(&out[..3], b"new");
}

fn chain_frames(amplitude: f64, tone_hz: f64) -> Vec<u8> {
    FRAMES.with_borrow_mut(Vec::clear);
    let mut chain = Chain::<512, 512>::new(48_000, 14_100_000);
    chain.tune(14_100_000, Mode::Usb);
    let mut adapter = frames::Frames {
        send: true,
        calibration: Calibration::RELATIVE,
    };
    // Supply enough audio to pass the receiver's normal startup buffering.
    for n in 0..16384 {
        let phase = n as f64 * core::f64::consts::TAU * tone_hz / 48_000.0;
        chain.receive(
            [
                (amplitude * phase.cos()) as i32,
                (amplitude * phase.sin()) as i32,
            ],
            &mut adapter,
        );
    }
    chain.finish(&mut adapter);
    FRAMES.with_borrow_mut(core::mem::take)
}
fn feed(bytes: &[u8]) {
    let g = guest();
    let vm = unsafe { &mut *g.vm.get() };
    vm.board
        .rf_feed(&Ctx { now_ns: 0 }, bytes, &mut g.memory.clone());
}
#[test]
fn chain_frames_parser_memory_and_speaker_do_not_cross_guest_contexts() {
    let (a, b) = (new_guest(0), new_guest(0));
    let first = chain_frames(12_000.0, 1500.0);
    let second = chain_frames(3_000.0, 2250.0);
    install(a);
    feed(&first[..6]);
    install(b);
    feed(&second);
    assert_eq!(cal(a), [0; 6]);
    assert_ne!(cal(b), [0; 6]);
    assert!(!unsafe { &*a.vm.get() }.board.parts.dsp.audio.rf_live());
    assert!(unsafe { &*b.vm.get() }.board.parts.dsp.audio.rf_live());
    install(a);
    feed(&first[6..]);
    assert_eq!(cal(a), cal(b));
    // Drive the firmware's SSIF read path, including AF and the real sink.
    let mut words = [0; 4096];
    let mut p = [0; 256];
    p[0] = (1 << 22) | 0x400; // RX enabled and squelch open
    p[0x27] = 0x8000; // Nonzero receive level, independent of AF
    p[0x42] = 255;
    unsafe { &mut *a.vm.get() }
        .board
        .parts
        .dsp
        .audio
        .rx_block(&p, 0, 0, 2, &mut words);
    assert!(!a.speaker.is_empty());
    assert!(b.speaker.is_empty());
    install(b);
    unsafe { &mut *b.vm.get() }
        .board
        .parts
        .dsp
        .audio
        .rx_block(&p, 0, 0, 2, &mut words);
    let (mut loud, mut quiet) = ([0; 4096], [0; 4096]);
    let na = a.speaker.pop(&mut loud);
    let nb = b.speaker.pop(&mut quiet);
    assert_eq!(na, nb);
    let peak = |x: &[i16]| x.iter().map(|&v| (v as i32).abs()).max().unwrap();
    // Each context must produce its own nonzero waveform.
    assert!(peak(&loud[..na]) > 0);
    assert!(peak(&quiet[..nb]) > 0);
    assert_ne!(&loud[..na], &quiet[..nb]);
    unsafe { &mut *b.vm.get() }.board.rf_disconnect();
    assert!(!unsafe { &*b.vm.get() }.board.parts.dsp.audio.rf_live());
    assert!(unsafe { &*a.vm.get() }.board.parts.dsp.audio.rf_live());
}
