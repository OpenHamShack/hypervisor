use gdbstub::{
    packet::{Decoder, Event, Out, Writer},
    regs::Regs,
    stub::{Action, Kind, Session, Stop, Target},
};
use icom_hv_desktop::rsp::{self, Breakpoint, Rsp};
use std::{
    cell::RefCell,
    collections::VecDeque,
    io::{self, Read, Write},
    rc::Rc,
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
    },
};

struct Wire(VecDeque<u8>);
impl Out for Wire {
    fn put(&mut self, bytes: &[u8]) {
        self.0.extend(bytes);
    }
}
struct Guest {
    regs: Regs,
    memory: Vec<u8>,
    bps: Vec<(Kind, u32, u32)>,
    monitors: Vec<String>,
}
impl Guest {
    fn new() -> Self {
        let mut regs = Regs::default();
        for i in 0..16 {
            regs.r[i] = 0x10203040 + i as u32;
        }
        regs.r[15] = 0x20000020;
        regs.cpsr = 0x60000033;
        for i in 0..32 {
            regs.d[i] = 0x0102030405060708 + i as u64;
        }
        regs.fpscr = 0xa1b2c3d4;
        Self {
            regs,
            memory: (0..8192).map(|i| (i % 251) as u8).collect(),
            bps: Vec::new(),
            monitors: Vec::new(),
        }
    }
}
impl Target for Guest {
    fn regs(&mut self) -> Regs {
        self.regs
    }
    fn set_regs(&mut self, _: &Regs) {
        panic!("desktop must never write registers");
    }
    fn read_mem(&mut self, address: u32, bytes: &mut [u8]) -> Result<(), ()> {
        let offset = address.checked_sub(0x20000000).ok_or(())? as usize;
        let part = self.memory.get(offset..offset + bytes.len()).ok_or(())?;
        bytes.copy_from_slice(part);
        Ok(())
    }
    fn write_mem(&mut self, _: u32, _: &[u8]) -> Result<(), ()> {
        panic!("desktop must never write memory");
    }
    fn insert(&mut self, kind: Kind, address: u32, size: u32) -> Result<(), ()> {
        assert_eq!(kind, Kind::Sw);
        if self.bps.len() == 6 {
            return Err(());
        }
        self.bps.push((kind, address, size));
        Ok(())
    }
    fn remove(&mut self, kind: Kind, address: u32, size: u32) -> Result<(), ()> {
        let i = self
            .bps
            .iter()
            .position(|v| *v == (kind, address, size))
            .ok_or(())?;
        self.bps.remove(i);
        Ok(())
    }
    fn monitor(&mut self, cmd: &str, out: &mut dyn core::fmt::Write) {
        assert!(matches!(cmd, "mmio off" | "addr va"));
        self.monitors.push(cmd.into());
        let _ = writeln!(out, "{cmd}: selected");
    }
}
struct State {
    session: Session,
    guest: Guest,
    wire: Wire,
    observed: Decoder,
    commands: Vec<String>,
    running: bool,
    raw: Vec<u8>,
    nack_next: bool,
}
struct Fake(Rc<RefCell<State>>);
impl Write for Fake {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        let mut state = self.0.borrow_mut();
        state.raw.extend_from_slice(bytes);
        if state.nack_next && bytes.starts_with(b"$") {
            state.nack_next = false;
            state.wire.0.push_back(b'-');
            return Ok(bytes.len());
        }
        let State {
            session,
            guest,
            wire,
            observed,
            commands,
            running,
            ..
        } = &mut *state;
        for &byte in bytes {
            if observed.feed(byte) == Some(Event::Packet) {
                commands.push(String::from_utf8_lossy(observed.packet()).into_owned());
            }
            match session.byte(byte, guest, wire) {
                Action::Run { run, step, halt } => {
                    assert_eq!((run | step | halt) & !1, 0, "one-guest fixture");
                    if run & 1 != 0 {
                        *running = true;
                    }
                    if step & 1 != 0 {
                        guest.regs.r[15] += if guest.regs.cpsr & 0x20 != 0 { 2 } else { 4 };
                        session.report(Stop::Step, guest, wire);
                        *running = false;
                    }
                    if halt & 1 != 0 {
                        session.report(Stop::Interrupt, guest, wire);
                        *running = false;
                    }
                }
                Action::Continue => *running = true,
                Action::Step => {
                    guest.regs.r[15] += if guest.regs.cpsr & 0x20 != 0 { 2 } else { 4 };
                    session.report(Stop::Step, guest, wire);
                    *running = false;
                }
                Action::Interrupt => {
                    session.report(Stop::Interrupt, guest, wire);
                    *running = false;
                }
                Action::Detach => {
                    guest.bps.clear();
                    *running = true;
                }
                Action::None => {}
            }
        }
        Ok(bytes.len())
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}
impl Read for Fake {
    fn read(&mut self, bytes: &mut [u8]) -> io::Result<usize> {
        if let Some(b) = self.0.borrow_mut().wire.0.pop_front() {
            bytes[0] = b;
            Ok(1)
        } else {
            Err(io::Error::new(io::ErrorKind::WouldBlock, "idle fake"))
        }
    }
}
fn fake() -> (Rsp<Fake>, Rc<RefCell<State>>) {
    let state = Rc::new(RefCell::new(State {
        session: Session::new(),
        guest: Guest::new(),
        wire: Wire(VecDeque::new()),
        observed: Decoder::new(),
        commands: Vec::new(),
        running: false,
        raw: Vec::new(),
        nack_next: false,
    }));
    (
        Rsp::new(Fake(state.clone()), Arc::new(AtomicBool::new(false))),
        state,
    )
}

#[test]
fn framing_golden_checksums_escaping_bad_checksum_and_partial_packets() {
    assert_eq!(rsp::frame(b"g"), b"$g#67");
    assert_eq!(rsp::frame(b"m0,4"), b"$m0,4#fd");
    assert_eq!(rsp::frame(b"#$}*"), b"$}\x03}\x04}]}\x0a#62");
    let (mut client, state) = fake();
    state.borrow_mut().wire.0.extend(b"$g#68".iter().copied());
    assert_eq!(client.poll().unwrap(), None); // sends NACK; no corrupt payload escapes
    assert_eq!(state.borrow().raw, b"-");
    state.borrow_mut().wire.0.extend(b"$m0".iter().copied());
    assert_eq!(client.poll().unwrap(), None);
    state.borrow_mut().wire.0.extend(b",4#fd".iter().copied());
    assert_eq!(client.poll().unwrap(), Some(b"m0,4".to_vec()));
    assert_eq!(state.borrow().raw, b"-+");
    state.borrow_mut().wire.0.extend(rsp::frame(b"#$}*"));
    assert_eq!(client.poll().unwrap(), Some(b"#$}*".to_vec()));
}

#[test]
fn register_packet_has_no_historic_fpa_gap_and_rejects_wrong_layouts() {
    let guest = Guest::new();
    let mut wire = Wire(VecDeque::new());
    let mut writer = Writer::new(&mut wire);
    guest.regs.write_g(&mut writer);
    writer.finish();
    let wire: Vec<_> = wire.0.into();
    let payload = &wire[1..wire.len() - 3];
    let parsed = rsp::registers(payload).unwrap();
    assert_eq!(parsed, guest.regs);
    assert_eq!(&payload[15 * 8..17 * 8], b"2000002033000060");
    assert_eq!(parsed.d[0], 0x0102030405060708);
    assert_eq!(parsed.d[31], 0x0102030405060727);
    for bad in [&payload[..payload.len() - 2], &[b'x'; 656][..]] {
        assert!(rsp::registers(bad).is_err());
    }
}

#[test]
fn attach_breakpoint_set_clear_refusal_and_detach_round_trip_the_stub() {
    let (mut client, state) = fake();
    assert!(rsp::is_stop(&client.attach().unwrap()));
    assert_eq!(state.borrow().guest.monitors, ["mmio off", "addr va"]);
    assert_eq!(client.read_registers().unwrap(), state.borrow().guest.regs);
    for (i, kind) in [2, 3, 4, 4, 4, 4].into_iter().enumerate() {
        client
            .breakpoint(
                Breakpoint::new(0x20000000 + i as u32 * 4, kind).unwrap(),
                true,
            )
            .unwrap();
    }
    let seventh = Breakpoint::new(0x20000100, 4).unwrap();
    assert!(
        client
            .breakpoint(seventh, true)
            .unwrap_err()
            .to_string()
            .contains("E01")
    );
    assert_eq!(state.borrow().guest.bps.len(), 6);
    client
        .breakpoint(Breakpoint::new(0x20000004, 3).unwrap(), false)
        .unwrap();
    assert_eq!(state.borrow().guest.bps.len(), 5);
    {
        let state = state.borrow();
        assert!(state.commands.iter().any(|s| s == "Z0,20000004,3"));
        assert!(state.commands.iter().any(|s| s == "z0,20000004,3"));
    }
    client.detach().unwrap();
    assert!(state.borrow().guest.bps.is_empty());
}

#[test]
fn nack_retransmits_the_last_request_and_detach_handles_an_outstanding_stop() {
    let (mut client, state) = fake();
    client.attach().unwrap();
    state.borrow_mut().nack_next = true;
    assert_eq!(client.read_registers().unwrap(), state.borrow().guest.regs);
    assert!(
        state
            .borrow()
            .raw
            .windows(5)
            .filter(|w| *w == b"$g#67")
            .count()
            == 2
    );
    client.resume(true).unwrap(); // step stop is still queued when closing
    client.detach().unwrap();
    assert!(state.borrow().running);
}

#[test]
fn continue_halt_step_and_detach_run_without_waiting_for_a_continue_reply() {
    let (mut client, state) = fake();
    client.attach().unwrap();
    let pc = client.read_registers().unwrap().r[15];
    client.resume(false).unwrap();
    assert!(client.running);
    assert!(state.borrow().running);
    assert!(client.read_registers().is_err());
    client.interrupt().unwrap();
    let stop = client.poll().unwrap().unwrap();
    client.stopped(&stop).unwrap();
    assert!(stop.starts_with(b"T02"));
    assert!(!client.running);
    client.resume(true).unwrap();
    let stop = client.poll().unwrap().unwrap();
    client.stopped(&stop).unwrap();
    assert_eq!(client.read_registers().unwrap().r[15], pc + 2);
    client
        .breakpoint(Breakpoint::new(0x20000020, 2).unwrap(), true)
        .unwrap();
    client.stop.store(true, Ordering::Relaxed); // closing must still send D
    client.detach().unwrap();
    assert!(state.borrow().running);
    assert!(state.borrow().guest.bps.is_empty());
    assert_eq!(state.borrow().commands.last().unwrap(), "D");
}

#[test]
fn gdb_memory_is_chunked_and_short_or_wrapping_ranges_are_refused() {
    let (mut client, state) = fake();
    client.attach().unwrap();
    let mut progress = Vec::new();
    let bytes = client
        .memory(0x20000010, 5000, |n| progress.push(n))
        .unwrap();
    assert_eq!(bytes, state.borrow().guest.memory[16..5016]);
    assert_eq!(progress, [2047, 4094, 5000]);
    assert!(state.borrow().commands.iter().any(|s| s == "m20000010,7ff"));
    assert!(
        client
            .memory(0x20001ffe, 4, |_| {})
            .unwrap_err()
            .to_string()
            .contains("Unmapped")
    );
    assert!(client.memory(0xffffffff, 2, |_| {}).is_err());
    client.detach().unwrap();
}

#[test]
fn arm_and_thumb_decode_at_the_pc_with_real_instruction_widths() {
    let arm = rsp::disassemble(
        &[0x00, 0x00, 0xa0, 0xe1, 0x1e, 0xff, 0x2f, 0xe1],
        0x2000,
        0x2004,
        false,
    );
    assert_eq!(arm.len(), 2);
    assert_eq!(arm[0].text, "mov r0, r0");
    assert!(arm[1].current);
    let thumb = rsp::disassemble(
        &[0x00, 0xbf, 0x00, 0xf0, 0x00, 0xf8, 0x70, 0x47],
        0x2000,
        0x2002,
        true,
    );
    assert!(thumb[0].text.contains("before PC"));
    assert!(thumb[1].current);
    assert_eq!(thumb[2].address, 0x2006);
    assert_eq!(thumb[2].text, "bx lr");
}
