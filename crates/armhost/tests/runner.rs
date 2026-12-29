//! The run loop's exception entry and idle handling, driven by a scripted
//! engine: what each exit must do to PC, mode, LR and the guest clock.
use armhost::{Clock, Engine, Exit, Machine, Runner};

#[derive(Default)]
struct Board {
    next: u64,
    ticks: Vec<u64>,
    fault: Option<String>,
}
impl Machine for Board {
    fn read(&mut self, _: u64, _: u32, _: u8) -> u32 { 0 }
    fn write(&mut self, _: u64, _: u32, _: u8, _: u32) {}
    fn tick(&mut self, now: u64) {
        self.ticks.push(now);
        self.next = u64::MAX;
    }
    fn irq_line(&self) -> bool { false }
    fn next_event_ns(&self) -> u64 { self.next }
    fn fault(&self) -> Option<String> { self.fault.clone() }
}

/// Replays exits; each run spends `ns_per_run` of guest time first.
struct Script {
    exits: Vec<Exit>,
    pc: u32,
    ns_per_run: u64,
    taken: Vec<(u32, u32, u32)>,
}
impl Engine for Script {
    fn run(&mut self, clock: &mut Clock, _: &mut dyn Machine) -> Result<Exit, String> {
        clock.ns += self.ns_per_run;
        Ok(if self.exits.is_empty() { Exit::Slice } else { self.exits.remove(0) })
    }
    fn pc(&mut self) -> u32 { self.pc }
    fn set_pc(&mut self, pc: u32) { self.pc = pc }
    fn exception(&mut self, vector: u32, mode: u32, lr: u32) {
        self.taken.push((vector, mode, lr));
        self.pc = vector;
    }
    fn marks_hit(&mut self) -> Vec<(u32, u64)> { Vec::new() }
}

fn script(exits: Vec<Exit>, pc: u32) -> Script {
    Script { exits, pc, ns_per_run: 1_000, taken: Vec::new() }
}

#[test]
fn exceptions_enter_the_architectural_vector_mode_and_return_address() {
    let mut e = script(vec![Exit::Interrupt], 0x2000_1000);
    let mut b = Board { next: u64::MAX, ..Board::default() };
    Runner::new(32).step(&mut e, &mut b, 1_500).unwrap();
    assert_eq!(e.taken, [(0x18, 0x12, 0x2000_1004)], "IRQ: LR is the next instruction + 4");

    let mut e = script(vec![Exit::Svc], 0x2000_2004);
    Runner::new(32).step(&mut e, &mut b, 1_500).unwrap();
    assert_eq!(e.taken, [(0x08, 0x13, 0x2000_2004)], "SVC: PC is already past it");

    let mut e = script(vec![Exit::Undefined { pc: 0x2000_3000 }], 0);
    Runner::new(32).step(&mut e, &mut b, 1_500).unwrap();
    assert_eq!(e.taken, [(0x04, 0x1b, 0x2000_3004)]);
}

#[test]
fn wait_jumps_to_the_next_event_and_leaves_pc_to_the_engine() {
    let mut e = script(vec![Exit::Wait { pc: 0x2000_4000 }], 0x2000_4004);
    let mut b = Board { next: 41_000, ..Board::default() };
    let mut r = Runner::new(32);
    r.step(&mut e, &mut b, 1_000).unwrap();
    assert_eq!(e.pc, 0x2000_4004, "the engine already stepped over it");
    assert_eq!(r.clock.ns, 41_000, "idle runs straight to the board's event");
    assert_eq!(b.ticks, [41_000], "and the event is serviced");
}

#[test]
fn wait_never_skips_more_than_the_idle_step() {
    let mut e = script(vec![Exit::Wait { pc: 0 }], 0);
    let mut b = Board { next: u64::MAX, ..Board::default() };
    let mut r = Runner::new(32);
    r.step(&mut e, &mut b, 1_000).unwrap();
    assert_eq!(r.clock.ns, 1_000 + 100_000);
}

#[test]
fn a_flood_of_undefined_traps_is_an_error_not_a_hang() {
    let mut e = script(vec![Exit::Undefined { pc: 0x10 }; 101], 0);
    e.ns_per_run = 1;
    let mut b = Board { next: u64::MAX, ..Board::default() };
    let err = Runner::new(32).step(&mut e, &mut b, 1_000).unwrap_err();
    assert!(err.contains("repeated undefined"), "{err}");
}

#[test]
fn a_failure_mark_stops_the_run() {
    let mut e = script(vec![Exit::Failed { pc: 0x2004_0000 }], 0);
    let mut b = Board { next: u64::MAX, ..Board::default() };
    assert!(Runner::new(32).step(&mut e, &mut b, 10_000).is_err());
}

#[test]
fn a_machine_fault_stops_before_taking_an_interrupt() {
    let mut e = script(vec![Exit::Interrupt], 0x2000_8000);
    let mut b = Board { next: u64::MAX, fault: Some("rejected device read".into()), ..Board::default() };
    let err = Runner::new(32).step(&mut e, &mut b, 10_000).unwrap_err();
    assert_eq!(err, "rejected device read at pc 20008000");
    assert!(e.taken.is_empty());
}

#[test]
fn a_cooperative_wait_leaves_time_for_the_peer() {
    let mut e = script(vec![Exit::Wait { pc: 0x4000 }], 0x4004);
    let mut b = Board { next: 41_000, ..Board::default() };
    let mut r = Runner::new(32);
    let (_, waiting) = r.step_cooperative(&mut e, &mut b, 4_000).unwrap();
    assert!(waiting);
    assert_eq!(e.pc, 0x4004);
    assert_eq!(r.clock.ns, 1_000);
    assert!(b.ticks.is_empty(), "the peer must run before a future event");
}

#[test]
fn cooperative_slices_still_take_irqs_and_service_due_events() {
    let mut e = script(vec![Exit::Interrupt], 0x4000);
    let mut b = Board { next: 1_000, ..Board::default() };
    let mut r = Runner::new(32);
    let (_, waiting) = r.step_cooperative(&mut e, &mut b, 1_500).unwrap();
    assert!(!waiting);
    assert_eq!(e.taken, [(0x18, 0x12, 0x4004)]);
    assert_eq!(b.ticks, [1_000]);
}
