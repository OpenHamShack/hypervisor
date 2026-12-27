//! Firmware-free RAM replacement with separate dirty data, memory and I-cache.
use hv_core::{esr::Cp32, uncached::{CacheMaintenance, UncachedCost}, vcpu::{Frame, mode}};

const ON: u64 = 0x20c5_183d;
const OFF: u64 = ON & !((1 << 0) | (1 << 2) | (1 << 12));
// What a guest MRC of SCTLR reads back for ON, once hv applies the A9's
// fixed bits (uncached::access_sctlr): RES1 bits 3/4/6/22/23 and NMFI (27)
// forced to 1, AFE (29) forced to 0 - confirmed against real RZ/A1H
// silicon (see access_sctlr's doc comment). The native write, cache
// policy and `UncachedCost::sctlr()` still carry ON unmasked; only the
// guest-visible read is different from what was written.
const ON_READ: u64 = (ON | (1 << 3) | (1 << 4) | (1 << 6) | (1 << 22) | (1 << 23) | (1 << 27))
    & !(1 << 29);
const ENTRY: u32 = 0x2000_5000;
const RESET: u32 = ENTRY + 0x100;
const DATA: u32 = 0x5253_484e;

fn transfer(read: bool, rt: u8) -> Cp32 {
    Cp32 { cv: true, cond: 14, opc1: 0, opc2: 0, crn: 1, crm: 0, rt, read }
}

struct Machine {
    clock: UncachedCost,
    frame: Frame,
    ticks: u64,
    memory: [u32; 3],
    dirty: [u32; 3],
    instructions: Option<[u32; 3]>,
    publish: bool,
}

impl Machine {
    fn new(publish: bool) -> Self {
        let mut clock = UncachedCost::new();
        clock.write_sctlr(ON);
        let mut frame = Frame::reset(ENTRY, mode::SVC);
        for (i, x) in frame.x.iter_mut().enumerate() { *x = 0x1000 + i as u64; }
        // An old entry/literal pair, then a nonzero .bss word.
        let memory = [0xe51f_f004, DATA, 0xffff_ffff]; // LDR pc,[pc,#-4]
        Self { clock, frame, ticks: 0, memory, dirty: memory,
               instructions: Some(memory), publish }
    }

    fn exit(&mut self, ticks: u64, freq: u64, k: u32) -> u64 {
        self.ticks += ticks;
        self.clock.sample(self.ticks, freq, k);
        self.clock.guest_ns((self.ticks as u128 * 1_000_000_000 / freq as u128) as u64)
    }

    fn sctlr(&mut self, value: u64, freq: u64, k: u32) -> u64 {
        // All guest banks survive the write and the timer re-arm. In
        // particular x18 is LR_svc and x19 is SP_svc, not EL2 scratch.
        self.frame.x[3] = value;
        let before = self.frame;
        let ns = self.exit(100, freq, k); // settle OLD policy
        let write = self.clock.access_sctlr(&mut self.frame, &transfer(false, 3), true).unwrap();
        if write.publish_code && self.publish {
            self.memory = self.dirty; // DC clean + DSB, before IC invalidate
            self.instructions = None;
        }
        assert_eq!(write.value, value);
        assert_eq!(self.frame.x, before.x);
        assert_eq!(self.frame.spsr, before.spsr); // IRQ/FIQ remain masked
        assert_eq!(self.frame.elr, before.elr + 4);
        for due in [0, self.ticks, self.ticks + freq] {
            let frame = self.frame;
            self.clock.timer_deadline(self.ticks, freq, self.ticks + freq, Some(due), k, true);
            self.clock.resumed();
            assert_eq!(self.frame.x, frame.x);
            assert_eq!((self.frame.elr, self.frame.spsr), (frame.elr, frame.spsr));
        }
        assert_eq!(self.clock.guest_ns(0), ns); // old handler stamp cannot reverse time
        ns
    }

    fn handover(&mut self, freq: u64, k: u32, enable_before_jump: bool) -> Result<(), u32> {
        let before = self.clock.extra_ns;
        let start = self.sctlr(OFF, freq, k); // caches on -> loader off
        self.dirty[1] = RESET; // copy, still dirty because HCR.DC is set
        let copying = self.exit(65_536 * 3, freq, k);
        let charge = self.clock.extra_ns - before;
        let expected = 65_536u128 * 3 * k.saturating_sub(1) as u128 * 1_000_000_000 / freq as u128;
        assert!(charge.abs_diff(expected as u64) <= 1);
        assert!(copying >= start);
        let copied = if enable_before_jump { self.sctlr(ON, freq, k) } else { copying };
        let mut ic = transfer(false, 0);
        ic.crn = 7;
        ic.crm = 5;
        assert_eq!(CacheMaintenance::decode(&ic), Some(CacheMaintenance::InstructionAll));
        // Native ICIALLU does not clean dirty data. With caches off the
        // new TPU trap supplies that missing clean, even without an ON
        // transition between the copy and the jump.
        if UncachedCost::caches_off(self.clock.sctlr()) && self.publish {
            self.memory = self.dirty;
        }
        self.instructions = None;
        let entry = *self.instructions.get_or_insert(self.memory);
        assert_eq!(entry[0], 0xe51f_f004);
        if entry[1] != RESET { return Err(entry[1]); }
        self.frame.elr = entry[1] as u64; // jump to replacement reset
        let reset = self.sctlr(OFF, freq, k);
        self.dirty[2] = 0; // replacement .bss clear
        let clearing = self.exit(65_536 * 3, freq, k);
        let running = self.sctlr(ON, freq, k);
        assert!(start <= copying && copying <= copied && copied <= reset);
        assert!(reset <= clearing && clearing <= running);
        assert_eq!(self.memory[2], 0); // newly published data as well as code
        // A repeated replacement must overwrite an already executed literal.
        self.dirty[1] = DATA;
        Ok(())
    }
}

#[test]
fn repeated_ram_handover_retains_registers_time_and_new_instructions() {
    for freq in [19_200_000, 54_000_000, 1_000_000_000] {
        for k in [0, 1, 60] {
            let mut m = Machine::new(true);
            for _ in 0..3 {
                for enable in [false, true] { m.handover(freq, k, enable).unwrap(); }
            }
        }
    }
}

#[test]
fn instruction_invalidate_without_data_clean_fetches_old_literal() {
    // The model detects the pre-fix failure independently of charging.
    let mut m = Machine::new(false);
    assert_eq!(m.handover(54_000_000, 60, false), Err(DATA));
}

#[test]
fn tpu_operations_are_decoded_without_swallowing_other_cp15_accesses() {
    for (crm, opc2, op) in [
        (1, 0, CacheMaintenance::InstructionAll),
        (5, 0, CacheMaintenance::InstructionAll),
        (5, 1, CacheMaintenance::InstructionLine),
        (11, 1, CacheMaintenance::DataLine),
    ] {
        let mut c = transfer(false, 18);
        c.crn = 7;
        c.crm = crm;
        c.opc2 = opc2;
        assert_eq!(CacheMaintenance::decode(&c), Some(op));
        c.read = true;
        assert_eq!(CacheMaintenance::decode(&c), None);
        c.read = false;
        c.opc1 = 1;
        assert_eq!(CacheMaintenance::decode(&c), None);
    }
    assert_eq!(CacheMaintenance::decode(&transfer(false, 0)), None);
}

#[test]
fn sctlr_read_and_failed_condition_do_not_publish_or_damage_banks() {
    let mut m = Machine::new(true);
    let before = m.frame;
    // Syndrome register numbers already use the AArch64 bank mapping.
    assert_eq!(m.clock.access_sctlr(&mut m.frame, &transfer(true, 18), true), None);
    let mut expected = before.x;
    expected[18] = ON_READ;
    assert_eq!(m.frame.x, expected);
    assert_eq!(m.frame.spsr, before.spsr);
    assert_eq!(m.frame.elr, before.elr + 4);
    let before = m.frame;
    let mut c = transfer(false, 19);
    c.cond = 0; // EQ with Z clear
    assert_eq!(m.clock.access_sctlr(&mut m.frame, &c, true), None);
    assert_eq!(m.clock.sctlr(), ON);
    assert_eq!(m.frame.x, before.x);
    assert_eq!(m.frame.spsr, before.spsr);
    assert_eq!(m.frame.elr, before.elr + 4);
    let before = m.frame;
    assert_eq!(m.clock.access_sctlr(&mut m.frame, &transfer(true, 31), true), None);
    assert_eq!(m.frame.x, before.x);
    assert_eq!(m.frame.spsr, (before.spsr & !0xf000_0000) | (ON_READ & 0xf000_0000));
    assert_eq!(m.frame.elr, before.elr + 4);
    // Identical writes must not clean all RAM in steady state.
    m.frame.x[3] = ON;
    assert!(!m.clock.access_sctlr(&mut m.frame, &transfer(false, 3), true).unwrap().publish_code);
}
