//! armv7a behaviour, one instruction class at a time: each test assembles a
//! few instructions by hand (encodings from DDI 0406C), runs them on a CPU
//! with flat RAM and the MMU off, and checks the architectural result. A
//! firmware boot (radios/*/examples/pc_run.rs) is the boot-scale check; these
//! pin the corners a boot may not reach and say exactly what broke.
use armv7a::{Bus, Cpu, Step};

const RAM: usize = 0x10000;
const CODE: u32 = 0x1000;
const SVC: u32 = 0x13;
const IRQ: u32 = 0x12;
const FIQ: u32 = 0x11;
const ABT: u32 = 0x17;
const UND: u32 = 0x1b;
const N: u32 = 1 << 31;
const Z: u32 = 1 << 30;
const C: u32 = 1 << 29;
const V: u32 = 1 << 28;

/// Device space is everything outside RAM; accesses are logged.
#[derive(Default)]
struct Devices {
    log: Vec<(bool, u32, u8, u32)>,
}
impl Bus for Devices {
    fn read(&mut self, addr: u32, size: u8) -> u32 {
        self.log.push((false, addr, size, 0));
        0x1234_5678 & (u32::MAX >> (32 - 8 * size as u32))
    }
    fn write(&mut self, addr: u32, size: u8, value: u32) {
        self.log.push((true, addr, size, value));
    }
}

struct Rig {
    cpu: Box<Cpu>,
    ram: Box<[u8]>,
    dev: Devices,
}

impl Rig {
    fn new() -> Self {
        let mut ram = vec![0u8; RAM].into_boxed_slice();
        let mut cpu = Box::new(Cpu::new());
        // The Box's heap block does not move with the Rig.
        unsafe { cpu.map(0, RAM as u32, ram.as_mut_ptr()) };
        cpu.set_cpsr(0xd3);
        cpu.set_pc(CODE);
        Rig { cpu, ram, dev: Devices::default() }
    }
    fn arm(code: &[u32]) -> Self {
        let mut r = Self::new();
        r.put32(CODE, code);
        r
    }
    fn thumb(code: &[u16]) -> Self {
        let mut r = Self::new();
        for (k, h) in code.iter().enumerate() {
            let a = CODE as usize + 2 * k;
            r.ram[a..a + 2].copy_from_slice(&h.to_le_bytes());
        }
        let cpsr = r.cpu.cpsr();
        r.cpu.set_cpsr(cpsr | 0x20);
        r
    }
    fn put32(&mut self, at: u32, words: &[u32]) {
        for (k, w) in words.iter().enumerate() {
            let a = at as usize + 4 * k;
            self.ram[a..a + 4].copy_from_slice(&w.to_le_bytes());
        }
    }
    fn word(&self, at: u32) -> u32 {
        let a = at as usize;
        u32::from_le_bytes(self.ram[a..a + 4].try_into().unwrap())
    }
    fn step(&mut self) -> Step {
        self.cpu.step(&mut self.dev)
    }
    fn run(&mut self, n: usize) {
        for _ in 0..n {
            self.step();
        }
    }
    fn flags(&self) -> u32 {
        self.cpu.cpsr() & 0xf000_0000
    }
    fn set_flags(&mut self, f: u32) {
        let c = self.cpu.cpsr();
        self.cpu.set_cpsr((c & 0x0fff_ffff) | f);
    }
}

#[test]
fn adds_and_subs_set_carry_and_overflow() {
    // ADDS r0, r1, r2 ; SUBS r3, r1, r2
    let mut r = Rig::arm(&[0xe091_0002, 0xe051_3002]);
    r.cpu.r[1] = 0x7fff_ffff;
    r.cpu.r[2] = 1;
    r.step();
    assert_eq!(r.cpu.r[0], 0x8000_0000);
    assert_eq!(r.flags(), N | V, "signed overflow, no carry");
    r.step();
    assert_eq!(r.cpu.r[3], 0x7fff_fffe);
    assert_eq!(r.flags(), C, "no borrow is carry set");

    let mut r = Rig::arm(&[0xe091_0002]);
    r.cpu.r[1] = 0xffff_ffff;
    r.cpu.r[2] = 1;
    r.step();
    assert_eq!((r.cpu.r[0], r.flags()), (0, Z | C));
}

#[test]
fn shifter_carry_out_follows_the_shift() {
    // MOVS r0, r1, LSL #1
    let mut r = Rig::arm(&[0xe1b0_0081]);
    r.cpu.r[1] = 0x8000_0001;
    r.step();
    assert_eq!((r.cpu.r[0], r.flags()), (2, C));

    // MOVS r0, r1, LSR r2 with r2 = 32: result 0, carry is bit 31.
    let mut r = Rig::arm(&[0xe1b0_0231]);
    r.cpu.r[1] = 0x8000_0000;
    r.cpu.r[2] = 32;
    r.step();
    assert_eq!((r.cpu.r[0], r.flags()), (0, Z | C));

    // ANDS r0, r1, #0x80000000: a rotated immediate sets C from its bit 31,
    // and V is left alone.
    let mut r = Rig::arm(&[0xe211_0102]);
    r.cpu.r[1] = 0xffff_ffff;
    r.set_flags(V);
    r.step();
    assert_eq!((r.cpu.r[0], r.flags()), (0x8000_0000, N | C | V));

    // MOVS r0, #1 (unrotated immediate) leaves C as it was.
    let mut r = Rig::arm(&[0xe3b0_0001]);
    r.set_flags(C);
    r.step();
    assert_eq!(r.flags(), C);
}

#[test]
fn modes_bank_sp_lr_and_fiq_r8_to_r12() {
    // MSR CPSR_c, #0xd2 (IRQ) ; MOV sp, #0x55 ; MSR CPSR_c, #0xd1 (FIQ) ;
    // MOV r8, #0x66 ; MSR CPSR_c, #0xd3 (SVC)
    let mut r = Rig::arm(&[0xe321_f0d2, 0xe3a0_d055, 0xe321_f0d1, 0xe3a0_8066, 0xe321_f0d3]);
    r.cpu.r[13] = 0x9000;
    r.cpu.r[8] = 0x88;
    r.step();
    assert_eq!(r.cpu.mode(), IRQ);
    r.run(4);
    assert_eq!(r.cpu.mode(), SVC);
    assert_eq!(r.cpu.r[13], 0x9000, "SVC's SP is its own");
    assert_eq!(r.cpu.r[8], 0x88, "r8 outside FIQ mode is the User one");
    assert_eq!(r.cpu.reg_of(IRQ, 13), 0x55);
    assert_eq!(r.cpu.reg_of(FIQ, 8), 0x66);
    assert_eq!(r.cpu.reg_of(SVC, 13), 0x9000);
}

#[test]
fn svc_enters_at_the_vector_and_movs_pc_lr_returns() {
    // CODE: SVC #0 ; MOV r1, #1      vector 0x08: MOVS pc, lr
    let mut r = Rig::arm(&[0xef00_0000, 0xe3a0_1001]);
    r.put32(0x08, &[0xe1b0_f00e]);
    r.cpu.set_cpsr(0x1f | C); // System mode, interrupts enabled, carry set
    r.step();
    assert_eq!(r.cpu.mode(), SVC);
    assert_eq!(r.cpu.pc(), 0x08);
    assert_eq!(r.cpu.r[14], CODE + 4, "LR is the instruction after the SVC");
    assert_eq!(r.cpu.spsr(), 0x1f | C);
    assert_eq!(r.cpu.cpsr() & 0x80, 0x80, "IRQs masked on entry");
    r.step();
    assert_eq!(r.cpu.cpsr(), 0x1f | C, "CPSR restored from SPSR");
    assert_eq!(r.cpu.pc(), CODE + 4);
    r.step();
    assert_eq!(r.cpu.r[1], 1);
}

#[test]
fn irq_entry_masks_i_and_a_and_subs_pc_lr_4_returns() {
    // CODE: MOV r0, #1 ; MOV r0, #2      vector 0x18: SUBS pc, lr, #4
    let mut r = Rig::arm(&[0xe3a0_0001, 0xe3a0_0002]);
    r.put32(0x18, &[0xe25e_f004]);
    r.cpu.set_cpsr(0x13); // SVC, I/F/A clear
    r.step();
    assert!(r.cpu.irq_enabled());
    r.cpu.take_irq();
    assert_eq!((r.cpu.mode(), r.cpu.pc()), (IRQ, 0x18));
    assert_eq!(r.cpu.r[14], CODE + 8, "LR is the next instruction + 4");
    assert_eq!(r.cpu.cpsr() & 0x1c0, 0x180, "I and A set, F untouched");
    r.step();
    assert_eq!((r.cpu.mode(), r.cpu.pc(), r.cpu.cpsr()), (SVC, CODE + 4, 0x13));
    r.step();
    assert_eq!(r.cpu.r[0], 2);
}

#[test]
fn unaligned_word_load_with_sctlr_a_is_a_data_abort() {
    // LDR r0, [r1]
    let mut r = Rig::arm(&[0xe591_0000]);
    r.cpu.cp15.sctlr |= 2;
    r.cpu.r[1] = 0x2001;
    r.step();
    assert_eq!((r.cpu.mode(), r.cpu.pc()), (ABT, 0x10));
    assert_eq!(r.cpu.r[14], CODE + 8);
    assert_eq!(r.cpu.cp15.dfsr & 0x40f, 1, "alignment fault");
    assert_eq!(r.cpu.cp15.dfar, 0x2001);
    assert_eq!(r.cpu.r[0], 0, "the destination is not written");
}

#[test]
fn device_accesses_reach_the_bus_with_only_the_stored_bytes() {
    // STRH r0, [r1] ; LDRB r2, [r1]
    let mut r = Rig::arm(&[0xe1c1_00b0, 0xe5d1_2000]);
    r.cpu.r[0] = 0x0001_1170;
    r.cpu.r[1] = 0x8000_0000;
    r.run(2);
    assert_eq!(r.dev.log, vec![(true, 0x8000_0000, 2, 0x1170), (false, 0x8000_0000, 1, 0)]);
    assert_eq!(r.cpu.r[2], 0x78);
}

#[test]
fn strex_succeeds_once_after_ldrex_and_fails_after_clrex() {
    // LDREX r0, [r1] ; STREX r2, r3, [r1] ; STREX r2, r3, [r1]
    // LDREX r0, [r1] ; CLREX ; STREX r2, r3, [r1]
    let mut r = Rig::arm(&[0xe191_0f9f, 0xe181_2f93, 0xe181_2f93, 0xe191_0f9f, 0xf57f_f01f, 0xe181_2f93]);
    r.cpu.r[1] = 0x3000;
    r.cpu.r[3] = 0xabcd;
    r.run(2);
    assert_eq!((r.cpu.r[2], r.word(0x3000)), (0, 0xabcd));
    r.cpu.r[3] = 0x1111;
    r.step();
    assert_eq!((r.cpu.r[2], r.word(0x3000)), (1, 0xabcd), "monitor cleared by the first STREX");
    r.run(3);
    assert_eq!((r.cpu.r[2], r.word(0x3000)), (1, 0xabcd), "CLREX clears it too");
}

#[test]
fn it_block_runs_then_and_else_arms_without_setting_flags() {
    // ITE EQ ; MOVS r0, #1 (MOV in the block) ; MOVS r1, #2 ; MOVS r2, #0
    let code = [0xbf0c, 0x2001, 0x2102, 0x2200];
    let mut r = Rig::thumb(&code);
    r.set_flags(Z);
    r.run(3);
    assert_eq!((r.cpu.r[0], r.cpu.r[1]), (1, 0));
    assert_eq!(r.flags(), Z, "inside an IT block MOVS does not set flags");
    r.step();
    assert_eq!(r.flags(), Z, "after it, MOVS r2, #0 sets Z itself");

    let mut r = Rig::thumb(&code);
    r.run(3);
    assert_eq!((r.cpu.r[0], r.cpu.r[1]), (0, 2));
    r.step();
    assert_eq!(r.flags(), Z);
    assert_eq!(r.cpu.pc(), CODE + 8);
}

#[test]
fn vfp_traps_while_disabled_then_computes_with_exact_flags() {
    // VADD.F32 s0, s1, s2
    let mut r = Rig::arm(&[0xee30_0a81]);
    r.cpu.cp15.cpacr = 0x00f0_0000;
    r.step();
    assert_eq!((r.cpu.mode(), r.cpu.pc()), (UND, 0x04), "FPEXC.EN clear: lazy-switch trap");
    assert_eq!(r.cpu.r[14], CODE + 4);

    // VMSR FPEXC, r0 (EN) ; VADD.F32 s0, s1, s2 ; VDIV.F32 s0, s1, s3 ;
    // VMRS r4, FPSCR
    let mut r = Rig::arm(&[0xeee8_0a10, 0xee30_0a81, 0xee80_0a21, 0xeef1_4a10]);
    r.cpu.cp15.cpacr = 0x00f0_0000;
    r.cpu.r[0] = 1 << 30;
    r.cpu.vfp.set_s(1, 1.5f32.to_bits());
    r.cpu.vfp.set_s(2, 2.25f32.to_bits());
    r.cpu.vfp.set_s(3, 0);
    r.run(2);
    assert_eq!(f32::from_bits(r.cpu.vfp.s(0)), 3.75);
    assert_eq!(r.cpu.vfp.fpscr & 0x9f, 0, "an exact sum raises nothing");
    r.run(2);
    assert_eq!(r.cpu.vfp.s(0), f32::INFINITY.to_bits());
    assert_eq!(r.cpu.r[4] & 0x9f, 0x02, "x/0 raises DZC only");

    // The same trap with CPACR denying cp10/cp11 even though FPEXC.EN is set.
    let mut r = Rig::arm(&[0xee30_0a81]);
    r.cpu.vfp.fpexc = 1 << 30;
    r.step();
    assert_eq!(r.cpu.mode(), UND);
}

#[test]
fn inexact_and_rounding_flags_follow_ieee() {
    // VADD.F32 s0, s1, s2: 1 + 2^-30 rounds to 1, inexact.
    let mut r = Rig::arm(&[0xee30_0a81]);
    r.cpu.cp15.cpacr = 0x00f0_0000;
    r.cpu.vfp.fpexc = 1 << 30;
    r.cpu.vfp.set_s(1, 1.0f32.to_bits());
    r.cpu.vfp.set_s(2, (2f32).powi(-30).to_bits());
    r.step();
    assert_eq!(f32::from_bits(r.cpu.vfp.s(0)), 1.0);
    assert_eq!(r.cpu.vfp.fpscr & 0x9f, 0x10, "IXC");
}

#[test]
fn wfi_returns_wait_with_pc_past_it() {
    // WFI (ARM) ; and Thumb WFI is two bytes
    let mut r = Rig::arm(&[0xe320_f003]);
    assert_eq!(r.step(), Step::Wait);
    assert_eq!(r.cpu.pc(), CODE + 4);
    let mut r = Rig::thumb(&[0xbf30]);
    assert_eq!(r.step(), Step::Wait);
    assert_eq!(r.cpu.pc(), CODE + 2);
}

#[test]
fn thumb2_immediates_conditions_and_it_flags_survive_reexecution() {
    // MOV.W r0,#1; ADDS.W r0,r0,#1; ITE EQ; MOVS r1,#3; MOVS r2,#4; WFI.
    let mut r = Rig::thumb(&[0xf04f, 0x0001, 0xf110, 0x0001, 0xbf0c, 0x2103, 0x2204, 0xbf30]);
    for _ in 0..2 {
        r.cpu.set_pc(CODE);
        while r.cpu.run_interpreted(&mut r.dev, 32).1 != Step::Wait {}
        assert_eq!((r.cpu.r[0], r.cpu.r[1], r.cpu.r[2]), (2, 0, 4));
        assert_eq!(r.flags(), 0, "MOV inside IT does not overwrite ADDS flags");
    }
}

#[test]
fn ttbr_change_fetches_from_the_new_mapping_at_the_next_instruction() {
    // MOV r1,#1; MCR p15,0,r0,c2,c0,0; MOV r2,#2; WFI.
    let mut r = Rig::arm(&[0xe3a0_1001, 0xee02_0f10, 0xe3a0_2002, 0xe320_f003]);
    r.put32(0x2000, &[0xe320_f000, 0xe320_f000, 0xe3a0_2007, 0xe320_f003]);
    r.put32(0x4000, &[0x6001]);
    r.put32(0x6004, &[0x1032]);
    r.put32(0x8000, &[0xa001]);
    r.put32(0xa004, &[0x2032]);
    r.cpu.cp15.ttbr0 = 0x4000;
    r.cpu.cp15.dacr = 1;
    r.cpu.cp15.sctlr |= 1;
    r.cpu.r[0] = 0x8000;
    assert_eq!(r.cpu.run_interpreted(&mut r.dev, 32), (2, Step::Ran));
    assert_eq!(r.cpu.run_interpreted(&mut r.dev, 32), (2, Step::Wait));
    assert_eq!((r.cpu.r[1], r.cpu.r[2]), (1, 7));
}

#[test]
fn instruction_and_branch_maintenance_end_the_current_run() {
    // ICIALLU, BPIALL, ICIALLUIS, CP15 ISB, architectural ISB: each sets
    // block_exit, so direct dispatch returns at exactly the same point the
    // removed decoded-block cache's loop did.
    for maintenance in [0xee07_0f15, 0xee07_0fd5, 0xee07_0f11, 0xee07_0f95, 0xf57f_f06f] {
        let mut r = Rig::arm(&[0xe3a0_0001, maintenance, 0xe3a0_1002, 0xe320_f003]);
        for _ in 0..2 {
            r.cpu.set_pc(CODE);
            assert_eq!(r.cpu.run_interpreted(&mut r.dev, 32), (2, Step::Ran));
            assert_eq!(r.cpu.run_interpreted(&mut r.dev, 32), (2, Step::Wait));
        }
        assert_eq!(r.cpu.r[1], 2);
    }
}

#[test]
fn memoized_fetch_and_same_page_data_access_still_check_user_permissions() {
    // Manager-free section: privileged RW, user denied. Warm both fast paths.
    let mut r = Rig::arm(&[0xe591_0000, 0xe581_0004, 0xe320_f003]);
    r.put32(0x4000, &[0x0000_0402]);
    r.cpu.cp15.ttbr0 = 0x4000;
    r.cpu.cp15.dacr = 1;
    r.cpu.cp15.sctlr |= 1;
    r.cpu.r[1] = 0x3000;
    r.cpu.run_interpreted(&mut r.dev, 32);
    r.cpu.set_cpsr(0x10);
    r.cpu.set_pc(CODE);
    r.step();
    assert_eq!((r.cpu.mode(), r.cpu.pc()), (ABT, 0x0c));
    assert_eq!(r.cpu.cp15.ifsr & 15, 13);
}

#[test]
fn thumb2_page_boundary_faults_only_when_the_second_halfword_is_fetched() {
    let mut r = Rig::thumb(&[]);
    r.put32(0x1ffc, &[0xf04f_bf00]); // NOP then first half of MOV.W.
    r.put32(0x4000, &[0x6001]);
    r.put32(0x6004, &[0x1032]); // Only the first code page is mapped.
    r.cpu.cp15.ttbr0 = 0x4000;
    r.cpu.cp15.dacr = 1;
    r.cpu.cp15.sctlr |= 1;
    r.cpu.set_pc(0x1ffc);
    assert_eq!(r.step(), Step::Ran);
    assert_eq!(r.cpu.pc(), 0x1ffe);
    r.step();
    assert_eq!((r.cpu.mode(), r.cpu.pc()), (ABT, 0x0c));
    assert_eq!(r.cpu.cp15.ifar, 0x2000);
    assert_eq!(r.cpu.r[14], 0x2002);
}

#[test]
fn direct_dispatch_respects_the_budget_and_sees_host_edits_on_the_next_call() {
    // ADD r0,r0,#1; SUBS r2,r2,#1; BNE back to ADD; WFI.
    let mut r = Rig::arm(&[0xe280_0001, 0xe252_2001, 0x1aff_fffc, 0xe320_f003]);
    r.cpu.r[2] = 200;
    assert_eq!(r.cpu.run_interpreted(&mut r.dev, 500), (500, Step::Ran));
    assert_eq!((r.cpu.r[0], r.cpu.r[2], r.cpu.pc()), (167, 33, CODE + 8));
    assert_eq!(r.cpu.run_interpreted(&mut r.dev, 1000), (101, Step::Wait));
    assert_eq!(r.cpu.r[0], 200);
    r.put32(CODE, &[0xe280_0002]);
    r.cpu.r[0] = 0;
    r.cpu.r[2] = 1;
    r.cpu.set_pc(CODE);
    assert_eq!(r.cpu.run_interpreted(&mut r.dev, 1000), (4, Step::Wait));
    assert_eq!(r.cpu.r[0], 2, "external edits are visible on the next fetch");
}

#[test]
fn fetching_instructions_through_the_bus_ends_consecutive_execution() {
    struct CodeBus(usize);
    impl Bus for CodeBus {
        fn read(&mut self, _: u32, _: u8) -> u32 { self.0 += 1; 0xe320_f000 }
        fn write(&mut self, _: u32, _: u8, _: u32) { panic!("unexpected store"); }
    }
    let mut cpu = Cpu::new();
    cpu.set_pc(0x8000);
    let mut bus = CodeBus(0);
    assert_eq!(cpu.run_interpreted(&mut bus, 100), (1, Step::Ran));
    assert_eq!((cpu.pc(), bus.0), (0x8004, 1));
}

#[test]
fn decoded_vfp_conversions_and_memory_keep_dynamic_permission_checks() {
    // Synthetic VFP operands: VMOV s4,r3; VCVT.F64.U32 d3,s4;
    // VCVT.U32.F64 s10,d3; VMOV r6,s10; VLDR d4,[r2,#8];
    // VSTR d4,[r2,#16]; WFI.
    let mut r = Rig::arm(&[0xee02_3a10, 0xeeb8_3b42, 0xeebc_5bc3, 0xee15_6a10,
        0xed92_4b02, 0xed82_4b04, 0xe320_f003]);
    r.cpu.cp15.cpacr = 0x00f0_0000;
    r.cpu.vfp.fpexc = 1 << 30;
    r.cpu.r[3] = 42;
    r.cpu.r[2] = 0x3000;
    r.put32(0x3008, &[0, 0x3ff8_0000]);
    assert_eq!(r.cpu.run_interpreted(&mut r.dev, 100).1, Step::Wait);
    assert_eq!(r.cpu.r[6], 42);
    assert_eq!(f64::from_bits(r.cpu.vfp.d[3]), 42.0);
    assert_eq!((r.word(0x3010), r.word(0x3014)), (0, 0x3ff8_0000));
    assert_eq!(r.cpu.vfp.fpscr & 0x9f, 0);
    r.cpu.cp15.cpacr = 0;
    r.cpu.set_pc(CODE);
    r.step();
    assert_eq!((r.cpu.mode(), r.cpu.pc()), (UND, 0x04));
}

#[test]
fn thumb2_decoded_vfp_obeys_it_before_the_lazy_trap() {
    let mut r = Rig::thumb(&[0xee30, 0x0a81, 0xbf30]); // VADD.F32 s0,s1,s2; WFI.
    r.cpu.cp15.cpacr = 0x00f0_0000;
    r.cpu.vfp.fpexc = 1 << 30;
    r.cpu.vfp.set_s(1, 1.5f32.to_bits());
    r.cpu.vfp.set_s(2, 2.25f32.to_bits());
    assert_eq!(r.cpu.run_interpreted(&mut r.dev, 100).1, Step::Wait);
    assert_eq!(f32::from_bits(r.cpu.vfp.s(0)), 3.75);

    let mut r = Rig::thumb(&[0xbf18, 0xee30, 0x0a81, 0xbf30]); // IT NE, with Z set.
    r.set_flags(Z);
    assert_eq!(r.cpu.run_interpreted(&mut r.dev, 100).1, Step::Wait);
    assert_eq!(r.cpu.mode(), SVC, "a skipped VFP instruction cannot lazy-trap");
}

#[test]
fn adding_a_watch_after_a_warm_fetch_is_still_noticed() {
    let mut r = Rig::arm(&[0xe3a0_0001, 0xe280_0001, 0xe320_f003]);
    assert_eq!(r.cpu.run_interpreted(&mut r.dev, 100).1, Step::Wait);
    r.cpu.watch(CODE + 4);
    r.cpu.set_pc(CODE);
    assert_eq!(r.step(), Step::Ran);
    assert_eq!(r.step(), Step::Watch(CODE + 4));
    assert_eq!((r.cpu.r[0], r.cpu.pc()), (2, CODE + 8));
}

#[test]
fn a_bus_decides_whether_a_device_access_ends_direct_execution() {
    // LDR r0,[r1]; ADD r2,r2,#1; ADD r2,r2,#1; WFI.
    struct Gate(bool, usize);
    impl Bus for Gate {
        fn read(&mut self, _: u32, _: u8) -> u32 { self.1 += 1; 7 }
        fn write(&mut self, _: u32, _: u8, _: u32) {}
        fn stop_after_access(&mut self) -> bool { self.0 }
    }
    for (stop, ran) in [(true, (1, Step::Ran)), (false, (4, Step::Wait))] {
        let mut r = Rig::arm(&[0xe591_0000, 0xe282_2001, 0xe282_2001, 0xe320_f003]);
        r.cpu.r[1] = 0x8000_0000;
        let mut bus = Gate(stop, 0);
        assert_eq!(r.cpu.run_interpreted(&mut bus, 100), ran, "stop {stop}");
        assert_eq!((r.cpu.r[0], bus.1), (7, 1), "the load completes either way");
    }
}

#[test]
fn direct_dispatch_runs_code_that_a_store_or_the_host_just_rewrote() {
    // MOV r0,#1; STR r2,[r1]; MOV r3,#3; WFI, with the STR replacing the
    // MOV after it. The loop runs twice so the second pass starts with the
    // memo already holding the original instructions.
    let mut r = Rig::arm(&[0xe3a0_0001, 0xe581_2000, 0xe3a0_3003, 0xe320_f003]);
    r.cpu.r[1] = CODE + 8;
    for value in [7, 9] {
        r.cpu.set_pc(CODE);
        r.cpu.r[2] = 0xe3a0_3000 | value;
        assert_eq!(r.cpu.run_interpreted(&mut r.dev, 100), (4, Step::Wait));
        assert_eq!(r.cpu.r[3], value);
    }
    // A debugger or DMA model writes the host memory between runs.
    r.put32(CODE + 8, &[0xe3a0_3005]);
    r.cpu.set_pc(CODE + 8);
    assert_eq!(r.cpu.run_interpreted(&mut r.dev, 100), (2, Step::Wait));
    assert_eq!(r.cpu.r[3], 5);

    // The same in Thumb: MOVS r0,#1; STR r2,[r1]; MOVS r3,#3; WFI.
    let mut r = Rig::thumb(&[0x2001, 0x600a, 0x2303, 0xbf30]);
    r.cpu.r[1] = CODE + 4;
    for value in [7, 9] {
        r.cpu.set_pc(CODE);
        r.cpu.r[2] = 0xbf30_2300 | value;
        assert_eq!(r.cpu.run_interpreted(&mut r.dev, 100), (4, Step::Wait));
        assert_eq!(r.cpu.r[3], value);
    }
}

#[test]
fn direct_dispatch_takes_device_and_unaligned_loads_off_the_fast_path() {
    // LDR r0,[r1,#4]; STRB r0,[r2,#1]; LDR r3,[r4]; WFI: a device load, a
    // device store, then a misaligned RAM word (with SCTLR.A clear, ARMv7
    // loads it unrotated from the unaligned address).
    let mut r = Rig::arm(&[0xe591_0004, 0xe5c2_0001, 0xe594_3000, 0xe320_f003]);
    r.cpu.r[1] = 0x8000_0000;
    r.cpu.r[2] = 0x8000_0100;
    r.cpu.r[4] = 0x3001;
    r.put32(0x3000, &[0x4433_2211, 0x0000_0055]);
    // Each device access ends the run (the default stop_after_access).
    assert_eq!(r.cpu.run_interpreted(&mut r.dev, 100), (1, Step::Ran));
    assert_eq!(r.cpu.run_interpreted(&mut r.dev, 100), (1, Step::Ran));
    assert_eq!(r.cpu.run_interpreted(&mut r.dev, 100), (2, Step::Wait));
    assert_eq!(r.cpu.r[0], 0x1234_5678);
    assert_eq!(r.dev.log, [(false, 0x8000_0004, 4, 0), (true, 0x8000_0101, 1, 0x78)]);
    assert_eq!(r.cpu.r[3], 0x5544_3322);
}

#[test]
fn direct_dispatch_leaves_the_pc_operand_forms_to_the_generic_path() {
    // ADD r0,pc,#4 reads PC+8; MOV pc,r1 branches; LDR r2,[pc,#-4] reads
    // the WFI after it. All three are excluded from the specialised handlers.
    let mut r = Rig::arm(&[0xe28f_0004, 0xe1a0_f001]);
    r.cpu.r[1] = CODE + 0x100;
    r.put32(CODE + 0x100, &[0xe51f_2004, 0xe320_f003]);
    assert_eq!(r.cpu.run_interpreted(&mut r.dev, 100), (4, Step::Wait));
    assert_eq!(r.cpu.r[0], CODE + 12);
    assert_eq!(r.cpu.r[2], 0xe320_f003);
}

#[test]
fn exclusive_pairs_starting_at_pc_are_undefined_rather_than_a_host_panic() {
    // STREXD r0, pc, [r1] and LDREXD pc, [r1]: random code reached both.
    for word in [0xe1a1_0f9f, 0xe1b1_ff9f] {
        let mut r = Rig::arm(&[word]);
        r.cpu.r[1] = 0x2000;
        r.step();
        assert_eq!((r.cpu.mode(), r.cpu.pc()), (UND, 4), "{word:08x}");
    }
}
