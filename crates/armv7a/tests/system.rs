//! Secure A9 system semantics: the Secure-state behaviour a Cortex-A9 boot sees.
//! Architecture references: DDI 0406C.d B1.3.3, B1.8.10, B4.1.40 and B9.3.
use armv7a::{Bus, Cpu, FIQ, SVC, USR};

const CODE: u32 = 0x1000;
const FRAME: u32 = 0x8000;
const AF: u32 = 0x140;

struct NoDevices;
impl Bus for NoDevices {
    fn read(&mut self, address: u32, _: u8) -> u32 {
        panic!("unexpected device read {address:x}")
    }
    fn write(&mut self, address: u32, _: u8, _: u32) {
        panic!("unexpected device write {address:x}")
    }
}
struct Rig {
    cpu: Cpu,
    ram: Vec<u8>,
    decoded: bool,
}
impl Rig {
    fn new(words: &[u32], decoded: bool) -> Self {
        let mut ram = vec![0; 0x10000];
        for (k, word) in words.iter().enumerate() {
            let start = CODE as usize + k * 4;
            ram[start..start + 4].copy_from_slice(&word.to_le_bytes());
        }
        let mut cpu = Cpu::new();
        unsafe { cpu.map(0, ram.len() as u32, ram.as_mut_ptr()) };
        cpu.set_cpsr(SVC);
        cpu.set_pc(CODE);
        assert_eq!(cpu.cp15.scr, 0);
        assert_eq!(cpu.cp15.sctlr & (1 << 27), 0);
        Self { cpu, ram, decoded }
    }
    fn step(&mut self) {
        if self.decoded {
            self.cpu.step(&mut NoDevices);
        } else {
            assert_eq!(self.cpu.run_interpreted(&mut NoDevices, 1).0, 1);
        }
    }
}

#[test]
fn secure_cps_and_msr_can_set_and_clear_interrupt_masks() {
    // B1.3.3 CPSRWriteByInstr; B9.3.2 CPS; B9.3.12 MSR (register).
    for decoded in [false, true] {
        for initial in (0..8).map(|x| x << 6) {
            for (word, requested) in [
                (0xf10c_00c0, initial | 0xc0), // CPSID if
                (0xf108_01c0, 0),              // CPSIE aif
            ] {
                let mut r = Rig::new(&[word], decoded);
                r.cpu.set_cpsr(0xa80b_0000 | initial | SVC);
                r.step();
                assert_eq!(r.cpu.cpsr(), 0xa80b_0000 | requested | SVC);
                assert_eq!(r.cpu.pc(), CODE + 4);
            }
            for requested in (0..4).map(|x| x << 6) {
                let mut r = Rig::new(&[0xe121_f000], decoded); // MSR CPSR_c,R0
                r.cpu.set_cpsr(0x5805_0000 | initial | SVC);
                r.cpu.r[0] = requested | SVC;
                r.step();
                // The c mask writes I/F, preserving A and every upper byte.
                assert_eq!(
                    r.cpu.cpsr(),
                    0x5805_0000 | (initial & 0x100) | requested | SVC
                );
            }
        }
        // B9.3.1: Thumb CPS shares the same architectural mask controls.
        for (halfword, initial, expected) in [(0xb673u32, 0, 0xc0), (0xb667, 0x1c0, 0)] {
            let mut r = Rig::new(&[halfword], decoded);
            r.cpu.set_cpsr(initial | SVC | 0x20);
            r.step();
            assert_eq!(r.cpu.cpsr(), expected | SVC | 0x20);
            assert_eq!(r.cpu.pc(), CODE + 2);
        }
    }
}

#[test]
fn secure_subs_and_rfe_restore_both_af_bits_in_both_directions() {
    // B1.8.10, B9.3.13 and B9.3.20. In particular RFE restores the masks
    // from memory, and writeback happens before the mode/bank changes.
    for decoded in [false, true] {
        for initial in [0, 0x40, 0x100, AF] {
            for restored in [0, 0x40, 0x100, AF] {
                for mode in [USR, FIQ, SVC] {
                    for thumb in [0, 0x20] {
                        for word in [0xe25e_f008, 0xf890_0a00, 0xf8b0_0a00] {
                            let mut r = Rig::new(&[word], decoded);
                            let psr = 0x980a_0000 | restored | mode | thumb;
                            r.cpu.set_cpsr(initial | SVC);
                            r.cpu.set_spsr(psr);
                            r.cpu.r[14] = 0x120b; // SUBS target = 0x1203
                            r.cpu.r[0] = FRAME;
                            if mode != SVC {
                                r.cpu.set_reg_of(mode, 13, 0x8400);
                            }
                            r.ram[FRAME as usize..FRAME as usize + 4]
                                .copy_from_slice(&0x1203u32.to_le_bytes());
                            r.ram[FRAME as usize + 4..FRAME as usize + 8]
                                .copy_from_slice(&psr.to_le_bytes());
                            r.step();
                            assert_eq!(r.cpu.cpsr(), psr, "{word:08x}");
                            assert_eq!(r.cpu.pc(), if thumb == 0 { 0x1200 } else { 0x1202 });
                            assert_eq!(r.cpu.r[0], FRAME + if word == 0xf8b0_0a00 { 8 } else { 0 });
                            assert_eq!(r.cpu.spsr_of(SVC), psr);
                            if mode != SVC {
                                assert_eq!(r.cpu.r[13], 0x8400);
                            }
                        }
                    }
                }
            }
        }
    }
}

#[test]
fn secure_cpacr_readback_and_vfp_access_use_the_same_register() {
    // B4.1.40: CPACR is RW in Secure PL1. cp10/cp11=01 grants PL1 only;
    // 11 grants PL0 too. NSACR=0 does not hide the Secure view.
    for decoded in [false, true] {
        for cpacr in [0, 0x0050_0000, 0x00f0_0000] {
            for mode in [SVC, USR] {
                let mut r = Rig::new(
                    &[
                        0xee01_0f50, // MCR p15,0,R0,c1,c0,2
                        0xf57f_f06f, // ISB
                        0xee11_1f50, // MRC p15,0,R1,c1,c0,2
                        0xee00_2a10, // VMOV S0,R2
                    ],
                    decoded,
                );
                r.cpu.r[0] = cpacr;
                r.cpu.r[2] = 0x3f80_0000;
                r.cpu.vfp.fpexc = 1 << 30;
                r.step();
                r.step();
                r.step();
                assert_eq!(r.cpu.r[1], cpacr);
                assert_eq!(r.cpu.cp15.cpacr, cpacr);
                assert_eq!(r.cpu.cp15.nsacr, 0);
                r.cpu.set_cpsr(mode);
                r.step();
                let granted = cpacr == 0x00f0_0000 || (cpacr == 0x0050_0000 && mode == SVC);
                if granted {
                    assert_eq!(r.cpu.mode(), mode);
                    assert_eq!(r.cpu.vfp.s(0), 0x3f80_0000);
                } else {
                    assert_eq!(r.cpu.mode(), armv7a::UND);
                    assert_eq!(r.cpu.vfp.s(0), 0);
                }
            }
        }
    }
}
