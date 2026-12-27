use armdis::{Flow, Mode, cp15_name, decode};

// DDI 0388I chapter 4, c0..c15 summaries. Keys are (CRn, opc1, CRm, opc2),
// not assembler operand order. Maintenance names describe the selector even
// for a direction that hardware would reject; this lookup is not an emulator.
const REGISTERS: &[(u8, u8, u8, u8, &str)] = &[
    (0, 0, 0, 0, "MIDR"),                // CRn=0 opc1=0 CRm=0 opc2=0
    (0, 0, 0, 1, "CTR"),                 // CRn=0 opc1=0 CRm=0 opc2=1
    (0, 0, 0, 2, "TCMTR"),               // CRn=0 opc1=0 CRm=0 opc2=2
    (0, 0, 0, 3, "TLBTR"),               // CRn=0 opc1=0 CRm=0 opc2=3
    (0, 0, 0, 5, "MPIDR"),               // CRn=0 opc1=0 CRm=0 opc2=5
    (0, 0, 0, 6, "REVIDR"),              // CRn=0 opc1=0 CRm=0 opc2=6
    (0, 0, 1, 0, "ID_PFR0"),             // CRn=0 opc1=0 CRm=1 opc2=0
    (0, 0, 1, 1, "ID_PFR1"),             // CRn=0 opc1=0 CRm=1 opc2=1
    (0, 0, 1, 2, "ID_DFR0"),             // CRn=0 opc1=0 CRm=1 opc2=2
    (0, 0, 1, 3, "ID_AFR0"),             // CRn=0 opc1=0 CRm=1 opc2=3
    (0, 0, 1, 4, "ID_MMFR0"),            // CRn=0 opc1=0 CRm=1 opc2=4
    (0, 0, 1, 5, "ID_MMFR1"),            // CRn=0 opc1=0 CRm=1 opc2=5
    (0, 0, 1, 6, "ID_MMFR2"),            // CRn=0 opc1=0 CRm=1 opc2=6
    (0, 0, 1, 7, "ID_MMFR3"),            // CRn=0 opc1=0 CRm=1 opc2=7
    (0, 0, 2, 0, "ID_ISAR0"),            // CRn=0 opc1=0 CRm=2 opc2=0
    (0, 0, 2, 1, "ID_ISAR1"),            // CRn=0 opc1=0 CRm=2 opc2=1
    (0, 0, 2, 2, "ID_ISAR2"),            // CRn=0 opc1=0 CRm=2 opc2=2
    (0, 0, 2, 3, "ID_ISAR3"),            // CRn=0 opc1=0 CRm=2 opc2=3
    (0, 0, 2, 4, "ID_ISAR4"),            // CRn=0 opc1=0 CRm=2 opc2=4
    (0, 1, 0, 0, "CCSIDR"),              // CRn=0 opc1=1 CRm=0 opc2=0
    (0, 1, 0, 1, "CLIDR"),               // CRn=0 opc1=1 CRm=0 opc2=1
    (0, 1, 0, 7, "AIDR"),                // CRn=0 opc1=1 CRm=0 opc2=7
    (0, 2, 0, 0, "CSSELR"),              // CRn=0 opc1=2 CRm=0 opc2=0
    (1, 0, 0, 0, "SCTLR"),               // CRn=1 opc1=0 CRm=0 opc2=0
    (1, 0, 0, 1, "ACTLR"),               // CRn=1 opc1=0 CRm=0 opc2=1
    (1, 0, 0, 2, "CPACR"),               // CRn=1 opc1=0 CRm=0 opc2=2
    (1, 0, 1, 0, "SCR"),                 // CRn=1 opc1=0 CRm=1 opc2=0
    (1, 0, 1, 1, "SDER"),                // CRn=1 opc1=0 CRm=1 opc2=1
    (1, 0, 1, 2, "NSACR"),               // CRn=1 opc1=0 CRm=1 opc2=2
    (1, 0, 1, 3, "VCR"),                 // CRn=1 opc1=0 CRm=1 opc2=3
    (2, 0, 0, 0, "TTBR0"),               // CRn=2 opc1=0 CRm=0 opc2=0
    (2, 0, 0, 1, "TTBR1"),               // CRn=2 opc1=0 CRm=0 opc2=1
    (2, 0, 0, 2, "TTBCR"),               // CRn=2 opc1=0 CRm=0 opc2=2
    (3, 0, 0, 0, "DACR"),                // CRn=3 opc1=0 CRm=0 opc2=0
    (5, 0, 0, 0, "DFSR"),                // CRn=5 opc1=0 CRm=0 opc2=0
    (5, 0, 0, 1, "IFSR"),                // CRn=5 opc1=0 CRm=0 opc2=1
    (5, 0, 1, 0, "ADFSR"),               // CRn=5 opc1=0 CRm=1 opc2=0
    (5, 0, 1, 1, "AIFSR"),               // CRn=5 opc1=0 CRm=1 opc2=1
    (6, 0, 0, 0, "DFAR"),                // CRn=6 opc1=0 CRm=0 opc2=0
    (6, 0, 0, 2, "IFAR"),                // CRn=6 opc1=0 CRm=0 opc2=2
    (7, 0, 0, 4, "WFI"),                 // CRn=7 opc1=0 CRm=0 opc2=4
    (7, 0, 1, 0, "ICIALLUIS"),           // CRn=7 opc1=0 CRm=1 opc2=0
    (7, 0, 1, 6, "BPIALLIS"),            // CRn=7 opc1=0 CRm=1 opc2=6
    (7, 0, 4, 0, "PAR"),                 // CRn=7 opc1=0 CRm=4 opc2=0
    (7, 0, 5, 0, "ICIALLU"),             // CRn=7 opc1=0 CRm=5 opc2=0
    (7, 0, 5, 1, "ICIMVAU"),             // CRn=7 opc1=0 CRm=5 opc2=1
    (7, 0, 5, 4, "ISB"),                 // CRn=7 opc1=0 CRm=5 opc2=4
    (7, 0, 5, 6, "BPIALL"),              // CRn=7 opc1=0 CRm=5 opc2=6
    (7, 0, 6, 1, "DCIMVAC"),             // CRn=7 opc1=0 CRm=6 opc2=1
    (7, 0, 6, 2, "DCISW"),               // CRn=7 opc1=0 CRm=6 opc2=2
    (7, 0, 8, 0, "ATS1CPR"),             // CRn=7 opc1=0 CRm=8 opc2=0
    (7, 0, 8, 1, "ATS1CPW"),             // CRn=7 opc1=0 CRm=8 opc2=1
    (7, 0, 8, 2, "ATS1CUR"),             // CRn=7 opc1=0 CRm=8 opc2=2
    (7, 0, 8, 3, "ATS1CUW"),             // CRn=7 opc1=0 CRm=8 opc2=3
    (7, 0, 8, 4, "ATS1NSOPR"),           // CRn=7 opc1=0 CRm=8 opc2=4
    (7, 0, 8, 5, "ATS1NSOPW"),           // CRn=7 opc1=0 CRm=8 opc2=5
    (7, 0, 8, 6, "ATS1NSOUR"),           // CRn=7 opc1=0 CRm=8 opc2=6
    (7, 0, 8, 7, "ATS1NSOUW"),           // CRn=7 opc1=0 CRm=8 opc2=7
    (7, 0, 10, 1, "DCCVAC"),             // CRn=7 opc1=0 CRm=10 opc2=1
    (7, 0, 10, 2, "DCCSW"),              // CRn=7 opc1=0 CRm=10 opc2=2
    (7, 0, 10, 4, "DSB"),                // CRn=7 opc1=0 CRm=10 opc2=4
    (7, 0, 10, 5, "DMB"),                // CRn=7 opc1=0 CRm=10 opc2=5
    (7, 0, 11, 1, "DCCVAU"),             // CRn=7 opc1=0 CRm=11 opc2=1
    (7, 0, 14, 1, "DCCIMVAC"),           // CRn=7 opc1=0 CRm=14 opc2=1
    (7, 0, 14, 2, "DCCISW"),             // CRn=7 opc1=0 CRm=14 opc2=2
    (8, 0, 3, 0, "TLBIALLIS"),           // CRn=8 opc1=0 CRm=3 opc2=0
    (8, 0, 3, 1, "TLBIMVAIS"),           // CRn=8 opc1=0 CRm=3 opc2=1
    (8, 0, 3, 2, "TLBIASIDIS"),          // CRn=8 opc1=0 CRm=3 opc2=2
    (8, 0, 3, 3, "TLBIMVAAIS"),          // CRn=8 opc1=0 CRm=3 opc2=3
    (9, 0, 12, 0, "PMCR"),               // CRn=9 opc1=0 CRm=12 opc2=0
    (9, 0, 12, 1, "PMCNTENSET"),         // CRn=9 opc1=0 CRm=12 opc2=1
    (9, 0, 12, 2, "PMCNTENCLR"),         // CRn=9 opc1=0 CRm=12 opc2=2
    (9, 0, 12, 3, "PMOVSR"),             // CRn=9 opc1=0 CRm=12 opc2=3
    (9, 0, 12, 4, "PMSWINC"),            // CRn=9 opc1=0 CRm=12 opc2=4
    (9, 0, 12, 5, "PMSELR"),             // CRn=9 opc1=0 CRm=12 opc2=5
    (9, 0, 13, 0, "PMCCNTR"),            // CRn=9 opc1=0 CRm=13 opc2=0
    (9, 0, 13, 1, "PMXEVTYPER"),         // CRn=9 opc1=0 CRm=13 opc2=1
    (9, 0, 13, 2, "PMXEVCNTR"),          // CRn=9 opc1=0 CRm=13 opc2=2
    (9, 0, 14, 0, "PMUSERENR"),          // CRn=9 opc1=0 CRm=14 opc2=0
    (9, 0, 14, 1, "PMINTENSET"),         // CRn=9 opc1=0 CRm=14 opc2=1
    (9, 0, 14, 2, "PMINTENCLR"),         // CRn=9 opc1=0 CRm=14 opc2=2
    (10, 0, 0, 0, "TLB_LOCKDOWN"),       // CRn=10 opc1=0 CRm=0 opc2=0
    (10, 0, 2, 0, "PRRR"),               // CRn=10 opc1=0 CRm=2 opc2=0
    (10, 0, 2, 1, "NMRR"),               // CRn=10 opc1=0 CRm=2 opc2=1
    (11, 0, 0, 0, "PLEIDR"),             // CRn=11 opc1=0 CRm=0 opc2=0
    (11, 0, 0, 2, "PLEASR"),             // CRn=11 opc1=0 CRm=0 opc2=2
    (11, 0, 0, 4, "PLEFSR"),             // CRn=11 opc1=0 CRm=0 opc2=4
    (11, 0, 1, 0, "PLEUAR"),             // CRn=11 opc1=0 CRm=1 opc2=0
    (11, 0, 1, 1, "PLEPCR"),             // CRn=11 opc1=0 CRm=1 opc2=1
    (12, 0, 0, 0, "VBAR"),               // CRn=12 opc1=0 CRm=0 opc2=0
    (12, 0, 0, 1, "MVBAR"),              // CRn=12 opc1=0 CRm=0 opc2=1
    (12, 0, 1, 0, "ISR"),                // CRn=12 opc1=0 CRm=1 opc2=0
    (12, 0, 1, 1, "VIR"),                // CRn=12 opc1=0 CRm=1 opc2=1
    (13, 0, 0, 0, "FCSEIDR"),            // CRn=13 opc1=0 CRm=0 opc2=0
    (13, 0, 0, 1, "CONTEXTIDR"),         // CRn=13 opc1=0 CRm=0 opc2=1
    (13, 0, 0, 2, "TPIDRURW"),           // CRn=13 opc1=0 CRm=0 opc2=2
    (13, 0, 0, 3, "TPIDRURO"),           // CRn=13 opc1=0 CRm=0 opc2=3
    (13, 0, 0, 4, "TPIDRPRW"),           // CRn=13 opc1=0 CRm=0 opc2=4
    (15, 0, 0, 0, "POWER_CONTROL"),      // CRn=15 opc1=0 CRm=0 opc2=0
    (15, 0, 1, 0, "NEON_BUSY"),          // CRn=15 opc1=0 CRm=1 opc2=0
    (15, 4, 0, 0, "CBAR"),               // CRn=15 opc1=4 CRm=0 opc2=0
    (15, 5, 4, 2, "TLB_LOCKDOWN_READ"),  // CRn=15 opc1=5 CRm=4 opc2=2
    (15, 5, 4, 4, "TLB_LOCKDOWN_WRITE"), // CRn=15 opc1=5 CRm=4 opc2=4
    (15, 5, 5, 2, "TLB_VA"),             // CRn=15 opc1=5 CRm=5 opc2=2
    (15, 5, 6, 2, "TLB_PA"),             // CRn=15 opc1=5 CRm=6 opc2=2
    (15, 5, 7, 2, "TLB_ATTRIBUTES"),     // CRn=15 opc1=5 CRm=7 opc2=2
    (8, 0, 5, 0, "TLBIALL"),             // CRn=8 opc1=0 CRm=5 opc2=0
    (8, 0, 5, 1, "TLBIMVA"),             // CRn=8 opc1=0 CRm=5 opc2=1
    (8, 0, 5, 2, "TLBIASID"),            // CRn=8 opc1=0 CRm=5 opc2=2
    (8, 0, 5, 3, "TLBIMVAA"),            // CRn=8 opc1=0 CRm=5 opc2=3
    (8, 0, 6, 0, "TLBIALL"),             // CRn=8 opc1=0 CRm=6 opc2=0
    (8, 0, 6, 1, "TLBIMVA"),             // CRn=8 opc1=0 CRm=6 opc2=1
    (8, 0, 6, 2, "TLBIASID"),            // CRn=8 opc1=0 CRm=6 opc2=2
    (8, 0, 6, 3, "TLBIMVAA"),            // CRn=8 opc1=0 CRm=6 opc2=3
    (8, 0, 7, 0, "TLBIALL"),             // CRn=8 opc1=0 CRm=7 opc2=0
    (8, 0, 7, 1, "TLBIMVA"),             // CRn=8 opc1=0 CRm=7 opc2=1
    (8, 0, 7, 2, "TLBIASID"),            // CRn=8 opc1=0 CRm=7 opc2=2
    (8, 0, 7, 3, "TLBIMVAA"),            // CRn=8 opc1=0 CRm=7 opc2=3
];

#[test]
fn every_name_round_trips_in_both_transfer_directions() {
    for &(n, op1, m, op2, name) in REGISTERS {
        assert_eq!(cp15_name(n, op1, m, op2), Some(name));
        for (load, mnemonic) in [(0, "mcr"), (1, "mrc")] {
            let word = 0xee000f10u32
                | (load << 20)
                | ((op1 as u32) << 21)
                | ((n as u32) << 16)
                | ((op2 as u32) << 5)
                | m as u32;
            let i = decode(&word.to_le_bytes(), 0, Mode::Arm);
            assert!(!i.undefined, "{word:08x}");
            assert_eq!(
                i.text.as_str(),
                format!("{mnemonic} p15, {op1}, r0, c{n}, c{m}, {op2} ; {name}")
            );
            assert_eq!((i.flow, i.target, i.extension), (Flow::Next, None, None));
        }
    }
}

#[test]
fn all_other_selectors_have_no_comment() {
    let mut named = 0;
    for n in 0..16 {
        for op1 in 0..8 {
            for m in 0..16 {
                for op2 in 0..8 {
                    let expected = REGISTERS
                        .iter()
                        .find(|&&(a, b, c, d, _)| (a, b, c, d) == (n, op1, m, op2))
                        .map(|r| r.4);
                    assert_eq!(cp15_name(n, op1, m, op2), expected);
                    if expected.is_some() {
                        named += 1;
                        continue;
                    }
                    for (load, mnemonic) in [(0, "mcr"), (1, "mrc")] {
                        let word = 0xee000f10u32
                            | (load << 20)
                            | ((op1 as u32) << 21)
                            | ((n as u32) << 16)
                            | ((op2 as u32) << 5)
                            | m as u32;
                        let i = decode(&word.to_le_bytes(), 0, Mode::Arm);
                        assert!(!i.undefined);
                        assert_eq!(
                            i.text.as_str(),
                            format!("{mnemonic} p15, {op1}, r0, c{n}, c{m}, {op2}")
                        );
                    }
                }
            }
        }
    }
    assert_eq!(
        named,
        REGISTERS.len(),
        "duplicate or untested table entries"
    );
    for (n, op1, m, op2) in [
        (16, 0, 0, 0),
        (0, 8, 0, 0),
        (0, 0, 16, 0),
        (0, 0, 0, 8),
        (255, 255, 255, 255),
    ] {
        assert_eq!(cp15_name(n, op1, m, op2), None);
    }
}
