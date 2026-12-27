; Independent synthetic TI CGT 8.3.14 assembler inputs; no radio bytes.
    .text
    RCPDP .S1 A19:A18,A5:A4
    NOP 9
    RCPSP .S2X A2,B4
    NOP 9
    SUB .L1 A1,B2,A5:A4
    SUB .L2X A1,B2,B5:B4
    SUB .L1 -3,A7:A6,A5:A4
