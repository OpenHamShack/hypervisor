//! Host tests for the production RAM-test observer. Not part of the EL2 binary.
#![no_std]
#[cfg(test)] extern crate std;
#[cfg(test)] static OUTPUT: std::sync::Mutex<std::vec::Vec<std::string::String>> = std::sync::Mutex::new(std::vec::Vec::new());
#[cfg(test)] macro_rules! println { ($($x:tt)*) => { crate::OUTPUT.lock().unwrap().push(std::format!($($x)*)) }; }
#[cfg(test)] mod radio {
    pub mod control_trace {
        static mut CALLBACK: Option<fn(&str, &[u8])> = None;
        pub fn install(f: fn(&str, &[u8])) { unsafe { CALLBACK = Some(f); } }
        pub fn emit(k: &str, b: &[u8]) { unsafe { CALLBACK.unwrap()(k,b); } }
    }
}
#[cfg(test)] mod txcheck;
#[cfg(test)] #[test]
fn actual_observer_retains_order_byte_lanes_reset_and_validated_wire() {
    txcheck::install();
    txcheck::access(1,0x20100368,0xfcfe3108,4,0x40000,true);
    txcheck::access(2,1,0x08000004,1,0,false);
    txcheck::access(3,1,0x08000004,1,0,false); // Polls cannot fill the UART.
    txcheck::access(4,1,0x04000403,1,0x80,true);
    radio::control_trace::emit("serial", &[2,8,0,32,0,0,0]);
    radio::control_trace::emit("sub", &[0xfc,5,1,1]); // callback excludes FE
    txcheck::access(5,1,0x08000000,1,0x3a,true);
    txcheck::access(6,1,txcheck::guard_address(),4,0x39544457,true);
    txcheck::access(6,1,0xe820b000,4,2,true);
    txcheck::input(b"tx.key on\r");
    assert!(OUTPUT.lock().unwrap().iter().any(|s|s.contains("counters= tx attempts=")));
    assert!(OUTPUT.lock().unwrap().iter().any(|s|s.contains("store=e820b000/4/00000002")));
    for b in b"tx.status state=rx\n" { txcheck::access(7,1,0xe800700c,1,*b as u32,true); }
    txcheck::reset(8);
    txcheck::access(9,1,0x08000004,1,0,false);
    for b in b"TXCHECK COMPLETE\n" { txcheck::access(10,1,0xe800700c,1,*b as u32,true); }
    assert!(OUTPUT.lock().unwrap().last().unwrap().ends_with("event=end"));
    let rows=OUTPUT.lock().unwrap();
    assert_eq!(rows.iter().filter(|s| s.contains("read=")).count(),2);
    assert!(rows.iter().any(|s| s.contains("store=fcfe3108/4/00040000/20100368")));
    assert!(rows.iter().any(|s| s.contains("store=04000403/1/00000080")));
    assert!(rows.iter().any(|s| s.ends_with("sub=fc050101fe")));
    let release=rows.iter().position(|s| s.contains("store=08000000")).unwrap();
    let guard=rows.iter().position(|s| s.contains("store=0c5fffc0")).unwrap();
    assert!(release<guard);
    assert!(rows.iter().any(|s| s.contains("guest=tx.status state=rx")));
    for (i,r) in rows.iter().enumerate() { assert!(r.contains(&std::format!("seq={} ",i+1))); }
    // 7 Dec 2026: stock's own cold-boot TX self-test left CS1 +0x400 at a
    // value a later, real CI-V key-on happened to ask for again; the
    // whole-run dedup then never re-announced it, and fresh_reference() -
    // which only looks for a *new* bit23 store after the key-on it saw -
    // called a run that had plainly attempted one "stock never attempted TX
    // bit23" (private/fw/runs/20261207-201535-ic9700-tx770-stockfix-
    // stock-b). A console-send (any one, not just a key-on:
    // txcheck/evidence.py's window is always "after some input") must start
    // a fresh dedup window. One shared global table behind txcheck (SEQ,
    // ROWS, FIRST_CS, ...) with no test-only reset means this has to be the
    // same test, continuing the sequence above, rather than a second one
    // that would race or renumber against it.
    drop(rows);
    txcheck::access(11,1,0x04000488,4,0x12345678,true); // CS1 +0x488, a fresh address: logged
    txcheck::access(12,1,0x04000488,4,0x12345678,true); // same value: deduped
    txcheck::input(b"tx.key on\r");
    txcheck::access(13,1,0x04000488,4,0x12345678,true); // same value, but input() restarted the window
    let rows = OUTPUT.lock().unwrap();
    let stores = rows.iter().filter(|s| s.contains("store=04000488/4/12345678")).count();
    assert_eq!(stores, 2, "the pre-input repeat must stay deduped, but the first store after input() must not: {rows:?}");
    drop(rows);
    // 8 Dec 2026, the coordinator's own checklist item 1 (fmtx3-tx's
    // "PERMITTED"): one line on the first guest read of CS1 +0x7a0
    // (guest_rx::IDENT), showing the value actually returned, independent
    // of whatever hv/src/txcheck.rs's own change-only table does with it -
    // and only once, however many times it is read.
    txcheck::access(14,1,0x040007a0,4,0x4f48_5331,false);
    txcheck::access(15,1,0x040007a0,4,0x4f48_5331,false);
    txcheck::access(16,1,0x040007a0,4,0x1234_5678,false); // even a different value: still once
    let rows = OUTPUT.lock().unwrap();
    assert_eq!(rows.iter().filter(|s| s.contains("ident-read=4f485331")).count(), 1, "{rows:?}");
    assert!(!rows.iter().any(|s| s.contains("ident-read=12345678")), "{rows:?}");
    drop(rows);
    // Item 3, "RX words": CS1 TX words were watched on write only, so a
    // pure read (fmtx3-tx's own live check, never a write from it) never
    // printed anything to confirm what it saw. A read and a write of the
    // same word keep separate dedup slots, so neither direction's repeat
    // can hide the other's first line.
    txcheck::access(17,1,0x04000600,4,0x0000_0006,false); // fresh read: logged
    txcheck::access(18,1,0x04000600,4,0x0000_0006,false); // same value read again: deduped
    txcheck::access(19,1,0x04000600,4,0x0000_0006,true);  // the same value, but a store: logged anyway
    let rows = OUTPUT.lock().unwrap();
    assert_eq!(rows.iter().filter(|s| s.contains("read=04000600/4/00000006")).count(), 1, "{rows:?}");
    assert_eq!(rows.iter().filter(|s| s.contains("store=04000600/4/00000006")).count(), 1, "{rows:?}");
    drop(rows);
    // 8 Dec 2026, the coordinator's key-check: CS2+0xe (the select-1/2
    // transport strobe) used to be outside cpld0's old +0/+1-only range,
    // so only the very first CS2 access of the whole run (via first_cs)
    // ever printed it. Widening cpld0 to the full CS2 window must make
    // every later change print too, and a repeat of the same value must
    // still dedup exactly like every other watched word.
    txcheck::access(20,1,0x0800_000e,1,2,true); // CS2+0xe=2: select-2 strobe
    txcheck::access(21,1,0x0800_000e,1,2,true); // same value: deduped
    txcheck::access(22,1,0x0800_000e,1,0,true); // strobe released: logged
    let rows = OUTPUT.lock().unwrap();
    assert_eq!(rows.iter().filter(|s| s.contains("store=0800000e/1/00000002")).count(), 1, "{rows:?}");
    assert_eq!(rows.iter().filter(|s| s.contains("store=0800000e/1/00000000")).count(), 1, "{rows:?}");
    drop(rows);
    // 8 Dec 2026, the txvis widening: r6 keyed with no RF and made two more
    // writes than stock into CS1 +0x600..+0x64b per key period, but only
    // the nine CS1_TX words ever printed. Every CS1 +0x400..+0x7ff store
    // now prints, change-only and reset per input like CS1_TX; reads of the
    // new words still do not (the RX polling that once overflowed the ring).
    txcheck::access(23,0x2010_0a00,0x0400_0404,4,0x11,true);  // +404: never printed before
    txcheck::access(24,0x2010_0a00,0x0400_0404,4,0x11,true);  // repeat: deduped
    txcheck::access(25,0x2010_0a04,0x0400_0620,4,0x22,true);  // +620
    txcheck::access(26,0x2010_0a08,0x0400_0648,4,0x33,false); // a read of +648: not printed
    txcheck::input(b"tx.key on\r");
    txcheck::access(27,0x2010_0a00,0x0400_0404,4,0x11,true);  // same value, fresh window: printed
    let rows = OUTPUT.lock().unwrap();
    assert_eq!(rows.iter().filter(|s| s.contains("store=04000404/4/00000011/20100a00")).count(), 2, "{rows:?}");
    assert!(rows.iter().any(|s| s.contains("store=04000620/4/00000022/20100a04")), "{rows:?}");
    assert!(!rows.iter().any(|s| s.contains("04000648")), "{rows:?}");
    drop(rows);
    // A new word that turns out to be a loop rewriting a changing value
    // goes quiet after NEW_CAP lines in one window, says so once, and
    // prints again after the next input.
    for i in 0..100u32 { txcheck::access(28,1,0x0400_0630,4,i,true); }
    let rows = OUTPUT.lock().unwrap();
    assert_eq!(rows.iter().filter(|s| s.contains("store=04000630/")).count(), 32, "{rows:?}");
    assert_eq!(rows.iter().filter(|s| s.ends_with("quiet=04000630")).count(), 1, "{rows:?}");
    drop(rows);
    txcheck::input(b"tx.key off\r");
    txcheck::access(29,1,0x0400_0630,4,7,true);
    // ...while an existing CS1_TX word is never capped.
    for i in 0..100u32 { txcheck::access(30,1,0x0400_0704,4,i,true); }
    let rows = OUTPUT.lock().unwrap();
    assert_eq!(rows.iter().filter(|s| s.contains("store=04000630/")).count(), 33, "{rows:?}");
    assert_eq!(rows.iter().filter(|s| s.contains("store=04000704/")).count(), 100, "{rows:?}");
    drop(rows);
    // Every GPIO port, not just port 2: P5, P10 and the rest print as
    // `gpio <REG><port>=value/address/size/pc`, deduped on the register's
    // resulting value, so a set/reset write that changes nothing is
    // silent and one that does change it prints with the derived state.
    txcheck::access(31,0x2010_4000,0xfcfe_3014,2,0x0400,true);       // P5 = 0400: printed
    txcheck::access(32,0x2010_4004,0xfcfe_3114,4,0x0400_0400,true);  // PSR5 sets bit 10, already set: silent
    txcheck::access(33,0x2010_4008,0xfcfe_3114,4,0x0400_0000,true);  // PSR5 clears bit 10: printed, P5=0000
    txcheck::access(34,0x2010_400c,0xfcfe_3114,4,0x0400_0400,true);  // PSR5 sets it again: printed, though the same PSR value as two lines up
    txcheck::access(35,0x2010_4010,0xfcfe_3114,4,0x0008_0008,true);  // PSR5 moves only P5_3 (sub handshake): silent
    txcheck::access(36,0x2010_4014,0xfcfe_3114,4,0x0008_0000,true);  // ...either way
    txcheck::access(37,0x2010_4018,0xfcfe_3428,2,0x1234,true);       // PMC10: plain register, printed
    txcheck::access(38,0x2010_401c,0xfcfe_3428,2,0x1234,true);       // repeat: deduped
    txcheck::access(39,0x2010_4020,0xfcfe_3104,4,0x0003_0001,true);  // PSR1 on the EEPROM I2C pins only: silent
    txcheck::access(40,0x2010_4024,0xfcfe_7218,2,0x0001,true);       // PIPC6
    txcheck::access(41,0x2010_4028,0xfcfe_3714,2,0x0001,true);       // PNOT5 toggles bit 0: P5 0401
    txcheck::access(42,0x2010_402c,0xfcfe_3714,2,0x0001,true);       // ...and back: printed again, P5 0400
    let rows = OUTPUT.lock().unwrap();
    let g: std::vec::Vec<&str> = rows.iter().filter_map(|s| s.split_once(" gpio ").map(|x| x.1)).collect();
    assert_eq!(g, ["PSR2=00040000/fcfe3108/4/20100368 P2=0000", // the first test's port-2 store, now also here
                   "P5=00000400/fcfe3014/2/20104000",
                   "PSR5=04000000/fcfe3114/4/20104008 P5=0000",
                   "PSR5=04000400/fcfe3114/4/2010400c P5=0400",
                   "PMC10=00001234/fcfe3428/2/20104018",
                   "PIPC6=00000001/fcfe7218/2/20104024",
                   "PNOT5=00000001/fcfe3714/2/20104028 P5=0401",
                   "PNOT5=00000001/fcfe3714/2/2010402c P5=0400"], "{rows:?}");
    drop(rows);
    // Port 2 keeps its existing store= line, now beside its gpio one.
    txcheck::access(43,0x2010_4030,0xfcfe_3508,2,0xff40,true);
    let rows = OUTPUT.lock().unwrap();
    assert!(rows.iter().any(|s| s.contains("store=fcfe3508/2/0000ff40/20104030")), "{rows:?}");
    assert!(rows.iter().any(|s| s.ends_with("gpio PFC2=0000ff40/fcfe3508/2/20104030")), "{rows:?}");
    drop(rows);
    // MAIN's SCIF4 frames to the front unit: the radio crate emits each
    // FE..FD with the guest time it ended; the line carries that time (the
    // last access was earlier) and the raw frame, escapes intact.
    txcheck::access(44,1,0x0400_0400,4,0x0080_0100,true);
    let mut p = std::vec::Vec::from(50u64.to_le_bytes()); p.extend([0xfe, 0x01, 0x05, 0xfd]);
    radio::control_trace::emit("front", &p);
    // A frame stamped before the latest access never moves the clock back.
    let mut p = std::vec::Vec::from(45u64.to_le_bytes()); p.extend([0xfe, 0x03, 0xff, 0x0f, 0xfd]);
    radio::control_trace::emit("front", &p);
    let rows = OUTPUT.lock().unwrap();
    let n = rows.len();
    assert!(rows[n-2].ends_with("ns=50 front=fe0105fd"), "{rows:?}");
    assert!(rows[n-1].ends_with("ns=50 front=fe03ff0ffd"), "{rows:?}");
    drop(rows);
    // test-sub-stall's whole SUB-link frames both ways: direction letter
    // then every byte, stamped with the model's own time and never deduped.
    for _ in 0..2 {
        let mut p = std::vec::Vec::from(60u64.to_le_bytes()); p.extend([b'M', 0xfc, 0x05, 0x01, 0x01, 0xfe]);
        radio::control_trace::emit("subwire", &p);
    }
    let mut p = std::vec::Vec::from(61u64.to_le_bytes()); p.extend([b'S', 0xfc, 0x2d, 0x01, 0x02, 0xfe]);
    radio::control_trace::emit("subwire", &p);
    let rows = OUTPUT.lock().unwrap();
    let n = rows.len();
    assert!(rows[n-3].ends_with("ns=60 subwire=4dfc050101fe") && rows[n-2].ends_with("ns=60 subwire=4dfc050101fe"), "{rows:?}");
    assert!(rows[n-1].ends_with("ns=61 subwire=53fc2d0102fe"), "{rows:?}");
    for (i,r) in rows.iter().enumerate() { assert!(r.contains(&std::format!("seq={} ",i+1)), "{r}"); }
}
