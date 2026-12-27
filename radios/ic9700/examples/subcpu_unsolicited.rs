//! Original pin/SPI timing experiment, not a replacement protocol model.
//! stdout may contain firmware state: redirect into ignored private/out/.
use ic9700::stm32f030::{Machine, HZ};

/// One SCIF3 byte at stock's 2 Mbit/s.
const BYTE_NS: u64 = 4_000;

const US: u64 = 1000;
const POLL: &[u8] = &[0xfc, 6, 0x20, 0xfe];
fn threshold_frame(value: u16) -> [u8; 9] {
    let (hi, lo)=((value>>7) as u8,(value&127) as u8);
    [0xfc,13,hi,lo,hi,lo,hi,lo,0xfe]
}
#[derive(Clone, Copy, Debug)]
struct Change { adc: [u16; 6], contacts: u8 }
#[derive(Clone)]
struct Link { m: Machine, now: u64, event: Option<(u64, Change)>, injected: Option<(u64, u32, u8, u32)>, status: Option<u8> }
impl Link {
    fn run(&mut self, ns: u64) { self.m.run_until(ns / 1000 * 48 + ns % 1000 * 48 / 1000); self.now = ns; }
    fn wait(&mut self, ns: u64) {
        let end = self.now + ns;
        if let Some((at, c)) = self.event.filter(|(at, _)| *at <= end) {
            assert!(at >= self.now); self.run(at); self.apply(c); self.event = None;
            self.injected = Some((at, self.m.cpu.r[15], self.m.hw.ram[0xff], self.m.cpu.exception()));
        }
        self.run(end);
    }
    fn apply(&mut self, c: Change) {
        self.m.hw.adc_values[..6].copy_from_slice(&c.adc);
        self.m.hw.epoch += 1;
        for i in 0..2 { self.m.hw.pin(1, i, c.contacts & (1 << i) != 0); }
    }
    fn ack(&self) -> bool { self.m.hw.output(1, 7) }
    fn high(&self) -> bool { self.m.hw.output(1, 4) }
    fn pin(&mut self, bit: u32, high: bool) { self.m.hw.pin(1, bit, high); }
    // Stock's SCIF3 byte clock: SCSMR 0x80, SCBRR 7 = P1phi/32 = 2 Mbit/s,
    // 4 us a byte (notes/ic9700-subcpu-real.md). cmpflip-p2 used 8 us.
    fn byte(&mut self, b: u8) -> u8 { self.wait(BYTE_NS); self.m.hw.spi_byte(b) }
    fn send(&mut self, bytes: &[u8]) -> bool {
        if !self.ack() { return false; }
        self.pin(6, false);
        for _ in 0..1000 { if !self.ack() { break; } self.wait(US); }
        if self.ack() { self.pin(6, true); return false; }
        for &b in bytes { self.byte(b); }
        self.wait(8*US); self.pin(6, true);
        for _ in 0..1000 { if self.ack() { return true; } self.wait(US); }
        false
    }
    fn collect(&mut self, stock: bool, phase: &str, offset: u64, change: Change) -> bool {
        for _ in 0..1000 { if !self.high() { break; } self.wait(US); }
        if self.high() { return false; }
        self.pin(5, false);
        if phase == "send" { self.event = Some((self.now + offset, change)); }
        self.wait(50*US); // OHS stock-matched setup; NEVER shortened
        if phase == "reply" { self.event = Some((self.now + offset, change)); }
        let (mut junk, mut started, mut stored, mut ended, mut escaped) = (0, false, 0, false, false);
        let mut section = None;
        // 52 payload bytes plus offset, after decoding. Stock's index
        // includes FC (1) and offset (2), and stops at 0x36. Neither
        // leading junk nor FF escape prefixes consume payload slots.
        for _ in 0..(10+2*54+4) {
            let mut b = self.byte(0);
            if !started && b != 0xfc { junk += 1; if junk >= 10 { break; } continue; }
            started = true;
            if escaped {
                if !(0x0b..=0x0f).contains(&b) { break; }
                escaped = false; b += 0xf0;
            } else if b == 0xfc { stored = 0; section = None; continue; }
            else if b == 0xfe { ended = true; break; }
            else if b == 0xff { escaped = true; continue; }
            if stored == 53 { break; }
            if stored == 0 { section = Some(b); }
            else if section.map(|off| off as usize + stored - 1) == Some(0x33) { self.status = Some(b); }
            stored += 1;
            if stock && stored + 1 >= 0x36 { break; }
        }
        if phase == "cleanup" {
            // Deliberately hold PB5 through expiry, as the old slow OHS
            // collector did. ADC/contact events really occur inside TIM14.
            let (_, _, timer) = self.m.hw.link_diagnostics();
            let remain = (timer[5]+1).saturating_sub(timer[3]) as u64;
            self.wait((remain * (timer[4]+1) as u64 * 1_000_000_000).div_ceil(HZ) + US);
            assert_ne!(self.m.cpu.exception(), 0);
            self.event = Some((self.now + offset, change)); self.wait(251*US);
        }
        self.pin(5, true); self.wait(US*1000);
        ended
    }
    fn drain(&mut self, stock: bool) {
        for _ in 0..8 { if self.high() { break; } assert!(self.collect(stock, "", 0, Change { adc: [512;6], contacts: 3 })); }
    }
    fn healthy(&self) {
        assert_eq!(self.m.cpu.fault, None); assert_eq!(self.m.hw.bad_memory, None);
        assert_eq!(self.m.hw.pf0_high, 0); assert_eq!(self.m.hw.gpio[5][5] & 0xc3, 0);
        assert_eq!(self.m.hw.accesses_overflow, 0);
        assert!(self.m.hw.accesses[..self.m.hw.accesses_n].iter().all(|a| a.modelled));
    }
    fn diag(&self, name: &str) {
        let r=&self.m.hw.ram; let (spi,dma,tim)=self.m.hw.link_diagnostics();
        println!("{{\"diagnostic\":\"{name}\",\"ns\":{},\"pc\":{},\"exception\":{},\"state\":{},\"flags\":[{},{}],\"pending\":[{},{},{}],\"ack_high\":{},\"offer_high\":{},\"spi\":{spi:?},\"dma\":{dma:?},\"tim14\":{tim:?}}}", self.now,self.m.cpu.r[15],self.m.cpu.exception(),r[0xff],r[0x168],r[0x169],r[0x16c],r[0x105],r[0xda],self.ack(),self.high());
    }
}
fn cold() -> Link {
    let rom = include_bytes!(env!("ICOM_SUBCPU_IMAGE"));
    let mut l=Link { m: Machine::new(rom),now:0,event:None,injected:None,status:None };
    l.wait(2_000*US); l
}
fn boot() -> Link {
    let mut l=cold();assert!(l.send(&[0xfb,1,0xfe])); l.wait(2_000*US); l.drain(false); l.healthy(); l
}
fn controls(base: &Link) {
    // The startup dispatcher acknowledges FC frames, but does not run the
    // reply builder until the ordinary FB 01 initialization handshake.
    let mut l=cold();
    for _ in 0..3 {assert!(l.send(POLL));l.wait(1000*US);assert!(l.high());}
    l.diag("pre_fb01_ack_without_offer");
    assert!(l.send(&[0xfb,1,0xfe]));l.wait(2000*US);assert!(!l.high());l.drain(false);l.healthy();
    // Longer than RX DMA: the extra bytes sit in FIFO, then assert OVR.
    for extra in 1..=6 {
        let mut l=base.clone(); let mut f=vec![0xfc,0]; f.resize(21,0); f.push(0xfe); f.resize(22+extra,0);
        assert!(l.send(&f)); l.wait(1000*US); l.diag(&format!("rx22_plus_{extra}"));
        assert_eq!(l.m.hw.ram[0xff],if extra<=4 {0} else {3});
        let next=l.send(POLL); l.wait(1000*US); l.diag(&format!("rx22_plus_{extra}_next_ack_{next}")); l.healthy();
        assert_eq!(next,extra<=4);
        if next {assert!(l.collect(false,"",0,Change{adc:[512;6],contacts:3}));}
    }
    // PB5 low suppresses offers, but retains the pending work. Raising it
    // alone must re-offer, without any reset or extra control bytes.
    let mut l=base.clone(); l.pin(5,false); assert!(l.send(POLL)); l.wait(601_000*US);
    assert!(l.high()); l.diag("pb5_low_601ms");
    assert!(l.send(POLL));l.wait(1000*US);assert!(l.high());
    l.pin(5,true); l.wait(1000*US); assert!(!l.high()); l.diag("pb5_release_recovers"); l.drain(false);
    // Overrun recovery candidates each start from the identical fault.
    let mut l=base.clone(); let mut f=vec![0xfc,0]; f.resize(21,0); f.push(0xfe); f.resize(28,0);
    assert!(l.send(&f)); l.wait(1000*US);
    for (name,frame) in [("fb01",&[0xfb,1,0xfe][..]),("status",&[0xfc,6,8,0xfe]),("id",&[0xfc,6,0x10,0xfe]),("poll",POLL)] {
        let mut p=l.clone(); p.wait(601_000*US); let ack=p.send(frame); p.wait(2000*US); p.diag(&format!("ovr_recovery_{name}_ack_{ack}")); p.healthy();assert!(!ack);assert_eq!(p.m.hw.ram[0xff],3);
    }
}
fn main() {
    let step: u64=std::env::args().nth(1).map(|s|s.parse().unwrap()).unwrap_or(1); assert!((1..=250).contains(&step));
    let base=boot(); controls(&base);
    let mut count=0; let mut failed=0; let mut injected=0;
    for stock in [false,true] {
        // A fresh request can interrupt construction or abort an uncollected
        // unsolicited offer. It must still get a fresh ACK and later reply.
        for offset_us in (0..=250).step_by(step as usize) {
            let mut l=base.clone();assert!(l.send(POLL));l.wait(offset_us*US);
            assert!(l.send(POLL));assert!(l.collect(stock,"",0,Change{adc:[512;6],contacts:3}));l.drain(stock);l.healthy();
        }
        for kind in 0..14 {
            let mut baseline=Change{adc:[464,464,464,127,127,127],contacts:3};
            let mut change=baseline; change.adc[3..].copy_from_slice(&[128,126,140]);
            if kind<6 { let ch=kind/2; if kind%2==0 {change.adc[ch]=466;} else {baseline.adc[ch]=466;} }
            else if kind<10 { let bit=(kind-6)/2; if kind%2==0 {change.contacts &= !(1<<bit);} else {baseline.contacts &= !(1<<bit);} }
            else if kind<12 { if kind==10 {change.adc[..3].fill(466);change.contacts=0;} else {baseline.adc[..3].fill(466);baseline.contacts=0;} }
            // Threshold changes are legal *experiments*, not proposed
            // recovery commands. Wire bytes 13..18 are never a recovery.
            else { baseline.adc[..3].fill(465); change.adc[..3].fill(465); }
            let mut seed=base.clone();seed.apply(baseline);seed.wait(1000*US);seed.drain(stock);
            if kind>=12 {
                // Start on the opposite side of the *rewritten* threshold.
                // With the default 465 and a sample of 465, raising to 467
                // need not change status; expecting an unsolicited reply
                // then was a false failure in the first-pass pilot.
                let initial=if kind==12 {463} else {467};
                assert!(seed.send(&threshold_frame(initial)));
                seed.wait(1000*US);seed.drain(stock);
            }
            for phase in ["before","request","send","reply","cleanup"] {
                for offset_us in (0..=250).step_by(step as usize) {
                    let mut l=seed.clone(); let offset=offset_us*US;
                    if phase=="before" {l.event=Some((l.now+offset,change));l.wait(251*US);l.drain(stock);}
                    if phase=="request" {l.event=Some((l.now+offset,change));}
                    let threshold=if kind==12 {467} else {463};
                    let frame=threshold_frame(threshold);
                    let ack=l.send(if kind>=12 {&frame} else {POLL});
                    let reply=l.collect(stock,phase,offset,change);
                    // Events later than the reply still fire on the same
                    // timeline, rather than silently disappearing.
                    l.wait(1000*US); assert!(l.event.is_none());l.drain(stock);
                    l.wait(1000*US); let next_ack=l.send(POLL);let next_reply=l.collect(stock,"",0,change);l.drain(stock);l.healthy();
                    let limit=if kind>=12 {threshold} else {465};
                    let expected=change.contacts | (0..3).fold(0,|bits,ch| bits | if change.adc[ch]>limit {1<<(ch+4)} else {0});
                    let status=l.status;
                    let ok=ack && reply && next_ack && next_reply && status==Some(expected);
                    assert!(l.injected.is_some(), "stimulus missing from {phase}");
                    injected+=1;count+=1;if !ok{failed+=1;l.diag("sweep_failure");}
                    println!("{{\"stock\":{stock},\"kind\":{kind},\"phase\":\"{phase}\",\"offset_us\":{offset_us},\"ok\":{ok},\"ack\":{ack},\"reply\":{reply},\"next_ack\":{next_ack},\"next_reply\":{next_reply},\"status\":{},\"expected_status\":{expected},\"injection\":{}}}",status.map_or_else(||"null".to_string(),|s|s.to_string()),l.injected.map_or_else(|| "null".to_string(), |(ns,pc,s,e)| format!("[{ns},{pc},{s},{e}]")));
                }
            }
        }
        // Cadence check with safe frequency writes between 520ms polls.
        let mut l=base.clone();for i in 0..8 {l.wait(520_000*US);l.apply(Change{adc:[if i%2==0{464}else{466};6],contacts:i%4});l.drain(stock);
            assert!(l.send(&[0xfc,0,1,0x45,0x30,0,0,0xfe]));l.wait(1000*US);l.drain(stock);assert!(l.send(POLL));assert!(l.collect(stock,"",0,Change{adc:[512;6],contacts:3}));l.healthy();}
    }
    println!("{{\"summary\":true,\"cases\":{count},\"injected\":{injected},\"failed\":{failed},\"step_us\":{step}}}");assert_eq!(failed,0);
}
