//! Instruction stepping uses native debug facilities without masking guest
//! IRQ/FIQ or stopping the guest clock. Values come only from actual bus reads.
use super::*;
use bcm2710_net::debug as wire;
use core::sync::atomic::Ordering::*;
use hv_core::{diagnostics::Record, itrace::*};
struct Owner {
    cursor: Cursor,
    stepping: bool,
    breakpoint: bool,
    reported: bool,
}
struct Cell(UnsafeCell<Owner>);
unsafe impl Sync for Cell {}
static OWN: [Cell; 2] = [const {
    Cell(UnsafeCell::new(Owner {
        cursor: Cursor::new(),
        stepping: false,
        breakpoint: false,
        reported: false,
    }))
}; 2];
fn own() -> &'static mut Owner {
    unsafe { &mut *OWN[guest().id.0 as usize].0.get() }
}
fn slot() -> &'static wire::Guest {
    &wire::GUESTS[guest().id.0 as usize]
}
fn breakpoint() -> usize {
    (((arch::id_aa64dfr0_el1() >> 12) & 15) + 1) as usize - 1
}
fn record(f: &Frame) -> Record {
    let mode = f.spsr & 31;
    let vector = if matches!(mode, 0x11 | 0x12) {
        let base = if arch::sctlr_el1() & (1 << 13) != 0 {
            0xffff0000
        } else {
            arch::vbar_el1() as u32 & !31
        };
        f.pc() == base.wrapping_add(if mode == 0x12 { 0x18 } else { 0x1c })
    } else {
        false
    };
    Record {
        kind: if vector { IRQ } else { 0 },
        ticks: now(),
        pc: f.pc(),
        value: f.spsr as u32,
        guest: guest().id.0,
        core: guest().id.0,
        ..Record::default()
    }
}
pub fn configured() {
    if let Some(line) = option_env!("IHV_ITRACE") {
        let command = wire::parse(line).unwrap_or_else(|e| halt(e));
        if !matches!(command, wire::Command::Itrace(..)) {
            halt("IHV_ITRACE requires an itrace command");
        }
        wire::configure(command, now()).unwrap_or_else(|e| halt(e));
    }
}
/// Called before ordinary debug dispatch, so trace STEP/breakpoint exceptions
/// are consumed without a GDB session or persistent-watch single-step masking.
pub fn exception(f: &mut Frame, syndrome: u64) -> bool {
    if esr::class(syndrome) == esr::ec::STEP_LOW && own().stepping && !debug::stepping() {
        Trace::<16384>::completed(&mut own().cursor);
        return true;
    }
    if esr::class(syndrome) == esr::ec::BRK_LOW
        && own().breakpoint
        && f.pc() == slot().itrace.config().pc & !1
    {
        arch::set_breakpoint(breakpoint(), 0, 0);
        own().breakpoint = false;
        return true;
    }
    false
}
pub fn resume(f: &mut Frame, boot: bool) {
    let g = slot();
    if g.itrace_stop.swap(false, AcqRel) {
        g.itrace.stop(4);
    }
    if matches!(g.itrace.state(), ARMED | ACTIVE) {
        own().reported = false;
        // Debug-register owners must not compete. This is checked again here
        // because a client may attach/change watches after the trace is armed.
        if gdb::attached()
            || debug::dialog_active()
            || g.trigger_kind.load(Acquire) != 0
            || g.watches.iter().any(|w| w.load(Acquire) != 0)
        {
            g.itrace.stop(5);
        }
    }
    let trace = g
        .itrace
        .resume(&mut own().cursor, record(f), wire::FREQ.load(Acquire), boot);
    if g.itrace.state() == ARMED && g.itrace.config().trigger == ADDRESS && !own().breakpoint {
        let pc = g.itrace.config().pc;
        let bas = if pc & 1 != 0 { 3 << (pc & 2) } else { 15 };
        arch::set_breakpoint(breakpoint(), (pc & !3) as u64, (bas << 5) | (3 << 1) | 1);
        own().breakpoint = true;
    }
    if debug::stepping() {
        // The diagnostic path rearms its own single-step; leave it intact.
        own().stepping = false;
        return;
    }
    if trace {
        if own().breakpoint {
            arch::set_breakpoint(breakpoint(), 0, 0);
            own().breakpoint = false;
        }
        f.spsr |= SPSR_SS;
        arch::set_mdscr_el1(arch::mdscr_el1() | 1);
        own().stepping = true;
    } else {
        if own().stepping {
            f.spsr &= !SPSR_SS;
            arch::set_mdscr_el1(arch::mdscr_el1() & !1);
            own().stepping = false;
        }
        if g.itrace.state() == DONE {
            if own().breakpoint {
                // poll() may already have installed a newly requested
                // persistent PC trigger in this slot. Leave its setting intact.
                if g.trigger_kind.load(Acquire) != 1 {
                    arch::set_breakpoint(breakpoint(), 0, 0);
                }
                own().breakpoint = false;
            }
            if !own().reported {
                own().reported = true;
                // Opt-in serial export for QEMU and a networkless Pi. Each
                // indexed line is one atomic UART write; both guests may export.
                if option_env!("IHV_ITRACE_SERIAL") == Some("1") {
                    serial();
                }
            }
        }
    }
    arch::isb();
}
pub fn waiting(f: &mut Frame) {
    if slot().itrace.expired(now()) {
        slot().itrace.stop(3);
        resume(f, false);
    }
    if slot().itrace_stop.load(Acquire) {
        resume(f, false);
    }
}
pub fn mmio(pc: u32, addr: u32, value: u32, width: u8, write: bool) {
    let timer = !write
        && [
            (0xfcfec004, 4),
            (0xfcfec404, 4),
            (0xfcff0306, 2),
            (0xfcff0386, 2),
            (0xfcff0006, 2),
            (0xfcff0210, 2),
            (0xfcff0212, 2),
        ]
        .iter()
        .any(|&(a, n)| addr >= a && addr as u64 + width as u64 <= a as u64 + n);
    slot().itrace.event(Record {
        ticks: now(),
        pc,
        addr,
        value,
        width,
        guest: guest().id.0,
        core: guest().id.0,
        kind: if timer {
            TIMER
        } else if write {
            2
        } else {
            1
        },
        ..Record::default()
    });
}
fn serial() {
    let t = &slot().itrace;
    let Ok(_frozen) = t.freeze() else {
        return;
    };
    let header = t.header(wire::FREQ.load(Acquire)).unwrap();
    fn line(index: u64, bytes: &[u8]) {
        let mut text = heapless_line();
        for b in bytes {
            let _ = write!(text, "{b:02x}");
        }
        uart::print_line(format_args!(
            "ITRACE {} {} {}",
            guest().id.0,
            index,
            text.as_str()
        ));
    }
    line(0, &header);
    let mut index = 0;
    while let Some(r) = t.record(index) {
        let mut b = [0; 32];
        r.encode(&mut b);
        line(index + 1, &b);
        index += 1;
    }
    uart::print_line(format_args!("ITRACE {} END {}", guest().id.0, index));
}
