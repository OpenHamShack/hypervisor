//! TEST ONLY (`test-rxlevel`, fw_try --test-rxlevel): a carrier for QEMU runs.
//!
//! QEMU has no RF port, so stock's squelch only ever sees hv's unquiet noise
//! word and its gate can be opened only by a fully open SQL - which DV does
//! not allow (E1.50 holds the internal SQL at 42 or more in DV). `rxlevel N`
//! (tenths of dBm, -1400..-300) or `rxlevel off`, behind RS like
//! `regcat.mark`, drives MAIN's level through the same detector model the
//! Pi's RF stream uses (Fpga::set_level / rf_off_for): meter and noise only,
//! no audio, no TX state. Each accepted line is a txcheck event, so its time
//! lines up with the CS1 stores around it.
use ic9700::board::Board;

static mut LINE: ([u8; 32], usize, bool) = ([0; 32], 0, false);

pub fn input(board: &mut Board, bytes: &[u8]) {
    let (line, used, on) = unsafe { &mut *(&raw mut LINE) };
    for &b in bytes {
        if b == 0x1e { *on = true; *used = 0; continue; }
        if !*on { continue; }
        if b != b'\n' && b != b'\r' {
            if *used < line.len() { line[*used] = b; *used += 1; }
            continue;
        }
        *on = false;
        let Some(arg) = line[..*used].strip_prefix(b"rxlevel ") else { continue };
        let arg = core::str::from_utf8(arg).unwrap_or("");
        if arg == "off" {
            board.parts.fpga.rf_off_for(0);
            crate::txcheck::event("rxlevel=off");
        } else if let Some(v) = arg.parse::<i32>().ok().filter(|v| (-1400..=-300).contains(v)) {
            board.parts.fpga.set_level(0, v);
            let mut s = [0u8; 24];
            let n = { use core::fmt::Write; let mut w = crate::rxlevel::Buf(&mut s, 0);
                let _ = write!(w, "rxlevel={v}"); w.1 };
            crate::txcheck::event(core::str::from_utf8(&s[..n]).unwrap_or("rxlevel"));
        } else {
            crate::txcheck::event("rxlevel=refused");
        }
    }
}

struct Buf<'a>(&'a mut [u8], usize);
impl core::fmt::Write for Buf<'_> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let b = s.as_bytes();
        let end = (self.1 + b.len()).min(self.0.len());
        self.0[self.1..end].copy_from_slice(&b[..end - self.1]);
        self.1 = end;
        Ok(())
    }
}
