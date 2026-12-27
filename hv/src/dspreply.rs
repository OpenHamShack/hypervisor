//! TEST ONLY (`test-dspreply`, fw_try --test-dspreply): synthetic DV-DSP replies for QEMU runs.
//!
//! The stub DSP answers only what main asks (status, the op 01 ack, queue room), and the real
//! C5517 co-emulation is far too slow to demodulate, so nothing in a QEMU run ever produces the
//! DSP's receive reports: headers (op 04), slow-data blocks (op 08), the code-squelch code
//! (op 06), the error count (op 09) or the DV-check data (op 41). `dspreply HEX`, behind RS like
//! `rxlevel`, queues one complete frame (`L op data.. FF`) on the stub, which raises the request
//! line so stock reads it exactly as it would a real reply. One frame per line: main reads one
//! frame per request edge. The frame shape and opcode are checked by DvDsp::inject; a refused
//! line is reported, never queued. Receive-side only: no opcode that main treats as a TX ack.
use ic9700::board::Board;

static mut LINE: ([u8; 112], usize, bool) = ([0; 112], 0, false);

fn nibble(c: u8) -> Option<u8> {
    match c { b'0'..=b'9' => Some(c - b'0'), b'a'..=b'f' => Some(c - b'a' + 10),
              b'A'..=b'F' => Some(c - b'A' + 10), _ => None }
}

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
        let Some(arg) = line[..*used].strip_prefix(b"dspreply ") else { continue };
        let mut frame = [0u8; 48];
        let mut n = 0;
        let mut good = arg.len() % 2 == 0 && arg.len() / 2 <= frame.len();
        if good {
            for pair in arg.chunks(2) {
                match (nibble(pair[0]), nibble(pair[1])) {
                    (Some(h), Some(l)) => { frame[n] = h << 4 | l; n += 1; }
                    _ => { good = false; break; }
                }
            }
        }
        if good && board.parts.dsp.inject(&frame[..n]) {
            crate::txcheck::event("dspreply=queued");
        } else {
            crate::txcheck::event("dspreply=refused");
        }
    }
}
