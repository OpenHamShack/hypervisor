//! Split transactions: how a high-speed host talks to a full- or low-speed
//! device through a high-speed hub's transaction translator (TT). The
//! decisions live here, apart from the registers, so they can be tested on
//! the host; dwc2.rs does the register work. Taken unchanged from
//! the sibling kernel's kernel/src/usb/split.rs (same owner), tests included.
//!
//! Each packet is a pair of transactions. The start-split hands the TT the
//! token (and, for OUT, the data); the TT runs the slow transaction on its
//! own; complete-splits then collect the outcome, answered "not yet" (NYET)
//! until the TT has it. The controller does one packet per split, so a
//! transfer of several packets is driven one packet at a time here: the
//! first version handed DWC2 a whole multi-packet transfer and re-enabled
//! the channel for the complete-split with the registers as the start-split
//! had left them, and every device behind the board's hub failed its first
//! descriptor read with a transaction error.

/// HCINT bits, as the databook numbers them.
pub const XFERCOMPL: u32 = 1 << 0;
pub const STALL: u32 = 1 << 3;
pub const NAK: u32 = 1 << 4;
pub const ACK: u32 = 1 << 5;
pub const NYET: u32 = 1 << 6;
pub const XACTERR: u32 = 1 << 7;
pub const BBLERR: u32 = 1 << 8;
pub const FRMOVRUN: u32 = 1 << 9;
pub const DATATGLERR: u32 = 1 << 10;
pub const AHBERR: u32 = 1 << 2;

/// What to do after one half of a split has halted the channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Next {
    /// The TT took the start-split: issue the complete-split.
    Complete,
    /// The packet is finished.
    Done,
    /// The TT has no answer yet: repeat the complete-split.
    Again,
    /// The split was lost (bus error, a TT that dropped it, a periodic
    /// window missed): start the packet again with a new start-split. The
    /// data toggle has not moved, so the device sees no repeat.
    Restart,
    /// The device (or a full TT) said NAK: no data this time.
    Nak,
    Stall,
    /// Something a retry will not fix.
    Error,
}

/// After the start-split. The TT answers ACK when it has buffered the
/// transaction, NAK when its buffers are full.
pub fn after_start(ints: u32) -> Next {
    if ints & STALL != 0 {
        Next::Stall
    } else if ints & ACK != 0 {
        Next::Complete
    } else if ints & NAK != 0 {
        Next::Nak
    } else if ints & AHBERR != 0 {
        Next::Error
    } else if ints & (XACTERR | FRMOVRUN) != 0 {
        // A bus error, or a periodic start that missed its frame: the TT
        // has nothing, so start over.
        Next::Restart
    } else {
        // A halt with no reason given; the same.
        Next::Restart
    }
}

/// After a complete-split. `nyets` counts the NYETs already seen for this
/// start-split. A periodic (interrupt) transaction lives in the TT only
/// for the few microframes its schedule gives it: complete-splits past
/// that find nothing, so after a handful of NYETs the split is restarted.
/// Control and bulk splits wait in the TT until collected.
pub fn after_complete(ints: u32, periodic: bool, nyets: u32) -> Next {
    if ints & STALL != 0 {
        Next::Stall
    } else if ints & NYET != 0 {
        if periodic && nyets >= PERIODIC_NYETS {
            Next::Restart
        } else {
            Next::Again
        }
    } else if ints & (XFERCOMPL | ACK) != 0 && ints & (XACTERR | BBLERR | DATATGLERR) == 0 {
        Next::Done
    } else if ints & NAK != 0 {
        Next::Nak
    } else if ints & (AHBERR | BBLERR) != 0 {
        Next::Error
    } else {
        Next::Restart
    }
}

/// A full-speed frame is eight high-speed microframes; an interrupt
/// complete-split is due in the two or three after its start. More than
/// this many NYETs means the TT's window has passed.
pub const PERIODIC_NYETS: u32 = 6;

/// Whether a periodic start-split may be issued in the microframe after
/// `uframe` (the controller sends at the next microframe boundary). The
/// TT schedules a frame's slow transactions from microframe 0; a start in
/// microframe 5, 6 or 7 would have its complete-splits fall in the next
/// frame, which the TT is not obliged to honour. Starting in 0..=4 keeps
/// start and completion inside one frame.
pub fn may_start_periodic(uframe: u32) -> bool {
    let next = (uframe + 1) & 7;
    next <= 4
}

/// The size to program for the next packet of a split transfer. IN asks
/// for a whole packet whatever space is left, because a device may send
/// up to its packet size and anything less than that the controller
/// reports as babble; the DMA buffer always has room and the excess is
/// never copied out (see `received`). OUT sends what is left, up to one
/// packet; a zero-length OUT (a status stage) is one empty packet.
pub fn packet_len(dir_in: bool, mps: usize, len: usize, moved: usize) -> usize {
    if dir_in { mps } else { (len - moved).min(mps) }
}

/// Bytes of an IN packet that count, given what the controller says it
/// received: never more than the caller's buffer has left.
pub fn received(programmed: usize, left: usize, len: usize, moved: usize) -> usize {
    programmed.saturating_sub(left).min(len - moved)
}

/// Whether a transfer is complete after a packet of `n` bytes, `moved`
/// now counting it. IN ends on a short packet or a full buffer; OUT when
/// everything is sent (an empty OUT is one packet, so it ends at once).
pub fn finished(dir_in: bool, mps: usize, len: usize, moved: usize, n: usize) -> bool {
    if dir_in { n < mps || moved >= len } else { moved >= len }
}

/// How long (microseconds) to keep retrying one packet the device NAKs,
/// before handing the NAK to the caller. Callers retry a NAKed transfer
/// from its start, which is only right when nothing has moved: on board 2
/// an Xbox 360 pad NAKed the third packet of its 153-byte configuration
/// descriptor, the control code re-read from the start with DATA1, the
/// pad (already on its third packet, DATA1) sent that, and the descriptor
/// came back as its last 25 bytes. So a NAK after data has moved is
/// retried here, packet by packet, as the controller itself does for a
/// device on the root port. Control transfers and bulk OUT wait as long
/// as a control transfer may; an IN with nothing yet received returns at
/// once, because there a NAK just means "nothing to send".
pub fn nak_patience_us(control: bool, periodic: bool, dir_in: bool, moved: usize) -> u64 {
    if control || (!periodic && !dir_in) {
        500_000
    } else if moved == 0 {
        0
    } else {
        3_000
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn start_split_outcomes() {
        assert_eq!(after_start(ACK | 2), Next::Complete);
        assert_eq!(after_start(NAK | 2), Next::Nak);
        assert_eq!(after_start(STALL | 2), Next::Stall);
        assert_eq!(after_start(XACTERR | 2), Next::Restart);
        assert_eq!(after_start(FRMOVRUN | 2), Next::Restart);
        assert_eq!(after_start(2), Next::Restart);
        assert_eq!(after_start(AHBERR | 2), Next::Error);
    }

    #[test]
    fn complete_split_outcomes() {
        assert_eq!(after_complete(XFERCOMPL | ACK | 2, false, 0), Next::Done);
        assert_eq!(after_complete(XFERCOMPL | 2, true, 0), Next::Done);
        assert_eq!(after_complete(NYET | 2, false, 1000), Next::Again);
        assert_eq!(after_complete(NYET | 2, true, 0), Next::Again);
        assert_eq!(after_complete(NYET | 2, true, PERIODIC_NYETS), Next::Restart);
        assert_eq!(after_complete(NAK | 2, true, 0), Next::Nak);
        assert_eq!(after_complete(STALL | 2, false, 0), Next::Stall);
        assert_eq!(after_complete(XACTERR | 2, false, 0), Next::Restart);
        assert_eq!(after_complete(DATATGLERR | ACK | 2, false, 0), Next::Restart);
        assert_eq!(after_complete(BBLERR | 2, false, 0), Next::Error);
    }

    #[test]
    fn periodic_starts_stay_inside_one_frame() {
        let allowed: [bool; 8] = core::array::from_fn(|u| may_start_periodic(u as u32));
        // Current microframe 7 sends in 0; 3 sends in 4; 4..=6 must wait.
        assert_eq!(allowed, [true, true, true, true, false, false, false, true]);
        // Frame numbers carry on above the microframe bits.
        assert!(may_start_periodic(0x1238 + 1));
        assert!(!may_start_periodic(0x123d));
    }

    /// An 18-byte device descriptor through an 8-byte endpoint zero: three
    /// packets, the last short.
    #[test]
    fn in_transfer_is_driven_packet_by_packet() {
        let (mps, len) = (8, 18);
        let mut moved = 0;
        let mut packets = 0;
        let device = [8, 8, 2];
        loop {
            let programmed = packet_len(true, mps, len, moved);
            assert_eq!(programmed, 8);
            let n = received(programmed, programmed - device[packets], len, moved);
            moved += n;
            packets += 1;
            if finished(true, mps, len, moved, n) {
                break;
            }
        }
        assert_eq!((moved, packets), (18, 3));
    }

    #[test]
    fn in_transfer_stops_at_a_full_buffer_or_a_short_packet() {
        // The first 8 bytes of a descriptor from a 64-byte endpoint: the
        // device sends 18, only 8 are kept and the transfer ends.
        let n = received(64, 64 - 18, 8, 0);
        assert_eq!(n, 8);
        assert!(finished(true, 64, 8, 8, n));
        // A zero-length status stage IN.
        assert_eq!(received(64, 64, 0, 0), 0);
        assert!(finished(true, 64, 0, 0, 0));
        // Exactly one full packet into a larger buffer goes on to the next.
        assert!(!finished(true, 8, 16, 8, 8));
    }

    #[test]
    fn naks_after_data_are_retried_in_place() {
        // Control: every stage waits, even before any data.
        assert_eq!(nak_patience_us(true, false, true, 0), 500_000);
        assert_eq!(nak_patience_us(true, false, true, 128), 500_000);
        // Bulk OUT waits too: the data must go.
        assert_eq!(nak_patience_us(false, false, false, 0), 500_000);
        // Interrupt and bulk IN with nothing yet: idle, report at once.
        assert_eq!(nak_patience_us(false, true, true, 0), 0);
        assert_eq!(nak_patience_us(false, false, true, 0), 0);
        assert_eq!(nak_patience_us(false, true, false, 0), 0);
        // Part way through: never let the caller restart from zero lightly.
        assert!(nak_patience_us(false, false, true, 64) > 0);
        assert!(nak_patience_us(false, true, true, 64) > 0);
    }

    #[test]
    fn out_transfers() {
        // SETUP: one 8-byte packet.
        assert_eq!(packet_len(false, 8, 8, 0), 8);
        assert!(finished(false, 8, 8, 8, 8));
        // A status stage: one empty packet.
        assert_eq!(packet_len(false, 64, 0, 0), 0);
        assert!(finished(false, 64, 0, 0, 0));
        // 20 bytes through 8: 8, 8, 4.
        let sizes: Vec<usize> = (0..3).map(|i| packet_len(false, 8, 20, i * 8)).collect();
        assert_eq!(sizes, [8, 8, 4]);
        assert!(!finished(false, 8, 20, 16, 8));
        assert!(finished(false, 8, 20, 20, 4));
    }
}
