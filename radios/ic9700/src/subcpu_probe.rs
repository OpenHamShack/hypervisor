//! Diagnostic binding for the behavioural SUB peer. No guest/snapshot state.
//! A window is ACKed only if MAIN actually reads SCACK low in that window.
use crate::control_trace;

#[derive(Clone, Copy, Default, Debug)]
pub struct Sample {
    pub ns: u64,
    pub due: u64,
    /// Idle=0, Request=1, Yielding=2, Offered=3, Reply=4, ReplyEnd=5,
    /// Bootloader=6, Latched=7.
    pub phase: u8,
    /// High levels: request bit0, send-now bit1, ACK bit2, offer bit3,
    /// NRST bit4. These are electrical levels, not active-low assertions.
    pub pins: u8,
    pub wire: u64,
}

#[derive(Clone, Copy, Default)]
struct Row { sample: Sample, host: u64, el2: u64, pc: u32, event: u8 }

#[derive(Default, Debug)]
pub struct Counts {
    pub windows: u64, pub acked: u64, pub model_late: u64,
    pub guest_protocol: u64, pub unexplained: u64, pub caught_up: u64,
}

pub struct Probe {
    pub counts: Counts,
    pub clock: fn() -> (u64, u64),
    pub pc: u32,
    rows: [Row; 16],
    n: usize,
    active: bool,
    acked: bool,
    late: bool,
    protocol: bool,
    overdue: bool,
    caught: bool,
    last_ack: Option<Row>,
}

impl Default for Probe {
    fn default() -> Self {
        Self { counts: Counts::default(), clock: || (0, 0), pc: 0,
            rows: [Row::default(); 16], n: 0, active: false, acked: false,
            late: false, protocol: false, overdue: false, caught: false, last_ack: None }
    }
}

impl Probe {
    fn row(&self, sample: Sample, event: u8) -> Row {
        let (host, el2) = (self.clock)();
        Row { sample, event, host, el2, pc: self.pc }
    }
    fn save(&mut self, row: Row) {
        // Keep the request edge and the most recent transitions. Repeated
        // polls are compressed separately; no per-poll UART output.
        if self.n == self.rows.len() {
            self.rows.copy_within(2.., 1);
            self.n -= 1;
        }
        self.rows[self.n] = row;
        self.n += 1;
    }
    pub fn before_ack(&mut self, s: Sample) {
        self.overdue = self.active && s.phase == 2 && s.ns >= s.due && s.pins & 4 != 0;
        if self.overdue && !self.late && !self.caught {
            let row = self.row(s, b'D');
            self.save(row);
        }
    }
    pub fn observe(&mut self, event: u8, s: Sample) {
        let mut row = self.row(s, event);
        if event == b'T' { row.pc = 0; } // timer/service has no guest access PC
        if event == b'R' { // falling request
            self.n = 0;
            self.active = true;
            self.acked = false;
            self.late = false;
            self.caught = false;
            self.protocol = s.pins & 2 == 0;
            self.last_ack = None;
            self.counts.windows += 1;
        }
        if !self.active { return; }
        if event == b'A' { // value actually returned by a PPR0 read
            if s.pins & 4 == 0 {
                self.acked = true;
                if self.overdue && !self.caught {
                    self.counts.caught_up += 1;
                    self.caught = true;
                }
            } else if self.overdue { self.late = true; }
            self.overdue = false;
            let changed = self.last_ack.is_none_or(|old| old.sample.pins != s.pins || old.sample.phase != s.phase);
            self.last_ack = Some(row);
            if !changed { return; }
        }
        if let Some(prev) = self.rows[..self.n].last() {
            if s.wire > prev.sample.wire && !self.acked { self.protocol = true; }
            if matches!(event, b'T' | b'O') && s.phase == prev.sample.phase
                && s.pins == prev.sample.pins && s.wire == prev.sample.wire { return; }
        }
        self.save(row);
        if event == b'r' { // rising request closes this attempt, even with no bytes
            self.active = false;
            if self.acked { self.counts.acked += 1; }
            else if self.late { self.counts.model_late += 1; }
            else if self.protocol { self.counts.guest_protocol += 1; }
            else { self.counts.unexplained += 1; }
            if !self.acked || self.caught {
                for r in &self.rows[..self.n] { Self::emit_row(*r); }
                // This poll may have been compressed out of the transition list.
                if let Some(r) = self.last_ack { Self::emit_row(r); }
            }
            if !self.acked || self.caught || self.counts.windows.is_multiple_of(64) { self.report(false); }
        }
    }
    fn emit_row(r: Row) {
        let s = r.sample;
        let mut b = [0u8; 48];
        b[0] = r.event; b[1] = s.phase; b[2] = s.pins;
        b[4..8].copy_from_slice(&r.pc.to_le_bytes());
        for (slot, value) in b[8..].chunks_exact_mut(8).zip([s.ns, s.due, s.wire, r.host, r.el2]) {
            slot.copy_from_slice(&value.to_le_bytes());
        }
        control_trace::emit("sub-link-row", &b);
    }
    pub fn report(&self, final_report: bool) {
        if final_report && self.active {
            for r in &self.rows[..self.n] { Self::emit_row(*r); }
            if let Some(r) = self.last_ack { Self::emit_row(r); }
        }
        let c = &self.counts;
        let mut b = [0u8; 64];
        for (slot, value) in b.chunks_exact_mut(8).zip([c.windows, c.acked, c.model_late,
            c.guest_protocol, c.unexplained, c.caught_up, self.active as u64, final_report as u64]) {
            slot.copy_from_slice(&value.to_le_bytes());
        }
        control_trace::emit("sub-link-counts", &b);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn s(ns: u64, phase: u8, pins: u8) -> Sample { Sample { ns, due: 50_000, phase, pins, wire: 0 } }
    #[test]
    fn distinguishes_stale_model_ack_from_protocol_and_unknown() {
        let mut p = Probe::default();
        p.observe(b'R', s(0, 2, 30));
        p.before_ack(s(200_000, 2, 30));
        p.observe(b'A', s(200_000, 2, 30));
        p.observe(b'r', s(210_000, 2, 31));
        assert_eq!(p.counts.model_late, 1);
        p.observe(b'R', s(300_000, 4, 28)); // send-now still low
        p.observe(b'r', s(510_000, 4, 29));
        assert_eq!(p.counts.guest_protocol, 1);
        p.observe(b'R', s(600_000, 4, 30)); // busy, without conclusive cause
        p.observe(b'r', s(810_000, 4, 31));
        assert_eq!(p.counts.unexplained, 1);
        assert_eq!(p.counts.acked, 0);
    }
    #[test]
    fn overdue_service_is_recovery_only_when_guest_reads_low() {
        let mut p = Probe::default();
        p.observe(b'R', s(0, 2, 30));
        p.before_ack(s(80_000, 2, 30));
        p.observe(b'A', s(80_000, 1, 26));
        p.observe(b'r', s(90_000, 0, 31));
        assert_eq!((p.counts.windows, p.counts.acked, p.counts.caught_up), (1, 1, 1));
        assert_eq!(p.counts.model_late + p.counts.guest_protocol + p.counts.unexplained, 0);
    }
}
