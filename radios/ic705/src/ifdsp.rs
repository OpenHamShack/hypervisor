//! The IC-705's radio side as the main CPU sees it: the IF DSP (IC202, a
//! SHARC) and FPGA (IC521) behind RSPI3, their configuration flash (IC553,
//! an IS25LP016D) on RSPI4, the FPGA's passive-serial configuration and the
//! DSP's slave boot.
//!
//! Written from icom-emu machines/ic705/notes/bring-up.md (gates 16-20,
//! "The band, the S-meter and the TX indicator") and icom-docs
//! common/hardware/peripheral-map.md, and from what the QEMU machine
//! answers 705E140 in the reference trace (notes/ic705.md). None of
//! icom-emu's dspfpga.c, fpgacfg.c or ifdspboot.c was read.
//!
//! **RSPI3, the command link.** 32-bit words, class-tagged in their top
//! byte, sent by programmed I/O as four bytes per selection. The DSP
//! raises P7_6 while it has a word for the CPU; the CPU's poll then clocks
//! FF FF FF FF and reads it. Classes seen at boot:
//! - `E0000000 | rec << 1 | half`: identity. The answer is class F with
//!   three ASCII digits: half 0 the record's version without its point
//!   ("306" for 3.06), half 1 "000". 705E140 wants 3.06, 3.00 and 3.00
//!   (records 0-2; its .dat's DSP versions). Each release wants its own,
//!   which its update header names (the last three unit fields): a host
//!   running another release sets them with `set_versions`.
//! - `13xxxxxx`: the receive frequency in 100 Hz. Once the radio is tuned
//!   the DSP reports the S-meter, class 1 with the raw level in bits
//!   25:16, about a hundred times a second (the QEMU machine sends one each
//!   10 ms; at 14.100.00 with nothing in the passband it is 0).
//! - `80000000`: the CPU's idle poll, about 1 kHz. Everything else is
//!   recorded and not answered.
//!
//! **A report waits for a poll.** The S-meter word is offered (P7_6
//! raised) only in answer to an idle poll, never on the DSP's own clock.
//! 705E140's link driver is built that way: after a poll it waits a while
//! for P7_6 and reads, and after a command it leaves a gap; but when it
//! takes the next queued command and finds P7_6 already high, it sends
//! nothing and moves on, and that command is lost. A report raised on a
//! free-running 10 ms clock lands in that window whenever the firmware's
//! own 10 ms task happens to queue a command just after it - and both run
//! from the moment the frequency word went out, so on the 2 ns clock they
//! met every time: the start-up unmute (bit 11 of word 01) was dropped
//! and the radio stayed silent, while 32 ns, 3 ns and 4 ns missed the
//! window by chance (29 Dec 2026, traced to the word in the firmware's
//! queue that never reached the wire). Open705's radio trace has the same
//! shape: a query, an idle poll, then the answer and the filler
//! `10000000` read (icom-docs ic705/firmware-implementation.md).
//!
//! **The FPGA's configuration** (gate 18): the CPU pulses nCONFIG (P2_2),
//! expects nSTATUS (P2_3) to follow it, then reads the configuration flash
//! on RSPI4 (READ 03h) while the FPGA takes the bits off the same wires,
//! and waits for CONF_DONE (P2_7). The QEMU machine raises CONF_DONE after
//! 393,216 bytes have been clocked since nCONFIG rose; so does this one.
//!
//! **The IF DSP's slave boot** (gate 20): P7_5 releases the DSP; P7_7 reads
//! high while its loader runs; the CPU streams 0x40000 bytes from the flash
//! a word per RSPI4 SPRI, pausing while P7_6 is low (it never is here);
//! P7_7 drops when the load is done and comes back high once the program
//! runs. The QEMU machine drops it after 65,537 four-byte frames (the READ
//! command and 0x40000 bytes) and raises it 5 ms later.

use rza1::spi::SpiTarget;

/// Identity records' versions, as three digits each (705E140's): what a
/// host that names no release gets.
pub const VERSIONS: [&[u8; 3]; 3] = [b"306", b"300", b"300"];

/// Answers wait this long before P7_6 says so, as the DSP takes a moment
/// (the QEMU machine raises it about 45 us after the query).
const REPLY_DELAY_NS: u64 = 20_000;
/// S-meter reports once the radio is tuned.
const METER_NS: u64 = 10_000_000;

const QUEUE: usize = 16;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 3))]
pub struct IfDsp {
    /// The identity records' versions, three digits each (`VERSIONS`).
    versions: [[u8; 3]; 3],
    /// Words for the CPU, and when the first may be seen.
    queue: [u32; QUEUE],
    head: usize,
    len: usize,
    ready_ns: u64,
    /// The selection in progress: bytes from the CPU, and whether it is a
    /// read (began with FF while a word waited).
    cmd: [u8; 4],
    n: usize,
    reading: Option<u32>,
    /// S-meter reports run from the first frequency word: the first poll
    /// at or after this time is answered with one.
    meter_next: Option<u64>,
    pub level: u16,
    pub meter_cal: [[u16; 3]; 4],
    /// Firmware command words, kept whole: AF, squelch, TX, scope.
    pub af_word: u32,
    pub rx_word: u32,
    pub state_word: u32,
    pub scope_word: u32,
    pub scope_offset: i32,
    pub(crate) scope_bias_hz: i32,
    pub frequency: Option<u32>,
    /// Words from the CPU, and the last few for the report.
    pub commands: u64,
    pub polls: u64,
    pub last: [u32; 8],
    pub replies: u64,
    pub now_ns: u64,
}

impl Default for IfDsp {
    fn default() -> Self {
        Self::new()
    }
}

impl IfDsp {
    pub const fn new() -> IfDsp {
        IfDsp {
            versions: [*VERSIONS[0], *VERSIONS[1], *VERSIONS[2]],
            queue: [0; QUEUE],
            head: 0,
            len: 0,
            ready_ns: 0,
            cmd: [0; 4],
            n: 0,
            reading: None,
            meter_next: None,
            level: 0,
            meter_cal: crate::receive::default_cal(),
            af_word: 0, rx_word: 0, state_word: 0,
            scope_word: 50 << 8, scope_offset: 0, scope_bias_hz: 0,
            frequency: None,
            commands: 0,
            polls: 0,
            last: [0; 8],
            replies: 0,
            now_ns: 0,
        }
    }

    /// Answer the identity queries with another release's versions from
    /// now on: "3.06" or "306" per record, as its update header has them.
    /// A field without three digits (a header this does not know) keeps
    /// that record's version. Identity only: nothing else depends on it.
    pub fn set_versions(&mut self, versions: [&str; 3]) {
        for (v, s) in self.versions.iter_mut().zip(versions) {
            let (mut d, mut n) = ([0u8; 3], 0);
            for c in s.bytes().filter(u8::is_ascii_digit) {
                if n < 3 {
                    d[n] = c;
                }
                n += 1;
            }
            if n == 3 {
                *v = d;
            }
        }
    }

    /// Offset for RF display mapping and source-window requests. Raw link
    /// words remain unchanged for the CPU's configuration acknowledgements.
    pub fn display_scope_offset_hz(&self) -> i64 {
        i64::from(self.scope_offset) - i64::from(self.scope_bias_hz)
    }

    fn push(&mut self, now_ns: u64, w: u32) {
        if self.len == QUEUE {
            return;
        }
        if self.len == 0 {
            self.ready_ns = now_ns + REPLY_DELAY_NS;
        }
        self.queue[(self.head + self.len) % QUEUE] = w;
        self.len += 1;
    }

    /// P7_6: a word is waiting for the CPU.
    pub fn reply_waiting(&self, now_ns: u64) -> bool {
        self.len > 0 && now_ns >= self.ready_ns
    }

    /// When P7_6 next changes. The S-meter needs no event of its own: a
    /// report only ever follows a poll (see the module notes).
    pub fn next_event_ns(&self, now_ns: u64) -> Option<u64> {
        (self.len > 0 && self.ready_ns > now_ns).then_some(self.ready_ns)
    }

    /// Time passes.
    pub fn step(&mut self, now_ns: u64) {
        self.now_ns = now_ns;
    }

    /// An idle poll: answer it with an S-meter report if one is due.
    fn poll(&mut self, now_ns: u64) {
        let Some(t) = self.meter_next.filter(|&t| t <= now_ns) else { return };
        // The next report is due on the same 10 ms grid, however long the
        // polls stopped for; reports a stopped poller missed are not owed.
        self.meter_next = Some(t + ((now_ns - t) / METER_NS + 1) * METER_NS);
        // Only one waiting at a time: a backlog of stale levels is no use.
        if self.len == 0 {
            self.push(now_ns, 0x1000_0000 | ((self.level as u32 & 0x3ff) << 16));
        }
    }

    fn command(&mut self, now_ns: u64, w: u32) {
        if w == 0x8000_0000 {
            self.polls += 1;
            self.poll(now_ns);
            return;
        }
        self.commands += 1;
        self.last.rotate_left(1);
        self.last[7] = w;
        match w >> 24 {
            0x00 => self.state_word = w,
            0x01 => self.rx_word = w,
            0x50 => self.af_word = w,
            0x12 => self.scope_offset = ((w << 8) as i32) >> 8,
            0x30 => self.scope_word = w,
            0xe0 => {
                let (rec, half) = ((w as usize & 0xff) >> 1, w & 1);
                let d = if half == 0 { self.versions.get(rec).unwrap_or(b"000") } else { b"000" };
                self.push(now_ns, 0xf000_0000 | (d[0] as u32) << 16 | (d[1] as u32) << 8 | d[2] as u32);
            }
            0x13 => {
                self.frequency = Some((w & 0xff_ffff) * 100);
                // 705E140 sends 13000000 during its start-up, before the
                // identity queries, and the QEMU machine's meter starts only
                // with a real frequency: a meter word queued among the
                // identity answers would be read as one of them.
                if self.meter_next.is_none() && w & 0xff_ffff != 0 {
                    self.meter_next = Some(now_ns + METER_NS);
                }
            }
            _ => {}
        }
    }
}

impl SpiTarget for IfDsp {
    fn select(&mut self, now_ns: u64, _ssl: u8) {
        self.now_ns = now_ns;
    }

    fn deselect(&mut self, _now_ns: u64) {}

    /// 705E140 sends each word in one SPE period (SPCR E8 ... 08).
    fn enable(&mut self, _now_ns: u64, on: bool) {
        if on {
            self.n = 0;
            self.reading = None;
        }
    }

    fn transfer(&mut self, now_ns: u64, mosi: u8) -> u8 {
        if self.n == 0 && mosi == 0xff && self.reply_waiting(now_ns) {
            let w = self.queue[self.head];
            self.head = (self.head + 1) % QUEUE;
            self.len -= 1;
            self.ready_ns = now_ns + REPLY_DELAY_NS;
            self.replies += 1;
            self.reading = Some(w);
        }
        let out = match self.reading {
            Some(w) => w.to_be_bytes()[self.n.min(3)],
            None => 0,
        };
        if self.n < 4 {
            self.cmd[self.n] = mosi;
        }
        self.n += 1;
        // The firmware may keep SSL asserted across words: a whole word is
        // a command as soon as it is in.
        if self.n == 4 && self.reading.is_none() {
            let w = u32::from_be_bytes(self.cmd);
            self.command(now_ns, w);
            self.n = 0;
        } else if self.n == 4 {
            self.n = 0;
            self.reading = None;
        }
        out
    }
}

/// The configuration flash on RSPI4, with the FPGA and the IF DSP taking
/// what the CPU reads from it.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct ConfigFlash {
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    data: &'static [u8],
    /// The command in progress: opcode, address bytes taken, address.
    op: u8,
    abytes: u8,
    addr: u32,
    first: bool,
    /// Bytes clocked on the wires, all told (both listeners count them).
    pub clocked: u64,
    /// nCONFIG (P2_2) as the CPU drives it, and the count when it rose.
    ncfg: bool,
    cfg_from: Option<u64>,
    /// The IF DSP's boot: P7_5 released at this count; loaded; running at.
    boot_from: Option<u64>,
    loaded_ns: Option<u64>,
    running: bool,
    pub reads: u64,
    /// P7_5 rises seen.
    pub releases: u32,
    /// The DSP's flow control during its load: the count at the last
    /// pause, and when the pause in progress ends.
    paused_at: u64,
    pause_until: Option<u64>,
    pub pauses: u32,
}

/// Bytes the FPGA takes before CONF_DONE.
pub const FPGA_BYTES: u64 = 393_216;
/// Bytes on the wire from P7_5's release to the end of the DSP's load: the
/// READ command and 0x40000 bytes.
pub const DSP_BYTES: u64 = 4 + 0x40000;
/// From the end of the load to the program running.
pub const DSP_START_NS: u64 = 5_000_000;
/// During the load the DSP drops P7_6 for PAUSE_NS after every PAUSE_EVERY
/// bytes, as its boot DMA's flow control may. Why: 705E140 feeds the load a
/// word per RSPI4 SPRI interrupt (priority 0x18) and lets lower-priority
/// work in only between them. On the board each SPRI costs half a dozen
/// traps, longer than the next word takes on the wire, so the next SPRI was
/// always pending at the EOI: RTX's scheduler interrupt (SGI 0, priority
/// 0xf0) never ran, its ISR queue filled from the 3.2 kHz MTU2 tick, and RTX
/// stopped in os_error 1.15 s in (board runs 20261122-181823 to -184651).
/// A pause makes the firmware arm the P7_6 interrupt and return, which is
/// the gap the real part's slower ISR leaves. 1,024 pauses of 200 us add
/// about 0.2 s to the load.
pub const PAUSE_EVERY: u64 = 256;
pub const PAUSE_NS: u64 = 200_000;

impl ConfigFlash {
    pub const fn new(data: &'static [u8]) -> ConfigFlash {
        ConfigFlash {
            data,
            op: 0,
            abytes: 0,
            addr: 0,
            first: true,
            clocked: 0,
            ncfg: true,
            cfg_from: None,
            boot_from: None,
            loaded_ns: None,
            running: false,
            reads: 0,
            releases: 0,
            paused_at: 0,
            pause_until: None,
            pauses: 0,
        }
    }

    /// nCONFIG (P2_2) from the CPU. Low resets the FPGA; rising starts a
    /// configuration.
    pub fn set_nconfig(&mut self, high: bool) {
        if high && !self.ncfg {
            self.cfg_from = Some(self.clocked);
        } else if !high {
            self.cfg_from = None;
        }
        self.ncfg = high;
    }

    /// nSTATUS (P2_3) follows nCONFIG.
    pub fn nstatus(&self) -> bool {
        self.ncfg
    }

    /// CONF_DONE (P2_7).
    pub fn conf_done(&self) -> bool {
        self.cfg_from.is_some_and(|c| self.clocked - c >= FPGA_BYTES)
    }

    /// P7_5 from the CPU: high releases the IF DSP into its slave boot.
    ///
    /// Each rise starts a boot afresh: the count of bytes the DSP takes
    /// runs from there, whatever went over the wires before (the FPGA's
    /// half a megabyte, if P7_5 was ever high before configuration).
    pub fn set_dsp_release(&mut self, high: bool) {
        self.paused_at = self.clocked;
        self.pause_until = None;
        if high {
            self.boot_from = Some(self.clocked);
            self.releases += 1;
        } else {
            self.boot_from = None;
        }
        self.loaded_ns = None;
        self.running = false;
    }

    /// Note the load's end at `now_ns` (call after transfers), and the
    /// program starting.
    pub fn step(&mut self, now_ns: u64) {
        if self.pause_until.is_some_and(|t| now_ns >= t) {
            self.pause_until = None;
        }
        if let Some(b) = self.boot_from {
            if self.loaded_ns.is_none() && self.clocked - b >= DSP_BYTES {
                self.loaded_ns = Some(now_ns);
                self.pause_until = None;
            } else if self.loaded_ns.is_none() && self.pause_until.is_none() && self.clocked - self.paused_at >= PAUSE_EVERY {
                self.paused_at = self.clocked;
                self.pause_until = Some(now_ns + PAUSE_NS);
                self.pauses += 1;
            }
        }
        if let Some(t) = self.loaded_ns
            && now_ns >= t + DSP_START_NS {
            self.running = true;
        }
    }

    pub fn next_event_ns(&self) -> Option<u64> {
        let start = self.loaded_ns.filter(|_| !self.running).map(|t| t + DSP_START_NS);
        [start, self.pause_until].into_iter().flatten().min()
    }

    /// The boot pins: (P7_6 flow control, P7_7 boot flag) while the boot
    /// owns them; None once the program runs (P7_6 is then the command
    /// link's, P7_7 stays high) or before release.
    pub fn boot_pins(&self) -> Option<(bool, bool)> {
        match (self.boot_from, self.loaded_ns) {
            (None, _) => None,
            (Some(_), None) => Some((self.pause_until.is_none(), true)),
            (Some(_), Some(_)) if !self.running => Some((false, false)),
            _ => None,
        }
    }

    pub fn dsp_running(&self) -> bool {
        self.running
    }
}

impl SpiTarget for ConfigFlash {
    fn select(&mut self, _now_ns: u64, _ssl: u8) {
        self.first = true;
        self.abytes = 0;
    }

    fn deselect(&mut self, _now_ns: u64) {
        self.op = 0;
    }

    fn transfer(&mut self, _now_ns: u64, mosi: u8) -> u8 {
        self.clocked += 1;
        if self.first {
            self.first = false;
            self.op = mosi;
            self.addr = 0;
            if mosi == 0x03 || mosi == 0x0b {
                self.reads += 1;
            }
            return 0xff;
        }
        match self.op {
            // READ and FAST_READ: three address bytes (and a dummy for 0B).
            0x03 | 0x0b => {
                let need = if self.op == 0x0b { 4 } else { 3 };
                if self.abytes < need {
                    if self.abytes < 3 {
                        self.addr = self.addr << 8 | mosi as u32;
                    }
                    self.abytes += 1;
                    return 0xff;
                }
                let v = self.data.get(self.addr as usize).copied().unwrap_or(0xff);
                self.addr = (self.addr + 1) & 0x1f_ffff;
                v
            }
            // RDID: ISSI, IS25LP016D.
            0x9f => {
                let id = [0x9d, 0x60, 0x15];
                let v = id.get(self.abytes as usize).copied().unwrap_or(0);
                self.abytes += 1;
                v
            }
            // RDSR: never busy.
            0x05 => 0x00,
            _ => 0xff,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A word as 705E140 sends it: one SPE period, SSLKP clear, so a
    /// selection a byte.
    fn word(d: &mut IfDsp, t: u64, w: u32) -> u32 {
        d.enable(t, true);
        let mut r = [0u8; 4];
        for (k, b) in w.to_be_bytes().into_iter().enumerate() {
            d.select(t, 0);
            r[k] = d.transfer(t, b);
            d.deselect(t);
        }
        d.enable(t, false);
        u32::from_be_bytes(r)
    }

    #[test]
    fn identity_records_answer_class_f_after_p7_6() {
        let mut d = IfDsp::new();
        word(&mut d, 0, 0xe000_0000);
        assert!(!d.reply_waiting(0));
        assert!(d.reply_waiting(REPLY_DELAY_NS));
        assert_eq!(word(&mut d, REPLY_DELAY_NS, 0xffff_ffff), 0xf033_3036, "3.06");
        assert!(!d.reply_waiting(REPLY_DELAY_NS));
        word(&mut d, 100_000, 0xe000_0003);
        assert_eq!(word(&mut d, 200_000, 0xffff_ffff), 0xf030_3030, "record 1 half 1");
        // The idle poll is not a command.
        assert_eq!(word(&mut d, 300_000, 0x8000_0000), 0);
        assert_eq!((d.polls, d.commands), (1, 2));
    }

    /// Another release's versions, as its header spells them, are what
    /// the identity records answer; a malformed field changes nothing.
    #[test]
    fn identity_records_answer_the_versions_a_release_names() {
        let mut d = IfDsp::new();
        d.set_versions(["1.11", "0.10", "x"]);
        let mut answer = |rec: u32| {
            word(&mut d, 0, 0xe000_0000 | rec << 1);
            word(&mut d, REPLY_DELAY_NS, 0xffff_ffff)
        };
        assert_eq!(answer(0), 0xf031_3131, "1.11");
        assert_eq!(answer(1), 0xf030_3130, "0.10");
        assert_eq!(answer(2), 0xf033_3030, "record 2 keeps 3.00");
    }

    #[test]
    fn the_s_meter_reports_once_tuned_in_answer_to_a_poll() {
        let mut d = IfDsp::new();
        word(&mut d, 0, 0x1300_0000);
        word(&mut d, 50_000_000, 0x8000_0000);
        assert!(!d.reply_waiting(50_000_000 + REPLY_DELAY_NS), "no meter at frequency 0 (start-up)");
        word(&mut d, 50_000_000, 0x1302_26c8);
        assert_eq!(d.frequency, Some(14_100_000));
        d.level = 0x13e;
        word(&mut d, 60_000_000, 0x8000_0000);
        assert!(!d.reply_waiting(60_000_000 + REPLY_DELAY_NS - 1), "the DSP takes a moment");
        assert!(d.reply_waiting(60_000_000 + REPLY_DELAY_NS));
        assert_eq!(word(&mut d, 60_100_000, 0xffff_ffff), 0x113e_0000);
        // Polls before the next report is due get nothing.
        word(&mut d, 65_000_000, 0x8000_0000);
        assert!(!d.reply_waiting(66_000_000));
        word(&mut d, 70_000_000, 0x8000_0000);
        assert!(d.reply_waiting(70_000_000 + REPLY_DELAY_NS));
    }

    /// The case that silenced the radio: a report falls due while the CPU
    /// is about to send a command, not polling. P7_6 must stay low, or
    /// 705E140's driver drops the command it was about to send.
    #[test]
    fn a_due_report_never_raises_p7_6_without_a_poll() {
        let mut d = IfDsp::new();
        word(&mut d, 0, 0x1302_26c8);
        for t in (0..100).map(|k| k * 1_000_000) {
            d.step(t);
            assert!(!d.reply_waiting(t), "P7_6 at {t} ns with no poll");
            assert_eq!(d.next_event_ns(t), None, "nothing scheduled without a poll");
            word(&mut d, t, 0x0184_5e50);
        }
        assert_eq!(d.rx_word, 0x0184_5e50);
        // The poll that follows is answered, and only once.
        word(&mut d, 100_000_000, 0x8000_0000);
        assert!(d.reply_waiting(100_000_000 + REPLY_DELAY_NS));
        assert_eq!(word(&mut d, 100_100_000, 0xffff_ffff) >> 28, 1);
        word(&mut d, 100_200_000, 0x8000_0000);
        assert!(!d.reply_waiting(101_000_000));
    }

    static FLASH: [u8; 8] = [1, 2, 3, 4, 5, 6, 7, 8];

    fn read(f: &mut ConfigFlash, addr: u32, n: usize) -> Vec<u8> {
        f.select(0, 0);
        f.transfer(0, 0x03);
        for b in &addr.to_be_bytes()[1..] {
            f.transfer(0, *b);
        }
        let v = (0..n).map(|_| f.transfer(0, 0)).collect();
        f.deselect(0);
        v
    }

    #[test]
    fn the_fpga_configures_from_what_the_cpu_reads() {
        let mut f = ConfigFlash::new(&FLASH);
        f.set_nconfig(false);
        assert!(!f.nstatus() && !f.conf_done());
        f.set_nconfig(true);
        assert!(f.nstatus());
        assert_eq!(read(&mut f, 2, 3), [3, 4, 5]);
        assert!(!f.conf_done());
        f.clocked += FPGA_BYTES;
        assert!(f.conf_done());
    }

    #[test]
    fn the_dsp_boot_drops_p7_7_after_its_image_then_runs() {
        let mut f = ConfigFlash::new(&FLASH);
        assert_eq!(f.boot_pins(), None);
        f.set_dsp_release(true);
        assert_eq!(f.boot_pins(), Some((true, true)), "loader running, go ahead");
        // Flow control: a pause after each PAUSE_EVERY bytes.
        f.clocked += PAUSE_EVERY;
        f.step(100);
        assert_eq!(f.boot_pins(), Some((false, true)), "paused");
        assert_eq!(f.next_event_ns(), Some(100 + PAUSE_NS));
        f.step(100 + PAUSE_NS);
        assert_eq!(f.boot_pins(), Some((true, true)), "going again");
        f.clocked += DSP_BYTES;
        f.step(1_000);
        assert_eq!(f.boot_pins(), Some((false, false)), "loaded");
        assert_eq!(f.next_event_ns(), Some(1_000 + DSP_START_NS));
        f.step(1_000 + DSP_START_NS);
        assert!(f.dsp_running());
        assert_eq!(f.boot_pins(), None);
        // A second release starts over, counting from then.
        f.set_dsp_release(true);
        assert_eq!(f.boot_pins(), Some((true, true)));
        f.step(10_000_000);
        f.step(10_000_000 + PAUSE_NS);
        assert_eq!(f.boot_pins(), Some((true, true)), "what went before does not count");
    }
}
