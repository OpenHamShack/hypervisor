//! IC602 DV DSP's receive peer on RSPI0, with P3_8 request. The
//! C5517/AMBE image stays opaque: only the modem and CPU-facing reports
//! are modelled. See notes/ic705-dv.md for provenance and limitations.
use parts::dstar::{Event, Receiver, slow_data};
use rza1::spi::SpiTarget;

/// The version the DSP reports at start-up (705E140's, "d.dd"): what a host
/// that names no release gets. Each release's main program wants its own,
/// which the update header names (`set_version`).
pub const VERSION: &[u8; 4] = b"1.41";
pub const REPORT_AT_NS: u64 = 100_000_000;
const QUEUE: usize = 1024;

#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 2))]
pub struct DvDsp {
    version: [u8; 4],
    out: [u8; QUEUE],
    head: usize,
    len: usize,
    out_remaining: usize,
    report_due: Option<u64>,
    rx: [u8; 64],
    rx_len: usize,
    expected: usize,
    slow: [u8; 6],
    half: bool,
    pub receiver: Receiver,
    pub from_cpu: u64,
    pub to_cpu: u64,
    pub last_type: Option<u8>,
    pub dropped: u64,
    pub operating: [u8; 6],
    source_hz: Option<i64>,
    pub rx_headers: u64,
    pub rx_frames: u64,
    pub rx_ends: u64,
}
impl Default for DvDsp {
    fn default() -> Self {
        Self::new()
    }
}
impl DvDsp {
    pub fn new() -> Self {
        Self {
            version: *VERSION,
            out: [0; QUEUE],
            head: 0,
            len: 0,
            out_remaining: 0,
            report_due: Some(REPORT_AT_NS),
            rx: [0; 64],
            rx_len: 0,
            expected: 0,
            slow: [0; 6],
            half: false,
            receiver: Receiver::new(),
            from_cpu: 0,
            to_cpu: 0,
            last_type: None,
            dropped: 0,
            operating: [0; 6],
            source_hz: None,
            rx_headers: 0,
            rx_frames: 0,
            rx_ends: 0,
        }
    }
    fn queue(&mut self, typ: u8, data: &[u8]) -> bool {
        let n = data.len() + 3;
        if self.len + n > QUEUE {
            self.dropped += 1;
            return false;
        }
        for b in core::iter::once((data.len() + 2) as u8)
            .chain(core::iter::once(typ))
            .chain(data.iter().copied())
            .chain(core::iter::once(0xff))
        {
            self.out[(self.head + self.len) % QUEUE] = b;
            self.len += 1;
        }
        true
    }
    /// Report another version from now on ("1.32", as an update header
    /// has it); anything not four characters long changes nothing.
    /// Identity only: nothing the DSP does depends on it.
    pub fn set_version(&mut self, version: &str) {
        if let Ok(v) = <[u8; 4]>::try_from(version.as_bytes()) {
            self.version = v;
        }
    }
    fn version(&mut self) {
        let mut data = [b' '; 20];
        data[8..12].copy_from_slice(&self.version);
        self.queue(0, &data);
    }
    pub fn step(&mut self, now_ns: u64) {
        if self.report_due.is_some_and(|t| now_ns >= t) {
            self.report_due = None;
            self.version();
        }
    }
    pub fn next_event_ns(&self) -> Option<u64> {
        self.report_due
    }
    pub fn data_waiting(&self) -> bool {
        self.len > 0
    }
    pub fn receive(&mut self, rate: u32, pcm: &[i16]) {
        for &sample in pcm {
            if let Some(event) = self.receiver.sample(rate, sample) {
                self.event(event);
            }
        }
    }
    pub fn source_frequency(&mut self, hz: i64) {
        if self.source_hz != Some(hz) {
            self.stop_receive();
            self.source_hz = Some(hz);
        }
    }
    pub fn stop_receive(&mut self) {
        if self.receiver.active() {
            self.event(Event::End);
        }
        self.receiver.reset();
        self.half = false;
    }
    fn event(&mut self, event: Event) {
        // Reserve enough room for the end report. Never splice/drop bytes
        // inside a report, even if the CPU stops clocking the link.
        if self.len > QUEUE - 96 && !matches!(event, Event::End) {
            self.dropped += 1;
            self.stop_receive();
            return;
        }
        match event {
            Event::Header(header) => {
                self.half = false;
                self.queue(0x02, &[0x08, 0]); // main receiver carrier/receive status
                let mut data = [0; 42];
                data[..39].copy_from_slice(&header[..39]);
                self.queue(0x04, &data); // CRC already checked by the modem
                self.rx_headers += 1;
            }
            Event::Frame {
                ambe,
                slow,
                sequence,
            } => {
                // The CPU's raw DV monitor receives the untouched channel
                // bytes. No guessed silence frame, AMBE decoding or audio.
                let mut data = [0; 14];
                data[0] = sequence; // main lane (bit 6 clear), sequence in low bits
                data[2..11].copy_from_slice(&ambe);
                data[11..14].copy_from_slice(&slow);
                self.queue(0x60, &data);
                if sequence == 0 {
                    self.half = false;
                } else if sequence % 2 == 1 {
                    self.slow[..3].copy_from_slice(&slow_data(slow));
                    self.half = true;
                } else if self.half {
                    self.slow[3..].copy_from_slice(&slow_data(slow));
                    self.half = false;
                    let mut block = [0; 7];
                    block[..6].copy_from_slice(&self.slow);
                    self.queue(0x08, &block);
                }
                self.rx_frames += 1;
            }
            Event::End => {
                self.half = false;
                self.queue(0x0c, &[0, 0]);
                self.queue(0x02, &[0, 0]);
                self.rx_ends += 1;
            }
        }
    }
    fn take(&mut self, byte: u8) {
        if self.expected == 0 {
            if byte == 0xff || byte < 2 || byte as usize >= self.rx.len() {
                return;
            }
            self.expected = byte as usize;
            self.rx_len = 0;
            return;
        }
        self.rx[self.rx_len] = byte;
        self.rx_len += 1;
        if self.rx_len == self.expected {
            self.expected = 0;
            if byte == 0xff {
                self.from_cpu += 1;
                self.last_type = Some(self.rx[0]);
                if self.rx[0] == 0 {
                    self.version();
                }
                if self.rx[0] == 1 && self.rx_len == 8 {
                    self.operating.copy_from_slice(&self.rx[1..7]);
                }
            }
            self.rx_len = 0;
        }
    }
}
impl SpiTarget for DvDsp {
    fn select(&mut self, _: u64, _: u8) {}
    fn deselect(&mut self, _: u64) {}
    fn transfer(&mut self, _: u64, mosi: u8) -> u8 {
        let miso = if self.len > 0 {
            let byte = self.out[self.head];
            self.head = (self.head + 1) % QUEUE;
            self.len -= 1;
            if self.out_remaining == 0 {
                self.out_remaining = byte as usize;
            } else {
                self.out_remaining -= 1;
                if self.out_remaining == 0 {
                    self.to_cpu += 1;
                }
            }
            byte
        } else {
            0xff
        };
        self.take(mosi);
        miso
    }
}

#[cfg(test)]
mod tests;
