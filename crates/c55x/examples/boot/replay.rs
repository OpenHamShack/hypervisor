//! One-way, receiver-paced replay. Recorded MISO is never fed to the DSP.
//! ARM timestamps are retained as provenance, not mapped to DSP cycles.
use c55x::peripherals::McSpi;
use std::{fs, path::Path};

pub struct Replay {
    words: Vec<(u64, u8)>,
    next: usize,
    trace: String,
}
impl Replay {
    pub fn load(path: &Path) -> Result<Self, String> {
        let input = fs::read_to_string(path).map_err(|_| "read private ARM wire capture")?;
        Self::parse(&input)
    }
    fn parse(input: &str) -> Result<Self, String> {
        let mut lines = input.lines();
        if lines.next() != Some("ns\tmosi\tmiso") {
            return Err("invalid ARM wire header".into());
        }
        let mut words = Vec::new();
        for line in lines {
            let fields: Vec<_> = line.split('\t').collect();
            if fields.len() != 3 {
                return Err("invalid ARM wire row".into());
            }
            let ns = fields[0]
                .parse::<u64>()
                .map_err(|_| "invalid ARM timestamp")?;
            let mosi = u8::from_str_radix(fields[1], 16).map_err(|_| "invalid ARM MOSI")?;
            let _ = u8::from_str_radix(fields[2], 16).map_err(|_| "invalid ARM MISO")?;
            if words.last().is_some_and(|&(before, _)| ns < before) {
                return Err("ARM timestamps go backwards".into());
            }
            words.push((ns, mosi));
            if words.len() >= 65536 {
                return Err("ARM capture overflow".into());
            }
        }
        let mut cursor = 0;
        let mut frames = 0;
        while cursor < words.len() {
            let size = usize::from(words[cursor].1);
            if size == 0 || size == 255 {
                cursor += 1;
                continue;
            }
            if !(2..=0x30).contains(&size) {
                return Err("invalid ARM request size".into());
            }
            cursor += size + 1;
            if cursor > words.len() || words[cursor - 1].1 != 255 {
                return Err("incomplete ARM request".into());
            }
            frames += 1;
        }
        if frames == 0 {
            return Err("ARM capture has no request frames".into());
        }
        Ok(Self {
            words,
            next: 0,
            trace: "arm_ns\tdsp_packet\tmosi\tdsp_miso\n".into(),
        })
    }
    pub fn tick(&mut self, packets: u64, spi: &mut McSpi, request: bool) -> Result<(), String> {
        // ARM's first clocks follow its CPLD request-line poll, not merely
        // McSPI channel enable. Otherwise they consume reset TX data before
        // the firmware has queued its startup status.
        if (self.next == 0 && !request) || !spi.ready() || spi.rx_pending() || !spi.tx_pending() {
            return Ok(());
        }
        if let Some(&(ns, mosi)) = self.words.get(self.next) {
            let miso = spi
                .clock(u32::from(mosi))
                .map_err(|e| format!("McSPI replay: {e:?}"))?;
            self.trace
                .push_str(&format!("{ns}\t{packets}\t{mosi:02x}\t{miso:02x}\n"));
            self.next += 1;
        }
        Ok(())
    }
    pub fn complete(&self) -> bool {
        self.next == self.words.len()
    }
    pub fn next_ns(&self) -> Option<u64> {
        self.words.get(self.next).map(|&(ns, _)| ns)
    }
    pub fn save(&self, output: &Path) -> Result<(), String> {
        fs::write(output.join("mcspi-replay.tsv"), &self.trace).map_err(|e| e.to_string())
    }
    pub fn progress(&self) -> (usize, usize) {
        (self.next, self.words.len())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use c55x::{exec::Bus, peripherals::C5517};
    #[test]
    fn only_recorded_mosi_is_clocked_and_receiver_must_consume_each_byte() {
        let mut r = Replay::parse("ns\tmosi\tmiso\n1\t02\t99\n2\ta1\t88\n2\tff\t77\n").unwrap();
        let mut b = C5517::<4>::default();
        r.tick(0, &mut b.mcspi, true).unwrap();
        assert_eq!(r.progress(), (0, 3));
        b.write(0x352c, 7 << 7).unwrap();
        b.write(0x3534, 1).unwrap();
        r.tick(0, &mut b.mcspi, false).unwrap();
        assert_eq!(r.progress(), (0, 3));
        for (n, byte) in [2, 0xa1, 0xff].into_iter().enumerate() {
            b.write(0x3538, 0x5a).unwrap();
            r.tick(n as u64, &mut b.mcspi, true).unwrap();
            assert_eq!(r.progress().0, n + 1);
            r.tick(n as u64, &mut b.mcspi, false).unwrap();
            assert_eq!(r.progress().0, n + 1);
            assert_eq!(b.read(0x353c).unwrap(), byte);
            assert!(!b.mcspi.tx_pending());
            r.tick(n as u64, &mut b.mcspi, false).unwrap();
            assert_eq!(r.progress().0, n + 1);
        }
        assert!(r.complete());
        assert!(r.trace.lines().skip(1).all(|row| row.ends_with("\t5a")));
    }
    #[test]
    fn empty_truncated_invalid_and_backwards_inputs_reject() {
        for data in [
            "",
            "ns\tmosi\tmiso\n1\tff\t00\n",
            "ns\tmosi\tmiso\n1\t02\t00\n2\ta1\t00\n",
            "ns\tmosi\tmiso\n1\t31\t00\n",
            "ns\tmosi\tmiso\n2\t02\t00\n1\ta1\t00\n2\tff\t00\n",
        ] {
            assert!(Replay::parse(data).is_err());
        }
    }
}
