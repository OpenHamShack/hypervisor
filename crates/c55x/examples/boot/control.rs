//! Replay CPLD-to-DSP_PD control writes. Inversion is a negative control.
//! Replay only ARM writes; there is no periodic clock or host GPIO stimulus.
use c55x::{exec::BusError, peripherals::C5517};
use std::{fs, path::Path};

#[derive(Clone, Copy, Debug)]
pub enum Polarity {
    Bit3,
    InvertedBit3,
}

pub struct Control {
    writes: Vec<(u64, u8)>,
    next: usize,
    polarity: Polarity,
    trace: String,
}

impl Control {
    pub fn load(path: &Path, polarity: Polarity) -> Result<Self, String> {
        Self::parse(
            &fs::read_to_string(path).map_err(|_| "read ARM control capture")?,
            polarity,
        )
    }

    fn parse(input: &str, polarity: Polarity) -> Result<Self, String> {
        let mut lines = input.lines();
        if lines.next() != Some("ns\tpc\tlr\taddress\tsize\tvalue") {
            return Err("invalid ARM control header".into());
        }
        let mut writes = Vec::new();
        let mut before = 0;
        for line in lines {
            let f: Vec<_> = line.split('\t').collect();
            if f.len() != 6 {
                return Err("invalid ARM control row".into());
            }
            let ns: u64 = f[0].parse().map_err(|_| "invalid control timestamp")?;
            let _pc = u32::from_str_radix(f[1], 16).map_err(|_| "invalid control PC")?;
            let _lr = u32::from_str_radix(f[2], 16).map_err(|_| "invalid control LR")?;
            let addr = u32::from_str_radix(f[3], 16).map_err(|_| "invalid control address")?;
            let size: u8 = f[4].parse().map_err(|_| "invalid control width")?;
            let value = u8::from_str_radix(f[5], 16).map_err(|_| "invalid control byte")?;
            if ns < before
                || size != 1
                || !(0x08000000..=0x0800000e).contains(&addr)
                || addr & 1 != 0
            {
                return Err("invalid control ordering/address/width".into());
            }
            before = ns;
            if addr == 0x08000000 {
                writes.push((ns, value));
            }
            if writes.len() > 65536 {
                return Err("control capture overflow".into());
            }
        }
        if writes.is_empty() {
            return Err("no CPLD control writes".into());
        }
        Ok(Self {
            writes,
            next: 0,
            polarity,
            trace: "arm_ns\tdsp_packet\tcontrol\tgpio16_high\n".into(),
        })
    }

    /// Functional ordering at the same rendezvous as MOSI, not ns-to-cycle
    /// conversion. While idle the next ARM event can change the wake pin.
    pub fn advance<const N: usize>(
        &mut self,
        ns: u64,
        packets: u64,
        bus: &mut C5517<N>,
    ) -> Result<(), BusError> {
        while let Some(&(when, value)) = self.writes.get(self.next) {
            if when > ns {
                break;
            }
            let high = (value & 8 != 0) ^ matches!(self.polarity, Polarity::InvertedBit3);
            let control = if high { c55x::board::DSP_PD } else { 0 };
            c55x::board::Ic9700::dsp_control(bus, control);
            self.trace
                .push_str(&format!("{when}\t{packets}\t{value:02x}\t{high}\n"));
            self.next += 1;
        }
        Ok(())
    }

    pub fn save(&self, output: &Path) -> Result<(), String> {
        fs::write(output.join("gpio16-replay.tsv"), &self.trace).map_err(|e| e.to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use c55x::exec::Bus;

    #[test]
    fn ordered_writes_drive_both_polarities_and_shared_int0_without_a_clock() {
        let input = "ns\tpc\tlr\taddress\tsize\tvalue\n10\t0\t0\t08000000\t1\t00000020\n20\t0\t0\t08000000\t1\t00000028\n30\t0\t0\t08000000\t1\t00000020\n";
        for (polarity, expected) in [
            (Polarity::Bit3, [0, 1, 0]),
            (Polarity::InvertedBit3, [1, 0, 1]),
        ] {
            let mut c = Control::parse(input, polarity).unwrap();
            let mut b = C5517::<4>::default();
            for (ns, high) in [10, 20, 30].into_iter().zip(expected) {
                c.advance(ns, ns, &mut b).unwrap();
                assert_eq!(b.read(0x1c09).unwrap() & 1, high);
                b.tick(1);
            }
            let old = c.trace.clone();
            c.advance(u64::MAX, 100, &mut b).unwrap();
            assert_eq!(c.trace, old);
        }
    }

    #[test]
    fn malformed_or_empty_control_evidence_rejects() {
        let header = "ns\tpc\tlr\taddress\tsize\tvalue\n";
        for row in [
            "",
            "1\t0\t0\t08000000\t4\t00\n",
            "1\t0\t0\t08000001\t1\t00\n",
            "1\t0\t0\t08000000\t1\t100\n",
            "2\t0\t0\t08000000\t1\t00\n1\t0\t0\t08000000\t1\t08\n",
        ] {
            assert!(Control::parse(&format!("{header}{row}"), Polarity::Bit3).is_err());
        }
    }
}
