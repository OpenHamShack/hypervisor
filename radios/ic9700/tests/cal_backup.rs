//! Synthetic host proof against the production EEPROM and SPIBSC1 models.
//! No guest, hardware, firmware, network or transmitter is involved.
use hv_core::{i2c::I2cTarget, mmio::{Ctx, Device}};
use ic9700::{cal_backup::*, eeprom::{self, Eeproms}};
use rza1::spibsc::{self, FlashPart, Spibsc};

fn audited_eeprom(bytes: &[u8]) -> Eeproms {
    let mut e = eeprom::eeproms(bytes);
    for dev in 0x50..=0x53 { eeprom::half_at(&mut e, dev).audit_writes(); }
    e
}
fn assert_eeprom_unchanged(e: &mut Eeproms, bytes: &[u8]) {
    for dev in 0x50..=0x53 {
        let half = eeprom::half_at(e, dev);
        assert_eq!(half.write_audit().unwrap(), parts::eeprom24::WriteAudit::default());
        let at = usize::from(dev - 0x50) * HALF_SIZE;
        assert_eq!(&half.contents()[..], &bytes[at..at+HALF_SIZE]);
    }
    assert!(!e.take_dirty());
}
fn audited_nor(bytes: &[u8]) -> Spibsc {
    let mut f = Spibsc::with_part(FlashPart::S25FL127S);
    f.attach(Box::leak(bytes.to_vec().into_boxed_slice()), FlashPart::S25FL127S, |_, _| {});
    // IC331's independently established manual-controller setting; no WRR.
    f.write(&Ctx::default(), spibsc::CMNCR, 4, 0x81ff_f368);
    f.set_cr1(spibsc::CR1_FACTORY);
    f.audit_writes();
    f
}
fn assert_nor_unchanged(f: &Spibsc, bytes: &[u8]) {
    assert!(f.write_audit().unwrap().is_read_only());
    assert_eq!(f.flash().unwrap(), bytes);
    assert_eq!(f.log.garbled, 0);
    assert_eq!((f.log.erases, f.log.page_programs, f.log.wrsr), (0, 0, 0));
}
fn pattern(size: usize) -> Vec<u8> { (0..size).map(|n| ((n * 29) ^ (n >> 8) ^ (n >> 16)) as u8).collect() }

#[test]
fn full_images_twice_match_every_byte_with_zero_write_attempts() {
    let seed_dir = std::env::var_os("IHV_CALBACKUP_SEED_DIR").map(std::path::PathBuf::from);
    let eeprom_seed = seed_dir.as_ref().map_or_else(|| pattern(EEPROM_SIZE), |d| std::fs::read(d.join("eeprom.seed.bin")).unwrap());
    let nor_seed = seed_dir.as_ref().map_or_else(|| pattern(NOR_SIZE), |d| std::fs::read(d.join("ic331.seed.bin")).unwrap());
    assert_eq!((eeprom_seed.len(), nor_seed.len()), (EEPROM_SIZE, NOR_SIZE));
    let mut e = audited_eeprom(&eeprom_seed);
    let mut f = audited_nor(&nor_seed);
    for pass in 1..=2 {
        let mut eb = vec![0; EEPROM_SIZE];
        EepromReader::new(&mut e).image(&mut eb).unwrap();
        let mut nb = vec![0; NOR_SIZE];
        let mut reader = NorReader::new(&mut f).unwrap();
        assert_eq!(reader.identity().unwrap(), [1, 0x20, 0x18]);
        reader.image(&mut nb).unwrap();
        assert_eq!(eb, eeprom_seed);
        assert_eq!(nb, nor_seed);
        if let Some(d) = &seed_dir {
            std::fs::write(d.join(format!("ic191.read{pass}.bin")), &eb[..EEPROM_SIZE/2]).unwrap();
            std::fs::write(d.join(format!("ic192.read{pass}.bin")), &eb[EEPROM_SIZE/2..]).unwrap();
            std::fs::write(d.join(format!("ic331.read{pass}.bin")), &nb).unwrap();
        }
    }
    assert_eeprom_unchanged(&mut e, &eeprom_seed);
    assert_nor_unchanged(&f, &nor_seed);
}

#[test]
fn nack_timeout_before_and_after_every_eeprom_phase_cannot_write() {
    let bytes = pattern(EEPROM_SIZE);
    let mut e = audited_eeprom(&bytes);
    for half in Half::ALL {
        for error in [Error::Nack, Error::Timeout] {
            for after in [false, true] {
                // START+W, two address bytes, repeated START+R, 256 data,
                // STOP; includes ambiguous completion and last-byte NACK.
                for step in 0..=260 {
                    let mut r = EepromReader::new(&mut e);
                    r.inject(Fault { step, after, error });
                    let mut out = [0xa5; CHUNK];
                    assert_eq!(r.read(half, 0xff00, &mut out), Err(error));
                    assert_eq!(out, [0; CHUNK]);
                    r.read(half, 0xff00, &mut out).unwrap();
                    let at = usize::from(half.slave() - 0x50) * HALF_SIZE + 0xff00;
                    assert_eq!(&out, &bytes[at..at+CHUNK]);
                }
            }
        }
    }
    assert_eeprom_unchanged(&mut e, &bytes);
}

#[test]
fn late_eeprom_image_failures_discard_already_read_halves() {
    let bytes = pattern(EEPROM_SIZE);
    let mut e = audited_eeprom(&bytes);
    let chunk_steps = {
        let mut r = EepromReader::new(&mut e);
        r.read(Half::Ic191Low, 0, &mut [0; CHUNK]).unwrap(); r.steps()
    };
    let half_steps = chunk_steps * (HALF_SIZE / CHUNK);
    for step in [chunk_steps, half_steps, 2 * half_steps, 3 * half_steps, 4 * half_steps - 1] {
        for after in [false, true] {
            for error in [Error::Nack, Error::Timeout] {
                let mut r = EepromReader::new(&mut e);
                r.inject(Fault { step, after, error });
                let mut out = vec![0xa5; EEPROM_SIZE];
                assert_eq!(r.image(&mut out), Err(error));
                assert_eq!(r.steps(), step + 1);
                assert!(out.iter().all(|b| *b == 0));
                r.read(Half::Ic192High, 0xff00, &mut out[..CHUNK]).unwrap();
                assert_eq!(&out[..CHUNK], &bytes[EEPROM_SIZE-CHUNK..]);
            }
        }
    }
    assert_eeprom_unchanged(&mut e, &bytes);
}

#[derive(Debug, PartialEq, Eq)]
enum Wire { Start(u8, bool), Write(u8), Read(bool), Stop }
struct Trace<T> { target: T, wire: Vec<Wire> }
impl<T: I2cTarget> I2cTarget for Trace<T> {
    fn start(&mut self, now: u64, addr: u8, read: bool) -> bool {
        self.wire.push(Wire::Start(addr, read)); self.target.start(now, addr, read)
    }
    fn write(&mut self, byte: u8) -> bool {
        self.wire.push(Wire::Write(byte)); self.target.write(byte)
    }
    fn read(&mut self, ack: bool) -> u8 {
        self.wire.push(Wire::Read(ack)); self.target.read(ack)
    }
    fn stop(&mut self, now: u64) {
        self.wire.push(Wire::Stop); self.target.stop(now)
    }
}

#[test]
fn eeprom_wire_grammar_has_only_address_writes_restart_and_final_nack() {
    let bytes = pattern(EEPROM_SIZE);
    let mut bus = Trace { target: audited_eeprom(&bytes), wire: Vec::new() };
    for half in Half::ALL {
        for size in [1, 2, 3, 255, CHUNK] {
            bus.wire.clear();
            let mut out = vec![0; size];
            EepromReader::new(&mut bus).read(half, 0xff00, &mut out).unwrap();
            assert_eq!(&bus.wire[..4], &[
                Wire::Start(half.slave(), false), Wire::Write(0xff), Wire::Write(0),
                Wire::Start(half.slave(), true),
            ]);
            assert_eq!(bus.wire.len(), size + 5);
            assert!(bus.wire[4..size+3].iter().all(|op| *op == Wire::Read(true)));
            assert_eq!(&bus.wire[size+3..], &[Wire::Read(false), Wire::Stop]);
            let at = usize::from(half.slave() - 0x50) * HALF_SIZE + 0xff00;
            assert_eq!(&out, &bytes[at..at+size]);
        }
    }
    assert_eeprom_unchanged(&mut bus.target, &bytes);
}

#[test]
fn timeout_before_and_after_each_nor_register_operation_cannot_write() {
    let bytes = pattern(NOR_SIZE);
    let mut f = audited_nor(&bytes);
    for kind in [ArrayRead::Read, ArrayRead::FastRead] {
        for size in [1, 2, 3, 4, 5, CHUNK] {
            let address = (NOR_SIZE - size) as u32;
            let steps = {
                let mut r = NorReader::new(&mut f).unwrap();
                let mut out = vec![0; size];
                r.read(kind, address, &mut out).unwrap();
                assert_eq!(&out, &bytes[NOR_SIZE-size..]); r.steps()
            };
            for after in [false, true] {
                for step in 0..steps {
                    let mut r = NorReader::new(&mut f).unwrap();
                    r.inject(Fault { step, after, error: Error::Timeout });
                    let mut out = vec![0xa5; size];
                    assert_eq!(r.read(kind, address, &mut out), Err(Error::Timeout));
                    assert!(out.iter().all(|b| *b == 0));
                    r.read(kind, address, &mut out).unwrap();
                    assert_eq!(&out, &bytes[NOR_SIZE-size..]);
                }
            }
        }
    }
    assert_nor_unchanged(&f, &bytes);
}

#[test]
fn late_nor_image_and_final_status_failures_discard_all_completed_chunks() {
    let bytes = pattern(NOR_SIZE);
    let mut f = audited_nor(&bytes);
    let mut r = NorReader::new(&mut f).unwrap();
    r.status().unwrap();
    let status_steps = r.steps();
    r.read(ArrayRead::Read, 0, &mut [0; CHUNK]).unwrap();
    let chunk_steps = r.steps();
    let chunks = NOR_SIZE / CHUNK;
    let final_status = status_steps + chunks * chunk_steps;
    for step in [status_steps + chunks/2 * chunk_steps,
                 final_status - 1, final_status, final_status + status_steps - 1] {
        for after in [false, true] {
            r.inject(Fault { step, after, error: Error::Timeout });
            let mut out = vec![0xa5; NOR_SIZE];
            assert_eq!(r.image(&mut out), Err(Error::Timeout));
            assert_eq!(r.steps(), step + 1);
            assert!(out.iter().all(|b| *b == 0));
            assert_eq!(r.identity().unwrap(), [1, 0x20, 0x18]);
            r.read(ArrayRead::Read, 0xffff00, &mut out[..CHUNK]).unwrap();
            assert_eq!(&out[..CHUNK], &bytes[NOR_SIZE-CHUNK..]);
        }
    }
    assert_nor_unchanged(&f, &bytes);
}

#[test]
fn status_identity_and_whole_image_failure_also_fail_closed() {
    let bytes = pattern(NOR_SIZE);
    let mut f = audited_nor(&bytes);
    for id in [false, true] {
        let steps = {
            let mut r = NorReader::new(&mut f).unwrap();
            if id { r.identity().unwrap(); } else { r.status().unwrap(); }
            r.steps()
        };
        for after in [false, true] {
            for step in 0..steps {
                let mut r = NorReader::new(&mut f).unwrap();
                r.inject(Fault { step, after, error: Error::Timeout });
                if id { assert_eq!(r.identity(), Err(Error::Timeout)); }
                else { assert_eq!(r.status(), Err(Error::Timeout)); }
                assert_eq!(r.identity().unwrap(), [1, 0x20, 0x18]);
            }
        }
    }
    let mut r = NorReader::new(&mut f).unwrap();
    r.inject(Fault { step: 0, after: true, error: Error::Timeout });
    let mut out = vec![0xa5; NOR_SIZE];
    assert_eq!(r.image(&mut out), Err(Error::Timeout));
    assert!(out.iter().all(|b| *b == 0));
    assert_nor_unchanged(&f, &bytes);
}

#[test]
fn bounds_identity_status_and_protection_are_observed_without_repair() {
    let mut e = audited_eeprom(&[]);
    let mut r = EepromReader::new(&mut e);
    assert_eq!(r.read(Half::Ic191Low, 0xffff, &mut [0; 2]), Err(Error::Bounds));
    assert_eq!(r.read(Half::Ic191Low, 0, &mut []), Err(Error::Bounds));
    let bytes = pattern(NOR_SIZE);
    let mut f = audited_nor(&bytes);
    {
        let mut r = NorReader::new(&mut f).unwrap();
        assert_eq!(r.read(ArrayRead::Read, 0xffffff, &mut [0; 2]), Err(Error::Bounds));
        assert_eq!(r.read(ArrayRead::Read, u32::MAX, &mut [0; 1]), Err(Error::Bounds));
    }
    assert_nor_unchanged(&f, &bytes);
    // Fresh model in BP=111 mode: reads are still allowed; protection is
    // observed and never lowered. Real protection bits are not assumed.
    let mut protected = Spibsc::with_part(FlashPart { bpnv: true, ..FlashPart::S25FL127S });
    protected.attach(Box::leak(bytes.clone().into_boxed_slice()), FlashPart { bpnv: true, ..FlashPart::S25FL127S }, |_, _| {});
    protected.write(&Ctx::default(), spibsc::CMNCR, 4, 0x81ff_f368);
    protected.audit_writes();
    let mut r = NorReader::new(&mut protected).unwrap();
    assert_eq!(r.status().unwrap() & spibsc::SR_BP, spibsc::SR_BP);
    r.read(ArrayRead::Read, 0, &mut [0; CHUNK]).unwrap();
    assert_nor_unchanged(&protected, &bytes);
    // Wrong manual-controller mode produces a wrong ID; do not accept an
    // all-zero/all-one "backup" or try a flash register write to fix it.
    f.write(&Ctx::default(), spibsc::CMNCR, 4, 0x817f_7300);
    assert!(matches!(NorReader::new(&mut f), Err(Error::Identity)));
}

struct Nack;
impl I2cTarget for Nack {
    fn start(&mut self, _: u64, _: u8, _: bool) -> bool { false }
    fn write(&mut self, _: u8) -> bool { panic!("data after NACK") }
    fn read(&mut self, _: bool) -> u8 { panic!("read after NACK") }
    fn stop(&mut self, _: u64) {}
}
#[test]
fn absent_device_fails_without_continuing_or_polling() {
    assert_eq!(EepromReader::new(&mut Nack).read(Half::Ic191Low, 0, &mut [1]), Err(Error::Nack));
}
