//! Read-only IC902 speech resources and the DSP's nibble decoder.
//!
//! No recordings, phrase directory, or codec tables are compiled in. All three
//! are borrowed from the caller's private flash. See notes/ic7300-speech.md for
//! the checked release, addresses, arithmetic, and remaining audio-path limits.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Image,
    Tables,
    Directory,
    Index,
    Parameter,
}

fn word(b: &[u8], p: usize) -> Result<u32, Error> {
    Ok(u32::from_le_bytes(
        b.get(p..p.checked_add(4).ok_or(Error::Image)?)
            .ok_or(Error::Image)?
            .try_into()
            .unwrap(),
    ))
}

/// This directory's command-handler bounds, not a list of spoken words.
pub const PHRASES: u16 = 189;
/// Measured from guest decoder writes versus McASP0 frames (1.42).
pub const NATIVE_HZ: u32 = 8_000;
const DATA: usize = 0x50000;

#[derive(Clone, Copy)]
pub struct Rom<'a> {
    data: &'a [u8],
    steps: &'a [u8],
    changes: &'a [u8],
    gain_q16: i32,
}

// TI SPRUFE8B pp.380/383: MVK/MVKH .S carry cst16 at bits 22..7.
// Read the actual program's speech normalization, rather than embedding its
// coefficient in source. Require unconditional forms and matching destinations.
fn gain_from_code(code: &[u8]) -> Result<i32, Error> {
    let low = word(code, 0)?;
    let high = word(code, 4)?;
    if low & 0xf000007c != 0x28 || high & 0xf000007c != 0x68 || (low ^ high) & 0x0f800002 != 0 {
        return Err(Error::Parameter);
    }
    let bits = ((low >> 7) & 0xffff) | (((high >> 7) & 0xffff) << 16);
    let exponent = (bits >> 23) & 255;
    if bits == 0 || bits > 0x3f800000 || exponent < 104 {
        return Err(Error::Parameter);
    }
    let gain = ((0x800000 | (bits & 0x7fffff)) >> (134 - exponent)) as i32;
    if gain == 0 {
        return Err(Error::Parameter);
    }
    Ok(gain)
}

impl<'a> Rom<'a> {
    /// IC-7300 1.42 IC902 layout. AIS sections locate the codec tables; this
    /// reads data only and neither runs startup nor interprets the FPGA image.
    pub fn from_flash(flash: &'a [u8]) -> Result<Self, Error> {
        if word(flash, 0)? != 0x41504954 {
            return Err(Error::Image);
        }
        let mut p = 4usize;
        let mut steps = None;
        let mut changes = None;
        let mut gain = None;
        loop {
            let cmd = word(flash, p)?;
            p += 4;
            match cmd {
                0x58535963 => {}
                0x5853590d => {
                    let f = word(flash, p)?;
                    p = p
                        .checked_add(4 + (f >> 16) as usize * 4)
                        .ok_or(Error::Image)?;
                }
                0x58535901 => {
                    let a = word(flash, p)?;
                    let a = if (0x00800000..0x00840000).contains(&a) {
                        a + 0x11000000
                    } else {
                        a
                    };
                    let n = word(flash, p + 4)? as usize;
                    p += 8;
                    let end = p
                        .checked_add(n)
                        .filter(|end| *end <= DATA)
                        .ok_or(Error::Image)?;
                    let section = flash.get(p..end).ok_or(Error::Image)?;
                    for (address, len, dst) in [
                        (0x11823880u32, 178, &mut steps),
                        (0x11825240, 16, &mut changes),
                        (0x11810f00, 8, &mut gain),
                    ] {
                        if let Some(off) = address.checked_sub(a)
                            && let Some(table) = section.get(off as usize..off as usize + len)
                            && dst.replace(table).is_some() {
                            return Err(Error::Tables);
                        }
                    }
                    p = (end + 3) & !3;
                }
                0x58535906 => {
                    word(flash, p)?;
                    break;
                }
                _ => return Err(Error::Image),
            }
            if p >= DATA {
                return Err(Error::Image);
            }
        }
        let mut rom = Self::new(
            flash.get(DATA..0x100000).ok_or(Error::Image)?,
            steps.ok_or(Error::Tables)?,
            changes.ok_or(Error::Tables)?,
        )?;
        rom.gain_q16 = gain_from_code(gain.ok_or(Error::Parameter)?)?;
        Ok(rom)
    }

    /// Also useful with synthetic, independently constructed test resources.
    pub fn new(data: &'a [u8], steps: &'a [u8], changes: &'a [u8]) -> Result<Self, Error> {
        if steps.len() != 178 || changes.len() != 16 {
            return Err(Error::Tables);
        }
        let mut previous = 0;
        for pair in steps.chunks_exact(2) {
            let step = u16::from_le_bytes(pair.try_into().unwrap());
            if step <= previous || step > 32767 {
                return Err(Error::Tables);
            }
            previous = step;
        }
        if changes.iter().any(|c| !(-1..=8).contains(&(*c as i8))) {
            return Err(Error::Tables);
        }
        let rom = Self {
            data,
            steps,
            changes,
            gain_q16: 1 << 16,
        };
        // Validate every reachable directory slot, including unused variants.
        // A zero length is a real empty phrase, not a corrupt WAV header.
        let directory = PHRASES as usize * 32;
        for index in 1..=PHRASES {
            for bank in 0..4 {
                let (offset, bytes) = rom.extent(index, bank)?;
                let end = offset.checked_add(bytes).ok_or(Error::Directory)?;
                if offset < directory
                    || offset & 1 != 0
                    || bytes > 32766
                    || data.get(offset..end).is_none()
                {
                    return Err(Error::Directory);
                }
            }
        }
        Ok(rom)
    }

    fn extent(&self, index: u16, bank: u8) -> Result<(usize, usize), Error> {
        if !(1..=PHRASES).contains(&index) || bank > 3 {
            return Err(Error::Index);
        }
        let p = (index as usize - 1) * 32 + bank as usize * 8;
        let offset = word(self.data, p)? as usize;
        let bytes = (word(self.data, p + 4)? as usize)
            .checked_mul(2)
            .ok_or(Error::Directory)?;
        Ok((offset, bytes))
    }

    pub fn phrase(&self, index: u16, bank: u8) -> Result<Phrase<'a>, Error> {
        let (offset, bytes) = self.extent(index, bank)?;
        Ok(Phrase {
            data: &self.data[offset..offset + bytes],
            tables: *self,
            decoder: Decoder::default(),
            nibble: 0,
            // The handler substitutes this pause without reading its recording.
            silence: if index == 17 { 288 } else { 0 },
        })
    }
}

#[derive(Clone, Copy, Default)]
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Decoder {
    predictor: i32,
    index: u8,
}

impl Decoder {
    fn sample(&mut self, code: u8, rom: &Rom<'_>) -> i16 {
        let p = self.index as usize * 2;
        let step = u16::from_le_bytes(rom.steps[p..p + 2].try_into().unwrap()) as i32;
        // The radio uses one multiply and truncation, including +1 before
        // shifting. Three separately truncated IMA terms give different PCM.
        let difference = ((2 * (code & 7) as i32 + 1) * step + 1) >> 3;
        self.predictor = (self.predictor
            + if code & 8 == 0 {
                difference
            } else {
                -difference
            })
        .clamp(-32768, 32767);
        self.index =
            (self.index as i32 + rom.changes[(code & 15) as usize] as i8 as i32).clamp(0, 88) as u8;
        self.predictor as i16
    }
}

pub struct Phrase<'a> {
    data: &'a [u8],
    tables: Rom<'a>,
    decoder: Decoder,
    nibble: usize,
    silence: usize,
}

impl Iterator for Phrase<'_> {
    type Item = i16;
    fn next(&mut self) -> Option<i16> {
        if self.silence != 0 {
            self.silence -= 1;
            // Do not continue into the directory's recording after the pause.
            self.nibble = self.data.len() * 2;
            return Some(0);
        }
        let byte = *self.data.get(self.nibble / 2)?;
        let code = (byte >> (4 * (self.nibble & 1))) & 15;
        self.nibble += 1;
        Some(self.decoder.sample(code, &self.tables))
    }
}

/// Guest-clocked behavioral playback. Immutable private resources are rebound
/// when restoring a snapshot; they are never serialized into the device state.
#[cfg_attr(feature = "snapshot", derive(hv_core::snapshot::State))]
#[cfg_attr(feature = "snapshot", snapshot(version = 1))]
pub struct Player {
    #[cfg_attr(feature = "snapshot", snapshot(binding))]
    rom: Option<Rom<'static>>,
    decoder: Decoder,
    offset: usize,
    nibble: usize,
    remaining: usize,
    pause: bool,
    level: u8,
    phase: u32,
    previous: i32,
    current: i32,
    running: bool,
}

impl Default for Player {
    fn default() -> Self {
        Self::new()
    }
}

impl Player {
    pub const fn new() -> Self {
        Self {
            rom: None,
            decoder: Decoder {
                predictor: 0,
                index: 0,
            },
            offset: 0,
            nibble: 0,
            remaining: 0,
            pause: false,
            level: 0,
            phase: 0,
            previous: 0,
            current: 0,
            running: false,
        }
    }

    pub fn attach(&mut self, flash: &'static [u8]) -> Result<(), Error> {
        let rom = Rom::from_flash(flash)?;
        *self = Self::new();
        self.rom = Some(rom);
        Ok(())
    }

    pub fn available(&self) -> bool {
        self.rom.is_some()
    }
    pub fn busy(&self) -> bool {
        self.running
    }

    pub fn reset(&mut self) {
        let rom = self.rom;
        *self = Self::new();
        self.rom = rom;
    }

    pub fn command(&mut self, word: u32) {
        if word >> 24 != 0x48 {
            return;
        }
        let index = ((word >> 8) & 0x3fff) as u16;
        if index == 0 {
            self.reset();
            return;
        }
        if self.busy() {
            return;
        }
        let Some(rom) = self.rom else {
            return;
        };
        let variant = ((word >> 22) & 3) as u8;
        let variant = if variant == 2 { 3 } else { variant };
        let Ok((offset, bytes)) = rom.extent(index, variant) else {
            return;
        };
        self.reset();
        self.offset = offset;
        self.pause = index == 17;
        self.remaining = if self.pause { 288 } else { bytes * 2 };
        self.level = word as u8;
        self.running = self.remaining != 0;
    }

    /// One output frame, Q23. Caller supplies the verified native clock for
    /// its firmware profile. Interpolation is behavioral, not the DSP's filter.
    /// Advance this even with no speaker consumer or announcer level zero.
    pub fn frame(&mut self, native_hz: u32, frame_hz: u32) -> i32 {
        if !self.running || native_hz == 0 || native_hz > frame_hz || !frame_hz.is_multiple_of(native_hz) {
            return 0;
        }
        if self.phase == 0 {
            if self.remaining == 0 {
                self.reset();
                return 0;
            }
            self.previous = self.current;
            self.current = if self.pause {
                0
            } else if let Some(rom) = self.rom {
                let Some(p) = self.offset.checked_add(self.nibble / 2) else {
                    self.reset();
                    return 0;
                };
                let Some(byte) = rom.data.get(p) else {
                    self.reset();
                    return 0;
                };
                let code = (byte >> (4 * (self.nibble & 1))) & 15;
                self.nibble += 1;
                self.decoder.sample(code, &rom) as i32
            } else {
                self.reset();
                return 0;
            };
            self.remaining -= 1;
        }
        let sample = self.previous
            + ((self.current - self.previous) as i64 * self.phase as i64 / frame_hz as i64) as i32;
        self.phase += native_hz;
        if self.phase >= frame_hz {
            self.phase -= frame_hz;
            if self.remaining == 0 {
                self.running = false;
            }
        }
        let gain = self.rom.map_or(0, |rom| rom.gain_q16) as i64;
        ((((sample as i64 * self.level as i64 * 256) / 255) * gain) >> 16) as i32
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    extern crate std;
    use std::vec;

    fn synthetic() -> (std::vec::Vec<u8>, std::vec::Vec<u8>, [u8; 16]) {
        let mut data = vec![0; PHRASES as usize * 32 + 8];
        let offset = (data.len() - 8) as u32;
        for row in data[..offset as usize].chunks_exact_mut(8) {
            row[..4].copy_from_slice(&offset.to_le_bytes());
            row[4..].copy_from_slice(&4u32.to_le_bytes());
        }
        data[offset as usize..].copy_from_slice(&[0x10, 0x98, 0x77, 0xff, 0x11, 0x99, 0, 0x88]);
        let steps = (0u16..89)
            .flat_map(|i| (7 + i * 100).to_le_bytes())
            .collect();
        (
            data,
            steps,
            [
                255, 255, 255, 255, 2, 4, 6, 8, 255, 255, 255, 255, 2, 4, 6, 8,
            ],
        )
    }

    pub(crate) fn flash() -> &'static [u8] {
        let (data, steps, changes) = synthetic();
        let mut program = std::vec::Vec::new();
        program.extend(0x41504954u32.to_le_bytes());
        let gain = gain_code(0x3f800000);
        for (address, bytes) in [
            (0x11823880u32, steps.as_slice()),
            (0x11825240, changes.as_slice()),
            (0x11810f00, gain.as_slice()),
        ] {
            for word in [0x58535901u32, address, bytes.len() as u32] {
                program.extend(word.to_le_bytes());
            }
            program.extend(bytes);
            while program.len() % 4 != 0 {
                program.push(0);
            }
        }
        program.extend(0x58535906u32.to_le_bytes());
        program.extend(0x11800000u32.to_le_bytes());
        let mut flash = vec![255; 0x100000];
        flash[..program.len()].copy_from_slice(&program);
        flash[DATA..DATA + data.len()].copy_from_slice(&data);
        std::boxed::Box::leak(flash.into_boxed_slice())
    }

    fn gain_code(bits: u32) -> [u8; 8] {
        let mut code = [0; 8];
        code[..4].copy_from_slice(&(0x28u32 | (3 << 23) | ((bits & 0xffff) << 7)).to_le_bytes());
        code[4..].copy_from_slice(&(0x68u32 | (3 << 23) | ((bits >> 16) << 7)).to_le_bytes());
        code
    }

    #[test]
    fn normalization_is_read_from_validated_immediates_without_float() {
        for (bits, expected) in [(0x3f800000, 65536), (0x3f000000, 32768), (0x3d000000, 2048)] {
            assert_eq!(gain_from_code(&gain_code(bits)), Ok(expected));
        }
        assert!(gain_from_code(&gain_code(0x7f800000)).is_err());
        assert!(gain_from_code(&gain_code(0xbf800000)).is_err());
        assert!(gain_from_code(&gain_code(0)).is_err());
        assert!(gain_from_code(&[0; 8]).is_err());
    }

    #[test]
    fn low_nibble_first_combined_rounding_and_phrase_reset() {
        let (data, steps, changes) = synthetic();
        let rom = Rom::new(&data, &steps, &changes).unwrap();
        let samples: std::vec::Vec<_> = rom.phrase(1, 0).unwrap().collect();
        assert_eq!(&samples[..4], &[1, 3, 2, 0]);
        assert_eq!(samples.len(), 16);
        assert_eq!(
            samples,
            rom.phrase(2, 1).unwrap().collect::<std::vec::Vec<_>>()
        );
        let mut decoder = Decoder {
            predictor: 32760,
            index: 88,
        };
        assert_eq!(decoder.sample(7, &rom), 32767);
        assert_eq!(decoder.index, 88);
        decoder.predictor = -32760;
        assert_eq!(decoder.sample(15, &rom), -32768);
        decoder.index = 0;
        decoder.sample(0, &rom);
        assert_eq!(decoder.index, 0);
    }

    #[test]
    fn pause_empty_and_invalid_resources_are_bounded() {
        let (mut data, steps, changes) = synthetic();
        assert!(Rom::new(&data[..32], &steps, &changes).is_err());
        data[4..8].fill(0);
        let rom = Rom::new(&data, &steps, &changes).unwrap();
        assert_eq!(rom.phrase(1, 0).unwrap().count(), 0);
        assert!(rom.phrase(0, 0).is_err());
        assert!(rom.phrase(190, 0).is_err());
        assert!(rom.phrase(1, 4).is_err());
        assert_eq!(rom.phrase(17, 3).unwrap().filter(|s| *s == 0).count(), 288);
        data[..4].copy_from_slice(&u32::MAX.to_le_bytes());
        assert!(Rom::new(&data, &steps, &changes).is_err());
        assert!(Rom::from_flash(&[]).is_err());
        assert!(Rom::from_flash(flash()).is_ok());
    }

    #[test]
    fn command_variant_busy_cancel_level_and_silent_clock() {
        let (mut data, steps, changes) = synthetic();
        // Give each variant of phrase 1 a distinguishable synthetic length.
        for bank in 0..4 {
            data[bank * 8 + 4..bank * 8 + 8].copy_from_slice(&(bank as u32).to_le_bytes());
        }
        let data = std::boxed::Box::leak(data.into_boxed_slice());
        let steps = std::boxed::Box::leak(steps.into_boxed_slice());
        let changes = std::boxed::Box::leak(std::boxed::Box::new(changes));
        let rom = Rom::new(data, steps, changes).unwrap();
        let mut player = Player::new();
        player.rom = Some(rom);
        for (bits, samples) in [(0, 0), (1, 4), (2, 12), (3, 12)] {
            player.command(0x48000100 | (bits << 22)); // level zero still runs
            let mut frames = 0;
            while player.busy() {
                assert_eq!(player.frame(12000, 96000), 0);
                frames += 1;
            }
            assert_eq!(frames, samples * 8);
        }
        player.command(0x484001ff);
        player.frame(12000, 96000);
        let remaining = player.remaining;
        player.command(0x48c00280);
        assert_eq!(
            player.remaining, remaining,
            "busy setup ignores a new phrase"
        );
        player.command(0x480000ff);
        assert!(!player.busy());
        assert!(player.available());
        player.command(0x480011ff);
        assert_eq!(player.remaining, 288);
        player.reset();
        let mut peaks = [0; 2];
        for (i, level) in [128u32, 255].into_iter().enumerate() {
            player.command(0x48c00100 | level);
            while player.busy() {
                peaks[i] = peaks[i].max(player.frame(12000, 96000).abs());
            }
        }
        assert!((peaks[0] * 255 - peaks[1] * 128).abs() <= 255);
    }

    #[cfg(feature = "snapshot")]
    #[test]
    fn snapshot_resumes_cursor_with_fresh_private_binding() {
        use hv_core::snapshot::State;
        let flash = flash();
        let mut player = Player::new();
        player.attach(flash).unwrap();
        player.command(0x480001ff);
        for _ in 0..37 {
            player.frame(NATIVE_HZ, 96000);
        }
        let mut bytes = [0; 256];
        let mut writer = bytes.as_mut_slice();
        player.save(&mut writer).unwrap();
        let count = 256 - writer.len();
        assert!(count < 128, "no ROM or phrase recording in device state");
        let expected: std::vec::Vec<_> = (0..64).map(|_| player.frame(NATIVE_HZ, 96000)).collect();
        let mut restored = Player::new();
        restored.attach(flash).unwrap();
        restored.load(&mut &bytes[..count]).unwrap();
        let actual: std::vec::Vec<_> = (0..64).map(|_| restored.frame(NATIVE_HZ, 96000)).collect();
        assert_eq!(actual, expected);
    }
}
