//! Read-only, cooperative product/serial discovery. An advertised serial
//! which cannot be read is an error, never an excuse to use a port key.
use crate::{
    Bus, Clock,
    usb::{DeviceDescriptor, Setup},
    xhci::{Dma, Error, Xhci},
};

pub struct Reader {
    indices: [u8; 3],
    stage: usize,
    busy: bool,
    language: u16,
    pub name: [u8; 126],
    pub name_len: usize,
    pub serial: [u8; 252],
    pub serial_len: usize,
}
impl Reader {
    pub const fn new(d: DeviceDescriptor) -> Self {
        Self {
            indices: [0, d.product_string, d.serial_string],
            stage: 0,
            busy: false,
            language: 0,
            name: [0; 126],
            name_len: 0,
            serial: [0; 252],
            serial_len: 0,
        }
    }
    pub fn step<B: Bus, D: Dma, C: Clock>(
        &mut self,
        x: &mut Xhci<B, D, C>,
        slot: u8,
    ) -> Option<Result<(), Error>> {
        if self.indices[1..] == [0, 0] {
            self.stage = 3;
        }
        if self.stage == 3 {
            return Some(Ok(()));
        }
        if self.busy {
            let mut bytes = [0; 255];
            let result = x.control_poll(slot, &mut bytes)?;
            self.busy = false;
            let n = match result {
                Ok(n) => n,
                Err(e) => return Some(Err(e)),
            };
            if n < 2 || bytes[1] != 3 || bytes[0] as usize != n || n % 2 != 0 {
                return Some(Err(Error::Unsupported("USB identity string")));
            }
            match self.stage {
                0 if n >= 4 => self.language = u16::from_le_bytes([bytes[2], bytes[3]]),
                1 => {
                    self.name_len = (n - 2) / 2;
                    for (out, pair) in self.name.iter_mut().zip(bytes[2..n].chunks_exact(2)) {
                        *out = if pair[1] == 0 && (32..=126).contains(&pair[0]) {
                            pair[0]
                        } else {
                            b'?'
                        };
                    }
                }
                2 if n > 2 => {
                    self.serial_len = n - 2;
                    self.serial[..n - 2].copy_from_slice(&bytes[2..n]);
                }
                _ => return Some(Err(Error::Unsupported("empty USB identity string"))),
            }
            self.stage += 1;
        }
        while self.stage < 3 && self.stage != 0 && self.indices[self.stage] == 0 {
            self.stage += 1;
        }
        if self.stage == 3 {
            return Some(Ok(()));
        }
        let request = Setup::new(
            0x80,
            6,
            0x300 | self.indices[self.stage] as u16,
            if self.stage == 0 { 0 } else { self.language },
            255,
        );
        match x.control_start(slot, request, &[0; 255]) {
            Ok(()) => {
                self.busy = true;
                None
            }
            Err(e) => Some(Err(e)),
        }
    }
}
