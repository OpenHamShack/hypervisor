//! Production BOT pipes, shared by the Pi and the QEMU USB storage harness.
use crate::{Bus, Clock, msc::Transport, usb, xhci::{Dma, Error, Xhci}};

/// A bulk transfer's longest wait: a stick may take a second or two to
/// wake its flash.
const BULK_US: u64 = 5_000_000;

/// The stick's endpoints, as the transport uses them.
#[derive(Clone, Copy)]
pub struct Ends {
    pub slot: u8,
    pub interface: u8,
    pub in_dci: u8,
    pub out_dci: u8,
    pub in_ep: u8,
    pub out_ep: u8,
}

/// Bulk-Only Transport's stages over the VL805 (vl805::msc).
pub struct Pipes<'a, 'b, B: Bus, D: Dma, C: Clock> {
    pub x: &'a mut Xhci<'b, B, D, C>,
    pub e: Ends,
}

impl<B: Bus, D: Dma, C: Clock> Transport for Pipes<'_, '_, B, D, C> {
    fn bulk_out(&mut self, d: &[u8]) -> Result<usize, Error> {
        self.x.bulk_out(self.e.slot, self.e.out_dci, d, BULK_US)
    }
    fn bulk_in(&mut self, b: &mut [u8]) -> Result<usize, Error> {
        self.x.bulk(self.e.slot, self.e.in_dci, b, BULK_US)
    }
    fn clear_halt(&mut self, input: bool) -> Result<(), Error> {
        let (ep, dci) = if input { (0x80 | self.e.in_ep, self.e.in_dci) } else { (self.e.out_ep, self.e.out_dci) };
        // CLEAR_FEATURE(ENDPOINT_HALT) to the endpoint, then our side.
        let r = self.x.control(self.e.slot, usb::Setup::new(0x02, usb::req::CLEAR_FEATURE, 0, ep as u16, 0), &mut []);
        if r == Err(Error::Stall) {
            let _ = self.x.recover_ep0(self.e.slot);
        }
        self.x.reset_endpoint(self.e.slot, dci)?;
        r.map(|_| ())
    }
    fn mass_storage_reset(&mut self) -> Result<(), Error> {
        let r = self.x.control(self.e.slot, usb::Setup::new(0x21, 0xFF, 0, self.e.interface as u16, 0), &mut []);
        if r == Err(Error::Stall) {
            let _ = self.x.recover_ep0(self.e.slot);
        }
        r.map(|_| ())
    }
    fn max_lun(&mut self) -> u8 {
        let mut b = [0u8; 1];
        match self.x.control(self.e.slot, usb::Setup::new(0xA1, 0xFE, 0, self.e.interface as u16, 1), &mut b) {
            Ok(1) => b[0],
            Err(Error::Stall) => {
                // A single-unit stick may stall it (3.2 allows that).
                let _ = self.x.recover_ep0(self.e.slot);
                0
            }
            _ => 0,
        }
    }
    fn delay_us(&mut self, us: u64) {
        self.x.delay_us(us);
    }
}
