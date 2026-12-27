//! Pi 4B USB-C device worker, polled by the existing core-3 loop.
//! No radio bytes or model identity are inferred from private firmware.
#[cfg(target_arch = "aarch64")]
use usbgadget::descriptors::Identity;
pub static BRIDGE: usbgadget::Bridge = usbgadget::Bridge::new();

/// Identity is deliberately mandatory. CP210x identities cannot be reused
/// for CDC ACM without selecting an incompatible host driver.
#[cfg(target_arch = "aarch64")]
fn identity() -> Option<Identity> {
    fn hex(s: &str) -> Option<u16> {
        u16::from_str_radix(s.trim_start_matches("0x"), 16).ok()
    }
    let id = Identity {
        vid: hex(option_env!("IHV_USB_VID")?)?,
        pid: hex(option_env!("IHV_USB_PID")?)?,
        manufacturer: option_env!("IHV_USB_MANUFACTURER")?,
        product: option_env!("IHV_USB_PRODUCT")?,
        serial: option_env!("IHV_USB_SERIAL")?,
    };
    id.valid().then_some(id)
}
#[cfg(target_arch = "aarch64")]
pub struct Worker(Option<usbgadget::Device<'static, usbgadget::dwc2::Dwc2<usbgadget::dwc2::Mmio>>>);
#[cfg(target_arch = "aarch64")]
impl Worker {
    pub fn start() -> Self {
        let Some(id) = identity() else {
            bcm2711::uart::print_line(format_args!(
                "USB-C: disconnected; supply verified IHV_USB_* identity (notes/usb-gadget.md)"
            ));
            return Self(None);
        };
        // Firmware board revision tag, bits 4..11 = model; only 4B (0x11)
        // has the USB-C data connection. Pi 400 (0x13) is power only.
        let model = bcm2711::mbox::call(0x0001_0002, [0, 0, 0]).map(|v| (v[0] >> 4) & 0xff);
        if model != Some(0x11) {
            bcm2711::uart::print_line(format_args!(
                "USB-C: requires a Pi 4B, board model {model:?}"
            ));
            return Self(None);
        }
        if bcm2711::mbox::call(0x0002_8001, [3, 3, 0]).is_none() {
            bcm2711::uart::print_line(format_args!("USB-C: controller power request failed"));
            return Self(None);
        }
        let mmio = unsafe { usbgadget::dwc2::Mmio::new(usbgadget::dwc2::PI4_BASE) };
        let profile = if cfg!(feature = "usb-gadget-9700") {
            usbgadget::descriptors::Profile::Ic9700
        } else if cfg!(feature = "usb-gadget-7300") {
            usbgadget::descriptors::Profile::Ic7300
        } else { usbgadget::descriptors::Profile::Ic7610 };
        let mut ctl = usbgadget::dwc2::Dwc2::with_profile(mmio, profile);
        if let Err(e) = ctl.init().and_then(|()| ctl.connect()) {
            bcm2711::uart::print_line(format_args!("USB-C: {e}"));
            return Self(None);
        }
        let civ_address = if cfg!(feature = "usb-gadget-9700") {
            0xa2
        } else if cfg!(feature = "usb-gadget-7300") {
            0x94
        } else {
            0x98
        };
        match usbgadget::Device::new(ctl, &BRIDGE, id, civ_address) {
            Ok(device) => Self(Some(device)),
            Err(_) => unreachable!("identity was validated before connect"),
        }
    }
    pub fn poll(&mut self) {
        if let Some(d) = self.0.as_mut() {
            d.poll();
        }
    }
}
