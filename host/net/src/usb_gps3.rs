//! USB GPS lifecycle, core 3 only. Only checksum-valid supported NMEA
//! reaches either radio. Hot-unplug drops the entire receiver state.
use crate::{gps, usb3::X};
use bcm2711::uart::print_line;
use vl805::{
    cdc_acm::{self, Serial},
    tree::Addressed,
};
static mut SERIAL: Option<Serial> = None;
static mut PARSER: gps::Parser = gps::Parser::new();
static mut DIRTY: bool = false;

pub(crate) fn claim(x: &mut X, d: Addressed) -> bool {
    if !cdc_acm::candidate(&d.descriptor) {
        return false;
    }
    if unsafe { (&*(&raw const SERIAL)).is_some() } {
        return false;
    }
    match Serial::attach(x, d, 9600) {
        Ok(Some(s)) => {
            print_line(format_args!(
                "usb-gps: {} {:04x}:{:04x}, CDC-ACM 9600 8N1",
                if d.descriptor.vendor == 0x1546 {
                    "u-blox USB GPS"
                } else {
                    "USB serial GPS"
                },
                d.descriptor.vendor,
                d.descriptor.product
            ));
            unsafe {
                SERIAL = Some(s);
                (&mut *(&raw mut PARSER)).connect();
                gps::NMEA.connected();
                DIRTY = true;
            }
            true
        }
        Ok(None) => false,
        Err(e) => {
            print_line(format_args!("usb-gps: setup failed ({})", e.describe()));
            false
        }
    }
}
pub(crate) fn gone(slot: u8) {
    unsafe {
        let serial = &mut *(&raw mut SERIAL);
        if serial.as_ref().is_some_and(|s| s.device.slot == slot) {
            *serial = None;
            (&mut *(&raw mut PARSER)).disconnect();
            gps::NMEA.disconnected();
            DIRTY = true;
            print_line(format_args!("usb-gps: unplugged"));
        }
    }
}
pub(crate) fn step(x: &mut X, now: u64) {
    unsafe {
        let (serial, p, dirty) = (
            &mut *(&raw mut SERIAL),
            &mut *(&raw mut PARSER),
            &mut *(&raw mut DIRTY),
        );
        if let Some(s) = serial {
            let mut buf = [0; 1024];
            match s.poll(x, &mut buf) {
                Some(Ok(n)) => {
                    for b in &buf[..n] {
                        if p.byte(now, *b) {
                            *dirty = true;
                            gps::raw(p.last.bytes());
                        }
                    }
                }
                Some(Err(e)) => {
                    print_line(format_args!("usb-gps: receive stopped ({})", e.describe()));
                    let slot = s.device.slot;
                    *serial = None;
                    p.disconnect();
                    gps::NMEA.disconnected();
                    *dirty = true;
                    release(x, slot);
                }
                None => {}
            }
        }
        *dirty |= p.expire(now);
        if *dirty && gps::LIVE.publish(p.state) {
            *dirty = false;
        }
        gps::time_step(now, &p.state);
    }
}
pub(crate) fn release(x: &mut X, slot: u8) {
    #[cfg(feature = "usb-audio")]
    {
        let _ = x;
        crate::usb_audio3::release(slot);
    }
    #[cfg(not(feature = "usb-audio"))]
    {
        let _ = x;
        unsafe {
            (&mut *(&raw mut DISCOVERY)).release(slot);
        }
    }
}
#[cfg(not(feature = "usb-audio"))]
static mut DISCOVERY: vl805::audio_tree::Discovery = vl805::audio_tree::Discovery::new();
#[cfg(not(feature = "usb-audio"))]
pub(crate) fn discover(x: &mut X) -> Option<vl805::audio_tree::Event> {
    unsafe { (&mut *(&raw mut DISCOVERY)).step(x) }
}
