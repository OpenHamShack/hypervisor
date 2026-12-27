//! Core 3 only. Dedicated class key sources never acquire an OUT endpoint.
use crate::{key_input as shared, usb3::X};
use core::sync::atomic::Ordering::*;
use vl805::{
    key_input::{Input, Kind},
    tree::Addressed,
};
static mut INPUT: Option<Input> = None;
static mut POLICY: Option<cardstore::settings::CwInput> = None;
static mut STATE: [bool; 2] = [false; 2];

pub(crate) fn claim(x: &mut X, d: Addressed) -> bool {
    if !matches!(d.descriptor.class, 0 | 2 | 3 | 0xef) {
        return false;
    }
    let Ok(Some(interface)) = Input::inspect(x, d) else {
        return false;
    };
    let policy = crate::settings::snapshot().cw_input;
    if !policy.enabled
        || policy.vendor != 0
            && (policy.vendor, policy.product) != (d.descriptor.vendor, d.descriptor.product)
    {
        return false;
    }
    unsafe {
        if (&*(&raw const INPUT)).is_some() {
            return false;
        }
        match Input::attach_interface(x, d, interface) {
            Ok(input) => {
                let info = d.descriptor.vendor as u64
                    | ((d.descriptor.product as u64) << 16)
                    | ((d.slot as u64) << 32)
                    | ((interface.kind as u64) << 40)
                    | ((interface.interval as u64) << 48);
                for seen in &shared::DETECTED {
                    if seen.load(Acquire) == 0 {
                        seen.store(info, Release);
                        break;
                    }
                }
                INPUT = Some(input);
                POLICY = Some(policy);
                STATE = [false; 2];
                bcm2711::uart::print_line(format_args!(
                    "usb-key: {:04x}:{:04x} {:?} IN only, interval={} (latency unmeasured)",
                    d.descriptor.vendor, d.descriptor.product, interface.kind, interface.interval
                ));
                true
            }
            Err(e) => {
                bcm2711::uart::print_line(format_args!("usb-key: {}", e.describe()));
                false
            }
        }
    }
}
pub(crate) fn gone(slot: u8) {
    for d in &shared::DETECTED {
        if (d.load(Acquire) >> 32) as u8 == slot {
            d.store(0, Release);
        }
    }
    unsafe {
        if (&*(&raw const INPUT))
            .as_ref()
            .is_some_and(|i| i.device.slot == slot)
        {
            INPUT = None;
            STATE = [false; 2];
            shared::publish(bcm2711::micros(), [false; 2]);
        }
    }
}
pub(crate) fn step(x: &mut X, now: u64) {
    shared::HEARTBEAT.store(now, Release);
    let policy = crate::settings::snapshot().cw_input;
    unsafe {
        if POLICY != Some(policy) {
            POLICY = Some(policy);
            STATE = [false; 2];
            shared::reset();
        }
        let Some(input) = (&mut *(&raw mut INPUT)).as_mut() else {
            return;
        };
        let selected = policy.enabled
            && (policy.vendor == 0
                || (policy.vendor, policy.product)
                    == (
                        input.device.descriptor.vendor,
                        input.device.descriptor.product,
                    ));
        let mut report = [0; 64];
        match input.poll(x, &mut report) {
            Some(Ok(n)) => {
                let decoded = match input.interface.kind {
                    Kind::Keyboard => {
                        vl805::key_input::keyboard(&report[..n], policy.keys[0], policy.keys[1])
                    }
                    Kind::Serial => vl805::key_input::serial(
                        &report[..n],
                        input.interface.number,
                        policy.serial[0],
                        policy.serial[1],
                    ),
                };
                // Malformed/rollover packets fail released.
                STATE = if selected {
                    decoded.unwrap_or([false; 2])
                } else {
                    [false; 2]
                };
                shared::publish(bcm2711::micros(), STATE);
            }
            Some(Err(_)) => {
                let slot = input.device.slot;
                gone(slot);
                crate::usb_audio3::release(slot);
            }
            None => {
                if !selected {
                    STATE = [false; 2];
                    shared::publish(now, STATE);
                }
            }
        }
    }
}
