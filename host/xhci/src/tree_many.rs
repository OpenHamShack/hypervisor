//! Breadth-first walk: every hub port, bounded by the controller's slots.
use super::*;
pub(super) fn walk<B: Bus, D: xhci::Dma, C: Clock, W: Write>(
    x: &mut Xhci<B, D, C>,
    log: &mut W,
    want: &impl Fn(&DeviceDescriptor) -> bool,
) -> Result<Walk, Error> {
    let mut out = Walk::default();
    for port in 1..=x.info().max_ports {
        x.port_power(port);
    }
    for port in 1..=x.info().max_ports {
        if x.port_status(port) & xhci::reg::PORT_CONNECTED == 0 {
            continue;
        }
        let Ok(speed) = x.port_reset(port) else {
            continue;
        };
        x.delay_us(RESET_RECOVERY_US);
        if let Ok(d) = address(x, log, speed, port, None) {
            keep(x, log, want, &mut out, d)?;
        }
    }
    for index in 0..xhci::SLOTS {
        let Some(h) = out.hubs[index] else {
            continue;
        };
        for port in 1..=h.ports {
            if let Ok(Some(d)) = hub_port_device(x, log, &h, port) {
                keep(x, log, want, &mut out, d)?;
            }
        }
    }
    Ok(out)
}
fn keep<B: Bus, D: xhci::Dma, C: Clock, W: Write>(
    x: &mut Xhci<B, D, C>,
    log: &mut W,
    want: &impl Fn(&DeviceDescriptor) -> bool,
    out: &mut Walk,
    d: Addressed,
) -> Result<(), Error> {
    if d.descriptor.is_hub() {
        match hub_start(x, log, &d) {
            Ok(h) => {
                if out.hub.is_none() {
                    out.hub = Some(h);
                }
                if let Some(free) = out.hubs.iter_mut().find(|h| h.is_none()) {
                    *free = Some(h);
                }
            }
            Err(_) => {
                let _ = x.disable_slot(d.slot);
            }
        }
    } else if !(want(&d.descriptor) && out.keep(d)) {
        let _ = x.disable_slot(d.slot);
    }
    Ok(())
}
