use super::*;
static mut HUBS: [Option<Hub>; xhci::SLOTS] = [None; xhci::SLOTS];
pub(super) fn remember(walk: &tree::Walk) {
    unsafe {
        *(&raw mut HUBS) = walk.hubs;
    }
}
fn hubs() -> &'static mut [Option<Hub>; xhci::SLOTS] {
    unsafe { &mut *(&raw mut HUBS) }
}
fn remove(
    x: &mut X,
    parent: u8,
    port: Option<u8>,
    stream: &mut Option<Stream>,
    stick: &mut Option<Stick>,
) {
    for i in 0..xhci::SLOTS {
        if let Some(h) = hubs()[i] {
            if h.parent_slot == Some(parent) && port.is_none_or(|p| h.hub_port == Some(p)) {
                remove(x, h.slot, None, stream, stick);
                let _ = x.disable_slot(h.slot);
                hubs()[i] = None;
            }
        }
    }
    let matches =
        |d: Addressed| d.parent_slot == Some(parent) && port.is_none_or(|p| d.hub_port == Some(p));
    if crate::usbeth3::location().is_some_and(matches) {
        crate::usbeth3::gone(x);
    }
    if stream.as_ref().is_some_and(|s| matches(s.dev)) {
        let s = stream.take().unwrap();
        let _ = x.disable_slot(s.dev.slot);
        detach(s, "unplugged");
    }
    if stick.as_ref().is_some_and(|s| matches(s.dev)) {
        let s = stick.take().unwrap();
        let _ = x.disable_slot(s.dev.slot);
        s.gone("unplugged");
    }
}
fn take_or_hub(x: &mut X, d: Addressed, stream: &mut Option<Stream>, stick: &mut Option<Stick>) {
    if d.descriptor.is_hub() {
        match tree::hub_start(x, &mut Log::new(), &d) {
            Ok(h) => {
                if let Some(free) = hubs().iter_mut().find(|h| h.is_none()) {
                    *free = Some(h);
                    for port in 1..=h.ports {
                        if let Ok(Some(child)) = tree::hub_port_device(x, &mut Log::new(), &h, port)
                        {
                            take_or_hub(x, child, stream, stick);
                        }
                    }
                }
            }
            Err(_) => {
                let _ = x.disable_slot(d.slot);
            }
        }
    } else if worth_a_look(&d.descriptor) {
        take(x, d, stream, stick);
    } else {
        let _ = x.disable_slot(d.slot);
    }
}
pub(super) fn watch(x: &mut X, stream: &mut Option<Stream>, stick: &mut Option<Stick>) {
    for i in 0..xhci::SLOTS {
        let Some(h) = hubs()[i] else {
            continue;
        };
        for port in 1..=h.ports {
            let Ok(st) = tree::hub_port_status(x, &h, port) else {
                break;
            };
            let changed = st.change & usb::hub::CHANGE_CONNECTION != 0;
            if changed || !st.connected() {
                remove(x, h.slot, Some(port), stream, stick);
            }
            if !changed {
                continue;
            }
            if !st.connected() {
                let _ = tree::hub_port_seen(x, &h, port);
                continue;
            }
            if let Ok(Some(d)) = tree::hub_port_device(x, &mut Log::new(), &h, port) {
                take_or_hub(x, d, stream, stick);
            }
        }
    }
    for port in 1..=x.info().max_ports {
        let sc = x.port_status(port);
        let changed = sc & xhci::reg::PORT_CONNECT_CHANGE != 0;
        let connected = sc & xhci::reg::PORT_CONNECTED != 0;
        if changed || !connected {
            for i in 0..xhci::SLOTS {
                if let Some(h) = hubs()[i] {
                    if h.parent_slot.is_none() && h.root_port == port {
                        remove(x, h.slot, None, stream, stick);
                        let _ = x.disable_slot(h.slot);
                        hubs()[i] = None;
                    }
                }
            }
            if crate::usbeth3::location()
                .is_some_and(|d| d.parent_slot.is_none() && d.root_port == port)
            {
                crate::usbeth3::gone(x);
            }
            if stream
                .as_ref()
                .is_some_and(|s| s.dev.parent_slot.is_none() && s.dev.root_port == port)
            {
                let s = stream.take().unwrap();
                let _ = x.disable_slot(s.dev.slot);
                detach(s, "unplugged");
            }
            if stick
                .as_ref()
                .is_some_and(|s| s.dev.parent_slot.is_none() && s.dev.root_port == port)
            {
                let s = stick.take().unwrap();
                let _ = x.disable_slot(s.dev.slot);
                s.gone("unplugged");
            }
        }
        if !changed {
            continue;
        }
        x.port_ack(port);
        if !connected {
            continue;
        }
        let Ok(speed) = x.port_reset(port) else {
            continue;
        };
        x.delay_us(tree::RESET_RECOVERY_US);
        if let Ok(d) = tree::address(x, &mut Log::new(), speed, port, None) {
            take_or_hub(x, d, stream, stick);
        }
    }
}
