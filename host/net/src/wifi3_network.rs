//! Core-3 binding of the host-tested radio address/DHCP lifecycle.
use super::*;
use crate::{radio_dhcp::Server, radio_network::Network};
use hv_core::wifi_radio::{Action, Address};
use smoltcp::socket::udp;
static mut RX: [u8; 1200] = [0; 1200];
static mut TX: [u8; 1200] = [0; 1200];
static mut RM: [udp::PacketMetadata; 4] = [udp::PacketMetadata::EMPTY; 4];
static mut TM: [udp::PacketMetadata; 4] = [udp::PacketMetadata::EMPTY; 4];
pub(super) fn new(set: &mut SocketSet<'_>, dhcp: smoltcp::iface::SocketHandle) -> Network {
    let server = unsafe {
        Server::new(
            set,
            &mut *(&raw mut RX),
            &mut *(&raw mut TX),
            &mut *(&raw mut RM),
            &mut *(&raw mut TM),
        )
    };
    Network::new(dhcp, server)
}
pub(super) fn step(
    w: &mut wifi3::Wifi,
    iface: &mut Option<Interface>,
    set: &mut SocketSet<'_>,
    network: &mut Network,
    rx: &mut [u8; 2048],
    serial: u64,
    now: u64,
    linked: &mut bool,
    kept: &mut Option<([u8; 4], u8, [u8; 4])>,
    router: &mut [u8; 4],
    guest: &mut crate::guest_stack::Stack,
) {
    w.radio_scan();
    if iface.is_none() {
        if let Some(mac) = w.mac {
            let mut config = Config::new(HardwareAddress::Ethernet(EthernetAddress(mac)));
            config.random_seed = serial ^ micros() ^ 0x5749_4649;
            let mut nic = wifi3::WNic { w: &mut *w, rx };
            let mut i = Interface::new(config, &mut nic, Instant::from_micros(now as i64));
            if w.radio.request.action == Action::Fallback {
                if let Some((ip, prefix, gateway)) = kept.take() {
                    network.kept(
                        &mut i,
                        Address {
                            ip,
                            mask: (u32::MAX << (32 - prefix)).to_be_bytes(),
                            gateway,
                            dns: gateway,
                        },
                    );
                }
            } else {
                *kept = None;
            }
            *iface = Some(i);
        }
    }
    let up = w.linked();
    if let Some(i) = iface.as_mut() {
        network.prepare(i, set, &w.radio, up);
        if up && !*linked {
            network.linked(set);
        }
        let mut nic = wifi3::WNic { w: &mut *w, rx };
        i.poll(Instant::from_micros(now as i64), &mut nic, set);
        let changed = network.finish(i, set, &mut w.radio, now / 1_000_000);
        let address = network.address();
        crate::wifi::ADDRESS.store(
            address.map_or(0, |a| u32::from_be_bytes(a.ip)),
            Ordering::Relaxed,
        );
        *router = address.map_or([0; 4], |a| a.gateway);
        if changed {
            if let Some(a) = address {
                print_line(format_args!(
                    "wifi-radio: address {}.{}.{}.{}/{}",
                    a.ip[0],
                    a.ip[1],
                    a.ip[2],
                    a.ip[3],
                    a.prefix().unwrap_or(0)
                ));
            } else {
                print_line(format_args!("wifi-radio: address cleared"));
            }
            guest.dns_servers(
                set,
                1,
                address.into_iter().map(|a| Ipv4Address::from(a.dns)),
            );
        }
        if let Some(e) = network.error.take() {
            print_line(format_args!("{e}"));
        }
        // Radio addresses must never become the staged debug address kept
        // by the next picker/image, including a reboot from AP mode.
        let note = if w.radio.request.action == Action::Fallback {
            address
                .map(|a| ctl::wifi_note(a.ip, a.prefix().unwrap_or(24), a.gateway))
                .unwrap_or([0; 24])
        } else {
            [0; 24]
        };
        unsafe {
            core::ptr::copy_nonoverlapping(note.as_ptr(), ctl::WIFI_NOTE as *mut u8, note.len());
        }
    }
    *linked = up;
}
