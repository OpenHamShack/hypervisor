//! Address and DHCP lifecycle for the radio interface, usable with a test NIC.
use crate::{radio_dhcp::Server, wifi_radio::Controller};
use hv_core::wifi_radio::{Action, Address};
use smoltcp::{
    iface::{Interface, SocketHandle, SocketSet},
    socket::{Socket, dhcpv4},
    wire::{IpCidr, Ipv4Address},
};

pub struct Network {
    epoch: u32,
    dhcp: Option<SocketHandle>,
    dhcp_owned: bool,
    address: Option<Address>,
    pub server: Server,
    pub error: Option<&'static str>,
    changed: bool,
}
impl Network {
    pub fn new(dhcp: SocketHandle, server: Server) -> Self {
        Self {
            epoch: 0,
            dhcp: Some(dhcp),
            dhcp_owned: false,
            address: None,
            server,
            error: None,
            changed: false,
        }
    }
    pub fn address(&self) -> Option<Address> {
        self.address
    }
    /// Return both DHCP slots before the debug manager reclaims the medium.
    pub fn release(self, sockets: &mut SocketSet<'_>) {
        if let Some(h) = self.dhcp { sockets.remove(h); }
        sockets.remove(self.server.handle);
    }
    pub fn prepare(
        &mut self,
        iface: &mut Interface,
        sockets: &mut SocketSet<'_>,
        c: &Controller,
        linked: bool,
    ) {
        if self.epoch != c.request.epoch {
            self.epoch = c.request.epoch;
            self.address = None;
            self.dhcp_owned = false;
            iface.update_ip_addrs(|a| a.clear());
            iface.routes_mut().remove_default_ipv4_route();
            for (_, socket) in sockets.iter_mut() {
                if let Socket::Tcp(s) = socket {
                    s.abort();
                }
            }
            if let Some(h) = self.dhcp.take() {
                sockets.remove(h);
            }
            if c.dhcp() {
                self.dhcp = Some(sockets.add(dhcpv4::Socket::new()));
            }
        }
        if let Err(e) = self.server.configure(sockets, c.ap_config()) {
            self.error = Some(e);
        }
        if let Some(a) = c.address() {
            if self.address != Some(a) {
                self.install(iface, Some(a));
            }
        } else if !linked && !matches!(c.request.action, Action::Fallback) {
            if self.dhcp_owned {
                self.dhcp_owned = false;
                if let Some(h) = self.dhcp.take() {
                    sockets.remove(h);
                    self.dhcp = Some(sockets.add(dhcpv4::Socket::new()));
                }
            }
            self.install(iface, None);
        }
    }
    pub fn linked(&mut self, sockets: &mut SocketSet<'_>) {
        if !self.dhcp_owned {
            if let Some(h) = self.dhcp {
                sockets.get_mut::<dhcpv4::Socket>(h).reset();
            }
        }
    }
    pub fn finish(
        &mut self,
        iface: &mut Interface,
        sockets: &mut SocketSet<'_>,
        c: &mut Controller,
        now_s: u64,
    ) -> bool {
        if let Some(h) = self.dhcp {
            match sockets.get_mut::<dhcpv4::Socket>(h).poll() {
                Some(dhcpv4::Event::Configured(config)) => {
                    self.dhcp_owned = true;
                    self.install(
                        iface,
                        Some(Address {
                            ip: config.address.address().octets(),
                            mask: (u32::MAX << (32 - config.address.prefix_len())).to_be_bytes(),
                            gateway: config.router.map_or([0; 4], |r| r.octets()),
                            dns: config.dns_servers.first().map_or([0; 4], |r| r.octets()),
                        }),
                    );
                }
                Some(dhcpv4::Event::Deconfigured) if self.dhcp_owned => {
                    self.dhcp_owned = false;
                    self.install(iface, None);
                }
                _ => {}
            }
        }
        self.server.step(sockets, now_s);
        if c.request.action != Action::Fallback {
            c.acquired(self.address);
        }
        core::mem::take(&mut self.changed)
    }
    fn install(&mut self, iface: &mut Interface, address: Option<Address>) {
        self.changed |= self.address != address;
        self.address = address;
        iface.update_ip_addrs(|a| {
            a.clear();
            if let Some(ip) = address {
                if let Some(prefix) = ip.prefix() {
                    let _ = a.push(IpCidr::new(Ipv4Address::from(ip.ip).into(), prefix));
                }
            }
        });
        iface.routes_mut().remove_default_ipv4_route();
        if let Some(a) = address {
            if a.gateway != [0; 4] && a.gateway != a.ip {
                let _ = iface
                    .routes_mut()
                    .add_default_ipv4_route(Ipv4Address::from(a.gateway));
            }
        }
    }
    pub fn kept(&mut self, iface: &mut Interface, address: Address) {
        self.install(iface, Some(address));
    }
}
