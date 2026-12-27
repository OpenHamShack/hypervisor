//! The integrated services use the same policy before polling real socket sets.
use bcm2710_net::roles::{Layout, Policy, Role};
use smoltcp::{iface::{SocketSet, SocketStorage}, socket::tcp};

#[test]
fn radio_media_reject_every_debug_listener_including_speaker_audio() {
    for (policy, expected) in [
        (Policy { layout: Layout::Single, radio_present: true, radio_wifi: false }, [Role::Both, Role::Both, Role::Off]),
        (Policy { layout: Layout::Split, radio_present: true, radio_wifi: false }, [Role::Debug, Role::Debug, Role::Radio]),
        (Policy { layout: Layout::Split, radio_present: false, radio_wifi: false }, [Role::Both, Role::Both, Role::Off]),
        (Policy { layout: Layout::Split, radio_present: true, radio_wifi: true }, [Role::Debug, Role::Radio, Role::Off]),
        (Policy { layout: Layout::Single, radio_present: false, radio_wifi: true }, [Role::Debug, Role::Radio, Role::Off]),
    ] {
        for (interface, role) in expected.into_iter().enumerate() {
            assert_eq!(policy.role(interface), role);
            for port in 7300..=7308 {
                assert!(hv_core::guestnet::reserved(port));
                let mut rx = [0; 64]; let mut tx = [0; 64];
                let mut socket = tcp::Socket::new(tcp::SocketBuffer::new(&mut rx[..]), tcp::SocketBuffer::new(&mut tx[..]));
                socket.listen(port).unwrap();
                let mut storage = [SocketStorage::EMPTY];
                let mut sockets = SocketSet::new(&mut storage[..]);
                let handle = sockets.add(socket);
                policy.gate_debug(&mut sockets, interface);
                assert_eq!(sockets.get::<tcp::Socket>(handle).is_listening(), role.debug(), "interface={interface} port={port}");
            }
        }
        assert_eq!(policy.radio_interface(), if policy.radio_wifi { 1 } else if policy.layout == Layout::Split && policy.radio_present { 2 } else { 0 });
    }
    assert!(!hv_core::guestnet::reserved(50001));
}
