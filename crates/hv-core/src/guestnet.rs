//! IC-705-only extensions to udpframe. The same bounded frame transport
//! carries streams and DNS, without changing its UDP wire format.
//!
//! TCP frames identify a socket by a generation token in `port`, never a
//! local port. LISTEN's peer_port is the requested local port; ACCEPT's
//! is the new stream token. Results carry a signed status in peer_port.
//! READY and DATA carry READABLE/WRITABLE there. Only DATA consumes bytes:
//! the host reads at most what a pending READ asked for. Back pressure
//! therefore cannot turn a full guest queue into a truncated TCP stream.
pub const LISTEN: u8 = 16;
pub const LISTENED: u8 = 17;
pub const ACCEPT: u8 = 18;
pub const ACCEPTED: u8 = 19;
pub const READ: u8 = 20;
pub const DATA: u8 = 21;
pub const WRITE: u8 = 22;
pub const CLOSE: u8 = 23;
pub const READY: u8 = 24;
pub const ERROR: u8 = 25;
pub const DNS: u8 = 32;
pub const DNS_RESULT: u8 = 33;
pub const DNS_CANCEL: u8 = 34;
/// Host -> NWP: IPv4 address, mask, gateway and DNS, four network-order
/// octets each. An all-zero address means no usable radio interface.
pub const CONFIG: u8 = 35;
pub const READABLE: u16 = 1;
pub const WRITABLE: u16 = 2;

/// These services belong to hv, never to the emulated network processor.
pub fn reserved(port: u16) -> bool { (7300..=7308).contains(&port) }
