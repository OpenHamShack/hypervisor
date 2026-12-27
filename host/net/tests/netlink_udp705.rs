//! Exercise hv's actual IC-705 timer bridge with a UART sink that would
//! fail the test if service tried to format or print a diagnostic.
use bcm2710_net::guest_udp::{self as g, SendError, Udp};
use hv_core::{mmio::Ctx, udpframe::{self, Header}};
use std::sync::{Mutex, atomic::{AtomicBool, Ordering}};
use bcm2710_net::links::ADDRESS;

static REPORTING: AtomicBool = AtomicBool::new(false);
static OUTPUT: Mutex<String> = Mutex::new(String::new());

fn debug_sink(args: std::fmt::Arguments) {
    assert!(REPORTING.load(Ordering::Relaxed), "blocking debug sink reached during service");
    use std::fmt::Write;
    writeln!(OUTPUT.lock().unwrap(), "{args}").unwrap();
}

mod uart {
    pub fn print_line(args: std::fmt::Arguments) { super::debug_sink(args); }
}

macro_rules! println {
    ($($arg:tt)*) => { uart::print_line(format_args!($($arg)*)) };
}

struct GuestRam;

// Only the Board boundary is mocked. The bridge below and the network
// core's Ports are production code, including the real SPSC rings.
mod radio {
    pub mod board {
        use super::super::*;
        use std::collections::VecDeque;

        #[derive(Default)]
        pub struct Stats {
            pub sends_dropped: u32,
            pub received_dropped: u32,
        }
        #[derive(Default)]
        pub struct Net { pub overflowed: u32 }
        #[derive(Default)]
        pub struct Wlan { pub stats: Stats, pub net: Net }
        // This bridge test supplies no radio settings; its mocked module
        // retains the staged-address behaviour with either feature set.
        #[cfg(feature = "wifi-radio")]
        impl Wlan {
            pub fn radio_service(&mut self, _: u64, _: &hv_core::wifi_radio::Link) {}
            pub fn radio_request(&self) -> hv_core::wifi_radio::Request { hv_core::wifi_radio::Request::NONE }
        }
        #[derive(Default)]
        pub struct Parts { pub wlan: Wlan }
        #[derive(Default)]
        pub struct Board {
            pub parts: Parts,
            pub outgoing: VecDeque<Vec<u8>>,
            pub incoming: Vec<Vec<u8>>,
        }
        impl Board {
            pub fn udp_take(&mut self, out: &mut [u8]) -> usize {
                let Some(f) = self.outgoing.pop_front() else { return 0 };
                out[..f.len()].copy_from_slice(&f);
                f.len()
            }
            pub fn udp_feed(&mut self, _: &Ctx, _: &mut GuestRam, frame: &[u8]) {
                self.incoming.push(frame.to_vec());
            }
        }
    }
}

#[path = "../../../hv/src/netlink_udp705.rs"]
mod bridge;

struct RefusingSocket { attempts: usize }
impl bcm2710_net::guest_tcp::Tcp for RefusingSocket {}
impl bcm2710_net::guest_dns::Dns for RefusingSocket {}
impl Udp for RefusingSocket {
    fn has(&self, i: usize) -> bool { i == 0 }
    fn bind(&mut self, _: usize, _: usize, _: u16) -> bool { true }
    fn close(&mut self, _: usize, _: usize) {}
    fn send(&mut self, _: usize, _: usize, _: [u8; 4], _: u16, _: &[u8]) -> Result<(), SendError> {
        self.attempts += 1;
        Err(SendError::Invalid)
    }
    fn recv(&mut self, _: usize, _: usize, _: &mut [u8]) -> Option<(usize, [u8; 4], u16)> { None }
}

fn frame(kind: u8, data: &[u8]) -> Vec<u8> {
    let mut f = vec![0; udpframe::MAX];
    let h = Header { kind, len: 0, port: 50001, peer: [192, 168, 1, 208], peer_port: 50123 };
    let n = udpframe::put(&mut f, h, data);
    f.truncate(n);
    f
}

#[test]
fn dropped_send_never_calls_the_debug_sink_and_is_reported_after_the_run() {
    let mut board = radio::board::Board::default();
    let mut link = bridge::Udp705::new();
    let mut mem = GuestRam;
    let mut ports = g::Ports::new();
    let mut socket = RefusingSocket { attempts: 0 };
    ADDRESS.store(u32::from_be_bytes([192, 168, 1, 144]), Ordering::Relaxed);
    #[cfg(feature = "usb-eth")]
    bcm2710_net::roles::RADIO_ADDR.store(u32::from_be_bytes([192, 168, 1, 144]), Ordering::Relaxed);
    board.outgoing.push_back(frame(udpframe::BIND, &[]));
    board.outgoing.push_back(frame(udpframe::SEND, b"refused"));
    bridge::service(&mut link, &mut board, &Ctx { now_ns: 0 }, &mut mem);
    assert!(ports.step(&mut socket));
    assert_eq!(socket.attempts, 1);
    assert_eq!(g::SENT.load(Ordering::Relaxed), 0);
    assert_eq!(g::DROPPED.load(Ordering::Relaxed), 1);

    // Every module-side loss counter used to trigger the traffic print
    // too. Subsequent passes, even beyond its 5 s throttle, stay silent.
    board.parts.wlan.stats.sends_dropped = 2;
    board.parts.wlan.stats.received_dropped = 3;
    board.parts.wlan.net.overflowed = 4;
    let received = frame(udpframe::RECV, b"next packet");
    assert_eq!(g::TO_GUEST.push(&received), received.len());
    bridge::service(&mut link, &mut board, &Ctx { now_ns: 6_000_000_000 }, &mut mem);
    assert_eq!(board.incoming, [received]);
    assert_eq!((link.udp_in, link.udp_out), (1, 2));

    // A stopped network consumer must not make core 0 wait either.
    let full = vec![0; g::FROM_GUEST.free()];
    assert_eq!(g::FROM_GUEST.push(&full), full.len());
    board.outgoing.push_back(frame(udpframe::SEND, b"later"));
    bridge::service(&mut link, &mut board, &Ctx { now_ns: 12_000_000_000 }, &mut mem);
    assert_eq!(board.outgoing.len(), 1);
    assert_eq!(link.udp_out, 2);
    g::FROM_GUEST.clear();
    bridge::service(&mut link, &mut board, &Ctx { now_ns: 13_000_000_000 }, &mut mem);
    assert!(board.outgoing.is_empty());
    assert_eq!(link.udp_out, 3);
    assert!(OUTPUT.lock().unwrap().is_empty());

    REPORTING.store(true, Ordering::Relaxed);
    link.report(&board);
    let output = OUTPUT.lock().unwrap();
    assert!(output.contains("1 datagrams to the radio, 3 from it"));
    assert!(output.contains("0 sent, 1 dropped"));
    assert!(output.contains("module 2 sends dropped, 3 receives dropped, 4 queue evictions"));
}
