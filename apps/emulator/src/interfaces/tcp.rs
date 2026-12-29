//! CI-V over TCP: the raw byte stream of one CI-V wire, with no framing
//! of its own, as the Pi build's TCP 7300 serves it. hamlib reaches it as
//! `rigctl -m <model> -r 127.0.0.1:7300`; any program with a "network
//! serial" or serial-to-TCP option can use it. Every connection is one
//! more controller on the bus (bus.rs), so a logger and WSJT-X can share
//! the radio as they would on a real CI-V line.
use super::bus::{pump, Duplex, Hub};
use super::{Running, Status, Wire, POLL};
use std::io::{ErrorKind, Read, Write};
use std::net::{SocketAddr, TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

/// A client that stops reading for this long is disconnected rather than
/// left holding its thread.
const WRITE_TIMEOUT: Duration = Duration::from_secs(2);

struct Client(TcpStream);

impl Duplex for Client {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        match self.0.read(buf) {
            Ok(0) => Err(ErrorKind::UnexpectedEof.into()),
            Ok(n) => Ok(n),
            Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut | ErrorKind::Interrupted) => Ok(0),
            Err(e) => Err(e),
        }
    }
    fn write(&mut self, data: &[u8]) -> std::io::Result<()> {
        self.0.write_all(data)
    }
}

/// Listen on `addr` for clients of `wire`. A port already in use shows as
/// the transport's error, and the rest of the window carries on.
pub fn serve(hub: &Arc<Hub>, wire: Wire, addr: SocketAddr) -> Running {
    let status = Arc::new(Status::default());
    let stop = Arc::new(AtomicBool::new(false));
    let mut running = Running::new(status.clone(), stop.clone());
    let listener = match TcpListener::bind(addr).and_then(|l| l.set_nonblocking(true).map(|()| l)) {
        Ok(l) => l,
        Err(e) => {
            status.fail(format!("TCP {addr}: {e}"));
            return running;
        }
    };
    status.begin(listener.local_addr().map_or(addr.to_string(), |a| a.to_string()));
    let hub = hub.clone();
    running.threads.push(std::thread::spawn(move || {
        let mut clients: Vec<std::thread::JoinHandle<()>> = Vec::new();
        while !stop.load(Ordering::Relaxed) {
            match listener.accept() {
                Ok((stream, _)) => {
                    let Some(link) = hub.attach(wire, wire == Wire::Remote, status.clone()) else { break };
                    let (status, stop) = (status.clone(), stop.clone());
                    clients.push(std::thread::spawn(move || {
                        // CI-V commands are a few bytes each: waiting to fill
                        // a segment would add a round trip to every one.
                        let _ = stream.set_nodelay(true);
                        let _ = stream.set_nonblocking(false);
                        let _ = stream.set_read_timeout(Some(POLL));
                        let _ = stream.set_write_timeout(Some(WRITE_TIMEOUT));
                        status.clients.fetch_add(1, Ordering::Relaxed);
                        let _ = pump(&mut Client(stream), &link, &status, &stop);
                        status.clients.fetch_sub(1, Ordering::Relaxed);
                    }));
                }
                Err(e) if e.kind() == ErrorKind::WouldBlock => std::thread::sleep(Duration::from_millis(50)),
                Err(_) => std::thread::sleep(Duration::from_millis(50)),
            }
            clients.retain(|c| !c.is_finished());
        }
        for c in clients {
            let _ = c.join();
        }
    }));
    running
}

#[cfg(test)]
mod tests {
    use super::super::bus::Wires;
    use super::*;
    use std::collections::VecDeque;

    /// A radio that answers a read-frequency with 145.000.000 Hz.
    struct Radio(VecDeque<u8>);
    impl Wires for Radio {
        fn civ_feed(&mut self, _: Wire, data: &[u8]) -> usize {
            if data.ends_with(&[0x03, 0xfd]) {
                self.0.extend([0xfe, 0xfe, 0xe0, 0xa2, 0x03, 0x00, 0x00, 0x00, 0x45, 0x01, 0xfd]);
            }
            data.len()
        }
        fn civ_take(&mut self, _: Wire) -> Option<u8> {
            self.0.pop_front()
        }
    }

    fn exchange(wire: Wire) -> Vec<u8> {
        let hub = Arc::new(Hub::new(&[wire], None));
        let t = serve(&hub, wire, "127.0.0.1:0".parse().unwrap());
        assert!(t.status.error.lock().unwrap().is_none());
        let addr: SocketAddr = t.status.place.lock().unwrap().parse().unwrap();
        let mut c = TcpStream::connect(addr).unwrap();
        c.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        c.write_all(&[0xfe, 0xfe, 0xa2, 0xe0, 0x03, 0xfd]).unwrap();
        let mut radio = Radio(VecDeque::new());
        let mut got = Vec::new();
        let deadline = std::time::Instant::now() + Duration::from_secs(5);
        while !got.ends_with(&[0x01, 0xfd]) && std::time::Instant::now() < deadline {
            hub.service(&mut radio, 0);
            let _ = c.set_nonblocking(true);
            let mut buf = [0; 64];
            if let Ok(n) = c.read(&mut buf) {
                got.extend_from_slice(&buf[..n]);
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(t.status.clients.load(Ordering::Relaxed), 1);
        assert!(t.status.in_use());
        got
    }

    #[test]
    fn a_client_reads_what_the_radio_answers() {
        let reply = [0xfe, 0xfe, 0xe0, 0xa2, 0x03, 0x00, 0x00, 0x00, 0x45, 0x01, 0xfd];
        assert_eq!(exchange(Wire::Usb), reply);
        // On the [REMOTE] jack the command comes back first, as on the wire.
        let mut echoed = vec![0xfe, 0xfe, 0xa2, 0xe0, 0x03, 0xfd];
        echoed.extend(reply);
        assert_eq!(exchange(Wire::Remote), echoed);
    }

    #[test]
    fn a_port_in_use_is_reported_not_fatal() {
        let hub = Arc::new(Hub::new(&[Wire::Usb], None));
        let taken = TcpListener::bind("127.0.0.1:0").unwrap();
        let t = serve(&hub, Wire::Usb, taken.local_addr().unwrap());
        assert!(t.status.error.lock().unwrap().as_deref().unwrap().starts_with("TCP 127.0.0.1:"));
    }
}
