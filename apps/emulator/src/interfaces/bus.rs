//! The CI-V bus between the transports (TCP, the virtual serial port) and
//! the radio's own CI-V UART, and the worker's side of the LAN rings.
//!
//! CI-V is a bus, and a real radio's USB port is already shared this way
//! on a PC: wfview, a logger and WSJT-X through a splitter all hear every
//! byte the radio sends, and each one's commands reach the radio whole.
//! So each transport (an `End`) gets a copy of everything the radio
//! sends, and what it sends goes in one complete frame (FE FE .. FD) at a
//! time. That last part is load bearing: the Board reassembles frames per
//! wire (tx_guard::CivStream), so two programs' bytes interleaved
//! mid-frame would corrupt both commands, where whole frames one after
//! another are exactly what two controllers on a real CI-V bus produce.
//!
//! The worker locks the hub once per guest slice, never per byte, and
//! every queue is bounded: a client that stops reading loses the radio's
//! output (counted), it never holds up the emulation.
use super::{Status, Wire};
use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, SyncSender, TryRecvError, TrySendError};
use std::sync::{Arc, Mutex};

/// Chunks waiting in either direction per end; at a slice's worth of
/// CI-V per chunk this is seconds of traffic.
const CHUNKS: usize = 64;
/// Whole frames waiting for the radio's UART on one wire. The firmware
/// takes them at its programmed baud rate (a 19200 baud wire moves about
/// 2 bytes a millisecond), so a burst bigger than this is a client
/// flooding the bus, and the excess is dropped rather than queued for ever.
const PENDING: usize = 4096;
/// A CI-V frame longer than this is not one (the longest the radios here
/// send, a scope waveform, is under 100 bytes).
const FRAME_MAX: usize = 512;

/// The radio's side of the interfaces, implemented by the worker's loaded
/// radio: its CI-V wires, and its network if it has one.
pub trait Wires {
    /// Bytes for `wire`'s UART; how many were taken (whole frames only).
    fn civ_feed(&mut self, wire: Wire, data: &[u8]) -> usize;
    /// The next byte the firmware sent on `wire`.
    fn civ_take(&mut self, wire: Wire) -> Option<u8>;
    /// Move the radio's network traffic to and from `rings`. `up`: the
    /// LAN interface is enabled (the cable is plugged in).
    fn net(&mut self, _ns: u64, _rings: &super::udp::Rings, _up: bool) {}
}

/// A transport's two queues, as the transport holds them.
pub struct Link {
    /// Bytes from the client. An empty chunk means a new client, so a
    /// half-received frame from the last one is thrown away.
    pub to_radio: SyncSender<Vec<u8>>,
    pub from_radio: Receiver<Vec<u8>>,
}

struct End {
    to_radio: Receiver<Vec<u8>>,
    from_radio: SyncSender<Vec<u8>>,
    /// The client hears its own frames: true for the IC-7610's [REMOTE]
    /// jack, a single wire where every controller's transmission is on
    /// the same line it listens to (a CT-17 user sees their command come
    /// back before the answer). A USB port has no such echo except the
    /// firmware's own "USB Echo Back", which comes from the UART.
    echo: bool,
    frame: Frame,
    status: Arc<Status>,
}

struct Bus {
    wire: Wire,
    ends: Vec<End>,
    pending: VecDeque<u8>,
}

/// One frame being collected from a client's byte stream.
#[derive(Default)]
pub struct Frame(Vec<u8>);

impl Frame {
    /// Feed `bytes`; every complete frame they finish, in order. Bytes
    /// outside a frame are line noise to the radio and are dropped, as a
    /// jammer code (FC) drops the frame it interrupts; extra FE preamble
    /// bytes, which some programs send, are folded into one pair. FE never
    /// occurs inside a frame, so one after the preamble starts a new frame:
    /// a client that died mid-command (a serial port has no "new client")
    /// costs only that command, not the next program's first one.
    pub fn push(&mut self, bytes: &[u8], mut frame: impl FnMut(&[u8])) {
        for &b in bytes {
            let f = &mut self.0;
            match b {
                0xfc => f.clear(),
                0xfe if f.len() < 2 => f.push(b),
                0xfe if f.len() == 2 => {}
                0xfe => {
                    f.clear();
                    f.push(b);
                }
                _ if f.len() < 2 => f.clear(),
                0xfd => {
                    f.push(b);
                    if f.len() >= 5 {
                        frame(f);
                    }
                    f.clear();
                }
                _ if f.len() >= FRAME_MAX => f.clear(),
                _ => f.push(b),
            }
        }
    }
    pub fn clear(&mut self) {
        self.0.clear();
    }
}

/// Everything shared between the window's transports and the worker.
pub struct Hub {
    buses: Mutex<Vec<Bus>>,
    pub net: Option<Arc<super::udp::Rings>>,
    pub net_up: AtomicBool,
    /// Frames the radio's UART had no room for, across all wires.
    pub refused: AtomicU64,
    /// The emulator's own frequency and mode reads, on the USB wire
    /// (`super::ask`).
    asker: Mutex<super::ask::Asker>,
}

impl Hub {
    pub fn new(wires: &[Wire], net: Option<Arc<super::udp::Rings>>) -> Hub {
        Hub {
            buses: Mutex::new(wires.iter().map(|&wire| Bus { wire, ends: Vec::new(), pending: VecDeque::new() }).collect()),
            net,
            net_up: AtomicBool::new(false),
            refused: AtomicU64::new(0),
            asker: Mutex::new(super::ask::Asker::default()),
        }
    }

    /// The radio's CI-V address, for the emulator's own reads.
    pub fn with_civ(self, civ: u8) -> Hub {
        *self.asker.lock().unwrap() = super::ask::Asker::new(civ);
        self
    }

    /// Read the radio's frequency and mode while a receiver is connected.
    pub fn set_asking(&self, on: bool) {
        self.asker.lock().unwrap().set_on(on);
    }

    /// The radio's frequency (Hz) and CI-V mode, as last read.
    pub fn tuned(&self) -> Option<(u64, u8)> {
        self.asker.lock().unwrap().tuned()
    }

    /// A transport joins `wire`. `None` if this radio has no such wire.
    pub fn attach(&self, wire: Wire, echo: bool, status: Arc<Status>) -> Option<Link> {
        let mut buses = self.buses.lock().unwrap();
        let bus = buses.iter_mut().find(|b| b.wire == wire)?;
        let (to_radio, from_client) = std::sync::mpsc::sync_channel(CHUNKS);
        let (to_client, from_radio) = std::sync::mpsc::sync_channel(CHUNKS);
        bus.ends.push(End { to_radio: from_client, from_radio: to_client, echo, frame: Frame::default(), status });
        Some(Link { to_radio, from_radio })
    }

    /// The LAN interface switched on or off: the radio's network comes and
    /// goes with it (the 9700's cable, the 705's station address).
    pub fn set_net_up(&self, up: bool) {
        if self.net_up.swap(up, Ordering::Relaxed) != up
            && let Some(rings) = &self.net
        {
            rings.config_due.store(true, Ordering::Relaxed);
        }
    }

    /// A radio has just been switched on (Start or Reset): nothing a
    /// client sent the last one is fed to this one.
    pub fn begin_session(&self) {
        for bus in self.buses.lock().unwrap().iter_mut() {
            bus.pending.clear();
            for end in &mut bus.ends {
                while end.to_radio.try_recv().is_ok() {}
                end.frame.clear();
            }
        }
        if let Some(rings) = &self.net {
            rings.begin_session();
        }
    }

    /// Once per guest slice: clients' frames into the UARTs, the UARTs'
    /// output to every client, then the network.
    pub fn service(&self, radio: &mut impl Wires, ns: u64) {
        let mut buses = self.buses.lock().unwrap();
        let mut asker = self.asker.lock().unwrap();
        for bus in buses.iter_mut() {
            let ours = bus.wire == Wire::Usb;
            let mut out = Vec::new();
            let (pending, refused) = (&mut bus.pending, &self.refused);
            bus.ends.retain_mut(|end| loop {
                match end.to_radio.try_recv() {
                    Ok(chunk) if chunk.is_empty() => end.frame.clear(),
                    Ok(chunk) => end.frame.push(&chunk, |f| {
                        if pending.len() + f.len() > PENDING {
                            refused.fetch_add(1, Ordering::Relaxed);
                            return;
                        }
                        pending.extend(f);
                        if end.echo {
                            out.extend_from_slice(f);
                        }
                    }),
                    Err(TryRecvError::Empty) => break true,
                    // The transport has gone (its interface was switched off).
                    Err(TryRecvError::Disconnected) => break false,
                }
            });
            // Ours only into a quiet queue: never ahead of a client's frame.
            if ours && pending.is_empty() && let Some(read) = asker.due(ns) {
                pending.extend(read);
            }
            while !pending.is_empty() {
                let n = radio.civ_feed(bus.wire, pending.as_slices().0);
                pending.drain(..n);
                if n == 0 {
                    break;
                }
            }
            let mut sent = Vec::new();
            while let Some(b) = radio.civ_take(bus.wire) {
                sent.push(b);
            }
            if ours {
                asker.filter(&sent, &mut out);
            } else {
                out.extend(sent);
            }
            if !out.is_empty() {
                for end in &bus.ends {
                    match end.from_radio.try_send(out.clone()) {
                        Ok(()) | Err(TrySendError::Disconnected(_)) => {}
                        Err(TrySendError::Full(_)) => {
                            end.status.dropped.fetch_add(1, Ordering::Relaxed);
                        }
                    }
                }
            }
        }
        drop(asker);
        drop(buses);
        if let Some(rings) = &self.net {
            radio.net(ns, rings, self.net_up.load(Ordering::Relaxed));
        }
    }
}

/// A client connection as the pump drives it.
pub trait Duplex {
    /// Bytes from the client, waiting at most about `super::POLL`; Ok(0)
    /// when none came. An error ends the connection.
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize>;
    fn write(&mut self, data: &[u8]) -> std::io::Result<()>;
}

/// Move bytes between one client and the bus until the client goes, the
/// bus forgets the link, or `stop`. One thread per client, never blocking
/// for long in either direction, so neither direction starves the other.
pub fn pump(port: &mut impl Duplex, link: &Link, status: &Status, stop: &AtomicBool) -> std::io::Result<()> {
    let mut buf = [0; 4096];
    while !stop.load(Ordering::Relaxed) {
        let n = port.read(&mut buf)?;
        if n > 0 {
            status.heard();
            match link.to_radio.try_send(buf[..n].to_vec()) {
                Ok(()) => {}
                Err(TrySendError::Full(_)) => {
                    status.dropped.fetch_add(1, Ordering::Relaxed);
                }
                Err(TrySendError::Disconnected(_)) => return Ok(()),
            }
        }
        loop {
            match link.from_radio.try_recv() {
                Ok(chunk) => port.write(&chunk)?,
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => return Ok(()),
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frames(chunks: &[&[u8]]) -> Vec<Vec<u8>> {
        let mut f = Frame::default();
        let mut out = Vec::new();
        for c in chunks {
            f.push(c, |frame| out.push(frame.to_vec()));
        }
        out
    }

    #[test]
    fn frames_come_out_whole_whatever_the_chunking() {
        let read = [0xfe, 0xfe, 0xa2, 0xe0, 0x03, 0xfd];
        assert_eq!(frames(&[&read]), [read.to_vec()]);
        assert_eq!(frames(&[&read[..3], &read[3..]]), [read.to_vec()]);
        let two: Vec<u8> = read.iter().chain(read.iter()).copied().collect();
        assert_eq!(frames(&[&two[..7], &two[7..]]), [read.to_vec(), read.to_vec()]);
    }

    #[test]
    fn noise_jams_and_extra_preamble_do_not_reach_the_radio() {
        let read = [0xfe, 0xfe, 0xa2, 0xe0, 0x03, 0xfd];
        // Bytes before a frame, and a lone FD.
        assert_eq!(frames(&[&[0x00, 0x13, 0xfd], &read]), [read.to_vec()]);
        // A jammer code cancels the frame it lands in.
        assert_eq!(frames(&[&[0xfe, 0xfe, 0xa2, 0xfc, 0x03, 0xfd], &read]), [read.to_vec()]);
        // FE FE FE FE ... is one frame.
        assert_eq!(frames(&[&[0xfe, 0xfe, 0xfe, 0xfe, 0xa2, 0xe0, 0x03, 0xfd]]), [read.to_vec()]);
        // Too short to be addressed.
        assert!(frames(&[&[0xfe, 0xfe, 0xfd]]).is_empty());
        // A command abandoned half way, then a whole one.
        assert_eq!(frames(&[&[0xfe, 0xfe, 0xa2, 0xe0, 0x05, 0x00], &read]), [read.to_vec()]);
    }

    /// A radio whose UART takes `room` bytes a slice and answers every
    /// frame it is fed with "FB" (OK), as firmware does on a set command.
    struct Uart {
        fed: Vec<u8>,
        room: usize,
        out: VecDeque<u8>,
    }
    impl Wires for Uart {
        fn civ_feed(&mut self, wire: Wire, data: &[u8]) -> usize {
            assert_eq!(wire, Wire::Usb);
            let n = data.len().min(self.room);
            self.room -= n;
            self.fed.extend_from_slice(&data[..n]);
            if self.fed.ends_with(&[0xfd]) {
                self.out.extend([0xfe, 0xfe, 0xe0, 0xa2, 0xfb, 0xfd]);
            }
            n
        }
        fn civ_take(&mut self, _: Wire) -> Option<u8> {
            self.out.pop_front()
        }
    }

    fn status() -> Arc<Status> {
        Arc::new(Status::default())
    }

    #[test]
    fn two_clients_interleave_by_whole_frames_and_both_hear_the_radio() {
        let hub = Hub::new(&[Wire::Usb], None);
        let a = hub.attach(Wire::Usb, false, status()).unwrap();
        let b = hub.attach(Wire::Usb, false, status()).unwrap();
        assert!(hub.attach(Wire::Remote, false, status()).is_none(), "no such wire on this radio");
        let x = [0xfe, 0xfe, 0xa2, 0xe0, 0x05, 0, 0, 0x45, 0x44, 0x01, 0xfd];
        let y = [0xfe, 0xfe, 0xa2, 0xe1, 0x03, 0xfd];
        // Each client's frame arrives split, and the two splits overlap.
        a.to_radio.send(x[..4].to_vec()).unwrap();
        b.to_radio.send(y[..2].to_vec()).unwrap();
        a.to_radio.send(x[4..].to_vec()).unwrap();
        b.to_radio.send(y[2..].to_vec()).unwrap();
        let mut radio = Uart { fed: Vec::new(), room: usize::MAX, out: VecDeque::new() };
        hub.service(&mut radio, 0);
        let both: Vec<u8> = x.iter().chain(y.iter()).copied().collect();
        assert_eq!(radio.fed, both, "whole frames, one client's after the other's");
        for client in [&a, &b] {
            assert_eq!(client.from_radio.try_recv().unwrap(), [0xfe, 0xfe, 0xe0, 0xa2, 0xfb, 0xfd]);
        }
    }

    #[test]
    fn a_full_uart_keeps_the_rest_for_the_next_slice() {
        let hub = Hub::new(&[Wire::Usb], None);
        let a = hub.attach(Wire::Usb, false, status()).unwrap();
        let read = [0xfe, 0xfe, 0xa2, 0xe0, 0x03, 0xfd];
        a.to_radio.send(read.to_vec()).unwrap();
        let mut radio = Uart { fed: Vec::new(), room: 4, out: VecDeque::new() };
        hub.service(&mut radio, 0);
        assert_eq!(radio.fed, read[..4]);
        radio.room = 100;
        hub.service(&mut radio, 0);
        assert_eq!(radio.fed, read);
    }

    #[test]
    fn a_new_client_or_session_never_finishes_an_old_half_frame() {
        let hub = Hub::new(&[Wire::Usb], None);
        let a = hub.attach(Wire::Usb, false, status()).unwrap();
        let read = [0xfe, 0xfe, 0xa2, 0xe0, 0x03, 0xfd];
        let mut radio = Uart { fed: Vec::new(), room: usize::MAX, out: VecDeque::new() };
        a.to_radio.send(read[..3].to_vec()).unwrap();
        a.to_radio.send(Vec::new()).unwrap(); // the client changed
        a.to_radio.send(read[3..].to_vec()).unwrap();
        hub.service(&mut radio, 0);
        assert!(radio.fed.is_empty());
        a.to_radio.send(read.to_vec()).unwrap();
        hub.begin_session();
        hub.service(&mut radio, 0);
        assert!(radio.fed.is_empty(), "sent to the radio that was switched off");
    }

    #[test]
    fn the_remote_jack_echoes_and_a_stalled_client_only_loses_output() {
        let hub = Hub::new(&[Wire::Usb], None);
        let st = status();
        let a = hub.attach(Wire::Usb, true, st.clone()).unwrap();
        let read = [0xfe, 0xfe, 0xa2, 0xe0, 0x03, 0xfd];
        let mut radio = Uart { fed: Vec::new(), room: usize::MAX, out: VecDeque::new() };
        a.to_radio.send(read.to_vec()).unwrap();
        hub.service(&mut radio, 0);
        let heard = a.from_radio.try_recv().unwrap();
        assert_eq!(heard[..6], read, "its own frame first, as on a single wire");
        assert_eq!(heard[6..], [0xfe, 0xfe, 0xe0, 0xa2, 0xfb, 0xfd]);
        // Never read again: the hub drops the radio's output for it.
        for _ in 0..CHUNKS + 5 {
            a.to_radio.send(read.to_vec()).unwrap();
            hub.service(&mut radio, 0);
        }
        assert!(st.dropped.load(Ordering::Relaxed) >= 5);
        // And a client that has gone is forgotten.
        drop(a);
        hub.service(&mut radio, 0);
        assert!(hub.buses.lock().unwrap()[0].ends.is_empty());
    }
}
