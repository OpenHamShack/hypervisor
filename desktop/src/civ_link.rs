//! One explicit connection to the board's single-client CI-V port.
use crate::civ;
use std::{
    io::{self, Read},
    net::{IpAddr, SocketAddr, TcpStream},
    sync::{
        Arc,
        atomic::{AtomicBool, Ordering},
        mpsc::{self, Receiver, SyncSender},
    },
    thread,
    time::Duration,
};

pub enum Event {
    Connected,
    Received(Vec<u8>),
    Sent(Vec<u8>),
    Refused(Vec<u8>, String),
    Closed(String),
    Gap(u64),
}
pub struct Link {
    pub commands: SyncSender<Vec<u8>>,
    pub events: Receiver<Event>,
    stop: Arc<AtomicBool>,
}
impl Link {
    pub fn start(ip: IpAddr, radio: Option<u8>) -> Self {
        Self::at(SocketAddr::new(ip, 7300), radio)
    }
    pub fn at(addr: SocketAddr, radio: Option<u8>) -> Self {Self::at_with_pin(addr,radio,String::new())}
    pub fn start_with_pin(ip:IpAddr,radio:Option<u8>,pin:String)->Self{Self::at_with_pin(SocketAddr::new(ip,7300),radio,pin)}
    pub fn at_with_pin(addr:SocketAddr,radio:Option<u8>,pin:String)->Self {
        let (commands, input) = mpsc::sync_channel(8);
        let (out, events) = mpsc::sync_channel(128);
        let stop = Arc::new(AtomicBool::new(false));
        let cancelled = stop.clone();
        thread::spawn(move || {
            let result = run(addr, radio, &cancelled, input, &out, &pin);
            let message = match result {
                Ok(()) => "CI-V disconnected".into(),
                Err(e) if e.kind() == io::ErrorKind::ConnectionRefused => format!(
                    "CI-V refused: tcp 7300 takes one client at a time; release the other client, then reconnect ({e})"
                ),
                Err(e) => format!("CI-V closed: {e}; tcp 7300 takes one client at a time"),
            };
            // A full queue must not prevent releasing this single-client port.
            // The receiver also detects channel closure if this message is lost.
            let _ = out.try_send(Event::Closed(message));
        });
        Self {
            commands,
            events,
            stop,
        }
    }
}
impl Drop for Link {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

fn run(
    addr: SocketAddr,
    radio: Option<u8>,
    stop: &AtomicBool,
    input: Receiver<Vec<u8>>,
    out: &SyncSender<Event>,
    pin:&str,
) -> io::Result<()> {
    let mut socket = TcpStream::connect_timeout(&addr, Duration::from_secs(2))?;
    socket.set_read_timeout(Some(Duration::from_secs(2)))?;
    crate::client::authenticate_io(&mut socket,pin)?;
    socket.set_read_timeout(Some(Duration::from_millis(50)))?;
    socket.set_write_timeout(Some(Duration::from_millis(500)))?;
    let mut dropped = 0;
    let emit = |event, dropped: &mut u64| {
        if *dropped > 0 && out.try_send(Event::Gap(*dropped)).is_ok() {
            *dropped = 0;
        }
        if out.try_send(event).is_err() {
            *dropped += 1;
        }
    };
    emit(Event::Connected, &mut dropped);
    let mut buffer = [0u8; 4096];
    while !stop.load(Ordering::Relaxed) {
        match input.try_recv() {
            Ok(bytes) => {
                let validation = radio
                    .ok_or_else(|| io::Error::other("unknown radio; receive-only"))
                    .and_then(|r| civ::validate_send(&bytes, r));
                match validation {
                    Err(e) => emit(Event::Refused(bytes, e.to_string()), &mut dropped),
                    Ok(()) => {
                        // Revalidate at the last possible point before any I/O.
                        civ::send_checked(&mut socket, &bytes, radio.unwrap())?;
                        emit(Event::Sent(bytes), &mut dropped);
                    }
                }
            }
            Err(mpsc::TryRecvError::Disconnected) => return Ok(()),
            Err(mpsc::TryRecvError::Empty) => {}
        }
        match socket.read(&mut buffer) {
            Ok(0) => {
                return Err(io::Error::new(
                    io::ErrorKind::UnexpectedEof,
                    "board closed the stream",
                ));
            }
            Ok(n) => emit(Event::Received(buffer[..n].to_vec()), &mut dropped),
            Err(e)
                if matches!(
                    e.kind(),
                    io::ErrorKind::WouldBlock
                        | io::ErrorKind::TimedOut
                        | io::ErrorKind::Interrupted
                ) => {}
            Err(e) => return Err(e),
        }
    }
    Ok(())
}
