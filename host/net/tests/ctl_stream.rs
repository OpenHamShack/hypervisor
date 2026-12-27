//! The production upload/framing helpers over in-memory Ethernet and real
//! smoltcp TCP sockets, including FIN, RST, fragmentation and pipelining.
include!("support/settings_ethernet.rs");
use bcm2710_net::{
    ctl,
    ctl_stream::{Line, Progress, Upload, drain},
};

struct Pair {
    a: Nic,
    b: Nic,
    ia: Interface,
    ib: Interface,
    server: SocketSet<'static>,
    client: SocketSet<'static>,
    h: smoltcp::iface::SocketHandle,
    c: smoltcp::iface::SocketHandle,
    time: i64,
}
impl Pair {
    fn new() -> Self {
        let (ab, ba) = (Frames::default(), Frames::default());
        let mut a = Nic {
            rx: ba.clone(),
            tx: ab.clone(),
        };
        let mut b = Nic { rx: ab, tx: ba };
        let (ia, mut ib) = (interface(&mut a, 1), interface(&mut b, 2));
        let sa = Box::leak(Box::new([SocketStorage::EMPTY]));
        let sb = Box::leak(Box::new([SocketStorage::EMPTY]));
        let mut server = SocketSet::new(&mut sa[..]);
        let mut client = SocketSet::new(&mut sb[..]);
        let h = server.add(socket(8192));
        let c = client.add(socket(8192));
        server
            .get_mut::<tcp::Socket>(h)
            .listen(ctl::CTL_PORT)
            .unwrap();
        client
            .get_mut::<tcp::Socket>(c)
            .connect(
                ib.context(),
                (Ipv4Address::new(10, 0, 0, 1), ctl::CTL_PORT),
                40000,
            )
            .unwrap();
        let mut p = Self {
            a,
            b,
            ia,
            ib,
            server,
            client,
            h,
            c,
            time: 0,
        };
        p.poll();
        assert_eq!(p.server().state(), tcp::State::Established);
        p
    }
    fn server(&mut self) -> &mut tcp::Socket<'static> {
        self.server.get_mut(self.h)
    }
    fn poll(&mut self) {
        for _ in 0..8 {
            self.time += 1;
            self.ib.poll(
                Instant::from_millis(self.time),
                &mut self.b,
                &mut self.client,
            );
            self.ia.poll(
                Instant::from_millis(self.time),
                &mut self.a,
                &mut self.server,
            );
        }
    }
    fn send(&mut self, bytes: &[u8]) {
        assert_eq!(
            self.client
                .get_mut::<tcp::Socket>(self.c)
                .send_slice(bytes)
                .unwrap(),
            bytes.len()
        );
        self.poll();
    }
    fn close(&mut self, rst: bool) {
        let s = self.client.get_mut::<tcp::Socket>(self.c);
        if rst {
            s.abort();
        } else {
            s.close();
        }
        self.poll();
    }
}

#[test]
fn every_partial_put_and_bad_crc_cannot_complete() {
    let body = b"synthetic image bytes";
    let crc = hv_core::crc32::update(0, body);
    for cut in 0..body.len() {
        for rst in [false, true] {
            let mut p = Pair::new();
            let mut upload = Upload::new(body.len(), crc);
            let mut staging = vec![0x55; body.len()];
            assert_eq!(
                upload.receive(p.server(), &mut staging),
                Ok(Progress::Pending)
            );
            p.send(&body[..cut]);
            assert_eq!(
                upload.receive(p.server(), &mut staging),
                Ok(Progress::Pending)
            );
            p.close(rst);
            assert_eq!(
                upload.receive(p.server(), &mut staging),
                Ok(Progress::Closed),
                "cut={cut} rst={rst}"
            );
            // Simulate the production EOF branch: close, discard the upload
            // state, and begin with a fresh Upload for the next connection.
            p.server().close();
            p.poll();
            assert!(!p.server().is_active());
        }
    }
    let mut p = Pair::new();
    p.send(body);
    let mut upload = Upload::new(body.len(), crc ^ 1);
    assert_eq!(
        upload.receive(p.server(), &mut vec![0; body.len()]),
        Err("upload CRC mismatch")
    );
}

#[test]
fn fragmented_uploads_commit_only_complete_body_and_preserve_next_command() {
    let body: Vec<_> = (0..6000).map(|i| (i % 251) as u8).collect();
    for chunk in [1, 7, 511, 4096, 6000] {
        let mut p = Pair::new();
        let mut staging = vec![0xaa; body.len()];
        let mut upload = Upload::new(body.len(), hv_core::crc32::update(0, &body));
        let mut received = 0;
        for part in body.chunks(chunk) {
            p.send(part);
            received += part.len();
            let progress = upload.receive(p.server(), &mut staging).unwrap();
            if received < body.len() {
                assert_eq!(progress, Progress::Pending);
            }
            p.poll();
        }
        // The receiver is capped at 4096 bytes per turn.
        for _ in 0..3 {
            if upload.receive(p.server(), &mut staging) == Ok(Progress::Complete) {
                break;
            }
        }
        assert_eq!(
            upload.receive(p.server(), &mut staging),
            Ok(Progress::Complete)
        );
        assert_eq!(staging, body);
        p.send(b"info\n");
        let mut line = [0; 5];
        assert_eq!(p.server().recv_slice(&mut line).unwrap(), 5);
        assert_eq!(&line, b"info\n");
    }
    let mut p = Pair::new();
    p.send(b"bodyinfo\n");
    let mut upload = Upload::new(4, hv_core::crc32::update(0, b"body"));
    let mut staging = [0; 4];
    assert_eq!(
        upload.receive(p.server(), &mut staging),
        Ok(Progress::Complete)
    );
    let mut next = [0; 5];
    assert_eq!(p.server().recv_slice(&mut next).unwrap(), 5);
    assert_eq!(&next, b"info\n");
}

#[test]
fn refused_upload_drain_is_bounded_and_releases_early_fin() {
    let mut p = Pair::new();
    p.send(b"bodyinfo\n");
    let mut left = 4;
    assert_eq!(drain(p.server(), &mut left), Progress::Complete);
    assert_eq!(left, 0);
    let mut next = [0; 5];
    p.server().recv_slice(&mut next).unwrap();
    assert_eq!(&next, b"info\n");
    p.close(false);
    for len in [1, 513, usize::MAX] {
        let mut left = len;
        assert_eq!(drain(p.server(), &mut left), Progress::Closed);
        assert_eq!(left, len);
    }
}

#[test]
fn oversized_lines_and_partial_line_disconnect_never_execute_a_suffix() {
    for extra in [0, 1, 512, 4096] {
        let mut line = Line::new();
        for _ in 0..ctl::LINE_MAX + extra {
            assert_eq!(line.push(b'x'), None);
        }
        assert_eq!(
            line.push(b'\n'),
            if extra == 0 {
                Some(Ok(ctl::LINE_MAX))
            } else {
                Some(Err("command too long"))
            }
        );
        line.clear();
        for b in b"info\n" {
            if let Some(n) = line.push(*b) {
                assert_eq!(ctl::parse(&line.bytes[..n.unwrap()]), Ok(ctl::Cmd::Info));
            }
        }
        for b in b"put radios/" {
            line.push(*b);
        }
        line.clear(); // connection reset
        assert!(line.bytes.iter().all(|&b| b == 0));
        for b in b"info\n" {
            if let Some(n) = line.push(*b) {
                assert_eq!(n, Ok(4));
            }
        }
    }
}
