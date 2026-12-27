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
    fn new(port: u16) -> Self {
        Self::with_tx(port, 128)
    }
    fn with_tx(port: u16, tx: usize) -> Self {
        Self::with_factory(port, |server| {
            let mut s = socket(tx);
            s.set_timeout(Some(smoltcp::time::Duration::from_secs(20)));
            s.set_keep_alive(Some(smoltcp::time::Duration::from_secs(5)));
            server.add(s)
        })
    }
    fn with_factory(
        port: u16,
        make: impl FnOnce(&mut SocketSet<'static>) -> smoltcp::iface::SocketHandle,
    ) -> Self {
        let (ab, ba) = (Frames::default(), Frames::default());
        let mut a = Nic {
            rx: ba.clone(),
            tx: ab.clone(),
        };
        let mut b = Nic { rx: ab, tx: ba };
        let (ia, mut ib) = (interface(&mut a, 1), interface(&mut b, 2));
        let sa = Box::leak(Box::new([SocketStorage::EMPTY]));
        let sb = Box::leak(Box::new([const { SocketStorage::EMPTY }; 2]));
        let mut server = SocketSet::new(&mut sa[..]);
        let mut client = SocketSet::new(&mut sb[..]);
        let h = make(&mut server);
        let c = client.add(socket(8192));
        server.get_mut::<tcp::Socket>(h).listen(port).unwrap();
        client
            .get_mut::<tcp::Socket>(c)
            .connect(ib.context(), (Ipv4Address::new(10, 0, 0, 1), port), 40000)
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

impl Pair {
    fn received(&mut self) -> Vec<u8> {
        let mut bytes = [0; 8192];
        let n = self
            .client
            .get_mut::<tcp::Socket>(self.c)
            .recv_slice(&mut bytes)
            .unwrap_or(0);
        bytes[..n].to_vec()
    }
    fn reconnect(&mut self, port: u16, reopen: impl FnOnce(&mut Self)) {
        let started = self.time;
        for _ in 0..4 {
            self.poll();
            if !self.server().is_open() {
                break;
            }
        }
        assert_eq!(self.server().state(), tcp::State::Closed);
        // A graceful peer FIN, rather than RST or a one-second retry timeout.
        assert_eq!(
            self.client.get_mut::<tcp::Socket>(self.c).state(),
            tcp::State::TimeWait
        );
        reopen(self);
        assert_eq!(self.server().state(), tcp::State::Listen);
        let next = self.client.add(socket(8192));
        self.client
            .get_mut::<tcp::Socket>(next)
            .connect(
                self.ib.context(),
                (Ipv4Address::new(10, 0, 0, 1), port),
                40001,
            )
            .unwrap();
        self.c = next;
        self.poll();
        assert_eq!(self.server().state(), tcp::State::Established);
        assert!(self.time - started < 100, "reconnect waited for a timer");
    }
}
