use icom_hv_desktop::client::Client;
use std::{
    io::{BufRead, BufReader, Write},
    net::TcpListener,
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};
pub fn control(script: Vec<(String, String)>) -> (Client, JoinHandle<()>) {
    control_bytes(
        script
            .into_iter()
            .map(|(c, r)| (c, r.into_bytes()))
            .collect(),
    )
}
pub fn control_bytes(script: Vec<(String, Vec<u8>)>) -> (Client, JoinHandle<()>) {
    control_authenticated(script, "")
}
pub fn control_authenticated(
    script: Vec<(String, Vec<u8>)>,
    pin: &str,
) -> (Client, JoinHandle<()>) {
    let pin = pin.to_owned();
    let client_pin = pin.clone();
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();
    listener.set_nonblocking(true).unwrap();
    let server = thread::spawn(move || {
        for (want, reply) in script {
            let until = Instant::now() + Duration::from_secs(10);
            let stream = loop {
                match listener.accept() {
                    Ok((s, _)) => break s,
                    Err(e)
                        if e.kind() == std::io::ErrorKind::WouldBlock && Instant::now() < until =>
                    {
                        thread::sleep(Duration::from_millis(2))
                    }
                    Err(e) => panic!("fake control accept: {e}; waiting for {want}"),
                }
            };
            stream.set_nonblocking(false).unwrap();
            stream
                .set_read_timeout(Some(Duration::from_secs(3)))
                .unwrap();
            let mut stream = BufReader::new(stream);
            if !pin.is_empty() {
                let mut auth = String::new();
                stream.read_line(&mut auth).unwrap();
                assert_eq!(auth, format!("auth {pin}\n"));
                stream.get_mut().write_all(b"ok authenticated\n").unwrap();
            }
            let mut command = String::new();
            stream.read_line(&mut command).unwrap();
            assert_eq!(command, format!("{want}\n"));
            stream.get_mut().write_all(&reply).unwrap();
        }
    });
    (
        Client::with_ports(addr, addr, addr).with_pin(client_pin),
        server,
    )
}
