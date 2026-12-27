use icom_hv_desktop::{client::Client,iq::Recording};
use std::{io::{BufRead,BufReader,Write},net::TcpListener,thread};
#[test]
fn usb_catalogue_status_play_and_stop_over_the_control_protocol() {
    let listener=TcpListener::bind("127.0.0.1:0").unwrap();let address=listener.local_addr().unwrap();
    let server=thread::spawn(move || {
        for (want,reply) in [
            ("iq ls","ok iq list omitted=0\nready\t14045000\t11999\tKiwi/20m CW.wav\t\nunavailable\t0\t0\tunknown.wav\tcentre frequency missing\n.\n"),
            ("iq status","ok state=playing centre=14045000 rate=11999 position=48000 file=Kiwi/20m CW.wav\n"),
            ("iq play Kiwi/20m CW.wav","ok iq play queued\n"),("iq stop","ok iq stop queued\n"),
        ] {
            let (mut stream,_)=listener.accept().unwrap();let mut command=String::new();BufReader::new(stream.try_clone().unwrap()).read_line(&mut command).unwrap();assert_eq!(command.trim_end(),want);stream.write_all(reply.as_bytes()).unwrap();
        }
    });
    let client=Client::with_ports(address,address,address);let rows=client.iq_list().unwrap();assert_eq!(rows.len(),2);assert!(rows[0].ready);assert_eq!(rows[0].path,"Kiwi/20m CW.wav");assert!(rows[0].covers("ic7300"));assert!(!rows[0].covers("ic9700"));assert!(!rows[1].ready);assert!(rows[1].covers("ic9700"));
    assert!(client.iq_status().unwrap().contains("position=48000"));client.iq_play(&rows[0].path).unwrap();client.iq_stop().unwrap();server.join().unwrap();
    assert!(client.iq_play("a.wav\niq stop").is_err());assert!(Recording::parse("malformed").is_err());
}
