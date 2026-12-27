//! Real in-memory TCP FIN/reply/ACK exchanges. No external sockets or firmware.
include!("support/settings_ethernet.rs");
use bcm2710_net::{access, audio, links::Link, tcp_close, usb_service};

include!("support/tcp_pair.rs");

#[test]
fn byte_services_deliver_replies_after_peer_fin_and_reconnect() {
    for port in [7300, 7302, 7309] {
        let mut p = Pair::new(port);
        let link = Link::<256, 256>::new();
        let mut client = false;
        let mut guard = access::Guard::new();
        usb_service::step_guarded_at(p.server(), port, &mut client, &link, &mut guard, 0);
        p.send(b"request\n");
        p.close(false);
        assert_eq!(p.server().state(), tcp::State::CloseWait);
        // Core 3 first queues the request; core 0 consumes it and produces
        // the reply on a later tick. FIN must not overtake either ring.
        usb_service::step_guarded_at(p.server(), port, &mut client, &link, &mut guard, 1);
        assert_eq!(p.server().state(), tcp::State::CloseWait);
        link.change(&mut 0);
        let mut request = [0; 8];
        assert_eq!(link.to_radio.pop(&mut request), 8);
        link.from_radio.push(b"complete reply\n");
        usb_service::step_guarded_at(p.server(), port, &mut client, &link, &mut guard, 2);
        assert!(link.from_radio.is_empty());
        assert_eq!(p.server().state(), tcp::State::LastAck);
        p.poll();
        assert_eq!(p.received(), b"complete reply\n");
        p.reconnect(port, |p| {
            usb_service::step_guarded_at(p.server(), port, &mut client, &link, &mut guard, 2);
        });
    }
}

#[test]
fn control_fin_waits_for_input_and_streamed_application_reply() {
    let mut p = Pair::new(7305);
    p.send(b"timing\n");
    p.close(false);
    tcp_close::finish(p.server(), true);
    assert_eq!(
        p.server().state(),
        tcp::State::CloseWait,
        "unread request was lost"
    );
    let mut input = [0; 32];
    assert_eq!(p.server().recv_slice(&mut input).unwrap(), 7);
    tcp_close::finish(p.server(), false);
    assert_eq!(
        p.server().state(),
        tcp::State::CloseWait,
        "stream reply was truncated"
    );
    p.server().send_slice(b"header\nbody\n.\n").unwrap();
    tcp_close::finish(p.server(), true);
    p.poll();
    assert_eq!(p.received(), b"header\nbody\n.\n");
    p.reconnect(7305, |p| p.server().listen(7305).unwrap());
}

#[test]
fn audio_fin_completes_an_already_started_frame_without_reset() {
    use hv_core::pcm::PcmSink;
    let mut p = Pair::new(7308);
    let ring = audio::AudioRing::<8>::new();
    ring.configure(1);
    let mut service = audio::Service::new(p.h);
    service.step_ring(&mut p.server, 0, &ring);
    ring.push(&[123; speaker_wire::SAMPLES]);
    service.step_ring(&mut p.server, 1, &ring);
    p.close(false);
    let mut received = Vec::new();
    for ms in 2..42 {
        service.step_ring(&mut p.server, ms, &ring);
        p.poll();
        received.extend(p.received());
        if p.server().state() == tcp::State::Closed {
            break;
        }
    }
    assert_eq!(
        received.len(),
        speaker_wire::HEADER + speaker_wire::SAMPLES * 2
    );
    p.reconnect(7308, |p| service.step_ring(&mut p.server, 50, &ring));
}

#[test]
fn byte_services_admit_a_peer_fin_before_the_first_service_tick() {
    for port in [7300, 7302, 7309] {
        let mut p = Pair::new(port);
        let link = Link::<256, 256>::new();
        let mut client = false;
        let mut guard = access::Guard::new();
        p.send(b"request\n");
        p.close(false);
        assert_eq!(p.server().state(), tcp::State::CloseWait);
        usb_service::step_guarded_at(p.server(), port, &mut client, &link, &mut guard, 0);
        assert!(
            client,
            "port {port} ignored an accepted, half-closed client"
        );
        assert_eq!(link.to_radio.len(), 8);
        assert_eq!(
            p.server().state(),
            tcp::State::CloseWait,
            "FIN overtook input queued for the application on port {port}"
        );
        link.change(&mut 0);
        let mut request = [0; 8];
        assert_eq!(link.to_radio.pop(&mut request), 8);
        assert_eq!(&request, b"request\n");
        link.from_radio.push(b"complete reply\n");
        usb_service::step_guarded_at(p.server(), port, &mut client, &link, &mut guard, 1);
        p.poll();
        assert_eq!(p.received(), b"complete reply\n");
        p.reconnect(port, |p| {
            usb_service::step_guarded_at(p.server(), port, &mut client, &link, &mut guard, 2)
        });
    }
}
