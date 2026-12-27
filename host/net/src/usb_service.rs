//! Shared service byte mover for every host adapter, exercised on the host.
use crate::links::Link;
use core::sync::atomic::Ordering;
use smoltcp::socket::tcp;
/// One client for the service, after the interface arbiter selects it.
pub fn step<const IN: usize, const OUT: usize>(
    s: &mut tcp::Socket<'_>,
    port: u16,
    client: &mut bool,
    link: &Link<IN, OUT>,
) {
    step_guarded(s, port, client, link, &mut crate::access::Guard::new());
}
pub fn step_guarded<const IN: usize, const OUT: usize>(
    s: &mut tcp::Socket<'_>,
    port: u16,
    client: &mut bool,
    link: &Link<IN, OUT>,
    guard: &mut crate::access::Guard,
) {
    step_guarded_at(s, port, client, link, guard, crate::access::now_ms());
}
pub fn step_guarded_at<const IN: usize, const OUT: usize>(
    s: &mut tcp::Socket<'_>,
    port: u16,
    client: &mut bool,
    link: &Link<IN, OUT>,
    guard: &mut crate::access::Guard,
    now_ms: u64,
) {
    let rf = port == crate::links::RF_PORT;
    if cfg!(feature = "guest-ohs") && port == crate::links::CIV_PORT {
        s.abort();
        if *client && link.is_connected() { link.disconnected(); }
        *client = false;
        return;
    }
    if rf
        && (!crate::access::rf_allowed()
            || (*client && crate::links::rf_owner() == crate::links::RF_FILE))
    {
        s.abort();
        *client = false;
        return;
    }
    if !s.is_open() {
        let _ = s.listen(port);
    }
    let up = crate::tcp_close::accepted(s);
    if up && !*client {
        *client = true;
        *guard = crate::access::Guard::new();
    }
    if *client && !s.is_active() {
        *client = false;
        if rf {
            crate::links::rf_release(crate::links::RF_NETWORK);
        } else {
            link.disconnected();
        }
    }
    if !*client {
        if !rf || crate::links::rf_owner() != crate::links::RF_FILE {
            link.from_radio.clear();
        }
        return;
    }

    if !guard.step(s, now_ms) {
        crate::tcp_close::finish(s, true);
        return;
    }
    if rf {
        if crate::links::rf_owner() != crate::links::RF_NETWORK {
            crate::links::rf_claim(crate::links::RF_NETWORK);
        }
    } else if !link.is_connected() {
        link.connected();
    }
    while s.can_recv() && link.to_radio.free() != 0 {
        match s.recv(|b| {
            let n = link.to_radio.push(b);
            (n, n)
        }) {
            Ok(n) if n > 0 => {
                link.bytes_in.fetch_add(n as u32, Ordering::Relaxed);
            }
            _ => break,
        }
    }
    while s.can_send() && !link.from_radio.is_empty() {
        match s.send(|b| {
            let n = link.from_radio.pop(b);
            (n, n)
        }) {
            Ok(n) if n > 0 => {
                link.bytes_out.fetch_add(n as u32, Ordering::Relaxed);
            }
            _ => break,
        }
    }
    // Core 0 may not have consumed this tick's input yet. Keep the session
    // alive until both cross-core queues have drained.
    crate::tcp_close::finish(s, link.to_radio.is_empty() && link.from_radio.is_empty());
}
