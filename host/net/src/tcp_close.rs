//! Complete a peer-initiated close after the application's reply is queued.
//! smoltcp sends queued TCP bytes before FIN and leaves LAST-ACK as soon as
//! the peer ACKs it; the service can then listen again without a timer.
use smoltcp::socket::tcp;

/// A peer may send data and FIN between the handshake and the first service
/// tick. CLOSE-WAIT still owns an accepted connection and unread input.
pub fn accepted(socket: &tcp::Socket<'_>) -> bool {
    matches!(socket.state(), tcp::State::Established | tcp::State::CloseWait)
}

pub fn finish(socket: &mut tcp::Socket<'_>, replies_drained: bool) {
    if socket.state() == tcp::State::CloseWait && !socket.can_recv() && replies_drained {
        socket.close();
    }
}
