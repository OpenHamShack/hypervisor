//! SpyServer (Airspy's free, closed-source server, which fronts Airspy,
//! RTL-SDR and other receivers): **not implemented**, on purpose.
//!
//! The rule for this crate is that a protocol is learnt from a public
//! description or from watching a real server, never from someone else's
//! client source. On 29 December 2026 no public description of SpyServer's
//! wire format could be found: Airspy publishes the server and a client
//! (SDR#) but no protocol document, and the pages that discuss it describe
//! what it does, not its bytes. Every client we know of carries a copy of
//! the same header, through GPL-licensed projects, which are exactly the
//! sources we may not read. Watching traffic does not get round this
//! either: the client speaks first, so there is nothing to watch without a
//! client that already knows the protocol (SDR# on Windows, captured with
//! a packet sniffer, would be the clean way; it needs a Windows machine
//! and is left for later).
//!
//! So this source starts, says plainly that it is not available, and
//! stops. If Airspy ever publishes the protocol, or a clean capture is
//! made, this is where the client goes; `Config` is already in the
//! emulator's settings so nothing else changes then.

use crate::{Ctx, State};

#[derive(Clone, Debug)]
pub struct Config {
    /// "host:port"; SpyServer's usual port is 5555.
    pub address: String,
}

pub(crate) fn run(cfg: Config, ctx: &mut Ctx) {
    ctx.set(|s| {
        s.state = State::Failed;
        s.message = "SpyServer isn't supported yet. Use an rtl_tcp server or a KiwiSDR instead.".into();
        s.detail = format!(
            "{}: no public description of the SpyServer protocol exists, and it is not taken from GPL client code",
            cfg.address
        );
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Config as Src, Source};

    #[test]
    fn says_it_is_not_available_rather_than_pretending() {
        let src = Source::start(Src::SpyServer(Config { address: "192.0.2.1:5555".into() }), 48_000);
        let end = std::time::Instant::now() + std::time::Duration::from_secs(5);
        while src.status().state != State::Failed {
            assert!(std::time::Instant::now() < end);
            std::thread::yield_now();
        }
        assert!(src.status().message.starts_with("SpyServer isn't supported yet."));
    }
}
