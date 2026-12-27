//! The radio's network links, core 0's side: bytes between the rings the
//! network core fills and empties (bcm2710_net::links) and the radio's
//! CI-V port and live receiver (the Board).
//!
//! Core 0 never polls for them. `service` runs from the timer path, which
//! the guest's own timers keep busy (MTU2's UI tick alone is 4,000 events
//! a second), and does real work at most once a millisecond of guest time:
//! a byte of CI-V waits up to 1 ms more than on a real wire, which nothing
//! on a 19200-baud bus notices, and the live receiver's frames are
//! buffered by the bridge already. Each pass moves a bounded amount (RF
//! at most `RF_BUDGET` bytes), so one pass can never hold the guest off
//! its interrupts for long; what is left waits for the next millisecond,
//! and a full ring stops the TCP window on the network core.
                                                                                       #[cfg(feature = "pi400")]                                   use crate::host as bcm2710;
use crate::{guest_ram, radio};
#[cfg(all(feature = "ic705", feature = "pi400"))]
use crate::GuestRam;
use bcm2710::uart;
use bcm2710_net::links::{ADDRESS, CIV, FP, FRAMES_IN, FRAMES_OUT, LINK_MBPS, LOOPS_PER_S, RF};
use parts::fpctl::Fpctl;
use core::sync::atomic::Ordering;
use hv_core::arch;
use hv_core::mmio::Ctx;

#[cfg_attr(feature = "ic705", path = "netlink/stream705.rs")]                                   mod stream;
/// The live receiver's housekeeping (rf.c's tick): 100 ms.
const RF_TICK_NS: u64 = 100_000_000;
/// RF bytes parsed in one pass: about 30 us at the parser's rate, and 4 MB/s
/// at one pass a millisecond, forty times what the bridge sends.
const RF_BUDGET: usize = 4096;

#[cfg(any(feature = "ic7300", feature = "ic7610", feature = "ic9700"))]
#[cfg_attr(all(feature = "ic9700", not(feature = "guest-ohs")), path = "netlink_serial9700.rs")]
#[cfg_attr(feature = "guest-ohs", path = "netlink_ohs.rs")]
#[cfg_attr(feature = "ic7610", path = "netlink_serial7610.rs")]
#[cfg_attr(feature = "ic7300", path = "netlink_serial7300.rs")]
mod serial7300;

pub struct NetLink {
    #[cfg(any(feature = "ic7300", feature = "ic7610", feature = "ic9700"))]
    usb_civ: serial7300::UsbCiv,
    #[cfg(feature = "ether9700")]
    lan: ic9700::lan::Cable,
    /// QEMU's LAN cable: Ethernet ingress lifted out of the RF stream.
    #[cfg(feature = "qemu-lan")]
    lan_rx: parts::rflan::EtherDemux,
    #[cfg(feature = "qemu-lan")]
    lan_status_ns: u64,
    #[cfg(all(feature = "usb-gps", any(feature = "ic705", feature = "ic9700")))]
    gps: gps_impl::State,
    civ_seen: u32,
    #[cfg(feature = "usb-device")]
    gadget_seen: u32,
    boot_civ: rza1::scif::BootObservations,
    rf_seen: u32,
    stream: stream::Stream,
    rf_tick_ns: u64,
    /// Passes that did work, and the host ticks they took.
    pub passes: u64,
    pub ticks: u64,
    pub max_ticks: u64,
    pub rf_bytes: u64,
    pub civ_in: u64,
    pub civ_out: u64, #[cfg(feature = "ic705")]                                   aux: Aux705, #[cfg(all(feature = "ic705", feature = "pi400"))] pub udp: Udp705, // see the end of the file
    /// The fpctl port's protocol state (its own: replies go back in
    /// order to its own client), and bytes popped from the ring that
    /// fpctl has not taken yet (it stops taking while a `hold` or `tap`
    /// holds its reply back).
    fp_seen: u32,
    fp: Fpctl,

    control_fp: Fpctl,
    fp_pending: [u8; 512],
    fp_len: usize,
    pub fp_lines: u64,
}



/// Start the network core, and set up core 0's side.
pub fn start() {
    #[cfg(feature="pi400")] {
        let t=crate::now();let f=hv_core::arch::cntfrq_el0();
        bcm2710_net::progress::starting(t/f*1_000_000+t%f*1_000_000/f);
    }
 #[cfg(all(feature = "rsba1", feature = "ic7610"))] bcm2710_net::rsba1::select_radio(bcm2710_net::rsba1::Radio::Ic7610);
    unsafe {
        crate::guest().net.ptr().write(NetLink {
            #[cfg(feature = "ether9700")]
            lan: ic9700::lan::Cable::new(),
            #[cfg(feature = "qemu-lan")]
            lan_rx: parts::rflan::EtherDemux::new(),
            #[cfg(feature = "qemu-lan")]
            lan_status_ns: 0,
            #[cfg(all(feature = "usb-gps", any(feature = "ic705", feature = "ic9700")))]
            gps: gps_impl::State::new(),
            #[cfg(any(feature = "ic7300", feature = "ic7610", feature = "ic9700"))]
            usb_civ: serial7300::UsbCiv::new(),
            civ_seen: 0,
            #[cfg(feature = "usb-device")]
            gadget_seen: 0,
            boot_civ: rza1::scif::BootObservations::default(),
            rf_seen: 0,
            stream: stream::Stream::new(if cfg!(feature = "deck") { input::deck::for_radio(radio::NAME) } else { None }),
            rf_tick_ns: 0,
            passes: 0,
            ticks: 0,
            max_ticks: 0,
            rf_bytes: 0,
            civ_in: 0,
            civ_out: 0, #[cfg(feature = "ic705")]                                   aux: Aux705::new(), #[cfg(all(feature = "ic705", feature = "pi400"))] udp: Udp705::new(),
            fp_seen: 0,
            fp: Fpctl::receive_only(),

            control_fp: Fpctl::receive_only(),
            fp_pending: [0; 512],
            fp_len: 0,
            fp_lines: 0,
        })
    };
    // The stream controller's key labels in hv's Terminus, and the
    // radio whose table its keys follow.
    #[cfg(feature = "deck")]
    {
        bcm2710_net::usb3::font(crate::terminus::row, crate::terminus::WIDTH, crate::terminus::HEIGHT);
        bcm2710_net::usb3::radio(radio::NAME);
    }
    #[cfg(all(feature = "guest-ohs", feature = "qemu"))]
    {
        crate::qemu_ohs::start();
        unsafe { crate::guest().net.get() }.usb_civ.attached();
    }
    #[cfg(not(all(feature = "guest-ohs", feature = "qemu")))]
    match bcm2710_net::start() {
        Ok(()) => println!("icom-hv: network started on core 3 (CI-V tcp {}, RF tcp {})",
                                  bcm2710_net::links::CIV_PORT, bcm2710_net::links::RF_PORT),
        Err(e) => println!("icom-hv: network not started: {e:?}"),
    }
}

struct ObservedPort<'a> {board:&'a mut radio::board::Board, boot:&'a mut rza1::scif::BootObservations}
impl stream::Port for ObservedPort<'_> {
    fn civ_room(&self)->usize {self.board.civ_room()}
    fn civ_feed(&mut self,data:&[u8])->usize {self.board.civ_feed(data)}
    fn civ_take(&mut self)->Option<u8> {
        let b=self.board.civ_take()?;
        let t=arch::cntpct_el0();self.boot.byte(t,b);
        if self.boot.first_civ_reply_ns.is_some() {crate::boottimes::mark(cardstore::boots::CIV,t);}
        Some(b)
    }
}

struct CivClient {
    #[cfg(feature = "usb-device")]
    gadget: bool,
}

impl stream::Client for CivClient {
    fn read(&self, out: &mut [u8]) -> usize {
        #[cfg(feature = "usb-device")]
        if self.gadget {
            return bcm2710_net::usb_gadget::BRIDGE.to_guest.pop(out);
        }
        CIV.to_radio.pop(out)
    }
    fn room(&self) -> usize {
        #[cfg(feature = "usb-device")]
        if self.gadget { return bcm2710_net::usb_gadget::BRIDGE.from_guest.free(); }
        CIV.from_radio.free()
    }
    fn write(&self, data: &[u8]) -> usize {
        #[cfg(feature = "usb-device")]
        if self.gadget { return bcm2710_net::usb_gadget::BRIDGE.from_guest.push(data); }
        CIV.from_radio.push(data)
    }
}

/// A diagnostic line on the RF return as well as in hv's log ring.
///
/// Under QEMU with guest-ohs, `println!` reaches only the RAM log ring:
/// bcm2711's `uart::putc` skips the UART there (QEMU's serial0 is the RF
/// chardev, and raw text would land in the middle of the RF stream). So a
/// guest restart's `icom-hv: reset-cause:` line, which tools/qemu_lan.py
/// and any RF client were meant to show, reached nobody: on 15 Dec the
/// ohs9700 guest's own WDT reset it every 10-40 s under `OHS_NET=1` and
/// it looked like an unexplained jump to its entry point, until the ring
/// was read out of guest-stopped QEMU memory. Whole lines, pushed from
/// core 0 like every other RF return byte, at a point between the RF
/// records `service` writes; one that does not fit is dropped, never
/// split. Off QEMU the line already goes out on the UART.
#[cfg(all(feature = "qemu", feature = "guest-ohs"))]
pub fn rf_line(args: core::fmt::Arguments) {
    use core::fmt::Write;
    let mut line = parts::fpctl::Reply::new();
    let _ = line.write_fmt(args);
    let _ = line.write_str("\n");
    let text = &line.as_str()[2..]; // past Reply's leading "ok"
    if text.ends_with('\n') && RF.from_radio.free() >= text.len() {
        RF.from_radio.push(text.as_bytes());
    }
}

/// Only the radio restarted: core 3, its TCP sessions and the rings carry
/// on. Re-arm core 0's guest-time state before the new clock starts at 0.
/// Keeping a partial mux reply would block all later commands indefinitely.
pub fn restart() {
    let n = unsafe { crate::guest().net.get() };
    // The board was recreated. Deliver the latest fix again even if USB
    // has published nothing since the reset; other guests retain their cursors.
    #[cfg(all(feature = "usb-gps", any(feature = "ic705", feature = "ic9700")))]
    { n.gps = gps_impl::State::new(); }
    #[cfg(feature = "ether9700")]
    n.lan.restart();
    n.stream.restart();
    n.boot_civ=rza1::scif::BootObservations::default();
    n.rf_tick_ns = 0;
    #[cfg(feature = "ic9700")]
    { n.rf_seen = 0; }
    n.fp.reset();
    n.fp_len = 0;
    #[cfg(feature = "deck")]
    {
        let page = input::deck::PAGE.load(Ordering::Acquire);
        for state in &input::deck::STATE {
            state.store(input::deck::state_word(page, None), Ordering::Release);
        }
    }
}

/// From the timer path, after the board's deadlines.
pub fn service(board: &mut radio::board::Board, ctx: &Ctx) {
    #[cfg(all(feature = "guest-ohs", feature = "qemu"))]
    crate::qemu_ohs::poll();
    #[cfg(all(feature = "ic7300", feature = "usb-key"))]
    if let Some([tip, ring]) = bcm2710_net::key_input::take(bcm2711::micros()) {
        board.parts.keyjack.usb(tip, ring);
        board.apply_lines(ctx, &mut guest_ram());
    }
    let n = unsafe { crate::guest().net.get() };
    if !n.stream.due(ctx.now_ns) {
        return;
    }
    let t0 = arch::cntpct_el0(); #[cfg(feature="usb-gps")] gps_tick(n,board,ctx);
    let mem = &mut guest_ram();
    #[cfg(feature = "ether9700")]
    lan9700::service(&mut n.lan, board, mem);
    let mut buf = [0u8; RF_BUDGET];

    // CI-V: no session state in the radio, only bytes. A new client starts
    // with nothing of the last one's (Link::change skips it).
    let change = CIV.change(&mut n.civ_seen);
    #[cfg(feature = "ic7300")]
    if change.gone || change.came { board.serial_session(ic7300::serial::Port::Remote); }
    #[cfg(feature = "ic7610")]
    if change.gone || change.came { board.serial_session(ic7610::serial::Port::Remote); }
    #[cfg(not(any(feature = "ic7300", feature = "ic7610")))]
    let _ = change;
    #[cfg(feature = "usb-device")]
    {
        let bridge = &bcm2710_net::usb_gadget::BRIDGE;
        if bridge.change(&mut n.gadget_seen) {
            // Drop any partial frame/deck reply belonging to the old transport.
            n.stream.restart();
            CIV.to_radio.clear();
        }
        // USB has exclusive CI-V ownership while configured. TCP commands
        // received during that session must never be replayed on unplug.
        if bridge.active() { CIV.to_radio.clear(); }
    }
    let page = input::deck::PAGE.load(Ordering::Acquire).min(input::deck::PAGES as u8 - 1);
    #[cfg(feature = "pi400")]
    n.stream.receiver_reads(bcm2710_net::links::rf_owner() == bcm2710_net::links::RF_FILE);
    #[cfg(feature = "guest-ohs")]
    let (sent, received) = (0, 0);
    #[cfg(not(feature = "guest-ohs"))]
    let (sent, received) = n.stream.service(&mut ObservedPort {board,boot:&mut n.boot_civ}, &CivClient {
        #[cfg(feature = "usb-device")]
        gadget: bcm2710_net::usb_gadget::BRIDGE.active(),
    }, ctx.now_ns, page, &mut buf,
        &mut |key, on| input::deck::STATE[key].store(input::deck::state_word(page, on), Ordering::Release));
    #[cfg(feature = "pi400")]
    {
        #[cfg(not(feature = "guest-ohs"))]
        let (hz, mode) = n.stream.tuning();
        #[cfg(feature = "guest-ohs")]
        let (hz, mode) = radio::receiver_words::tuning(&board.parts, 0)
            .map_or((Some(0), Some(255)), |(h, m)| (Some(h), Some(m)));
        #[cfg(feature = "ic9700")]
        let (hz, mode) = {
            radio::receiver_words::tuning(&board.parts, 0)
                .map_or((hz, mode), |(h, m)| (Some(h), Some(m)))
        };
        if let Some(hz) = hz { bcm2710_net::links::IQ_HZ.store(hz, Ordering::Release); }
        if let Some(mode) = mode { bcm2710_net::links::IQ_MODE.store(mode as u32, Ordering::Release); }
        let mut name = [0; 64];
        let count = bcm2710_net::ctl::RADIO.get(&mut name);
        let name = core::str::from_utf8(&name[..count]).unwrap_or("");
        bcm2710_net::links::IQ_IC9700.store(name.eq_ignore_ascii_case("IC-9700") || name == "ic9700", Ordering::Release);
        #[cfg(feature = "ic9700")]
        bcm2710_net::links::IQ_IF_WIDTH.store(radio::receiver_words::resolved_if_width(&board.parts, 0), Ordering::Release);
        #[cfg(feature = "ic9700")]
        bcm2710_net::links::IQ_FRONTEND.store(radio::receiver_words::frontend_controls(&board.parts, 0), Ordering::Release);
        #[cfg(feature = "ic9700")]
        if let Some(c) = radio::receiver_words::dsp_controls(&board.parts.fpga, 0) {
            bcm2710_net::links::IQ_RX_DSP.publish(c);
        }
        bcm2710_net::links::IQ_IC7300.store(bcm2710_net::rf_status::ic7300_receive_model(name), Ordering::Release);
        #[cfg(not(feature = "ic7300"))]
        {
            bcm2710_net::links::IQ_CALIBRATION.store(bcm2710_net::rf_status::calibration(name) as u32, Ordering::Release);
            #[cfg(feature = "ic9700")]
            bcm2710_net::rf_status::LEVEL_DBM10.store(board.rf.level_dbm10, Ordering::Release);
        }
        #[cfg(feature = "ic7300")]
        {
            bcm2710_net::links::IQ_SCOPE_OFFSET.store(board.parts.fpga.display_offset_hz() as u32, Ordering::Release);
            bcm2710_net::links::IQ_CW_PITCH.store(radio::dsp_audio::cw_pitch_hz(board.parts.dsp.p(0x41)) as u32, Ordering::Release);
            bcm2710_net::links::IQ_SCOPE_SPAN.store(board.parts.fpga.half_span_hz() * 2, Ordering::Release);
        } #[cfg(feature = "ic9700")] publish_9700_scope(board, hz);
    }
    #[cfg(any(feature = "ic7300", feature = "ic7610", feature = "ic9700"))]
    #[cfg(feature = "test-txcheck")] crate::txcheck::context(ctx.now_ns);
    n.usb_civ.service(board, &bcm2710_net::links::USB_CIV, &mut buf);
    // Paced draining needs a tick regardless of bandtrace activity itself
    // (otherwise a backlog queued just before the last write/mark never
    // finishes draining): this net service runs every main-loop iteration.
    #[cfg(feature = "test-ic9700-bandtrace")] crate::bandtrace::poll();
    #[cfg(feature = "test-periph-window")] crate::periph_window::poll();
    #[cfg(feature = "test-dma4-rearm")] crate::dma4_rearm::poll();
    #[cfg(feature = "test-f9aleave")] crate::f9aleave::poll();
    #[cfg(feature = "test-handover-census")] crate::handover_census::poll();
    #[cfg(feature = "test-ramwatch")] crate::ramwatch::poll();
    #[cfg(feature = "test-regcat")] crate::regcat::poll();
    #[cfg(feature = "test-vgcap")] crate::vgcap::poll();
    n.civ_in += sent;
    n.civ_out += received; #[cfg(feature = "ic705")]                                   n.aux.service(board, &bcm2710_net::aux705::LINK, &mut buf);

    #[cfg(feature = "ic705")] { use core::sync::atomic::Ordering; bcm2710_net::links::IQ_SCOPE_OFFSET.store(board.parts.ifdsp.display_scope_offset_hz() as u32, Ordering::Release); bcm2710_net::links::IQ_SCOPE_SPAN.store(((board.parts.ifdsp.scope_word >> 8) & 0x3ff).max(1) * 1000, Ordering::Release); } // The live receiver.
    let c = RF.change(&mut n.rf_seen);
    if c.gone {
        board.rf_disconnect();
        #[cfg(all(feature = "ic9700", not(any(feature = "ether9700", feature = "qemu-lan"))))]
        board.lan_partner(false);
    }
    if c.came {
        board.rf_connect();

        // The RF network owner determines the virtual LAN cable state.
        #[cfg(all(feature = "ic9700", not(any(feature = "ether9700", feature = "qemu-lan"))))]
        board.lan_partner(bcm2710_net::links::rf_owner() == bcm2710_net::links::RF_NETWORK);
        // QEMU's PL011 is "connected" from start(), with or without a
        // peer, so the cable is simply plugged in for the whole run: a
        // DHCP client that starts before tools/qemu_lan.py attaches just
        // retries, as it would behind a switch that is still booting.
        #[cfg(feature = "qemu-lan")]
        {
            board.lan_partner(true);
            n.lan_rx.reset();
        }
    }

    let got = RF.receive(&mut buf);

    // Ethernet frames ride the RF stream as `E` frames (parts::rflan);
    // the RF parser sees the rest of the stream byte for byte.
    #[cfg(feature = "qemu-lan")]
    let (mut buf, got) = {
        let mut rf = [0u8; RF_BUDGET + 8];
        let k = n.lan_rx.push(&buf[..got], &mut rf, &mut |frame| { board.lan_feed(frame, mem); });
        (rf, k)
    };

    if got > 0 {
        board.rf_feed(ctx, &buf[..got], mem);
        n.rf_bytes += got as u64;
    }
    if ctx.now_ns >= n.rf_tick_ns {
        n.rf_tick_ns = ctx.now_ns + RF_TICK_NS;
        // The speaker plays to HDMI or the network whenever it has a sink
        // for it, which keeps the bridge's receiver as the scope's
        // sweeps do.
        #[cfg(not(any(feature = "ic7300", feature = "ic9700")))]
        let listening = board.listening();
        #[cfg(feature = "ic7300")]
        let listening = board.parts.dsp.audio.listening();
        #[cfg(feature = "ic9700")]
        let listening = board.parts.audio.listening();
        board.rf_tick(ctx, mem, listening);
        #[cfg(feature = "test-scope-pub")]
        scope_pub(ctx.now_ns, board, n.rf_bytes);
    }
    // Once a second on the RF return: the cable as hv sees it, which
    // tools/qemu_lan.py logs when it changes (the guest's `net` gives the
    // other side). Not on the Pi; its LAN has its own status.
    #[cfg(feature = "qemu-lan")]
    if ctx.now_ns >= n.lan_status_ns {
        n.lan_status_ns = ctx.now_ns + 1_000_000_000;
        use core::fmt::Write;
        let mut line = parts::fpctl::Reply::new();
        let rx = board.lan_rx_feed_debug();
        let _ = write!(line, "lan link={} mdio={}/{} tx={} rx={} dropped={} last_rx={:?}\n",
            board.parts.phy.regs.link_up() as u8, board.parts.phy.smi.reads, board.parts.phy.smi.writes,
            board.soc.dev.ether.tx_frames, n.lan_rx.frames, n.lan_rx.dropped, rx.result);
        let text = &line.as_str()[2..]; // past Reply's leading "ok"
        if RF.from_radio.free() >= text.len() { RF.from_radio.push(text.as_bytes()); }
    }
    let mut k = 0;
    while k < buf.len().min(RF.from_radio.free()) {
        let Some(b) = board.rf_out_take() else { break };
        buf[k] = b;
        k += 1;
    }
    RF.from_radio.push(&buf[..k]);
    #[cfg(all(feature = "guest-ohs", feature = "qemu", not(feature = "qemu-sd")))]
    crate::qemu_ohs::pace(ctx.now_ns, n.rf_bytes);
    // The network RF session also carries a receive-only virtual LAN
    // cable. Whole records only; a slow capture client never stalls the
    // guest or turns Ethernet input into an RF transmit request.
    #[cfg(all(feature = "ic9700", not(feature = "ether9700")))]
    if RF.is_connected() && (cfg!(feature = "qemu-lan") || bcm2710_net::links::rf_owner() == bcm2710_net::links::RF_NETWORK) {
        let mut packet = [0; 1536];
        for _ in 0..4 {
            if RF.from_radio.free() < 9 + 1536 * 2 + 1 { break; }
            let n = board.lan_take(&mut packet);
            if n == 0 { break; }
            if let Some(n) = parts::rflink::ethernet_line(&packet[..n], &mut buf) {
                RF.from_radio.push(&buf[..n]);
            }
        }
    }

    #[cfg(all(feature = "ic705", feature = "pi400"))] udp705(&mut n.udp, board, ctx, mem); // The front-panel protocol, through core 0's fpctl like the pointer's
    // gestures: icom-emu's clients (fp.py, webpanel.py) against the Pi.
    let c = FP.change(&mut n.fp_seen);
    if c.gone || c.came {
        #[cfg(feature = "ic7300")]
        board.parts.keyjack.disconnect();
        n.fp.reset();
        n.fp_len = 0;
    }
    if n.fp_len == 0 {
        #[cfg(feature = "ic7300")]
        { n.fp_len = FP.to_radio.pop(&mut n.fp_pending[..128]); }
        #[cfg(not(feature = "ic7300"))]
        { n.fp_len = FP.to_radio.pop(&mut n.fp_pending); }
    }
    let mut lines = 0u64;
    {
        let NetLink { fp, fp_pending, fp_len, .. } = &mut *n;
        let mut panel = board.panel();
        let mut reply = |r: &str| {
            // A reply that does not fit is cut: the ring holds 4 KB and a
            // client reads as it goes, so this is a client that stopped.
            if FP.from_radio.free() > r.len() {
                FP.from_radio.push(r.as_bytes());
                FP.from_radio.push(b"\n");
            }
            lines += 1;
        };
        // `radio` and `card` lines are the hypervisor's, not the front
        // panel's (crates/cardstore command.rs): answered here, in their
        // turn among fpctl's lines, and fpctl is never shown them. Only
        // while fpctl owes no late reply, so replies stay in order.
        #[cfg(not(feature = "card"))]
        let upto = *fp_len;
        #[cfg(feature = "card")]
        let upto;
        #[cfg(feature = "card")]
        loop {
            match cardstore::command::first_ours(&fp_pending[..*fp_len]) {
                Some((0, end)) if !fp.waiting() => {
                    let text = core::str::from_utf8(&fp_pending[..end]).unwrap_or("").trim_end();
                    let mut r = cardstore::picker::Line::new();
                    crate::card::line(text, &mut r);
                    reply(r.as_str());
                    fp_pending.copy_within(end..*fp_len, 0);
                    *fp_len -= end;
                }
                Some((start, _)) => {
                    upto = start;
                    break;
                }
                None => {
                    upto = *fp_len;
                    break;
                }
            }
        }
        let took = fp.input(ctx.now_ns, &mut panel, &fp_pending[..upto], &mut reply);
        fp_pending.copy_within(took..*fp_len, 0);
        *fp_len -= took;
        fp.step(ctx.now_ns, &mut panel, &mut reply);
    }
    n.fp_lines += lines;
    // Independent parser: TCP 7302 cannot consume a control-port reply.
    // Always service release timers, even after a control client disconnects.

    {
        let mut panel = board.panel();
        bcm2710_net::panel::CONTROL.service(&mut n.control_fp, ctx.now_ns, &mut panel);
    }
    // POWER is a line into the CPU, not a report bit.
    board.apply_lines(ctx, mem);

    let dt = arch::cntpct_el0() - t0;
    n.passes += 1;
    n.ticks += dt;
    n.max_ticks = n.max_ticks.max(dt);
}

/// Non-urgent host status: publish at housekeeping cadence, rather than
/// scanning the radio name/calibration table on each 1 ms CI-V/RF pass.
#[cfg(all(feature = "ic7300", feature = "pi400"))]
pub fn status(board: &radio::board::Board) {
    let mut name = [0; 64];
    let count = bcm2710_net::ctl::RADIO.get(&mut name);
    let name = core::str::from_utf8(&name[..count]).unwrap_or("");
    bcm2710_net::links::IQ_CALIBRATION.store(bcm2710_net::rf_status::calibration(name) as u32, Ordering::Release);
    bcm2710_net::rf_status::LEVEL_DBM10.store(board.rf.level_dbm10, Ordering::Release);
}

/// The network's state in a line, for the reports.
pub fn report(board: &radio::board::Board, freq: u64) {
    let n = unsafe { crate::guest().net.get() };
    #[cfg(feature = "ether9700")]
    println!("icom-hv: 9700 LAN: {} offered to guest, {} sent, {} refused, {} dropped; PHY {}",
        n.lan.received, n.lan.sent, n.lan.refused, n.lan.dropped, board.parts.phy.regs.link_up());
    let a = ADDRESS.load(Ordering::Relaxed).to_be_bytes();
    println!(
        "icom-hv: net: {}.{}.{}.{}, link {} Mb/s, frames {} in {} out, core 3 at {} loops/s; CI-V {} B in {} B out ({} clients); \
         RF {} B in ({} clients); fpctl {} B in, {} replies ({} clients); core 0: {} passes, {} us in all, longest {} us",
        a[0], a[1], a[2], a[3], LINK_MBPS.load(Ordering::Relaxed),
        FRAMES_IN.load(Ordering::Relaxed), FRAMES_OUT.load(Ordering::Relaxed), LOOPS_PER_S.load(Ordering::Relaxed),
        n.civ_in, n.civ_out, CIV.clients.load(Ordering::Relaxed),
        n.rf_bytes, RF.clients.load(Ordering::Relaxed),
        FP.bytes_in.load(Ordering::Relaxed), n.fp_lines, FP.clients.load(Ordering::Relaxed),
        n.passes, n.ticks * 1_000_000 / freq, n.max_ticks * 1_000_000 / freq,
    );
    // The IC-705 has no receiver model behind tcp 7301 yet.
    #[cfg(any(feature = "ic705", feature = "ic7610"))]
    let _ = board; #[cfg(all(feature = "ic705", feature = "pi400"))] n.udp.report(board);
    #[cfg(feature = "ic9700")]
    {
        let rf = &board.rf;
        println!(
            "icom-hv: net: RF {} frames ({} bad), live {}, VFO {} Hz, level {} dBm/10, audio {} samples at {} Hz",
            rf.frames, rf.bad, rf.is_live(), rf.vfo_hz, rf.level_dbm10, rf.samples, rf.rate(),
        );
    }
    // The IC-7300's live receiver is its own model (radios/ic7300/src/rf.rs).
    #[cfg(feature = "ic7300")]
    {
        let rf = &board.rf;
        let au = &board.rf_audio;
        println!(
            "icom-hv: net: RF {} frames ({} bad), live {}, VFO {} Hz, level {} dBm/10, audio {} samples at {} Hz (peak {})",
            rf.frames, rf.bad, rf.is_live(), rf.vfo_hz, rf.level_dbm10, au.samples, au.rate, au.peak,
        );
    }
}

// ---- the IC-705's WLAN datagrams (bcm2710_net::guest_udp) -----------------
//
// Down here, and called from lines that were there already, because hv's
// panic messages carry line numbers: a moved line in this file changes
// every image that compiles it (tools/standalone_hashes.sh), and the other
// radios' images must not change for the IC-705's network.

#[cfg(all(feature = "ic705", feature = "pi400"))]
#[path = "netlink_udp705.rs"]
mod udp705_impl;
#[cfg(all(feature = "ic705", feature = "pi400"))]
use udp705_impl::{Udp705, service as udp705};

// USB CDC port B uses the existing timer pass, outside the CI-V mux.
#[cfg(feature = "ic705")]
#[path = "netlink_aux705.rs"]
mod aux705_impl;
#[cfg(feature = "ic705")]
use aux705_impl::Aux705;

#[cfg(feature="usb-gps")]
fn gps_tick(n:&mut NetLink,board:&mut radio::board::Board,ctx:&Ctx) {
    #[cfg(any(feature="ic705",feature="ic9700"))]
    {
        if let Some(s)=n.gps.snapshot(&bcm2710_net::gps::LIVE) {
            let host=bcm2711::micros();
            #[cfg(feature="ic705")] board.parts.gnss.set_live(ctx.now_ns,host,s);
            #[cfg(feature="ic9700")] board.set_gps(ctx.now_ns,host,s);
        }
    }
    #[cfg(feature="ic9700")]
    {
        let stream=&bcm2710_net::gps::NMEA;
        let mut bytes=[0;256];let room=board.gps_room().min(bytes.len());
        let count=n.gps.raw(stream,&mut bytes[..room]);
        if count>0 {board.gps_feed(ctx,&mut guest_ram(),&bytes[..count]);}
        let feed = match board.gps.feed_state() { "off"=>1, "no-device"=>2, _=>3 };
        bcm2710_net::gps::DATA_FEED.store(feed,Ordering::Release);
    }
    #[cfg(not(feature="ic9700"))] bcm2710_net::gps::NMEA.to_radio.clear();
    #[cfg(not(any(feature="ic705",feature="ic9700")))] let _=(n,board,ctx);
}

#[cfg(all(feature = "usb-gps", any(feature = "ic705", feature = "ic9700")))]
#[path = "netlink_gps.rs"]
mod gps_impl;

// Keep optional adapters here so existing profiles retain their panic locations.
#[cfg(all(feature = "ic9700", feature = "pi400"))]
fn publish_9700_scope(board: &radio::board::Board, hz: Option<u64>) {
    let scope = &board.parts.fpga.scopes[0];
    bcm2710_net::links::IQ_SCOPE_OFFSET.store(
        (scope.display_centre_hz() - hz.map(|h| h as i64).unwrap_or(scope.display_centre_hz())) as u32,
        Ordering::Release,
    );
    bcm2710_net::links::IQ_SCOPE_SPAN.store(
        if scope.regs[2] > 0 { scope.span_hz() } else { 0 }, Ordering::Release,
    );
}

#[cfg(feature = "ether9700")]
#[path = "netlink_ether9700.rs"]
mod lan9700;

/// TEST ONLY (fw_try --test-scope-pub): once a second, why scope unit 0 is or
/// is not publishing - the RF tick and source (bytes, live, spectra handed to
/// receive.rs), each adc_routing::available guard for MAIN, and the unit's
/// registers, status and rows - as one `sp:` line. Written for OHS M1 643,
/// whose scope never left status 0x203 (11 Dec 2026). Observes only.
#[cfg(feature = "test-scope-pub")]
fn scope_pub(now: u64, board: &radio::board::Board, rf_bytes: u64) {
    use core::sync::atomic::AtomicU64;
    static NEXT: AtomicU64 = AtomicU64::new(0);
    static TICKS: AtomicU64 = AtomicU64::new(0);
    let ticks = TICKS.fetch_add(1, Ordering::Relaxed) + 1;
    if now < NEXT.load(Ordering::Relaxed) { return; }
    NEXT.store(now + 1_000_000_000, Ordering::Relaxed);
    TICKS.store(0, Ordering::Relaxed);
    let f = &board.parts.fpga;
    let r = &radio::adc_routing::selected;
    let tuned = [f.rf_tuned(0), f.rf_tuned(1)];
    let s = &f.scopes[0];
    println!("sp: t_ms={} rf_ticks={} rf_bytes={} rf_frames={} live={} spectra={}/{} avail0={} commits={} \
              tuning_seen={} tuned={:?}/{:?} paths={:?} sel0={:?} alloc0={:?} \
              scope0 regs={:08x}/{:x}/{:x}/{:08x} enabled={} status={:08x} rows={} dma={}",
             now / 1_000_000, ticks, rf_bytes, board.rf.frames, board.rf.is_live(), f.spectra[0], f.spectra[1],
             radio::adc_routing::available(f, 0), f.parameters.commits, f.rf_tuning_seen(),
             tuned[0], tuned[1], f.receive_paths, r(f, 0), radio::adc_routing::allocation(tuned)[0],
             s.regs[0], s.regs[1], s.regs[2], s.regs[3], s.enabled(), s.status(), s.rows, s.dma_bytes);
}
