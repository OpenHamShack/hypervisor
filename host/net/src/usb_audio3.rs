//! Core 3 owns this state. The host-tested discovery and UAC1 machines
//! do all USB work; this module joins them to the radio's PCM and log.
use crate::{usb_audio as shared, usb3::X};
use bcm2711::uart::print_line;
use core::sync::atomic::Ordering::Relaxed;
use vl805::{
    audio::{Player, Progress},
    audio_tree::{Discovery, Event},
    tree::Addressed,
};

static mut CONTROL_GENERATION: u32 = u32::MAX;
static mut GENERATION: u32 = 0;
static mut DISCOVERY: Discovery = Discovery::new();
static mut WAITING: [Option<Addressed>; vl805::xhci::SLOTS] = [None; vl805::xhci::SLOTS];
static mut PROBE: Option<(Addressed, Player)> = None;
static mut IDENTITY: Option<vl805::audio_identity::Reader> = None;
// Park an unconfigured player while other classes continue discovery.
static mut AWAITING: Option<(Addressed, Player)> = None;
#[cfg(feature = "usb-audio-diag")]
static mut DIAG_SEQUENCE: u32 = 0;
static mut PLAYING: Option<(Addressed, Player)> = None;
static mut SOURCE: shared::Source = shared::Source::new();

pub(crate) fn release(slot: u8) {
    unsafe {
        (&mut *(&raw mut DISCOVERY)).release(slot);
    }
}
pub(crate) fn claim(d: Addressed) -> bool {
    #[cfg(feature = "usb-eth")]
    if bcm2710_usb::axge_async::Kind::claims(d.descriptor.vendor, d.descriptor.product).is_some() {
        return false;
    }
    if ![0, 1, 2, 0x0a, 0xef].contains(&d.descriptor.class) {
        return false;
    }
    let waiting = unsafe { &mut *(&raw mut WAITING) };
    if let Some(free) = waiting.iter_mut().find(|s| s.is_none()) {
        *free = Some(d);
    } else {
        release(d.slot);
    }
    true
}
pub(crate) fn gone(slot: u8) {
    crate::usb_speakers::gone(slot);
    unsafe {
        if (&*(&raw const AWAITING)).as_ref().is_some_and(|(d,_)| d.slot == slot) { AWAITING = None; }
        if (&*(&raw const PROBE)).as_ref().is_some_and(|(d,_)| d.slot == slot) { IDENTITY = None; }
    }
    let (probe, playing, waiting) = unsafe {
        (
            &mut *(&raw mut PROBE),
            &mut *(&raw mut PLAYING),
            &mut *(&raw mut WAITING),
        )
    };
    waiting
        .iter_mut()
        .filter(|d| d.is_some_and(|d| d.slot == slot))
        .for_each(|d| *d = None);
    if probe.as_ref().is_some_and(|(d, _)| d.slot == slot) {
        *probe = None;
    }
    if playing.as_ref().is_some_and(|(d, _)| d.slot == slot) {
        *playing = None;
        shared::STATE.store(0, Relaxed);
        shared::reset_pacing();
        print_line(format_args!("usb-audio: unplugged"));
    }
}
pub(crate) fn step(x: &mut X) -> Option<Event> {
    let (discovery, probe, playing, waiting) = unsafe {
        (
            &mut *(&raw mut DISCOVERY),
            &mut *(&raw mut PROBE),
            &mut *(&raw mut PLAYING),
            &mut *(&raw mut WAITING),
        )
    };
    let generation = shared::RESTART.load(Relaxed);
    let awaiting = unsafe { &mut *(&raw mut AWAITING) };
    let identity = unsafe { &mut *(&raw mut IDENTITY) };
    if unsafe { GENERATION } != generation {
        unsafe {
            GENERATION = generation;
        }
        discovery.retry_failed();
        for (d, _) in playing.iter().chain(probe.iter()).chain(awaiting.iter()) {
            crate::usb_speakers::gone(d.slot);
            discovery.retry(d.slot);
        }
        // Retain DMA ownership in xHCI until discovery finishes Disable Slot.
        *playing = None;
        *probe = None;
        *awaiting = None;
        *identity = None;
        shared::STATE.store(1, Relaxed);
        shared::reset_pacing();
        print_line(format_args!("usb-audio: restarting {}", shared::Settings));
    }
    let options = shared::Options::from_bits(shared::OPTIONS.load(Relaxed));
    x.audio_tt_guard(options.tt_guard);
    discovery.recover_audio_port(options.recover_port);
    let source = unsafe { &mut *(&raw mut SOURCE) };
    let tone_hz = shared::TONE_HZ.load(Relaxed);
    let stereo = shared::STEREO.load(Relaxed);
    if playing.is_none() || tone_hz != 0 {
        let n = if stereo { source.discard(&shared::CODEC) }
            else { source.discard(&shared::SPEAKER) };
        shared::TRIMMED.fetch_add(n as u32, Relaxed);
    }
    let mut sample = || {
        if stereo { source.frame(&shared::CODEC) }
        else { source.sample(&shared::SPEAKER).map(|v| [v; 2]) }
    };
    // Check the exact stored grant before every replenishment. Revoke stops
    // queuing immediately; Disable Slot fences already submitted DMA.
    if playing.as_ref().is_some_and(|(d,_)| !crate::usb_speakers::allowed(d.slot)) {
        discovery.release(playing.as_ref().unwrap().0.slot);
        *playing = None;
        shared::STATE.store(3, Relaxed);
        shared::reset_pacing();
        print_line(format_args!("usb-audio: refused: USB speaker confirmation revoked"));
    }
    if let Some((d, p)) = playing.as_mut() {
        let _ = p.set_tone(tone_hz);
        let control_serial = shared::CONTROL_SERIAL.load(Relaxed);
        if unsafe { CONTROL_GENERATION } != control_serial {
            let volume = shared::VOLUME.load(Relaxed);
            if volume <= 100 { let _ = p.controls.request_volume(volume as u8); }
            let mute = shared::MUTE.load(Relaxed);
            if mute <= 1 { p.controls.request_mute(mute != 0); }
            unsafe { CONTROL_GENERATION = control_serial; }
        }
        let progress = p.step_stereo_observed(x, &mut sample, Some(&shared::TAP));
        shared::features::publish(&p.controls, control_serial);
        shared::CPS.store(p.completions_per_second, Relaxed);
        shared::QUEUED.store(p.queued_frames as u32, Relaxed);
        shared::UNDERRUNS.store(p.pcm.underruns as u32, Relaxed);
        shared::FEEDBACK.store(p.feedback_q16(), Relaxed);
        #[cfg(feature = "usb-audio-diag")]
        {
            use shared::diag as d;
            let v = p.diagnostics;
            d::EP_CONFIGURED.store(v.ep_configured as u32, Relaxed);
            d::EP.store(v.ep_state as u32, Relaxed);
            d::MUTE.store(v.mute as u32, Relaxed);
            d::MUTE_OK.store(v.mute_ok, Relaxed);
            d::MUTE_TIMEOUT.store(v.mute_timeout, Relaxed);
            d::MUTE_ERROR.store(v.mute_error, Relaxed);
            let iso = x.isoch_diagnostics(0);
            d::ASAP.store(iso.asap, Relaxed);
            let frames = iso.frames;
            for (a, b) in d::FRAMES.iter().zip(frames) {
                a.store(b, Relaxed);
            }
            if unsafe { DIAG_SEQUENCE } != v.sequence {
                unsafe {
                    DIAG_SEQUENCE = v.sequence;
                }
                print_line(format_args!("usb-audio: diag {}{}", shared::Pacing, d::Info));
            }
        }
        if let Progress::Failed(e) = progress {
            discovery.release(d.slot);
            print_line(format_args!(
                "usb-audio: playback stopped ({})",
                e.describe()
            ));
            *playing = None;
            shared::STATE.store(3, Relaxed);
            shared::reset_pacing();
        } else {
            shared::PACKETS.store(p.packets as u32, Relaxed);
            shared::UNDER.store(p.underruns as u32, Relaxed);
            shared::SILENCE.store(p.pcm.missing as u32, Relaxed);
            shared::MISSED.store(p.missed as u32, Relaxed);
        }
    }
    if probe.is_none() {
        if awaiting.as_ref().is_some_and(|(d,_)| {
            crate::usb_speakers::view().is_some_and(|v| v.status == crate::usb_speakers::Status::Confirmed)
                && crate::usb_speakers::allowed(d.slot)
        }) {
            *probe = awaiting.take();
            probe.as_mut().unwrap().1.start();
        }
    }
    if probe.is_none() {
        if let Some(d) = waiting.iter_mut().find_map(Option::take) {
            let mut player = Player::new(d.slot, d.speed, d.descriptor.configurations);
            player.options = options;
            *probe = Some((d, player));
            if playing.is_none() {
                shared::STATE.store(1, Relaxed);
            }
        }
    }
    // A grant can also be revoked during the asynchronous endpoint setup.
    if probe.as_ref().is_some_and(|(d,_)| crate::usb_speakers::view()
        .is_some_and(|v| v.slot == d.slot)
        && !crate::usb_speakers::allowed(d.slot)) {
        discovery.release(probe.as_ref().unwrap().0.slot);
        *probe = None;
        *identity = None;
    }
    if let (Some((d,p)), Some(reader)) = (probe.as_mut(), identity.as_mut()) {
        match reader.step(x,d.slot) {
            Some(Ok(())) => {
                let name = core::str::from_utf8(&reader.name[..reader.name_len]).unwrap_or("USB Audio");
                crate::usb_speakers::attach(d.slot, if name.is_empty() {"USB Audio"} else {name},
                    &reader.serial[..reader.serial_len], d.descriptor.vendor, d.descriptor.product,
                    discovery.port_path(*d), p.radio_composite());
                let v = crate::usb_speakers::view().unwrap();
                // Log the central refusal once while pending, not every poll.
                let _ = crate::usb_speakers::allowed(d.slot);
                print_line(format_args!("usb-audio: {}", crate::usb_speakers::Info));
                shared::STATE.store(if v.status == crate::usb_speakers::Status::Pending {4} else {3}, Relaxed);
                *awaiting = probe.take();
                *identity = None;
            }
            Some(Err(e)) => {
                crate::usb_speakers::attach(d.slot,"USB Audio (identity unreadable)",&[],
                    d.descriptor.vendor,d.descriptor.product,None,true);
                print_line(format_args!("usb-audio: refused: identity unreadable ({})",e.describe()));
                shared::STATE.store(3,Relaxed);
                *awaiting = probe.take();
                *identity = None;
            }
            None => {}
        }
    }
    if let Some((d, p)) = probe.as_mut().filter(|_| identity.is_none()) {
        match p.step_stereo_observed(x, &mut sample, None) {
            Progress::Selected(_) if playing.is_some() || awaiting.is_some() => {
                discovery.release(d.slot);
                *probe = None;
            }
            Progress::Selected(_) => {
                if p.radio_composite() || d.descriptor.vendor == 0x0c26 {
                    crate::usb_speakers::attach(d.slot,"USB Audio",&[],d.descriptor.vendor,
                        d.descriptor.product,discovery.port_path(*d),true);
                    let _ = crate::usb_speakers::allowed(d.slot);
                    shared::STATE.store(3, Relaxed);
                    print_line(format_args!("usb-audio: refused: radio-like device; no prompt"));
                    *awaiting = probe.take();
                } else {
                    *identity = Some(vl805::audio_identity::Reader::new(d.descriptor));
                }
            },
            Progress::Ready(f) => {
                let name = if d.descriptor.vendor == 0x0d8c {
                    "C-Media USB Audio"
                } else {
                    "USB Audio"
                };
                print_line(format_args!(
                    "usb-audio: {name} {:04x}:{:04x}, {} Hz s16 {}ch (interface {} alt {})",
                    d.descriptor.vendor,
                    d.descriptor.product,
                    f.rate,
                    f.channels,
                    f.interface,
                    f.alternate
                ));
                shared::DEVICE.store(
                    (d.descriptor.vendor as u32) << 16 | d.descriptor.product as u32,
                    Relaxed,
                );
                shared::RATE.store(f.rate, Relaxed);
                shared::CHANNELS.store(f.channels as u32, Relaxed);
                shared::reset_pacing();
                shared::features::publish(&p.controls, 0);
                unsafe { CONTROL_GENERATION = shared::CONTROL_SERIAL.load(Relaxed).wrapping_sub(1); }
                shared::SYNC.store(f.synchronization as u32, Relaxed);
                shared::UNDERRUNS.store(0, Relaxed);
                shared::ACTIVE_GENERATION.store(generation, Relaxed);
                shared::STATE.store(2, Relaxed);
                discovery.watch_audio(*d);
                #[cfg(feature = "usb-audio-diag")]
                {
                    unsafe {
                        DIAG_SEQUENCE = 0;
                    }
                    print_line(format_args!(
                        "usb-audio: configured EP State={}",
                        shared::diag::ep(p.diagnostics.ep_configured as u32)
                    ));
                }
                *playing = probe.take();
            }
            Progress::Unsupported => {
                let (d, p) = probe.take().unwrap();
                if playing.is_none() {
                    shared::STATE.store(0, Relaxed);
                }
                // Never bind CDC/HID/storage on an audio device, including
                // unsupported capture-only or radio-like composites.
                if p.has_audio() || p.radio_composite() || d.descriptor.vendor == 0x0c26 {
                    if awaiting.is_none() && playing.is_none() {
                        crate::usb_speakers::attach(d.slot,"Unsupported USB Audio",&[],
                            d.descriptor.vendor,d.descriptor.product,discovery.port_path(d),true);
                        *awaiting = Some((d,p));
                    } else { discovery.release(d.slot); }
                    return None;
                }
                #[cfg(feature="usb-gps")] if crate::usb_gps3::claim(x,d) { return None; }
                if p.has_storage() || crate::usb3::stream_descriptor(&d.descriptor) {
                    return Some(Event::Device(d));
                }
                discovery.release(d.slot);
            }
            Progress::Failed(e) => {
                print_line(format_args!(
                    "usb-audio: {:04x}:{:04x} setup failed ({})",
                    d.descriptor.vendor,
                    d.descriptor.product,
                    e.describe()
                ));
                discovery.release(d.slot);
                *probe = None;
                if playing.is_none() {
                    shared::STATE.store(3, Relaxed);
                }
            }
            Progress::Pending => {}
        }
    }
    let event = discovery.step(x);
    #[cfg(feature = "usb-audio-diag")]
    if let Some(v) = discovery.take_port_change() {
        use shared::diag as d;
        d::PORT.store((v.hub as u32) << 8 | v.port as u32, Relaxed);
        d::PORT_WORDS.store((v.change as u32) << 16 | v.status as u32, Relaxed);
        d::PORT_CHANGES.fetch_add(1, Relaxed);
        print_line(format_args!(
            "usb-audio: hub {} port {} status={:04x} change={:04x}",
            v.hub, v.port, v.status, v.change
        ));
    }
    match event {
        Some(Event::Device(d)) if claim(d) => {
            None
        }
        e => e,
    }
}
