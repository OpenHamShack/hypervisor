//! Fake Pi/card plus the existing independent xHCI/USB model. Synthetic
//! descriptors and PCM only; no firmware, hardware or network traffic.
#![allow(dead_code)]
include!(concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../xhci/tests/support/xhci_model.rs"
));
use super::{Session, Status, View, buttons};
use cardstore::settings::{Settings, Text, UsbSpeaker};
use vl805::{
    audio::{Player, Progress},
    audio_identity::Reader,
    tree,
};

fn utf16(s: &str) -> Vec<u8> {
    s.encode_utf16().flat_map(u16::to_le_bytes).collect()
}
fn view(serial: &[u8], root: u8, route: u32, vendor: u16, composite: bool) -> View {
    View {
        token: 0,
        slot: 3,
        name: Text::new("Test headphones").unwrap(),
        serial: Text::empty(),
        vendor,
        product: 0x2902,
        root,
        route,
        status: Status::Refused,
        prompt: false,
        key: UsbSpeaker::new(vendor, 0x2902, serial, root, route).ok(),
        radio_like: composite,
    }
}
struct Board {
    cfg: Settings,
    card: Vec<u8>,
    local: Session,
}
impl Board {
    fn new() -> Self {
        let cfg = Settings::default();
        Self {
            cfg,
            card: cfg.encode().unwrap().to_vec(),
            local: Session::new(),
        }
    }
    fn attach(&mut self, v: View) {
        self.local.attach(v, &self.cfg);
    }
    fn reboot(&mut self) {
        self.cfg = Settings::decode(&self.card).unwrap();
        self.local = Session::new();
    }
    fn allow(&mut self) {
        let token = self.local.view.unwrap().token;
        self.local.present(token, (800, 480));
        let (allow, _) = buttons((800, 480));
        self.local
            .physical_touch(None, &mut self.cfg, |_| unreachable!())
            .unwrap();
        self.local
            .physical_touch(
                Some((allow.x as u16 + 10, allow.y as u16 + 10)),
                &mut self.cfg,
                |_| unreachable!(),
            )
            .unwrap();
        self.local
            .physical_touch(None, &mut self.cfg, |s| {
                self.card = s.encode()?.to_vec();
                Ok(())
            })
            .unwrap();
    }
}
fn selected(fake: &Fake, x: &mut Xhci<Fake, NoCache, Fake>, d: tree::Addressed) -> Player {
    let mut p = Player::new(d.slot, d.speed, d.descriptor.configurations);
    for _ in 0..100 {
        match p.step(x, &mut || Some(4000)) {
            Progress::Selected(_) => return p,
            Progress::Pending => {}
            other => panic!("{other:?}"),
        }
        fake.audio_tick(1);
    }
    panic!("no playback selection");
}
fn identity(
    fake: &Fake,
    x: &mut Xhci<Fake, NoCache, Fake>,
    d: tree::Addressed,
) -> Result<Reader, xhci::Error> {
    let mut r = Reader::new(d.descriptor);
    for _ in 0..100 {
        if let Some(done) = r.step(x, d.slot) {
            done?;
            return Ok(r);
        }
        fake.audio_tick(1);
    }
    panic!("identity did not finish");
}

#[test]
fn fake_board_pending_network_refused_touch_playback_persist_reboot_new_serial_revoke() {
    let mut board = Board::new();
    for boot in 0..2 {
        let fake = Fake::audio(48_000, 2, true, false);
        {
            let mut st = fake.st.borrow_mut();
            let a = st.audio.as_mut().unwrap();
            a.vendor = 0x08bb;
            a.product = 0x2902;
            a.product_name = Some(utf16("Test headphones"));
            a.serial = Some(utf16("serial-A"));
        }
        let mut mem = memory();
        let mut x = Xhci::new(&fake, &NoCache, &fake, BASE, &mut mem).unwrap();
        x.start().unwrap();
        let d = tree::walk(&mut x, &mut String::new(), &|d| d.vendor == 0x08bb)
            .unwrap()
            .first()
            .unwrap();
        let mut p = selected(&fake, &mut x, d);
        let id = identity(&fake, &mut x, d).unwrap();
        let mut v = view(
            &id.serial[..id.serial_len],
            1,
            3,
            0x08bb,
            p.radio_composite(),
        );
        v.slot = d.slot;
        board.attach(v);
        if boot == 0 {
            assert_eq!(board.local.view.unwrap().status, Status::Pending);
            for command in [
                "usb audio confirm",
                "usb audio allow",
                "usbaudio confirm",
                "usb audio speaker allow",
            ] {
                assert!(crate::ctl::parse(command.as_bytes()).is_err(), "{command}");
            }
            for command in [
                "audio speakers confirm",
                "audio speakers allow",
                "audio speakers confirmed on",
            ] {
                assert!(crate::settings::change(&mut board.cfg, command).is_err());
            }
            // A network-supplied 'touch' flag still belongs to POINTER. It
            // never enters the dedicated physical-touch method.
            let remote = input::share::pointer_line(
                &input::share::PointerWord::default(),
                "pointer 100 370 touch down",
            )
            .unwrap();
            assert!(remote.touch && remote.down);
            for _ in 0..10 {
                assert!(!board.local.allowed(d.slot, &board.cfg));
                assert_eq!(p.step(&mut x, &mut || Some(4000)), Progress::Pending);
                x.noop().unwrap();
                fake.audio_tick(1);
            }
            let st = fake.st.borrow();
            let a = st.audio.as_ref().unwrap();
            assert!(!a.configured && a.packets.is_empty());
            assert!(a.requests.iter().all(|(s, _)| s.request_type == 0x80));
            drop(st);
            // The new control-panel bridge is remote input too: even a
            // tap at the displayed Allow coordinates cannot confirm USB OUT.
            let request = crate::panel::Request::new();
            let mut fp = parts::fpctl::Fpctl::receive_only();
            let mut radio = ic7300::board::Board::new(&[], 0, &[]);
            for command in ["tap 100 370", "press TRANSMIT", "usb audio allow"] {
                request.submit(command).unwrap();
                request.service(&mut fp, 0, &mut radio.panel());
                request.service(&mut fp, 2_000_000_000, &mut radio.panel());
                assert!(request.response(&mut [0; crate::panel::REPLY_MAX]).is_some());
                assert!(!board.local.allowed(d.slot, &board.cfg));
                assert_eq!(board.local.view.unwrap().status, Status::Pending);
            }
            board.allow();
        }
        assert_eq!(board.local.view.unwrap().status, Status::Confirmed);
        assert!(!board.local.view.unwrap().prompt);
        assert!(board.local.allowed(d.slot, &board.cfg));
        p.start();
        let mut ready = false;
        for _ in 0..120 {
            assert!(board.local.allowed(d.slot, &board.cfg));
            match p.step(&mut x, &mut || Some(4000)) {
                Progress::Ready(_) => ready = true,
                Progress::Pending => {}
                other => panic!("{other:?}"),
            }
            fake.audio_tick(1);
        }
        assert!(ready);
        let st = fake.st.borrow();
        let a = st.audio.as_ref().unwrap();
        assert!(!a.packets.is_empty());
        // The independent fake panics on microphone EPs and non-playback
        // interface selections. No HID/CDC control request is permitted.
        assert!(
            a.requests
                .iter()
                .filter(|(s, _)| s.request_type == 0x21)
                .all(|(s, _)| s.request == 1 && s.index == 0x200 && matches!(s.value >> 8, 1 | 2))
        );
        drop(st);
        board.reboot();
    }
    board.attach(view(&utf16("serial-B"), 1, 3, 0x08bb, false));
    assert_eq!(board.local.view.unwrap().status, Status::Pending);
    board.attach(view(&utf16("serial-A"), 2, 0x54, 0x08bb, false));
    assert_eq!(board.local.view.unwrap().status, Status::Confirmed);
    crate::settings::change(&mut board.cfg, "audio speakers forget").unwrap();
    board.card = board.cfg.encode().unwrap().to_vec();
    assert!(!board.local.allowed(3, &board.cfg));
    assert_eq!(board.local.view.unwrap().status, Status::Refused);
    board.reboot();
    board.attach(view(&utf16("serial-A"), 1, 3, 0x08bb, false));
    assert_eq!(board.local.view.unwrap().status, Status::Pending);
}

#[test]
fn no_serial_is_bound_to_port_and_vid_pid() {
    let mut b = Board::new();
    b.attach(view(&[], 1, 0x32, 0x08bb, false));
    b.allow();
    b.reboot();
    b.attach(view(&[], 1, 0x32, 0x08bb, false));
    assert!(b.local.allowed(3, &b.cfg));
    for v in [
        view(&[], 1, 0x42, 0x08bb, false),
        view(&[], 2, 0x32, 0x08bb, false),
        view(&[], 1, 0x32, 0x08bc, false),
    ] {
        b.attach(v);
        assert_eq!(b.local.view.unwrap().status, Status::Pending);
        assert!(!b.local.allowed(3, &b.cfg));
    }
    let mut changed = view(&[], 1, 0x32, 0x08bb, false);
    changed.product += 1;
    changed.key = UsbSpeaker::new(changed.vendor, changed.product, &[], 1, 0x32).ok();
    b.attach(changed);
    assert_eq!(b.local.view.unwrap().status, Status::Pending);
}

#[test]
fn radio_like_composite_never_prompts_even_with_a_stored_key() {
    let fake = Fake::audio(48_000, 2, true, false);
    {
        let mut st = fake.st.borrow_mut();
        let c = &mut st.audio.as_mut().unwrap().configuration;
        // Synthetic extra ACM and HID functions, including a nonzero alt.
        c.extend_from_slice(&[9, 4, 3, 1, 0, 2, 2, 0, 0, 9, 4, 4, 0, 0, 3, 0, 0, 0]);
        let len = c.len() as u16;
        c[2..4].copy_from_slice(&len.to_le_bytes());
    }
    let mut mem = memory();
    let mut x = Xhci::new(&fake, &NoCache, &fake, BASE, &mut mem).unwrap();
    x.start().unwrap();
    let d = tree::walk(&mut x, &mut String::new(), &|d| d.vendor == 0x0d8c)
        .unwrap()
        .first()
        .unwrap();
    let p = selected(&fake, &mut x, d);
    assert!(p.radio_composite());
    let mut b = Board::new();
    let v = view(&[], 1, 3, 0x08bb, true);
    b.cfg.usb_speakers[0] = v.key.unwrap();
    b.attach(v);
    assert_eq!(b.local.view.unwrap().status, Status::Refused);
    assert!(!b.local.view.unwrap().prompt);
    assert!(!b.local.allowed(3, &b.cfg));
    b.attach(view(&[], 1, 3, 0x0c26, false));
    assert!(!b.local.view.unwrap().prompt);
    assert!(!b.local.allowed(3, &b.cfg));
    assert!(!fake.st.borrow().audio.as_ref().unwrap().configured);
}

#[test]
fn invisible_stale_dragged_multitouch_and_failed_save_cannot_grant() {
    let mut b = Board::new();
    b.attach(view(&[], 1, 3, 0x08bb, false));
    let down = Some((40, 380));
    b.local
        .physical_touch(None, &mut b.cfg, |_| unreachable!())
        .unwrap();
    b.local
        .physical_touch(down, &mut b.cfg, |_| unreachable!())
        .unwrap();
    b.local
        .physical_touch(None, &mut b.cfg, |_| unreachable!())
        .unwrap();
    assert!(!b.local.allowed(3, &b.cfg));
    let token = b.local.view.unwrap().token;
    b.local.present(token, (800, 480));
    // Finger already down when the prompt becomes visible must lift first.
    b.local
        .physical_touch(down, &mut b.cfg, |_| unreachable!())
        .unwrap();
    b.local
        .physical_touch(None, &mut b.cfg, |_| unreachable!())
        .unwrap();
    assert!(!b.local.allowed(3, &b.cfg));
    for moved in [Some((40, 20)), Some((u16::MAX, u16::MAX))] {
        b.local
            .physical_touch(down, &mut b.cfg, |_| unreachable!())
            .unwrap();
        b.local
            .physical_touch(moved, &mut b.cfg, |_| unreachable!())
            .unwrap();
        b.local
            .physical_touch(None, &mut b.cfg, |_| unreachable!())
            .unwrap();
        assert!(!b.local.allowed(3, &b.cfg));
    }
    b.local
        .physical_touch(down, &mut b.cfg, |_| unreachable!())
        .unwrap();
    assert!(
        b.local
            .physical_touch(None, &mut b.cfg, |_| Err("card failed"))
            .is_err()
    );
    assert!(!b.local.allowed(3, &b.cfg));
    b.attach(view(&utf16("new"), 1, 3, 0x08bb, false));
    b.local.present(token, (800, 480));
    b.local
        .physical_touch(down, &mut b.cfg, |_| unreachable!())
        .unwrap();
    b.local
        .physical_touch(None, &mut b.cfg, |_| unreachable!())
        .unwrap();
    assert!(!b.local.allowed(3, &b.cfg));
    let token = b.local.view.unwrap().token;
    b.local.present(token, (800, 480));
    b.local
        .physical_touch(None, &mut b.cfg, |_| unreachable!())
        .unwrap();
    b.local
        .physical_touch(Some((600, 380)), &mut b.cfg, |_| unreachable!())
        .unwrap();
    b.local
        .physical_touch(None, &mut b.cfg, |_| unreachable!())
        .unwrap();
    assert_eq!(b.local.view.unwrap().status, Status::Refused);
    assert!(!b.local.view.unwrap().prompt);
    assert!(b.cfg.usb_speakers.iter().all(|k| *k == UsbSpeaker::EMPTY));
}

#[test]
fn advertised_serial_is_exact_or_attach_fails_closed() {
    for unreadable in [false, true] {
        let fake = Fake::audio(48_000, 2, true, false);
        let serial = utf16(&"\u{03a9}".repeat(126));
        {
            let mut st = fake.st.borrow_mut();
            let a = st.audio.as_mut().unwrap();
            a.product_name = Some(utf16("Headphones"));
            a.serial = Some(serial.clone());
            a.serial_unreadable = unreadable;
        }
        let mut mem = memory();
        let mut x = Xhci::new(&fake, &NoCache, &fake, BASE, &mut mem).unwrap();
        x.start().unwrap();
        let d = tree::walk(&mut x, &mut String::new(), &|d| d.vendor == 0x0d8c)
            .unwrap()
            .first()
            .unwrap();
        let result = identity(&fake, &mut x, d);
        if unreadable {
            assert!(result.is_err());
        } else {
            let id = result.unwrap();
            assert_eq!(&id.serial[..id.serial_len], serial.as_slice());
        }
        assert!(!fake.st.borrow().audio.as_ref().unwrap().configured);
    }
}
