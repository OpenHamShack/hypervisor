//! Shared fpctl -> Front CPU -> paced SCI, using an authored synthetic layout.
//! Real register maps and firmware evidence remain private.
use hv_core::mmio::{Ctx, GuestMem};
use ic7610::{
    board::Board,
    frontpanel::{PROFILE_BYTES, PROFILE_MAGIC, REPORT_NS},
};
use parts::fpctl::{Fpctl, Radio};
const SCI: u32 = 0xe800_b800;
struct Memory;
impl GuestMem for Memory {
    fn read(&mut self, _: u32, _: &mut [u8]) -> Result<(), ()> {
        Err(())
    }
    fn write(&mut self, _: u32, _: &[u8]) -> Result<(), ()> {
        Err(())
    }
}
fn profile() -> [u8; PROFILE_BYTES] {
    let mut data = [255; PROFILE_BYTES];
    data[..8].copy_from_slice(PROFILE_MAGIC);
    data[8..48].fill(0);
    data[9..21].copy_from_slice(b"synthetic-id");
    for i in 0..41 {
        data[49 + 2 * i] = 0;
    }
    // MENU and EXIT share one byte to test held-key composition.
    data[48 + 6 * 2..50 + 6 * 2].copy_from_slice(&[13, 1]);
    data[48 + 12 * 2..50 + 12 * 2].copy_from_slice(&[13, 2]);
    for i in 0..5 {
        data[131 + 2 * i] = 0;
    }
    data[130..132].copy_from_slice(&[14, 2]);
    data[146..150].copy_from_slice(&[16, 17, 19, 1]);
    data
}
fn on_stack(f: impl FnOnce() + Send + 'static) {
    std::thread::Builder::new()
        .stack_size(32 << 20)
        .spawn(f)
        .unwrap()
        .join()
        .unwrap();
}
fn input(fp: &mut Fpctl, b: &mut Board, now: u64, line: &str) -> Vec<String> {
    let mut replies = vec![];
    fp.input(
        now,
        &mut b.panel(),
        format!("{line}\n").as_bytes(),
        &mut |r| replies.push(r.into()),
    );
    replies
}
fn write(b: &mut Board, now: u64, off: u32, value: u8) {
    b.write(
        &Ctx { now_ns: now },
        SCI + off,
        1,
        value as u32,
        &mut Memory,
    )
    .unwrap();
}
fn read(b: &mut Board, now: u64, off: u32) -> u8 {
    b.read(&Ctx { now_ns: now }, SCI + off, 1, &mut Memory)
        .unwrap()
        .0 as u8
}
fn frame(b: &mut Board, now: &mut u64) -> Vec<u8> {
    let mut out = vec![];
    let mut escaped = false;
    for _ in 0..1000 {
        *now += 60_000;
        if read(b, *now, 4) & 0x40 == 0 {
            continue;
        }
        let v = read(b, *now, 5);
        match v {
            0xfe if out.is_empty() => {}
            0xfd => return out,
            0xff if !escaped => escaped = true,
            _ => {
                out.push(if escaped { v + 0xf0 } else { v });
                escaped = false;
            }
        }
    }
    panic!("no complete Front CPU report");
}

fn sample(b: &mut Board, now: &mut u64, state: &mut [u8; 40]) {
    let data = frame(b, now);
    let off = data[0] as usize;
    state[off..off + data.len() - 1].copy_from_slice(&data[1..]);
}

#[test]
fn identify_reports_the_supplied_identity_over_sci_without_an_updater() {
    on_stack(|| {
        // Native AUXF slots are erased/padded to 16 MiB after inflation.
        let mut aux = vec![255u8; 16 << 20];
        aux[8 << 20..(8 << 20) + PROFILE_BYTES].copy_from_slice(&profile());
        let aux: &'static [u8] = Box::leak(aux.into_boxed_slice());
        let mut b = Board::new(&[], 0, &[&[], aux]);
        assert!(b.front_panel_configured());
        write(&mut b, 0, 2, 0x70);
        for v in [0xfe, 0xf0, 0xfd] {
            write(&mut b, 0, 3, v);
        }
        assert_eq!(read(&mut b, 59_999, 4) & 0x40, 0, "SCI is paced");
        let mut now = 0;
        assert_eq!(frame(&mut b, &mut now), [0xf0]);
        for v in [0xfe, 0xf1, 0xfd] {
            write(&mut b, now, 3, v);
        }
        let report = frame(&mut b, &mut now);
        assert_eq!(report.len(), 41);
        assert_eq!(&report[2..14], b"synthetic-id");
        // A malformed escape must not cause an unsolicited snapshot.
        for v in [0xfe, 0, 0xff, 0x40, 0xfd] {
            write(&mut b, now, 3, v);
        }
        assert_eq!(read(&mut b, now + REPORT_NS, 4) & 0x40, 0);
    });
}

#[test]
fn touch_dial_and_ordered_key_levels_reach_the_front_cpu_wire() {
    on_stack(|| {
        let mut b = Board::new(&[], 0, &[]);
        assert!(b.configure_front_panel(&profile()));
        let mut fp = Fpctl::receive_only();
        let mut now = 0;
        write(&mut b, 0, 2, 0x70);
        assert_eq!(input(&mut fp, &mut b, 0, "key MENU 1"), ["ok"]);
        assert_eq!(input(&mut fp, &mut b, 0, "key EXIT 1"), ["ok"]);
        assert_eq!(input(&mut fp, &mut b, 0, "key MENU 0"), ["ok"]);
        let mut state: [u8; 40] = profile()[8..48].try_into().unwrap();
        sample(&mut b, &mut now, &mut state);
        assert_eq!(state[13], 1);
        now = REPORT_NS;
        sample(&mut b, &mut now, &mut state);
        assert_eq!(state[13], 3);
        now = 2 * REPORT_NS;
        sample(&mut b, &mut now, &mut state);
        assert_eq!(state[13], 2, "releasing MENU preserves EXIT");
        assert_eq!(input(&mut fp, &mut b, now, "key EXIT 0"), ["ok"]);
        now = 3 * REPORT_NS;
        sample(&mut b, &mut now, &mut state);
        assert_eq!(input(&mut fp, &mut b, now, "enc DIAL -1"), ["ok"]);
        assert!(input(&mut fp, &mut b, now, "tap 799 479").is_empty());
        now = 4 * REPORT_NS;
        sample(&mut b, &mut now, &mut state);
        assert_eq!(
            &state[14..16],
            &[255, 255],
            "signed dial wraps on the wire, escaped"
        );
        assert_eq!(&state[16..21], &[1, 3, 31, 1, 223]);
        let mut replies = vec![];
        fp.step(5 * REPORT_NS, &mut b.panel(), &mut |r| {
            replies.push(r.to_string())
        });
        assert_eq!(replies, ["ok"]);
        now = 5 * REPORT_NS;
        sample(&mut b, &mut now, &mut state);
        assert_eq!(state[16], 0, "tap lifts through the same Front CPU path");
        assert_eq!(b.panel().touching(), None);
    });
}

#[test]
fn former_tx_commands_now_reach_the_front_cpu_like_any_other_key() {
    // TX gate removed (21 Dec 2026): TRANSMIT and PTT reach the
    // front CPU through the shared tx_guard::panel() gate like any other
    // key/control now - there is no RF output to key.
    on_stack(|| {
        let mut b = Board::new(&[], 0, &[]);
        b.configure_front_panel(&profile());
        let mut fp = Fpctl::receive_only();
        for command in ["press TRANSMIT", "key TRANSMIT 1", "ptt 1"] {
            assert_eq!(input(&mut fp, &mut b, 0, command), ["ok"]);
            assert!(!fp.waiting());
        }
        let log = input(&mut fp, &mut b, 0, "tx-safety").pop().unwrap();
        let count = log
            .split_whitespace()
            .find_map(|v| v.strip_prefix("panel="))
            .unwrap()
            .parse::<u32>()
            .unwrap();
        assert_eq!(count, 0, "nothing refuses the panel any more");
        assert_eq!(input(&mut fp, &mut b, 0, "ptt 0"), ["ok"]);
        assert_eq!(input(&mut fp, &mut b, 0, "key TRANSMIT 0"), ["ok"]);
        assert_eq!(input(&mut fp, &mut b, 0, "press MENU"), ["ok"]);
        assert!(!b.panel().key_down(1));
    });
}

#[test]
fn unconfigured_and_display_boards_do_not_claim_unwired_inputs() {
    on_stack(|| {
        for display in [false, true] {
            let mut b = if display {
                Board::new_display()
            } else {
                Board::new(&[], 0, &[])
            };
            assert!(!b.front_panel_configured());
            let mut fp = Fpctl::receive_only();
            for command in ["press MENU", "touch 0 0", "enc DIAL 1", "pot AF 42"] {
                assert_eq!(input(&mut fp, &mut b, 0, command), ["err unsupported"]);
                assert!(!fp.waiting());
            }
            assert_eq!(b.configure_front_panel(&profile()), !display);
        }
    });
}

#[test]
fn configured_encoder_units_are_converted_to_hardware_counts() {
    on_stack(|| {
        let mut b = Board::new(&[], 0, &[]);
        let mut description = profile();
        // Authored fixture: three hardware counts for one UI step.
        description[131] = 2 | (2 << 2);
        assert!(b.configure_front_panel(&description));
        write(&mut b, 0, 2, 0x70);
        assert_eq!(
            input(&mut Fpctl::receive_only(), &mut b, 0, "enc DIAL 1"),
            ["ok"]
        );
        let mut now = 0;
        let mut state: [u8; 40] = description[8..48].try_into().unwrap();
        sample(&mut b, &mut now, &mut state);
        assert_eq!(&state[14..16], &[0, 3]);
    });
}

#[test]
fn desktop_knob_readback_and_sci_use_the_same_panel_value() {
    on_stack(|| {
        let mut b = Board::new(&[], 0, &[]);
        let mut description = profile();
        description[140] = 22;
        assert!(b.configure_front_panel(&description));
        write(&mut b, 0, 2, 0x70);
        assert_eq!(
            input(&mut Fpctl::receive_only(), &mut b, 0, "pot AF 42"),
            ["ok"]
        );
        assert_eq!(b.panel().pot_value(0), Some(42));
        let mut now = 0;
        assert_eq!(frame(&mut b, &mut now), [22, 42]);
    });
}

#[test]
#[allow(clippy::identity_op)] // `48 + 1 * 2` spells entry 1 of 2-byte fields
fn invalid_profiles_cannot_overlap_identity_or_wire_transmit_and_are_atomic() {
    on_stack(|| {
        let mut b = Board::new(&[], 0, &[]);
        assert!(b.configure_front_panel(&profile()));
        for (offset, value) in [
            (48 + 6 * 2, 2),
            (48 + 1 * 2, 13),
            (130, 39),
            (146, 250),
            (148, 39),
        ] {
            let mut bad = profile();
            bad[offset] = value;
            assert!(!b.configure_front_panel(&bad));
            assert!(b.front_panel_configured());
        }
    });
}
