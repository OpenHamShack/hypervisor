//! Parser-only controls: this mock has no transmit key or hardware path.
#[path = "../../../tools/test_support/fuzz.rs"]
mod fuzz;
use fuzz::{Rng, no_alloc};
use parts::fpctl::{self, Fpctl, Radio, Tables};
static TABLE: Tables = Tables {
    radio: "synthetic",
    keys: &["MENU"],
    encoders: &["DIAL"],
    pots: &["AF"],
    aliases: &[],
    power: None,
    transmit: None,
};
#[derive(Default, Debug, PartialEq)]
struct Panel {
    down: bool,
    pot: u8,
    turns: i64,
    touch: Option<(u16, u16)>,
}
impl Radio for Panel {
    fn tables(&self) -> &'static Tables {
        &TABLE
    }
    fn key(&mut self, _: u64, id: usize, down: bool) {
        assert_eq!(id, 0);
        self.down = down;
    }
    fn key_down(&self, id: usize) -> bool {
        assert_eq!(id, 0);
        self.down
    }
    fn turn(&mut self, _: u64, id: usize, n: i32) {
        assert_eq!(id, 0);
        self.turns += n as i64;
    }
    fn pot(&mut self, _: u64, id: usize, v: u8) {
        assert_eq!(id, 0);
        self.pot = v;
    }
    fn touch(&mut self, _: u64, at: Option<(i32, i32)>) {
        self.touch = at.map(|(x, y)| (x as u16, y as u16));
    }
    fn touching(&self) -> Option<(u16, u16)> {
        self.touch
    }
    fn power_led(&self) -> bool {
        false
    }
    fn ptt(&self) -> bool {
        false
    }
    fn transmitting(&self) -> bool {
        false
    }
}
#[derive(Default, Debug, PartialEq)]
struct Replies {
    count: usize,
    hash: u64,
}
impl Replies {
    fn take(&mut self, s: &str) {
        assert!(s.len() <= fpctl::REPLY_MAX);
        self.count += 1;
        for b in s.bytes().chain([b'\n']) {
            self.hash = self.hash.wrapping_mul(31).wrapping_add(b as u64);
        }
    }
}
fn drive(p: &mut Fpctl, radio: &mut Panel, replies: &mut Replies, bytes: &[u8], now: &mut u64) {
    let mut at = 0;
    for _ in 0..bytes.len() + 64 {
        if at == bytes.len() {
            return;
        }
        let n = p.input(*now, radio, &bytes[at..], &mut |s| replies.take(s));
        assert!(n <= bytes.len() - at);
        at += n;
        if n == 0 {
            // Only a deferred reply can hold a full buffer; its deadline
            // must release it. No unbounded retry loop in the harness.
            *now = p.next_event_ns().expect("backpressure needs a timer");
            p.step(*now, radio, &mut |s| replies.take(s));
        }
    }
    panic!("fpctl made no progress");
}
fn finish(p: &mut Fpctl, radio: &mut Panel, replies: &mut Replies, now: &mut u64) {
    for _ in 0..1024 {
        let Some(next) = p.next_event_ns() else {
            assert!(!p.waiting());
            return;
        };
        *now = next;
        p.step(*now, radio, &mut |s| replies.take(s));
    }
    panic!("fpctl timers failed to quiesce");
}
#[test]
fn seeded_fpctl_bytes_long_lines_numeric_boundaries_and_deferred_replies() {
    let mut rng = Rng::new(0xf0c7_7302);
    let mut p = Fpctl::new();
    let mut panel = Panel::default();
    let mut replies = Replies::default();
    let mut now = 0;
    let mut bytes = [0; 8192];
    for case in 0..256 {
        rng.fill(&mut bytes);
        let lines: &[&[u8]] = &[
            b"hold MENU\nstatus\n",
            b"press MENU 4294967295\n",
            b"press MENU 0\n",
            b"tap -2147483648 2147483647\nrelease\n",
            b"enc DIAL -2147483648\n",
            b"pot AF 4294967296\n",
            b"enc DIAL -1000000 exact\r\n",
            b"\xff\x00\n",
            b"key MENU 1 extra\n",
            b"a b c d e f g h i\n",
            b"press MENU -1\n",
        ];
        if case % 4 == 0 {
            bytes.fill(b'x');
        }
        no_alloc(|| {
            rng.chunks(&bytes[..[0, 511, 512, 513, 8192][case % 5]], |b| {
                drive(&mut p, &mut panel, &mut replies, b, &mut now);
            });
            drive(&mut p, &mut panel, &mut replies, b"\n", &mut now);
            drive(
                &mut p,
                &mut panel,
                &mut replies,
                lines[case % lines.len()],
                &mut now,
            );
            finish(&mut p, &mut panel, &mut replies, &mut now);
            let before = replies.count;
            drive(&mut p, &mut panel, &mut replies, b"status\n", &mut now);
            assert_eq!(replies.count, before + 1, "case {case}");
            p.reset();
        });
    }
}
#[test]
fn fpctl_fragmentation_preserves_controls_and_reply_order() {
    let mut rng = Rng::new(0xf0c7_5eed);
    let mut stream = Vec::new();
    for _ in 0..128 {
        stream.extend_from_slice(
            format!(
                "enc DIAL {}\npot AF {}\nkey MENU {}\n",
                rng.next() as i32 % 1000,
                rng.next() as u8,
                rng.next() & 1
            )
            .as_bytes(),
        );
    }
    let run = |split: bool| {
        let (mut p, mut panel, mut replies, mut now) =
            (Fpctl::new(), Panel::default(), Replies::default(), 0);
        no_alloc(|| {
            let mut pieces = Rng::new(0xf00d);
            if split {
                pieces.chunks(&stream, |b| {
                    drive(&mut p, &mut panel, &mut replies, b, &mut now)
                });
            } else {
                drive(&mut p, &mut panel, &mut replies, &stream, &mut now);
            }
        });
        (panel, replies)
    };
    assert_eq!(run(false), run(true));
}
