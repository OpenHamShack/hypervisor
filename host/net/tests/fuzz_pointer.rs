#[path = "../../../tools/test_support/fuzz.rs"]
mod fuzz;
use fuzz::{Rng, no_alloc};
use input::share::{DISPLAY, PointerLines, PointerWord, pointer_line};

fn feed(parser: &mut PointerLines, word: &mut PointerWord, bytes: &[u8]) -> usize {
    let mut n = 0;
    for &b in bytes {
        if let Some(w) = parser.byte(word, b) {
            assert!(w.x < DISPLAY.0 && w.y < DISPLAY.1 && w.present);
            assert_eq!(PointerWord::unpack(w.pack()), w);
            *word = w;
            n += 1;
        }
    }
    n
}

#[test]
fn oversized_and_invalid_lines_never_execute_their_valid_prefix() {
    let mut p = PointerLines::new();
    let mut w = PointerWord::default();
    let mut line = [b' '; 65536];
    let prefix = b"pointer 1 2 down ";
    line[..prefix.len()].copy_from_slice(prefix);
    line[128] = b'?';
    no_alloc(|| {
        assert_eq!(feed(&mut p, &mut w, &line), 0);
        assert_eq!(
            feed(&mut p, &mut w, b"\npointer 3 4 wheel -2147483648\r\n"),
            1
        );
        assert_eq!(
            (w.x, w.y, w.down, w.presses, w.wheel),
            (3, 4, false, 0, 129)
        );
        assert_eq!(feed(&mut p, &mut w, b"pointer 1 2 down \xff\n"), 0);
        assert_eq!(feed(&mut p, &mut w, b"pointer 2147483648 0\n"), 0);
        assert_eq!(
            feed(
                &mut p,
                &mut w,
                b"pointer -2147483648 2147483647 touch down\n"
            ),
            1
        );
        assert_eq!((w.x, w.y, w.presses), (0, DISPLAY.1 - 1, 1));
        // A session reset forgets an unfinished line and discard state.
        feed(&mut p, &mut w, &line);
        p = PointerLines::new();
        assert_eq!(feed(&mut p, &mut w, b"pointer 5 6 up\n"), 1);
    });
}

#[test]
fn seeded_pointer_grammar_mutations_and_random_streams_recover() {
    #[allow(clippy::unusual_byte_groupings)] // the seed spells the radio's model number
    let mut rng = Rng::new(0x7303_128);
    let mut bytes = [0; 4096];
    let mut p = PointerLines::new();
    let mut word = PointerWord::default();
    for case in 0..512 {
        rng.fill(&mut bytes);
        let command = format!(
            "pointer {} {} {}",
            rng.next() as i32,
            rng.next() as i32,
            [
                "down",
                "up",
                "wheel 2147483647",
                "touch down up",
                "wheel -2147483649",
                "bogus",
                "move"
            ][case % 7]
        );
        let mut mutated = command.as_bytes().to_vec();
        if case % 2 == 0 {
            mutated[rng.below(command.len())] = rng.next() as u8;
        }
        no_alloc(|| {
            // Framing agrees with direct parsing for each bounded line.
            let mut fresh = PointerLines::new();
            let mut got = None;
            for b in mutated.iter().copied().chain([b'\n']) {
                if let Some(w) = fresh.byte(&word, b) {
                    got = Some(w);
                }
            }
            if !mutated.contains(&b'\n') && !mutated.contains(&b'\r') {
                let expected = core::str::from_utf8(&mutated)
                    .ok()
                    .and_then(|s| pointer_line(&word, s).ok());
                assert_eq!(got, expected, "case {case}");
            }
            rng.chunks(&bytes[..rng_len(case)], |b| {
                feed(&mut p, &mut word, b);
            });
            feed(&mut p, &mut word, b"\n");
            assert_eq!(feed(&mut p, &mut word, b"pointer 10 20 up\n"), 1);
            assert_eq!((word.x, word.y, word.down), (10, 20, false));
        });
    }
}
fn rng_len(case: usize) -> usize {
    [0, 1, 127, 128, 129, 511, 4096][case % 7]
}
