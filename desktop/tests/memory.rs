use icom_hv_desktop::{
    image::crc32,
    memory::{self, CHUNK, Region, Watch},
};
use std::io::{self, Cursor, Read, Write};

#[derive(Default)]
struct Fake {
    command: Vec<u8>,
    commands: Vec<String>,
    reply: Cursor<Vec<u8>>,
    damage: u8,
}
impl Write for Fake {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        self.command.extend_from_slice(bytes);
        if self.command.last() == Some(&b'\n') {
            let command = String::from_utf8(std::mem::take(&mut self.command)).unwrap();
            let words: Vec<_> = command.split_ascii_whitespace().collect();
            assert_eq!(words[0], "read");
            assert_eq!(words.len(), 4);
            let (at, n) = (
                words[2].parse::<usize>().unwrap(),
                words[3].parse::<usize>().unwrap(),
            );
            let data: Vec<u8> = (at..at + n).map(|i| (i % 251) as u8).collect();
            let mut reply = match self.damage {
                1 => format!("ok {n} 00000000\n"),
                2 => format!("ok {} {:08x}\n", n + 1, crc32(&data)),
                3 => "err out of range (size 0)\n".into(),
                4 => "x".repeat(1025),
                _ => format!("ok {n} {:08x}\r\n", crc32(&data)),
            }
            .into_bytes();
            reply.extend_from_slice(&data[..if self.damage == 5 { n - 1 } else { n }]);
            self.reply = Cursor::new(reply);
            self.commands.push(command);
        }
        Ok(bytes.len())
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}
impl Read for Fake {
    fn read(&mut self, out: &mut [u8]) -> io::Result<usize> {
        let n = out.len().min(7);
        self.reply.read(&mut out[..n])
    }
}

#[test]
fn chunked_control_reads_use_decimal_offsets_and_verified_binary_framing() {
    let mut fake = Fake::default();
    let mut bytes = Vec::new();
    let mut progress = Vec::new();
    memory::chunks(
        0x123,
        CHUNK * 2 + 19,
        |at, n| memory::read_chunk(&mut fake, Region::Ram, at, n),
        |part, done| {
            bytes.extend_from_slice(part);
            progress.push(done);
            Ok(())
        },
    )
    .unwrap();
    assert_eq!(
        fake.commands,
        [
            format!("read ram 291 {CHUNK}\n"),
            format!("read ram {} {CHUNK}\n", 291 + CHUNK),
            format!("read ram {} 19\n", 291 + CHUNK * 2)
        ]
    );
    assert_eq!(
        bytes,
        (291..291 + CHUNK * 2 + 19)
            .map(|i| (i % 251) as u8)
            .collect::<Vec<_>>()
    );
    assert_eq!(progress, [CHUNK, CHUNK * 2, CHUNK * 2 + 19]);
    for region in Region::ALL {
        memory::read_chunk(&mut fake, region, 7, 3).unwrap();
        assert_eq!(
            fake.commands.last().unwrap(),
            &format!("read {} 7 3\n", region.name())
        );
    }
}

#[test]
fn damaged_short_oversized_and_refused_reads_fail_without_publishing_a_chunk() {
    for damage in 1..=5 {
        let mut fake = Fake {
            damage,
            ..Default::default()
        };
        let mut published = false;
        assert!(
            memory::chunks(
                0,
                16,
                |at, n| memory::read_chunk(&mut fake, Region::Flash, at, n),
                |_, _| {
                    published = true;
                    Ok(())
                }
            )
            .is_err()
        );
        assert!(!published);
    }
    assert!(
        memory::chunks(
            usize::MAX,
            2,
            |_, _| panic!("overflow must not read"),
            |_, _| Ok(())
        )
        .is_err()
    );
    assert!(
        memory::chunks(
            0,
            1,
            |_, _| Ok(vec![]),
            |_, _| panic!("short chunk must not publish")
        )
        .is_err()
    );
}

#[test]
fn search_finds_hex_text_overlaps_wraps_and_chunk_boundary_matches() {
    let mut bytes = vec![0; CHUNK - 2];
    bytes.extend_from_slice(b"hello ababa\x00\xff");
    assert_eq!(
        memory::search(&bytes, &memory::pattern("hello", false).unwrap(), 0),
        Some(CHUNK - 2)
    );
    assert_eq!(
        memory::search(&bytes, &memory::pattern("00 fF", true).unwrap(), 0),
        Some(bytes.len() - 2)
    );
    assert_eq!(memory::search(b"ababa", b"aba", 1), Some(2));
    assert_eq!(memory::search(b"ababa", b"aba", 3), Some(0));
    assert_eq!(memory::search(b"abc", b"abcd", 0), None);
    assert_eq!(memory::search(b"abc", b"", 0), None);
    assert_eq!(memory::search(b"abc", b"z", 0), None);
    for query in ["", "a", "xx", "λ"] {
        assert!(memory::pattern(query, true).is_err());
    }
    assert_eq!(memory::pattern("λ", false).unwrap(), "λ".as_bytes());
    assert_eq!(memory::number("0x123").unwrap(), 291);
    assert_eq!(memory::number("291").unwrap(), 291);
    assert_eq!(
        (memory::ascii(0), memory::ascii(b'A'), memory::ascii(255)),
        ('.', 'A', '.')
    );
}

#[test]
fn watches_highlight_only_changes_and_retain_last_good_bytes_on_error() {
    let mut w = Watch::new(Region::Eeprom, 0, 3).unwrap();
    w.update(Ok(vec![1, 2, 3]));
    assert_eq!(w.changed, [false, false, false]);
    w.update(Ok(vec![1, 9, 3]));
    assert_eq!(w.changed, [false, true, false]);
    w.update(Err(io::Error::other("CRC")));
    assert_eq!(w.bytes, [1, 9, 3]);
    assert_eq!(w.error, "CRC");
    w.update(Ok(vec![1, 9, 3]));
    assert_eq!(w.changed, [false, false, false]);
    assert!(w.error.is_empty());
    assert!(Watch::new(Region::Ram, 0, 65).is_err());
}
