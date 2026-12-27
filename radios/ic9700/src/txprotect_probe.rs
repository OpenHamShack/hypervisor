//! MODEL sensor and fixed stock request inputs for emulation.
use super::Board;

#[derive(Debug, PartialEq, Eq)]
pub enum Input {
    Adc([u16; 5]), // VD, ID, FOR, REF, ALC, all ten-bit ADC counts
    Tx(bool),
    Power(u8),
    Tot(u8),
}

pub fn parse(line: &str) -> Option<Input> {
    let mut fields = line.split_ascii_whitespace();
    let kind = fields.next()?;
    let mut number = || {
        let field = fields.next()?;
        if field.is_empty() || !field.bytes().all(|c| c.is_ascii_digit()) { return None; }
        field.parse::<u16>().ok()
    };
    let input = match kind {
        "adc" => {
            let mut values = [0; 5];
            for v in &mut values { *v = number()?; if *v > 1023 { return None; } }
            Input::Adc(values)
        }
        "tx" => match number()? { 0 => Input::Tx(false), 1 => Input::Tx(true), _ => return None },
        "power" => Input::Power(number()?.try_into().ok()?),
        "tot" => { let n = number()?; if n > 5 { return None; } Input::Tot(n as u8) }
        _ => return None,
    };
    fields.next().is_none().then_some(input)
}

/// Inject a physical-model input or a fixed stock CI-V request. The latter
/// deliberately reaches stock TX policy, before hv's unconditional output
/// sinks. Available only in the standalone QEMU experiment image; never
/// enters the normal CI-V/network parser or changes its receive allowlist.
pub fn inject(board: &mut Board, input: Input) -> bool {
    if let Input::Adc(values) = input {
        if values.iter().any(|v| *v > 1023) { return false; }
        for (channel, value) in [1, 2, 3, 4, 6].into_iter().zip(values) {
            board.soc.dev.adc.set_channel(channel, value);
        }
        return true;
    }
    let mut frame = [0xfe, 0xfe, 0xa2, 0xe0, 0, 0, 0, 0, 0, 0, 0xfd];
    let length = match input {
        Input::Tx(on) => { frame[4..8].copy_from_slice(&[0x1c, 0, on as u8, 0xfd]); 8 }
        Input::Power(n) => {
            frame[4..9].copy_from_slice(&[0x14, 0x0a, n / 100, ((n / 10) % 10) << 4 | n % 10, 0xfd]); 9
        }
        Input::Tot(n) if n <= 5 => { frame[4..10].copy_from_slice(&[0x1a, 5, 0, 0x41, n, 0xfd]); 10 }
        _ => return false,
    };
    if board.civ_room() < length { return false; }
    for &byte in &frame[..length] { assert!(board.civ_in.push(byte)); }
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use hv_core::mmio::{Ctx, testkit::Ram};

    #[test]
    fn adc_inputs_survive_scans_and_invalid_batches_are_atomic() {
        let mut board = Board::new(&[], 0, &[]);
        let values = [743, 1023, 300, 600, 900];
        assert!(inject(&mut board, Input::Adc(values)));
        assert!(!inject(&mut board, Input::Adc([1, 2, 3, 4, 1024])));
        let mut ram = Ram::new(0x20000000, 0x1000);
        board.write(&Ctx { now_ns: 0 }, 0xe8005860, 2, 0x20bf, &mut ram).unwrap();
        let ctx = Ctx { now_ns: 1_000_000_000 };
        board.run_due(&ctx, &mut ram);
        for (ch, expected) in [1, 2, 3, 4, 6].into_iter().zip(values) {
            assert_eq!(board.read(&ctx, 0xe8005800 + 2*ch, 2, &mut ram).unwrap().0 >> 6, expected.into());
        }
    }

    #[test]
    fn only_bounded_commands_enter_the_stock_input_queue() {
        let mut board = Board::new(&[], 0, &[]);
        for text in ["tx 2", "tx -1", "tx +1", "power 256", "tot 6", "tot 1 extra",
                     "adc 1 2 3 4 1024", "adc 1 2 3 4", "civ 1c0001"] {
            assert!(parse(text).is_none(), "{text}");
        }
        for (text, body) in [("tx 1", &b"\x1c\x00\x01"[..]), ("tx 0", &b"\x1c\x00\x00"[..]),
            ("power 255", &b"\x14\x0a\x02\x55"[..]), ("tot 5", &b"\x1a\x05\x00\x41\x05"[..])] {
            assert!(inject(&mut board, parse(text).unwrap()));
            for &byte in b"\xfe\xfe\xa2\xe0".iter().chain(body).chain(b"\xfd") {
                assert_eq!(board.civ_in.pop(), Some(byte));
            }
            assert_eq!(board.civ_in.pop(), None);
        }
        // The production ingress still refuses keying, even in this build.
        assert_eq!(board.civ_feed(b"\xfe\xfe\xa2\xe0\x1c\x00\x01\xfd"), 8);
        assert_eq!(board.civ_in.pop(), None);
    }
}
