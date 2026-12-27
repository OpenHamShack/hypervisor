//! Restricted receive-test console; no arbitrary CI-V frame or key input.
#[derive(Debug, PartialEq, Eq)]
pub enum Command { Read(u8), Frequency, Mode, Cable, Status, Lcd, Receive(u8) }
pub fn parse(line: &str) -> Option<Command> {
    Some(match line {
        "DD read 03" => Command::Read(3),
        "DD read 04" => Command::Read(4),
        "DD frequency" => Command::Frequency,
        "DD mode" => Command::Mode,
        "DD cable" => Command::Cable,
        "DD status" => Command::Status,
        "DD lcd" => Command::Lcd,
        "DD receive 0" => Command::Receive(0),
        "DD receive 1" => Command::Receive(1),
        "DD receive 2" => Command::Receive(2),
        "DD receive 3" => Command::Receive(3),
        _ => return None,
    })
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn receive_only_grammar() {
        assert_eq!(parse("DD read 03"), Some(Command::Read(3)));
        assert_eq!(parse("DD mode"), Some(Command::Mode));
        assert_eq!(parse("DD receive 3"), Some(Command::Receive(3)));
        for s in ["DD ptt 1", "DD read 1c", "DD civ fe fe a2 e0 1c 00 01 fd",
            "DD mode 01", "DD receive 4", "DD receive 3 1c", "DD iq a", "DD iq gg", "DD iq 00\nDD mode"] {
            assert_eq!(parse(s), None, "{s}");
        }
    }
}
