//! Console grammar for the QEMU CI-V test. No arbitrary keys or CI-V writes.
#[derive(Debug, PartialEq, Eq)]
pub enum Command<'a> {
    Input(&'a str),
    Read(u8),
    Ping,
}

pub fn parse(line: &str, width: u32, height: u32) -> Option<Command<'_>> {
    let line = line.strip_prefix("IHV ")?;
    let mut words = line.split_ascii_whitespace();
    let command = match words.next()? {
        "ping" if words.next().is_none() => Command::Ping,
        "read" => {
            let cmd = match words.next()? { "03" => 3, "04" => 4, "19" => 0x19, _ => return None };
            if words.next().is_some() { return None; }
            Command::Read(cmd)
        }
        "enc" => {
            if words.next()? != "MAIN_DIAL" { return None; }
            let n: i32 = words.next()?.parse().ok()?;
            if !(-100..=100).contains(&n) || words.next().is_some() { return None; }
            Command::Input(line)
        }
        "tap" => {
            let x: u32 = words.next()?.parse().ok()?;
            let y: u32 = words.next()?.parse().ok()?;
            if x >= width || y >= height || words.next().is_some() { return None; }
            Command::Input(line)
        }
        "press" => {
            if !matches!(words.next()?, "MENU" | "EXIT" | "M_SCOPE") || words.next().is_some() { return None; }
            Command::Input(line)
        }
        _ => return None,
    };
    Some(command)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn only_tuning_inputs_and_receive_reads() {
        for line in ["IHV enc MAIN_DIAL -3", "IHV tap 100 15", "IHV press EXIT"] {
            assert!(matches!(parse(line, 480, 272), Some(Command::Input(_))));
        }
        assert_eq!(parse("IHV read 03", 480, 272), Some(Command::Read(3)));
        assert_eq!(parse("IHV read 04", 480, 272), Some(Command::Read(4)));
        assert_eq!(parse("IHV read 19", 480, 272), Some(Command::Read(0x19)));
        assert!(matches!(parse("IHV press M_SCOPE", 480, 272), Some(Command::Input(_))));
        for line in ["IHV ptt 1", "IHV press TRANSMIT", "IHV key POWER 1",
            "IHV read 1c", "IHV read 03 1c", "IHV enc MAIN_DIAL 101",
            "IHV tap -1 0", "IHV tap 480 0", "IHV tap 0 272", "IHV tap 0 0\nptt 1"] {
            assert_eq!(parse(line, 480, 272), None, "{line}");
        }
    }
}
