//! The `radio` and `card` lines, which the picker and a running radio take
//! on the fpctl port (tcp 7302) beside the front-panel verbs. They are
//! not front-panel controls, so they are answered by the hypervisor before
//! a line reaches parts::fpctl, in that protocol's form (`ok ...` or
//! `err <reason>`, one reply line per command).
//!
//! ```text
//! radio list           ok current=NAME default=NAME radios=NAME:LABEL,...
//! radio pick           back to the picker, which then waits for a choice
//! radio pick NAME      that radio (from a radio: through the picker)
//! radio stay           the picker stops counting down to the default
//! card revert          zboot starts the host OS again, as before the picker
//! ```

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command<'a> {
    List,
    Pick(Option<&'a str>),
    Stay,
    Revert,
}

/// Whether `line` is one of ours (then it never reaches fpctl, even when
/// it is malformed: `radio` is not a control any radio has).
pub fn ours(line: &str) -> bool {
    let first = line.split_ascii_whitespace().next().unwrap_or("");
    first.eq_ignore_ascii_case("radio") || first.eq_ignore_ascii_case("card")
}

pub fn parse(line: &str) -> Result<Command<'_>, &'static str> {
    let mut w = line.split_ascii_whitespace();
    let (first, verb, arg, more) = (w.next().unwrap_or(""), w.next().unwrap_or(""), w.next(), w.next());
    if more.is_some() {
        return Err("too many arguments");
    }
    let lower = |s: &str, t: &str| s.eq_ignore_ascii_case(t);
    match (lower(first, "radio"), lower(first, "card")) {
        (true, _) if lower(verb, "list") && arg.is_none() => Ok(Command::List),
        (true, _) if lower(verb, "stay") && arg.is_none() => Ok(Command::Stay),
        (true, _) if lower(verb, "pick") => match arg {
            Some(n) if crate::store::valid_name(n) => Ok(Command::Pick(Some(n))),
            Some(_) => Err("no such radio"),
            None => Ok(Command::Pick(None)),
        },
        (true, _) => Err("radio list | radio pick [NAME] | radio stay"),
        (_, true) if lower(verb, "revert") && arg.is_none() => Ok(Command::Revert),
        (_, true) => Err("card revert"),
        _ => Err("unknown command"),
    }
}

/// The offset of the first complete line in `buf` that is one of ours,
/// and its end (past the newline): what a transport hands fpctl is cut
/// short of it, so fpctl never sees it and replies stay in order.
pub fn first_ours(buf: &[u8]) -> Option<(usize, usize)> {
    let mut start = 0;
    while let Some(n) = buf[start..].iter().position(|&b| b == b'\n') {
        let end = start + n + 1;
        let line = core::str::from_utf8(&buf[start..end - 1]).unwrap_or("");
        if ours(line.trim_end_matches('\r')) {
            return Some((start, end));
        }
        start = end;
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_verbs() {
        assert_eq!(parse("radio list"), Ok(Command::List));
        assert_eq!(parse("RADIO PICK"), Ok(Command::Pick(None)));
        assert_eq!(parse("radio pick ic9700"), Ok(Command::Pick(Some("ic9700"))));
        assert_eq!(parse("radio stay"), Ok(Command::Stay));
        assert_eq!(parse("card revert"), Ok(Command::Revert));
        assert_eq!(parse("radio pick IC 7300"), Err("too many arguments"));
        assert_eq!(parse("radio pick IC-7300"), Err("no such radio"));
        assert_eq!(parse("radio"), Err("radio list | radio pick [NAME] | radio stay"));
        assert_eq!(parse("card format"), Err("card revert"));
    }

    #[test]
    fn only_radio_and_card_lines_are_ours() {
        assert!(ours("radio list"));
        assert!(ours("  card revert"));
        assert!(!ours("press MENU"));
        assert!(!ours("radios"));
        assert!(!ours(""));
    }

    #[test]
    fn our_lines_are_found_among_fpctl_ones() {
        let b = b"press MENU\nradio pick ic705\r\nstatus\n";
        assert_eq!(first_ours(b), Some((11, 29)));
        assert_eq!(first_ours(b"press MENU\nradio li"), None, "only whole lines");
        assert_eq!(first_ours(b"radio list\n"), Some((0, 11)));
    }
}
