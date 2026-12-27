pub const SCRIPT: &str = include_str!("../../tools/fw_tests/ic7300-modflow.txt");

pub fn parse(line: &str) -> Option<(u64, &str)> {
    let (at, command) = line.split_once(' ')?;
    if !matches!(command, "read 03" | "read 04") { return None; }
    Some((at.parse().ok()?, command))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn fixed_script_is_ordered_bounded_and_read_only() {
        let rows: Vec<_> = SCRIPT.lines().filter(|l| !l.starts_with('#') && !l.is_empty())
            .map(|l| parse(l).unwrap()).collect();
        assert_eq!(rows, [(7000, "read 03"), (8000, "read 04")]);
        for bad in ["0 read 1c", "0 press MENU", "0 read 03\nptt 1", "-1 read 03"] {
            assert!(parse(bad).is_none());
        }
    }
}
