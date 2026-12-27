//! Shared debug command/file parser, also used by the non-debug picker.
//! Parsing never arms hardware or requires a running guest.
pub const MAX_GUESTS: usize = 2;
pub const FILE_MAX: usize = 16 * 1024;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Command<'a> {
    #[cfg(feature="itrace")]
    Itrace(usize, hv_core::itrace::Config),
    #[cfg(feature="itrace")]
    ItraceStop(usize),
    #[cfg(feature="itrace")]
    ItraceRead(usize),
    Guests,
    Regs(Option<usize>),
    Ram(usize, usize, usize),
    Phys(u64, usize),
    Pcs(usize, u32, u32),
    TraceRead(Option<usize>),
    Trace {
        range: Option<(u32, u32)>,
        seconds: u32,
        mask: u32,
    },
    Stop,
    Watch {
        guest: usize,
        addr: u32,
        size: u8,
        kind: u8,
        action: u8,
    },
    Clear(usize),
    Hang(usize, u32, u32),
    Range(usize, u32, u32),
    Sample(usize, bool),
    Capture(usize),
    Trigger {
        guest: usize,
        kind: u32,
        addr: u32,
        len: u32,
        action: u32,
    },
    ConfigAdd(&'a str),
    ConfigClear,
    ConfigShow,
    Dumps,
    CrashList,
    CrashGet(u64),
    CrashDismiss,
}
fn number(s: &str) -> Result<u64, &'static str> {
    if let Some(h) = s.strip_prefix("0x") {
        u64::from_str_radix(h, 16).map_err(|_| "bad number")
    } else {
        s.parse().map_err(|_| "bad number")
    }
}
fn u32num(s: &str) -> Result<u32, &'static str> {
    number(s)?.try_into().map_err(|_| "number exceeds 32 bits")
}
fn guest(s: &str) -> Result<usize, &'static str> {
    let n = number(s)?;
    if n < MAX_GUESTS as u64 {
        Ok(n as usize)
    } else {
        Err("unknown guest")
    }
}
fn range(a: &str, n: &str) -> Result<(u32, u32), &'static str> {
    let a = u32num(a)?;
    let n = u32num(n)?;
    if n == 0 || a as u64 + n as u64 > 1 << 32 {
        Err("empty or overflowing range")
    } else {
        Ok((a, n))
    }
}
fn seconds(s: &str) -> Result<u32, &'static str> {
    let n = u32num(s)?;
    if (1..=3600).contains(&n) {
        Ok(n)
    } else {
        Err("seconds must be 1..3600")
    }
}
fn action(s: &str) -> Result<u32, &'static str> {
    match s {
        "dump" => Ok(0),
        "start" => Ok(1),
        "stop" => Ok(2),
        _ => Err("action dump|start|stop"),
    }
}
pub fn recognizes(s: &str) -> bool {
    (s == "events" || s.starts_with("events "))
        || s == "guests"
        || s == "regs"
        || s.starts_with("regs ")
        || [
            "read ram@",
            "read phys ",
            "read pcs",
            "read trace",
            "read itrace",
            "itrace ",
            "watch ",
            "trigger ",
            "capture ",
            "debug ",
            "config ",
            "crash ",
        ]
        .iter()
        .any(|p| s.starts_with(p))
        || s == "dumps"
        || s.starts_with("trace mmio ")
        || s.starts_with("trace events ")
        || s.starts_with("trace start ")
        || s.starts_with("trace arm ")
        || s == "trace stop"
}
pub fn parse(line: &str) -> Result<Command<'_>, &'static str> {
    let mut words = line.split_ascii_whitespace();
    let mut a = [""; 8];
    let mut n = 0;
    if let Some(text) = line.strip_prefix("config add ") {
        // A configuration entry cannot itself be ConfigAdd. Reject it before
        // recursion, including when this parser is called on a card file.
        if text.starts_with("config add ") {
            return Err("command cannot be boot configuration");
        }
        let c = parse(text)?;
        if !configurable(c) {
            return Err("command cannot be boot configuration");
        }
        return Ok(Command::ConfigAdd(text));
    }
    for w in words.by_ref() {
        if n == a.len() {
            return Err("too many arguments");
        }
        a[n] = w;
        n += 1;
    }
    let a = &a[..n];
    Ok(match a {
        ["events"] => Command::TraceRead(None),
        ["events", g] => Command::TraceRead(Some(guest(g)?)),
        ["guests"] => Command::Guests,
        ["regs"] => Command::Regs(None),
        ["regs", g] => Command::Regs(Some(guest(g)?)),
        ["read", r, off, len] if r.starts_with("ram@") => Command::Ram(
            guest(&r[4..])?,
            number(off)?.try_into().map_err(|_| "offset")?,
            bounded_len(len)?,
        ),
        ["read", "phys", addr, len] => Command::Phys(number(addr)?, bounded_len(len)?),
        ["read", "pcs"] => Command::Pcs(0, 5, 0),
        ["read", "pcs", g] => Command::Pcs(guest(g)?, 5, 0),
        ["read", "pcs", g, s] => Command::Pcs(guest(g)?, seconds(s)?, 0),
        ["read", "pcs", g, s, b] => Command::Pcs(guest(g)?, seconds(s)?, u32num(b)?.min(20)),
        ["read", "trace"] => Command::TraceRead(None),
        ["read", "trace", g] => Command::TraceRead(Some(guest(g)?)),
        #[cfg(feature="itrace")]
        ["read", "itrace", g] => Command::ItraceRead(guest(g)?),
        #[cfg(feature="itrace")]
        ["itrace", "stop", g] => Command::ItraceStop(guest(g)?),
        #[cfg(feature="itrace")]
        ["itrace", g, count, secs, trigger, start, len] => {
            use hv_core::itrace::*;
            let instructions = u32num(count)?;
            if !(1..16384).contains(&instructions) { return Err("instruction limit must be 1..16383"); }
            let (start,len) = range(start,len)?;
            let (trigger,pc) = match *trigger {
                "boot" => (BOOT,0), "now" => (NOW,0), s => (ADDRESS,u32num(s)?),
            };
            Command::Itrace(guest(g)?, Config {instructions,seconds:seconds(secs)?,trigger,pc,start,len})
        }
        ["trace", "mmio", addr, len] => {
            let r = range(addr, len)?;
            Command::Trace {
                range: Some(r),
                seconds: 10,
                mask: (1 << 1) | (1 << 2),
            }
        }
        ["trace", "mmio", addr, len, s] => {
            let r = range(addr, len)?;
            Command::Trace {
                range: Some(r),
                seconds: seconds(s)?,
                mask: (1 << 1) | (1 << 2),
            }
        }
        ["trace", "events", s] => Command::Trace {
            range: None,
            seconds: seconds(s)?,
            mask: !7,
        },
        ["trace", "start" | "arm", s] => Command::Trace {
            range: None,
            seconds: seconds(s)?,
            mask: u32::MAX,
        },
        ["trace", "stop"] => Command::Stop,
        ["watch", kind, addr, len, act] | ["watch", kind, addr, len, act, _] => {
            let g = if a.len() == 6 { guest(a[5])? } else { 0 };
            let (addr, size) = range(addr, len)?;
            if size > 8 || (addr & 7) + size > 8 {
                return Err("watch must fit in one aligned doubleword");
            }
            Command::Watch {
                guest: g,
                addr,
                size: size as u8,
                kind: match *kind {
                    "write" => 2,
                    "read" => 1,
                    "access" => 3,
                    _ => return Err("watch write|read|access ADDR LEN dump|start|stop [guest]"),
                },
                action: action(act)? as u8,
            }
        }
        ["watch", "clear", g] => Command::Clear(guest(g)?),
        ["debug", "hang", g, s, r] => {
            let r = u32num(r)?;
            if !(4..=65536).contains(&r) || !r.is_power_of_two() {
                return Err("hang range must be a power of two, 4..65536");
            }
            Command::Hang(guest(g)?, u32num(s)?.min(3600), r)
        }
        ["debug", "range", g, addr, len] => {
            let (a, n) = range(addr, len)?;
            if n > 256 {
                return Err("dump ranges are at most 256 bytes");
            }
            Command::Range(guest(g)?, a, n)
        }
        ["debug", "sample", g, enabled] => Command::Sample(
            guest(g)?,
            match *enabled {
                "on" => true,
                "off" => false,
                _ => return Err("on|off"),
            },
        ),
        ["trigger", "pc", g, pc, act] => Command::Trigger {
            guest: guest(g)?,
            kind: 1,
            addr: u32num(pc)?,
            len: 1,
            action: action(act)?,
        },
        ["trigger", "mmio", g, addr, len, act] => {
            let (a, n) = range(addr, len)?;
            Command::Trigger {
                guest: guest(g)?,
                kind: 2,
                addr: a,
                len: n,
                action: action(act)?,
            }
        }
        ["capture", g] => Command::Capture(guest(g)?),
        ["config", "clear"] => Command::ConfigClear,
        ["config", "show"] => Command::ConfigShow,
        ["dumps"] => Command::Dumps,
        ["crash", "list"] => Command::CrashList,
        ["crash", "get", n] => Command::CrashGet(number(n)?),
        ["crash", "dismiss"] => Command::CrashDismiss,
        _ => return Err("invalid debug command"),
    })
}
fn bounded_len(s: &str) -> Result<usize, &'static str> {
    let n = number(s)?;
    if n == 0 || n > 1 << 20 {
        Err("read length must be 1..1048576")
    } else {
        Ok(n as usize)
    }
}
fn configurable(c: Command) -> bool {
    #[cfg(feature="itrace")]
    if matches!(c, Command::Itrace(..)) { return true; }
    matches!(
        c,
        Command::Watch { .. }
            | Command::Hang(..)
            | Command::Range(..)
            | Command::Sample(..)
            | Command::Trigger { .. }
            | Command::Trace { .. }
    )
}
// Whole-file validation before applying prevents a malformed card config from
// partially arming debug registers. Missing files mean default configuration.
pub fn config_validate(bytes: &[u8]) -> Result<(), &'static str> {
    if bytes.len() > FILE_MAX { return Err("debug configuration too large"); }
    let s = core::str::from_utf8(bytes).map_err(|_| "configuration is not UTF-8")?;
    let mut watches = [0; 2];
    let mut ranges = [0; 2];
    #[cfg(feature="itrace")]
    let mut instructions = [0; 2];
    #[cfg(feature="itrace")]
    let mut triggers = [0; 2];
    for line in s
        .lines()
        .filter(|s| !s.trim().is_empty() && !s.starts_with('#'))
    {
        let c = parse(line)?;
        if !configurable(c) {
            return Err("invalid boot configuration command");
        }
        match c {
            #[cfg(feature="itrace")]
            Command::Itrace(g, ..) => { instructions[g] += 1; }
            #[cfg(feature="itrace")]
            Command::Trigger {guest,..} => {triggers[guest] += 1;}
            Command::Watch { guest, .. } => {
                watches[guest] += 1;
                if watches[guest] > 4 {
                    return Err("too many boot watches");
                }
            }
            Command::Range(g, ..) => {
                ranges[g] += 1;
                if ranges[g] > 4 {
                    return Err("too many boot ranges");
                }
            }
            _ => {}
        }
    }
    #[cfg(feature="itrace")]
    for g in 0..2 {
        if instructions[g] > 1 || instructions[g] != 0 && (watches[g] != 0 || triggers[g] != 0) {
            return Err("one instruction trace per guest, without persistent watches/triggers");
        }
    }
    Ok(())
}
