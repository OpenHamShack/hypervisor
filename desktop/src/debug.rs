//! Typed Pi diagnostics. No raw command editor, guest writes or radio inputs.
use crate::{
    client::{Client, Info},
    image::{crc32, invalid},
};
use std::{
    fmt::Write as _,
    io::{self, BufRead, BufReader, Read, Write},
};

pub const MAX_REPLY: usize = 1 << 20;
/// Recheck the selected run before every operation, including mutations.
/// A reset between this check and the command is still possible on this protocol.
#[derive(Clone)]
pub struct Session {
    pub client: Client,
    tag: String,
    radio: String,
}
impl Session {
    pub fn new(mut client: Client, info: &Info) -> Self {
        client.follow_debug(info);
        Self {
            client,
            tag: info.tag.clone(),
            radio: info.radio.clone(),
        }
    }
    pub fn run(&self, request: &Request) -> io::Result<Vec<u8>> {
        request.command()?;
        let info = self.client.info()?;
        if info.tag != self.tag || info.radio != self.radio {
            return Err(invalid(
                "board run/radio changed; reconnect before debugging",
            ));
        }
        request.run(&self.client)
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum View {
    Guests,
    Tasks,
    Events,
    Perf,
    Dumps,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Access {
    Write,
    Read,
    Access,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    Dump,
    Start,
    Stop,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TraceMode {
    All,
    Events,
    Mmio,
}
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Watch {
    pub guest: u8,
    pub address: u32,
    pub length: u32,
    pub access: Access,
    pub action: Action,
}
#[derive(Clone, Debug)]
pub enum Request {
    View(View),
    DumpList,
    Dump(String),
    Capture(u8),
    TraceStart {
        mode: TraceMode,
        address: u32,
        length: u32,
        seconds: u32,
    },
    TraceStop,
    TraceRead,
    Ram {
        guest: u8,
        offset: u32,
        length: u32,
    },
    Watch(Watch),
    WatchClear(u8),
}
fn guest(g: u8) -> io::Result<()> {
    if g > 1 {
        Err(invalid("guest must be Main (0) or D2 (1)"))
    } else {
        Ok(())
    }
}
fn range(address: u32, length: u32) -> io::Result<()> {
    if length == 0 || address.checked_add(length).is_none() {
        Err(invalid("range is empty or overflows 32-bit addresses"))
    } else {
        Ok(())
    }
}
impl Request {
    pub fn command(&self) -> io::Result<String> {
        Ok(match self {
            Self::View(v) => match v {
                View::Guests => "guests",
                View::Tasks => "tasks",
                View::Events => "events",
                View::Perf => "perf",
                View::Dumps => "dumps",
            }
            .into(),
            Self::DumpList => "card ls debug/dumps".into(),
            Self::Dump(name) => {
                if !dump_name(name) {
                    return Err(invalid("invalid crash dump filename"));
                }
                format!("card get debug/dumps/{name}")
            }
            Self::Capture(g) => {
                guest(*g)?;
                format!("capture {g}")
            }
            Self::TraceStart {
                mode,
                address,
                length,
                seconds,
            } => {
                if !(1..=3600).contains(seconds) {
                    return Err(invalid("trace duration must be 1..3600 seconds"));
                }
                match mode {
                    TraceMode::All => format!("trace start {seconds}"),
                    TraceMode::Events => format!("trace events {seconds}"),
                    TraceMode::Mmio => {
                        range(*address, *length)?;
                        format!("trace mmio {address:#x} {length} {seconds}")
                    }
                }
            }
            Self::TraceStop => "trace stop".into(),
            Self::TraceRead => "read trace".into(),
            Self::Ram {
                guest: g,
                offset,
                length,
            } => {
                guest(*g)?;
                range(*offset, *length)?;
                if *length as usize > MAX_REPLY {
                    return Err(invalid("memdiff reads at most 1 MiB"));
                }
                format!("read ram@{g} {offset} {length}")
            }
            Self::Watch(w) => {
                guest(w.guest)?;
                range(w.address, w.length)?;
                if w.length > 8 || (w.address & 7) + w.length > 8 {
                    return Err(invalid("watch must fit in one aligned 8-byte block"));
                }
                let access = match w.access {
                    Access::Write => "write",
                    Access::Read => "read",
                    Access::Access => "access",
                };
                let action = match w.action {
                    Action::Dump => "dump",
                    Action::Start => "start",
                    Action::Stop => "stop",
                };
                format!(
                    "watch {access} {:#x} {} {action} {}",
                    w.address, w.length, w.guest
                )
            }
            Self::WatchClear(g) => {
                guest(*g)?;
                format!("watch clear {g}")
            }
        })
    }
    pub fn run(&self, client: &Client) -> io::Result<Vec<u8>> {
        let exact = if let Self::Ram { length, .. } = self {
            Some(*length as usize)
        } else {
            None
        };
        client.debug_reply(&self.command()?, exact)
    }
}
fn dump_name(name: &str) -> bool {
    let Some(rest) = name
        .strip_prefix("g0-")
        .or_else(|| name.strip_prefix("g1-"))
    else {
        return false;
    };
    let Some(sequence) = rest.strip_suffix(".bin") else {
        return false;
    };
    !sequence.is_empty() && sequence.len() <= 20 && sequence.bytes().all(|b| b.is_ascii_digit())
}
pub fn dump_list(data: &[u8]) -> io::Result<Vec<String>> {
    let text = std::str::from_utf8(data).map_err(|_| invalid("dump listing is not UTF-8"))?;
    let mut names: Vec<_> = text
        .lines()
        .filter_map(|line| line.split_ascii_whitespace().next())
        .filter(|n| dump_name(n))
        .map(str::to_owned)
        .collect();
    names.sort();
    names.dedup();
    Ok(names)
}
/// Bounded line + exact body, using the same buffered reader throughout.
/// This also accepts plain `ok ...` responses from optional/older features.
pub fn reply<S: Read + Write>(
    s: &mut BufReader<S>,
    command: &str,
    exact: Option<usize>,
) -> io::Result<Vec<u8>> {
    writeln!(s.get_mut(), "{command}")?;
    s.get_mut().flush()?;
    let mut head = Vec::new();
    s.take(4097).read_until(b'\n', &mut head)?;
    if head.len() > 4096 || head.last() != Some(&b'\n') {
        return Err(invalid("invalid diagnostic reply line"));
    }
    let text = std::str::from_utf8(&head)
        .map_err(|_| invalid("diagnostic header is not UTF-8"))?
        .trim_end();
    let words: Vec<_> = text.split_ascii_whitespace().collect();
    if words.first() != Some(&"ok") {
        return Err(invalid(text));
    }
    if words.len() == 3 && words[1].bytes().all(|b| b.is_ascii_digit()) {
        let length: usize = words[1]
            .parse()
            .map_err(|_| invalid("bad diagnostic length"))?;
        if length > MAX_REPLY {
            return Err(invalid("diagnostic reply exceeds 1 MiB"));
        }
        if exact.is_some_and(|n| n != length) {
            return Err(invalid("diagnostic reply length mismatch"));
        }
        if words[2].len() != 8 {
            return Err(invalid("bad diagnostic CRC"));
        }
        let sum = u32::from_str_radix(words[2], 16).map_err(|_| invalid("bad diagnostic CRC"))?;
        let mut data = vec![0; length];
        s.read_exact(&mut data)?;
        if crc32(&data) != sum {
            return Err(invalid("diagnostic CRC mismatch"));
        }
        Ok(data)
    } else if exact.is_some() {
        Err(invalid("expected a framed binary diagnostic reply"))
    } else {
        Ok(head)
    }
}

fn u32le(b: &[u8], i: usize) -> u32 {
    u32::from_le_bytes(b[i..i + 4].try_into().unwrap())
}
fn u64le(b: &[u8], i: usize) -> u64 {
    u64::from_le_bytes(b[i..i + 8].try_into().unwrap())
}
fn event(b: &[u8]) -> io::Result<String> { event_in(b, false) }
fn event_in(b: &[u8], instruction: bool) -> io::Result<String> {
    if b.len() != 32 || u32le(b, 28) != 0 {
        return Err(invalid("invalid event record"));
    }
    let kind = if instruction { match b[10] {
        1 => "mmio-read", 2 => "mmio-write", 12 => "pc", 13 => "irq-taken",
        14 => "timer-read", _ => return Err(invalid("invalid instruction event")),
    }} else { match b[10] {
        0 => "sample",
        1 => "mmio-read",
        2 => "mmio-write",
        3 => "irq-assert",
        4 => "irq-inject",
        6 => "timer",
        7 => "trap",
        8 => "cs2-write",
        9 => "watch/pc",
        10 => "sgi",
        11 => "host-ipi",
        12 => "host-irq", 13 => "irq-ack", 20 => "dialog", 21 => "dialog-register",
        22 => "dialog-caller", 23 => "dialog-image-hash", 24 => "dialog-variable",
        _ => "unknown",
    }};
    Ok(format!(
        "ticks={} guest={} core={} {kind}({}) width={} pc={:#010x} address={:#010x} value={:#010x} extra={:#x}",
        u64le(b, 0),
        b[8],
        b[9],
        b[10],
        b[11],
        u32le(b, 12),
        u32le(b, 16),
        u32le(b, 20),
        u32le(b, 24)
    ))
}
/// Decode IHVDBG1/IHVDMP1/IHVINS1, keeping event IDs in their format context.
pub fn decode(b: &[u8]) -> io::Result<String> {
    if b.len() > MAX_REPLY {
        return Err(invalid("capture exceeds 1 MiB"));
    }
    let mut out = String::new();
    match b.get(..8) {
        Some(b"IHVDBG1\0") => {
            if b.len() < 40
                || u64le(b, 8) == 0
                || u32le(b, 36) != 32
                || (b.len() - 40) % 32 != 0
                || (b.len() - 40) / 32 != u32le(b, 32) as usize
            {
                return Err(invalid("invalid trace framing"));
            }
            writeln!(
                out,
                "IHVDBG1 counter_hz={} overwritten={} concurrent_misses={} events={}",
                u64le(b, 8),
                u64le(b, 16),
                u64le(b, 24),
                u32le(b, 32)
            )
            .unwrap();
            for row in b[40..].chunks_exact(32) {
                writeln!(out, "{}", event(row)?).unwrap();
            }
        }
        Some(b"IHVINS1\0") => {
            if b.len() < 64 || u64le(b, 8) == 0 || u32le(b, 20) != 32 || u32le(b, 60) != 0 {
                return Err(invalid("invalid instruction trace header"));
            }
            let count = u32le(b, 16) as usize;
            let reason = u32le(b, 24);
            let instructions = u32le(b, 28);
            let capacity = u32le(b, 32);
            let limit = u32le(b, 36);
            if count > capacity as usize || capacity > 16384 || limit == 0 || limit >= capacity
                || !(1..=5).contains(&reason) || b.len() != 64 + count * 32
                || u32le(b, 40) > 2 || u32le(b, 52) == 0
                || u32le(b, 48) as u64 + u32le(b, 52) as u64 > 1u64 << 32
                || !(1..=3600).contains(&u32le(b, 56)) {
                return Err(invalid("invalid instruction trace bounds"));
            }
            writeln!(out, "IHVINS1 counter_hz={} reason={reason} instructions={instructions} limit={limit}", u64le(b, 8)).unwrap();
            let mut pcs = 0;
            let mut previous = None;
            for row in b[64..].chunks_exact(32) {
                let kind = row[10]; let width = row[11]; let ticks = u64le(row, 0);
                if row[8] > 1 || row[9] > 3 || u32le(row, 24) != 0
                    || (matches!(kind, 1 | 2 | 14) && !matches!(width, 1 | 2 | 4))
                    || (matches!(kind, 12 | 13) && (width != 0 || u32le(row, 16) != 0))
                    || (kind == 13 && !matches!(u32le(row, 20), 0x11 | 0x12))
                    || previous.is_some_and(|(guest, time)| guest != row[8] || ticks < time) {
                    return Err(invalid("invalid instruction event"));
                }
                previous = Some((row[8], ticks));
                pcs += u32::from(kind == 12);
                writeln!(out, "{}", event_in(row, true)?).unwrap();
            }
            if pcs != instructions || instructions > limit || (reason == 1 && instructions != limit) {
                return Err(invalid("instruction count does not match records"));
            }
        }
        Some(b"IHVDMP1\0") => {
            if b.len() < 32 || u64le(b, 8) == 0 {
                return Err(invalid("invalid dump header"));
            }
            let reason = match u32le(b, 28) {
                1 => "stuck",
                2 => "data-abort",
                3 => "halt-leaf",
                4 => "watch",
                5 => "manual",
                6 => "pc",
                7 => "mmio",
                8 => "undefined", 9 => "prefetch-abort", 10 => "sampled-abort",
                11 => "error-dialog",
                _ => "unknown",
            };
            writeln!(
                out,
                "IHVDMP1 counter_hz={} ticks={} guest={} reason={reason}({})",
                u64le(b, 8),
                u64le(b, 16),
                u32le(b, 24),
                u32le(b, 28)
            )
            .unwrap();
            let mut at = 32;
            while at < b.len() {
                if b.len() - at < 8 {
                    return Err(invalid("short dump section"));
                }
                let kind = u32le(b, at);
                let len = u32le(b, at + 4) as usize;
                at += 8;
                if len > b.len() - at {
                    return Err(invalid("truncated dump section"));
                }
                let part = &b[at..at + len];
                at += len;
                writeln!(out, "section={kind} bytes={len}").unwrap();
                match kind {
                    1 => {
                        if len != 244 {
                            return Err(invalid("invalid register section"));
                        }
                        for (i, name) in [
                            "r0", "r1", "r2", "r3", "r4", "r5", "r6", "r7", "r8", "r9", "r10",
                            "r11", "r12", "sp", "lr", "pc", "cpsr",
                        ]
                        .iter()
                        .enumerate()
                        {
                            writeln!(out, "{name}={:#010x}", u32le(part, i * 4)).unwrap();
                        }
                        for i in 17..48 {
                            writeln!(out, "banked[{}]={:#010x}", i - 17, u32le(part, i * 4))
                                .unwrap();
                        }
                        for (i, name) in [
                            "SCTLR", "TTBCR", "TTBR0", "TTBR1", "DACR", "VBAR", "DFSR", "DFAR",
                            "IFSR", "IFAR", "SPSR_abt", "SPSR_irq", "SPSR_fiq",
                        ]
                        .iter()
                        .enumerate()
                        {
                            writeln!(out, "{name}={:#010x}", u32le(part, (48 + i) * 4)).unwrap();
                        }
                    }
                    3 | 4 | 9 | 11 => {
                        writeln!(out, "{}", event(part)?).unwrap();
                    }
                    2 | 5 => {
                        if len < 8 || u32le(part, 4) as usize != len - 8 {
                            return Err(invalid("invalid memory section"));
                        }
                        writeln!(out, "address={:#010x}", u32le(part, 0)).unwrap();
                        hex(&mut out, &part[8..]);
                    }
                    6 => {
                        if len != 16 || !matches!(u32le(part, 0), 1 | 2 | 5 | 6) {
                            return Err(invalid("invalid stack walk entry"));
                        }
                        writeln!(out, "method={} mode={:#x} slot={:#010x} pc={:#010x}",
                                 u32le(part, 0), u32le(part, 4), u32le(part, 8), u32le(part, 12)).unwrap();
                    }
                    7 => {
                        if len != 32 { return Err(invalid("invalid fault extension")); }
                        for (i, name) in ["SPSR_svc", "SPSR_und", "ESR_EL2", "FAR_EL2", "HPFAR_lo", "HPFAR_hi", "fault_pc", "interrupted_cpsr"].iter().enumerate() {
                            writeln!(out, "{name}={:#010x}", u32le(part, i * 4)).unwrap();
                        }
                    }
                    8 => {
                        if len != 72 || u32le(part, 0) != 1 { return Err(invalid("invalid image identity")); }
                        let radio = std::str::from_utf8(&part[4..20]).map_err(|_| invalid("invalid radio identity"))?.trim_end_matches('\0');
                        writeln!(out, "radio={radio} core={} uptime_ticks={} boot_ticks={}", u32le(part, 68), u64le(part, 52), u64le(part, 60)).unwrap();
                        write!(out, "image_sha256=").unwrap();
                        for v in &part[20..52] { write!(out, "{v:02x}").unwrap(); }
                        out.push('\n');
                    }
                    10 => {
                        if len != 12 { return Err(invalid("invalid history bounds")); }
                        writeln!(out, "trace_tail={} irq_tail_per_core={} concurrent_irq_misses={}", u32le(part, 0), u32le(part, 4), u32le(part, 8)).unwrap();
                    }
                    _ => hex(&mut out, part),
                }
            }
        }
        _ => {
            return Err(invalid(
                "unknown capture magic (legacy fwtrace requires tools/fw_trace.py)",
            ));
        }
    }
    Ok(out)
}
fn hex(out: &mut String, b: &[u8]) {
    for row in b.chunks(16) {
        for v in row {
            write!(out, "{v:02x} ").unwrap();
        }
        out.push('\n');
    }
}
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Change {
    pub offset: u32,
    pub before: u8,
    pub after: u8,
}
pub fn memdiff(offset: u32, before: &[u8], after: &[u8]) -> io::Result<Vec<Change>> {
    if before.len() != after.len() || before.len() > MAX_REPLY {
        return Err(invalid("snapshot sizes differ or exceed 1 MiB"));
    }
    range(offset, before.len() as u32)?;
    Ok(before
        .iter()
        .zip(after)
        .enumerate()
        .filter_map(|(i, (&a, &b))| {
            (a != b).then_some(Change {
                offset: offset + i as u32,
                before: a,
                after: b,
            })
        })
        .collect())
}
