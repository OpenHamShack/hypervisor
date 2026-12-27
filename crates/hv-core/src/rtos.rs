//! Read-only RTX 4 introspection. Layout facts: ref/rtos-and-tasks.md.
//! All image addresses and stack-paint policy arrive in an IHVRTX01 descriptor.
//!
//! Wire format: magic[8], SHA-256[32], then 18 little-endian u32 words:
//! image base/length, RAM base/length, active table, slot count, os_tsk,
//! ready head, delay head, timer-head pointer, idle TCB, default stack bytes,
//! tick Hz, paint enabled/word, queue count, timer count, reserved (zero).
//! Queue CB addresses and timer CB candidates follow, each an array of u32.
use core::fmt::Write;


pub const HEADER: usize = 112;
pub const MAX_OBJECTS: usize = 256;
pub const MAX_DESCRIPTOR: usize = HEADER + MAX_OBJECTS * 8;
pub type Result<T> = core::result::Result<T, &'static str>;

#[derive(Clone, Copy)]
pub struct Descriptor<'a> {
    bytes: &'a [u8],
}
impl<'a> Descriptor<'a> {
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        if bytes.len() < HEADER || bytes.len() > MAX_DESCRIPTOR || &bytes[..8] != b"IHVRTX01" {
            return Err("invalid RTOS descriptor header");
        }
        let d = Self { bytes };
        let nq = d.word(15) as usize;
        let nt = d.word(16) as usize;
        if nq > MAX_OBJECTS
            || nt > MAX_OBJECTS
            || bytes.len() != HEADER + (nq + nt) * 4
            || d.word(17) != 0
            || d.word(13) > 1
            || !(1..=254).contains(&d.slots())
            || d.word(3) == 0
            || d.word(3) > 64 << 20
            || d.ram_base() as u64 + d.ram_len() as u64 > 1u64 << 32
            || d.word(12) == 0
            || d.word(11) < 64
            || d.word(11) > 65532
            || d.word(11) % 4 != 0
        {
            return Err("invalid RTOS descriptor dimensions");
        }
        d.offset(d.word(0), d.word(1) as usize)?;
        if d.word(1) == 0 {
            return Err("empty RTOS image");
        }
        for (a, n) in [
            (d.word(4), d.slots() * 4),
            (d.word(6), 8),
            (d.word(7), 8),
            (d.word(8), 24),
            (d.word(9), 4),
            (d.word(10), 52),
        ] {
            if a % 4 != 0 {
                return Err("unaligned RTOS root");
            }
            d.offset(a, n)?;
        }
        for a in d.queues().chain(d.timers()) {
            d.offset(a, 20)?;
            if a % 4 != 0 {
                return Err("unaligned RTOS object");
            }
        }
        Ok(d)
    }
    pub fn word(self, n: usize) -> u32 {
        u32::from_le_bytes(self.bytes[40 + n * 4..44 + n * 4].try_into().unwrap())
    }
    pub fn slots(self) -> usize {
        self.word(5) as usize
    }
    pub fn ram_base(self) -> u32 {
        self.word(2)
    }
    pub fn ram_len(self) -> usize {
        self.word(3) as usize
    }
    pub fn offset(self, addr: u32, size: usize) -> Result<usize> {
        let off = addr
            .checked_sub(self.ram_base())
            .ok_or("RTOS address outside guest RAM")? as usize;
        if off > self.ram_len() || size > self.ram_len() - off {
            return Err("RTOS address outside guest RAM");
        }
        Ok(off)
    }
    pub fn matches(self, base: u32, image: &[u8]) -> bool {
        base == self.word(0)
            && image.len() == self.word(1) as usize
            && crate::sha256::digest(image)[..] == self.bytes[8..40]
    }
    fn addresses(self, start: usize, count: usize) -> impl Iterator<Item = u32> + 'a {
        self.bytes[HEADER + start * 4..HEADER + (start + count) * 4]
            .chunks_exact(4)
            .map(|b| u32::from_le_bytes(b.try_into().unwrap()))
    }
    fn queues(self) -> impl Iterator<Item = u32> + 'a {
        self.addresses(0, self.word(15) as usize)
    }
    fn timers(self) -> impl Iterator<Item = u32> + 'a {
        self.addresses(self.word(15) as usize, self.word(16) as usize)
    }
}

/// Implementations must read only the selected guest's RAM and refuse MMIO.
pub trait Memory {
    fn read(&self, addr: u32, out: &mut [u8]) -> Result<()>;
}
pub struct SliceMemory<'a> {
    pub base: u32,
    pub bytes: &'a [u8],
}
impl Memory for SliceMemory<'_> {
    fn read(&self, addr: u32, out: &mut [u8]) -> Result<()> {
        let off = addr.checked_sub(self.base).ok_or("RAM address")? as usize;
        let src = self
            .bytes
            .get(off..off.checked_add(out.len()).ok_or("RAM overflow")?)
            .ok_or("RAM range")?;
        out.copy_from_slice(src);
        Ok(())
    }
}
struct View<'a, M: Memory> {
    d: Descriptor<'a>,
    m: &'a M,
}
fn u16at(b: &[u8], n: usize) -> u16 {
    u16::from_le_bytes(b[n..n + 2].try_into().unwrap())
}
fn u32at(b: &[u8], n: usize) -> u32 {
    u32::from_le_bytes(b[n..n + 4].try_into().unwrap())
}
impl<M: Memory> View<'_, M> {
    fn read<const N: usize>(&self, a: u32) -> Result<[u8; N]> {
        if a % 4 != 0 {
            return Err("unaligned RTOS pointer");
        }
        self.d.offset(a, N)?;
        let mut b = [0; N];
        self.m.read(a, &mut b)?;
        Ok(b)
    }
    fn word(&self, a: u32) -> Result<u32> {
        Ok(u32at(&self.read::<4>(a)?, 0))
    }
    fn tcb(&self, a: u32) -> Result<[u8; 52]> {
        let b = self.read::<52>(a)?;
        if b[0] != 0 || b[1] > 9 || !(b[3] == 255 || (b[3] > 0 && b[3] as usize <= self.d.slots()))
        {
            return Err("invalid RTX task control block (live read; retry)");
        }
        Ok(b)
    }
    fn blocked(&self, a: u32, t: &[u8; 52]) -> Result<u32> {
        let kind = match t[1] {
            7 => 2,
            8 => 1,
            9 => 3,
            _ => return Ok(0),
        };
        let mut p = u32at(t, 8);
        for _ in 0..=self.d.slots() {
            if p == 0 || p == a {
                return Err("broken RTX wait list");
            }
            let b = self.read::<12>(p)?;
            if b[0] == kind {
                return Ok(p);
            }
            if b[0] != 0 {
                return Err("unexpected RTX wait object");
            }
            self.tcb(p)?;
            p = u32at(&b, 8);
        }
        Err("cyclic RTX wait list")
    }
}
pub fn state(n: u8) -> &'static str {
    [
        "inactive",
        "ready",
        "running",
        "delay",
        "interval",
        "wait-or",
        "wait-and",
        "semaphore",
        "message",
        "mutex",
    ]
    .get(n as usize)
    .copied()
    .unwrap_or("unknown")
}

/// A bounded live report, not an atomic scheduler snapshot. A stopped guest is
/// stable. No messages, callbacks or timer functions are invoked.
pub fn report(d: Descriptor<'_>, m: &impl Memory, out: &mut (impl Write + ?Sized)) -> Result<()> {
    let v = View { d, m };
    let running = v.word(d.word(6))?;
    let mut tasks = [0u32; 256];
    let mut n = 0;
    for i in 0..d.slots() {
        let a = v.word(d.word(4) + i as u32 * 4)?;
        if a != 0 {
            let t = v.tcb(a)?;
            if t[3] as usize != i + 1 || tasks[..n].contains(&a) {
                return Err("RTX task table id mismatch");
            }
            tasks[n] = a;
            n += 1;
        }
    }
    let idle = d.word(10);
    if !tasks[..n].contains(&idle) {
        let t = v.tcb(idle)?;
        if t[3] != 255 {
            return Err("invalid RTX idle task");
        }
        tasks[n] = idle;
        n += 1;
    }
    if !tasks[..n].contains(&running) {
        return Err("RTX current task is not active (not initialized or live read)");
    }
    let mut ready = [0u32; 256];
    let mut nr = 0;
    let mut p = v.word(d.word(7) + 4)?;
    while p != 0 {
        if nr >= d.slots() || ready[..nr].contains(&p) || !tasks[..n].contains(&p) {
            return Err("broken RTX ready list");
        }
        let t = v.tcb(p)?;
        if t[1] != 1 {
            return Err("RTX ready list changed; retry");
        }
        ready[nr] = p;
        nr += 1;
        p = u32at(&t, 4);
    }
    writeln!(
        out,
        "RTX4 live tick_hz={} tasks={} ready={} (idle included)",
        d.word(12),
        n,
        nr
    )
    .map_err(|_| "RTOS output")?;
    let mut queues = [0u32; MAX_OBJECTS];
    let mut required = [false; MAX_OBJECTS];
    let mut nq = 0;
    for a in d.queues() {
        queues[nq] = a;
        nq += 1;
    }
    for &a in &tasks[..n] {
        let t = v.tcb(a)?;
        write!(out,"task id={} tcb={a:#010x} entry={:#010x} state={} priority={} base={} current={} ready={}",t[3],u32at(&t,48),state(t[1]),t[2],t[36],a==running,ready[..nr].contains(&a)).map_err(|_|"RTOS output")?;
        match t[1] {
            3 | 4 => write!(
                out,
                " blocked=delay-list:{:#010x} delta_ticks={} interval_ticks={}",
                d.word(8),
                u16at(&t, 20),
                u16at(&t, 22)
            ),
            5 | 6 => write!(
                out,
                " blocked=events:{:#06x} signals={:#06x}",
                u16at(&t, 26),
                u16at(&t, 24)
            ),
            7..=9 => {
                let obj = v.blocked(a, &t)?;
                if t[1] == 8 {
                    let i = if let Some(i) = queues[..nq].iter().position(|&a| a == obj) {
                        i
                    } else {
                        if nq == MAX_OBJECTS {
                            return Err("too many RTX queues");
                        }
                        queues[nq] = obj;
                        nq += 1;
                        nq - 1
                    };
                    required[i] = true;
                }
                write!(out, " blocked={}:{obj:#010x}", state(t[1]))
            }
            _ => write!(out, " blocked=none"),
        }
        .map_err(|_| "RTOS output")?;
        let base = u32at(&t, 44);
        let sp = u32at(&t, 40);
        let size = match u16at(&t, 38) {
            0 => d.word(11),
            n => n as u32,
        };
        if size < 64 || size > 65532 || size % 4 != 0 {
            return Err("invalid RTX stack size");
        }
        d.offset(base, size as usize)?;
        let guard = v.word(base)? == 0xe25a2ea5;
        write!(
            out,
            " stack_bytes={size} guard={}",
            if guard { "ok" } else { "DAMAGED" }
        )
        .map_err(|_| "RTOS output")?;
        if a != running && sp >= base && (sp as u64) < base as u64 + size as u64 {
            write!(
                out,
                " saved_sp_used={}",
                base as u64 + size as u64 - sp as u64
            )
            .map_err(|_| "RTOS output")?;
        }
        if d.word(13) == 1 && guard {
            let mut unused = 4;
            while unused < size && v.word(base + unused)? == d.word(14) {
                unused += 4;
            }
            writeln!(
                out,
                " high_water_used={} free_min={} (paint)",
                size - unused,
                unused - 4
            )
        } else {
            writeln!(
                out,
                " high_water_used=unknown (stack not painted or guard damaged)"
            )
        }
        .map_err(|_| "RTOS output")?;
    }
    let mut shown = 0;
    for (i, &a) in queues[..nq].iter().enumerate() {
        let q = v.read::<16>(a)?;
        if q[0] != 1 {
            continue;
        }
        let (first, last, count, depth) =
            (u16at(&q, 8), u16at(&q, 10), u16at(&q, 12), u16at(&q, 14));
        if depth == 0
            || count > depth
            || first >= depth
            || last >= depth
            || q[1] > 3
            || d.offset(a, 16 + depth as usize * 4).is_err()
        {
            if required[i] {
                return Err("invalid RTX queue (live read; retry)");
            }
            continue;
        }
        writeln!(
            out,
            "queue cb={a:#010x} depth={depth} count={count} wait_head={:#010x}",
            u32at(&q, 4)
        )
        .map_err(|_| "RTOS output")?;
        shown += 1;
    }
    writeln!(
        out,
        "queues={shown} (static definitions and task wait objects)"
    )
    .map_err(|_| "RTOS output")?;
    let mut active = [0u32; MAX_OBJECTS];
    let mut due = [0u32; MAX_OBJECTS];
    let mut na = 0;
    let mut ticks = 0u32;
    p = v.word(d.word(9))?;
    while p != 0 {
        if na == MAX_OBJECTS || active[..na].contains(&p) {
            return Err("cyclic or overlong RTX timer list");
        }
        let t = v.read::<20>(p)?;
        if t[4] != 2 || t[5] > 1 {
            return Err("invalid active RTX timer");
        }
        ticks = ticks
            .checked_add(u16at(&t, 8) as u32)
            .ok_or("timer tick overflow")?;
        active[na] = p;
        due[na] = ticks;
        na += 1;
        p = u32at(&t, 0);
    }
    let mut seen = [0u32; MAX_OBJECTS];
    let mut ns = 0;
    for a in active[..na].iter().copied().chain(d.timers()) {
        if seen[..ns].contains(&a) {
            continue;
        }
        if ns == MAX_OBJECTS {
            return Err("too many RTX timers");
        }
        seen[ns] = a;
        ns += 1;
        let t = v.read::<20>(a)?;
        if t[4] == 0 {
            continue;
        }
        if !(1..=2).contains(&t[4]) || t[5] > 1 || u16at(&t, 6) != 0 {
            continue;
        }
        let definition = u32at(&t, 16);
        let def = match v.read::<8>(definition) {
            Ok(def) => def,
            Err(e) => {
                if active[..na].contains(&a) {
                    return Err(e);
                }
                continue;
            }
        };
        if u32at(&def, 4) != a {
            continue;
        }
        write!(out,"timer cb={a:#010x} state={} periodic={} period_ticks={} callback={:#010x} argument={:#010x}",if t[4]==2 {"active"}else{"stopped"},t[5]==1,u16at(&t,10),u32at(&def,0),u32at(&t,12)).map_err(|_|"RTOS output")?;
        if let Some(i) = active[..na].iter().position(|&p| p == a) {
            write!(out, " due_ticks={}", due[i]).map_err(|_| "RTOS output")?;
        }
        writeln!(out).map_err(|_| "RTOS output")?;
    }
    writeln!(out, "active_timers={na}").map_err(|_| "RTOS output")?;
    Ok(())
}
