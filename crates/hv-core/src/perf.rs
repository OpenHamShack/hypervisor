//! Always-on, owner-core counters. Hot paths never lock or allocate. Only
//! publication (at most 10 Hz/core) touches cache lines read by the control core.
use core::sync::atomic::{AtomicU64, Ordering};

pub const CORES: usize = 4;
pub const DEVICES: usize = 48;
pub const TASKS: usize = 3;
pub const PANEL: usize = 0;
pub const AUDIO: usize = 1;
pub const NETWORK: usize = 2;
const WORDS: usize = 80 + DEVICES * 4;

/// Assembly-owned boundaries, relative to the architectural counter. The
/// final restore/ERET and initial vector saves fall in the guest interval.
#[repr(C)]
#[derive(Default, Clone, Copy)]
pub struct Timing {
    pub resumed: u64,
    pub entered: u64,
    pub host: u64,
    pub guest: u64,
}
impl Timing {
    pub const fn new() -> Self {
        Self {
            resumed: 0,
            entered: 0,
            host: 0,
            guest: 0,
        }
    }
}

#[derive(Clone, Copy)]
struct Device {
    name: &'static str,
    count: u64,
    ticks: u64,
}
const EMPTY: Device = Device {
    name: "",
    count: 0,
    ticks: 0,
};

#[cfg_attr(
    not(all(target_arch = "aarch64", target_os = "none")),
    allow(dead_code)
)]
pub struct Recorder {
    classes: [u64; 64],
    timer: u64,
    services: u64,
    wfx: [u64; 2],
    irqs: u64,
    devices: [Device; DEVICES],
    last: usize,
    tasks: [u64; TASKS],
    assertions: [u64; 1024],
    latency: [u64; 3], // count, sum, maximum: assert -> LR write / VI assertion
    published: u64,
    origin: u64,
}
#[cfg_attr(
    not(all(target_arch = "aarch64", target_os = "none")),
    allow(dead_code)
)]
impl Recorder {
    pub const fn new() -> Self {
        Self {
            classes: [0; 64],
            timer: 0,
            services: 0,
            wfx: [0; 2],
            irqs: 0,
            devices: [EMPTY; DEVICES],
            last: 0,
            tasks: [0; TASKS],
            assertions: [0; 1024],
            latency: [0; 3],
            published: 0,
            origin: 0,
        }
    }
    pub fn mmio(&mut self, name: &'static str, ticks: u64) {
        let same = |d: &Device| core::ptr::eq(d.name, name) || d.name == name;
        let i = if same(&self.devices[self.last]) {
            self.last
        } else {
            self.devices[..DEVICES - 1]
                .iter()
                .position(|d| d.name.is_empty() || same(d))
                .unwrap_or(DEVICES - 1)
        };
        self.last = i;
        let d = &mut self.devices[i];
        d.name = if i == DEVICES - 1 { "overflow" } else { name };
        d.count = d.count.wrapping_add(1);
        d.ticks = d.ticks.wrapping_add(ticks);
    }
    fn asserted(&mut self, id: u32, now: u64) {
        if let Some(t) = self.assertions.get_mut(id as usize)
            && *t == 0 {
            *t = now.max(1);
        }
    }
    fn injected(&mut self, id: u32, now: u64) {
        if let Some(t) = self.assertions.get_mut(id as usize)
            && *t != 0 {
            let dt = now.saturating_sub(*t);
            self.latency[0] += 1;
            self.latency[1] = self.latency[1].wrapping_add(dt);
            self.latency[2] = self.latency[2].max(dt);
            *t = 0;
        }
    }
    fn words(&self, at: u64, freq: u64, timing: Option<Timing>, cpacr: u64) -> [u64; WORDS] {
        let mut w = [0; WORDS];
        w[0] = at;
        w[1] = freq;
        let t = timing.unwrap_or(Timing {
            host: at.saturating_sub(self.origin),
            ..Timing::new()
        });
        w[2] = t.host;
        w[3] = t.guest;
        w[4..68].copy_from_slice(&self.classes);
        w[4 + crate::esr::ec::CP15_32 as usize] =
            w[4 + crate::esr::ec::CP15_32 as usize].wrapping_add(cpacr);
        w[68] = self.timer;
        w[69] = self.irqs;
        w[70..73].copy_from_slice(&self.latency);
        w[73..76].copy_from_slice(&self.tasks);
        w[76] = self.services;
        w[77..79].copy_from_slice(&self.wfx);
        for (i, d) in self.devices.iter().enumerate() {
            let mut name = [0; 16];
            let n = name.len().min(d.name.len());
            name[..n].copy_from_slice(&d.name.as_bytes()[..n]);
            let j = 80 + i * 4;
            w[j] = u64::from_le_bytes(name[..8].try_into().unwrap());
            w[j + 1] = u64::from_le_bytes(name[8..].try_into().unwrap());
            w[j + 2] = d.count;
            w[j + 3] = d.ticks;
        }
        w
    }
}

pub struct Snapshot {
    seq: AtomicU64,
    words: [AtomicU64; WORDS],
}
impl Snapshot {
    const fn new() -> Self {
        Self {
            seq: AtomicU64::new(0),
            words: [const { AtomicU64::new(0) }; WORDS],
        }
    }
    #[cfg_attr(
        not(all(target_arch = "aarch64", target_os = "none")),
        allow(dead_code)
    )]
    fn publish(&self, words: [u64; WORDS]) {
        // All words are atomic; SeqCst keeps the odd/even bracket ordered
        // even on Arm, with no data race on a concurrent reader.
        self.seq.fetch_add(1, Ordering::SeqCst);
        for (out, v) in self.words.iter().zip(words) {
            out.store(v, Ordering::SeqCst);
        }
        self.seq.fetch_add(1, Ordering::SeqCst);
    }
    fn read(&self) -> Option<[u64; WORDS]> {
        // Bounded: never spin on a preempted owner. The caller can retry.
        for _ in 0..3 {
            let before = self.seq.load(Ordering::SeqCst);
            if before & 1 != 0 {
                continue;
            }
            let w = core::array::from_fn(|i| self.words[i].load(Ordering::SeqCst));
            if before == self.seq.load(Ordering::SeqCst) {
                return Some(w);
            }
        }
        None
    }
}
static SNAPSHOTS: [Snapshot; CORES] = [const { Snapshot::new() }; CORES];

/// Versioned, bounded text stream, terminated by a dot. No guest data.
pub fn report(out: &mut impl core::fmt::Write, radio: &str) -> core::fmt::Result {
    writeln!(out, "perf version=1 radio={radio}")?;
    for (core, snapshot) in SNAPSHOTS.iter().enumerate() {
        let Some(w) = snapshot.read() else {
            writeln!(out, "busy core={core}")?;
            continue;
        };
        if w[1] == 0 {
            continue;
        }
        writeln!(
            out,
            "core id={core} at={} freq={} host={} guest={} timer={} irq={} latency_n={} latency_sum={} latency_max={} panel={} audio={} network={} services={} wfi={} wfe={}",
            w[0],
            w[1],
            w[2],
            w[3],
            w[68],
            w[69],
            w[70],
            w[71],
            w[72],
            w[73],
            w[74],
            w[75],
            w[76],
            w[77],
            w[78]
        )?;
        for ec in 0..64 {
            if w[4 + ec] != 0 {
                writeln!(out, "trap core={core} ec={ec} count={}", w[4 + ec])?;
            }
        }
        for i in 0..DEVICES {
            let j = 80 + i * 4;
            if w[j + 2] == 0 {
                continue;
            }
            let mut name = [0; 16];
            name[..8].copy_from_slice(&w[j].to_le_bytes());
            name[8..].copy_from_slice(&w[j + 1].to_le_bytes());
            let n = name.iter().position(|&b| b == 0).unwrap_or(16);
            let name = core::str::from_utf8(&name[..n]).unwrap_or("device");
            writeln!(
                out,
                "mmio core={core} device={name} count={} ticks={}",
                w[j + 2],
                w[j + 3]
            )?;
        }
    }
    writeln!(out, ".")
}

#[cfg(all(target_arch = "aarch64", target_os = "none"))]
mod runtime {
    use super::*;
    use core::cell::UnsafeCell;
    struct Local(UnsafeCell<Recorder>);
    // Each slot is accessed only by its corresponding physical core,
    // with exceptions masked in EL2. No mutable borrow escapes with().
    unsafe impl Sync for Local {}
    static LOCAL: [Local; CORES] = [const { Local(UnsafeCell::new(Recorder::new())) }; CORES];
    fn core_id() -> usize {
        let id: u64;
        unsafe {
            // nomem: physical core identity is fixed and independent of memory.
            core::arch::asm!("mrs {}, mpidr_el1", out(reg) id, options(nomem, nostack, preserves_flags));
        }
        (id & 0xff) as usize
    }
    pub fn with(f: impl FnOnce(&mut Recorder)) {
        let id = core_id();
        if let Some(local) = LOCAL.get(id) {
            f(unsafe { &mut *local.0.get() });
        }
    }
    pub fn publish(timing: Option<Timing>, cpacr: u64) {
        let at = crate::arch::cntpct_el0();
        let freq = crate::arch::cntfrq_el0();
        with(|r| {
            if r.origin == 0 {
                r.origin = at;
            }
            if at.wrapping_sub(r.published) < freq / 10 {
                return;
            }
            r.published = at;
            let id = core_id();
            SNAPSHOTS[id].publish(r.words(at, freq, timing, cpacr));
        });
    }
}

pub fn trap(kind: u64, syndrome: u64) {
    #[cfg(all(target_arch = "aarch64", target_os = "none"))]
    runtime::with(|r| {
        if kind == 0 {
            let ec = crate::esr::class(syndrome) as usize;
            r.classes[ec] = r.classes[ec].wrapping_add(1);
            if ec == crate::esr::ec::WFX as usize {
                let n = &mut r.wfx[(syndrome & 1) as usize];
                *n = n.wrapping_add(1);
            }
        } else if kind == 1 || kind == 2 {
            r.irqs = r.irqs.wrapping_add(1);
        }
    });
    #[cfg(not(all(target_arch = "aarch64", target_os = "none")))]
    let _ = (kind, syndrome);
}
pub fn timer_service() {
    #[cfg(all(target_arch = "aarch64", target_os = "none"))]
    runtime::with(|r| r.services = r.services.wrapping_add(1));
}
pub fn timer() {
    #[cfg(all(target_arch = "aarch64", target_os = "none"))]
    runtime::with(|r| r.timer = r.timer.wrapping_add(1));
}
pub fn mmio(name: &'static str, ticks: u64) {
    #[cfg(all(target_arch = "aarch64", target_os = "none"))]
    runtime::with(|r| r.mmio(name, ticks));
    #[cfg(not(all(target_arch = "aarch64", target_os = "none")))]
    let _ = (name, ticks);
}
pub fn irq_assert(id: u32) {
    #[cfg(all(target_arch = "aarch64", target_os = "none"))]
    runtime::with(|r| r.asserted(id, crate::arch::cntpct_el0()));
    #[cfg(not(all(target_arch = "aarch64", target_os = "none")))]
    let _ = id;
}
pub fn irq_cancel(id: u32) {
    #[cfg(all(target_arch = "aarch64", target_os = "none"))]
    runtime::with(|r| {
        if let Some(t) = r.assertions.get_mut(id as usize) {
            *t = 0;
        }
    });
    #[cfg(not(all(target_arch = "aarch64", target_os = "none")))]
    let _ = id;
}
pub fn irq_inject(id: u32) {
    #[cfg(all(target_arch = "aarch64", target_os = "none"))]
    runtime::with(|r| r.injected(id, crate::arch::cntpct_el0()));
    #[cfg(not(all(target_arch = "aarch64", target_os = "none")))]
    let _ = id;
}
pub fn publish(timing: Timing, cpacr: u64) {
    #[cfg(all(target_arch = "aarch64", target_os = "none"))]
    runtime::publish(Some(timing), cpacr);
    #[cfg(not(all(target_arch = "aarch64", target_os = "none")))]
    let _ = (timing, cpacr);
}

/// Worker scopes count active work; create outside waits and drop before
/// pacing. Audio is a subset of network on core 3, so do not sum them.
#[cfg_attr(
    not(all(target_arch = "aarch64", target_os = "none")),
    allow(dead_code)
)]
pub struct Scope {
    task: usize,
    start: u64,
}
impl Scope {
    pub fn new(task: usize) -> Self {
        #[cfg(all(target_arch = "aarch64", target_os = "none"))]
        let start = crate::arch::cntpct_el0();
        #[cfg(all(target_arch = "aarch64", target_os = "none"))]
        runtime::with(|r| {
            if r.origin == 0 {
                r.origin = start;
            }
        });
        #[cfg(not(all(target_arch = "aarch64", target_os = "none")))]
        let start = 0;
        Self { task, start }
    }
}
impl Drop for Scope {
    fn drop(&mut self) {
        #[cfg(all(target_arch = "aarch64", target_os = "none"))]
        {
            let end = crate::arch::cntpct_el0();
            runtime::with(|r| {
                if let Some(t) = r.tasks.get_mut(self.task) {
                    *t = t.wrapping_add(end.wrapping_sub(self.start));
                }
            });
            runtime::publish(None, 0);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn counts_latency_first_assertion_and_device_overflow() {
        let mut r = Recorder::new();
        r.asserted(5, 10);
        r.asserted(5, 20);
        r.injected(5, 35);
        r.injected(5, 90);
        r.asserted(6, 40);
        r.injected(6, 45);
        assert_eq!(r.latency, [2, 30, 25]);
        r.mmio("timer", 5);
        r.mmio("timer", 7);
        r.mmio("gpio", 2);
        r.mmio("timer", 3);
        assert_eq!(r.devices[0].count, 3);
        assert_eq!(r.devices[0].ticks, 15);
        r.devices[..DEVICES - 1].fill(Device {
            name: "occupied",
            count: 1,
            ticks: 0,
        });
        r.mmio("extra", 4);
        assert_eq!(r.devices[DEVICES - 1].count, 1);
        let w = r.words(
            100,
            10,
            Some(Timing {
                host: 20,
                guest: 70,
                ..Timing::new()
            }),
            8,
        );
        assert_eq!(w[2..4], [20, 70]);
        assert_eq!(w[7], 8);
    }
    #[test]
    fn full_report_fits_control_port_bound() {
        let mut r = Recorder::new();
        r.classes.fill(u64::MAX);
        r.devices.fill(Device {
            name: "sixteen-char-dev",
            count: u64::MAX,
            ticks: u64::MAX,
        });
        for s in &SNAPSHOTS {
            s.publish(r.words(u64::MAX, u64::MAX, None, 0));
        }
        let mut out = std::string::String::new();
        report(&mut out, "ic7610").unwrap();
        assert!(out.len() < 49152);
        assert_eq!(
            out.lines().filter(|s| s.starts_with("mmio ")).count(),
            CORES * DEVICES
        );
        assert!(out.ends_with(".\n"));
    }
    #[test]
    fn publication_is_coherent_under_a_concurrent_reader() {
        use std::sync::Arc;
        let s = Arc::new(Snapshot::new());
        let writer = s.clone();
        let thread = std::thread::spawn(move || {
            for n in 1..1000 {
                writer.publish([n; WORDS]);
            }
        });
        for _ in 0..1000 {
            if let Some(w) = s.read() {
                assert!(w.iter().all(|&n| n == w[0]));
            }
        }
        thread.join().unwrap();
        assert_eq!(s.read().unwrap(), [999; WORDS]);
    }
}
