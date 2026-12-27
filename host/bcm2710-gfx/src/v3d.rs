//! The V3D block itself: power, registers, and running a job's two passes.
//!
//! The sibling kernel's kernel/src/gpu.rs drives it the same way (and says, at
//! length, why each step is there): the firmware powers the block and
//! sets its clock through the mailbox; we leave V3D's interrupts off - on
//! this board they upset the firmware's mailbox (the sibling kernel's gpu_wait.rs),
//! and the renderer core takes no interrupts anyway - and poll the flush
//! counters; every job gets a fresh binner overflow block, because without
//! one a scene too big for tile allocation stalls the binner rather than
//! failing; and nothing waits for ever.

use bcm2710::PERIPH;

const BASE: usize = PERIPH + 0xc0_0000;
const IDENT0: usize = 0x000;
const IDENT1: usize = 0x004;
const L2CACTL: usize = 0x020;
const SLCACTL: usize = 0x024;
const INTCTL: usize = 0x030;
const CT0CS: usize = 0x100;
const CT1CS: usize = 0x104;
const CT0EA: usize = 0x108;
const CT1EA: usize = 0x10c;
const CT0CA: usize = 0x110;
const CT1CA: usize = 0x114;
const PCS: usize = 0x130;
const BFC: usize = 0x134;
const RFC: usize = 0x138;
const BPOA: usize = 0x308;
const BPOS: usize = 0x30c;
const VPMBASE: usize = 0x504;
const ERRSTAT: usize = 0xf20;

const INT_OUTOMEM: u32 = 1 << 2;
const INT_ALL: u32 = 0xf;
const PCS_BMOOM: u32 = 1 << 8;
/// "V3D" and version 2 in IDENT0.
const IDENT0_V3D: u32 = 0x0244_3356;

fn rd(r: usize) -> u32 {
    unsafe { ((BASE + r) as *const u32).read_volatile() }
}
fn wr(r: usize, v: u32) {
    unsafe { ((BASE + r) as *mut u32).write_volatile(v) }
}

/// Mailbox property tags and clock ids.
const GET_MAX_CLOCK_RATE: u32 = 0x0003_0004;
const GET_CLOCK_RATE: u32 = 0x0003_0002;
const SET_CLOCK_RATE: u32 = 0x0003_8002;
const ENABLE_QPU: u32 = 0x0003_0012;
const CLOCK_V3D: u32 = 5;

/// What powering up found.
#[derive(Clone, Copy, Debug)]
pub struct Info {
    pub ident1: u32,
    /// The V3D clock after asking for its maximum, in Hz (0: unknown).
    pub clock_hz: u32,
    pub max_hz: u32,
}

impl Info {
    pub fn qpus(&self) -> u32 {
        ((self.ident1 >> 4) & 0xf) * ((self.ident1 >> 8) & 0xf)
    }
}

/// Clock V3D at the firmware's maximum (the sibling kernel does, and found the
/// binner does nothing while the firmware leaves the clock idle), power
/// it, and check it answers.
pub fn power_up() -> Result<Info, &'static str> {
    use bcm2710::mbox::call;
    let max = call(GET_MAX_CLOCK_RATE, [CLOCK_V3D, 0, 0]).map_or(0, |v| v[1]);
    if max != 0 {
        // "Skip setting turbo" 0: the firmware may raise the voltage.
        let _ = call(SET_CLOCK_RATE, [CLOCK_V3D, max, 0]);
    }
    let now = call(GET_CLOCK_RATE, [CLOCK_V3D, 0, 0]).map_or(0, |v| v[1]);
    call(ENABLE_QPU, [1, 0, 0]).ok_or("the firmware would not power the 3D block")?;
    crate::time::delay_us(1000);
    if rd(IDENT0) != IDENT0_V3D {
        return Err("no V3D answering after power-up");
    }
    // All of the VPM to the 3D pipeline, no overflow block until a job
    // brings one, no stale interrupt status; interrupts stay disabled.
    wr(VPMBASE, 0);
    wr(BPOS, 0);
    wr(INTCTL, INT_ALL);
    Ok(Info { ident1: rd(IDENT1), clock_hz: now, max_hz: max })
}

/// Power V3D off and on again after a hang: a stuck control list thread
/// does not reliably recover from its own reset bit (the sibling kernel's
/// `recover`, as Linux's vc4 driver also does).
pub fn recover() -> Result<Info, &'static str> {
    let _ = bcm2710::mbox::call(ENABLE_QPU, [0, 0, 0]);
    crate::time::delay_us(1000);
    power_up()
}

/// One frame's job: the two control lists and the binner's overflow
/// block, as bus addresses (start, end).
#[derive(Clone, Copy, Debug)]
pub struct Job {
    pub bin: (u32, u32),
    pub render: (u32, u32),
    pub overflow: (u32, u32),
}

#[derive(Clone, Copy, Debug)]
pub enum Error {
    BinTimeout,
    BinnerOutOfMemory,
    RenderTimeout,
}

impl Error {
    pub fn text(&self) -> &'static str {
        match self {
            Error::BinTimeout => "binning timed out",
            Error::BinnerOutOfMemory => "the binner ran out of memory (tile allocation and overflow used up)",
            Error::RenderTimeout => "rendering timed out",
        }
    }
}

/// The registers that say where the GPU got to, for a report.
pub fn state() -> [u32; 8] {
    [rd(CT0CS), rd(CT0CA), rd(CT1CS), rd(CT1CA), rd(PCS), rd(BFC), rd(RFC), rd(ERRSTAT)]
}

/// Run the binning pass and wait for it (at most `timeout` ticks).
/// Every cache V3D has is cleared first (`clear_caches`): the ARM has
/// just written uniforms, the texture and perhaps lists, behind them.
pub fn bin(job: &Job, timeout: u64) -> Result<(), Error> {
    clear_caches();
    wr(CT0CS, 1 << 15);
    wr(CT1CS, 1 << 15);
    wr(BPOA, job.overflow.0);
    wr(BPOS, job.overflow.1 - job.overflow.0);
    wr(INTCTL, INT_OUTOMEM);
    let before = rd(BFC);
    wr(CT0CA, job.bin.0);
    wr(CT0EA, job.bin.1); // writing the end address starts it
    let start = crate::time::now();
    let mut oom_since = None;
    loop {
        if rd(BFC) & 0xff != before & 0xff {
            return Ok(());
        }
        let t = crate::time::now();
        // BMOOM may show briefly while the binner moves on to the
        // overflow block; one that stays means it has stopped for good.
        if rd(PCS) & PCS_BMOOM != 0 {
            if t - *oom_since.get_or_insert(t) > timeout / 25 {
                return Err(Error::BinnerOutOfMemory);
            }
        } else {
            oom_since = None;
        }
        if t - start > timeout {
            return Err(Error::BinTimeout);
        }
        core::hint::spin_loop();
    }
}

/// Clear every cache V3D has (the L2 texture cache, and the slices'
/// texture, uniform and instruction caches), after the ARM's writes are
/// out. `bin` does it; a frame that reuses the last binning must do it
/// itself before rendering, since its uniforms and the LCD's texture
/// have been rewritten behind the caches.
pub fn clear_caches() {
    unsafe { core::arch::asm!("dsb sy") };
    wr(L2CACTL, 1 << 2);
    wr(SLCACTL, 0x0f0f_0f0f);
}

/// Start the rendering pass; `done(rfc)` says when it has finished.
pub fn start_render(job: &Job) -> u32 {
    let rfc = rd(RFC);
    wr(CT1CA, job.render.0);
    wr(CT1EA, job.render.1);
    rfc
}

pub fn render_done(rfc: u32) -> bool {
    rd(RFC) & 0xff != rfc & 0xff
}

pub fn wait_render(rfc: u32, timeout: u64) -> Result<(), Error> {
    let start = crate::time::now();
    while !render_done(rfc) {
        if crate::time::now() - start > timeout {
            return Err(Error::RenderTimeout);
        }
        core::hint::spin_loop();
    }
    unsafe { core::arch::asm!("dsb sy") };
    Ok(())
}
