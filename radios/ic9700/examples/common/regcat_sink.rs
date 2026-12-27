//! Host sink for the companion-chip register taps (src/regcat.rs and
//! c55x::regcat), shared by the catalogue harnesses. Writes one TSV under
//! a private directory that tools/regcat.py turns into catalogues:
//!   kind ns chip time step pc address size value
//! kind W = every write (no dedup), R = the first read of a register,
//! M = a scenario step mark (label in `value`). `ns` is the harness's
//! scenario clock; `time` is the chip's own clock (see regcat::Access).
//! reads.tsv on finish carries the read count of every register read.
//! Chip numbers: 0 SUB, 1 front, 2 Nios system, 3 Nios DSP, 4 C5517.
use std::collections::HashMap;
use std::io::Write;
use std::sync::Mutex;
use std::sync::atomic::{AtomicU64, Ordering::Relaxed};

struct State {
    out: std::io::BufWriter<std::fs::File>,
    dir: std::path::PathBuf,
    reads: HashMap<(u8, u32), (u64, u32)>,
    writes: u64,
}
static STATE: Mutex<Option<State>> = Mutex::new(None);
/// The harness's clock at the latest entry into the model.
pub static NOW: AtomicU64 = AtomicU64::new(0);

fn emit(chip: u8, time: u64, step: u64, pc: u32, address: u32, size: u8, value: u32, write: bool) {
    let mut g = STATE.lock().unwrap();
    let Some(s) = g.as_mut() else { return };
    let ns = NOW.load(Relaxed);
    // Only `size` bytes reach the bus (a Thumb STRH passes a full register).
    let value = if (1..4).contains(&size) { value & (u32::MAX >> (32 - 8 * u32::from(size))) } else { value };
    if write {
        s.writes += 1;
    } else {
        let e = s.reads.entry((chip, address)).or_insert((0, value));
        e.0 += 1;
        if e.0 != 1 { return; }
    }
    let _ = writeln!(s.out, "{}\t{ns}\t{chip}\t{time}\t{step}\t{pc:x}\t{address:x}\t{size}\t{value:x}",
        if write { 'W' } else { 'R' });
}
fn board(a: &ic9700::regcat::Access) {
    emit(a.chip as u8, a.time, a.step, a.pc, a.address, a.size, a.value, a.write);
}
#[cfg(feature = "dsp-c5517")]
fn c5517(a: &c55x::regcat::Access) {
    emit(4, a.step, a.step, a.pc, u32::from(a.port), 2, u32::from(a.value), a.write);
}

/// Start a capture into `dir` (created; must already be private storage).
pub fn start(dir: &std::path::Path) -> std::io::Result<()> {
    std::fs::create_dir_all(dir)?;
    let mut out = std::io::BufWriter::with_capacity(1 << 20, std::fs::File::create(dir.join("access.tsv"))?);
    writeln!(out, "kind\tns\tchip\ttime\tstep\tpc\taddress\tsize\tvalue")?;
    *STATE.lock().unwrap() = Some(State { out, dir: dir.to_owned(), reads: HashMap::new(), writes: 0 });
    ic9700::regcat::install(Some(board));
    #[cfg(feature = "dsp-c5517")]
    c55x::regcat::install(Some(c5517));
    Ok(())
}
pub fn mark(label: &str) {
    let mut g = STATE.lock().unwrap();
    if let Some(s) = g.as_mut() {
        let _ = writeln!(s.out, "M\t{}\t-\t-\t-\t-\t-\t-\t{label}", NOW.load(Relaxed));
    }
}
/// Flush, write reads.tsv, uninstall. Returns the number of writes seen.
pub fn finish() -> u64 {
    ic9700::regcat::install(None);
    #[cfg(feature = "dsp-c5517")]
    c55x::regcat::install(None);
    let Some(mut s) = STATE.lock().unwrap().take() else { return 0 };
    let _ = s.out.flush();
    let mut rows: Vec<_> = s.reads.iter().collect();
    rows.sort();
    let mut text = String::from("chip\taddress\treads\tfirst_value\n");
    for ((chip, address), (n, first)) in rows {
        text.push_str(&format!("{chip}\t{address:x}\t{n}\t{first:x}\n"));
    }
    let _ = std::fs::write(s.dir.join("reads.tsv"), text);
    s.writes
}
