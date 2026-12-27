//! USB recording catalogue and real-time source. Core 3 owns all I/O/DSP;
//! core 0 consumes exactly the bridge's RF frames through links::RF.
//! Shared catalogue words are atomic (no cross-core mutable references).
// `&raw` on a `static mut` is deliberate: the plain reference clippy
// suggests is what edition 2024's `static_mut_refs` rejects.
#![allow(clippy::deref_addrof)]
mod json;
mod frames;
pub mod meta;
use crate::links::{self, RF};
use alloc::{string::String, vec::Vec};
use core::{
    fmt::Write,
    sync::atomic::{AtomicU32, AtomicU64, Ordering},
};
use fatfs::{BlockDevice, Volume};
use meta::{Encoding, Metadata, ReadAt};
use parts::iq::{Calibration, Mode, Receiver, ScopeConfig};
use parts::rflink::RfSink;
#[cfg(test)]
use parts::iq::FLOOR;

pub const ITEMS: usize = 512;
pub const PATH: usize = 192;
const WORDS: usize = 104; // 416 bytes, path + reason + metadata
const REASON: usize = 160;
pub const BLOCK: usize = 32 << 10;
static REVISION: AtomicU32 = AtomicU32::new(0);
static COUNT: AtomicU32 = AtomicU32::new(0);
pub static DROPPED: AtomicU32 = AtomicU32::new(0);
static CATALOGUE: [[AtomicU32; WORDS]; ITEMS] =
    [const { [const { AtomicU32::new(0) }; WORDS] }; ITEMS];
static REQUEST: AtomicU64 = AtomicU64::new(0);
pub static POSITION: AtomicU64 = AtomicU64::new(0);
pub static LOOPS: AtomicU64 = AtomicU64::new(0);
pub static MEASURED: AtomicU64 = AtomicU64::new(0);
static CURRENT: AtomicU32 = AtomicU32::new(0);
static MESSAGE: [AtomicU32; 40] = [const { AtomicU32::new(0) }; 40];

#[derive(Clone, Copy, Debug)]
pub struct Item {
    path: [u8; PATH],
    len: usize,
    reason: [u8; REASON],
    reason_len: usize,
    pub metadata: Option<Metadata>,
}
impl Item {
    pub fn path(&self) -> &str {
        core::str::from_utf8(&self.path[..self.len]).unwrap_or("?")
    }
    pub fn reason(&self) -> &str {
        core::str::from_utf8(&self.reason[..self.reason_len]).unwrap_or("?")
    }
    fn new(path: &str, result: meta::Result<Metadata>) -> Self {
        let mut i = Self {
            path: [0; PATH],
            len: path.len(),
            reason: [0; REASON],
            reason_len: 0,
            metadata: result.ok(),
        };
        i.path[..path.len()].copy_from_slice(path.as_bytes());
        let why = result
            .err()
            .or_else(|| i.metadata.and_then(|m| m.playable().err()))
            .unwrap_or("");
        i.reason_len = why.len().min(REASON);
        i.reason[..i.reason_len].copy_from_slice(&why.as_bytes()[..i.reason_len]);
        i
    }
    pub fn playable(&self) -> bool {
        self.metadata.is_some() && self.reason_len == 0
    }
    pub fn covers(&self, radio: &str) -> bool {
        self.metadata.is_none_or(|m| {
            coverage(
                radio,
                m.centre - m.rate as i64 / 2,
                m.centre + m.rate as i64 / 2,
            )
        })
    }
    fn encode(self) -> [u8; WORDS * 4] {
        let mut b = [0; WORDS * 4];
        b[..PATH].copy_from_slice(&self.path);
        b[PATH..PATH + REASON].copy_from_slice(&self.reason);
        b[352..356].copy_from_slice(&(self.len as u32).to_le_bytes());
        b[356..360].copy_from_slice(&(self.reason_len as u32).to_le_bytes());
        if let Some(m) = self.metadata {
            b[360] = 1;
            b[361] = m.encoding as u8;
            b[364..368].copy_from_slice(&m.rate.to_le_bytes());
            b[368..376].copy_from_slice(&m.centre.to_le_bytes());
            b[376..384].copy_from_slice(&m.offset.to_le_bytes());
            b[384..392].copy_from_slice(&m.bytes.to_le_bytes());
        }
        b
    }
    fn decode(b: [u8; WORDS * 4]) -> Option<Self> {
        let len = u32::from_le_bytes(b[352..356].try_into().ok()?) as usize;
        let reason_len = u32::from_le_bytes(b[356..360].try_into().ok()?) as usize;
        if len > PATH || reason_len > REASON {
            return None;
        }
        let metadata = if b[360] == 0 {
            None
        } else {
            Some(Metadata {
                encoding: match b[361] {
                    0 => Encoding::U8,
                    1 => Encoding::I16,
                    2 => Encoding::F32,
                    _ => return None,
                },
                rate: u32::from_le_bytes(b[364..368].try_into().ok()?),
                centre: i64::from_le_bytes(b[368..376].try_into().ok()?),
                offset: u64::from_le_bytes(b[376..384].try_into().ok()?),
                bytes: u64::from_le_bytes(b[384..392].try_into().ok()?),
            })
        };
        Some(Self {
            path: b[..PATH].try_into().ok()?,
            len,
            reason: b[PATH..PATH + REASON].try_into().ok()?,
            reason_len,
            metadata,
        })
    }
}
pub fn coverage(radio: &str, lo: i64, hi: i64) -> bool {
    let intersects = |a, b| hi >= a && lo <= b;
    match radio {
        "ic7300" => intersects(30_000, 74_800_000),
        "ic705" => intersects(30_000, 199_999_999) || intersects(400_000_000, 470_000_000),
        "ic9700" => {
            intersects(144_000_000, 148_000_000)
                || intersects(430_000_000, 450_000_000)
                || intersects(1_240_000_000, 1_300_000_000)
        }
        _ => false,
    }
}
pub fn revision() -> u32 {
    REVISION.load(Ordering::Acquire)
}
pub fn count() -> usize {
    COUNT.load(Ordering::Acquire) as usize
}
/// A failed snapshot is retried next UI frame; never spin on core 0/1.
pub fn item(index: usize) -> Option<Item> {
    let rev = revision();
    if rev & 1 != 0 || index >= count() {
        return None;
    }
    let mut b = [0; WORDS * 4];
    for (out, word) in b.chunks_exact_mut(4).zip(CATALOGUE[index].iter()) {
        out.copy_from_slice(&word.load(Ordering::Relaxed).to_le_bytes());
    }
    core::sync::atomic::fence(Ordering::Acquire);
    if revision() != rev {
        return None;
    }
    Item::decode(b)
}
pub fn publish(items: &[Item], dropped: usize) {
    REVISION.fetch_add(1, Ordering::AcqRel);
    for (slot, it) in CATALOGUE.iter().zip(items) {
        for (word, b) in slot.iter().zip(it.encode().chunks_exact(4)) {
            word.store(u32::from_le_bytes(b.try_into().unwrap()), Ordering::Relaxed);
        }
    }
    COUNT.store(items.len().min(ITEMS) as u32, Ordering::Relaxed);
    DROPPED.store(dropped as u32, Ordering::Relaxed);
    REVISION.fetch_add(1, Ordering::Release);
}
struct File<'a, D: BlockDevice> {
    v: &'a mut Volume<D>,
    path: &'a str,
    size: u64,
}
impl<D: BlockDevice> ReadAt for File<'_, D> {
    fn len(&self) -> u64 {
        self.size
    }
    fn read(&mut self, offset: u64, out: &mut [u8]) -> meta::Result<()> {
        let n = self
            .v
            .read_at(self.path, offset, out)
            .map_err(fatfs::Error::describe)?;
        if n != out.len() {
            return Err("short recording read");
        }
        Ok(())
    }
}
fn inspect<D: BlockDevice>(v: &mut Volume<D>, path: &str, size: u64) -> meta::Result<Metadata> {
    if path.to_ascii_lowercase().ends_with(".wav") {
        let side = meta::side_path(path, "meta.json");
        let side = match v.read(&side, meta::META_LIMIT) {
            Ok(b) => meta::sidecar(&b, path.rsplit('/').next().unwrap_or(path))?,
            Err(fatfs::Error::NotFound) => None,
            Err(e) => return Err(e.describe()),
        };
        meta::wav(&mut File { v, path, size }, path, side)
    } else {
        let stem = &path[..path.len() - 11];
        let data = alloc::format!("{stem}.sigmf-data");
        let e = v.stat(&data).map_err(|_| "SigMF data pair missing")?;
        if e.dir {
            return Err("SigMF data is a directory");
        }
        let b = v
            .read(path, meta::META_LIMIT)
            .map_err(fatfs::Error::describe)?;
        meta::sigmf(&b, e.size)
    }
}
pub fn scan<D: BlockDevice>(v: &mut Volume<D>) -> meta::Result<(Vec<Item>, usize)> {
    let mut items = Vec::new();
    let mut dropped = 0;
    let mut visited = 0;
    let mut dirs = alloc::vec![(String::new(), 0)];
    while let Some((dir, depth)) = dirs.pop() {
        let entries = match v.read_dir(if dir.is_empty() { "/" } else { &dir }) {
            Ok(e) => e,
            Err(_) if !dir.is_empty() => continue,
            Err(e) => return Err(e.describe()),
        };
        for e in entries {
            visited += 1;
            if visited > 20_000 {
                dropped += 1;
                return Ok((items, dropped));
            }
            if e.name.starts_with('.')
                || e.name.eq_ignore_ascii_case("System Volume Information")
                || e.name.eq_ignore_ascii_case("$RECYCLE.BIN")
            {
                continue;
            }
            let path = if dir.is_empty() {
                e.name.clone()
            } else {
                alloc::format!("{dir}/{}", e.name)
            };
            if e.dir {
                if depth < 6 {
                    dirs.push((path, depth + 1));
                }
                continue;
            }
            let lower = e.name.to_ascii_lowercase();
            if !lower.ends_with(".wav")
                && !lower.ends_with(".sigmf-meta")
                && !lower.ends_with(".sigmf-data")
            {
                continue;
            }
            if lower.ends_with(".sigmf-data") {
                let m = alloc::format!("{}.sigmf-meta", &path[..path.len() - 11]);
                if v.stat(&m).is_ok() {
                    continue;
                }
            }
            if items.len() == ITEMS || path.len() > PATH || path.bytes().any(|b| b < 32) {
                dropped += 1;
                continue;
            }
            let result = if lower.ends_with(".sigmf-data") {
                Err("SigMF metadata pair missing")
            } else {
                inspect(v, &path, e.size)
            };
            items.push(Item::new(&path, result));
        }
    }
    items.sort_by(|a, b| a.path().cmp(b.path()));
    Ok((items, dropped))
}
pub fn request_play(path: &str) -> meta::Result<()> {
    let i = (0..count())
        .find(|&i| item(i).is_some_and(|it| it.path() == path))
        .ok_or("recording not in USB catalogue")?;
    request_index(i)
}
pub fn request_index(i: usize) -> meta::Result<()> {
    let rev = revision();
    let mut radio = [0; 64];
    let n = crate::ctl::RADIO.get(&mut radio);
    if &radio[..n] == b"ic705" && !cfg!(feature = "guest-udp") {
        return Err("IC-705 RF/audio sink is not modelled; use IC-7300 or IC-9700");
    }
    let it = item(i).ok_or("recording list changed")?;
    if !it.playable() {
        return Err("recording unavailable; iq ls gives the reason");
    }
    if revision() != rev {
        return Err("recording list changed");
    }
    REQUEST.store(((rev as u64) << 32) | (i as u64 + 2), Ordering::Release);
    Ok(())
}
pub fn request_stop() {
    REQUEST.store(1, Ordering::Release);
}
fn message(s: &str) {
    let mut b = [0u8; 160];
    let n = s.len().min(159);
    b[..n].copy_from_slice(&s.as_bytes()[..n]);
    for (w, b) in MESSAGE.iter().zip(b.chunks_exact(4)) {
        w.store(u32::from_le_bytes(b.try_into().unwrap()), Ordering::Relaxed);
    }
}
pub fn status(out: &mut impl Write) -> core::fmt::Result {
    let idx = CURRENT.load(Ordering::Acquire);
    let mut msg = [0u8; 160];
    for (b, w) in msg.chunks_exact_mut(4).zip(MESSAGE.iter()) {
        b.copy_from_slice(&w.load(Ordering::Relaxed).to_le_bytes());
    }
    let n = msg.iter().position(|&b| b == 0).unwrap_or(160);
    let msg = core::str::from_utf8(&msg[..n]).unwrap_or("changing");
    let state = if links::rf_owner() == links::RF_FILE {
        "playing"
    } else if links::rf_owner() == links::RF_NETWORK {
        "network"
    } else {
        "stopped"
    };
    write!(
        out,
        "state={state} position={} loops={} measured_bytes_s={} message={msg}",
        POSITION.load(Ordering::Relaxed),
        LOOPS.load(Ordering::Relaxed),
        MEASURED.load(Ordering::Relaxed)
    )?;
    if let Some(it) = idx.checked_sub(1).and_then(|i| item(i as usize))
        && let Some(m) = it.metadata {
        write!(
            out,
            " centre={} rate={} file={}",
            m.centre,
            m.rate,
            it.path()
        )?;
    }
    Ok(())
}
fn frame(kind: u8, b: &[u8]) {
    let mut h = [b'R', b'F', kind, 0, 0, 0, 0, 0];
    h[4..].copy_from_slice(&(b.len() as u32).to_le_bytes());
    RF.to_radio.push(&h);
    RF.to_radio.push(b);
}
/// Player has no live heap allocation: mounting is scoped to a read, so
/// arena.rs can reclaim every allocation before the next USB block.
pub struct Player {
    item: Item,
    file: fatfs::Reader,
    dsp: Receiver,
    pub position: u64,
    produced: u64,
    started: u64,
    sweep_at: u64,
    loops: u64,
    tuning: Option<(i64, Mode)>,
}
impl Player {
    pub fn open<D: BlockDevice>(v: &mut Volume<D>, it: Item, now: u64) -> meta::Result<Self> {
        let m = it.metadata.ok_or("metadata unavailable")?;
        m.playable()?;
        let path = data_path(it.path());
        let file = v.reader(&path).map_err(fatfs::Error::describe)?; #[cfg(feature = "faithful-9700")] let mut dsp = Receiver::new(m.rate, m.centre); #[cfg(feature = "faithful-9700")] if let Some(tables) = faithful::load(v) { dsp.use_tables(tables); }
        Ok(Self {
            item: it,
            file,
            #[cfg(not(feature = "faithful-9700"))] dsp: Receiver::new(m.rate, m.centre), #[cfg(feature = "faithful-9700")] dsp,
            position: 0,
            produced: 0,
            started: now,
            sweep_at: now,
            loops: 0,
            tuning: None,
        })
    }
    pub fn restart_clock(&mut self, now: u64) {
        self.position = 0;
        self.produced = 0;
        self.started = now;
        self.loops = 0;
        self.dsp.reset();
        self.tuning = None;
    }
    pub fn due(&self, now: u64) -> bool {
        self.produced * 1_000_000 / self.item.metadata.unwrap().rate as u64
            <= now.saturating_sub(self.started) + 40_000
    }
    pub fn late(&self, now: u64) -> bool {
        now.saturating_sub(self.started)
            > self.produced * 1_000_000 / self.item.metadata.unwrap().rate as u64 + 200_000
    }
    pub fn block<D: BlockDevice>(
        &mut self,
        v: &mut Volume<D>,
        buf: &mut [u8],
        now: u64,
        tuning: (i64, Mode),
        send: bool,
    ) -> meta::Result<()> {
        let m = self.item.metadata.unwrap();
        let dd = links::IQ_MODE.load(Ordering::Acquire) == 0x22;
        if send && m.rate > meta::MAX_RATE && !dd {
            return Err("wideband 23 cm recording requires DD mode");
        }
        self.dsp.set_response(if links::IQ_IC7300.load(Ordering::Acquire) {
            parts::iq::Response::Ic7300
        } else { parts::iq::Response::Generic });

        self.dsp.set_cw_pitch_hz(links::IQ_CW_PITCH.load(Ordering::Acquire) as u16);
        self.dsp.tune(tuning.0, tuning.1);
        configure_frontend(&mut self.dsp, links::IQ_IC9700.load(Ordering::Acquire),
            tuning.0, links::IQ_FRONTEND.load(Ordering::Acquire));
        self.dsp.set_ic9700_demodulation(links::IQ_IC9700.load(Ordering::Acquire));
        #[cfg(feature = "faithful-9700")]
        {
            let profile = if links::IQ_IC9700.load(Ordering::Acquire) { faithful::load_dsp(v) } else { None };
            let controls = links::IQ_RX_DSP.read().unwrap_or_default();
            // Errors select the existing generic/ROM fallback and are also
            // returned by Chain's API for host qualification.
            let _ = self.dsp.set_ic9700_profile(profile, controls);
        }
        self.dsp.set_if_filter(links::IQ_IC9700.load(Ordering::Acquire).then(||
            parts::iq::IfFilter::modelled(tuning.1, links::IQ_IF_WIDTH.load(Ordering::Acquire))));
        let span = links::IQ_SCOPE_SPAN.load(Ordering::Acquire);
        let centre = if span > 0 {
            tuning.0 + links::IQ_SCOPE_OFFSET.load(Ordering::Acquire) as i32 as i64
        } else { m.centre };
        let mut view = ScopeConfig::new(centre, if span > 0 { span } else { m.rate });
        view.rows_per_second = 10;
        self.dsp.set_scope(view);
        let mut adapter = frames::Frames { send, calibration: Calibration {
            offset_db10: links::IQ_CALIBRATION.load(Ordering::Acquire) as i32,
        }};
        if self.tuning != Some(tuning) { adapter.off(); self.tuning = Some(tuning); }
        adapter.vfo(tuning.0);
        let kind = if tuning.1 == Mode::Dv { b'D' } else { b'A' };
        let left = m.bytes - self.position;
        // At most 40 ms input per pass, and a whole I/Q sample.
        let want =
            left.min(buf.len() as u64)
                .min((m.rate as u64 / 25).max(1) * m.encoding.bytes() as u64) as usize
                / m.encoding.bytes()
                * m.encoding.bytes();
        let n = v
            .read_file(&mut self.file, m.offset + self.position, &mut buf[..want])
            .map_err(fatfs::Error::describe)?;
        if n != want {
            return Err("short recording read");
        }
        // DD's 128 kbit/s modem needs the original wideband I/Q. Mode
        // 0x22 is the CI-V DD mode read by the existing tuning client.
        if dd || (!send && m.rate > meta::MAX_RATE) {
            let mut iq = [[0i16; 2]; 256];
            let mut used = 0;
            for sample in buf[..n].chunks_exact(m.encoding.bytes()) {
                iq[used] = m.encoding.decode(sample).map(|v| v.clamp(-32768, 32767) as i16);
                used += 1;
                if used == iq.len() {
                    adapter.iq(m.rate, m.centre, tuning.0, &iq);
                    used = 0;
                }
            }
            if used > 0 { adapter.iq(m.rate, m.centre, tuning.0, &iq[..used]); }
        } else {
            let mut audio = [0i16; 1024];
            let mut used = 0;
            for sample in buf[..n].chunks_exact(m.encoding.bytes()) {
                let raw = m.encoding.decode(sample);
                self.dsp.receive_if(raw, &mut adapter);
                if let Some(a) = self.dsp.push(raw) {
                    audio[used] = a;
                    used += 1;
                    if used == audio.len() {
                        adapter.samples(kind, self.dsp.audio_rate, &audio);
                        used = 0;
                    }
                }
            }
            if used > 0 { adapter.samples(kind, self.dsp.audio_rate, &audio[..used]); }
            self.dsp.finish_if(&mut adapter);
            adapter.vfo(tuning.0);
            adapter.level(adapter.calibration.dbm10(self.dsp.level_dbfs10()));
            if now >= self.sweep_at && self.dsp.emit_scope(now * 1000, &mut adapter) {
                self.sweep_at = now + 100_000;
            }
        }
        self.position += n as u64;
        self.produced += n as u64 / m.encoding.bytes() as u64;
        if self.position == m.bytes {
            self.position = 0;
            self.loops += 1;
            self.dsp.reset();
            self.tuning = None;
            if dd { adapter.off(); } // reset DD symbol/byte timing at a loop
        }
        Ok(())
    }
}

fn configure_frontend(dsp: &mut Receiver, ic9700: bool, hz: i64, control: u32) {
    use parts::iq::frontend9700::{Path, Switches, Table};
    let path = Path::for_rf(hz.max(0) as u64, control & (1 << 24) != 0);
    let switches = Switches::from_port10(path, control as u8, (control >> 8) as u16);
    let table = (ic9700 && control & (1 << 31) != 0).then_some(&Table::NOMINAL);
    let _ = dsp.set_ic9700_frontend(table, path, switches);
}
fn data_path(path: &str) -> String {
    if path.to_ascii_lowercase().ends_with(".sigmf-meta") {
        alloc::format!("{}.sigmf-data", &path[..path.len() - 11])
    } else {
        String::from(path)
    }
}
// Core 3 alone accesses runtime. Fixed buffers keep the allocator empty
// between operations, including while Wi-Fi is up.
static mut PLAYER: Option<Player> = None;
static mut BUFFER: [u8; BLOCK] = [0; BLOCK];
/// USB driver calls this with a scoped mount; no core-0 work or waiting.
pub fn work<D: BlockDevice>(
    v: &mut Volume<D>,
    clock: impl Fn() -> u64,
    mount_us: u64,
    log: impl Fn(&str),
) {
    let player = unsafe { &mut *(&raw mut PLAYER) };
    let buf = unsafe { &mut *(&raw mut BUFFER) };
    let raw_request = REQUEST.swap(0, Ordering::AcqRel);
    let request = raw_request as u32;
    if request == 1 {
        cancel(player, "stopped", &log);
        return;
    }
    if request >= 2 {
        let result = (|| {
            if (raw_request >> 32) as u32 != revision() {
                return Err("recording list changed; choose again");
            }
            let it = item((request - 2) as usize).ok_or("recording list changed")?;
            let mut p = Player::open(v, it, clock())?;
            // Measure the real mounted BOT path and DSP for at least 0.5 s
            // of input (loop short files). Demand 2x real-time headroom.
            let m = it.metadata.unwrap();
            let start = clock();
            let mut samples = 0;
            let mut blocks = 0u64;
            while samples < m.rate as u64 / 2 {
                let before = p.produced;
                p.block(v, buf, clock(), (m.centre, Mode::Am), false)?;
                samples += p.produced - before;
                blocks += 1;
            }
            let elapsed = clock()
                .saturating_sub(start)
                .saturating_add(mount_us * blocks)
                .max(1);
            MEASURED.store(
                samples * m.encoding.bytes() as u64 * 1_000_000 / elapsed,
                Ordering::Relaxed,
            );
            if elapsed * 2 > samples * 1_000_000 / m.rate as u64 {
                return Err("too slow: USB read + DSP needs 2x realtime headroom");
            }
            p.restart_clock(clock());
            let old = links::rf_claim(links::RF_FILE);
            if old == links::RF_NETWORK {
                log("iq: file replaced network RF (newer source wins)");
            }
            log("iq: playing USB recording, looped, on core 3");
            CURRENT.store(request - 1, Ordering::Release);
            POSITION.store(0, Ordering::Relaxed);
            LOOPS.store(0, Ordering::Relaxed);
            message("playing");
            *player = Some(p);
            Ok(())
        })();
        if let Err(e) = result {
            message(e);
            log(e);
        }
    }
    if links::rf_owner() != links::RF_FILE {
        if player.take().is_some() {
            message("network replaced file");
            log("iq: network RF replaced file (newer source wins)");
        }
        return;
    }
    let Some(p) = player.as_mut() else { return };
    RF.from_radio.clear();
    let now = clock();
    if p.late(now) {
        cancel(player, "underrun: USB/DSP could not sustain realtime", &log);
        return;
    }
    if !p.due(now) {
        return;
    }
    if RF.to_radio.free() < 8192 {
        cancel(player, "underrun: radio RF ring is full", &log);
        return;
    }
    let hz = links::IQ_HZ.load(Ordering::Acquire) as i64;
    let mode = Mode::civ(links::IQ_MODE.load(Ordering::Acquire) as u8);
    if let Err(e) = p.block(v, buf, now, (hz, mode), true) {
        cancel(player, e, &log);
        return;
    }
    POSITION.store(p.position, Ordering::Relaxed);
    LOOPS.store(p.loops, Ordering::Relaxed);
}
pub fn wanted(now: u64) -> bool {
    if REQUEST.load(Ordering::Acquire) != 0 {
        return true;
    }
    // Only the USB/core-3 owner calls this, between work invocations.
    unsafe {
        (&*(&raw const PLAYER))
            .as_ref()
            .is_some_and(|p| links::rf_owner() != links::RF_FILE || p.due(now))
    }
}
pub fn stop(why: &str, log: &impl Fn(&str)) {
    cancel(unsafe { &mut *(&raw mut PLAYER) }, why, log);
}
fn cancel(player: &mut Option<Player>, why: &str, log: &impl Fn(&str)) {
    *player = None;
    if links::rf_owner() == links::RF_FILE {
        links::rf_release(links::RF_FILE);
    }
    message(why);
    log(why);
}
pub fn removed() {
    REQUEST.store(0, Ordering::Release);
    unsafe {
        *(&raw mut PLAYER) = None;
    }
    if links::rf_owner() == links::RF_FILE {
        links::rf_release(links::RF_FILE);
    }
    CURRENT.store(0, Ordering::Release);
    publish(&[], 0);
    message("USB stick removed");
}
#[cfg(test)]
mod tests;

#[cfg(feature = "faithful-9700")]
mod faithful;
