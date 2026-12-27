//! The radio's clock from the network's time (the Pi's `net`): core 3's
//! SNTP client (bcm2710_net::sntp) publishes the offset of Unix time from
//! the counter, and the housekeeping tick sets the radio's RTC from it.
//!
//! **While it runs, not before the guest starts.** The RTC model
//! (parts::rx8803) is told a Unix time for some guest time and counts from
//! there; the firmware latches the time afresh at every read, and the
//! IC-7300 and IC-9700 read it continually (the 7300's idle loop, the
//! 9700's every update interrupt), so a correction shows at once, exactly
//! as the radio's own SET > Time does. Nothing in the firmware keeps a
//! second copy that a step would contradict. So the guest is never held
//! waiting for an answer: it boots on the image's packing stamp, as
//! before, and the clock jumps to the right time when the first answer
//! arrives, a few seconds after the network has an address.
//!
//! **Kept right, not only set.** The RTC counts on the guest's clock, which
//! stolen time (the hypervisor's own work, a GDB stop) holds back, so each
//! later answer (every 15 minutes) is compared with it and the clock
//! stepped when it is 2 s or more out. Smaller differences are the
//! whole-second reading's own rounding, and are left alone.
//!
//! **UTC, unless the radio is told otherwise.** The radios keep local time
//! in their RTC: the IC-9700's firmware has a UTC Offset setting
//! (0x204815f5, +-14:00) and its own NTP and GPS corrections write UTC
//! plus that offset (icom-emu machines/ic9700/notes/firmware/
//! 12-front-usb-io.md, section 11); the IC-7300 has the same Time Set
//! items. hv cannot read the offset setting without per-firmware
//! addresses, so the clock is set to UTC - right for the UK in winter and
//! for a radio whose offset is left at 0 - and **if the radio's own SET >
//! Time changes the clock, hv keeps its difference from UTC**, rounded to
//! the nearest 15 minutes (every time zone is a multiple of that), and
//! corrects from then on to UTC plus it. So setting the radio to local
//! time once keeps it at local time, to the second, until a restart. A
//! setting made before the first answer is not seen as one: there is no
//! time yet to measure it against.

use super::{Vm, guest_ns, uart};
use bcm2710_net::sntp::{Civil, WALL_OFFSET_US, WALL_SETS};
use core::sync::atomic::Ordering;

macro_rules! println {
    ($($arg:tt)*) => {{ uart::print_line(format_args!($($arg)*)); }};
}

pub(super) struct State {
    /// The answers and the radio's own settings already looked at.
    sets: u32,
    writes: u32,
    /// The radio's chosen difference from UTC, in seconds.
    offset_s: i64,
    synced: bool,
}

/// Core 0's alone.
impl State { pub(super) const fn new() -> Self { Self { sets: 0, writes: 0, offset_s: 0, synced: false } } }

const STEP_S: i64 = 2;

/// Counter ticks to microseconds, without overflowing at 54 MHz.
fn micros(t: u64, freq: u64) -> u64 {
    t / freq * 1_000_000 + t % freq * 1_000_000 / freq
}

/// Seconds as `+H:MM`.
struct Offset(i64);
impl core::fmt::Display for Offset {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let m = self.0.abs() / 60;
        write!(f, "{}{}:{:02}", if self.0 < 0 { '-' } else { '+' }, m / 60, m % 60)
    }
}

/// From the housekeeping tick.
pub(super) fn tick(vm: &mut Vm, t: u64) {
    let st = unsafe { &mut *crate::guest().netclock.get() };
    let sets = WALL_SETS.load(Ordering::Acquire);
    let writes = vm.board.rtc().writes;
    if sets == st.sets && writes == st.writes {
        return;
    }
    if sets == 0 {
        st.writes = writes;
        return;
    }
    let now_ns = guest_ns(vm, t);
    let wall_us = micros(t, vm.freq).wrapping_add(WALL_OFFSET_US.load(Ordering::Relaxed)) as i64;
    let wall_s = wall_us.div_euclid(1_000_000);
    if writes != st.writes {
        st.writes = writes;
        let set = vm.board.rtc().unix_time(now_ns);
        st.offset_s = (set - wall_s + 450).div_euclid(900) * 900;
        println!(
            "clock: the radio set its own clock to {}; kept at UTC{} from now on",
            Civil::of(set),
            Offset(st.offset_s)
        );
    }
    st.sets = sets;
    let want_us = wall_us + st.offset_s * 1_000_000;
    let rtc = vm.board.rtc();
    let was = rtc.unix_time(now_ns);
    let off = was - want_us.div_euclid(1_000_000);
    if !st.synced || off.abs() >= STEP_S {
        rtc.set_unix_ns(now_ns, want_us as i128 * 1000);
        #[cfg(not(feature="usb-gps"))] println!(
            "clock: the radio's clock set to {} (UTC{}) from the network's time; it read {} ({:+} s); the radio has read it {} times",
            Civil::of(want_us.div_euclid(1_000_000)),
            Offset(st.offset_s),
            Civil::of(was),
            -off,
            rtc.reads
        ); #[cfg(feature="usb-gps")] uart::print_line(format_args!("clock: the radio's clock set to {} (UTC{}) from {} time; it read {} ({:+} s)",Civil::of(want_us.div_euclid(1_000_000)),Offset(st.offset_s),bcm2710_net::gps::source(),Civil::of(was),-off));
    }
    st.synced = true;
}
