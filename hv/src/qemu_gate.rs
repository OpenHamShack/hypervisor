//! RAM-only gate transport for qemu-sd. QMP reads this descriptor while
//! stopped; qtest writes only the trace mailbox or SD_REQUEST. No device I/O.
use core::sync::atomic::Ordering;
use bcm2710_net::ctl;

#[unsafe(no_mangle)]
pub static mut OHS_QEMU_GATE: [u64; 32] = [0; 32];
// status: 0 idle, 1 request, 2 success, 3 error. Body is a trace command.
#[unsafe(no_mangle)]
pub static mut OHS_QEMU_COMMAND: [u8; 256] = [0; 256];
#[cfg(feature = "fwtrace")]
static mut DUMP: [u8; hv_core::fwtrace::HEADER + 4096 * hv_core::fwtrace::RECORD] =
    [0; hv_core::fwtrace::HEADER + 4096 * hv_core::fwtrace::RECORD];
static mut INFO: [u8; 1024] = [0; 1024];

pub fn publish(vm: &crate::Vm) {
    use core::fmt::Write;
    struct Text<'a>(&'a mut [u8], usize);
    impl Write for Text<'_> {
        fn write_str(&mut self, s: &str) -> core::fmt::Result {
            let end = self.1 + s.len();
            if end > self.0.len() { return Err(core::fmt::Error); }
            self.0[self.1..end].copy_from_slice(s.as_bytes());
            self.1 = end;
            Ok(())
        }
    }
    unsafe {
        let mut words = [0u64; 32];
        words[0] = u64::from_le_bytes(*b"IHVGATE1");
        words[1] = crate::guest_ns(vm, crate::now());
        for (i, region) in [ &ctl::FLASH, &ctl::EEPROM, &ctl::RAM, &ctl::LCD, &ctl::SD_RAM ].iter().enumerate() {
            let (addr, size) = region.get();
            words[2 + i * 2] = addr as u64;
            words[3 + i * 2] = size as u64;
        }
        words[12] = (&raw const ctl::SD_REQUEST) as u64;
        words[13] = (&raw mut OHS_QEMU_COMMAND) as u64;
        #[cfg(feature = "fwtrace")]
        { words[14] = (&raw mut DUMP) as u64; }
        let mut tag = [0; 64];
        let n = ctl::TAG.get(&mut tag);
        let tag = core::str::from_utf8(&tag[..n]).unwrap_or("?");
        let sd = ctl::SD_STATE.load(Ordering::Acquire);
        let g = |i: usize| ctl::LCD_GEOM[i].load(Ordering::Relaxed);
        let mut text = Text(&mut *(&raw mut INFO), 0);
        let _ = write!(text, "ok tag={tag} radio=IC-9700 flash={} eeprom={} lcd={},{},{} sd={}:{} flashlog={},{} netboot=0 persistence=ram tx=disabled ",
            words[3], words[5], g(0), g(1), g(2), if sd & ctl::SD_IN != 0 { "in" } else { "out" }, sd & 0x3fff_ffff,
            ctl::FLASH_ERASES.load(Ordering::Relaxed), ctl::FLASH_PROGRAMS.load(Ordering::Relaxed));
        let _ = tx_guard::guest_tx_log(&mut text);
        words[15] = (&raw const INFO) as u64;
        words[16] = text.1 as u64;
        core::ptr::write_volatile(&raw mut OHS_QEMU_GATE, words);
    }
}

#[cfg(not(feature = "fwtrace"))]
pub fn service(_ticks: u64) {
    unsafe {
        let ptr = (&raw mut OHS_QEMU_COMMAND).cast::<u8>();
        if core::ptr::read_volatile(ptr) == 1 { core::ptr::write_volatile(ptr, 3); }
    }
}

#[cfg(feature = "fwtrace")]
pub fn service(ticks: u64) {
    unsafe {
        let ptr = (&raw mut OHS_QEMU_COMMAND).cast::<u8>();
        if core::ptr::read_volatile(ptr) != 1 { return; }
        let len = core::ptr::read_volatile(ptr.add(1)) as usize;
        let command = core::slice::from_raw_parts(ptr.add(8), len.min(248));
        let result = core::str::from_utf8(command).map_err(|_| "invalid command")
            .and_then(hv_core::fwtrace::parse)
            .and_then(|cmd| ctl::TRACE.request(cmd));
        let mut size = 0;
        let ok = if result.is_ok() {
            ctl::TRACE.service(ticks);
            match ctl::TRACE.response() {
                Some(Ok(n)) => {
                    size = n;
                    if n != 0 { ctl::TRACE.read_dump(0, &mut *(&raw mut DUMP)); }
                    true
                }
                _ => false,
            }
        } else { false };
        ctl::TRACE.release();
        core::ptr::write_unaligned(ptr.add(4).cast::<u32>(), size as u32);
        core::ptr::write_volatile(ptr, if ok { 2 } else { 3 });
    }
}
