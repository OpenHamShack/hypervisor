//! Host-only peer bridge for private-firmware parser conformance tests.
use hv_core::mmio::GuestMem;
use ic705::bluetooth::Bluetooth;

struct Memory<'a>(&'a mut [u8]);
impl GuestMem for Memory<'_> {
    fn read(&mut self, addr: u32, out: &mut [u8]) -> Result<(), ()> {
        let off = addr.checked_sub(0x2000_0000).ok_or(())? as usize;
        out.copy_from_slice(self.0.get(off..off + out.len()).ok_or(())?);
        Ok(())
    }
    fn write(&mut self, _: u32, _: &[u8]) -> Result<(), ()> {
        Err(())
    }
}

#[unsafe(no_mangle)]
unsafe extern "C" fn bt_new(ram: *mut u8, len: usize) -> *mut Bluetooth {
    let mut b = Bluetooth::new();
    let mut m = Memory(unsafe { std::slice::from_raw_parts_mut(ram, len) });
    b.bind(&mut m);
    b.pins(0, true, true);
    if !b.ready() {
        return std::ptr::null_mut();
    }
    Box::into_raw(Box::new(b))
}
#[unsafe(no_mangle)]
unsafe extern "C" fn bt_free(b: *mut Bluetooth) {
    unsafe { drop(Box::from_raw(b)) };
}
#[unsafe(no_mangle)]
unsafe extern "C" fn bt_byte(b: *mut Bluetooth, now: u64, byte: u8) {
    unsafe { &mut *b }.cpu_byte(now, byte);
}
#[unsafe(no_mangle)]
unsafe extern "C" fn bt_step(b: *mut Bluetooth, now: u64) {
    unsafe { &mut *b }.step(now);
}
#[unsafe(no_mangle)]
unsafe extern "C" fn bt_take(b: *mut Bluetooth, now: u64) -> i32 {
    unsafe { &mut *b }.take(now).map_or(-1, i32::from)
}
