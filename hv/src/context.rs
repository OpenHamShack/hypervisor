//! Guest ownership and core binding. The 7610 dual profile adds guest 1,
//! private backing, a stack and CoreContext; every other profile keeps
//! guest 0 alone. Install the context before enabling guest vectors.
use super::*;
use hv_core::guest::{FastState, GuestId, VmId};
use hv_core::guestclock::HostEpoch;

pub struct Guest {
    #[allow(dead_code)] // Used to route guest endpoints in stage 2.
    pub id: GuestId,
    pub vmid: VmId,
    pub memory: GuestRam,
    pub vm: Global<Vm>,
    pub s2: Global<stage2::Tables>,
    pub entry: Global<Frame>,
    pub budget: core::sync::atomic::AtomicU64,
    pub aux: UnsafeCell<[&'static [u8]; host::memmap::AUX_SLOTS]>,
    pub speaker: host::hdmi_audio::SpeakerRing,
    #[cfg(all(feature = "usb-audio", not(feature = "ic7610")))]
    pub usb_speaker: Global<bcm2710_net::usb_audio::Fanout>,
    #[cfg(not(feature = "rendering"))]
    pub lcd_shadow: Global<[u8; LCD_BYTES]>,
    #[cfg(all(feature = "pi400", not(feature = "soft-vgic")))]
    pub lrs: Global<host::gic::ListRegs>,
    #[cfg(feature = "fast-check")]
    pub gic_shadow: Global<hv_core::vgic::Gic>,
    #[cfg(feature = "net")]
    pub net: Global<netlink::NetLink>,
    #[cfg(feature = "net")]
    pub fwup: fwup::State,
    #[cfg(feature = "gdb")]
    pub gdb: gdb::State,
    #[cfg(feature = "mmio-profile")]
    pub profile: prof::State,
    #[cfg(all(
        feature = "net",
        feature = "pi400",
        not(feature = "ic7610")
    ))]
    pub netclock: UnsafeCell<netclock::State>,
    #[cfg(feature = "card")]
    pub card: card::State,
    #[cfg(feature = "picked")]
    pub picked: picked::State,


}
// Each Guest's mutable cells have one owner core. Worker hand-offs retain
// their original atomics. No accessor forms a mutable reference to Guest.
unsafe impl Sync for Guest {}

pub static GUEST0: Global<Guest> = Global::new();

// Keep the large owned storage in BSS instead of padding the load image.
#[inline(never)]
#[allow(unused_braces)] pub unsafe fn init_guest0() {
    unsafe {
        GUEST0.init(Guest {
            id: GuestId(0),
            vmid: VmId(1),
            memory: GuestRam::new(
                hv_core::mmio::BusMap {
                    ram: (
                        rza1::map::RAM_BASE,
                        radio::SOC.ram_size,
                        host::memmap::GUEST_RAM as u64,
                    ),
                    flash: (
                        rza1::map::FLASH0_BASE,
                        radio::SOC.flash_size,
                        host::memmap::GUEST_FLASH as u64,
                    ),
                    ext: radio::EXT_RAM,
                    ext_pa: host::memmap::GUEST_EXT_RAM.start as u64,
                    ext_align: stage2::BLOCK,
                },
                { #[cfg(feature = "ic7610-dual")] { crate::display::shared() } #[cfg(not(feature = "ic7610-dual"))] { &[] } },
            ),
            vm: Global::new(),
            s2: Global::new(),
            entry: Global::new(),
            budget: core::sync::atomic::AtomicU64::new(u64::MAX),
            aux: UnsafeCell::new([&[]; host::memmap::AUX_SLOTS]),
            speaker: host::hdmi_audio::SpeakerRing::new(),
            #[cfg(all(feature = "usb-audio", not(feature = "ic7610")))]
            usb_speaker: Global::new(),
            #[cfg(not(feature = "rendering"))]
            lcd_shadow: Global::new(),
            #[cfg(all(feature = "pi400", not(feature = "soft-vgic")))]
            lrs: Global::new(),
            #[cfg(feature = "fast-check")]
            gic_shadow: Global::new(),
            #[cfg(feature = "net")]
            net: Global::new(),
            #[cfg(feature = "net")]
            fwup: fwup::State::new(),
            #[cfg(feature = "gdb")]
            gdb: gdb::State::new(),
            #[cfg(feature = "mmio-profile")]
            profile: prof::State::new(),
            #[cfg(all(
                feature = "net",
                feature = "pi400",
                not(feature = "ic7610")
            ))]
            netclock: UnsafeCell::new(netclock::State::new()),
            #[cfg(feature = "card")]
            card: card::State::new(),
            #[cfg(feature = "picked")]
            picked: picked::State::new(),


        })
    };
}

pub const LOG: usize = if cfg!(feature = "fast-check") { 16 } else { 0 };

#[derive(Clone, Copy)]
pub struct StackBounds {
    #[allow(dead_code)]
    pub bottom: usize,
    pub top: usize,
}

#[repr(C)]
pub struct CoreContext {
    // vectors.s: count at byte 0, log at byte 8, reached through TPIDR_EL2.
    pub fast: UnsafeCell<FastState<LOG>>,
    #[cfg(feature = "fast-check")]
    pub cpacr_checked: UnsafeCell<u64>,
    pub timing: UnsafeCell<hv_core::perf::Timing>,
    pub residency: UnsafeCell<hv_core::timing::Residency>,
    pub tick_timing: UnsafeCell<hv_core::timing::Counters>,
    guest: *const Guest,
    pub stack: UnsafeCell<Option<StackBounds>>,
}
unsafe impl Sync for CoreContext {}
impl CoreContext {
    const fn new(guest: *const Guest) -> Self {
        Self {
            fast: UnsafeCell::new(FastState::new()),
            #[cfg(feature = "fast-check")]
            cpacr_checked: UnsafeCell::new(0),
            timing: UnsafeCell::new(hv_core::perf::Timing::new()),
            residency: UnsafeCell::new(hv_core::timing::Residency::new()),
            tick_timing: UnsafeCell::new(hv_core::timing::Counters::new()),
            guest,
            stack: UnsafeCell::new(None),
        }
    }
}
const _: () = assert!(core::mem::offset_of!(CoreContext, fast) == 0);
const _: () = {
    use hv_core::perf::Timing;
    assert!(core::mem::size_of::<Timing>() == 32);
    assert!(core::mem::offset_of!(Timing, resumed) == 0);
    assert!(core::mem::offset_of!(Timing, entered) == 8);
    assert!(core::mem::offset_of!(Timing, host) == 16);
    assert!(core::mem::offset_of!(Timing, guest) == 24);
};
const _: () = assert!(core::mem::offset_of!(FastState<LOG>, cpacr) == 0);
const _: () = assert!(core::mem::offset_of!(FastState<LOG>, log) == 8);
#[cfg(feature = "fast-check")]
pub const CPACR_CHECKED_OFFSET: usize = core::mem::offset_of!(CoreContext, cpacr_checked);
#[cfg(not(feature = "fast-check"))]
pub const CPACR_CHECKED_OFFSET: usize = 0;
pub static CORE0: CoreContext = CoreContext::new(GUEST0.ptr());
// Existing host save worker is explicitly bound to guest 0. It owns no VM
// or guest execution. Stage 2 must route host endpoints before offering peer I/O.
#[cfg(any(feature = "card", feature = "picked"))]
static SERVICE_CORE: CoreContext = CoreContext::new(GUEST0.ptr());

/// # Safety
/// This context must be bound to this core exclusively, before exceptions.
pub unsafe fn install(context: &'static CoreContext) {
    unsafe {
        core::arch::asm!("msr tpidr_el2, {}", "isb", in(reg) context as *const _ as u64, options(nostack))
    };
}
pub fn current() -> &'static CoreContext {
    let p: u64;
    unsafe {
        core::arch::asm!("mrs {}, tpidr_el2", out(reg) p, options(nostack, preserves_flags));
        &*(p as *const CoreContext)
    }
}
pub fn guest() -> &'static Guest {
    unsafe { &*current().guest }
}
#[cfg(any(feature = "card", feature = "picked"))]
pub fn service_core() {
    unsafe { install(&SERVICE_CORE) };
}

// A radio-wide origin, never reset by a single guest's warm reboot. Paired
// QEMU guests coordinate through RADIO_CLOCK over this origin.
pub static EPOCH: Global<HostEpoch> = Global::new();
#[cfg(all(feature = "ic7610-dual", feature = "qemu", not(feature = "snapshot")))]
pub static RADIO_CLOCK: Global<hv_core::guestclock::PairClock> = Global::new();

#[cfg(feature = "ic7610-dual")]
pub static GUEST1: Global<Guest> = Global::new();
#[cfg(feature = "ic7610-dual")]
pub static CORE1: CoreContext = CoreContext::new(GUEST1.ptr());
#[cfg(feature = "ic7610-dual")]
#[allow(unused_braces)] pub unsafe fn init_guest1() {
    unsafe {
        GUEST1.init(Guest {
            id: GuestId(1),
            vmid: VmId(2),
            memory: GuestRam::new(
                hv_core::mmio::BusMap {
                    ram: (
                        rza1::map::RAM_BASE,
                        radio::SOC.ram_size,
                        crate::display::RAM as u64,
                    ),
                    flash: (
                        rza1::map::FLASH0_BASE,
                        radio::SOC.flash_size,
                        crate::display::FLASH as u64,
                    ),
                    ext: crate::display::EXT,
                    ext_pa: crate::display::CS3 as u64,
                    ext_align: stage2::BLOCK,
                },
                crate::display::shared(),
            ),
            vm: Global::new(),
            s2: Global::new(),
            entry: Global::new(),
            budget: core::sync::atomic::AtomicU64::new(u64::MAX),
            aux: UnsafeCell::new([&[]; host::memmap::AUX_SLOTS]),
            speaker: host::hdmi_audio::SpeakerRing::new(),
            #[cfg(all(feature = "usb-audio", not(feature = "ic7610")))]
            usb_speaker: Global::new(),
            #[cfg(not(feature = "rendering"))]
            lcd_shadow: Global::new(),
            #[cfg(all(feature = "pi400", not(feature = "soft-vgic")))]
            lrs: Global::new(),
            #[cfg(feature = "fast-check")]
            gic_shadow: Global::new(),
            #[cfg(feature = "net")]
            net: Global::new(),
            #[cfg(feature = "net")]
            fwup: fwup::State::new(),
            #[cfg(feature = "gdb")]
            gdb: gdb::State::new(),
            #[cfg(feature = "mmio-profile")]
            profile: prof::State::new(),
            #[cfg(all(
                feature = "net",
                feature = "pi400",
                not(feature = "ic7610")
            ))]
            netclock: UnsafeCell::new(netclock::State::new()),
            #[cfg(feature = "card")]
            card: card::State::new(),
            #[cfg(feature = "picked")]
            picked: picked::State::new(),


        })
    };
}
