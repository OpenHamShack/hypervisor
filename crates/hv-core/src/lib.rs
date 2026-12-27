//! The hypervisor core: everything that runs an AArch32 guest under our own
//! EL2 and knows nothing about which radio, or even which SoC, the guest
//! thinks it is on.
//!
//! What lives here: syndrome decoding (`esr`), the guest's register file as
//! the trap entry saves it (`vcpu`), condition and IT-state handling for an
//! instruction we emulate and step over (`cond`), stage-2 descriptors
//! (`stage2`), the CP15 view a guest is given (`cp15`, the CPU's identity
//! being data a SoC crate supplies), the MMIO device trait and bus every
//! peripheral model sits behind (`mmio`), the virtual GIC the guest's
//! interrupts come through (`vgic`), the loads and stores the CPU gives
//! no syndrome for, decoded and carried out here (`insn`), and the
//! counters the spike reports (`stats`). The register-level glue that only
//! makes sense on the CPU is in `arch`, compiled for AArch64 only, so
//! everything else is unit-tested on the build host.
//!
//! Rule for this crate: no addresses, no peripheral, no radio. If a constant
//! here would be different on the IC-9700, it belongs in `rza1` or a radio
//! crate.
#![cfg_attr(not(test), no_std)]

#[cfg(target_arch = "aarch64")]
pub mod arch;
extern crate self as hv_core;

pub mod bytering;
pub mod cond;
pub mod cp15;
pub mod crc32;
pub mod crash;
pub mod esr;
pub mod extabort;
pub mod guestclock;
pub mod uncached;
pub mod fetchcoh;
pub mod timing;
#[cfg(feature = "fwtrace")]
pub mod fwtrace;
pub mod insn;
pub mod i2c;
pub mod inflate;
pub mod mdio;
pub mod mmio;
pub mod pcm;
pub mod stage2;
pub mod stats;
pub mod perf;
pub mod udpframe;
pub mod vcpu;
pub mod vgic;
#[cfg(feature = "guest-net")]
pub mod guestnet;
#[cfg(feature = "wifi-radio")]
pub mod wifi_radio;

pub mod guest;

#[cfg(feature = "rtos")]
pub mod rtos;

#[cfg(feature="pidebug")]
pub mod diagnostics;
#[cfg(feature="pidebug")]
pub mod crashreport;

// The picker validates private tables without enabling runtime diagnostics.
pub mod errwatch;
#[cfg(any(feature = "pidebug", feature = "rtos", feature = "snapshot", feature = "firmware-identity"))]
pub mod sha256;

#[cfg(feature="pidebug")]
pub mod itrace;


#[cfg(feature = "snapshot")]
pub mod snapshot;
