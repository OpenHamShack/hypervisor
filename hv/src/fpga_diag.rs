//! IC-9700 incomplete-register diagnostics, absent from other radio builds.
use super::*;

pub fn access(name: Option<&str>, write: bool, pc: u32, ipa: u32, size: u8) {
    if let Some(name @ ("fpga-stub-first" | "cpld-stub-first")) = name {
        let direction = if write { 'W' } else { 'R' };
        println!("icom-hv: {name} {direction} {ipa:08x} ({size}) PC {pc:08x}: partial/unknown behaviour");
    }
}
