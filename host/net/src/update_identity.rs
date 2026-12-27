//! Build identity is in linked code, never inferred from a filename or guest bytes.
include!(concat!(env!("OUT_DIR"), "/update_identity.rs"));
pub fn release() -> u64 {
    // Keep the complete marker in the linked code even with LTO.
    let _ = unsafe { core::ptr::read_volatile(IDENTITY.as_ptr()) };
    RELEASE
}
