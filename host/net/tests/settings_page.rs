//! Exercise the production Pi settings page, font rasterizer and page flips on
//! host-owned RAM. Synthetic settings only; no MMIO, firmware or radio traffic.
#![cfg(feature = "usb-eth")]
mod host {
    pub use bcm2711::fb;
}
#[path = "../../../hv/src/settings_canvas.rs"]
mod settings_canvas;
#[path = "../../../hv/src/settings_page.rs"]
mod settings_page;
#[path = "../../../hv/src/terminus.rs"]
mod terminus;
