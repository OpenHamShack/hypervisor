//! A new cable session keeps host policy and lifetime counters, never data.
use super::CdcHost;

impl CdcHost {
    pub(crate) fn disconnect(&mut self) {
        let pace = self.pace;
        let mut stats = self.stats;
        stats.configured_ns = None;
        #[cfg(feature = "usb-cdc-aux")]
        let aux = self.aux.take().map(|mut p| { p.disconnect(); p });
        *self = Self::new();
        self.pace = pace;
        self.stats = stats;
        #[cfg(feature = "usb-cdc-aux")]
        { self.aux = aux; }
    }
}
