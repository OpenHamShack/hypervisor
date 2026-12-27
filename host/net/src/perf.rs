//! Bounded formatter for a frozen control-port performance reply.
pub struct Buffer<'a> {
    bytes: &'a mut [u8],
    len: usize,
}
impl<'a> Buffer<'a> {
    pub fn new(bytes: &'a mut [u8]) -> Self {
        Self { bytes, len: 0 }
    }
    pub fn len(&self) -> usize {
        self.len
    }
}
impl core::fmt::Write for Buffer<'_> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let end = self.len.checked_add(s.len()).ok_or(core::fmt::Error)?;
        let out = self.bytes.get_mut(self.len..end).ok_or(core::fmt::Error)?;
        out.copy_from_slice(s.as_bytes());
        self.len = end;
        Ok(())
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use core::fmt::Write;
    #[test]
    fn report_and_buffer_are_bounded() {
        let mut bytes = [0; 49152];
        let mut out = Buffer::new(&mut bytes);
        hv_core::perf::report(&mut out, "ic7610").unwrap();
        let n = out.len();
        assert!(
            core::str::from_utf8(&bytes[..n])
                .unwrap()
                .starts_with("perf version=1 radio=ic7610\n")
        );
        assert_eq!(&bytes[n - 2..n], b".\n");
        let mut tiny = [0; 4];
        let mut out = Buffer::new(&mut tiny);
        assert!(out.write_str("12345").is_err());
        assert_eq!(out.len(), 0);
    }
}
