/// Request body accumulator shared by the production control port and
/// host tests. No Debug impl: password bytes never become diagnostics.
pub struct LoginRequest {
    user: [u8; 16],
    user_len: usize,
    password: [u8; 16],
    len: usize,
    used: usize,
}
impl LoginRequest {
    pub fn new(user: &[u8], len: usize) -> Option<Self> {
        if user.is_empty()
            || user.len() > 16
            || !(1..=16).contains(&len)
            || !user.iter().all(|b| (33..=126).contains(b))
        {
            return None;
        }
        let mut name = [0; 16];
        name[..user.len()].copy_from_slice(user);
        Some(Self {
            user: name,
            user_len: user.len(),
            password: [0; 16],
            len,
            used: 0,
        })
    }
    pub fn remaining(&self) -> usize {
        self.len - self.used
    }
    pub fn feed(&mut self, b: &[u8]) -> usize {
        let n = b.len().min(self.remaining());
        self.password[self.used..self.used + n].copy_from_slice(&b[..n]);
        self.used += n;
        n
    }
    pub fn finish<T>(
        &self,
        save: impl FnOnce(&str, &str) -> Result<T, &'static str>,
    ) -> Result<T, &'static str> {
        if self.remaining() != 0 {
            return Err("incomplete login body");
        }
        let user =
            core::str::from_utf8(&self.user[..self.user_len]).map_err(|_| "invalid login")?;
        let password =
            core::str::from_utf8(&self.password[..self.len]).map_err(|_| "invalid login")?;
        rsba1::Config::new(user, password, 0x4948_c351)
            .ok_or("login must be 1 to 16 printable ASCII bytes")?;
        save(user, password)
    }
}
impl Drop for LoginRequest {
    fn drop(&mut self) {
        self.password.fill(0);
    }
}
