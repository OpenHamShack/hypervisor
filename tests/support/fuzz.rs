//! Reproducible, dependency-free mutation engine; synthetic inputs only.
//! IHV_FUZZ_CASES scales campaigns without changing the checked-in seed.
#[path = "../../host/net/tests/support/prng.rs"]
mod prng;

pub struct Fuzz(pub u64);
impl Fuzz {
    pub fn next(&mut self) -> usize {
        prng::next(&mut self.0) as usize
    }
    pub fn bytes(&mut self, out: &mut [u8]) {
        for b in out {
            *b = self.next() as u8;
        }
    }
    pub fn mutate(&mut self, seed: &[u8], max: usize) -> Vec<u8> {
        let mut out = seed.to_vec();
        match self.next() % 5 {
            0 => {
                out.truncate(self.next() % (out.len() + 1));
            }
            1 => {
                out.resize(self.next() % (max + 1), self.next() as u8);
            }
            2 => {
                out.resize(self.next() % (max + 1), 0);
                self.bytes(&mut out);
            }
            _ => {}
        }
        for _ in 0..1 + self.next() % 8 {
            if !out.is_empty() {
                let i = self.next() % out.len();
                out[i] ^= self.next() as u8;
            }
        }
        out.truncate(max);
        out
    }
}
pub fn cases() -> usize {
    std::env::var("IHV_FUZZ_CASES")
        .ok()
        .map(|v| v.parse().expect("IHV_FUZZ_CASES must be an integer"))
        .unwrap_or(4096)
        .clamp(1, 1_000_000)
}
