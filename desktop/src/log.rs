/// Join overlapping snapshots of an oldest-first ring. No cursor is exposed
/// by the protocol; a gap marker makes a lost overlap visible to the operator.
#[derive(Default)]
pub struct LogTail {
    previous: Vec<u8>,
    pub text: String,
}
impl LogTail {
    pub fn update(&mut self, snapshot: &[u8]) {
        let start = snapshot
            .iter()
            .position(|&b| b != 0)
            .unwrap_or(snapshot.len());
        let snapshot = &snapshot[start..];
        if snapshot == self.previous {
            return;
        }
        // KMP finds the longest old suffix matching the new prefix in linear
        // time, including when the ring has wrapped or a line is incomplete.
        let mut prefix = vec![0; snapshot.len()];
        for i in 1..snapshot.len() {
            let mut j = prefix[i - 1];
            while j > 0 && snapshot[i] != snapshot[j] {
                j = prefix[j - 1];
            }
            if snapshot[i] == snapshot[j] {
                j += 1;
            }
            prefix[i] = j;
        }
        let mut overlap = 0;
        if !snapshot.is_empty() {
            for &b in &self.previous {
                while overlap > 0 && (overlap == snapshot.len() || snapshot[overlap] != b) {
                    overlap = prefix[overlap - 1];
                }
                if snapshot[overlap] == b {
                    overlap += 1;
                }
            }
        }
        if overlap == 0 && !self.previous.is_empty() && !snapshot.is_empty() {
            self.text
                .push_str("\n[log restarted or ring overlap lost]\n");
        }
        self.text
            .push_str(&String::from_utf8_lossy(&snapshot[overlap..]));
        self.previous = snapshot.to_vec();
        // Bound a long-running window's memory while keeping a UTF-8 boundary.
        if self.text.len() > 1 << 20 {
            let mut start = self.text.len() - (1 << 20);
            while !self.text.is_char_boundary(start) {
                start += 1;
            }
            self.text.drain(..start);
        }
    }
    pub fn restart(&mut self) {
        self.previous.clear();
        self.text.push_str("\n[new run]\n");
    }
}
