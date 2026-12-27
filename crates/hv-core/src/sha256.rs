//! Shared firmware identity digest for crash, dialog and RTOS reports.
use sha2::{Digest, Sha256};
pub fn digest(bytes: &[u8]) -> [u8; 32] { Sha256::digest(bytes).into() }

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn vectors() {
        for (s, expected) in [
            (
                "",
                "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855",
            ),
            (
                "abc",
                "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
            ),
            (
                "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq",
                "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1",
            ),
        ] {
            let got = digest(s.as_bytes())
                .iter()
                .map(|b| std::format!("{b:02x}"))
                .collect::<std::string::String>();
            assert_eq!(got, expected);
        }
    }
}
