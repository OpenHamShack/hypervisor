These are synthetic host settings, with synthetic credentials and addresses;
they contain no Icom bytes. The six files were emitted by the unmodified
`Settings::encode` in integration 9 (`f07a5b4`) and integration 10
(`5e792611` / `base/icomhv`), compiled with Rust 1.98.1. The adjacent writer
source files record the inputs; `settings.rs` and `crc32.rs` came directly
from the corresponding Git revision. Each generation covers open, token
and hosts access. Integration 10 also enables CW input and a confirmed USB
speaker, so the regression checks the positional extensions too.

The independent older reader in `settings_generations.rs` understands only
USB1, skips CWK1, and verifies the unchanged base access/PIN/host fields.
Actual integration 9/10 images cannot read the new framed tail: replace the
picker and every radio image together before saving with integration 11.
