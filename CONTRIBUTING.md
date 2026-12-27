# Contributing

Thanks for your interest. A few rules keep this project safe to share and safe to
build on.

## Clean-room, always

This is a clean-room project. Contributions must be your own work, or derived only
from material you are licensed to use that way.

- **No firmware bytes.** Do not add Icom firmware, fragments of it, or data
  extracted from it (lookup tables, calibration data, boot logos, menu tiles,
  coverage tables, symbol dumps). Describe the *hardware* — addresses, registers,
  formats, behaviour — never copy the radio's own *data*.
- **No copied source.** Do not paste code from other emulators, from vendor SDKs,
  or from disassembly. Hardware facts (register addresses, bit meanings, timing)
  are fine; expression is not.
- **Bring your own firmware.** Tests and examples must run against synthetic data
  or against firmware the runner supplies — never against a bundled image.

If you are unsure whether something is a hardware fact or firmware-derived data,
ask in an issue before you send it.

## Tests execute behaviour

Tests must drive the emulated hardware and assert on what it *does*. A test that
greps source text for a string is not acceptable — it passes while the feature is
broken and fails when someone rewords a comment.

## Style

- Read a neighbouring file before adding one; match its conventions.
- Comments explain the decision — why this way, what breaks if it changes — not a
  paraphrase of the code.
- Keep the build self-contained: no assets or scripts fetched at build or run time.

## Submitting

Run `cargo build` and `cargo test` before opening a pull request, and say what you
ran. Describe the hardware behaviour your change reproduces and how you verified it.
