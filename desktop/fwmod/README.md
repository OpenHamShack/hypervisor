# FWMOD Rust engine

The std-only core implements icom-emu main d25ee7a's MIT radio-neutral FWMOD
contract (the supplied `ref/docs_FWMOD-SPEC.md`, §§12, 15–16). Attribution is in
`../../LICENSES/icom-emu-MIT.txt`. No stock firmware or decoded OEM asset ships.

`Catalogue::bundled()` embeds every `data/radios/<radio>/<release>.json` at build
time. `Catalogue::load(data_directory)` loads that same schema at runtime. Exact
whole-file MD5 selects a table; the codec independently derives the radio/release
and validates every seal. Ten IC-7300 tables through 1.42 retain their reference
contents; the locally reviewed 1.43 table adds cosmetic labels and logos.
`data/profiles/7300-*.json` are compatibility symlinks, not extra sources of facts.

The core operates on an `Image` of arbitrary named `Space`s with their own bounds,
growth permission, byte order and `SealDomain`. Recipes apply atomically across
all spaces, changes, groups and recipe history. Expectation checks precede overlap
checks. Encoding, verification, named budgets and output summaries belong to the
codec. `Catalogue::capabilities(stock)` validates the complete file before querying features.
`Profile::check_image` verifies asset domains/spaces and evidence MD5s;
`Profile::capabilities` describes a profile already validated by `Build::new`.
Calling `feature_status` directly only queries table declarations.

All 22 §16 refusal codes are in `Code`. `Code::ui_message()` provides the specified
English message; `Error` displays that message, the code and diagnostic detail.
Unknown stock, including modified files and radios without tables, refuses with
`E_UNKNOWN_FIRMWARE`. Missing features use `E_NO_TABLE`; factory asset dependencies
use `E_ASSET_NOT_IN_CONTAINER` first and name their physical location.

## Adding a radio

1. Implement `ContainerCodec` under `src/radios/<radio>/` and register it in
   `src/radios/mod.rs`. Follow every §15 decode, release, table-validation, encode,
   verify, budget and summary guarantee. Keep all radio strategy code here.
2. Add one schema-1 table per exact stock MD5 in `data/radios/<radio>/`. Declare
   all six asset classes and reasons for omitted features. Validate strategy
   fields without stock and anchors/evidence against stock. Facts grant no writes.
3. Implement `generate` using the same four operations. `choices` supplies wizard
   metadata and parameters without generating restricted recipes. `media` is an
   optional, independently proved SD/Pi export hook; its default is `E_NO_TABLE`.
   No core or wizard changes are needed for another radio using these features.
4. Add portable cases by exact identity, independent output hashes, domain seals,
   protected-byte preservation, rollback, budgets and order independence. Run
   applicable G1–G7 equivalents and emulator checks per release and feature.
   Missing stock is SKIP. Never invent offsets or claim unrun emulator proof.

The IC-705 E140 table and IC-9700 1.50 table are unchanged MIT reference copies.
The IC-705 codec checks feedback XOR, all four seals, embedded sub-CPU streams,
independent release/E-J evidence and the proved RAM bounds. Its encoder preserves
protected components and verifies the repack with a second LZSS decoder adapted
from SQ6EMM's vendored MIT decoder (`../../LICENSES/SQ6EMM-MIT.txt`). Only stock
repack is offered by the wizard; all seven customisation features retain the
table's omission reason and `E_NO_TABLE`. No other IC-705 release was supplied.
The IC-9700 codec authenticates the exact whole file and independently decoded
bootstrap/main CPU hashes with MD5/SHA-256. Its external authentication envelope
does not claim embedded seals or writable spaces. Building remains disabled,
including stock repack, until an inverse encoder is proved.

`ContainerCodec::build_mode` describes recipe builds, stock repack or disabled
building to front ends. It grants no writes and changes no recipe operations.
The wizard also checks this mode when reviewing choices, and offers media export
only when a codec supplies a proved hook.

The IC-7300 implementation owns its LZSS container, all four stock seals, diode
signatures, logo geometry, label anchors and loader hooks. Coverage tables work
for all ten declared releases; labels for 1.40–1.42; logos for 1.41–1.42; the
installed MIT loader for 1.42. The 1.43 table enables labels/logos only; it
explicitly declines region, general TX, loader and menu-tile recipes. Its private
release checks and address moves are in [ic7300-v143.md](../../notes/ic7300-v143.md).
Capability queries never build general-coverage TX.
The engine enforces `allow_restricted`; the desktop also gates region changes.

## Validation

`tests/conformance.rs` ports all 200 portable cases; its two-domain, three-space
fixture is compiled only into tests. `data/conformance/cases.json` is an unchanged
reference copy; its README describes the adapter actions. Every case is dispatched
and reports PASS/SKIP/FAIL;
object expectations are recursive subsets, arrays/scalars match exactly.
Private stock is resolved recursively by MD5, never by filename. An optional
`FWMOD_CONFORMANCE_REPORT` path records statuses as JSON (no firmware bytes).

```sh
ICOM_FW_DIR=/path/to/your/radios \
FWMOD_STOCK=/path/to/your/ic7300/7300_142.dat \
CARGO_BUILD_JOBS=16 cargo test --offline --locked --manifest-path desktop/Cargo.toml \
  --target x86_64-unknown-linux-gnu --workspace --all-targets -- --nocapture
```

This workspace contains the desktop, fwmod and audio-output crates. Set
`FWMOD_REQUIRE_ALL_STOCK=1` when every case's stock must be present; otherwise missing
private cases explicitly SKIP. Point `ICOM_FW_DIR` at an empty directory to audit
skipping. G1–G3/G5 run without stock; G4/G6/G7 use the retained `golden.json` and
stock 1.42. The golden test also builds all three installed loader variants.
The IC-7610 probe-decline case needs its private 1.45 `.dat` even though this
engine has no IC-7610 release table. A ZIP alone does not satisfy stock discovery.

Firmware is never downloaded or uploaded. Test builds remain in memory. The shared
`storage::guard` and the desktop writer keep any saved output in private/scratch
storage or outside a repository, and never overwrite an existing destination.
