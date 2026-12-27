# fwmod conformance contract (version 1)

Run `emu/.venv/bin/python3 tools/fwmod/conformance/run.py --stock-dir /path/to/radios`.
`--report FILE` writes statuses; `--only SUBSTRING` selects cases. Exit status is nonzero
if any case fails. A missing whole-file stock MD5 is **SKIP**, never PASS. Discovery searches
recursively, so both flat directories and `versions/` work. An empty directory exercises
all independent cases and skips every case requiring Icom bytes. No firmware is downloaded.

`cases.json` is the portable interface, not a list of Python test names. Each case has:

- `id`: unique stable string; `action`: operation defined below.
- `input.stock`: exact `{model, version, container_md5}`; resolve only the user's own file.
  `input.fixture: "synthetic-v1"` instead selects the entirely synthetic fixture below.
- `input.recipes`: ordered recipe descriptions. An `ops` description is a version-1 recipe
  with the supplied operations, default metadata from `make_recipe` in `run.py`, and the
  input's exact identity. Optional `id`, `identity` and `metadata` override these fields.
  A `generator` description names `region`, `gc-tx`, `labels`, `logo` or `loader` and its
  `params`. Logos use `vectors.synthetic_rgba()` (64×32), never OEM artwork.
- `expected`: recursive subset of the result. Object keys outside that subset are allowed;
  arrays and scalars must match exactly. `refusal` means compare the stable error code.
  `atomic` returns a captured refusal and `unchanged: true` instead of propagating it.

Actions:

| action | result / requirement |
|---|---|
| `build` | apply recipes, seal and decode/verify; result MD5, length, manifest, budget, recipe ids and change count; `length_equals_stock` is a boolean; optional `reads` check planned bytes |
| `atomic` | apply all but the last recipe; last must refuse and restore **all spaces**, extensions, changes, recipes and groups |
| `order` | apply recipes forward and reverse; output bytes and budgets must match; recipe list order remains observable |
| `output-path` | attempt the CLI firmware path guard on a repository `tasks/` path without writing it; refuse `E_OUTPUT_PATH` |
| `truncate-codec` | remove the last byte of the synthetic container; refuse `E_CODEC` |
| `mask` | generate a mask from explicit synthetic `width`, `height`, `rgba` hex and optional `target_h`; invalid input refuses `E_PARAMETER` |
| `unknown-stock` | alter synthetic byte zero and request a build without supplying a table; refuse `E_UNKNOWN_FIRMWARE` |
| `validate` | validate `input.recipe` without applying it |
| `validate-table` | load the repository-relative `input.table`, apply path/value `mutations`, validate schema without firmware |
| `capabilities` | full validated `capabilities(stock)` result |
| `table-capabilities` | query declarations for `input.features` without firmware; deliberately distinct from validating a loaded file |
| `factory-capabilities` | synthetic placement example for `input.features`; `factory_assets` moves logo/menu/fonts to factory flash |
| `feature` | require a table for `input.feature`, checking asset placement first |
| `corrupt-seal` | flip bit zero at container `input.offset`, supply matching identity to reach seal validation |
| `profile-padding` | synthetic space `cpu` byte 16 is made nonzero; revalidate region `zero` |
| `table-evidence` | synthetic table claims an incorrect MD5 at CPU `0x1000`, length four; must refuse |
| `verify-tamper` | change synthetic output byte zero and recompute its valid seal; verification against the unchanged plan must refuse |
| `lzss` | construct bytes, compress, check length/MD5 and exact round trip including consumed length |
| `decode-lzss` | decode `encoded` hex to `length`; compare data MD5 and consumed bytes |
| `probe` / `identity` | run the named codec probe / derive the validated stock identity |
| `decode` | validated identity, codec summary, writable space names and opaque component metadata |
| `table-identity` | override the supplied table identity before building; exercise model/release/MD5 refusals |
| `codec-call` | directly call generate, encode, verify or budget, including disabled operations |
| `duplicate-stock-table` | load two copies of one stock table; refuse `E_TABLE` |
| `ic705-feedback` | synthetic feedback forward/reverse inverse and split-stream continuity |
| `ic705-inverses` | compare independent LZSS decoders' bytes/consumption for every stream and feedback inverses for every domain |
| `ic705-domains` | repack, validate four seals, compare protected regions and preserve opaque tail bytes |
| `ic705-malformed` / `ic705-tamper` | malformed transforms/release evidence and validly sealed protected-byte tampering |
| `ic705-overflow` / `ic705-wrong-table` | RAM/slot overflow and another radio's table refusals |
| `ic705-ram-marker` | exercise the proved free RAM region, deterministic output and budgets (byte test only) |

There are 200 cases from icom-emu d25ee7a. Table mutations support `delete: true`.
The IC-7610 1.45 stock is needed only to prove the IC-9700 probe declines it;
that case skips if the exact `.dat` is absent. `table-capabilities`, table
validation, duplicate-table detection and synthetic feedback run without stock.

LZSS input descriptors: `hex` with `hex`; `zeros` with `length`; `counter` with `length`
uses xorshift32 starting `0x12345678` (xor left 13, right 17, left 5; mask every left
shift to u32, emit low byte). `max-distance` is the first 4095 counter bytes plus its
first 18 bytes again. `golden` is §11 G1. Empty and one-byte cases are explicit. The
initial-ring decode case tests an 18-byte reference independently of the compressor.

Synthetic fixture v1: 224 bytes, initially 192 zeros followed by MD5(zeros×128) and
MD5(zeros×64). Domain `main` is `[0,128)` with digest at 192; `display` is `[128,192)`
with digest at 208. Spaces: `cpu` = bytes `[0,64)` at `0x1000`, growable to `0x1100`;
`assets` = `[64,128)` at zero; `display` = `[128,192)` at `0x2000`. All are writable,
little-endian. Region `zero` is CPU `[0x1010,0x1040)`; `grow` is free RAM
`[0x1040,0x1100)`. Encoding refuses a CPU image larger than its 64-byte slot. Encode
copies each planned space in order, then recomputes both seals. The only budget is
`cpu_slot` (capacity 64). Identity is `TEST`, `1.0`, and the stock MD5 in the cases.
The code asset class has placements in both main and display domains, exercising
multi-domain asset declarations. The fixture codec is registered only inside this adapter, never in production.

Independent expected synthetic output hashes are constructed directly from the specified
writes and MD5 domains (not by calling the engine). Existing G1–G7 remain unchanged.
A new radio adds cases here by exact identity, including one output hash per supported
feature, several sealed domains where applicable, missing-table and factory-asset refusals,
budget failure, stock revert, protected-byte preservation and emulator evidence. Do not
commit stock, decoded images or screenshots. Hashes, lengths and offsets are sufficient.
