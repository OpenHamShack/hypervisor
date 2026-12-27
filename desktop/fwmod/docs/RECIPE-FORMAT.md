# Recipe format

A **recipe** is a small JSON file that describes a set of edits to one specific
firmware build. It is declarative: it names the bytes it expects to find and the
bytes it wants in their place, and the engine refuses to apply it to anything but
the exact build it was written for.

Recipes are **bring-your-own**. This project ships no Icom firmware and no recipe
that patches Icom firmware; the only recipe included is `demo-rename`, which
patches the synthetic `DEMO-RX` image used for the examples and tests. To modify a
real radio you supply its firmware file and write (or obtain) a recipe for it.

The worked example referenced throughout is
[`data/examples/recipes/demo-rename.json`](../data/examples/recipes/demo-rename.json),
which operates on [`data/examples/demo-stock.bin`](../data/examples/demo-stock.bin)
and is described by [`data/examples/radios/demo.json`](../data/examples/radios/demo.json)
(see [TABLE-FORMAT.md](TABLE-FORMAT.md)).

## Top level

```json
{
  "fwmod": 1,
  "id": "demo-rename",
  "title": "Demo: flip the flag and stamp free RAM",
  "summary": "A worked example recipe for the DEMO-RX synthetic radio.",
  "restricted": false,
  "default": "off",
  "warnings": [],
  "firmware": [ { "model": "DEMO-RX", "version": "1.0", "container_md5": "9150147c1d3c3404fb8db6f665d3c15b" } ],
  "ops": [ … ]
}
```

| field | required | meaning |
| --- | --- | --- |
| `fwmod` | yes | Schema version. Must be `1`. |
| `id` | yes | Stable identifier. Lowercase letters/digits, with `.`/`-` allowed after the first character. |
| `title` | yes | One short line shown in the wizard. |
| `summary` | yes | A sentence describing what the recipe does. |
| `group` | no | A grouping hint. The value `"region"` additionally marks the recipe as transmit-affecting. |
| `restricted` | yes | `true` for an edit that needs an explicit opt-in. A restricted recipe **must** set `default` to `"off"` and carry at least one `warnings` entry. |
| `default` | yes | `"on"` or `"off"` — whether the wizard preselects it. |
| `warnings` | yes | Array of strings shown before applying. May be empty only when `restricted` is `false`. |
| `firmware` | yes | One or more identities this recipe applies to (see below). Non-empty. |
| `generator` | no | Provenance for a machine-produced recipe: `{ "name", "version", "params" }`. |
| `ops` | yes | The edits, applied in order. Non-empty. |

### `firmware` identities

Each entry is `{ "model", "version", "container_md5" }`. `container_md5` is the
MD5 (32 lowercase hex chars) of the **whole stock firmware file**. The engine will
only apply the recipe to a file whose MD5 matches one listed here — this is what
ties a recipe to an exact build and prevents it being applied to the wrong image.
The identity must match the table's `firmware` block exactly.

## Operations

Every op has an `"op"` field and an optional `"note"`. Addresses are lowercase hex
strings (`"0x1028"`); byte strings are even-length lowercase hex (`"7f"`,
`"68656c6c6f"`). Ops reference an address **space** or a named **region** declared
by the table.

### `replace_bytes`

Overwrite a fixed span, verifying the original first.

```json
{ "op": "replace_bytes", "space": "body", "addr": "0x1028", "expect": "7f", "new": "7e", "note": "flip the demo flag byte" }
```

- `expect` and `new` must be the **same non-empty length**.
- `expect` quotes at most 256 original bytes.
- If the bytes at `addr` are not exactly `expect`, the build fails — the recipe was
  written for a different image.

### `write_into_padding`

Write into a region the table declares as reusable (`padding` or `free-ram`),
without disturbing anything else.

```json
{ "op": "write_into_padding", "region": "ram", "at": "0x1100", "bytes": "68656c6c6f", "note": "stamp 'hello' into declared free RAM" }
```

- `region` names a region from the table; `at` must lie within it.
- The target must currently be unused (the engine checks the region is free/zero),
  so a write cannot silently clobber real content.

### `replace_chunk_region`

Replace a larger span identified by length and either an MD5 or a fill byte.

```json
{ "op": "replace_chunk_region", "space": "body", "addr": "0x1200", "len": 4096,
  "expect_md5": "…", "new": "…" }
```

- `len` is 1…1048576.
- Give **exactly one** expectation: `expect_md5` (32 hex) *or* `expect_fill` (a byte
  value 0…255, meaning "this span is currently all this byte").
- Give **exactly one** replacement: `new` (hex of length `len`) *or* `fill` (a byte).

### `set_pointer`

Rewrite a 32-bit pointer word, verifying its current value.

```json
{ "op": "set_pointer", "space": "body", "addr": "0x1300", "expect": "0x20005000", "value": "0x20006000" }
```

- `addr` must be 4-byte aligned; `space` is optional.
- `expect` and `value` are addresses that fit in a `u32`.

## Applying a recipe

The wizard loads a firmware file, identifies it against a table, lists the recipes
whose `firmware` matches, and applies the chosen ones. On the command/library side
this is `Catalogue::load(dir)` → `identify(stock)` → `for_profile(profile)` →
`Build::apply(recipe)` → `Build::seal()`; the demo exercises exactly this path in
`examples_load_from_disk_and_apply` (see `src/radios/demo.rs`).

Nothing is written to your firmware file: the engine works on a copy and produces a
new sealed image, re-computing whatever integrity seals the container uses.
