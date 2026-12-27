# Table format

A **table** (an `fwmod_table`, also called a profile) describes one firmware build
to the engine: what it is, which parts of it may be rewritten, and which
customisations are possible. Where a [recipe](RECIPE-FORMAT.md) is the edit, the
table is the map the edit is checked against.

Tables are **bring-your-own**. This project ships no Icom tables; every address and
every piece of evidence in a real table is something you established from your own
firmware. The only table included is the synthetic
[`data/examples/radios/demo.json`](../data/examples/radios/demo.json) for the
`DEMO-RX`, used throughout as the worked example.

## Top level

```json
{
  "fwmod_table": 1,
  "firmware": { "model": "DEMO-RX", "version": "1.0", "container_md5": "9150147c1d3c3404fb8db6f665d3c15b" },
  "codec": "demo-v1",
  "facts": {},
  "regions": [ … ],
  "assets": { … },
  "features": { … },
  "unavailable": { … }
}
```

| field | meaning |
| --- | --- |
| `fwmod_table` | Schema version. Must be `1`. |
| `firmware` | Identity: `{ "model", "version", "container_md5" }`. `container_md5` is the MD5 of the whole stock file; `model` must match the codec's model. |
| `codec` | The registered container codec that reads this build (e.g. `demo-v1`). The codec must be built in. |
| `facts` | Free-form object of codec-specific parameters the table author supplies. May be empty. |
| `regions` | Spans that may be reused (see below). |
| `assets` | Where each of the six asset classes lives (see below). All six must be declared. |
| `features` | Customisations that are **proved possible** for this build. |
| `unavailable` | For every standard feature not in `features`, a reason string. |

The codec is looked up by name and must be registered; the table's `model` must
equal the codec's model, and the engine cross-checks `container_md5` and the
decoded version against the actual file when a build starts.

## `regions`

Each region is a named span in an address space that the engine may write into.

```json
{ "id": "ram", "space": "body", "kind": "free-ram", "start": "0x1100", "end": "0x1120", "evidence": "synthetic demo" }
```

- `id` is unique within the table and is what recipes reference.
- `kind` is `"padding"` (unused space inside content) or `"free-ram"` (spare RAM).
- `start` < `end`, both lowercase hex.
- `evidence` records how you know the span is free — this is for the humans reading
  the table, but it is required.

## `assets`

The six asset classes are `boot_logo`, `menu_tiles`, `fonts`, `label_text`,
`coverage_tables`, and `code`. Every class must appear. Each is a placement (or an
array of placements):

```json
"boot_logo": { "placement": "factory", "location": "n/a (synthetic demo)", "evidence": "synthetic demo" }
```

- `placement` is `"container"` (the asset is inside this firmware file) or
  `"factory"` (it lives elsewhere, e.g. in a separate flash region not in this
  file).
- `location` and `evidence` are required strings.
- A `"container"` placement additionally names a `domain` (and optionally a
  `space`) within the decoded image; a `"factory"` placement must **not** name a
  domain or space.

The demo declares all six as `factory`, because the synthetic body carries none of
them — which is exactly why every feature below is unavailable.

## `features` and `unavailable`

There are seven standard features: `region`, `gc-tx`, `logo`, `labels`, `loader`,
`menu-tiles`, `fonts`. For each one the table must say either *how* it is done (an
entry in `features`) or *why it cannot be* (a reason in `unavailable`). A name may
not appear in both.

A `features` entry proves the customisation:

```json
"logo": {
  "strategy": "replace-in-place",
  "evidence": "…how you established this…",
  "asset_classes": ["boot_logo"],
  "regions": ["ram"],
  "checks": [ { "space": "body", "addr": "0x1000", "length": 16, "md5": "…" } ]
}
```

- `strategy` and `evidence` are required non-empty strings.
- `asset_classes` lists which of the six classes the feature depends on; each must
  be a real class.
- `regions` (optional) lists region ids the feature needs; each must be declared.
- `checks` (optional) are evidence probes: the MD5 of `length` bytes at `addr` in
  `space`. When a build starts, the engine reads those bytes from the decoded stock
  and requires the MD5 to match — a table whose evidence disagrees with the file is
  rejected.
- `gc-tx` (general-coverage transmit) is special: if present it **must** be
  `"restricted": true` with `"default": "off"`.

Everything the demo lists is `unavailable`, each with a short reason, because the
synthetic radio has none of these assets:

```json
"unavailable": {
  "region": "the demo radio has no coverage table",
  "gc-tx": "the demo radio cannot transmit",
  "logo": "the demo radio has no boot logo asset",
  …
}
```

## Where tables live

The wizard reads tables and recipes from a directory via `Catalogue::load(dir)`,
which scans `dir/radios/*.json` for tables and `dir/recipes/**/*.json` for recipes.
Point it at your own directory of tables for the radios you have firmware for. No
tables are compiled into the build; the demo under `data/examples/` is the only one
in the tree, and it is synthetic.
