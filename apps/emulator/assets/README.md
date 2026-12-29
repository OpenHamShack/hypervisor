# Unbranded 3D radio panels

`<radio>-plain.ihvm` is a clickable 3D front panel for the IC-705, IC-7300, IC-9700 or IC-7610,
in this project's `IHVMDL01` model format (read by `crates/radio3d`), with no Icom trademark on it
anywhere: no ICOM wordmark, no model-name badge, no "...TRANSCEIVER" tagline plate. Every
functional key and knob legend a user needs to operate the panel (MENU, MULTI, AF/RF-SQL, the
band and mode keys, D-STAR as a mode name, ...) is kept, lettered in DejaVu Sans Condensed
(`LICENSES/dejavu-fonts-bitstream-vera.txt`; only the baked bitmap ships, not the font). A
single small nameplate, e.g. "OHS IC-7300", replaces the brand plate.

This is what the public MIT emulator ships. A user's own model file, if they have one, loads
instead when present (`src/panel/source.rs`) - this directory is the fallback, not the only
option.

## Provenance

- **Measurements**: the panel geometry, key and knob positions, and the sizes come from
  measured layout tables kept outside this repository, themselves measured off the maker's
  public catalogue photos and service-manual drawings. No photo or scan ships in this file: the
  bake is procedural geometry and plain materials, read once at build time and then baked away
  into a small texture.
- **What was removed, and how it was found**: the layout generator drops the handful of `text`
  entries that spell the Icom wordmark, a model-name badge, or a transceiver tagline (checked by
  hand against each layout's `text` and `badges` arrays on 29 Dec 2026 - neither carries a
  separate image or decal, so removing the few named `text` strings is the whole job). Nothing
  else - no key, no knob, no `ctl_<ID>` name, no position - changed, so each model's control
  table is the one `radios/<radio>/src/model.rs` carries.
- **Textures**: every material here is a plain colour (optionally with procedural grain/AO from
  the bake); no baked image is a photograph or a decal of Icom artwork, because none ever was -
  the bake script never loads an external image for the front panel.
- **Licence**: MIT, like the rest of this repository (`LICENSES/`).

The tooling that rebuilds these files (a Blender 4.5 bake from the layouts above) is not part of
this public tree; the files are the source of record here.

## Sizes (29 Dec 2026)

| Radio | File | Textures | Triangles |
| --- | ---: | ---: | ---: |
| IC-7300 | 4.9 MB | 2.5 MB (117) | 91,085 |
| IC-705 | 5.8 MB | 3.9 MB (114) | 69,050 |
| IC-7610 | 8.3 MB | 4.1 MB (194) | 153,923 |
| IC-9700 | 5.5 MB | 2.8 MB (134) | 98,873 |

The app compiles the four in deflated (`apps/emulator/build.rs`): 24.5 MB of files, about
5.6 MB in the binary.
