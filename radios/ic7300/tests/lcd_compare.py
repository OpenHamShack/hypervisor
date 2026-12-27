#!/usr/bin/env python3
"""Compare rendered IC-7300 panel PNGs - pure pixel content, never source
text (house rule: a test must execute behaviour). No Pillow, no numpy: the
PNGs here are always written by tools/fb_dump.py's own encoder (8-bit
truecolour, one IDAT, filter type 0 on every row - board captures go
through the identical encoder in tools/fb_serial.py), so a minimal decoder
for exactly that shape is enough and keeps this dependency-free like
fb_dump.py itself.

Two comparisons, because the two golden sources differ in kind:

- hv-on-Pi captures (private/board-lcd/*/lcd-end.png) are a SECOND
  emulation path, NOT real Icom silicon: the same firmware run under
  icom-hv on the test host's board 1 (a Pi Zero 2 W), its VDC5 LCD-plane scanout
  dumped by hv (hv/src/main.rs dump_lcd) and decoded by tools/fb_serial.py
  through fb_dump.py's encoder - the identical path a QEMU frame takes, no
  camera. 2026-12-26's four Pi runs
  agree everywhere except a small box (x 385-420, y 0-20 by inspection -
  DEFAULT_IGNORE) that is probably a clock or animated status icon. Exact
  equality would make the test flaky on exactly that box; `best_match`
  takes the best of several goldens and reports a pixel-diff count outside
  the ignored box, not a hash, so the failure message says how different.

- Emulator-origin goldens (committed PNGs this suite renders itself, for
  pages with no board capture) are reproduced by the same deterministic
  Unicorn boot every time: no real hardware, no clock, nothing to ignore.
  `exact_match` is a plain equality check for those.

`is_drawn` guards both: the gate-check-the-picture rule (a blank panel
whose frame counters still advance is a known false pass) means a content
check belongs beside the comparison, not only upstream of it.
"""
from __future__ import annotations

import struct
import zlib
from pathlib import Path


def read_png(path: Path) -> tuple[int, int, list[bytes]]:
    """(width, height, rows), each row `width*3` bytes of RGB. Only the
    shape tools/fb_dump.write_png produces (8-bit truecolour, no
    interlacing, filter 0 on every scanline, one IDAT after decompression)
    - anything else raises, rather than silently misreading pixels."""
    data = path.read_bytes()
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise ValueError(f"{path}: not a PNG")
    pos = 8
    idat = bytearray()
    width = height = None
    while pos < len(data):
        length, = struct.unpack(">I", data[pos:pos + 4])
        kind = data[pos + 4:pos + 8]
        chunk = data[pos + 8:pos + 8 + length]
        if kind == b"IHDR":
            width, height, depth, colour, *_ = struct.unpack(">IIBBBBB", chunk)
            if depth != 8 or colour != 2:
                raise ValueError(f"{path}: expected 8-bit truecolour, got depth={depth} colour={colour}")
        elif kind == b"IDAT":
            idat += chunk
        pos += 8 + length + 4
    if width is None:
        raise ValueError(f"{path}: no IHDR")
    raw = zlib.decompress(bytes(idat))
    stride = width * 3
    rows = []
    for y in range(height):
        start = y * (stride + 1)
        filt = raw[start]
        if filt != 0:
            raise ValueError(f"{path}: row {y} uses filter {filt}, only 0 is supported")
        rows.append(bytes(raw[start + 1:start + 1 + stride]))
    return width, height, rows


def pixel_diff(a: list[bytes], b: list[bytes], width: int,
                ignore: tuple[tuple[int, int, int, int], ...] = ()) -> int:
    """Count of differing pixels, skipping any inside an `ignore` (x, y, w,
    h) rectangle. `a` and `b` must be the same shape (the caller's job)."""
    count = 0
    for y, (ra, rb) in enumerate(zip(a, b)):
        masked = set()
        for ix, iy, iw, ih in ignore:
            if iy <= y < iy + ih:
                masked.update(range(ix, ix + iw))
        for x in range(width):
            if x in masked:
                continue
            if ra[3 * x:3 * x + 3] != rb[3 * x:3 * x + 3]:
                count += 1
    return count


def exact_match(a: list[bytes], b: list[bytes]) -> bool:
    return a == b


# A drawn UI panel (frequency digits, mode/filter labels, meters) has
# dozens of distinct colours and a healthy fraction of pixels on a hard
# edge; a never-painted or flat-background plane has a handful of each.
# Same idea and thresholds as tools/fw_assert.py's drawn_stats (the
# OHS/hv gate), re-derived here because that one reads a raw RGB565 plane
# by stride and this reads fb_dump's decoded 3-byte RGB rows - ports badly,
# re-states cleanly.
DRAWN_MIN_COLOURS = 8
DRAWN_MIN_EDGE_PCT = 0.5
DRAWN_EDGE_STEP = 48


def is_drawn(rows: list[bytes], width: int,
             min_colours: int = DRAWN_MIN_COLOURS, min_edge_pct: float = DRAWN_MIN_EDGE_PCT) -> tuple[bool, int, float]:
    """(drawn?, distinct colours, percent of pixels on a hard edge). Catches
    the known false pass this suite exists to close: a boot that reaches
    every landmark and advances every frame counter while the LCD plane
    itself never got painted (wrong address, wrong format, a layer that
    never composited)."""
    colours = set()
    luma = []
    for row in rows:
        px = [row[i:i + 3] for i in range(0, len(row), 3)]
        colours.update(px)
        luma.append([(299 * p[0] + 587 * p[1] + 114 * p[2]) // 1000 for p in px])
    height = len(rows)
    edges = 0
    for y in range(height):
        for x in range(width):
            v = luma[y][x]
            if ((x + 1 < width and abs(v - luma[y][x + 1]) >= DRAWN_EDGE_STEP)
                    or (y + 1 < height and abs(v - luma[y + 1][x]) >= DRAWN_EDGE_STEP)):
                edges += 1
    edge_pct = 100.0 * edges / (width * height)
    return (len(colours) >= min_colours and edge_pct >= min_edge_pct), len(colours), edge_pct


# The IC-7300's operating panel against private/board-lcd/*/lcd-end.png:
# of 2026-12-26's four board captures, every pixel outside this box is
# identical across all four AND identical to the host-emulated render
# (see radios/ic7300/tests/display_regression.py's history for how this
# was measured) - frequency, mode, filter, meters, everything a VFO/EEPROM
# difference would move. Only this ~65x20 box varies run-to-run across the Pi captures, most
# likely a clock or an animated status icon; MAX_OPERATING_DIFF leaves it
# a little room rather than demanding literally 0, since it is hv-on-Pi
# content this suite has only four samples of.
OPERATING_PANEL_IGNORE = ((360, 0, 65, 20),)
MAX_OPERATING_DIFF = 24


def best_match(rows: list[bytes], width: int, height: int, goldens: list[Path],
                ignore: tuple[tuple[int, int, int, int], ...] = ()) -> tuple[Path, int, int]:
    """(closest golden, its diff count outside `ignore`, total comparable
    pixels) over every path in `goldens`; a golden of the wrong size is
    skipped, not fatal (the caller decides what "no goldens at all" means).
    """
    if not goldens:
        raise ValueError("no goldens to compare against")
    best = None
    for path in goldens:
        gw, gh, grows = read_png(path)
        if (gw, gh) != (width, height):
            continue
        diff = pixel_diff(rows, grows, width, ignore)
        if best is None or diff < best[1]:
            best = (path, diff)
    if best is None:
        raise ValueError(f"no golden of size {width}x{height} among {goldens}")
    ignored_pixels = sum(w * h for _, _, w, h in ignore)
    return best[0], best[1], width * height - ignored_pixels
