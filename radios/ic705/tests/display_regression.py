#!/usr/bin/env python3
"""IC-705 display-regression suite (parity dimension 3): boot the stock
E1.40 image via firmware_rx.py --boot-only (the same cold-boot path
firmware_boot.rs already exercises - this file adds no new boot sequence,
only a screenshot comparison on top of it) and assert the rendered
operating screen is pixel-identical to a committed-adjacent golden.

GOLDEN FRAMING (read before changing MAX-anything below): no real IC-705
LCD capture exists yet - unlike the IC-7300's private/board-lcd/*/
lcd-end.png (four board photos taken 2026-12-26), nobody has photographed
a real 705's screen for this repo. The single golden this suite compares
against, private/ic705/board-lcd/boot.png, is therefore an EMULATOR-origin
self-consistency anchor only: it proves the Unicorn boot's rendered screen
does not silently regress between runs (wrong VDC5 plane address/format,
a layer that stops compositing, a palette change), nothing more. It is NOT
yet validated against a physical IC-705 and must be re-captured and
re-checked by eye against real hardware once the owner's own 705 ground
truth lands (parity-705-7300-program.md: parked until ~2 Jan). Comparison
is exact pixel equality, not best-of-several like the 7300's board goldens,
because two runs of this fully deterministic Unicorn boot (fixed flash,
no wall clock - verified byte-identical boot.png across repeated runs
during this suite's own development) have no board-to-board variance of
the kind that comparison exists to tolerate.

No boot_main.py `driver` hook exists for the 705 (that is an ic7300/ic7610
convenience); reusing firmware_rx.py's own --boot-only path as a
subprocess, the same way firmware_boot.rs already does, keeps this file
purely additive (no radios/ic705/src/** edit) and avoids inventing a
second boot driver for one screenshot.

SKIPs (exit 0, nothing asserted) when:
  - the private flash is absent (same condition firmware_boot.rs and
    firmware_rx.py already skip/require on) - a bare checkout stays green;
  - the golden is absent: this run WRITES it from the current boot screen
    (first-run bootstrap) and skips, rather than failing a comparison that
    has nothing to compare against yet. Delete the golden to re-bootstrap
    it (e.g. after a deliberate, reviewed change to the boot screen).

Picture-judged (is_drawn, pixel_diff below), never landmark- or frame-
counter-judged - the house gate-check-the-picture rule: a boot that
reaches every landmark while the LCD plane itself was never painted is a
known false pass, so is_drawn guards independently of the golden compare.
"""
from __future__ import annotations

import argparse
import subprocess
import sys
import time
from pathlib import Path

from PIL import Image

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(Path(__file__).resolve().parent))
import firmware_rx  # noqa: E402  (reuse its --flash default-path resolution)

DEFAULT_GOLDEN = REPO / "private/ic705/board-lcd/boot.png"
DEFAULT_OUT = REPO / "private/out/ihv-705display"

# Same thresholds and rationale as radios/ic7300/tests/lcd_compare.py's
# is_drawn: a painted operating screen (frequency digits, S-meter, mode/
# filter labels) has dozens of distinct colours and a healthy fraction of
# pixels on a hard edge; a plane that was never composited has a handful
# of each. Re-stated here (rather than imported across radios/) because
# fb_dump's encoder, which that module's reader is built around, is not
# how this radio's firmware_lcd.py writes PNGs (PIL directly) - the
# threshold values are the shared contract, not the file format.
DRAWN_MIN_COLOURS = 8
DRAWN_MIN_EDGE_PCT = 0.5
DRAWN_EDGE_STEP = 48


def is_drawn(image: Image.Image) -> tuple[bool, int, float]:
    width, height = image.size
    pixels = image.load()
    colours = set()
    luma = [[0] * width for _ in range(height)]
    for y in range(height):
        for x in range(width):
            r, g, b = pixels[x, y]
            colours.add((r, g, b))
            luma[y][x] = (299 * r + 587 * g + 114 * b) // 1000
    edges = 0
    for y in range(height):
        for x in range(width):
            v = luma[y][x]
            if ((x + 1 < width and abs(v - luma[y][x + 1]) >= DRAWN_EDGE_STEP)
                    or (y + 1 < height and abs(v - luma[y + 1][x]) >= DRAWN_EDGE_STEP)):
                edges += 1
    edge_pct = 100.0 * edges / (width * height)
    return (len(colours) >= DRAWN_MIN_COLOURS and edge_pct >= DRAWN_MIN_EDGE_PCT), len(colours), edge_pct


def pixel_diff(a: Image.Image, b: Image.Image) -> int:
    assert a.size == b.size
    pa, pb = a.load(), b.load()
    width, height = a.size
    diff = 0
    for y in range(height):
        for x in range(width):
            if pa[x, y] != pb[x, y]:
                diff += 1
    return diff


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--flash", type=Path, default=firmware_rx.flash_path())
    p.add_argument("--model", type=Path, help="pre-built libfirmware_host.so (skip the cargo build)")
    p.add_argument("--golden", type=Path, default=DEFAULT_GOLDEN)
    p.add_argument("--out-dir", type=Path, default=DEFAULT_OUT)
    args = p.parse_args()

    if not args.flash.is_file():
        print(f"SKIP: IC-705 main flash absent: {args.flash}")
        return 0

    run_dir = args.out_dir / f"run-{time.time_ns()}-{__import__('os').getpid()}"
    cmd = [
        sys.executable, str(Path(__file__).resolve().parent / "firmware_rx.py"),
        "--flash", str(args.flash), "--boot-only",
        "--seconds", "40", "--wall-seconds", "1800",
        "--out", str(run_dir),
    ]
    if args.model is not None:
        cmd += ["--model", str(args.model)]
    status = subprocess.run(cmd).returncode
    if status != 0:
        print(f"FAIL: cold boot run exited {status}")
        return 1

    captured = Image.open(run_dir / "boot.png").convert("RGB")
    drawn, colours, edge_pct = is_drawn(captured)
    print(f"boot: {colours} colours, {edge_pct:.2f}% hard edges, drawn={drawn}")
    if not drawn:
        print(f"FAIL: boot screen looks blank ({colours} colours, {edge_pct:.2f}% edges) - "
              "the boot reached its target but the LCD plane was not actually painted")
        return 1

    if not args.golden.is_file():
        args.golden.parent.mkdir(parents=True, exist_ok=True)
        captured.save(args.golden)
        print(f"SKIP: no golden yet at {args.golden}; captured this boot as the new "
              "self-consistency golden (first-run bootstrap, not yet real-board-"
              "validated - see this file's module docstring). Re-run to verify.")
        return 0

    golden = Image.open(args.golden).convert("RGB")
    if golden.size != captured.size:
        print(f"FAIL: golden {args.golden} is {golden.size}, captured boot is {captured.size}")
        return 1

    diff = pixel_diff(captured, golden)
    print(f"boot vs golden {args.golden}: {diff} pixels differ")
    if diff != 0:
        mismatch = run_dir / "boot-mismatch.png"
        captured.save(mismatch)
        print(f"FAIL: boot screen does not match its self-consistency golden "
              f"({diff} differing pixels); this run's capture saved to {mismatch}")
        return 1

    print("PASS: boot screen is pixel-identical to its self-consistency golden "
          f"({args.golden})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
