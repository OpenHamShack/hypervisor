#!/usr/bin/env python3
"""Refuse a published emulator binary that has a radio body inside other than the unbranded ones.

    tools/emu_bodies_check.py BINARY PLAIN.ihvm...

tools/appimage/build.sh runs this on every binary before it packages it. The only radio
bodies a public build may carry are apps/emulator/assets/<radio>-plain.ihvm. A branded model
is personal use only and never in this repository, and a radio crate's `model3d` feature
would compile one in with no other sign.

A body can be inside in two forms, and both are checked:

- raw, as include_bytes! leaves a model: its header starts with the magic, version 1 and the
  128-byte header length (the loader's bare magic string does not match that);
- deflated, as apps/emulator/build.rs packs the bundled bodies: `IHVMZ001`, the model's
  length (u32 LE), then a zlib stream. That is inflated and judged like a raw one. The loader
  checks that magic too, so the bare eight bytes also turn up in the binary as a string and as
  an instruction's immediate; a frame is the magic followed, after the length, by a zlib
  header (deflate, and the header's own mod-31 check), which neither of those has.

Every body found must be, byte for byte, the start of an unbranded one. Exit 0 and print how
many were seen, or exit 1 naming the offset of the first that is not.
"""
from __future__ import annotations

import struct
import sys
import zlib

RAW = b"IHVMDL01\x01\0\0\0\x80\0\0\0"
PACKED = b"IHVMZ001"
# Enough of a model to tell the bodies apart: the header, its checksums and the first
# textures. Every model is larger than this.
PREFIX = 65536


def bodies(data: bytes):
    """(offset, form, the body's first bytes) for every body in `data`."""
    at = 0
    while (at := data.find(RAW, at)) >= 0:
        yield at, "raw", data[at:at + PREFIX]
        at += 1
    at = 0
    while (at := data.find(PACKED, at)) >= 0:
        cmf, flg = data[at + 12:at + 14].ljust(2, b"\0")
        if cmf & 0x0F != 8 or (cmf << 8 | flg) % 31:
            at += 1
            continue
        (n,) = struct.unpack_from("<I", data, at + 8)
        try:
            body = zlib.decompressobj().decompress(data[at + 12:at + 12 + 2 * n + 1024], PREFIX)
        except zlib.error:
            # A frame that does not inflate is a body we cannot vouch for, not one to skip.
            body = b""
        yield at, "deflated", body
        at += 1


def check(data: bytes, plain: list[bytes]) -> tuple[int, str | None]:
    """How many bodies `data` holds, and the reason to refuse it, if any."""
    seen = 0
    for at, form, body in bodies(data):
        seen += 1
        if not body.startswith(RAW) or not any(p[:PREFIX] == body[:PREFIX] for p in plain):
            return seen, f"a {form} model at {at:#x} that is not an unbranded one"
    return seen, None


def main() -> int:
    if len(sys.argv) < 3:
        print(__doc__.strip().splitlines()[2].strip(), file=sys.stderr)
        return 2
    data = open(sys.argv[1], "rb").read()
    plain = [open(p, "rb").read(PREFIX) for p in sys.argv[2:]]
    seen, why = check(data, plain)
    if why:
        print(f"emu_bodies_check: {sys.argv[1]} has {why}; refusing to package", file=sys.stderr)
        return 1
    print(f"{sys.argv[1]}: {seen} radio bodies inside, all unbranded")
    return 0


if __name__ == "__main__":
    sys.exit(main())
