# VDC5 display model: what hv composes, and what it does not

hv's model of the RZ/A1H's VDC5 channel 0 graphics planes, as of
`feature/ihv-vdclayers` (24 December 2026). The source is
`crates/rza1/src/vdc5.rs` (registers, latching, the layout a frame shows),
`vdc5_pixel.rs` (pixel formats and blend arithmetic) and `vdc5_clut.rs`
(palette RAM). Section and table numbers are from the RZ/A1H hardware
manual, **R01UH0403EJ0700 Rev.7.00**: chapter 35 (Image Synthesizer),
chapter 36 (Output Image Generator, GR_OIR), chapter 33 (the scaler, where
OIR's update register sits).

Labels, as the firmware notes use them: **C** = checked against the radio
or a stock firmware run; **M** = taken from the manual, executed by a unit
test, never compared with silicon; **I** = our interpretation where the
manual is silent or self-contradictory. Every **I** is in the radio-check
list at the end.

The IC-7610 has its own model (`vdc5_7610.rs`, feature `ic7610-display`)
and is unaffected by any of this.

## What it is for

The stock IC-9700 E1.50 firmware draws everything into one RGB565 plane
(GR2) and flips between two buffers. A companion firmware project tiled four
planes. Neither needs much of the compositor, so the model before this
branch latched a plane's registers wholesale on any UPDATE, ignored the
area size, and knew five pixel formats. A later revision puts a
CLUT8 waterfall on a plane under GR2, scrolls it by frame number at each
vsync, and keys or blends GR2 over it. That is the behaviour this branch
models, and the rest of chapter 35 came along because it reads the same
registers.

## Planes and order

**M:** Five planes, bottom to top: GR0, GR1, GR2, GR3, GR_OIR. Their
register blocks are at VDC5 offsets `0x200` (GR0), `0x900` (GR1, which
sits after the scaler's registers), `0x300` (GR2), `0x380` (GR3) and
`0xb80` (OIR), from the channel's base at `0xFCFF7400`.

**M:** Each plane's DISP_SEL (GRn_AB1[1:0], Table 35.18) chooses what it
contributes: 0 the background colour (GRn_BASE), 1 the plane below
unchanged, 2 the plane's own pixels opaque, 3 the plane blended over the
one below. **I:** GR0 has nothing below it, so the model shows black for
its DISP_SEL 1.

**M:** A plane is shown only after its display registers have been latched
once (its first P_VEN at a vsync). A plane programmed but never latched is
treated as off. The old model's rule ("its last-latched UPDATE word was
non-zero") was a stand-in for this.

**M (§36):** GR_OIR is composed over GR3 only while OIR_RES_EN (GR_OIR
FRC3 at `0xa8c`, bit 16) is on, applied at once by a write of
OIR_SCL0_UPDATE (`0xa80`) bit 8. Otherwise it is bypassed: GR3's output is the screen.

**C:** While OIR is bypassed, its GR_OIR_UPDATE request bits are never
cleared by a vsync. This was observed on the IC-9700, and the model
does the same.

## Latching: which request takes which register

**M (§35.2, the note under each register):** GRn_UPDATE carries three
request bits, and each register waits for a particular one:

| Request | Bit | Registers |
| --- | --- | --- |
| IBUS_VEN | 0 | FLM_RD, FLM1, FLM3, FLM4, FLM5 |
| IBUS_VEN **and** P_VEN | 0 + 4 | FLM2 (frame base); FLM6 FORMAT and HW |
| P_VEN | 4 | AB1 to AB11, BASE, CLUT, FLM6 STA_POS |
| UPDATE | 8 | RDSWA (FLM6 byte swap), applied at once, not at the vsync |

- Requests are R/WC1. A write sets the bits it names, and a later write of
  0 does not take back an earlier request. All of them read 1 until the
  next vsync latches them and clears them. The old model replaced the word
  on every write, so two separate writes lost the first request.
- **C:** Stock E1.50 flips GR2 by writing FLM2, then UPDATE = `0x011`
  (IBUS_VEN | P_VEN). The branch's `vdc5-update:` log line shows that is
  the first and only combination stock sends GR2 after start-up, so the
  manual's "FLM2 needs both" rule does not freeze stock's screen. Stock's
  start-up also sends `0x111` and `0x100`.
- **I:** The homebrew SDK (`icom-emu` `gfx.c`) flips with `0x01`
  (IBUS_VEN) alone. Under this model that latches FLM2 only when P_VEN is
  sent as well, so a flip of that kind would not show. Nothing in hv's
  tests runs that SDK today. If it is real silicon behaviour, the SDK
  should send `0x11`; if silicon takes FLM2 on IBUS_VEN alone, the model
  should follow it. Radio check 1.

## Frame addressing

**M (§35.2.4 to .9, Table 35.12):** What a plane reads:

- **Line offset and size:** FLM3 LN_OFF[31:16] is the bytes from one line
  to the next. FLM5 FLM_LNUM[26:16] + 1 is the lines in a frame. FLM6
  HW[26:16] + 1 is the pixels in a line.
- **Frame number:** with FLM_SEL (FLM1[9:8]) = 1, the plane reads frame
  FLM_NUM (FLM3[9:0]) at GR_BASE + FLM_NUM × FLM_OFF (FLM4[22:0]). A scroll
  writes a new FLM_NUM before each vsync, and only IBUS_VEN is needed.
  With FLM_SEL = 0 it reads at GR_BASE (FLM2).
- **I: Frame loop:** FLM_LOOP (FLM5[10:0]) below FLM_LNUM makes reading go
  back to line 0 after line FLM_LOOP. The model returns to the start of the
  current frame (GR_BASE + FLM_NUM × FLM_OFF), not to GR_BASE. The manual's
  figure draws one frame only. Radio check 2.
- **Line direction:** LN_OFF_DIR (FLM1[16]) = 1 reads lines from the
  frame's start downwards in memory: line n is at start − n × LN_OFF.
- **Skipped pixels:** STA_POS (FLM6[5:0]) skips that many pixels at a
  line's start. It is the part of a horizontal offset finer than the 8-byte
  bus read; the rest moves GR_BASE.
- **Byte swap:** RDSWA (FLM6[12:10]) swaps the 8-byte bus word. Display
  byte i is memory byte `i ^ (7 ^ RDSWA)`, unchanged from before.
- **Area:** a plane's picture is its read size clipped to its area: AB2
  GRC_VS[26:16] and VW[10:0], AB3 GRC_HS[26:16] and HW[10:0], in panel
  coordinates (Table 35.18). An area of size 0 shows nothing. **I:** an
  area bigger than the read size shows the read size and nothing more,
  since the manual does not say what is read past the frame. Radio check 9.
- **M: Reset values (§35.2):** registers read their reset values. FLM_LOOP
  resets to 1023, which is why a plane that never writes FLM5's low half
  does not loop. AB7's ARC_DEF resets to 255. GR0, GR1 and OIR reset to
  FLM3 `0x08000001`, FLM4 `0x80000`, FLM6 `0x80000000` and BASE `0x8080`.
  GR2 and GR3 reset to 0. OIR's FRC3 resets to 1.

## Pixel formats

**M (§35.2.9, §35.1.2):** FLM6 FORMAT[31:28] selects the format:

| FORMAT | Format | Alpha |
| --- | --- | --- |
| 0 | RGB565 | none |
| 1 | RGB888 (4 bytes, top byte unused) | none |
| 2 | ARGB1555 | A bit 0 takes AB10's alpha, 1 takes AB11's |
| 3 | ARGB4444 | the nibble × 17 |
| 4 | ARGB8888 | the byte |
| 5 | CLUT8 | from the palette entry |
| 6 | CLUT4 (high nibble is the left pixel) | from the palette entry |
| 7 | CLUT1 (MSB is the left pixel) | colour and alpha are AB10 (0) and AB11 (1) |
| 10 | RGBA5551 | as ARGB1555, alpha bit at the bottom |
| 11 | RGBA8888 | the bottom byte |

The YCbCr formats (8, 9) are not decoded: they show black.

- **M: Bit extension (§35.1.2 (14)):** 5-bit channels are widened as
  `(v × 263 + 16) / 32`, and 6-bit as `(v × 259 + 32) / 64`. That is the
  manual's ×(255/31) and ×(255/63) rounded to the nearest value. It is not
  bit replication: for 7 of the 32 five-bit codes it is one higher or
  lower. RGB565 still round-trips, so an RGB565 screenshot of an opaque
  plane is bit-identical either way. gfx3d's LCD texel (`lcd_rgb565`, used
  for the LCD texture on both Pis) follows the same rule, so HDMI shows one
  plane and several planes in the same shade. The 3D radio model's own
  textures keep bit repetition: they are not VDC5's.
- **Palettes:** CLUT tables are A:R:G:B words, double-banked. GRn_CLUT
  CLT_SEL (bit 16) chooses the bank shown, latched by P_VEN, and the CPU
  writes the other bank. GR0..3's tables are at `0xFCFF6000 + n × 0x400`.
  GR_OIR's is at `0xFCFF7000` (§36.2), and SYSCNT_CLUT bit 14 reports its
  bank. **I:** that SYSCNT_CLUT bit was read in the manual, not on the
  radio. Radio check 7.

## Blending

**M (Table 35.18, §35.1.9 to .12):** A blending plane (DISP_SEL 3)
decides each pixel's alpha in this order:

1. **Rectangle alpha** (ARC_ON, AB1 bit 12), inside its rectangle (AB4
   vertical and AB5 horizontal start and size): the fade's current alpha,
   multiplied by the pixel's own alpha when ARC_MUL (AB1 bit 15) is set.
2. **Chroma key** (AB7 CK_ON bit 0), when ARC is off: a pixel equal to the
   key (AB8) is replaced by AB9's colour and alpha. Direct formats compare
   R, G and B after bit extension. CLUT formats compare the palette index
   (AB8's top byte), so two indexes with the same colour are told
   apart.
3. Otherwise the pixel's own alpha (per-pixel alpha), or 255 for formats
   without one.

- **M: GR0 and GR_OIR** have no rectangle alpha and no per-pixel alpha
  (their register lists have no ARC fields). Their chroma-key replacement's
  alpha is forced to 255.
- **M: Arithmetic (§35.1.14):** out = ⌈(c × a + l × (255 − a)) / 256⌉ per
  channel, where c is this plane, l the one below and a this pixel's
  alpha. a = 255 gives c exactly, and a = 0 gives l exactly. The old model
  divided by 255 and rounded to nearest, which differs by one in some
  pixels.
- **I: Premultiplied alpha** (ACALC_MD, AB1 bit 14; with ARC on, only
  together with ARC_MUL, as the manual forbids the other combination):
  modelled as c + ⌈l × (255 − a)
  / 256⌉, clamped to 255. The manual prints the /256 under both terms,
  which would darken every opaque premultiplied pixel. Radio check 3.
- **M: Fade (§35.1.10, AB6/AB7):** at each P_VEN latch the rectangle alpha
  is loaded from ARC_DEF (AB7[23:16]). Then every ARC_RATE + 1 vsyncs it
  steps by ARC_COEF (AB6[23:16]), down when AB6 bit 24 is set, and
  stops at 0 or 255. ARC_RATE is AB6[7:0].
  GRn_MON ARC_ST reads 1 while a fade is running. **I:** that DEF reloads
  at *every* P_VEN, and that ARC_ST means "not yet at 0 or 255". Radio
  check 4.
- **I: Outside the rectangle,** a plane with ARC on blends by its own
  per-pixel alpha (or opaque), as if ARC were off. The manual's table does
  not say. Radio check 5.

## Tracing

`Vdc5::trace()` is a ring of the last 512 events: every register write
(frame number, offset, size, value) and every latch (frame, plane, which
requests). It leaves out the vsync ISR's SYSCNT_INT1..6 acks
(`0x680..0x698`), which would fill the ring in a few frames. `traced()` is
the total count, so a reader can tell what it has missed. Unit tests
assert on it directly.

In hv's serial log (`read log` on the control port), `vdc5:` lines
describe each plane whenever the layout changes. A flip, scroll or fade
step does not count as a change, since it moves only addresses or alpha.
A `vdc5-update:` line appears the first time a plane is sent each
combination of request bits.

## How the screen is produced

`Scanout::compose_row` composes one panel row from guest memory. hv's
LCD_READBACK (`read lcd`, screenshots, the 2D panel's copy) is composed a
slice of rows per tick, so a frame flipped mid-pass can show two buffers.
Silicon tears differently, at its own raster position. On the Pi's HDMI
path, gfx3d's GPU compositor draws the planes itself when every plane is
"plain" (`Layer::plain`: no loop, no downward lines, no skip, no key, not
premultiplied, not OIR). Otherwise it shows LCD_READBACK as one layer,
which may be one compose pass behind.

## Not modelled

- VDC5 channel 1, the input controller, the scaler's scaling (only
  OIR_SCL0_UPDATE's UPDATE bit), the image quality improver, the output
  controller's gamma, dither and colour calibration, and the VIN
  synthesizer (GR_VIN). Their registers are kept but have no effect.
- Interlaced output and field-based reads.
- Bus bandwidth: underflow (GRn_MON, SYSCNT_INT underflow flags) never
  happens.
- Raster timing within a frame. Latches happen at the vsync tick hv
  generates, and composition reads memory when hv composes, not when the
  beam would.
- RGB888's top byte (taken as unused), and the YCbCr formats (8, 9).

## Verification on this branch

- **Unit tests** (`cargo test -p rza1`, 279 passing; 247 with
  `ic7610-display`) compose known buffers to exact 8-bit pixels. They
  cover: each register's latch class; RDSWA taking effect at once; a
  64-line ring scrolled through its wrap by FLM_NUM; a frame loop; downward
  lines and STA_POS; a CLUT8 waterfall under a chroma-keyed GR2, including
  a palette bank switch that waits for P_VEN; per-pixel and premultiplied
  alpha; GR0 having no alpha; CLUT4 and CLUT1 with a CLUT-index key; the
  fade; OIR bypass and enable; the trace; and the reset values. One test
  uses stock E1.50's GR2 registers as read off the radio, and checks they
  still compose to GR2 read in place. gfx3d: 44 passing, 35 with
  `ic7610-display`.
- **C: Stock E1.50 under QEMU** (`fw_try ic9700 9700E150.dat --host qemu`,
  shots at 25, 30, 34 and 38 s, MENU and back): every branch frame is pixel
  for pixel a frame of the main-branch baseline, apart from the
  wall-clock digits. The two runs disagree on which shot first misses
  stock's "RF Power" pop-up. Two runs of the branch build disagree on that
  too, so it is QEMU timing, not the model.
- **C: OHS emulator gate** (integ/o9-1224 `7dfa2fd8`, built with
  `--uncompressed` because the compressed image fails the gate's APP check
  until job 575 lands). With hv from this branch: boot, front, stability,
  console, safety and corrupt-image pass. Two checks fail: `picture` (the
  first screen is the first-run wizard, not the RX screen the anchors
  expect) and `exit-held` (stock's start-up "RF Power" pop-up, 17 colours,
  is below the gate's 32-colour floor at 5 s). The same gate with hv at
  this branch's base (`572697be`) gives the same verdicts, with identical
  error figures. Every gate picture is pixel-identical between the two
  runs, apart from the clock. Both failures belong to the gate and the
  OHS tree, not to the display model.

- **C: Pixel-exact regressions against base `572697be`:**
  - `ic9700_graphics_qemu_test.py` (E1.50 MENU against the private pack)
    passes on both. Its idle and MENU frames are byte-identical between
    the two.
  - fwmod's IC-7300 caption flow gives `reverted_identical` and
    `outside_suffix_identical` true on both. Its stock, modified and
    reverted RGB565 dumps (instruction clock) are byte-identical between
    the two.
  - The Pi Zero golden (bcm2710-gfx) changed only its `lcd` hash, from the
    LCD widening.
  - `make test` and the desktop crates fail the same tests at base and on
    the branch. `perf2_qemu_test.py` and `snapshot_qemu_test.py` stop
    before any frame or save at base too.

## Radio checks still needed

None of these needs a key-up or a setting change. Each is a display-only
test a firmware build can make and photograph.

1. Does FLM2 latch on IBUS_VEN alone, or only with P_VEN (the SDK's `0x01`
   flip against stock's `0x011`)?
2. Does FLM_LOOP return to the current frame's start or to GR_BASE when
   FLM_SEL = 1?
3. The premultiplied blend formula, against a known pair of pixels.
4. Does ARC_DEF reload at every P_VEN or only when ARC_ON is set, and what
   does ARC_ST read at the ends of a fade?
5. With ARC on, how is a pixel outside the rectangle blended?
6. Is UPDATE (bit 8) applied to RDSWA immediately, or at the next vsync?
7. GR_OIR: its CLUT bank bit in SYSCNT_CLUT, what it shows over when
   bypassed and then enabled, and whether DISP_SEL matters while it is
   bypassed.
8. GR0 with an ARGB format: is its per-pixel alpha really ignored?
9. An area (AB2/AB3) larger than the frame read: what fills the rest?
10. Bit extension: does a 5-bit code 3 come out as 25 (the manual's
    rounding) or 24 (bit replication)? A screenshot through the LCD
    cannot show it, so this needs a readback path, if VDC5 has one.
