# Engineering notes — ESP32-4848S040 display driver

How the display and touch drivers work, and why. The complete reading of the maker's
schematic lives in the board library's
[schematic-description.md](https://github.com/chipguyhere/ESP32-S3-4848S040_board/blob/main/schematic-description.md);
board-level analysis (the panel's bit-banged SPI and its sharing with the card, the
relays, the touch address, power) is in its
[README-engineering.md](https://github.com/chipguyhere/ESP32-S3-4848S040_board/blob/main/README-engineering.md).
This file keeps the display's reasoning.

## Lineage

The driver, the LVGL glue (`lv_setup_ESP32S3_4848S040.hpp`), the rotate renderer, the
dirty rectangles, the GT911 driver and all six examples are
**chipguy_ESP32-S3-YC-SM43P_display** (2026-11-18), another 480×480 ST7701S panel,
copied and renamed on 2026-11-20. That library is itself
**chipguy_Waveshare-ESP32-S3-Touch-LCD-7-7B_display** (2026-11-03), the reference for
the family's ESP32-S3 RGB drivers. Everything it does is kept: the GDMA bounce fill
with range write-backs, the row cache, fill-ahead, pacing, triple buffering, the frame
tick, the async copy on core 1, LVGL's heap in PSRAM, half resolution with the PIE
upscale, the raster band, RGB332 mode, sprites, hardware scroll, the flash-write
overlay, and the GT911 bad-read fix. The
[shared design](#the-design-shared-with-the-7-7b) section below is copied from the
7-7B's notes, so this file stands on its own; its figures are that board's (1024×600,
30 MHz).

It replaces **chipguy_4848S040_display** (2024–2025), this board's first chipguy
library: a driver of an older line (two framebuffers, sprites in the bounce fill, the
desync workaround) that also held the relays. That library is left as it was; its
relay code moved to the board library, its pin map and its ST7701S table came here.

What changed from the YC-SM43P:

- **Pins.** The RGB bus, PCLK 21, DE 18, VSYNC 17, HSYNC 16, B 4 5 6 7 15, G 8 20 3 46
  9 10, R 11 12 13 14 0, from the vendor demo and schematic (identical to the first
  library's). Backlight on **GPIO38**.
- **Timing.** The vendor demo's porches: HSYNC 8 / HBP 50 / HFP 10, VSYNC 8 / VBP 20 /
  VFP 10, so htotal 548, vtotal 518, 283 864 pixel clocks a frame; `pclk_active_neg =
  0`. Each is an `#ifndef` macro (`S040_HSYNC_PULSE` …, `S040_PANEL_PCLK_HZ`).
- **The ST7701S's 3-wire SPI is plain GPIO** (CS 39, SCK 48, SDA 47), bit-banged by
  `board.lcdSpiWrite()`, instead of going through an I²C expander. SCK and SDA are the
  card slot's CLK and CMD, which is why the card must start after the display.
- **No panel reset line** (an RC), so `lcdReset()` is a no-op and the table opens with
  SWRESET.
- **Touch:** no reset or INT line; `board.touchReset()` only probes 0x5D, then 0x14.
- **Console:** UART0 through the CH340C. `Serial` is UART0 with **USB CDC On Boot:
  Disabled**; the examples' `setTxTimeoutMs(0)` block for the native-USB console is
  compiled out.

Nothing in the porting guide's checklist needed recomputing by hand: 480-pixel rows
are 960 bytes (a multiple of 64), the half-resolution source row (240 px) suits the SIMD
path, 480 rows make 24 bounce chunks of 20, and the pacing threshold follows the
measured bounce period (about 913 µs at 12 MHz: 20 rows × 548 clocks, close to the
7-7B's 924 µs, so the 0.76 slack factor carries over as is).

## Panel initialisation

`begin()` holds GPIO38 low, brings up the board (I²C, and the panel SPI pins idle:
CS high, SCK and SDA low), then sends `s_st7701Init[]` with `board.lcdSpiWrite()`. The
table is the vendor's for this panel — Arduino_GFX's `st7701_type1_init_operations` in
the SDK demo — as the first chipguy library sent it on this board: Command2 BK0 (line
count, porch, inversion, RGB control `C3 00 05 05`, gamma), BK1 (voltages, GIP
timing), then COLMOD `60` (18-bit; the bus carries RGB565 on 16 of the 18 lines),
INVOFF, SLPOUT (120 ms) and DISPON (20 ms). `0x01` SWRESET (120 ms) is added at the
head because the panel's hardware reset fires only at power-on: a warm restart of the
ESP32 would otherwise find the controller mid-scan with its old settings. Total about
0.3 s, nearly all of it the controller's delays. It is sent **before** the RGB stream
starts; the first framebuffer is cleared before `esp_lcd_panel_init()` and the
backlight comes on only after, so the first lit frame is black.

The vendor table differs from the YC-SM43P's in BK0 `C2` (31 05 vs 21 08), the added
`C3`/`CD`, BK1 `B1`/`B2` (VCOM 32 vs 30, VGH 07 vs 87), no MADCTL, COLMOD 60 vs 66, and
INVOFF. The glass is a different one ("HSD040BPN1" per a file name in the SDK), so the
panel-specific voltages are the vendor's for it.

## Refresh rate

refresh = pclk / 283 864. Default **12 MHz → 42.3 Hz**, the vendor demo's clock
(measured: 85 panel frames per 2 s). That is a faster frame than the 7-7B's ~33 Hz at
a lower pixel rate; a 480×480 frame is under half the bytes, so the fill's share of
core 1 is lower here.

`S040_MIN_PCLK_HZ` is 8 MHz, taken from the YC-SM43P's glass, which lost its picture
below about 6.5 MHz. **TODO (bench):** step this panel's clock down on a test card to
find its own floor, and judge the porches by eye (the porting guide's lesson from the
8048S070: the late-fill counter can't see a panel that has stopped loading columns).

## Backlight

A dedicated LEDC channel on GPIO38, 12-bit, at **1 kHz** (`S040_BL_PWM_HZ`), mapping levels
onto `S040_BL_MIN_DUTY` (640)…4095. The converter (U5, a boost LED driver) is enabled
through R13 and pulled down by R14.

Until 2026-12-17 it was 5 kHz from a floor of 2, as on the YC-SM43P, and fades looked like a switch:
the pin's duty was measured to follow the fade, but the light didn't. The first chipguy library for
this board had found the light to begin at 40/255 with `analogWrite()`'s 1 kHz, about 157 µs a pulse,
which at 5 kHz is most of the 200 µs period. Inferred: U5 takes that long to start at each
enable. At 1 kHz with the floor at 640 the fades in the raster examples look smooth (owner). A
percentage below 100 is therefore brighter than it was before. **TODO (bench):**
the exact floor, audible noise at 1 kHz, and the current at a few levels.

## Rotation and touch

Rotation 0 is the panel's native scan, which shows upright with the USB-C port on
the right-hand edge, just below centre (owner, 2026-11-20, LvglClaudeCodeStub). The GT911 reports in the same frame: the touch
driver's pass-through tracks the finger at rotation 0 (owner, 2026-11-20); the first
chipguy library inverted both axes twice to the same result. `lv_setup`'s rotation
mapping is the 7-7B's unchanged. The panel is square, so 90/270 change nothing about
the size.

## Bench results on this board (2026-11-20)

One board (relay build), core 3.3.12, 12 MHz. The porting
guide's rotation test (`extras/bench/patch.py` + `run.py`, on `LvglBouncingBalls`): a
red marker at logical (100, 50) found on the expected physical pixel at 0, 90, 180 and
270, with Arduino on core 1 and on core 0. Renders per 2 s (85 panel frames) and CPU
(core 0 | core 1):

| Arduino on | 5 balls | 20 balls |
|---|---|---|
| core 1 | 85 (42 fps), 0–1 % \| 59–65 % | 33–36 (~17 fps), 0–1 % \| 93–95 % |
| core 0 | 84–85 (42 fps), 33–36 % \| 32–34 % | 53–56 (~27 fps), 82–85 % \| 74–80 % |

No late fills in any of the eight runs after boot (2 at the first boot of a flash, as
on the 7-7B). Arduino on core 0 is faster when a lot moves, but core 1 is the recommended
setting: see [Arduino's core, and the PSRAM gate](#arduinos-core-and-the-psram-gate).

Soak, Arduino on core 0, 20 balls, 5 minutes at rotation 0: ~27 fps throughout,
**0 late fills, no crash or watchdog line** (149 STAT lines). One board, so 5
board-minutes; the 7-7B soaked three boards in parallel.

**Restarts.** Two of the eight `esp_restart()` calls in the run (the bench's `rot`
command, with the display running) were followed during boot by an **RTC-watchdog
reset** (`rst:0x10 RTCWDT_RTC_RST`); the board then booted normally and the run
carried on. BoardCheck's `esp_restart()`, with no display running, didn't show it.
Cause unknown — candidates are the strapping pins the panel drives (GPIO0, GPIO3,
GPIO46 are RGB data lines) and the bootloader's own RTC watchdog. Harmless as observed,
but a relay sketch that restarts relies on the hold surviving that second reset too
(an RTC-watchdog reset is not a power-on, so it should). **TODO (bench):** reproduce
with the stub and `esp_restart()` in a loop; try `display.sleep()` before restarting.

## Bounce-buffer sync

*2026-12-16. On by default; `S040_BOUNCE_SYNC 0` restores the old behaviour.*

**Symptom.** Part or all of the picture sits one bounce buffer (20 rows) out of place, with
streaks running through it, from some moment on: typically after a flash write.

**Cause.** ESP-IDF's RGB driver (read in 5.5.5, which core 3.3.12 is built on) names the
bounce buffer to refill by counting DMA EOF *interrupts*, `bb_eof_count % 2`, and the rows
by counting its own callbacks. The core doesn't build these interrupts IRAM-safe, so a
flash write holds them off, as does any long critical section. Two EOFs then arrive as one
and both counts fall behind the hardware.

The row count is put right at the next VSYNC. The buffer count never is: the core sets
`CONFIG_LCD_RGB_RESTART_IN_VSYNC`, and the line that clears `bb_eof_count` is in that
option's `#else` branch. The DMA itself restarts at buffer 0 every frame. So one lost
interrupt inverts the buffers for good, or until another is lost.

**Measured** on this board: interrupts on core 1 held off, then NVS writes and 4 KB sector
erases; the fills of one whole second, taken 0.1 s after each:

| | Fills IDF named wrongly | Fills into the buffer being scanned |
|---|---|---|
| Undisturbed | 0 | 0 |
| Old behaviour, after an odd number of lost interrupts | ~1015 of 1015 | **~1015** |
| With the sync, the same | ~1015 of 1015 | **0** |

A hold-off of 1 ms or less (about one bounce period, 913 µs) rarely loses an interrupt.
1.5 ms usually does.

**Fix.** IDF's arguments are ignored. At each EOF, `syncEof()` works out how many chunks
the DMA has finished and requests the chunk after the one being sent:

- **From the clock:** the time since this frame's data began to be used, over the length of
  a chunk. The origin is the VSYNC interrupt with its latency filtered out
  (`syncVsync()` follows the earliest arrivals), plus the pulse and back porch; the event
  comes at the start of the VSYNC pulse. If the VSYNC interrupt itself ran after the first
  visible line, the origin is when it ran, because that is when IDF restarted the DMA. The
  frame length is measured, not taken from the requested clock.
- **From the DMA:** `out.eof_des_addr` holds the last descriptor that ended a buffer, so it
  says which of the two buffers was finished last. That settles the cases where the clock is
  near a chunk's edge. The channel is found by `findGdmaChannel()`, a scan of
  IDF's private panel struct; if the scan ever fails, the clock works alone.
- **The buffer follows from the chunk.** A frame is an even number of chunks and the DMA
  starts it at buffer 0, so chunk *c* always belongs in buffer *c* mod 2.

A chunk whose interrupt came too late is skipped (`g_bbMissed`): its buffer is already on
screen, showing the old rows for that one pass. The exception is the next frame's first two
chunks. If they weren't requested, the VSYNC interrupt does it, with the back porch still
to go. `syncEof()` requests nothing twice, so IDF's own requests at VSYNC
need no special case. In undisturbed running the measured phase stays within 1.5 % of a
chunk.

What remains: while interrupts are held off nothing refills the buffers, so the panel repeats the
last two chunks for that long. If the hold-off covers the VSYNC, IDF restarts the DMA late and
that one frame is displaced.

**Why not the old workaround.** Until this date the driver carried a redirect, off by
default, that compared the buffer IDF named with the one `out.dscr` pointed into and
swapped if they matched. It left the rows one chunk behind until the next VSYNC. It
also misfired: `out.dscr` runs up to two descriptors ahead of the data, so in about the last third
of a chunk it already names the *next* buffer, and a fill that was merely late would have been
sent to the buffer being scanned.

Watch `g_bbInFlight` (should stay 0), `g_bbDesyncCount` (how often IDF was wrong and was
corrected), `g_bbMissed`, and `g_bbPhaseMin` / `g_bbPhaseMax`.

## The scroll overlay

*Ported 2026-12-16 from `chipguy_JC8012P4A1C_display` (ESP32-P4), with the same API.*
[README-scroll.md](README-scroll.md) is the developer's view.

### What carried over, and what didn't

The idea, the motion, the touch handling, the off-screen drawing and the draw-ahead policy
are the P4's. The machinery under them is different, because the S3 has no AXI GDMA,
PPA or 2D-DMA:

| | ESP32-P4 | Here |
|---|---|---|
| Assembling a chunk | own AXI GDMA gather, in a raster band | the bounce fill's own m2m GDMA, through `setGatherFn()` |
| Strip LVGL draws into | 57 KB of its own | LVGL's draw band, borrowed between refreshes |
| Strip → ring | GDMA, or the PPA to turn it | the CPU, in `lv_setup`'s copy task on core 1, paced, rotating as needed |
| Solid-run compression | yes, to save PSRAM bandwidth | no: not needed |
| Rotations | 0 and 270 | all four |
| Hand-back | ring copied into every framebuffer while LVGL waits | one more frame of the renderer's triple buffering |
| Popups, screen changes, deletion while moving | not handled | handled |

**Why no compression.** A chunk is 19.2 KB every 913 µs, 21 MB/s. The GDMA moves about
77 MB/s, so a chunk gathered whole from PSRAM is done with more than a bounce period to spare.

### Gathered chunks (`display.setGatherFn()`)

The fill task offers each 20-row chunk to a callback, which may list the pieces of memory
it is made of. `m2mSubmitGather()` chains them as transmit descriptors against one
contiguous receive chain. Only the *receive* side of the S3's AHB GDMA needs burst-aligned
buffers (`GDMA_LL_AHB_RX_BURST_NEEDS_ALIGNMENT`), and that side is internal RAM, so a piece
may start at any pixel. The overlay's `verifyEvery` compares what landed with the same
pieces read by the CPU: 33,392 chunks compared, 0 differed.

Two half-width lists make up to 81 pieces a chunk (the gap after one row and before the
next merge into one); the limit is 200. A second
callback can draw on top, queued to the fill task by the DMA's completion interrupt; it has
to finish before the panel reaches the chunk (`g_gatherDrawLate`). A chunk the callback
declines goes through the row cache as usual, so the rest of the screen costs what it
did.

### The ring, in the panel's orientation

At 0 and 180 a ring row is a list row. At 90 and 270 a list scrolls *along* the panel's
rows, so the ring holds a line per list column, and each panel row takes one run of its
line, or two where the ring wraps. The copy task turns each strip as it writes it, as
`LvglRotatedRenderer` does for the framebuffers. Along-row writes are written back from the
cache line by line: stepping the cache over the whole span would visit the entire ring.

### One frame

`_step()` runs in the fill task at a frame's first chunk. It advances each list, clamps the
offset to the rows in the ring, and fixes the frame's offset, its scrollbar, and its
*runs*: which stretches of the window come from the ring and which still from the
framebuffer. Every chunk of the frame uses those. At takeover nothing is copied: the
framebuffer shows the window, so all its rows start as framebuffer rows and turn into ring
rows as LVGL draws them.

A finger up to 48 px ahead of the drawn rows is caught up with. The first frame
of a drag always is ahead, since nothing is drawn yet; re-anchoring there, as the P4 version
does, lost 12 px of a 150 px drag for good. Further ahead, the list is re-anchored so it
doesn't leap.

### The scrollbar

The scrollbar is blended *before* the DMA: `_bakeThumbs()` copies the pixels under it into a
patch of internal RAM, blends there, and puts the patch in the piece list. It was first drawn
into the bounce buffer after the DMA landed, as on the P4. At 90° that was too late for 46
chunks in about 1,300 frames, by up to 317 µs: a flickering scrollbar, which the late-chunk
counter doesn't see. Drawing afterwards remains only as the fallback for a scrollbar of more
than 1,024 pixels in one chunk, and while `verifyEvery` is on.

### Drawing ahead

An LVGL timer with period 0 (LVGL's tick only advances once per panel frame) draws strips
for up to `drawBudgetUs` a call. It alternates between the two halves of LVGL's band, so on
core 0 LVGL draws one while core 1 writes out the other. A strip is published, and may be shown, when it
has landed. The band is returned before LVGL refreshes.

### Hand-back

The copy task copies the window from the ring into the framebuffer being built, reports
it with `noteDrawn()` and calls `frameDone()`, exactly as if LVGL had drawn it. The other two
framebuffers catch up through the renderer's normal missing-rectangle lists. LVGL's scroll
moves at once, its redraw reduced to one pixel. The overlay keeps showing the ring until that
framebuffer is on screen, so LVGL's thread never waits.

### Tests

2026-12-16, core 3.3.12, LVGL 9.6.0, with touches injected in
software at all four rotations and on both cores:

- A script of taps, drags, throws, catches, drags past the ends, a sideways press, a popup
  over a list, a screen change and a deletion while moving: all as expected.
- 1,050 random gestures, half of them with an NVS write about every 60 ms: after each
  batch (350 checks) the screen matched LVGL's own drawing exactly. During the flash writes
  IDF named the wrong bounce buffer 214,870 times and no fill went to the scanned one.
- No late chunks except two at boot and those a flash write itself stalls (about 20 ms each).
  `verifyEvery` makes late chunks of its own with Arduino on core 0: it reads PSRAM by CPU in
  the fill task.

Also checked by finger, at 0° and 90°. Not tested: soaks longer than a few minutes.

## The full-screen raster examples

*2026-12-17. `RasterFireRainSnow` and `RasterSpeedometer`, ported from
`chipguy_ESP32-CYD-Resistive_display`. One board, core 3.3.12.*

### Why they have framebuffers

On the CYD these examples send each chunk straight to the panel, racing its scan. The CYD's
panel has its own memory, so a frame can be sent once and shown for two refreshes. This panel
has none: a full-screen `setRasterRows()` band would have to draw every refresh, 23.6 ms at
12 MHz with both cores, and these pictures take 22–35 ms. So `raster.cpp` draws strips in internal RAM, and DMA
copies them into whichever of the three framebuffers isn't on screen. The display's normal
GDMA fill shows it. `setRasterRows()` remains the right tool for what fits in one refresh.

The other change is orientation. The CYD's panel scans the landscape picture's columns, this one its
rows, so the drawing and the assets are row-ordered throughout.

### The frame

At 16 MHz the panel refreshes at 56.4 Hz, and a frame every second refresh is 28.2 fps with 35.5 ms
to draw it. At the default 12 MHz it would be 21 fps. **TODO (bench):** 16 MHz on more
than one panel.

1. The scene's step, shared between the cores.
2. 60 strips of 8 rows. Two workers, one a core, each take the next undrawn one. On claiming a
   strip a worker queues DMA for the pictures it needs, then draws the strip it claimed before.
3. The finished strip goes to PSRAM by DMA. When all have landed, `setActiveFramebuffer()`.

| ms | Speedometer, at rest / 204 mph | Fire | Storm | Snow |
|---|---|---|---|---|
| Draw time (elapsed) | 27 / 34 | 26–28 | 25–28 | 22–23 |

Soaked on one board: `RasterFireRainSnow` for 8 minutes, one late frame at each scene change (the new
scene's tables and pictures are made then, with the backlight off) and none between;
`RasterSpeedometer` for 6.5 minutes, none.

### What made the difference

- **Fetching pictures ahead by DMA.** Compositing the dial read it from PSRAM through the cache
  at about 48 cycles a pixel; with the strip's data already in internal RAM, 24.
- **Driving GDMA directly.** `esp_async_memcpy()` does cache maintenance on every call: 6 ms a frame on
  each core. The CPU never touches the framebuffers and writes the pictures back once, so none
  is needed. (The bounce fill does the same, for the same reason.)
- **Two pixels a store.** A store to internal RAM costs about 5 cycles whatever its width.
- **Pictures that move by being read from elsewhere.** The snow's clouds and the sky behind
  them are one 960-pixel-wide picture that repeats; drifting changes only the DMA's start address.
  Only the receiving side of the S3's AHB GDMA needs aligned addresses. It is
  error-diffused, not ordered-dithered, because sliding an ordered pattern by a pixel flips its parity.
- **SIMD for bilinear scaling** (the snow's growing mountains): 8.7 cycles a pixel against 43.7 in
  C, checked equal on 960,000 random pixels.
- **Not worth it:** running the drawing code from the flash cache instead of internal RAM made no
  consistent difference.

**A bug worth remembering.** A strip that asked for no pictures was still handed its fetch buffer, with
an earlier strip's data in it. The snow scene scaled that into the sky: faint dark tiles, 8 rows tall, that
moved with the mountains, and some 25 ms of CPU a frame. The host preview passed null and looked right.
What showed it was reading a frame back from the board's framebuffer.

Internal RAM is the tight resource: about 27 KB is left in `RasterFireRainSnow`.

## The design shared with the 7-7B

*Copied from chipguy_Waveshare-ESP32-S3-Touch-LCD-7-7B_display's notes (2026-11-03),
identifiers renamed. Figures in this section are that board's: a 1024×600 panel at
30 MHz, 2 KB rows, a ~924 µs bounce period. The mechanisms are the same here.*

### The shape of it

The panel is a RAM-less RGB (DPI) panel: the ESP32-S3 must stream every pixel of
every frame. The work splits like this:

| Where | What |
| --- | --- |
| PSRAM | 2–3 framebuffers, 1024×600 RGB565, 1.2 MB each (300 KB at half resolution) |
| SRAM, core 1 | two 20-row **bounce buffers** (40 KB each), refilled by the **fill task** as the panel's GDMA streams them out |
| SRAM | LVGL's draw band (80 KB, two halves) |
| core 1 | the bounce interrupt, the fill task (highest priority), the **copy task** (band → framebuffers) |
| core 0 or 1 | LVGL and `loop()`, wherever *Arduino Runs On* puts them |

- **The bounce interrupt** does only the time-critical work: it latches the
  active framebuffer and sprites at frame start, draws the flash-write overlay
  (which must run with the cache disabled), and queues the fill. 600 rows / 20 =
  30 fills per frame, about 980 a second; each must land before the panel scans
  that buffer again.
- **The fill task** refills a bounce buffer from the displayed framebuffer.
- **LVGL renders PARTIAL** into the SRAM band. The **copy task** copies each
  area into the framebuffer being built (rotating or mirroring as needed),
  reconciles the other buffers, and queues the flip.

#### Why core 1 for all the PSRAM work

The fill and the copy both lean on the PSRAM bus. On one core the fill task
preempts the copy every bounce period, so they take turns. Run on two cores,
they collide, and fills miss their deadline. A late fill leaves the previous
chunk's rows in the bounce buffer: a band of the picture shows up a few rows out
of place.

That is why the display's interrupt, fill and copy are pinned to core 1
(`LV_SETUP_DISPLAY_CORE`), even when `setup()` runs on core 0. `lv_setup` then
starts the display from a short-lived task on core 1. The I²C bus is started
first, on the app's core, where touch and the sketch's own I²C traffic run.

---

#### Arduino's core, and the PSRAM gate

**Recommended: Arduino on core 1** (since 2026-12-17; the examples used to suggest core 0).
LVGL is treated as a widget renderer that may be slow, and fast motion goes around it: the
scroll overlay, gathered chunks, raster bands. What matters more is that nothing competes
with the fill for PSRAM.

Sharing core 1 is not enough by itself to keep them apart. The fill task preempts LVGL, but
with the GDMA fill the CPU is free while the DMA runs, and LVGL carries on and may read or
write PSRAM meanwhile. The PSRAM gate closes that gap: a higher-priority task occupies
core 1 until the chunk has landed. `lv_setup.begin()` turns it on when LVGL is on the
display's core; `lv_setup.psramGate = false` before it leaves it off. With Arduino on core 0
it stays off unless the sketch calls `display.setPsramGate(1)`. Sketches that don't use
`lv_setup` (the full-screen raster examples) don't have it.

Measured 2026-12-17 on one board, rotation 0, 12 MHz (bounce period 913 µs), 20 s a figure.
The text list is half width. The picture is full width, in PSRAM, scrolled by LVGL:

| Arduino on | Gate | 20 balls | Text list | Picture | Longest fill, interrupt to landed |
|---|---|---|---|---|---|
| core 1 | off | 17.2 fps | 14.5 | 10.0 | 587 µs |
| core 1 | on (`2`) | 16.0 | 13.4 | 9.4 | 377 µs |
| core 0 | off | 26.8 | 20.8 | 21.1 | 765 µs |
| core 0 | on (`1`) | 22.1 | 17.5 | 21.1 | 537 µs |

**No late, missed or dropped fills in any of the twelve runs**, so on this panel the case
for core 1 is margin, not a glitch these loads reproduced. On the 1024 × 600 -7B the
difference was plain: about 480 late chunks on core 0 against 4 on core 1 in the same
scroll-overlay test.

The scroll overlay with Arduino on core 1, same day: 14 rounds of double flings on both lists a
setting (about 2,000 panel frames), gate on, off and on again:

| Rotation | Gate | Late chunks | Frames a list waited | Rows drawn ahead, a second | Least slack |
|---|---|---|---|---|---|
| 0 | on | 0 | 4–7 | about 7,800 | 1,143 µs |
| 0 | off | 0 | 8 | 9,200 | 832 µs |
| 90 | on | 0 | 15–17 | about 7,000 | 1,170 µs |
| 90 | off | 0 | 7 | 8,500 | 897 µs |

(The first run after each boot also counted two late chunks, the same two at boot noted
under [Tests](#tests); they are left out, with that run's slack.) The off-screen self-test still
differs from LVGL by 0 pixels.

### The fill

#### GDMA, without esp_async_memcpy

`BOUNCE_FILL_GDMA` (the default) copies framebuffer rows to the bounce buffer
with a memory-to-memory GDMA channel pair driven directly (`m2mInit`,
`m2mSubmit`, `m2mEof`):

- each chunk is one descriptor chain (4032-byte pieces, 64-byte bursts);
- chains are queued in a 4-slot ring;
- each chain's completion interrupt starts the next.

ESP-IDF's `esp_async_memcpy` writes back the cache over its whole PSRAM source on
every call. That measured 125 µs of CPU per 33 KB chunk, with interrupts off.
The direct engine takes 14 µs per submit, and the fill task dropped from 25–40 %
to 13–19 % of a core. Cache coherency is handled where the framebuffers are
written instead (see [Cache coherency](#cache-coherency)).

The DMA writes faster than the panel reads (about 77 vs 44 MB/s), so it stays
ahead of the scan as long as it finishes within about **two** bounce periods.
`g_bbDmaMinSlackUs` and `g_bbDmaLate` measure against that. "Late" is the
glitch band described above.

#### Row cache

Each screen row can carry a short op list in PSRAM: RUN (a 32-bit pixel pair
repeated) and COPY (fetch words from the framebuffer). The fill then expands the
list on the CPU instead of DMAing the whole 2 KB row.

- **How rows get encoded:** from the bounce buffer just after their DMA lands
  (no extra PSRAM reads). A row is encoded only once it has stayed unchanged for
  one harvest, so rows that animate every frame stay on the DMA path. A row whose
  list plus copied pixels would exceed 1 KB stays raw.
- **Who reports changes:** writers call `markRowsChanged(y1, y2, fbIndex)`. With
  three framebuffers the marks are kept per buffer and applied when that buffer
  is shown.
- **What it saves:** with a mostly still screen, about 90 % of rows are cached,
  and the fill's PSRAM reads fall from about 40 to about 6 MB/s.

An *authoritative* row cache was tried and abandoned. The renderer spliced
LVGL's rows straight into the op lists, leaving the framebuffer stale. Every row
was then served from op lists, but each splice cost about 40 µs of PSRAM latency
and lists fragmented: 5 fps where the simple cache gave 11. It would need
50–80 KB of SRAM for the op lists to pay off.

#### Fill-ahead

A 300 µs periodic timer asks the fill task to pre-fill the rows of the bounce
buffer the panel has already scanned, with the next chunk. The scan position is
(now − last bounce interrupt) / line time (1386 pixel clocks), less 2 rows of
margin. That adds up to one bounce period to each fill's deadline. It never
crosses a frame boundary (the flip is latched there) and never runs while
vertical blanking precedes the buffer's scan. About 55–65 % of rows get
pre-filled.

It is **automatic: on with the CPU fill, off with GDMA**
(`setFillAhead()` overrides). GDMA already has two periods of slack, and
fill-ahead chains queued ahead of a real fill made things worse (46 late fills in
20 s versus 0).

#### CPU fill

`BOUNCE_FILL_SAME_CORE` copies uncached rows with the CPU instead of GDMA. The
CPU reads through the cache, so this mode needs **no cache write-back at all**,
and never blocks interrupts for one. The price is CPU on core 1. With Arduino on
core 0 (fps / late fills per 2 s):

| Fill | 5 balls | 10 balls | 20 balls |
| --- | --- | --- | --- |
| GDMA | 33 / 0 | 33 / 0 | 25 / 0 |
| CPU + fill-ahead | 33 / 0 | 33 / 7 | 15 / 29 |

About 40 % of rows have no op list even at 5 balls (changed rows, plus detailed
text), so the CPU copies about 25 MB/s and core 1 saturates under motion. The CPU
fill suits mostly-still UIs where interrupt latency matters more than frame rate.

#### Pacing

The copy task calls `paceWrites()` before each 8-row piece it writes. It waits
while the last DMA chunk had less than `S040_PACE_SLACK_US` (700 µs) of slack,
so a busy UI slows itself rather than glitching the panel. The threshold is tuned
for 20-row bounce buffers. Halving them to 10 rows cost about 35 % of the frame
rate (twice the per-chunk overhead, and the pacing then throttles constantly), so
`S040_BOUNCE_ROWS` stays at 20.

---

### Cache coherency

The GDMA reads PSRAM behind the data cache, so CPU writes to the framebuffers
must be written back before the DMA reads them.

**Now: range write-backs.**

- **How it works:** the renderer writes back each 8-row piece it writes (blit and
  reconcile) right after writing it, with `writeBackRange()`. It calls
  `setRangeWriteBack(true)`, so the flip does no whole-cache write-back.
- **Interrupts off:** `writeBackRange()` uses `Cache_WriteBack_Addr` in 4 KB
  pieces, each in its own critical section. That holds interrupts off on core 1
  for at most 45–75 µs, and never stalls core 0.
- **Cost:** the cache steps through every line of a range, dirty or not, at
  about 70–80 ns per 32-byte line. So the cost tracks bytes written: 12–30 % of
  core 1 at 5–20 balls.
- **Testing:** 36 board-minutes of soak with Arduino on core 0 and LVGL's heap
  in PSRAM, plus 15 board-minutes at 20 balls. No crashes.

**Before that, a crash.** The flip used to write back the whole cache with
`Cache_WriteBack_All()`. With Arduino on core 0, that crashed core 0 every 1–2
minutes, in unrelated code: a pointer holding pixel values, corrupted spinlocks
in the I²C driver, an interrupt-watchdog timeout. Both cores share the data
cache, and a whole-cache operation walks the lines core 0 is using.

- **Isolating it:** removing the write-back stopped the crashes.
- **Ruled out:** stacks, the copy task, the row cache and the GDMA engine.
- **The first fix:** stall the other core around it with
  `esp_ipc_isr_stall_other_cpu()`, as ESP-IDF's flash driver does around
  whole-cache operations. It worked (18 board-minutes, no crash), but blocked
  interrupts on *both* cores for up to ~700 µs per frame.
- **Why range write-backs win:** they removed that block, with the same
  stability. They are what ESP-IDF's own `esp_cache_msync` does unstalled. The
  hardware mechanism behind the original crash is not proven.

`setRangeWriteBack(false)` restores the whole-cache-plus-stall path for a writer
that doesn't write back its own ranges. The drawing calls (`fillRect`, …) write
back their own rows.

All cache-sync operations hold one spinlock (`s_cache_mux`). The S3's sync
registers take one operation at a time from either core. Two at once panicked
with "Dcache sync parameter configuration error" when a flip on one core met a
DMA submit on the other.

**Data-cache autoload** (`S040_DCACHE_AUTOLOAD`) is enabled only for the CPU
fill. With GDMA it can't help, and autoload combined with a range write-back
hung the cache.

---

### LVGL integration (`lv_setup`)

#### The renderer path, every rotation

LVGL renders PARTIAL in its own orientation. `LvglRotatedRenderer` copies (0°),
mirrors (180°) or rotates (90/270°) each area into the landscape framebuffers,
so the driver always runs at 0° and every PSRAM write goes through code that
paces and writes back.

#### Band size

LVGL redraws every object an area touches, and an area's height is the band
size divided by its width. So a wide redraw cut into many areas repeats work: a
list row cut across three areas is laid out and drawn three times. Scrolling a
half-width list with Arduino on core 0:

| Band | 40 KB | **80 KB (default)** | 128 KB |
| --- | --- | --- | --- |
| Half-width list | 8 fps | 11 | 12 |
| Full-width list | 5.5 | 7.5 | 8.5 |

BouncingBalls' small areas run the same at 40 KB.

#### Triple buffering and the frame tick

- **Triple buffering** (`tripleBuffer`, on; 1.2 MB of PSRAM): `frameDone()`
  queues the finished frame and LVGL starts the next at once.
  - It waits only if the frame queued before is still unshown (a one-deep FIFO;
    skipping a frame would also skip its row-cache marks).
  - Each buffer keeps a "missing compared with the newest frame" list. The
    buffer being built subtracts what LVGL draws, then copies the rest from the
    newest complete frame.
  - 20 balls went from 10.9 to 15.6 fps; the flip wait went from about 20 ms
    to 0.3 ms.
- **Frame tick** (`frameTick`, on): `lv_tick` is `display.frameTickMs()`, which
  advances once per refresh by the exact frame period. So `lv_anim` steps
  (scroll snap-back, transitions) land one frame apart. Side effect: LVGL's own
  CPU and timing figures, which use `lv_tick`, read 0, so the examples show
  per-core load from FreeRTOS instead (`cg4848_idle_percent_core0/1()`).

#### The copy on core 1 (`asyncCopy`)

- **What it does:** the band is split in two. The flush queues an area to the
  copy task and returns, LVGL renders the next area into the other half, and
  `flush_wait_cb` blocks only when it needs a half the task hasn't released.
- **Where it runs:** the copy task runs on core 1, priority 5, below the fill.
- **With Arduino on core 0:** LVGL draws on core 0 while core 1 copies, and the
  wait for a free half is only about 6 % of core 0's time.
- **Why it's forced on there:** with Arduino on core 0 and a synchronous flush,
  the copy would run on core 0 and collide with the fill. So `asyncCopy` is
  forced on whenever LVGL runs off the display core.

| 20 balls, full resolution | fps |
| --- | --- |
| Arduino on core 1 | ~16.5 |
| Arduino on core 0 | ~23–25 |

#### LVGL's heap in PSRAM

The examples set `LV_USE_STDLIB_MALLOC LV_STDLIB_CUSTOM`, and `lv_setup` supplies
the allocator: PSRAM first, internal RAM as fallback. Draw layers and glyph
buffers are pointed back at internal RAM first through LVGL's draw-buffer
handlers, because every blend reads them.

- **What it saves:** the 64 KB internal pool is gone, which leaves room for
  Wi-Fi and TLS and lets the UI grow.
- **The internal pool's limits:** two 60-row lists overran it (task watchdog);
  a 96 KB pool froze when the UI was rebuilt.
- **Cost:** none measurable. Scrolling a list ran 9 fps on the PSRAM heap
  versus 8.5 with the internal pool.

#### Build settings in `lv_conf.h`

- **`#pragma GCC optimize ("O2")`** inside the `LV_CONF_H` guard. Every LVGL
  source includes `lv_conf.h` first, so it reaches all of LVGL without touching
  the build. About 10 % less LVGL render time, for about 80 KB of flash.
- **`LV_DEF_REFR_PERIOD 5`.** It is also LVGL's animation timer, and at 33 ms it
  beat against the 30.6 ms frame.
- **`LV_DRAW_SW_DRAW_UNIT_CNT 1`, `LV_OS_NONE`.** A second draw unit measured no
  gain: LVGL runs only non-overlapping draw tasks in parallel, and a widget
  always overlaps the background beneath it.

#### Where LVGL's time goes

Profiled while scrolling a list: about 300 µs of per-object work for every area
an object touches, about 1 ms per label, about 27 µs per glyph. The software
renderer, not the display, sets the frame rate for text-heavy motion.

| Arduino on core 0, scrolling | Full resolution | Half resolution |
| --- | --- | --- |
| Half-width list | 11 fps | 28.5 fps |
| Full-width list | 7 fps | 19 fps |
| Half-width picture | 16.5 fps | 33 fps |
| Full-width picture | 9 fps | 33 fps |

A picture held in PSRAM, scrolled with Arduino on core 0, gives up to about 15
late fills a second at full resolution: LVGL on core 0 streams the picture from
PSRAM while core 1's fill needs the same bus. With Arduino on core 1 there were
none.

---

### Half resolution

`lv_setup.halfResolution = true` (or `display.setHalfResolution(true)` before
`begin()`):

- **Sizes:** the framebuffers are 512×300 (300 KB) and LVGL sees 512×300, or
  300×512 in portrait. Touch coordinates are halved.
- **The fill** (`_fillHalf`) scales up 2× as it fills each bounce buffer:
  - even output rows are source rows, each pixel followed by its average with
    the next;
  - odd rows average the even rows above and below;
  - the right and bottom edges repeat the last pixel;
  - a chunk's last odd row takes its next row straight from the source
    framebuffer, so chunk boundaries need nothing from the other bounce buffer.
- **No GDMA, no write-backs, no row cache.** The CPU reads through the cache, and
  the fill reads about 10 MB/s of PSRAM instead of 40.
- **Not supported:** the drawing calls, sprites and scrolling.

**The averaging.** RGB565 pixels are averaged two per 32-bit word:
`(a & b) + (((a ^ b) & 0xF7DEF7DE) >> 1)`. The mask clears the lowest bit of
each colour field and of each pixel, so the halving never borrows across them.
It was checked against a per-channel reference.

**SIMD (PIE).** The doubling and averaging run on the S3's 128-bit vector unit,
bit-identical to the C versions:

| Cycles per output pixel | Doubling a row | Averaging two rows |
| --- | --- | --- |
| C | 5.0 | 7–8.5 |
| SIMD | 1.0–1.4 | 1.4–1.5 |

The whole fill went from about 50 % to about 26 % of core 1. Instruction facts,
probed on the chip:

- **The halving:** `ee.vsr.32` shifts arithmetically, so it uses `ee.vmul.u16`
  by a vector of 1s with SAR = 1 (an unsigned per-lane shift).
- **The add:** `ee.vadds.s16` saturates as signed, and a correct average can pass
  0x7FFF. XORing each lane with 0x8000 before and after the add makes it exact.
- **Neighbours and interleaving:** `ee.src.q` with SAR_BYTE = 2 gives each
  pixel's right-hand neighbour. `ee.vzip.16` interleaves pixels and their
  averages into output order.
- **Alignment:** the bounce buffers are only 4-byte aligned (measured 8 and 12
  bytes off). The routines do the first words in C up to 16-byte alignment, then
  extract both the pixels and their neighbours from aligned source vectors,
  re-setting SAR_BYTE between the two.
- **Inlining:** they use `loopgtz` hardware loops, and are `noinline` so they
  never land inside a loop the compiler has made a hardware loop itself (that
  hung).

| Half resolution, scrolling | Arduino on core 0 | Arduino on core 1 |
| --- | --- | --- |
| Half-width list | 28.5 fps | 11 fps |
| Full-width list | 19 | 13.5 |
| Pictures | 33 | 14.5–24 |

There were no late fills in any of these runs.

---

### Tried and rejected

| Idea | Result |
| --- | --- |
| Authoritative row cache (splice LVGL rows into op lists) | 5 fps vs 11; needs ~50–80 KB SRAM |
| Two LVGL draw units | no gain |
| `translate_x/y` or `lv_obj_move_to()` instead of `lv_obj_set_pos()` | same cost (a parent layout update either way) |
| Copy task on core 0 | cross-core PSRAM collisions: late fills |
| Stricter pacing, or waiting for DMA idle, against late fills with Arduino on core 0 | slower, late fills remained |
| 10-row bounce buffers | ~35 % slower |
| Fill-ahead with GDMA | more late fills |
| Fusing the half-resolution doubling and averaging into one pass | slower (branches) |
| The -7's cooperative dual-core fill | dropped in the port |
