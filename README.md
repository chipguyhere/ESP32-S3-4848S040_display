# chipguy_ESP32-S3-4848S040_display

A **display + touch** library for the **ESP32-4848S040**, a square wall panel with a
4-inch 480×480 colour touchscreen and an ESP32-S3 inside, sold under names like Sunton
and Guition. It fits a standard 86 mm wall box, and most are sold with three relays
behind the screen.

It runs the screen and the touch for you. You write an **LVGL 9** app and
nothing else.

The examples are the heart of the library. Two of them are **starting points**:
the screen, touch and LVGL are already running before your code gets control.
Pick the one that matches how you want to build your screens, copy it, and
replace its placeholder UI with your own.

## The family

| Library | What it does |
|---|---|
| **chipguy_ESP32-S3-4848S040_display** (this one) | The screen and touch, with LVGL examples |
| [chipguy_ESP32-S3-4848S040_board](https://github.com/chipguyhere/ESP32-S3-4848S040_board) | The relays, the memory card's wiring, the pin map. **Required.** |

---

## Installation

There is no Arduino Library Manager entry.

1. Download this library **and** the
   [board library](https://github.com/chipguyhere/ESP32-S3-4848S040_board) from GitHub
   (on each page, **Code ▸ Download ZIP**). Unzip both and move the two folders into your
   Arduino **libraries** folder:
   - macOS / Linux: `~/Documents/Arduino/libraries/`
   - Windows: `Documents\Arduino\libraries\`
2. Install **LVGL** from the Arduino Library Manager (search "lvgl"). Version 9.3
   or later (9.6 or later for smooth scrolling). Each example folder carries its own `lv_conf.h`; keep it next to the
   `.ino`.
3. Restart the Arduino IDE so the examples appear in the **File** menu.

### Arduino IDE board settings

In the **Tools** menu, set:

- **Board:** ESP32S3 Dev Module
- **PSRAM:** OPI PSRAM *(required — the picture is stored there)*
- **USB CDC On Boot:** Disabled *(the USB-C port is a USB-serial chip; with this
  disabled, `Serial` prints to it)*
- **Flash Size:** 16MB (128Mb)
- **Partition Scheme:** 16M Flash (3MB APP/9.9MB FATFS)
- **Arduino Runs On:** Core 0 for smoother screens. Core 1 works too. See
  [Which core to run on](#which-core-to-run-on) below.

Plug the board's USB-C port into your computer. It powers the whole board, screen
included, and it is where you upload and read `Serial`.

### Coming from the older `4848S040_display`

This library replaces it, and the old address leads here. The names have changed, and the
relays moved to the board library, so an old sketch needs editing before it will build:
start from an example here and move your screens into it. The old version is still in this
repository's history.

---

## The examples — pick your starting point

Open them from **File ▸ Examples ▸ chipguy_ESP32-S3-4848S040_display**. To make one
your own, use **File ▸ Save As** first, so your work lives outside the library.
Each example folder has its own `lv_setup.hpp` and `lv_conf.h`, so a copied sketch
stands on its own.

### LvglClaudeCodeStub — write the UI yourself (by hand or with an AI)

The UI lives in `ui.h` / `ui.cpp` in the sketch folder. `ui_init()` gets a live
LVGL screen. Delete the demo inside it (a label that follows your finger and a
color-changing box) and build your own screens with normal LVGL calls. This is the
one to hand to an AI coding assistant such as Claude Code.

### Lvgl93SquarelineLauncher — design the UI in SquareLine Studio

[SquareLine Studio](https://squareline.io/) is a drag-and-drop screen designer.
Make a project **480×480**, **16-bit** color, no rotation. Export the UI files and
replace the sketch's whole `src/` folder with the export. Your own code goes in the
`.ino`.

### The finished demos

- **LvglCalculator** is a working calculator.
- **LvglBouncingBalls** is an animation. Sliders set how many balls there are and
  how fast they move.
- **LvglScrollingLists** shows lists of text, either two side by side or one wide
  one. Its **Image** button swaps in a big picture instead. Turn on **Auto-scroll**
  to watch them move by themselves.
- **LvglScrollOverlay** shows two long lists that scroll perfectly smoothly. A switch
  turns the trick off, so you can feel the difference. See
  [Smooth scrolling](#smooth-scrolling).
- **RasterBouncingBalls** draws up to 200 balls at the screen's full refresh rate,
  by drawing the top of the screen straight into the pictures being sent to the
  panel. Only the controls at the bottom are LVGL. It shows what the hardware can
  do; most apps don't need it.
- **RasterFireRainSnow** plays three full-screen scenes: a campfire at night, a
  thunderstorm at sunset and a snowfall. Touch the screen to skip to the next one.
- **RasterSpeedometer** shows a plain speedometer the old way, flickering as it is
  erased and redrawn, then a chrome-and-glass one over a starfield. Touch the screen to
  skip the first one. Slide a finger left and right to drive the second. Let go, and
  after 10 seconds it carries on by itself.

The last two don't use LVGL at all: they paint the whole screen, 28 times a second. They are
showcases. To see how they work, start with `raster.h` in either folder.

The animated ones show two things in the bottom corners:

- **Bottom right:** how many frames per second the screen is drawing, and how busy
  each of the ESP32's two cores is, e.g. `30 FPS | CPU 85%,60%`.
- **Bottom left:** which core your program runs on.

(The two full-screen showcases print theirs to the Serial Monitor instead.)

---

## The one API you call: `lv_setup.begin()`

```cpp
#include "lv_conf.h"
#include "lvgl.h"
#include "lv_setup.hpp"

void setup() {
    Serial.begin(115200);
    lv_setup.begin();           // screen + touch + LVGL, ready to use
    // ...build your UI on lv_screen_active() here (or call ui_init())...
}

void loop() {
    lv_timer_handler();         // let LVGL run
    delay(5);
}
```

- **`lv_setup.begin()`** — call once in `setup()`. After it returns, LVGL is
  running and you build your UI with ordinary LVGL calls. The picture is upright
  with the USB-C port on the **right-hand edge**, just below the middle.
- **`lv_setup.begin(90)`, `begin(180)`, `begin(270)`** — turn the picture, and the
  touch with it, for a panel mounted turned. The screen is square, so it stays
  480×480 whichever way you turn it. `1`, `2` and `3` also work, meaning 90, 180
  and 270.
- **`display.setBacklight(percent)`** — screen brightness, 0 to 100. 0 turns the
  backlight off.
- **`display.setBacklightLevel(level)`** — the same from 0.0 to 1.0, in finer steps, for
  smooth fades.
- **`display.sleep()` / `display.wake()`** — turn the screen off and back on.
- **`lv_setup.halfResolution = true;`** before `lv_setup.begin()` — see
  [Half resolution](#half-resolution) below. Every example has this line, ready to
  uncomment.

Your app code only talks to LVGL. To move it to another chipguy display board, swap
in that board's `lv_setup.hpp` and `lv_conf.h`; the rest stays the same.

### Which core to run on

The ESP32 has two processor cores, numbered 0 and 1. This screen has no memory of
its own, so the ESP32 must re-send the whole picture about 42 times a second. That
work always runs on core 1.

Your program (`setup()`, `loop()` and LVGL) runs on the core chosen in **Tools ▸
Arduino Runs On**:

- **Core 0 is smoother.** LVGL draws on core 0 while core 1 sends pixels. With a
  lot moving on screen, that is about half again as many frames per second.
- **Core 1 is the safer choice for some sketches.** Keep core 1 if your sketch
  moves a lot of data through PSRAM (big images, large buffers). On core 0 that
  traffic can compete with the screen and show brief flickering bands.

Either setting works. The **Why?** button in the examples explains the same thing on
screen.

### Half resolution

Add `lv_setup.halfResolution = true;` before `lv_setup.begin()`. LVGL then draws a
240×240 picture and the board scales it up to fill the screen, smoothing the edges.
Motion and scrolling get much faster. Small text looks softer.

Use it for walk-up screens with big buttons. Keep full resolution for text people
read at length.

### Smooth scrolling

A long list normally scrolls in visible steps, because LVGL has to redraw it for every
step. The **scroll overlay** gives a list its own picture in memory, drawn ahead of time,
and the screen just shows a different part of it as your finger moves. You add one
`#include` and two calls, and your list scrolls smoothly. It needs LVGL 9.6 or
later.

Start from the **LvglScrollOverlay** example. [README-scroll.md](README-scroll.md) has
the details.

---

## Also on the board

This library only runs the screen and touch. The partner board library covers the
rest:

- **Relays** — three switches your program can flip, which stay switched through a
  crash and restart. See [the board library](https://github.com/chipguyhere/ESP32-S3-4848S040_board/blob/main/README.md#the-relays).
- **A memory card slot** — two of its wires are shared with the screen's setup wires,
  so **start the card after `lv_setup.begin()`**. See
  [README-sdcard.md](https://github.com/chipguyhere/ESP32-S3-4848S040_board/blob/main/README-sdcard.md).
- **Power** — 5 V from USB-C or a small connector. No battery and no speaker on the
  boards sold with relays. See
  [README-power.md](https://github.com/chipguyhere/ESP32-S3-4848S040_board/blob/main/README-power.md).
- **No spare pins.** Adding your own parts means borrowing pins — see
  [README-board.md](https://github.com/chipguyhere/ESP32-S3-4848S040_board/blob/main/README-board.md).

> **Don't press the BOOT button while the screen is on** (it's inside the case; the
> button in the side slot is the battery chip's, and harmless). BOOT shares a wire with the
> picture. See [the errata](https://github.com/chipguyhere/ESP32-S3-4848S040_board/blob/main/README-limitations-errata.md).

---

## Where to go next

- [README-scroll.md](README-scroll.md) — developers with a long list or page: how to make
  it scroll smoothly, and what the list must look like.
- [README-engineering.md](README-engineering.md) — engineers: how the display driver
  works inside, the measurements behind the advice above, and what was ported from
  where.
- [The board library's README](https://github.com/chipguyhere/ESP32-S3-4848S040_board) —
  everything on the board other than the screen.
- [README-limitations-errata.md](https://github.com/chipguyhere/ESP32-S3-4848S040_board/blob/main/README-limitations-errata.md)
  — anyone choosing a board: what it can't do.
- [schematic-description.md](https://github.com/chipguyhere/ESP32-S3-4848S040_board/blob/main/schematic-description.md)
  — engineers and LLMs without the drawing: the maker's schematic, part by part.

---

## License

This library is **mixed-license**:

- The original code (display driver, examples) is **MIT** — see [LICENSE](LICENSE).
- The **GT911 touch driver** (`chipguy_ESP32S3_4848S040_touch.h` / `.cpp`) is a derivative of
  [TAMC_GT911](https://github.com/tamctec/gt911-arduino) (Copyright © TAMC) under the
  **Apache License, Version 2.0** — see [LICENSE-Apache-2.0.txt](LICENSE-Apache-2.0.txt).

The panel's initialisation table and timings come from the maker's Arduino demo
(Shenzhen Jingcai / JCZN, ESP32-4848S040). `lv_conf.h` is based on LVGL's template (LVGL is
MIT-licensed).
