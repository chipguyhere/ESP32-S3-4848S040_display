# RasterSpeedometer: the same idea, plain and polished

<img src="screenshot-old.png" width="320" alt="A plain speedometer with thin lines, its needle half drawn"> <img src="screenshot-raster.png" width="320" alt="A glowing chrome speedometer at 193 mph">

## What you are looking at

Two speedometers, one after the other.

- **The first** is drawn the way many simple hobby projects do it: erase the needle, draw
  it again, and repeat. You can see it flicker. The picture above caught the needle half
  drawn. It is slowed down on purpose, so you can see it happen.
- **The second** has a chrome rim, a glowing needle and stars rushing past. It draws each
  whole picture out of sight, then shows it all at once, 28 times a second. Nothing
  flickers.

Touch the screen to skip the first one. Then slide a finger left and right to drive the
second. Let go, and after ten seconds it carries on by itself.

The speed is made up. Nothing is being measured.

## Is this a good starting point?

Start from it if you want **one beautiful gauge** that fills the screen: speed,
temperature, wind or power. For a plainer gauge, LVGL has ready-made ones that are much
easier to change. Ask your AI for one in
[LvglClaudeCodeStub](../LvglClaudeCodeStub/README.md).

The drawing code can also run **on your computer**, where it saves pictures. An AI
assistant that can run programs and view images can check its own work before you upload
anything.

Use **File ▸ Save As** first, then try:

> Read scene.h and the .ino. Don't open assets.h: it is 3 MB of picture data. Skip the old
> speedometer, and make the new one show a number I type in the Serial Monitor, using
> scene_hold_speed().

The numbers on the dial are part of a stored picture. To change them, the AI has to
change `tools/gen_assets.py` and run it again.

## The files

| File | What it is |
|---|---|
| `scene.cpp`, `scene.h` | Both speedometers. `scene_hold_speed()` sets the speed shown. |
| `assets.h` | The stored pictures, as numbers. It is huge, so tell your AI not to read it. |
| `tools/gen_assets.py` | Makes `assets.h`: the dial, the numbers and the digits. |
| `tools/host_preview.cpp` | Draws the speedometers on a computer. The top of the file says how. |
| `raster.cpp`, `raster.h` | Gets the finished pictures onto the screen. Leave them alone. |
| `tft_espi_glcdfont.h` | The blocky lettering of the first speedometer. |
| `RasterSpeedometer.ino` | Starts everything, and turns touches into speed. |

---

[All the examples](../README.md) · [Setup and board settings](../../README.md#installation) ·
[How it works, for engineers](../../README-engineering.md)
