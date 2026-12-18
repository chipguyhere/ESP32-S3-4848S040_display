# RasterFireRainSnow: three moving scenes

<img src="screenshot-fire.png" width="260" alt="A campfire at night under a crescent moon"> <img src="screenshot-storm.png" width="260" alt="Lightning and rain at sunset"> <img src="screenshot-snow.png" width="260" alt="Snow falling in front of mountains">

## What you are looking at

A campfire at night, a thunderstorm at sunset, and a snowfall in the mountains. Each plays
for ten seconds, then fades into the next. Touch the screen to skip ahead.

This is not a video. The skies and mountains are stored pictures. The fire, smoke, rain,
lightning and snow are worked out fresh, 28 times a second.

## Is this a good starting point?

It is a showcase: proof of what this small board can do. Start from it if you want **a
full-screen animated picture**, such as a weather display or a mood light. For anything
with buttons and text, start from [LvglClaudeCodeStub](../LvglClaudeCodeStub/README.md).
This example doesn't use LVGL, so it has no ready-made buttons, lists or text.

One thing makes it friendlier to an AI than it looks. The drawing code can also run **on
your computer**, where it saves pictures. An AI assistant that can run programs and view
images can make a change, look at the result, and fix it before you upload anything.

Use **File ▸ Save As** first, then try:

> Read scene.h and tools/host_preview.cpp. Don't open assets.h: it is 4 MB of picture data.
> Make the snow heavier and blow it sideways. Use host_preview to render a frame 25 seconds
> in, and check how it looks before telling me it is done.

More to draw can also mean slower. After uploading, check the frame rate (`fps`) and the
`late` count in the Serial Monitor.

## The files

| File | What it is |
|---|---|
| `scene.cpp`, `scene.h` | The three scenes. **Changes to the look go here.** |
| `assets.h` | The stored pictures, as numbers. It is huge, so tell your AI not to read it. |
| `tools/gen_assets.py` | Makes `assets.h`. Change this to get different skies and mountains. |
| `tools/host_preview.cpp` | Draws the scenes on a computer. The top of the file says how. |
| `raster.cpp`, `raster.h` | Gets the finished pictures onto the screen. Leave them alone. |
| `RasterFireRainSnow.ino` | Starts everything, and watches for touches. |

---

[All the examples](../README.md) · [Setup and board settings](../../README.md#installation) ·
[How it works, for engineers](../../README-engineering.md)
