# RasterBouncingBalls: as much motion as the screen can show

<img src="screenshot.png" width="360" alt="About a hundred see-through colored balls above a strip of controls">

## What you are looking at

A hundred see-through balls, all moving at once. The sliders set how many there are, up to
200, and how fast they go. The switch makes them solid or see-through.

Every time the screen refreshes, about 42 times a second, all the balls have moved. The
trick is that the balls skip LVGL, the toolkit that draws the buttons in the other
examples. The program works out the balls' pixels itself, just before they reach the
screen. Only the strip of controls at the bottom is LVGL.

The small print at the bottom right shows the speed, how busy the chip's two processors
are, and how long the drawing takes.

## Is this a good starting point?

Only if you need **a lot of motion**, such as an arcade game or a music visualizer. The
drawing has to be finished on time, every time, or the picture glitches. That makes it
much harder to change than the LVGL examples, for you and for an AI.

Try [LvglBouncingBalls](../LvglBouncingBalls/README.md) first. Come here if it isn't fast
enough.

If you do use it, use **File ▸ Save As** first and ask for small changes, one at a time:

> Read balls.h and balls.cpp first. Change the background from a blue fade to a sunset,
> orange at the bottom and purple at the top. Don't make the drawing any slower: check the
> "chunk drawn in" and "late" numbers on the screen afterward.

"Late" should stay at 0.

## The files

| File | What it is |
|---|---|
| `balls.cpp`, `balls.h` | The balls: how they move, and how their pixels are made. |
| `RasterBouncingBalls.ino` | Starts the screen and builds the strip of controls. |
| `lv_conf.h` | LVGL's settings. |
| `lv_setup.hpp` | Connects LVGL to this screen. Leave it alone. |

---

[All the examples](../README.md) · [Setup and board settings](../../README.md#installation) ·
[How it works, for engineers](../../README-engineering.md)
