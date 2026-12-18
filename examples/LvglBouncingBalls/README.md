# LvglBouncingBalls: animation the simple way

<img src="screenshot.png" width="360" alt="Ten colored balls in the air above two sliders and a switch">

## What you are looking at

Balls that fall, bounce and fly back up. The top slider sets how many there are, from 1 to
20. The other sets how fast they move. The switch changes them from round to square.

The small print at the bottom right is for the curious: how many pictures a second the
screen is drawing (FPS), and how busy each of the chip's two processors is.

## Is this a good starting point?

Yes, for an app where **a few things move around**: a simple game, a fish tank, a
screensaver. It is also a good example of sliders and a switch that change something right
away.

Use **File ▸ Save As** first, then try asking your AI for changes such as:

> Turn this into a game. Tapping a ball pops it and scores a point. Show the score at the
> top, and start again with one more ball when they are all gone.

Small moving things are easy for this screen. Moving or fading large areas is slower. If
you need much more motion, look at
[RasterBouncingBalls](../RasterBouncingBalls/README.md).

## The files

| File | What it is |
|---|---|
| `ui.cpp` | The balls, the sliders and the switch. `tick_cb()` moves the balls and `ui_init()` builds the screen. |
| `ui.h` | A short list of what `ui.cpp` offers to the rest of the program. |
| `LvglBouncingBalls.ino` | Starts the screen, and adds the small print. You can delete that part in your own app. |
| `lv_conf.h` | LVGL's settings. |
| `lv_setup.hpp` | Connects LVGL to this screen. Leave it alone. |

---

[All the examples](../README.md) · [Setup and board settings](../../README.md#installation)
