# LvglClaudeCodeStub: start here to build an app with an AI

<img src="screenshot.png" width="360" alt="A red box marked RED, with the words Hello, world! below it">

## What you are looking at

An almost empty app. A box changes between red, green and blue once a second, and
"Hello, world!" follows your finger.

It looks plain because it is meant to be replaced. The hard part, getting the screen and
touch working, is already done. What is left is a blank page for your own app.

The demo also checks your board. If the box matches the color it names and the words stay
under your finger, everything is working.

## Make it your own

1. Upload it unchanged and try the two checks above.
2. Use **File ▸ Save As** to make your own copy.
3. Give the copied folder to your AI assistant and say what you want.

> Read README.md, the .ino and ui.cpp. Replace the demo in ui_init() with a light switch
> panel: three large buttons named Kitchen, Porch and Garage, each lighting up when it is
> on. Leave lv_setup.hpp alone.

Other ideas to try: a kitchen timer, a score keeper, a chore chart, a quiz game.

## The files

| File | What it is |
|---|---|
| `ui.cpp` | **Your app goes here.** `ui_init()` runs once and builds the screen. |
| `ui.h` | A short list of what `ui.cpp` offers to the rest of the program. |
| `LvglClaudeCodeStub.ino` | Starts the screen, calls `ui_init()`, then keeps things running. |
| `lv_conf.h` | LVGL's settings. Text comes in sizes 14, 20 and 28; turn on others here. |
| `lv_setup.hpp` | Connects LVGL to this screen. Leave it alone. |

## Tell your AI

- The screen is 480×480, and the program uses LVGL version 9.
- Everything you see is built in `ui_init()`. Screen changes must be made from `loop()` or
  from LVGL's own timers and events, not from another task.
- Don't use long `delay()` calls. The screen freezes while they wait.

---

[All the examples](../README.md) · [Setup and board settings](../../README.md#installation) ·
[LVGL's documentation](https://docs.lvgl.io/)
