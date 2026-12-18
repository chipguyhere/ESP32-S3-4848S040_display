# Lvgl93SquarelineLauncher: draw your screens with a mouse

<img src="screenshot.png" width="360" alt="A blue button marked Press me, with Touched: 3 at the bottom">

## What you are looking at

One button, and a line of text that counts how many times you press it.

This small screen stands in for one you design yourself in
[SquareLine Studio](https://squareline.io/), a separate program where you drag buttons,
text and pictures into place. It then writes the code for the screen, and this example
runs that code on the board.

Choose this one if you would rather draw your app than describe it. To describe it to an
AI in words, start from [LvglClaudeCodeStub](../LvglClaudeCodeStub/README.md) instead.

## Make it your own

1. Upload it unchanged and press the button.
2. Use **File ▸ Save As** to make your own copy.
3. In SquareLine Studio, make a project that is **480×480**, with **16-bit** color and no
   rotation.
4. Design your screens, then export the UI files.
5. Replace everything in your copy's `src` folder with the exported files, and upload.

## Where an AI fits in

SquareLine Studio makes the screens. An AI can write what happens behind them:

> The files in src/ were exported from SquareLine Studio, so don't edit the screen files.
> In the .ino, make ui_StatusLabel show the number of minutes since the board started.

Ask the AI to keep its work in the `.ino`. The next export replaces the screen files, and
any changes made to them by hand are lost.

## The files

| File | What it is |
|---|---|
| `src/` | The exported screens. `ui_Screen1.c` is the screen in the picture. |
| `src/ui_events.c` | What happens when the button is pressed. Keep a copy of your changes before you replace the folder. |
| `Lvgl93SquarelineLauncher.ino` | Starts the screen and shows the design. **Your own code goes here.** |
| `lv_conf.h` | LVGL's settings. If your design uses a text size that isn't turned on, turn it on here. |
| `lv_setup.hpp` | Connects LVGL to this screen. Leave it alone. |

---

[All the examples](../README.md) · [Setup and board settings](../../README.md#installation)
