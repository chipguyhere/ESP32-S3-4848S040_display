# The examples: what you are looking at

This folder holds eight small, complete programs for the **ESP32-4848S040**, a square
touchscreen panel with a 4-inch, 480×480 screen. Each one runs as it is.

They are here for two reasons: to show what the screen can do, and to give you, or an AI
coding assistant, a working place to start. The wiring between your program and the
screen is already done. You describe the app you want, and the AI writes the part people
see and touch.

## Pick a starting point

**Building your own app? Use one of these two.** They put almost nothing on the screen,
on purpose. You replace it with your own.

| | |
|---|---|
| [<img src="LvglClaudeCodeStub/screenshot.png" width="200" alt="A red box and the words Hello, world!">](LvglClaudeCodeStub/README.md) | **[LvglClaudeCodeStub](LvglClaudeCodeStub/README.md)**: start here to build an app with an AI. You describe the screen in words and the AI writes it. |
| [<img src="Lvgl93SquarelineLauncher/screenshot.png" width="200" alt="A blue button marked Press me">](Lvgl93SquarelineLauncher/README.md) | **[Lvgl93SquarelineLauncher](Lvgl93SquarelineLauncher/README.md)**: start here to draw your screens with a mouse, in a program called SquareLine Studio. |

**Finished apps and demos.** Run them to see what is possible. Start from one if it is
already close to what you want.

| | |
|---|---|
| [<img src="LvglCalculator/screenshot.png" width="200" alt="A calculator with round keys">](LvglCalculator/README.md) | **[LvglCalculator](LvglCalculator/README.md)**: a working calculator. A good model for any app made of buttons. |
| [<img src="LvglScrollOverlay/screenshot.png" width="200" alt="Two lists with colored icons">](LvglScrollOverlay/README.md) | **[LvglScrollOverlay](LvglScrollOverlay/README.md)**: long lists that scroll smoothly. A good model for menus and settings. |
| [<img src="LvglBouncingBalls/screenshot.png" width="200" alt="Colored balls above two sliders">](LvglBouncingBalls/README.md) | **[LvglBouncingBalls](LvglBouncingBalls/README.md)**: simple animation, with sliders and a switch. |

**Showcases.** These draw their moving pictures without LVGL, the toolkit the others use,
to go faster. They are fun to watch, but harder to change.

| | |
|---|---|
| [<img src="RasterBouncingBalls/screenshot.png" width="200" alt="About a hundred see-through balls">](RasterBouncingBalls/README.md) | **[RasterBouncingBalls](RasterBouncingBalls/README.md)**: up to 200 see-through balls, with ordinary controls below them. |
| [<img src="RasterFireRainSnow/screenshot-fire.png" width="200" alt="A campfire at night">](RasterFireRainSnow/README.md) | **[RasterFireRainSnow](RasterFireRainSnow/README.md)**: a campfire, a thunderstorm and a snowfall. |
| [<img src="RasterSpeedometer/screenshot-raster.png" width="200" alt="A glowing speedometer">](RasterSpeedometer/README.md) | **[RasterSpeedometer](RasterSpeedometer/README.md)**: a glowing speedometer you drive with a finger. |

## Building an app with an AI

1. **Set up once.** Follow [Installation](../README.md#installation) in the main README:
   this library, its partner board library, LVGL and the Arduino IDE's board settings.
2. **Run the example unchanged.** If it works, your board and settings are good, and any
   later problem comes from a later change.
3. **Make it yours.** In the Arduino IDE, use **File ▸ Save As**. This copies the whole
   folder, so the original stays safe.
4. **Give the AI the whole folder**, not just one file. Assistants that work on
   folders, such as Claude Code, can open it directly.
5. **Describe what you want**, one step at a time. Upload it, look at it, then ask for the
   next change.

A first message might look like this:

> This is an Arduino sketch for a 480×480 touchscreen that uses LVGL 9. Read README.md and
> the .ino file first. The display and touch already work, so leave lv_setup.hpp alone.
> Replace the demo in ui.cpp with a kitchen timer: big digits in the middle, buttons for
> +1 minute and +5 minutes, and a Start/Stop button.

Some tips:

- **Say what it is for.** "Read from across the room" or "used with wet hands" helps the AI
  choose sizes and colors.
- **If it won't build, paste the whole error message** to the AI.
- **If it looks wrong, send a photo** of the screen, if your assistant accepts pictures.
- **The board does more than show pictures.** For the relays (switches your program can
  flip) and the memory card, point the AI at
  [the board library](https://github.com/chipguyhere/ESP32-S3-4848S040_board).

## What the files are

| File | What it is | Change it? |
|---|---|---|
| `README.md`, `screenshot*.png` | The explanation and pictures. Your program doesn't use them. | Replace them with your own, or delete them |
| *name*`.ino` | The main program: starts the screen, then keeps it running | Yes, for things other than the screen design |
| `ui.cpp`, `ui.h` | What is on the screen, and what happens when it is touched | **Yes, this is your app** |
| `lv_conf.h` | LVGL's settings, such as which text sizes are included | Sometimes |
| `lv_setup.hpp` | Connects LVGL to this screen | Leave it alone |

**LVGL** is the free toolkit most of these examples use to draw buttons, text, sliders and
lists. AI assistants usually know it well. Tell yours it is LVGL **version 9**, because
older versions used different names for many things.

A few examples are arranged differently. Each one's README says how.

## About the pictures

These are real 480×480 output, not mock-ups. Most were copied from a board's memory while
the example ran. The pictures of RasterFireRainSnow and RasterSpeedometer were made on a
computer, by the same drawing code that runs on the board.
