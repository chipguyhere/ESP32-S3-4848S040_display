# LvglCalculator: a complete, working app

<img src="screenshot.png" width="360" alt="A dark calculator showing 1,234.5, with round gray and orange keys">

## What you are looking at

A calculator you can really use. Tap the keys to add, subtract, multiply, divide and work
out percentages. The arrow key at the top left erases the last digit.

It shows what a small finished app looks like: a tidy screen, buttons that react, and some
thinking going on behind them.

## Is this a good starting point?

Yes, if your app is mostly **a grid of buttons with a readout**: a keypad, a remote
control, a scoreboard, an order pad. For anything else, start from
[LvglClaudeCodeStub](../LvglClaudeCodeStub/README.md).

Use **File ▸ Save As** first, then try asking your AI for changes such as:

> Turn this calculator into a tip calculator. Keep the number keys. Replace the orange
> column with 15%, 18%, 20% and Split buttons, and show the tip and the total at the top.

> Change the colors to a light theme, and make the keys rounded squares.

## The files

| File | What it is |
|---|---|
| `ui.cpp` | The whole calculator. `KEYS` is the table of buttons, `on_key()` decides what each one does, and `build_keypad()` places them on the screen. |
| `ui.h` | A short list of what `ui.cpp` offers to the rest of the program. |
| `LvglCalculator.ino` | Starts the screen, then keeps things running. |
| `lv_conf.h` | LVGL's settings. This one has many text sizes turned on. |
| `lv_setup.hpp` | Connects LVGL to this screen. Leave it alone. |

The layout is worked out from the size of the screen instead of fixed numbers, so the same
`ui.cpp` also fits screens of other sizes.

---

[All the examples](../README.md) · [Setup and board settings](../../README.md#installation)
