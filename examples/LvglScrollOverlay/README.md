# LvglScrollOverlay: long lists that scroll smoothly

<img src="screenshot.png" width="360" alt="Two lists with colored icons. The top line says Tapped: Right row 6">

## What you are looking at

Two lists of 120 rows each. Drag them, flick them, or tap a row and its name appears at the
top.

Now turn off the switch at the top right and drag again. That is how lists normally scroll
on this screen: in visible steps. With the switch on, the library draws the rows ahead of
time, so the list keeps up with your finger.

## Is this a good starting point?

Yes, for any app built around **a long list**: a settings menu, a song list, a schedule, a
log of messages.

Use **File ▸ Save As** first, then try asking your AI for changes such as:

> Make this one full-width list of songs, with the title and the artist on each row. Tapping
> a row highlights it and shows it as "Now playing" at the top. Keep using scrollOverlay,
> and read README-scroll.md in the chipguy_ESP32-S3-4848S040_display library first.

Two things to know:

- **It needs LVGL 9.6 or later.** The other LVGL examples work with 9.3.
- **The list has to follow some rules**, such as square corners.
  [README-scroll.md](../../README-scroll.md) lists them. Have your AI read it before it
  changes how the list looks.

## The files

| File | What it is |
|---|---|
| `LvglScrollOverlay.ino` | The whole app. There is no `ui.cpp` here. `makeList()` builds a list, `rowClicked()` runs when a row is tapped, and `buildUi()` puts the screen together. |
| `lv_conf.h` | LVGL's settings. |
| `lv_setup.hpp` | Connects LVGL to this screen. Leave it alone. |

The end of the `.ino` has test commands you can type in the Serial Monitor. Your own app
doesn't need them.

---

[All the examples](../README.md) · [Setup and board settings](../../README.md#installation) ·
[How to use the scroll overlay](../../README-scroll.md)
