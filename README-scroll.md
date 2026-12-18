# The scroll overlay: smooth scrolling for big LVGL lists

LVGL scrolls a list by drawing it again at the new position. On this board that takes
several panel frames: one half-width list scrolls at about 15 steps a second.

The **scroll overlay** keeps LVGL as the renderer but takes the scrolling away from it.
Each attached list gets a framebuffer of its own in PSRAM (the **ring**), about three
windows tall. While a finger drags the list, or a flick coasts, LVGL draws rows into the
ring off screen, ahead of the scroll, and the display takes the list's part of every
panel frame from the ring at the current offset. The list moves on every panel frame,
42 a second, with no tearing. When it stops, the screen is handed back to LVGL with the
list scrolled to where it stopped. The two pictures are the same pixel for pixel, so
nothing on screen changes.

**LvglScrollOverlay** is the worked example: two 120-row lists side by side, with a switch
that turns the overlay off so you can compare.

This is the developer's file. [README-engineering.md](README-engineering.md#the-scroll-overlay)
has how it works inside and the measurements.

---

## Getting started

```cpp
#include "lv_conf.h"
#include "lvgl.h"
#include "lv_setup.hpp"
#include <lv_scroll_overlay_ESP32S3_4848S040.hpp>

void setup() {
    scrollOverlay.begin();
    lv_setup.begin();               // any rotation
    lv_obj_t *list = buildMyList(); // any vertically scrollable object
    lv_obj_update_layout(lv_screen_active());
    scrollOverlay.attach(list);     // up to 4 objects
}

void loop() {
    lv_timer_handler();             // the overlay's work runs in an LVGL timer
    delay(scrollOverlay.active() ? 1 : 5);
}
```

It needs **LVGL 9.6 or later**. The rest of the library works with 9.3.

Taps on the list still reach LVGL. A press becomes a scroll only after it moves 8 pixels
up or down (`dragThreshold`). Until then LVGL sees the finger held still, so buttons
highlight and click as usual. A press on a moving list catches it. A press on a list that
has nearly stopped (`tapThroughSpeed`) stops it and is an ordinary press there. A press
that moves sideways first is left to LVGL, so a slider inside a row still works.

| Call | What it does |
|---|---|
| `scrollOverlay.begin()` | Connects to the touch input. Before or after `lv_setup.begin()`. |
| `scrollOverlay.attach(obj)` | Take over `obj`'s scrolling. Call after the UI is laid out. Allocates the ring. False if it can't (a message on `Serial` says why). |
| `scrollOverlay.detach(obj)` | Give `obj` back to LVGL for good and free its ring. Deleting `obj` does this by itself. |
| `scrollOverlay.enable(obj, on)` | `false` gives `obj` back to LVGL's own scrolling (and its own scrollbar), keeping the ring. `true` takes it again. |
| `scrollOverlay.active()` | True while the overlay is showing any list. |
| `scrollOverlay.fling(obj, pxPerSec)` | Throw the list as a finger would. Positive moves the content up. For tests and demos. |
| `scrollOverlay.takeStats()` | What it did since the last call (see [Seeing how it's doing](#seeing-how-its-doing)). |
| `scrollOverlay.selfTest(i, &us)` | Draw list `i`'s window off screen and count the pixels that differ from what LVGL drew. Should be 0. |

Tuning, any time unless noted:

| Knob | Default | What it does |
|---|---|---|
| `dragThreshold` | 8 px | How far a press moves up or down before it becomes a scroll. |
| `friction` | 0.945 | The share of a fling's speed kept each 1/42 second. Lower stops sooner. |
| `maxSpeed` | 90 px a frame | The fastest a fling may go. |
| `tapThroughSpeed` | 15 px a second | Below this, a press on a coasting list is an ordinary press. |
| `flingWindowMs` | 100 | The finger's last this-many milliseconds of movement set the fling's speed. |
| `restMs` | 90 | A finger still for this long before it lifted doesn't throw. |
| `minFlingSpeed` | 1.0 px a frame | Slower releases just stop. |
| `flingGain` | 1.0 | Multiplies the measured release speed. |
| `drawBudgetUs` | 12000 | The longest LVGL's thread draws ahead in one `lv_timer_handler()` call while a list moves. |
| `debugFling` | false | Prints each release's samples and verdict on `Serial`. |
| `marginScreens`, `minMarginRows` | 1.0, 320 | Rows kept drawn above and below the window: this many window heights, at least this many rows. Set before `attach()`. |

## What it costs

- **PSRAM:** window width × (window height + margins) × 2 bytes. A full-screen page takes
  1.4 MB, each of the example's lists about 570 KB.
- **Internal RAM:** about 18 KB for the first list, then 1–1.5 KB a list. The rows are
  drawn in the memory LVGL already draws in.
- **CPU while a list moves:** LVGL drawing rows ahead, on the core Arduino runs on. Moving
  the list itself costs a few percent of core 1.

## What it asks of the list

- **Vertical scrolling only.** Horizontal swipes are left to LVGL.
- **Full resolution, RGB565, and `lv_setup`'s default `partialRender`.** `attach()` refuses
  otherwise. Half resolution has its own way to scroll fast.
- **Nothing drawn over the list while it scrolls.** The overlay shows the list and its
  children only. A floating button on top of the list disappears while the list scrolls and
  comes back when it stops. (A popup over a *still* list works, and keeps its touches.)
- **A plain background and square corners** (`radius` 0). A rounded list's corners
  are drawn square while it scrolls. A border is fine: the overlay scrolls the area
  inside it.
- **Every row must exist as an LVGL object.** Rows created on demand from
  `LV_EVENT_SCROLL` aren't there to be drawn ahead: LVGL's scroll position, and that
  event, change only when the list stops.
- **LVGL's elastic ends, scroll snapping and scroll chaining are not reproduced.** The
  list stops hard at its ends.
- **LVGL doesn't scroll the list itself while it is attached.** Its `scrollable` flag is
  cleared (`enable(obj, false)` and `detach()` restore it), so
  `lv_obj_scroll_to_view()` on its rows does nothing.
- **Don't move or resize the list while it is moving.** It is measured again at the
  start of each scroll.
- **The scrollbar.** If the list's scrollbar was on when it was attached, LVGL's is turned
  off and the overlay draws one like it while the list scrolls. When the list is still there
  is no scrollbar. For none at all, turn it off before `attach()`.

Changes your program makes inside a moving list (a label, a pressed row) are drawn into the
ring and show at once, for rows that were on screen when the scroll began. Other rows'
changes show once the list stops and is scrolled again.

## Which core

Leave Arduino on core 1, the default, as the README's
[advice on cores](README.md#which-core-to-run-on) says. The list moves on every panel frame
on either core. On core 0 LVGL draws ahead faster, so very fast flicks wait for it less, but
it can then compete with the display for PSRAM.

On core 1, `lv_setup` also pauses LVGL while the display fetches from PSRAM
(`lv_setup.psramGate`, on by default). LVGL then draws about 15 % fewer rows ahead, which
the table below, measured before that, doesn't show.

## How fast it is

Measured with LvglScrollOverlay (two 231 × 402 lists, 120 rows each):

| | Arduino on core 0 | Arduino on core 1 |
|---|---|---|
| One list scrolled by LVGL alone | 21 steps a second | 15 |
| With the overlay, one list or both | every panel frame, 42 a second | the same |
| Rows LVGL draws ahead, a second | 11,500–12,500 | 6,900–9,100 |
| Late display chunks while scrolling | 0 | 0 |
| Hand-back, unseen | 26–53 ms | 26–45 ms |
| Off-screen rows against LVGL's own drawing | 0 pixels differ | 0 |

If a finger or a fling outruns the drawing, the list waits at the last row drawn and
catches up, rather than showing blank rows. `held` counts those frames.

The figures above were measured with synthetic touches and `fling()`. Scrolling has also been
checked by finger, at 0° and 90°, with the default settings.

## Seeing how it's doing

`takeStats()` returns, since the last call:

| Field | Meaning |
|---|---|
| `frames` | Panel frames the overlay ran. |
| `held` | Frames a list waited for rows to be drawn. |
| `late`, `dropped`, `minSlackUs` | Display chunks that missed their deadline or were skipped (should be 0), and the closest any came. |
| `takeovers`, `hotTakeovers`, `handbacks`, `tapThroughs` | Scrolls started (of those, while another list moved), finished, and presses passed through to a nearly still list. |
| `handbackMaxUs` | The longest copy of a window back into a framebuffer. |
| `rowsRendered`, `renderUs`, `drawUs` | Rows drawn into rings, the time LVGL's thread spent, and LVGL's share of it. |
| `depositUs`, `depositBytes` | The copy task's time writing them to PSRAM. |
| `dirtyRows` | Rows LVGL changed inside a moving list. |
| `ringBytes`, `fbBytes` | Where the moving windows were read from. |
| `maxPieces`, `refused` | The longest piece list for one chunk, and lists that didn't fit (should be 0). |
| `verified`, `verifyBad` | With `verifyEvery` set: chunks compared with their sources, and mismatches. |

---

## Where to go next

- Back to the [README](README.md).
- [README-engineering.md](README-engineering.md#the-scroll-overlay): how it works inside,
  and `display.setGatherFn()`, the driver feature it is built on.
