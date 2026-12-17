# Bench tools

These are the measurement tools from the 7-7B's 2026-10-27 tuning session, carried over
through the YC-SM43P and 8048S070 ports. They are not compiled with the library, and
they are kept so that later work, or a port to another board, can repeat the
measurements. They are scratch tools: each script assumes it runs from a working folder
that holds the sketch copies it names.

On the ESP32-4848S040 the console is UART0 through a CH340C with the usual DTR/RTS
auto-reset. **Opening the port with pyserial's defaults (DTR and RTS asserted) holds the
board where nothing prints**; `run.py` clears DTR and pulses RTS to reset it after
opening, and any other script must do the same.

| File | What it is |
| --- | --- |
| `patch.py` | `python3 patch.py <copy>/<copy>.ino <copy>/ui.cpp` turns a copy of `examples/LvglBouncingBalls` into the rotation test sketch: rotation read from NVS (`rot N` saves it and restarts), a red marker at logical (100, 50), `STAT` lines every 2 s (late fills, panel frames, renders, per-core CPU), and the serial commands `n <balls>`, `still`, `go` and `check`. |
| `run.py` | `python3 run.py <workdir> [port]` — the 4848S040 runner. Expects `<workdir>/bench/Balls0`, `Balls1` (patched copies) and `build-0`, `build-1` (made with `arduino-cli compile --build-path ... --fqbn esp32:esp32:esp32s3:PSRAM=opi,FlashSize=16M,PartitionScheme=app3M_fat9M_16MB,LoopCore=N`). For each LoopCore it flashes, runs all four rotations at 5 and 20 balls with the marker and framebuffer check, and on core 0 soaks 5 minutes at 20 balls counting late fills and crash lines. |
| `rot_patch.py`, `rottest.sh`, `bench2.sh` | The 7-7B / YC-SM43P versions of the same test, kept for reference. |
| `coreprof.h` | Per-core sampling profiler. A 2 kHz gptimer interrupt records the task running on each core; call `cp_start()` once and `cp_report()` every few seconds, and it prints e.g. `core1: loopTask 33% s040_bbfill 31% lv_copy 18% IDLE1 6%`. Include it in a sketch. |
| `ser.py` | Minimal serial helper. Use `ser.py reset <secs> [cmd...]` or `ser.py <secs> [cmd...]`. |

The numbers these produced, and what they mean, are in
[README-engineering.md](../../README-engineering.md).
