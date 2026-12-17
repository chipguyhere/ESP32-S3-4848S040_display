# Extras

Material kept alongside the library for engineers. Nothing here is compiled with
the library, and a sketch never needs it.

| Item | Who it is for |
| --- | --- |
| [bench/](bench/README.md) | Anyone repeating the measurements, or porting the driver to another board: a per-core task profiler (`coreprof.h`), a rotation test that checks pixel placement and framebuffer agreement in all four rotations, and the bench scripts. They are scratch tools, written for one bench. |
| [rect_test.cpp](rect_test.cpp) | Anyone changing the dirty-rectangle math in `src/chipguy_ESP32S3_4848S040_dirtyrects.h`. It is a unit test that runs on the host computer, with no board needed. From this folder: `g++ -std=c++17 -I ../src rect_test.cpp -o rect_test && ./rect_test` |

The driver's design and measurements are in
[README-engineering.md](../README-engineering.md).
