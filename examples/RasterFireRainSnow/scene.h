/*
 * scene.h - The three scenes (fire with smoke, a thunderstorm at sunset,
 * snowfall), drawn a strip at a time into the raster engine's strip buffers
 * (raster.h).
 *
 * The picture is the whole 480 x 480 panel, drawn in strips of SCENE_STRIP
 * rows, row by row, in the order the panel scans.
 *
 * Pure C++ (no Arduino, no FreeRTOS), so tools/host_preview.cpp can build it
 * on a computer and render frames to image files.
 *
 * Copyright (c) 2026 chipguyhere
 * MIT License
 */

#pragma once

#include <stdint.h>

#define SCENE_W      480
#define SCENE_H      480
#define SCENE_STRIP  8            // rows a strip
#define SCENE_STRIPS (SCENE_H / SCENE_STRIP)
#define SCENE_AUX_MAX 14720       // bytes of pictures a strip reads
#define SCENE_MIN_PERIODS 2       // panel refreshes a frame, at least (a steady rate throughout)
#define SCENE_WORKERS 2           // tasks that may draw strips at the same time

#define SCENE_PHASE_SECONDS 10.0f
#define SCENE_FADE_SECONDS  1.0f

// Copies its pictures to PSRAM.  False: not enough memory.
bool scene_init(void);

// Advance by dt seconds (one frame): scene_step(), or, to share the work
// between two tasks, scene_step_begin() and then scene_step_main() and
// scene_step_helper() at the same time (both done before any drawing).
void scene_step(float dt);
void scene_step_begin(float dt);
void scene_step_main(void);
void scene_step_helper(void);

// What strip s (0 .. SCENE_STRIPS-1, top to bottom) is made from, besides
// calculation: pictures in PSRAM.  The CPU would spend most of its time waiting
// for them, so the raster engine has DMA copy them into internal RAM
// while the strip before is being drawn.  Valid from the end of one step to
// the start of the next.
struct StripSource {
    const void *base;             // the strip as it is before drawing starts, or null
    uint32_t    baseStride;       // ... bytes from one of its rows to the next
    const void *aux;              // anything else its drawing reads, or null
    uint32_t    auxBytes;         // a multiple of 64, at most SCENE_AUX_MAX
};
void scene_strip_source(int s, StripSource &src);

// Draw strip s (any order) into dst: SCENE_STRIP rows of SCENE_W pixels,
// native RGB565.  dst already holds base; aux is the copy of aux,
// or null if there was none.
// worker (0 .. SCENE_WORKERS-1): which task; two may draw at once, but not
// while a step runs.
void scene_render_strip(int s, uint16_t *dst, const uint8_t *aux, int worker);

float scene_brightness(void);           // the fade, 0..1, for the backlight

int  scene_phase(void);                 // 0 fire, 1 storm, 2 snow
const char *scene_phase_name(void);
void scene_next_phase(void);            // fade out now and go on (Serial 'n')

// CPU cycles spent since the last call, all workers, by stage.
enum { SCENE_PROF_SKY, SCENE_PROF_GROUND, SCENE_PROF_SMOKE, SCENE_PROF_OVER,
       SCENE_PROF_STEP, SCENE_PROF_N };
void scene_take_profile(uint32_t out[SCENE_PROF_N]);
