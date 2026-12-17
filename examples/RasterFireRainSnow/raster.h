/*
 * raster.h - The raster engine: draws the whole 480 x 480 screen in horizontal
 * strips, many times a second, without tearing and without LVGL.
 *
 *   - The picture is drawn in strips of a few rows, each in a small buffer of
 *     fast internal RAM: scene_render_strip() (scene.cpp).  Two tasks, one
 *     per core, each take the next undrawn strip, so a busy part of the
 *     picture doesn't leave one core idle.
 *   - Pictures a strip needs (they live in PSRAM) are fetched into internal RAM
 *     by DMA while the strip before it is being drawn, so the CPU never
 *     waits for PSRAM: scene_strip_source().
 *   - A finished strip is copied by DMA into a framebuffer in PSRAM that isn't
 *     on screen.  No CPU time, and the strips may land in any order.
 *   - When the last one has landed, the display switches to that framebuffer
 *     at the start of its next refresh, so a half-drawn frame is never seen.
 *
 * The CYD version of this (chipguy_ESP32-CYD-Resistive_display) has no
 * framebuffer: it sends each strip straight to the panel, racing its scan.
 * That works there because the CYD's panel has a memory of its own, so
 * a frame can be sent once and shown for two refreshes.  This panel has none:
 * whatever feeds it must supply every refresh, about 42 a second, and
 * these pictures take longer than one refresh to draw.  The framebuffers
 * are the memory the panel lacks.  (For something light enough to draw at every
 * refresh, see RasterBouncingBalls and display.setRasterRows().)
 *
 * Frames are shown at a steady rate: one every N refreshes.  N is
 * SCENE_MIN_PERIODS, or more if the drawing takes longer than that.
 *
 * This file and raster.cpp are the same in RasterFireRainSnow and
 * RasterSpeedometer.
 *
 * Copyright (c) 2026 chipguyhere
 * MIT License
 */

#pragma once

#include <Arduino.h>
#include <chipguy_ESP32S3_4848S040_display.h>

// After display.begin() and scene_init().  The display must have been made
// without padding: ESP32S3_4848S040 display(board, 0, 0).  onFrame, if given,
// is called once a frame, between the scene's step and its drawing (for the
// backlight).  Returns false, having printed why, if memory runs out.
bool raster_start(ESP32S3_4848S040 &display, void (*onFrame)(void) = nullptr);

// The render tasks' priority.  Anything that must stay responsive while they
// draw (touch) needs a higher one.
#define RASTER_PRIORITY 5

struct RasterStats {
    uint32_t frames;       // shown since the last call
    uint32_t late;         // of those, shown a refresh or more after they were due
    int      periods;      // refreshes a frame, now
    float    hz;           // the panel's refresh rate
    uint32_t drawAvgUs;    // time to draw a frame, until its last strip landed
    uint32_t drawMaxUs;
};
void raster_take_stats(RasterStats &s);
