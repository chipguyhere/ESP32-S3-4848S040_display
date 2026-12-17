/*******************************************************************************
 * ESP32-4848S040 -- RasterFireRainSnow: three animated scenes, tear-free
 *
 *   1. Fire: a campfire with rising smoke and sparks, its light flickering on
 *      the ground, under a night sky whose stars wheel slowly toward the
 *      horizon while the moon sets.
 *   2. A thunderstorm at sunset: rain splashing on wet ground that reflects
 *      the sky, lightning, and the sun setting through the clouds as the light
 *      reddens and then fades toward night.
 *   3. Snowfall, with drifting clouds and snow-capped mountains that slowly
 *      come closer.
 * Each over a ground of perspective lines creeping toward the viewer, 10
 * seconds each, fading out and into the next (the fade is the backlight).
 * Touch the screen to skip to the next scene.
 *
 * No LVGL: every frame is drawn whole, in horizontal strips, by both cores.
 * raster.h says how it gets to the screen, scene.cpp how it's drawn.  Ported
 * from the example of the same name in chipguy_ESP32-CYD-Resistive_display.
 *
 * The backdrops -- sky, mountains, clouds -- are pre-rendered by
 * tools/gen_assets.py (Python 3 with numpy and Pillow) into assets.h, which
 * is in flash.  tools/host_preview.cpp builds the scene renderer on a computer
 * and writes frames as images, to try changes without a board.
 *
 * Serial (115200): a status line every second (frame rate, late frames, and
 * where the time goes).  Type 'n' to skip to the next scene.
 *
 * Requires chipguy_ESP32-S3-4848S040_display (this library) and
 * chipguy_ESP32-S3-4848S040_board.
 *
 * Arduino IDE Board Settings:
 *   - Board: ESP32S3 Dev Module
 *   - PSRAM: OPI PSRAM
 *   - USB CDC On Boot: Disabled  (Serial is UART0: the CH340C behind the USB-C port)
 *   - Flash Size: 16MB (128Mb), Partition Scheme: 16M Flash (3MB APP/9.9MB FATFS)
 *
 * Copyright (c) 2026 chipguyhere
 * MIT License
 ******************************************************************************/

#include <chipguy_ESP32S3_4848S040_display.h>
#include <chipguy_ESP32S3_4848S040_touch.h>
#include "raster.h"
#include "scene.h"

// The panel's pixel clock.  16 MHz is a 56 Hz refresh; a frame every two
// refreshes is then 28 frames a second.  (0 is the driver's default, 12 MHz:
// 42 Hz, so 21 frames a second.)
#ifndef RASTER_PCLK_HZ
#define RASTER_PCLK_HZ  16000000
#endif

// (`board` is the board library's own global.)
ESP32S3_4848S040       display(board, 0, 0);   // framebuffers without padding, as raster.cpp needs
ESP32S3_4848S040_Touch touch(board);

// The scene's fades, on the backlight.  (The power makes them look even: the eye
// is far more sensitive to steps in dim light.)
static void backlight(void) {
    static float last = -1;
    const float b = scene_brightness();
    if (b != last) display.setBacklightLevel(powf(b, 2.2f));
    last = b;
}

void setup() {
    Serial.setTxBufferSize(1024);
    Serial.begin(115200);
    if (!display.begin(RASTER_PCLK_HZ)) {
        Serial.println("display.begin() failed");
        while (1) delay(1000);
    }
    display.setBacklight(0);
    touch.begin();
    if (!scene_init()) {
        Serial.println("scene_init() failed: out of memory");
        while (1) delay(1000);
    }
    if (!raster_start(display, backlight)) while (1) delay(1000);
    Serial.printf("Running. Free internal RAM %u, PSRAM %u\n",
                  (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                  (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    vTaskPrioritySet(nullptr, RASTER_PRIORITY + 1);   // loop() reads the touch: ahead of the drawing
}

static void print_status(uint32_t dt) {
    RasterStats s;
    raster_take_stats(s);
    uint32_t pr[SCENE_PROF_N];
    scene_take_profile(pr);
    const float k = 1.0f / (240e3f * (s.frames ? s.frames : 1));
    Serial.printf("%-5s fps %.1f (%.1f Hz / %d)  late %u  draw %.1f ms, max %.1f  dma late %u | "
                  "cpu ms/frame: sky %.1f ground %.1f smoke %.1f over %.1f step %.1f\n",
                  scene_phase_name(), s.frames * 1000.0f / dt, s.hz, s.periods,
                  (unsigned)s.late, s.drawAvgUs / 1000.0f, s.drawMaxUs / 1000.0f, (unsigned)g_bbDmaLate,
                  pr[SCENE_PROF_SKY] * k, pr[SCENE_PROF_GROUND] * k, pr[SCENE_PROF_SMOKE] * k,
                  pr[SCENE_PROF_OVER] * k, pr[SCENE_PROF_STEP] * k);
}

void loop() {
    static uint32_t last = millis(), touched = 0;
    const uint32_t now = millis();
    bool next = Serial.available() && Serial.read() == 'n';
    touch.read();
    if (touch.isTouched) {
        if (now - touched > 300) next = true;         // a new touch, not the same one
        touched = now;
    }
    if (next) scene_next_phase();
    if (now - last >= 1000) {
        print_status(now - last);
        last = now;
    }
    delay(15);
}
