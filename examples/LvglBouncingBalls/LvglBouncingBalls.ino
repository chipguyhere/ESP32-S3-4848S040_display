/*******************************************************************************
 * ESP32-4848S040 LVGL Bouncing Balls
 *
 * A resolution-independent demo: 1..20 circular balls bounce under gravity,
 * each a random color, re-launching to a random height on every floor bounce.
 * Two sliders at the bottom select the number of balls and the speed.
 *
 * The whole UI is laid out from the live display resolution at runtime (see
 * ui.cpp), so this sketch's ui.cpp / ui.h drop unchanged into any board whose
 * lv_setup.hpp follows the same shape, in any orientation.
 *
 * Requires the following libraries:
 *   - chipguy_ESP32-S3-4848S040_display  (display + touch, this library)
 *   - chipguy_ESP32-S3-4848S040_board   (shared I2C bus + expander; a dependency)
 *   - lvgl 9
 *
 * Arduino IDE Board Settings:
 *   - Board: ESP32S3 Dev Module
 *   - PSRAM: OPI PSRAM
 *   - USB CDC On Boot: Disabled  (Serial is UART0: the CH340C behind the USB-C port)
 *   - Flash Size: 16MB (128Mb), Partition Scheme: 16M Flash (3MB APP/9.9MB FATFS)
 *   - Arduino Runs On: Core 1 (the default)
 *
 * Copyright (c) 2025 chipguyhere
 * MIT License
 ******************************************************************************/

// The bundled lv_conf.h is based on LVGL 9.3 (LVGL 9 compatible).
#include "lv_conf.h"
#include "lvgl.h"
#include "lv_setup.hpp"

// The bouncing-balls UI lives in ui.h / ui.cpp in this sketch folder.
#include "ui.h"

void setup() {
    // Serial is UART0, the CH340C behind the USB-C port (USB CDC On Boot: Disabled).
    Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
    // Serial is the S3's USB-Serial/JTAG.  With the cable in but no serial
    // monitor open, each print would wait up to 100 ms for a reader that never
    // comes, stalling LVGL; drop the output instead.
    Serial.setTxTimeoutMs(0);
#endif

    // Initialize display, touch, and LVGL.
    // Rotation: lv_setup.begin(90), (180) or (270) turns the picture and the
    // touch for a panel mounted turned.  0 = USB-C on the right edge.
    // Half resolution: LVGL draws 240x240 and the display scales it up 2x,
    // smoothly.  Much faster motion and scrolling; small text looks softer.
    // Good for walk-up UIs with big buttons.  Uncomment to try it:
    // lv_setup.halfResolution = true;
    lv_setup.begin();
    Serial.printf("LVGL initialized with %dx%d touchscreen\n",
                   display.width(), display.height());

    // Build the bouncing-balls screen.
    ui_init();

    show_perf_label();
}

// ---- Frame rate and per-core CPU load, bottom right ----
// (LVGL's own performance monitor times its loop with lv_tick, which this
// board's lv_setup advances once per panel refresh, so it can't see CPU load.
// The display library reads each core's idle time from FreeRTOS instead.)

static volatile uint32_t g_renders = 0;
static lv_obj_t *g_perf;

static void count_render(lv_event_t *e) {
    LV_UNUSED(e);
    g_renders++;
}

static void perf_update(lv_timer_t *t) {
    LV_UNUSED(t);
    static uint32_t lastMs = 0, lastRenders = 0;
    uint32_t now = millis(), r = g_renders;
    uint32_t fps = (now != lastMs) ? (r - lastRenders) * 1000 / (now - lastMs) : 0;
    lastMs = now;
    lastRenders = r;
    lv_label_set_text_fmt(g_perf, "%u FPS | CPU %u%%,%u%%", (unsigned)fps,
                          (unsigned)(100 - cg4848_idle_percent_core0()),
                          (unsigned)(100 - cg4848_idle_percent_core1()));
}

static void show_perf_label() {
    lv_display_add_event_cb(lv_display_get_default(), count_render, LV_EVENT_RENDER_READY, NULL);
    g_perf = lv_label_create(lv_layer_top());
    lv_obj_set_style_bg_color(g_perf, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(g_perf, LV_OPA_50, 0);
    lv_obj_set_style_text_color(g_perf, lv_color_white(), 0);
    lv_obj_set_style_pad_hor(g_perf, 4, 0);
    lv_obj_set_style_pad_ver(g_perf, 2, 0);          // clear of the speed slider
    lv_obj_align(g_perf, LV_ALIGN_BOTTOM_RIGHT, 0, 0);
    lv_label_set_text(g_perf, "");
    lv_timer_create(perf_update, 1000, NULL);
}

void loop() {
    // Give loop control to LVGL.
    lv_timer_handler();
    delay(5);
}
