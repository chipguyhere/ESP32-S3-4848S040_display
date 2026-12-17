/*******************************************************************************
 * ESP32-4848S040 LVGL Scroll Overlay
 *
 * Two long LVGL lists side by side that scroll at the panel's full refresh
 * rate, about 42 steps a second, without tearing, however much is in them.
 * LVGL still draws every row; the scroll overlay gives each list a framebuffer
 * of its own, has LVGL draw rows into it ahead of the scroll, and moves the
 * list by sending a different part of it to the panel.  See README-scroll.md.
 *
 * Drag either list, flick it, catch it, tap a row: the tap shows at the top.
 * The switch at the top right turns the overlay off for both lists, so you can
 * feel what LVGL's own scrolling is like.
 *
 * Serial (115200): f / F fling the left / right list up, g / G down, t checks
 * the off-screen drawing against LVGL's, o switches the overlay off and on,
 * u updates a label ten times a second (LVGL drawing elsewhere during a
 * scroll), v checks what reaches the panel against the buffers it came from,
 * d prints each release's fling decision, ? help.  While a list moves, it
 * prints once a second how the overlay is keeping up.
 *
 * Requires the following libraries:
 *   - chipguy_ESP32-S3-4848S040_display  (display + touch, this library)
 *   - chipguy_ESP32-S3-4848S040_board    (shared I2C bus; a dependency)
 *   - lvgl 9.6 or later
 *
 * Arduino IDE Board Settings:
 *   - Board: ESP32S3 Dev Module
 *   - PSRAM: OPI PSRAM
 *   - USB CDC On Boot: Disabled  (Serial is UART0: the CH340C behind the USB-C port)
 *   - Flash Size: 16MB (128Mb), Partition Scheme: 16M Flash (3MB APP/9.9MB FATFS)
 *   - Arduino Runs On: Core 0 or Core 1.  The lists move equally smoothly; on
 *     core 0 LVGL draws ahead faster, so very fast flicks don't wait for it.
 *
 * Copyright (c) 2026 chipguyhere
 * MIT License
 ******************************************************************************/

#include "lv_conf.h"
#include "lvgl.h"
#include "lv_setup.hpp"
#include <lv_scroll_overlay_ESP32S3_4848S040.hpp>

#define ROWS_PER_LIST 120
#ifndef ROTATION
#define ROTATION 0                 // 0, 90, 180 or 270
#endif

static lv_obj_t *g_lists[2];
static lv_obj_t *g_status, *g_switch;
static bool g_ticker = false;      // 'u': update a label 10 times a second

static void rowClicked(lv_event_t *e) {
    lv_obj_t *row = (lv_obj_t *)lv_event_get_current_target(e);
    lv_label_set_text_fmt(g_status, "Tapped: %s", lv_label_get_text(lv_obj_get_child(row, 1)));
}

static void setOverlay(bool on) {
    for (lv_obj_t *l : g_lists) scrollOverlay.enable(l, on);
    lv_label_set_text(g_status, on ? "Overlay on: drag, flick or tap" : "Overlay off: LVGL scrolls");
    Serial.printf("overlay %s\n", on ? "on" : "off");
}

static void switchChanged(lv_event_t *e) {
    LV_UNUSED(e);
    setOverlay(lv_obj_has_state(g_switch, LV_STATE_CHECKED));
}

// A list built as a flex column: section headings, and rows of an icon and a
// label that highlight while pressed.
static lv_obj_t *makeList(int x, int y, int w, int h, const char *side) {
    static const char *icons[] = { LV_SYMBOL_AUDIO, LV_SYMBOL_IMAGE, LV_SYMBOL_WIFI, LV_SYMBOL_GPS,
                                   LV_SYMBOL_BELL, LV_SYMBOL_FILE, LV_SYMBOL_HOME, LV_SYMBOL_SETTINGS,
                                   LV_SYMBOL_EYE_OPEN, LV_SYMBOL_BLUETOOTH, LV_SYMBOL_CALL, LV_SYMBOL_DRIVE };
    static lv_style_t row, rowPressed, heading;
    static bool styled = false;
    if (!styled) {
        styled = true;
        lv_style_init(&row);
        lv_style_set_bg_opa(&row, LV_OPA_COVER);
        lv_style_set_bg_color(&row, lv_color_white());
        lv_style_set_border_side(&row, LV_BORDER_SIDE_BOTTOM);
        lv_style_set_border_width(&row, 1);
        lv_style_set_border_color(&row, lv_color_hex(0xD8DCE4));
        lv_style_set_pad_hor(&row, 12);
        lv_style_set_text_font(&row, &lv_font_montserrat_20);
        lv_style_init(&rowPressed);
        lv_style_set_bg_color(&rowPressed, lv_color_hex(0xD0E4FF));
        lv_style_init(&heading);
        lv_style_set_bg_opa(&heading, LV_OPA_COVER);
        lv_style_set_bg_color(&heading, lv_color_hex(0xEEF0F4));
        lv_style_set_text_color(&heading, lv_color_hex(0x5A6270));
        lv_style_set_text_font(&heading, &lv_font_montserrat_14);
        lv_style_set_pad_hor(&heading, 12);
        lv_style_set_pad_ver(&heading, 6);
    }

    lv_obj_t *list = lv_obj_create(lv_screen_active());
    lv_obj_set_pos(list, x, y);
    lv_obj_set_size(list, w, h);
    lv_obj_set_style_radius(list, 0, 0);               // the overlay draws corners square
    lv_obj_set_style_pad_all(list, 0, 0);
    lv_obj_set_style_pad_row(list, 0, 0);
    lv_obj_set_flex_flow(list, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_scroll_dir(list, LV_DIR_VER);
    for (int i = 0; i < ROWS_PER_LIST; i++) {
        if (i % 20 == 0) {
            lv_obj_t *head = lv_label_create(list);
            lv_obj_remove_style_all(head);
            lv_obj_add_style(head, &heading, 0);
            lv_obj_set_size(head, LV_PCT(100), 28);
            lv_label_set_text_fmt(head, "%s section %d", side, i / 20 + 1);
        }
        lv_obj_t *r = lv_obj_create(list);
        lv_obj_remove_style_all(r);
        lv_obj_add_style(r, &row, 0);
        lv_obj_add_style(r, &rowPressed, LV_STATE_PRESSED);
        // A fixed height and aligned children lay out much faster than
        // LV_SIZE_CONTENT and a nested flex row.
        lv_obj_set_size(r, LV_PCT(100), 52);
        lv_obj_set_scrollable(r, false);
        lv_obj_set_clickable(r, true);
        lv_obj_t *ic = lv_label_create(r);
        lv_label_set_text(ic, icons[i % 12]);
        lv_obj_set_style_text_color(ic, lv_palette_main((lv_palette_t)(i % 19)), 0);
        lv_obj_align(ic, LV_ALIGN_LEFT_MID, 0, 0);
        lv_obj_t *t = lv_label_create(r);
        lv_label_set_text_fmt(t, "%s row %d", side, i);
        lv_obj_align(t, LV_ALIGN_LEFT_MID, 34, 0);
        lv_obj_add_event_cb(r, rowClicked, LV_EVENT_CLICKED, nullptr);
    }
    return list;
}

static void buildUi() {
    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_scrollable(scr, false);
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x20242C), 0);

    lv_obj_t *title = lv_label_create(scr);
    lv_label_set_text(title, "Scroll overlay");
    lv_obj_set_style_text_color(title, lv_color_white(), 0);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_28, 0);
    lv_obj_set_pos(title, 12, 8);

    g_status = lv_label_create(scr);
    lv_label_set_text(g_status, "Overlay on: drag, flick or tap");
    lv_obj_set_style_text_color(g_status, lv_color_hex(0xB0B8C8), 0);
    lv_obj_set_style_text_font(g_status, &lv_font_montserrat_14, 0);
    lv_obj_set_pos(g_status, 12, 46);

    g_switch = lv_switch_create(scr);
    lv_obj_add_state(g_switch, LV_STATE_CHECKED);
    lv_obj_align(g_switch, LV_ALIGN_TOP_RIGHT, -12, 18);
    lv_obj_add_event_cb(g_switch, switchChanged, LV_EVENT_VALUE_CHANGED, nullptr);

    const int W = lv_display_get_horizontal_resolution(NULL), H = lv_display_get_vertical_resolution(NULL);
    const int w = (W - 18) / 2;
    g_lists[0] = makeList(6, 72, w, H - 72 - 6, "Left");
    g_lists[1] = makeList(12 + w, 72, w, H - 72 - 6, "Right");
}

static void printHelp() {
    Serial.println("f/F fling left/right up, g/G down, t self-test, o overlay on/off, u update a label 10x/s, "
                   "v verify the panel's rows, d print fling decisions, ? help");
}

void setup() {
    // Serial is UART0, the CH340C behind the USB-C port (USB CDC On Boot: Disabled).
    Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
    Serial.setTxTimeoutMs(0);      // native USB: don't wait for a reader that isn't there
#endif

    scrollOverlay.begin();
    lv_setup.begin(ROTATION);
    buildUi();
    lv_obj_update_layout(lv_screen_active());
    for (lv_obj_t *l : g_lists)
        if (!scrollOverlay.attach(l)) Serial.println("attach failed");
    Serial.printf("LvglScrollOverlay ready: rotation %d, Arduino on core %d; free: internal RAM %u, PSRAM %u\n",
                  ROTATION, (int)xPortGetCoreID(), (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                  (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    printHelp();
}

// Once a second while a list moves: how the overlay is keeping up.
static void report() {
    static uint32_t last = 0;
    static bool wasActive = false;
    if (millis() - last < 1000) return;
    last = millis();
    const bool act = scrollOverlay.active();
    if (act || wasActive) {
        auto s = scrollOverlay.takeStats();
        const uint64_t g = (uint64_t)s.ringBytes + s.fbBytes;
        Serial.printf("overlay: %u frames, held %u, late %u, dropped %u, min slack %d us | drew %u rows (%u rows/s, LVGL %u%%) | "
                      "from ring %u%% | takeovers %u, handbacks %u (max %u us) | redrawn %u, pieces %u, refused %u",
                      (unsigned)s.frames, (unsigned)s.held, (unsigned)s.late, (unsigned)s.dropped, (int)s.minSlackUs,
                      (unsigned)s.rowsRendered,
                      s.renderUs ? (unsigned)((uint64_t)s.rowsRendered * 1000000 / s.renderUs) : 0,
                      s.renderUs ? (unsigned)((uint64_t)s.drawUs * 100 / s.renderUs) : 0,
                      g ? (unsigned)(s.ringBytes * 100ull / g) : 0, (unsigned)s.takeovers, (unsigned)s.handbacks,
                      (unsigned)s.handbackMaxUs, (unsigned)s.dirtyRows, (unsigned)s.maxPieces, (unsigned)s.refused);
        if (s.verified) Serial.printf(" | verified %u chunks, %u bad", (unsigned)s.verified, (unsigned)s.verifyBad);
        Serial.printf(" | CPU %u%%,%u%%\n", (unsigned)(100 - cg4848_idle_percent_core0()),
                      (unsigned)(100 - cg4848_idle_percent_core1()));
    }
    wasActive = act;
}

void loop() {
    lv_timer_handler();

    if (Serial.available()) {
        switch (Serial.read()) {
        case 'f': scrollOverlay.fling(g_lists[0], 3000); break;
        case 'F': scrollOverlay.fling(g_lists[1], 3000); break;
        case 'g': scrollOverlay.fling(g_lists[0], -3000); break;
        case 'G': scrollOverlay.fling(g_lists[1], -3000); break;
        case 't':
            for (int i = 0; i < 2; i++) {
                uint32_t us = 0, d = scrollOverlay.selfTest(i, &us);
                Serial.printf("list %d: window drawn off screen in %u us, %d pixels differ from LVGL's\n",
                              i, (unsigned)us, (int)d);
            }
            break;
        case 'o': {
            const bool on = !lv_obj_has_state(g_switch, LV_STATE_CHECKED);
            if (on) lv_obj_add_state(g_switch, LV_STATE_CHECKED);
            else lv_obj_remove_state(g_switch, LV_STATE_CHECKED);
            setOverlay(on);
            break;
        }
        case 'u': g_ticker = !g_ticker; Serial.printf("ticker %s\n", g_ticker ? "on" : "off"); break;
        case 'v':
            scrollOverlay.verifyEvery = scrollOverlay.verifyEvery ? 0 : 7;
            Serial.printf("verify %s\n", scrollOverlay.verifyEvery ? "on (costs time: expect late chunks)" : "off");
            break;
        case 'd':
            scrollOverlay.debugFling = !scrollOverlay.debugFling;
            Serial.printf("fling debug %s\n", scrollOverlay.debugFling ? "on" : "off");
            break;
        case '?': printHelp(); break;
        }
    }

    static uint32_t lastTick = 0;
    if (g_ticker && millis() - lastTick >= 100) {
        lastTick = millis();
        lv_label_set_text_fmt(g_status, "Uptime %u.%u s", (unsigned)(millis() / 1000), (unsigned)(millis() / 100 % 10));
    }

    report();
    delay(scrollOverlay.active() ? 1 : 5);
}
