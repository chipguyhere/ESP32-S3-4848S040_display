/*******************************************************************************
 * ESP32-4848S040 -- RasterSpeedometer: the old way and the raster way
 *
 *   1. The old way: a speedometer drawn the way a typical TFT_eSPI sketch
 *      draws one -- its 5 x 7 font (copied from TFT_eSPI, which isn't
 *      needed), one-pixel lines, and a needle and number that are erased
 *      and drawn again in front of you.  The painting is slowed down so you
 *      can see it happen.  It struggles up to about 60 mph.
 *   2. The raster way: a chrome-and-glass speedometer over a warp-speed
 *      starfield.  The needle moves smoothly, with a shadow and a glow; the
 *      LED arc and the sector behind the needle light up, with a reflection
 *      sliding along; numbers light up and swell as the speed reaches them;
 *      a glint crosses the glass at each gear change.  It runs through six
 *      gears past 200 mph, then swings between 0 and 220 mph from then on.
 * Each fades in and out on the backlight.
 *
 * Touch the screen during the old one to skip it.  After that, touch drives
 * the raster speedometer: left to right across the screen is 0 to 225 mph (a
 * margin each side, so neither end needs the very edge).  Everything follows
 * the speed, up to a jump to warp at the very top, and it stays where you leave
 * it.  After RESUME_AFTER_S seconds without a touch it carries on from that
 * speed.  (This board has no button to spare: BOOT shares its pin with the
 * picture.)
 *
 * No LVGL: every frame is drawn whole, in horizontal strips, by both cores.
 * raster.h says how it gets to the screen, scene.cpp how it's drawn.  Ported
 * from the example of the same name in chipguy_ESP32-CYD-Resistive_display.
 *
 * The dial, hub, digits and the map of what the speed lights are
 * pre-rendered by tools/gen_assets.py (Python 3 with numpy and Pillow) into
 * assets.h.  tools/host_preview.cpp builds the drawing code on a computer and
 * writes frames as images.
 *
 * Serial (115200): a status line every second (frame rate, late frames, and
 * where the time goes).  Type 'n' to go to the other speedometer.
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
 * Fonts: TFT_eSPI's font 1 is the Adafruit_GFX 5 x 7 font (BSD licence, see
 * tft_espi_glcdfont.h).  The raster digits are Source Code Pro (SIL Open
 * Font License 1.1).
 *
 * Copyright (c) 2026 chipguyhere
 * MIT License
 ******************************************************************************/

#include <chipguy_ESP32S3_4848S040_display.h>
#include <chipguy_ESP32S3_4848S040_touch.h>
#include "raster.h"
#include "scene.h"

#define TOUCH_MARGIN    0.08f   // of the width, each side: 0 and full speed without reaching the very edge
#define RESUME_AFTER_S  10      // seconds without a touch until the run carries on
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

// Touch: across the picture is 0 to full speed, left to right, with a margin
// each side.  The speed holds where the finger leaves it.
static void poll_touch(uint32_t now) {
    static bool     down = false;
    static uint32_t lastMs = 0;
    touch.read();
    if (touch.isTouched) {
        const float m = TOUCH_MARGIN * SCENE_W;
        scene_hold_speed((touch.points[0].x - m) / (SCENE_W - 1 - 2 * m) * scene_hold_max());
        down = true;
        lastMs = now;
    } else if (down && now - lastMs > 60) {           // (not just a reading with nothing new)
        down = false;
        scene_hold_lifted();
    } else if (!down && scene_holding() && now - lastMs > RESUME_AFTER_S * 1000) {
        lastMs = now;
        scene_resume();
    }
}

static void print_status(uint32_t dt) {
    RasterStats s;
    raster_take_stats(s);
    uint32_t pr[SCENE_PROF_N];
    scene_take_profile(pr);
    const float k = 1.0f / (240e3f * (s.frames ? s.frames : 1));
    Serial.printf("%-4s %3.0f mph  fps %.1f (%.1f Hz / %d)  late %u  draw %.1f ms, max %.1f  dma late %u | "
                  "cpu ms/frame: base %.1f stars %.1f light %.1f numbers %.1f needle %.1f text %.1f step %.1f\n",
                  scene_phase_name(), scene_speed_mph(), s.frames * 1000.0f / dt, s.hz, s.periods,
                  (unsigned)s.late, s.drawAvgUs / 1000.0f, s.drawMaxUs / 1000.0f, (unsigned)g_bbDmaLate,
                  pr[SCENE_PROF_BASE] * k, pr[SCENE_PROF_STARS] * k, pr[SCENE_PROF_LIGHT] * k,
                  pr[SCENE_PROF_NUMBERS] * k, pr[SCENE_PROF_NEEDLE] * k, pr[SCENE_PROF_TEXT] * k,
                  pr[SCENE_PROF_STEP] * k);
}

void loop() {
    static uint32_t last = millis();
    const uint32_t now = millis();
    if (Serial.available() && Serial.read() == 'n') scene_next_phase();
    poll_touch(now);
    if (now - last >= 1000) {
        print_status(now - last);
        last = now;
    }
    delay(15);
}
