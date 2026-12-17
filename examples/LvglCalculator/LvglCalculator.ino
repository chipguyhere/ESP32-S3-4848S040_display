/*******************************************************************************
 * ESP32-4848S040 LVGL Calculator
 *
 * For the ESP32-4848S040 (480x480 RGB LCD + GT911 capacitive touch).
 *
 * A working four-function calculator with a touch keypad, styled after the
 * familiar dark iOS calculator: a black background, dark-gray number keys, a
 * light-gray top function row (backspace / C / %) and an orange operator
 * column (/ x - + =).
 *
 * Resolution independence is the point of this example.  The whole UI is laid
 * out from the live display resolution in ui.cpp — button diameter, gaps,
 * margins and font sizes are all derived from width()/height() at runtime.
 * Nothing is hard-coded to either panel's size, so the identical ui.cpp lays out a
 * proportionate keypad on a different panel without edits.  See the layout
 * math in build_keypad() in ui.cpp.  (The calculator is adapted from the
 * rectangular ESP32-S3-Touch-LCD-2 version, since its grid suits a rectangle.)
 *
 * Requires the following libraries:
 *   - chipguy_ESP32-S3-4848S040_display  (display + touch, this library)
 *   - chipguy_ESP32-S3-4848S040_board   (shared I2C bus + expander; a dependency)
 *   - lvgl 9
 *
 * Arduino IDE Board Settings (Tools menu):
 *   - Board: "ESP32S3 Dev Module" (in Tools > Board > esp32)
 *   - PSRAM: "OPI PSRAM"   (the board has 8MB PSRAM)
 *   - USB CDC On Boot: Disabled  (Serial is UART0: the CH340C behind the USB-C port)
 *   - Flash Size: 16MB (128Mb), Partition Scheme: 16M Flash (3MB APP/9.9MB FATFS)
 *
 ******************************************************************************/

// The bundled lv_conf.h is based on LVGL 9.3 (LVGL 9 compatible).
// It's important for the config and library versions to be compatible.
#include "lv_conf.h"
#include "lvgl.h"
#include "lv_setup.hpp"

// The calculator UI lives in ui.h / ui.cpp in this sketch folder.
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

    // Initialize display, touch, and LVGL.  The UI adapts to whatever
    // resolution the display reports, so try lv_setup.begin(90) or begin(270)
    // for a portrait (the panel is square: it stays 480x480) calculator; begin(180) flips an upside-down
    // panel.  See the README.
    // Half resolution: LVGL draws 240x240 and the display scales it up 2x,
    // smoothly.  Much faster motion and scrolling; small text looks softer.
    // Good for walk-up UIs with big buttons.  Uncomment to try it:
    // lv_setup.halfResolution = true;
    lv_setup.begin();
    Serial.printf("LVGL initialized with %dx%d touchscreen\n",
                   display.width(), display.height());

    // Build the calculator screen.
    ui_init();
}

void loop() {
    // Give loop control to LVGL.
    lv_timer_handler();
    delay(5);
}
