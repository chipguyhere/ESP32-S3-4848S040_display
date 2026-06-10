/*******************************************************************************
 * ESP32-S3 4848S040 Display/Touch/Relay Demo
 *
 * Demonstrates the display, touch, and relay libraries for the
 * ESP32-S3 4848S040 development board.
 *
 * Requires the following libraries:
 *   - chipguy_4848S040_display  (ST7701 480x480 RGB LCD driver)
 *   - chipguy_4848S040_touch    (GT911 capacitive touch driver)
 *   - chipguy_4848S040_relays   (3-relay control)
 *   - TextDisplayDriver         (text rendering with VLW fonts)
 *     This library includes the NotoSansBold font files used below.
 *     (Also known as chipguy_textman)
 *
 * Arduino IDE Board Settings:
 *   - Board: ESP32S3 Dev Module
 *   - PSRAM: OPI PSRAM
 *   - Upload Speed: 460800
 *   - USB CDC On Boot: Enabled
 *
 * Copyright (c) 2024 chipguyhere
 * MIT License
 ******************************************************************************/

#include <chipguy_4848S040_display.h>
#include <chipguy_4848S040_touch.h>
#include <chipguy_4848S040_relays.h>
#include <TextDisplayDriver.h>
#include <Wire.h>
#include "NotoSansBold16.h"
#include "NotoSansBold20.h"
#include "NotoSansBold60.h"

ESP32_4848S040 display;
TextDisplayDriver textDisplay;
ESP32_4848S040_Touch ts;
ESP32_4848S040_Relays relays;

const VLWFont* fonts[] = {
    &NotoSansBold16,  // \f0 - 16pt font
    &NotoSansBold20,  // \f1 - 20pt font
    &NotoSansBold60   // \f2 - 60pt font
};

void flushCallback(int32_t x, int32_t y, int32_t w, int32_t h, const uint16_t* data) {
    display.pushImage(x, y, w, h, data);
}

bool scrollCallback(int32_t scrollAmount, uint16_t fillColor) {
    return display.scrollFramebuffer(0, -scrollAmount, fillColor);
}

void setup() {
    // Note: USB serial output on this device is Serial0, 
    // and "USB CDC On Boot" must be enabled to see anything
    Serial0.begin(115200);

    // Initialize display
    if (!display.begin()) {
        Serial0.println("Display init failed!");
        while(1) delay(100);
    }
    Serial0.println("Display initialized!");

    // Initialize touch
    ts.begin();
    Serial0.println("Touch input initialized!");

    // Turn on backlight
    display.setBacklight(true);

    // Initialize text display with flush callback
    textDisplay.begin(display.width(), display.height(), 60,
                      BYTE_ORDER_RGB565_LITTLE_ENDIAN, flushCallback);

    // Provide all 3 fonts to enable \f0 \f1 \f2 font selection
    textDisplay.setFonts(fonts, 3);
    
    // Select which font is going to be active right now
    textDisplay.setFont(&NotoSansBold20);
    
    // Select wrapping to the next line on word boundaries
    // (only has effect if the entire word is within a single print/printf)
    textDisplay.setWrapStyle(WRAP_WORD);

    // Enable vertical scrolling when text reaches bottom of screen
    textDisplay.setVerticalWrapMode(VERTICAL_SCROLL);
    textDisplay.setScrollCallback(scrollCallback);

    // Initialize and test relays
    relays.begin();
    textDisplay.printf("Testing relays, you should hear clicks...\n");

    // Exercise each relay in sequence
    for (int i = 1; i <= 3; i++) {
        textDisplay.printf("%d on, ", i);
        relays.setRelayEnergized(i);
        delay(300);
        textDisplay.printf("%d off, ", i);
        relays.setRelayOff(i);
        delay(300);
    }
    textDisplay.printf("done.");
    delay(500);
}

void delay_with_draw() {
    // RGB565 colors for each touch point (supports up to 5 simultaneous touches)
    const uint16_t touchColors[] = {
        0xF800,  // Red
        0x07E0,  // Green
        0x07FF,  // Cyan
        0xFFE0,  // Yellow
        0xF81F   // Magenta
    };

    for (int i = 0; i < 250; i++) {
        ts.read();
        if (ts.isTouched) {
            for (int t = 0; t < ts.touches && t < 5; t++) {
                int x = 480 - ts.points[t].x;
                int y = 480 - ts.points[t].y;

                if (x < 20) x = 20;
                if (x > 460) x = 460;
                if (y < 20) y = 20;
                if (y > 460) y = 460;
                display.fillRect(x - 10, y - 10, 20, 20, touchColors[t]);
            }
        }
        // Minimum delay between successive reads of the touch.
        // Reading faster than this became unreliable for detecting swipes/holds.
        delay(20);
    }
}

void loop() {
    textDisplay.setCursor(0, 0);

    // Display formatted text with escape codes:
    // \f2 = 60pt font, \f1 = 20pt font, \f0 = 16pt font
    // \fbRGB = background color (3-digit hex)
    // \ffRGB = foreground color (3-digit hex)
    // \fc = center text to end of line
    // \n = newline (clears remaining space on current line)
    textDisplay.printf("\f2\fbfff\ff000Hello World!\fc\f0\fb000\fffff\n\n");

    textDisplay.printf("\f0The quick brown fox jumps over the lazy dog. "
                       "Pack my box with five dozen liquor jugs.\n\n"
                       "Lorem ipsum dolor sit amet, consectetur adipiscing elit. "
                       "Sed do eiusmod tempor incididunt ut labore.\n\n\n\n\n\n\n\n\n\n");

    // Wait 5 seconds while allowing touch drawing
    delay_with_draw();

    // === RGB GRADIENT STRIPES ===
    // Divide screen into thirds: Red, Green, Blue gradients 100% to 0%
    for (int x = 0; x < 480; x++) {
        // Red gradient: top third (y = 0-159)
        uint8_t r = 31 - ((x * 31) / 479);
        display.fillRect(x, 0, 1, 160, r << 11);

        // Green gradient: middle third (y = 160-319)
        uint8_t g = 63 - ((x * 63) / 479);
        display.fillRect(x, 160, 1, 160, g << 5);

        // Blue gradient: bottom third (y = 320-479)
        uint8_t b = 31 - ((x * 31) / 479);
        display.fillRect(x, 320, 1, 160, b);
    }

    // Wait 5 seconds while allowing touch drawing
    delay_with_draw();
}
