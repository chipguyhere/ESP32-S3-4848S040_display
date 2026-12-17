/*
 * chipguy_ESP32S3_4848S040_display - Display driver for the ESP32-4848S040
 * (Sunton / Guition 4-inch 86-box wall panel, ESP32-S3) and its 480x480 IPS
 * RGB LCD (ST7701S controller).
 *
 * The ESP32-S3 RGB LCD peripheral streams our PSRAM framebuffers through two
 * SRAM bounce buffers.  The ST7701S is configured once at begin() over its
 * 3-wire SPI, bit-banged on GPIO39/48/47 by ESP32S3_4848S040_Board::
 * lcdSpiWrite (GPIO47/48 are shared with the microSD slot).  Its reset is an
 * RC on the board, so begin() sends SWRESET.  The backlight is GPIO38 (LEDC
 * PWM).
 *
 * Ported 2026-11-19 from chipguy_ESP32-S3-YC-SM43P_display (480x480 ST7701S),
 * itself a copy of chipguy_Waveshare-ESP32-S3-Touch-LCD-7-7B_display, the
 * reference for the family's S3 RGB drivers, keeping all of its features
 * (GDMA bounce fill, row cache, triple buffering, half resolution, raster
 * band, sprites, scrolling, RGB332 mode).  Figures quoted "measured" below
 * come from those boards unless they say otherwise.
 *
 * Copyright (c) 2025-2026 chipguyhere
 * MIT License
 */

#ifndef CHIPGUY_ESP32S3_4848S040_H
#define CHIPGUY_ESP32S3_4848S040_H

#include <Arduino.h>
#include "esp_lcd_panel_io.h"
#include <ESP32S3_4848S040_Board.h>   // shared I2C bus, the panel's 3-wire SPI, pin map
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

// This display requires PSRAM for its framebuffers (two or three RGB565
// buffers, 450 KB each at 480x480). The Arduino ESP32 core defines BOARD_HAS_PSRAM only when PSRAM
// is enabled in Tools > PSRAM. Fail the build early with a clear message rather
// than letting framebuffer allocation fail at runtime.
#if !defined(BOARD_HAS_PSRAM)
#error "chipguy_ESP32-S3-4848S040_display requires PSRAM. In the Arduino IDE, set Tools > PSRAM to \"OPI PSRAM\" (Board: ESP32S3 Dev Module)."
#endif


// Sprite system constants
#define SPRITE_MAX_COUNT 16          // Maximum number of sprites (compile-time adjustable)
#define SPRITE_DISABLED  0x80000000  // yx value indicating sprite slot is disabled

// Sprite flags
#define SPRITE_FLAG_COLLISION_DETECT 0x00000001  // Enable collision detection for this sprite

// Sprite structure - compact for ISR efficiency
// All sprites are rendered in display coordinates (unaffected by scrolling)
//
// PERFORMANCE NOTE: Sprite pixel data is read by the bounce buffer ISR which runs
// at high priority during display refresh. For best performance, sprite data should
// be stored in SRAM (internal RAM), not in flash or PSRAM. Reading from flash or
// PSRAM during the ISR adds significant latency due to cache misses and bus
// contention, which may cause display artifacts or timing issues with many sprites.
//
// Recommended: Declare sprite data as static arrays or use heap_caps_malloc()
// with MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT for SRAM allocation.
struct Sprite {
    const uint16_t* data;   // Pointer to RGB565 pixel data (SRAM recommended, see note above)
    uint32_t yx;            // Y in upper 16 bits, X in lower 16 bits (signed coordinates)
    uint32_t hw;            // Height in upper 16 bits, Width in lower 16 bits
    uint16_t transparent;   // Color value to skip (transparency key)
    uint16_t _reserved;     // Padding for 32-bit alignment
    uint32_t flags;         // Reserved for future use (e.g., flip, rotate, blend modes)
};



// Normalize a rotation argument to degrees.  Accepts degrees (0/90/180/270)
// directly, and the index aliases 1/2/3 as 90/180/270 respectively.  Anything
// else is 0, so that every layer agrees on what an odd value means.
static inline uint16_t cg4848_normalize_rotation(uint16_t rotation) {
    switch (rotation) {
        case 1: return 90;
        case 2: return 180;
        case 3: return 270;
        case 90: case 180: case 270: return rotation;
        default: return 0;
    }
}

// Panel geometry and RGB timing: 480x480, the vendor demo's porches
// (Arduino_GFX in the SDK: hsync pulse/back/front 8/50/10, vsync 8/20/10):
// htotal 548, vtotal 518, so refresh = pclk / 283864.  The vendor runs
// 12 MHz (~42 Hz), and so do we by default; it leaves PSRAM bandwidth for
// LVGL.  Each value can be overridden with a -D.
#define S040_MAX_WIDTH  480
#define S040_MAX_HEIGHT 480
#ifndef S040_HSYNC_PULSE
#define S040_HSYNC_PULSE 8
#endif
#ifndef S040_HSYNC_BACK
#define S040_HSYNC_BACK  50
#endif
#ifndef S040_HSYNC_FRONT
#define S040_HSYNC_FRONT 10
#endif
#ifndef S040_VSYNC_PULSE
#define S040_VSYNC_PULSE 8
#endif
#ifndef S040_VSYNC_BACK
#define S040_VSYNC_BACK  20
#endif
#ifndef S040_VSYNC_FRONT
#define S040_VSYNC_FRONT 10
#endif
#ifndef S040_PANEL_PCLK_HZ
#define S040_PANEL_PCLK_HZ 12000000
#endif

// Minimum pixel clock.  A RAM-less RGB panel locks to the incoming DE/VSYNC/
// DCLK timing; drive it too slow and it loses the frame.  The YC-SM43P's
// ST7701S glass (480x480, similar porches) held its picture down to 7 MHz
// and lost it at 6; the clamp here is the same 8 MHz.  **TODO (bench):** step
// this panel down to find its own floor.
#ifndef S040_MIN_PCLK_HZ
#define S040_MIN_PCLK_HZ 8000000
#endif

// Pixel clock.  0 means the default (S040_PANEL_PCLK_HZ, 12 MHz).
#ifndef S040_DEFAULT_PCLK_HZ
#define S040_DEFAULT_PCLK_HZ 0
#endif

// Height of each of the two SRAM bounce buffers, in rows (960 bytes per row).
// 480 must divide into an even number of them.
#ifndef S040_BOUNCE_ROWS
#define S040_BOUNCE_ROWS 20
#endif
static_assert(480 % S040_BOUNCE_ROWS == 0 && (480 / S040_BOUNCE_ROWS) % 2 == 0,
              "S040_BOUNCE_ROWS must divide 480 into an even number of chunks");

// Idle share (0..100) of core 0 and core 1 since the previous call, from the
// FreeRTOS idle tasks' run-time counters.  For LVGL's performance monitor:
// lv_conf.h sets LV_SYSMON_GET_IDLE / LV_SYSMON_GET_PROC_IDLE to these, so it
// shows "FPS | CPU (core 0 % | core 1 %)".  (LVGL's own measure times its loop
// with lv_tick, which the frame clock advances only once per refresh.)
extern "C" uint32_t cg4848_idle_percent_core0(void);
extern "C" uint32_t cg4848_idle_percent_core1(void);

class ESP32S3_4848S040 {
public:
    // Constructor.  Takes the board, which owns the shared I2C bus and the
    // panel's 3-wire SPI.
    // fb_pad_x/fb_pad_y are optional pre-draw scroll padding.
    ESP32S3_4848S040(ESP32S3_4848S040_Board& board,
                        uint16_t fb_pad_x = 20, uint16_t fb_pad_y = 60);

    // --- Bounce-buffer fill mode (where the per-frame PSRAM->bounce copy runs) ---
    // Selects the fill strategy at RUNTIME, so a sketch can opt into a higher-
    // performance mode WITHOUT editing this shared driver or recompiling it with
    // -D flags.  Call setBounceFillMode() BEFORE begin(); begin() reads it once,
    // when it creates the fill task.
    //
    //   BOUNCE_FILL_DEFAULT    - BOUNCE_FILL_GDMA, or BOUNCE_FILL_SAME_CORE when
    //                            the panel is flipped 180 (DMA can't reverse
    //                            pixel order).  S040_BOUNCE_FILL_OTHER_CORE=1
    //                            makes it BOUNCE_FILL_OTHER_CORE instead.
    //   BOUNCE_FILL_SAME_CORE  - one high-priority fill task on the begin() core,
    //                            copying with the CPU.  With the row cache on,
    //                            only rows without an op list are copied.  No
    //                            cache write-back is ever needed, so a flip
    //                            never stalls the other core: the choice when
    //                            interrupt latency matters (radio, audio, fast
    //                            UARTs) more than spare CPU on the display core.
    //   BOUNCE_FILL_OTHER_CORE - one high-priority fill task on the OTHER core.
    //                            More UI headroom, but that core normally runs
    //                            WiFi/BT and this task outranks them, so it will
    //                            impair the radio.  Use only if WiFi/BT is unused.
    //   BOUNCE_FILL_GDMA       - the default.  The fill task (begin() core) hands
    //                            each chunk to a memory-to-memory GDMA channel
    //                            (64-byte bursts) instead of copying it, so the
    //                            CPU only sets up the transfer.  Falls back to the
    //                            CPU copy for 180-degree rotation, RGB332 mode,
    //                            chunks with sprites, and unaligned scroll
    //                            offsets.  Writes the dcache back to PSRAM at
    //                            every frame flip and in the drawing calls, since
    //                            DMA reads PSRAM behind the cache.  See
    //                            g_bbDma* for slack instrumentation.
    enum BounceFillMode : uint8_t {
        BOUNCE_FILL_DEFAULT = 0,
        BOUNCE_FILL_SAME_CORE,
        BOUNCE_FILL_OTHER_CORE,
        BOUNCE_FILL_GDMA,
    };
    void setBounceFillMode(BounceFillMode mode) { _bounceFillMode = mode; }
    BounceFillMode getBounceFillMode() const { return _bounceFillMode; }

    // --- Framebuffer colour mode (opt-in 8-bit) ---
    // COLOR_RGB565 (default): 2 bytes per pixel, what LVGL renders natively.
    // COLOR_RGB332: 1 byte per pixel.  The per-frame PSRAM read -- the cost that
    //   dominates this driver -- halves, at the price of 256 colours.  Each byte
    //   is expanded to RGB565 through a 256-entry table as the bounce buffer is
    //   filled; by default the table is plain RGB332 (3 bits red, 3 green, 2
    //   blue), and setPalette() can replace it.  The drawing calls below still
    //   take RGB565 colours and quantize them; getFramebuffer() then points at
    //   bytes, not uint16_t pixels.  scrollFramebuffer() is not supported in
    //   this mode.  Fine for UIs made of text and flat widgets; poor for photos
    //   and gradients.
    // Call setColorMode() BEFORE begin().
    enum ColorMode : uint8_t { COLOR_RGB565 = 0, COLOR_RGB332 };
    void setColorMode(ColorMode mode) { _rgb332 = (mode == COLOR_RGB332); }
    ColorMode getColorMode() const { return _rgb332 ? COLOR_RGB332 : COLOR_RGB565; }
    // Replace the 8-bit mode's byte -> RGB565 table (256 entries, copied).
    void setPalette(const uint16_t* rgb565x256);
    // The byte the 8-bit mode stores for an RGB565 colour (plain RGB332).
    static inline uint8_t rgb565to332(uint16_t c) {
        return ((c >> 8) & 0xE0) | ((c >> 6) & 0x1C) | ((c >> 3) & 0x03);
    }

    // Initialize the display.
    // rotation: 0 = normal, 180 = flipped (for a panel mounted upside-down).
    //           The index aliases 1/2/3 are accepted for 90/180/270.  Only 0 and
    //           180 are handled here; 90/270 are intended to be done at the
    //           LVGL->framebuffer level (so the driver keeps reading the
    //           framebuffer forward/sequentially), not by this driver.
    //
    // begin() first brings up the board (ESP32S3_4848S040_Board::begin), resets and
    // initialises the ST7701S, then starts the RGB stream with a black frame
    // and lights the backlight.  Returns false if the I2C bus fails to start
    // or a framebuffer can't be allocated.  The ST7701S init bit-bangs
    // GPIO47/48, the microSD slot's CMD and CLK: start the card afterwards.
    //
    // pclk_hz 0 = the default, 12 MHz.
    bool begin(uint32_t pclk_hz = S040_DEFAULT_PCLK_HZ, uint16_t rotation = 0);
    // This is a RAM-less RGB/DPI panel: the ESP32-S3 generates PCLK itself and
    // must re-stream the whole framebuffer every frame, so PCLK *is* the refresh
    // rate:
    //
    //   refresh_hz = pclk_hz / (648 * 530)
    //
    // (begin() prints the result.)  Every refreshed frame costs a full
    // PSRAM->SRAM copy of the panel (450 KB), so the refresh rate sets the
    // fill's load.
    //
    //   pclk       refresh   on screen (bench, 2026-11-18)
    //   20.6 MHz   ~60 Hz    the vendor's firmware (not tried here)
    //   12 MHz     34.9 Hz   the default; clean
    //   10, 8 MHz  29, 23 Hz clean, no more flicker than at 12
    //   8 MHz      23.3 Hz   the clamp: requests below it are raised to it
    //   7 MHz      20.4 Hz   still the whole picture -- the lowest good step
    //   6 MHz      17.5 Hz   broken: a different picture made from part of
    //                        the frame (the panel loses the frame structure)
    //
    // **TODO (bench):** the fill's CPU share at each clock.  Requests below
    // S040_MIN_PCLK_HZ are raised to it.  The S3 can only make pclk =
    // clock_source / integer_divider, so the request lands on the nearest step.

    // Backlight, 0..100 %.  0 is off; 1..100 drive GPIO38's PWM.
    void setBacklight(int percentage);
    void setBacklight(bool on);
    // The same in fine steps, for fades: 0.0 (off) .. 1.0, linear in light.  For
    // a fade that looks even, pass powf(b, 2.2f) with b going evenly from 0 to 1.
    void setBacklightLevel(float level);

    // Panel sleep: backlight off, DISPOFF, SLPIN (120 ms).  wake() reverses it
    // and restores the last brightness.  The RGB stream keeps running.
    void sleep();
    void wake();

    // Get framebuffer pointer for direct access.  In COLOR_RGB332 mode this
    // points at 1-byte pixels; cast it to uint8_t*.
    uint16_t* getFramebuffer() { return _framebuffer; }

    // Double buffering support (optional)
    // Allocates a second framebuffer for tear-free rendering
    // Returns true on success, false if allocation fails or already allocated
    bool allocateSecondFramebuffer();

    // Get second framebuffer pointer (nullptr if not allocated)
    uint16_t* getFramebuffer2() { return _framebuffer2; }

    // Triple buffering (optional; needs the second framebuffer first).  A third
    // buffer lets a renderer start the next frame while a finished one waits
    // for its flip.  setDrawBuffer(3) and setActiveFramebuffer(3) then work.
    bool allocateThirdFramebuffer();
    uint16_t* getFramebuffer3() { return _framebuffer3; }
    // Framebuffer 1, 2 or 3 by index (nullptr if not allocated).
    uint16_t* framebufferByIndex(uint8_t index) {
        return index == 3 ? _framebuffer3 : index == 2 ? _framebuffer2 : _framebuffer;
    }
    // The buffer being scanned out, and the one queued for the next frame
    // start (equal when nothing is queued).
    uint8_t activeFramebuffer() const { return _active_fb; }
    uint8_t pendingFramebuffer() const { return _pending_fb; }

    // Frame clock: milliseconds at the start of the most recent panel frame.
    // It advances once per refresh, by exactly the frame period, so it
    // suits LVGL's tick when animation steps should land one frame apart.
    // (Stops if the panel stops.)
    uint32_t frameTickMs() const;
    uint32_t frameCount() const;
    // The measured length of the last panel frame, in microseconds (0 until
    // two frames have started).  1e6 / this is the true refresh rate, after
    // the S3's pixel-clock divider has rounded the requested pclk.
    uint32_t framePeriodUs() const;

    // --- App-rendered rows (a "raster band") ---
    // Rows y0..y1-1 of the panel are no longer read from the framebuffers.
    // Instead the bounce-fill task calls fn to draw them, chunk by chunk,
    // straight into the SRAM bounce buffer just before the panel scans it:
    //
    //   fn(dst, y, rows, frame, ctx)
    //     dst    first pixel of row y in the bounce buffer (RGB565, row stride
    //            width() pixels, 4-byte aligned)
    //     y      first panel row to draw; rows: how many (bounceRows())
    //     frame  frameCount() of the panel frame these rows belong to.  It
    //            is the same for every chunk of one frame, so the first call
    //            that sees a new value is where the app advances its state:
    //            everything drawn in that frame then comes from one state,
    //            and nothing tears.
    //
    // fn runs in the fill task -- the display core, top priority -- so it
    // must be quick and must not block: it has until the panel reaches those
    // rows, about one bounce period (bounceRows() scan lines) after its
    // interrupt.  g_rasterLate counts chunks that missed that, and
    // g_rasterMaxUs is the worst interrupt-to-done time.  Keep fn and its
    // data in internal RAM (IRAM_ATTR, ordinary globals): the fill shares
    // the cache and the PSRAM bus with everything else.
    //
    // y0 and y1 are rounded outward to bounceRows() multiples.  The rows'
    // framebuffer contents are still written (LVGL may draw there) but are not
    // shown.  Panel coordinates: the native landscape orientation, unaffected
    // by LVGL's rotation.  Not available in half resolution, RGB332 or with
    // the driver's 180-degree flip; returns false there.  The change takes
    // effect at the next frame start.  fn = nullptr (or y0 >= y1) turns the
    // band off.
    typedef void (*RasterFn)(uint16_t* dst, int y, int rows, uint32_t frame, void* ctx);
    bool setRasterRows(int y0, int y1, RasterFn fn, void* ctx = nullptr);
    static constexpr int bounceRows() { return S040_BOUNCE_ROWS; }

    // --- Gathered rows (chunks assembled from pieces of memory) ---
    // The bounce fill normally copies a chunk's rows from the framebuffer.
    // With a gather function installed it first offers each chunk to fn, which
    // may list the pieces of memory the chunk is made of instead: some from
    // the framebuffer, some from another buffer in PSRAM.  GDMA then collects
    // them into the bounce buffer, at the same cost as a plain fill.  Moving
    // something on screen is then a matter of listing other pieces: nothing
    // is drawn or copied in PSRAM.  (lv_scroll_overlay gives a scrolling LVGL
    // object its own framebuffer this way.)
    //
    //   int fn(GatherChunk& c, void* ctx)
    //     c.y, c.rows  the panel rows the chunk covers (bounceRows() of them)
    //     c.fb         the framebuffer this frame shows
    //     c.frame      frameCount(): the same for all chunks of one frame, and
    //                  fn is called for every chunk, in order, so the first call with
    //                  a new value is where to advance whatever moves
    //     c.pieces     fill in up to c.maxPieces, in panel order, adding up to
    //                  exactly rows * width() pixels.  Any start address; lengths
    //                  a whole number of pixels
    //     c.draw       set to true to have draw() called for this chunk
    //     returns the number of pieces, or 0 to leave the chunk to the normal fill
    //
    //   void draw(dst, y, rows, frame, ctx)
    //     called once the pieces have landed, to draw on top of them in the
    //     bounce buffer (a scrollbar).  Keep it short: the panel reaches the chunk
    //     about a bounce period after it was asked for.
    //
    // Both run in the fill task (the display core, top priority): quick, no
    // blocking.  What the pieces point at must be written back from the cache
    // (writeBackRange()).  Late chunks count in g_bbDmaLate, as any fill's do;
    // g_gatherRefused counts piece lists that were too long or the wrong size
    // (those chunks show the framebuffer).  Panel coordinates.  Returns false in half
    // resolution, RGB332 or with the driver's 180-degree flip.  fn = nullptr
    // removes it.
    struct GatherPiece { const void* src; uint32_t bytes; };
    struct GatherChunk {
        int y, rows;
        uint32_t frame;
        const uint16_t* fb;
        GatherPiece* pieces;
        int maxPieces;
        bool draw;
    };
    typedef int  (*GatherFn)(GatherChunk& c, void* ctx);
    typedef void (*GatherDrawFn)(uint16_t* dst, int y, int rows, uint32_t frame, void* ctx);
    bool setGatherFn(GatherFn fn, GatherDrawFn draw = nullptr, void* ctx = nullptr);

    // Set which framebuffer to draw to (1 = primary, 2 = secondary)
    // Drawing functions (fillRect, pushImage, drawPixel) will use this buffer
    // Default is primary (1). Call after allocateSecondFramebuffer().
    void setDrawBuffer(uint8_t index);

    // Get current draw buffer index (1 or 2)
    uint8_t getDrawBuffer() const { return _draw_fb_index; }

    // Get pointer to current draw target buffer
    uint16_t* getDrawTarget() { return _draw_target; }

    // Set which framebuffer becomes active at next vsync
    // index: 0 = swap between 1 and 2, 1 = primary, 2 = secondary, 3 = third
    // Takes effect when ISR requests row 0 of the next frame
    // If wait=true, blocks until the swap has occurred (safe to draw to other buffer)
    void setActiveFramebuffer(uint8_t index, bool wait = false);

    // The PSRAM clock actually in use, read from the MSPI registers.  The Arduino
    // core's prebuilt libraries run octal PSRAM at 80 MHz; a core rebuilt with
    // CONFIG_SPIRAM_SPEED_120M shows 120 here, with ~1.5x the bus bandwidth.
    // (Assumes the 480 MHz PLL, i.e. a 240 MHz CPU clock.)
    static uint32_t psramClockMHz();

    // --- The PSRAM gate: the bounce fill gets the bus to itself ---
    // While a chunk is being fetched from PSRAM, keep lower-priority code off
    // the given cores: bit 0 = core 0, bit 1 = core 1.  On each, a small task
    // (S040_GATE_PRIO: above loop(), LVGL and lv_setup's copy task, below
    // Wi-Fi) wakes at the chunk's interrupt and occupies the core until the
    // chunk has landed.  So LVGL can't start reading a picture in PSRAM at the
    // wrong moment.  It costs that core the length of the window
    // (g_gateWindowCycles); interrupts and higher-priority tasks still run.
    // After begin(); from any task.  0 turns it off.
    bool setPsramGate(uint8_t coreMask);
    uint8_t psramGate() const;

    // --- Pacing PSRAM writes against the bounce fill (BOUNCE_FILL_GDMA) ---
    // Code that writes the framebuffers in bulk (the PARTIAL-mode renderer in
    // lv_setup) calls paceWrites() before each piece it writes.  It returns at
    // once unless the most recent DMA chunk finished with less than
    // S040_PACE_SLACK_US of slack, in which case it waits (up to
    // S040_PACE_MAX_WAIT_US) for a healthier chunk.  No-op in the CPU fill modes,
    // where the fill and the writer share a core and balance themselves.
    void paceWrites();
    // Make CPU writes to [addr, addr+len) visible to DMA (dcache write-back).
    // No-op unless the GDMA fill is running.
    void syncToPsram(const void* addr, size_t len);
    // Range write-back for a writer that tracks what it wrote (lv_setup's
    // renderer): write [addr, addr+len) out of the data cache now, while the
    // lines are still hot.  With setRangeWriteBack(true) the flip then skips
    // its whole-cache write-back -- and the stall of the other core that goes
    // with it.  No-op without the GDMA fill.
    void writeBackRange(const void* addr, size_t len);
    void setRangeWriteBack(bool on) { _rangeWriteBack = on; }

    // --- Row cache (run-length-encoded scanlines; BOUNCE_FILL_GDMA only) ---
    // Each screen row may carry a short op list in PSRAM -- RUN(n, colour) for
    // flat stretches, COPY(n) for "fetch n pixels from the framebuffer here" --
    // so the bounce fill expands it instead of reading the whole 2 KB row from
    // PSRAM every refresh.  Rows are encoded opportunistically by the fill task
    // from the bounce buffer just after their DMA lands (no extra PSRAM reads),
    // only while no fill request is waiting.  A row whose op list plus copied
    // pixels would exceed S040_RLE_MAX_READ bytes is marked raw and DMA'd.
    // Whoever writes the framebuffers must report it: lv_setup's renderer calls
    // markRowsChanged() for rows it draws into a back buffer, and the drawing
    // calls below mark their rows themselves.  Bypassed (whole chunk DMA'd)
    // while scrolled, with sprites, at 180 degrees and in RGB332 mode.
    // setRowCache(true) after begin(); it allocates ~150 KB of PSRAM.
    bool setRowCache(bool on);
    // Fill-ahead (row cache on): a periodic timer has the fill task copy the
    // next chunk into the rows of the bounce buffer the panel has already
    // scanned, so when that buffer's interrupt comes only its last few rows
    // remain.  Adds up to about one bounce period to every fill's deadline.
    // Never crosses a frame boundary or vertical blanking.  By default it is
    // on with the CPU fill (it made 5 balls clean there) and off with GDMA
    // (which already has ~2 periods of slack, and where fill-ahead chains
    // delayed the fills that had deadlines).  This call overrides that.
    void setFillAhead(bool on) { _fillAhead = on ? 1 : 0; }
    bool rowCacheEnabled() const { return _rle; }
    // Rows y1..y2 were drawn into a back buffer: they change when framebuffer
    // fbIndex (1..3) is next shown, or with fbIndex 0, at the next flip.
    void markRowsChanged(int y1, int y2, uint8_t fbIndex = 0);

    // Get display dimensions
    uint16_t width() { return _width; }
    uint16_t height() { return _height; }

    // --- Half resolution (opt-in) ---
    // The framebuffers hold half the panel each way (512x300 or 400x240) and the bounce fill scales them up
    // 2x to the panel, interpolating: each new pixel between two source pixels
    // is their average, so edges look soft rather than blocky.  Drawing (LVGL)
    // has a quarter of the pixels to produce, and the fill reads a quarter as
    // much PSRAM.  The fill copies with the CPU, so there is no GDMA, no cache
    // write-back and no row cache.  For walk-up UIs with big buttons, where
    // smooth motion matters more than small text.  Call before begin(); the
    // drawing calls (fillRect, pushImage...), sprites and scrolling are not
    // supported in this mode -- draw through LVGL (lv_setup).
    void setHalfResolution(bool on) {
        _half = on;
        _fb_stride = (on ? _width / 2 : _width) + _fb_pad_x;
        _fb_rows = (on ? _height / 2 : _height) + _fb_pad_y;
        _fb_size = (uint32_t)_fb_stride * _fb_rows;
        _framebuffer_size = _fb_size * sizeof(uint16_t);
    }
    bool halfResolution() const { return _half; }
    // The framebuffers' size: the panel's, or half of it in each direction.
    uint16_t fbWidth() const { return _half ? _width / 2 : _width; }
    uint16_t fbHeight() const { return _half ? _height / 2 : _height; }

    // Copy RGB565 pixels to framebuffer region
    void copyPixels(int16_t x, int16_t y, int16_t w, int16_t h, const uint16_t* pixels) {
        pushImage(x,y,w,h,pixels);
    }

    void pushImage(int16_t x, int16_t y, int16_t w, int16_t h, const uint16_t* pixels);

    // Fill rectangle with solid color
    void fillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color);

    // Fill entire screen with color
    void fillScreen(uint16_t color);

    // Draw a single pixel
    void drawPixel(int16_t x, int16_t y, uint16_t color);

    // Flush cache for entire framebuffer
    void flush();

    // Scroll framebuffer by dx,dy pixels, filling exposed area with fill_color
    // Returns true if fill was performed, false if caller should handle exposed area
    bool scrollFramebuffer(int16_t dx, int16_t dy, uint16_t fill_color);

    // Hardware scroll - moves the virtual origin without copying memory
    // After scrolling, you should fill the newly exposed area
    void setScrollOffset(int16_t x, int16_t y);
    uint32_t getScrollOffset() { return _pending_scroll_offset; }
    int16_t getScrollX() { return _pending_scroll_offset % _fb_stride; }
    int16_t getScrollY() { return _pending_scroll_offset / _fb_stride; }

    // Scroll by delta, optionally fill exposed area
    // If fill=true and scroll fits in padding, pre-draws fill before scroll (no tearing)
    // Any fill that doesn't fit in padding is post-drawn after scroll
    void scroll(int16_t dx, int16_t dy, uint16_t fill_color = 0, bool fill = true);

    // Sprite system - hardware-accelerated overlays rendered by ISR
    // Sprites are drawn in display coordinates (unaffected by scrolling)
    // Changes take effect at the next frame boundary (vsync)

    // Set a sprite's properties. The sprite will appear at the next frame.
    // slot: 0 to SPRITE_MAX_COUNT-1
    // data: pointer to RGB565 pixel data (must remain valid; ideally in SRAM)
    // x, y: top-left position in display coordinates (can be negative for partial offscreen)
    // w, h: dimensions in pixels
    // transparent: color value to treat as transparent (pixels with this color are skipped)
    // flags: sprite flags (e.g., SPRITE_FLAG_COLLISION_DETECT)
    void setSprite(uint8_t slot, const uint16_t* data, int16_t x, int16_t y,
                   uint16_t w, uint16_t h, uint16_t transparent = 0xF81F,
                   uint32_t flags = 0);

    // Disable a sprite slot (sprite will disappear at next frame)
    void clearSprite(uint8_t slot);

    // Disable all sprites
    void clearAllSprites();

    // Get pointer to pending sprite array for advanced manipulation
    // Note: modify with care; changes take effect at next frame
    Sprite* getPendingSprites() { return _pending_sprites; }

    // Check if a sprite collision was detected and clear the flag
    // Returns true if a collision occurred since the last check
    // Collision detection must be enabled via SPRITE_FLAG_COLLISION_DETECT flag
    // A collision is detected when a sprite overwrites more than one unique color
    bool checkSpriteCollision(uint8_t slot);

    // Flash write overlay: display a "FLASH MEMORY WRITE" message during flash
    // operations that stall PSRAM access. Call beginFlashMessage() before the
    // flash write and endFlashMessage() after. The message is pre-rendered into
    // an SRAM buffer so the ISR can display it without touching PSRAM or flash.
    // The ISR renders a black screen with the message positioned vertically.
    //
    // y: Approximate vertical pixel position for the top of the message.
    //    Rounded down to the nearest bounce buffer boundary (multiple of
    //    S040_BOUNCE_ROWS lines).
    //    Default (-2) centers the message vertically on screen.
    //    -1 blanks the screen without displaying any message text.
    //    -3 tiles the message on every bounce buffer band, so it remains visible
    //       even if the DMA replays a single chunk during a flash stall.
    void beginFlashMessage(int16_t y = -3);
    void endFlashMessage();

private:
    // The board that owns the shared I2C bus and the panel's 3-wire SPI
    // (see begin).
    ESP32S3_4848S040_Board& _board;

    // Friend function for bounce buffer callback (needs access to scroll offsets)
    friend bool bounceBufferFillCallback(esp_lcd_panel_handle_t, void*, int, int, void*);
    friend bool bounceRequest(ESP32S3_4848S040* display, void* bounce_buf, int pos_px, int len_bytes,
                              uint32_t entry_time);
    friend bool cg4848_prefillTick(ESP32S3_4848S040* d);

    // The heavy PSRAM->bounce-buffer copy (and sprite overlay) runs in a
    // dedicated high-priority task instead of the GDMA ISR, so the ISR stays
    // short and does not block other interrupts on its core.  The ISR
    // (bounceBufferFillCallback) still does the cheap, time-critical work --
    // frame-start latching, the desync detection/redirect, and the flash-overlay
    // fill -- then hands the chosen buffer to this task via _bounceQueue.
    // _bounceFillTask drains the queue and performs the copy.
    static void _bounceFillTask(void* arg);
    void _fillBounceBuffer(void* bounce_buf, int pos_px, int len_bytes,
                           uint16_t* framebuffer, uint32_t scroll_offset);
    void _fillBounceBuffer332(void* bounce_buf, int pos_px, int len_bytes,
                              const uint8_t* framebuffer, uint32_t scroll_offset);
    void _fillHalf(void* bounce_buf, int pos_px, int len_bytes, const uint16_t* framebuffer);
    bool _half = false;   // half resolution (see setHalfResolution)
    // Sprite overlay, factored out of _fillBounceBuffer.
    void _overlaySprites(void* bounce_buf, int pos_px, int len_bytes);
    QueueHandle_t _bounceQueue = nullptr;   // ISR -> fill-task hand-off
    void*         _dma = nullptr;           // non-null once the GDMA fill is set up (BOUNCE_FILL_GDMA)
    bool _dmaFill(void* bounce_buf, int pos_px, int len_bytes,
                  uint16_t* framebuffer, uint32_t scroll_offset, uint32_t isr_cycles);
    TaskHandle_t  _bounceTask  = nullptr;   // the high-priority fill task
    BounceFillMode _bounceFillMode = BOUNCE_FILL_DEFAULT;  // runtime selection; see setBounceFillMode()

    // Display properties (visible screen size).
    uint16_t _width = S040_MAX_WIDTH;
    uint16_t _height = S040_MAX_HEIGHT;
    // The porches (pixel clocks / lines) and clocks.
    uint16_t _hpw = S040_HSYNC_PULSE, _hbp = S040_HSYNC_BACK, _hfp = S040_HSYNC_FRONT;
    uint16_t _vpw = S040_VSYNC_PULSE, _vbp = S040_VSYNC_BACK, _vfp = S040_VSYNC_FRONT;
    uint32_t _defaultPclk = S040_PANEL_PCLK_HZ, _minPclk = S040_MIN_PCLK_HZ;
    bool _panelInit();     // ST7701S init table over the board's 3-wire SPI
    bool _blAttached = false;
    float _backlight = 1.0f;   // the last level that wasn't off, for wake()

    // 180-degree rotation, fixed at begin().  When true, the bounce-buffer fill
    // presents physical pixel p as logical pixel (_width*_height - 1 - p): the
    // PSRAM framebuffer is still read forward/sequentially, but written into the
    // SRAM bounce buffer backward.  Sprites and the flash-write overlay are
    // flipped to match.  Immutable after begin(), so it needs no latching.
    bool _rotate180 = false;

    // COLOR_RGB332 mode (see setColorMode).  When set, _framebuffer and
    // _framebuffer2 hold uint8_t pixels despite their type.
    bool _rgb332 = false;

    // Bounce buffer size in pixels.  The ESP32-S3 RGB driver streams the
    // framebuffer through two SRAM bounce buffers; this is the size of each.
    // It must divide LCD_width*LCD_height an even number of times.  We use
    // width*20 px (20 scanlines): 24 chunks at 480 rows.  Two
    // buffers then span 40 lines, which keeps the no-PSRAM / flash-overlay
    // banding math the same as the 2.8C driver this is derived from.
    int _bounce_buffer_size_px = S040_MAX_WIDTH * S040_BOUNCE_ROWS;

    // Framebuffer layout - linear ring buffer with row stride
    // Each screen row is _width contiguous pixels
    // Rows are spaced _fb_stride apart, leaving _fb_pad_x pixel gaps for pre-draw
    // Extra rows at the end provide vertical pre-draw space
    uint16_t _fb_pad_x;    // Horizontal padding per row
    uint16_t _fb_pad_y;    // Extra rows for vertical padding
    uint16_t _fb_stride;   // Row stride in pixels (_width + _fb_pad_x)
    uint16_t _fb_rows;     // Total rows (_height + _fb_pad_y)
    uint32_t _fb_size;     // Total buffer size (_fb_stride * _fb_rows)

    // Framebuffers
    uint16_t* _framebuffer = nullptr;   // Primary framebuffer (always allocated)
    uint16_t* _framebuffer2 = nullptr;  // Secondary framebuffer (optional, for double buffering)
    uint16_t* _framebuffer3 = nullptr;  // Third framebuffer (optional, for triple buffering)
    bool _rangeWriteBack = false;       // the writer writes back its own ranges
    void _clearPaced(uint16_t* fb);     // memset to 0 in pieces gated by paceWrites()
    size_t _framebuffer_size;

    // Draw target - which buffer drawing operations use
    uint16_t* _draw_target = nullptr;   // Points to either _framebuffer or _framebuffer2
    uint8_t _draw_fb_index = 1;         // Which buffer is the draw target (1 or 2)

    // Double buffering state
    // Active is read by ISR, pending is written by main code
    // Values: 1 = primary (_framebuffer), 2 = secondary (_framebuffer2)
    volatile uint8_t _active_fb = 1;    // Currently displayed framebuffer
    volatile uint8_t _pending_fb = 1;   // Framebuffer to display at next vsync

    // Scroll offset - linear position in the ring buffer
    // Double buffered: pending is set by user, copied to active at frame start
    // Screen pixel (x,y) maps to fb[(scroll_offset + y*fb_stride + x) % fb_size]
    volatile uint32_t _scroll_offset = 0;         // Active offset (ISR reads this)
    volatile uint32_t _pending_scroll_offset = 0; // Pending offset (main code writes this)

    // LCD panel handle
    esp_lcd_panel_handle_t _panel_handle = nullptr;

    // Sprite arrays - double buffered for tear-free updates
    // Application writes to _pending_sprites, ISR reads from _active_sprites
    // Copy occurs at frame start (pos_px == 0)
    Sprite _pending_sprites[SPRITE_MAX_COUNT];
    Sprite _active_sprites[SPRITE_MAX_COUNT];

    // Collision detection array - one 32-bit word per sprite slot
    // ISR sets (never clears) when sprite with SPRITE_FLAG_COLLISION_DETECT
    // overwrites more than one unique color during rendering
    volatile uint32_t _sprite_collisions[SPRITE_MAX_COUNT];

    // Row cache state (see setRowCache).  Arrays live in the object, i.e. in
    // internal RAM, because the ISR touches _row at flips.
    friend struct RowCacheAccess;
    bool _rle = false;
    uint8_t*  _rleSlots = nullptr;                 // PSRAM: _height fixed-size op slots
    // Only what the ISR touches lives here (it must work with the cache off,
    // during flash writes); op-list length and the like are in the PSRAM slot.
    // One byte per row: bits 7..6 state (ROW_DIRTY / ROW_RLE / ROW_RAW), bits
    // 5..0 a generation bumped whenever the row changes -- enough to tell
    // whether it changed between its DMA and its harvest (~1 ms apart).
    uint8_t   _row[S040_MAX_HEIGHT];   // see ROW_* in the .cpp
    // Rows drawn but not yet shown: [0] at the next flip, [1..3] when that
    // framebuffer is next shown.
    uint32_t  _rowNextDirty[4][(S040_MAX_HEIGHT + 31) / 32];
    void*     _bbAddr[2] = {nullptr, nullptr};     // the two bounce buffers, as learned
    uint32_t  _bbRecId[2] = {0, 0};                // harvest record now describing each
    void _rleApplyFlip(uint8_t fb);                // ISR, at a frame-start flip to fb
    void _rleMarkNow(int y1, int y2);              // drawing calls: changed in place
    bool _rleFill(void* bounce_buf, int pos_px, int len_bytes,
                  uint16_t* framebuffer, uint32_t scroll_offset, uint32_t isr_cycles,
                  int rowTo = -1, bool prefill = false);
    // Fill-ahead state.  Per bounce buffer: the chunk being pre-filled, how
    // many of its rows are done, and its harvest content id.
    int8_t    _fillAhead = -1;          // -1 = automatic (on without GDMA)
    int       _pfPos[2] = {-1, -1};
    int       _pfRows[2] = {0, 0};
    uint32_t  _pfId[2] = {0, 0};
    // The latest bounce interrupt, for the pre-fill to work out where the scan is.
    uint32_t  _isrCycles = 0;
    void*     _isrBuf = nullptr;
    int       _isrPos = 0;
    uint16_t* _isrFb = nullptr;
    uint32_t  _rowCycles = 0;          // one scan line (htotal pixel clocks) in CPU cycles
    void*     _pfTimer = nullptr;      // gptimer handle
    void _prefillStep();
    void _rleHarvest(void* rec);

    // Raster band (see setRasterRows).  The app sets _rasterPending; the
    // interrupt latches it into _rasterActive at frame start.
    struct RasterBand { int y0, y1; RasterFn fn; void* ctx; };
    volatile RasterBand _rasterPending = {0, 0, nullptr, nullptr};
    RasterBand _rasterActive = {0, 0, nullptr, nullptr};
    void _rasterFill(void* bounce_buf, int pos_px, int len_bytes, RasterFn fn,
                     void* ctx, uint32_t frame, uint32_t isr_cycles);

    // Gathered chunks (see setGatherFn).
    volatile GatherFn _gatherFn = nullptr;
    GatherDrawFn _gatherDraw = nullptr;
    void*        _gatherCtx = nullptr;
    bool _gatherFill(void* bounce_buf, int pos_px, int len_bytes, uint16_t* framebuffer,
                     uint32_t scroll_offset, uint32_t frame, uint32_t isr_cycles);
    void _gatherDrawNow(void* rec);
};

// ISR timing instrumentation (cycle counts at 240MHz CPU)
// Use these to measure bounce buffer callback overhead
extern volatile uint64_t g_isrCyclesIn;   // Total cycles spent inside callback
extern volatile uint64_t g_isrCyclesOut;  // Total cycles spent outside callback
extern volatile uint32_t g_isrCallCount;  // Number of callback invocations
// Bounce-buffer sync (S040_BOUNCE_SYNC; see README-engineering.md, "Bounce-buffer sync").
extern volatile uint32_t g_bbDesyncCount; // interrupts where the IDF driver named the wrong chunk or buffer (corrected)
extern volatile uint32_t g_bbMissed;      // chunks whose interrupt never came in time to fill them
extern volatile uint32_t g_bbInFlight;    // fills aimed at the buffer the panel was scanning (should stay 0)
extern volatile uint32_t g_bbDroppedCount;
// BOUNCE_FILL_GDMA instrumentation.  Slack = two bounce periods minus the time
// from the bounce interrupt to DMA completion (see dmaDoneCb for why two).
extern volatile uint32_t g_bbDmaChunks;     // chunks filled by DMA
extern volatile uint32_t g_bbDmaFallbacks;  // chunks the CPU had to fill instead
extern volatile uint32_t g_bbDmaLate;       // DMA finished after its deadline
extern volatile int32_t  g_bbDmaMinSlackUs; // worst slack seen (reset it to INT32_MAX to re-measure)
extern volatile uint32_t g_bbPeriodUs;      // last measured bounce period
extern volatile uint32_t g_bbDmaMaxUs;
extern volatile int32_t  g_bbDmaLastSlackUs; // slack of the most recent DMA chunk
// PSRAM gate and bus use (cumulative CPU cycles on the display core's clock).
extern volatile uint32_t g_gateWindowCycles; // windows: from a chunk's interrupt until it has landed
extern volatile uint32_t g_gateWindows;      // how many
extern volatile uint32_t g_gateWindowMaxUs;  // the longest (reset to 0 to re-measure)
extern volatile uint32_t g_bbPaceWaits;      // paceWrites() calls that had to wait
extern volatile uint32_t g_bbPaceWaitUs;     // total time spent waiting there
extern volatile uint32_t g_flipWriteBackMaxUs; // longest flip write-back, other core stalled (reset to 0 to re-measure)
extern volatile uint32_t g_halfFillCycles;    // CPU cycles in the half-resolution fill (cumulative)
extern volatile uint32_t g_halfScalarChunks;  // its chunks done in C (bounce buffer not 16-byte aligned)
extern volatile uint32_t g_wbRangeCycles;      // CPU cycles in writeBackRange (cumulative)
extern volatile uint32_t g_wbRangeCalls;       // its calls
extern volatile uint32_t g_wbRangeMaxUs;       // the longest one (reset to 0 to re-measure)
// Raster band (setRasterRows) instrumentation.
extern volatile uint32_t g_rasterChunks;  // chunks drawn by the app's fn (cumulative)
extern volatile uint32_t g_rasterLate;    // of those, finished after the panel reached them
extern volatile uint32_t g_rasterMaxUs;   // worst interrupt-to-done time (reset to 0 to re-measure)
extern volatile uint32_t g_rasterCycles;  // CPU cycles inside fn (cumulative)
extern volatile uint32_t g_rasterMaxFnUs;   // longest fn call (reset to 0 to re-measure)
extern volatile uint32_t g_rasterDmaWaits;  // chunks that first waited for a DMA copy to finish
// Gathered chunks (setGatherFn) instrumentation.
extern volatile uint32_t g_gatherChunks;    // chunks assembled from pieces (cumulative)
extern volatile uint32_t g_gatherRefused;   // piece lists refused: too long, or the wrong size
extern volatile uint32_t g_gatherMaxPieces; // the longest piece list (reset to 0 to re-measure)
extern volatile uint32_t g_gatherDrawLate;  // draw() calls that ended after the panel reached their chunk
extern volatile uint32_t g_gatherDrawMaxUs; // the latest one, from the chunk's interrupt (reset to 0 to re-measure)
extern volatile uint32_t g_gatherCycles;    // CPU cycles listing and queuing pieces (cumulative)
// Row cache counters (cumulative).
extern volatile uint32_t g_rleRowsExpanded;  // rows filled from their op list
extern volatile uint32_t g_rleRowsDma;       // rows DMA'd (dirty or raw)
extern volatile uint32_t g_rleEncoded;       // rows encoded into an op list
extern volatile uint32_t g_rleRaw;           // rows judged not worth encoding
extern volatile uint32_t g_rleHarvestYields; // harvests cut short by a waiting fill
extern volatile uint32_t g_rlePsramBytes;    // bytes the fill read from PSRAM (est.)
extern volatile uint32_t g_rleEncodeCycles;  // CPU cycles spent encoding rows
extern volatile uint32_t g_rleExpandCycles;  // CPU cycles spent expanding rows      // worst interrupt-to-DMA-done time (reset to 0 to re-measure)// Fill requests dropped because the fill task could not keep up (queue full)

// Diagnostic: the scan's phase at the last interrupts, in permille of a chunk
// past the end of the chunk that just finished (0..999; nominally small).
extern volatile int32_t g_bbPhaseMin, g_bbPhaseMax;   // set to INT32_MAX / INT32_MIN to re-measure



#endif // CHIPGUY_ESP32S3_4848S040_H
