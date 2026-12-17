/*
 * scene.cpp - The old way and the raster way of drawing a speedometer.  See
 * scene.h.
 *
 * Ported from the example of the same name in chipguy_ESP32-CYD-Resistive_display.
 * Those panels are driven sideways, so there the picture is drawn in columns.
 * Here the panel scans the picture's own rows, top to bottom, so everything
 * below works a ROW at a time, left to right, in native byte order, straight
 * into the strip buffer.
 *
 * Every frame is drawn whole, so nothing is ever "erased": each frame is simply
 * the picture as it should look at that moment.  The old way's flicker and
 * top-to-bottom painting are imitated on purpose -- they're what a sketch
 * that draws straight onto the screen looks like.
 *
 * The raster speedometer, back to front, per row:
 *   background  black space with a blue glow round the vanishing point that
 *               strengthens with speed: a separable Gaussian, so a pixel is
 *               one look-up in a colour table built each frame (with a
 *               2 x 2 dither)
 *   stars       points fixed in 3D space that the camera flies through;
 *               each is drawn as a streak from where it was a "shutter time"
 *               ago to where it is, so they stretch into warp lines as the
 *               speed climbs.  Anti-aliased with a tent filter.
 *   dial        pre-rendered (assets.h): premultiplied colour plus how much
 *               of what's behind shows through -- the smoked-glass face lets
 *               the stars through, dimmed.  The background's table has a copy
 *               for each transmission, so background and dial are one
 *               look-up and one add a pixel.  (The stars, which only add
 *               light, are then added on top, dimmed the same way.)
 *   light       the LED arc, its glow, and the sector of the face behind
 *               the needle: per pixel an angle and a role from assets.h,
 *               lit by two 1024-entry tables built each frame (the needle's
 *               position, a bright head, a glossy reflection that slides
 *               along), added on
 *   numbers     0..200, stored 1.4x size, scaled (bilinear) when their size
 *               changes -- they light up and swell as the speed reaches them
 *   needle      analytic: a tapered blade with a bevel, a glow and a soft
 *               shadow, rasterized per row over just the columns it covers
 *   hub         a chrome cap (assets.h)
 *   read-out    big digits with a glow, km/h underneath
 *   glass       a glint that sweeps across at each gear change (the fixed
 *               reflection is in the dial's picture)
 *
 * Copyright (c) 2026 chipguyhere
 * MIT License
 */

#pragma GCC optimize ("O2")

#include "scene.h"
#include "assets.h"
#include "tft_espi_glcdfont.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

#if defined(ARDUINO)
#include <esp_attr.h>
#include <esp_cpu.h>
#include <esp_heap_caps.h>
#include <esp_cache.h>
#define HOT IRAM_ATTR
#define CYC() esp_cpu_get_cycle_count()
#else
#define HOT
#define CYC() 0u
#endif

// Tables read all the time: fast internal RAM.
static void *scene_alloc(size_t n) {
#if defined(ARDUINO)
    return heap_caps_malloc(n, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
#else
    return malloc(n);
#endif
}

// Pictures: PSRAM, for DMA to read.
static void *picture_alloc(size_t n) {
#if defined(ARDUINO)
    return heap_caps_aligned_alloc(64, n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
#else
    return malloc(n);
#endif
}
// Written: out of the CPU's cache and into PSRAM itself, where DMA reads.
static void picture_done(void *p, size_t n) {
#if defined(ARDUINO)
    esp_cache_msync(p, (n + 63) & ~(size_t)63, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
#else
    (void)p; (void)n;
#endif
}

static volatile uint32_t s_prof[SCENE_WORKERS][SCENE_PROF_N];

/* ================================================================ colour */

static inline int clampi(int v, int a, int b) { return v < a ? a : v > b ? b : v; }
static inline float clampf(float v, float a, float b) { return v < a ? a : v > b ? b : v; }
static inline float smooth(float e0, float e1, float x) {
    float t = clampf((x - e0) / (e1 - e0), 0, 1);
    return t * t * (3 - 2 * t);
}
static inline uint16_t pack(int r, int g, int b) {
    r = clampi(r, 0, 255); g = clampi(g, 0, 255); b = clampi(b, 0, 255);
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}
// RGB565 "spread" into a 32-bit word with room above each field.
#define SMASK 0x07E0F81Fu
static inline uint32_t spread(uint16_t c) { return (c | ((uint32_t)c << 16)) & SMASK; }
static inline uint16_t unspread(uint32_t s) { return (uint16_t)(s | (s >> 16)); }
static inline uint32_t spreadRGB(int r, int g, int b) { return spread(pack(r, g, b)); }
static inline uint16_t blend(uint16_t bg, uint32_t fgS, uint32_t a) {     // a 0..32
    uint32_t b = spread(bg);
    return unspread(((((fgS - b) * a + 0x02008010u) >> 5) + b) & SMASK);
}
static inline uint32_t sat(uint32_t s) {
    uint32_t oBR = s & 0x00010020u, oG = s & 0x08000000u;
    return (s | (oBR - (oBR >> 5)) | (oG - (oG >> 6))) & SMASK;
}
static inline uint32_t scaleS(uint32_t s, uint32_t a) { return ((s * a) >> 5) & SMASK; }   // a 0..32
static inline uint16_t addS(uint16_t c, uint32_t s) { return unspread(sat(spread(c) + s)); }
static inline int ifloor(float v) { int i = (int)v; return i - (v < i); }
static inline int iceil(float v) { int i = (int)v; return i + (v > i); }

static uint32_t s_rng = 0x2545F491u;
static inline uint32_t rnd() { s_rng ^= s_rng << 13; s_rng ^= s_rng >> 17; s_rng ^= s_rng << 5; return s_rng; }
static inline float frand(float a, float b) { return a + (rnd() >> 8) * (1.0f / 16777216.0f) * (b - a); }

/* ================================================================ layout */

static const SpeedoAsset *A = &ASSET;
#define LW SCENE_W
#define LH SCENE_H
static int   CX = LW / 2, CY = LH / 2;
static float R = 232;

/* ================================================================ timeline */

#define OLD_SECONDS   12.5f
#define OLD_VMAX      120
#define NEW_FADE_IN   1.0f
#define LAUNCH        1.6f
#define SHIFT_S       0.30f
#define NGEARS        6
static const float GEAR_V[NGEARS + 1] = { 0, 48, 88, 124, 156, 184, 216 };
static const float GEAR_S[NGEARS]     = { 2.1f, 2.2f, 2.4f, 2.6f, 2.7f, 2.6f };
static float NEW_END_CLIMB;          // when the last gear tops out
static float FLASH_AT;
#define FADE_OUT      0.9f           // seconds, leaving either speedometer

static int   s_phase = 0;
static float s_pt = 0;               // seconds into the phase
static float s_dt = 0;
static float s_clock = 0;            // seconds, never paused: what pulses and buzzes runs on it
static volatile bool s_skip = false;
static float s_out = -1;             // seconds into the fade out to the other speedometer, or -1
static bool  s_ignoreTouch = false;  // the finger that skipped the old one hasn't lifted yet

// The end of the run: the speed swings between 0 and SWEEP_MAX for good, as a
// cosine of time (simple harmonic motion: slow at the ends, fast between).
#define SWEEP_MAX     220.0f         // just short of the warp flash
#define SWEEP_S       2.0f           // seconds from one end to the other
static bool  s_sweep = false;
static float s_sweepA = 0;           // the cosine's angle, 0..2 pi; 0 at the top
static const char *NAMES[2] = { "old", "new" };

// Touch: the speed is the user's, and the timeline stands at the moment the
// run would reach that speed (scene_hold_speed()), until scene_resume().
// 225: the warp flash is full from about 224.7.
#define HOLD_MAX     225.0f
#define HOLD_SMOOTH  0.10f           // seconds: eases between touch readings
#define GLINT_GAP    4.0f            // seconds: the glass glint comes no oftener than this
#define GLINT_AFTER_LIFT 3.0f        // seconds after the finger lifts, while held: one glint
static volatile float s_holdReq = -1;   // the latest touched speed, or -1
static volatile bool  s_resumeReq = false;
static volatile bool  s_liftReq = false;
static float s_lastGlint = -100;     // s_clock at the last glint
static float s_glintAt = -1;         // s_clock at which a held dial glints, or -1
static bool  s_hold = false;
static float s_holdMph = 0;          // where the touch says, and where the hold has got to
static float s_holdNow = 0;

/* ================================================================ the old way */

// What a typical TFT_eSPI meter sketch does: draw the dial once, then every
// so often erase the needle and the number and draw them again.  Here each
// erase and draw is shown painting from top to bottom, exaggerated, the way
// the panel shows a slow redraw.
// TFT_eSPI colour names
#define TFT_BLACK   0x0000
#define TFT_WHITE   0xFFFF
#define TFT_RED     0xF800
#define TFT_GREEN   0x07E0
#define TFT_DARKGREY 0x7BEF

#define OLD_UPDATE   0.34f           // seconds between updates
#define OLD_ERASE_N  0.09f           // the needle's erase, then its redraw
#define OLD_ERASE_T  0.06f           // the number's erase, then its redraw
#define OLD_PAINT0   0.25f           // the first full-screen draw ...
#define OLD_PAINT1   1.35f           // ... painted over this time

struct OldState {
    float angA, angB;                // needle angles (deg, from up): A the old one, B the new
    int   aY0, aY1, bY0, bY1;        // rows where each is visible [y0, y1)
    int   numA, numB;                // numbers shown
    int   nA0, nA1, nB0, nB1;        // rows where each number is visible
    int   wipe;                      // first full draw: rows above this are drawn
    int   shownV;                    // the value last drawn
    int   endA[4], endB[4];          // the needles' line ends
    char  strA[4], strB[4];          // the numbers as drawn, "%3d"
};
#define OLD_NTICK (OLD_VMAX / 10 + 1)
struct OldTick { int x0, y0, x1, y1; uint16_t color; char label[4]; int lx, ly; };
static OldTick s_oldTick[OLD_NTICK];
static OldState s_old;
static const int s_oldTs = 3, s_oldBig = 7, s_oldMph = 4;   // TFT_eSPI text sizes
static float s_oldR;

static float old_angle(float v) { return -135.0f + 270.0f * v / OLD_VMAX; }
static float old_speed(float t) {
    if (t < 1.6f) return 0;
    return 64.0f * (1 - expf(-(t - 1.6f) / 3.6f));
}

// The needle's line ends, in pixel coordinates (TFT_eSPI uses integers).
static void old_needle_ends(float ang, int &x0, int &y0, int &x1, int &y1) {
    float a = ang * 0.0174533f;
    x0 = CX; y0 = CY;
    x1 = CX + (int)lroundf(sinf(a) * s_oldR * 0.86f);
    y1 = CY - (int)lroundf(cosf(a) * s_oldR * 0.86f);
}

static void old_number_box(int &y0, int &y1) {
    y0 = CY + (int)(0.36f * R);
    y1 = y0 + 8 * s_oldBig;
}

static void old_step_core() {
    OldState &o = s_old;
    const float t = s_pt;
    o.wipe = t < OLD_PAINT0 ? 0 : t >= OLD_PAINT1 ? LH : (int)((t - OLD_PAINT0) / (OLD_PAINT1 - OLD_PAINT0) * LH);
    int ny0, ny1;
    old_number_box(ny0, ny1);
    if (t < OLD_PAINT1) {
        o.angA = o.angB = old_angle(0);
        o.aY0 = o.aY1 = 0; o.bY0 = 0; o.bY1 = LH;
        o.numA = o.numB = 0; o.nA0 = o.nA1 = 0; o.nB0 = 0; o.nB1 = LH;
        o.shownV = 0;
        return;
    }
    // Which update are we in, and how far through it?
    const float since = t - OLD_PAINT1;
    const int k = (int)(since / OLD_UPDATE);
    const float u = since - k * OLD_UPDATE;
    const int vOld = (int)lroundf(old_speed(OLD_PAINT1 + k * OLD_UPDATE - OLD_UPDATE));
    const int vNew = (int)lroundf(old_speed(OLD_PAINT1 + k * OLD_UPDATE));
    o.angA = old_angle(k == 0 ? 0 : vOld);
    o.angB = old_angle(vNew);
    o.numA = k == 0 ? 0 : vOld;
    o.numB = vNew;
    o.shownV = vNew;
    // The needle's rows: the span both lines cover.
    int ax0, ay0, ax1, ay1, bx0, by0, bx1, by1;
    old_needle_ends(o.angA, ax0, ay0, ax1, ay1);
    old_needle_ends(o.angB, bx0, by0, bx1, by1);
    int top = ay0 < ay1 ? ay0 : ay1, bot = ay0 > ay1 ? ay0 : ay1;
    if (by0 < top) top = by0; if (by1 < top) top = by1;
    if (by0 > bot) bot = by0; if (by1 > bot) bot = by1;
    top -= 2; bot += 3;
    const bool changed = vNew != (k == 0 ? 0 : vOld);
    if (!changed || u >= 2 * OLD_ERASE_N) {
        o.aY0 = o.aY1 = 0; o.bY0 = 0; o.bY1 = LH;
    } else if (u < OLD_ERASE_N) {          // erasing the old needle, top down
        int w = top + (int)((bot - top) * u / OLD_ERASE_N);
        o.aY0 = w; o.aY1 = LH; o.bY0 = o.bY1 = 0;
    } else {                               // drawing the new one, top down
        int w = top + (int)((bot - top) * (u - OLD_ERASE_N) / OLD_ERASE_N);
        o.aY0 = o.aY1 = 0; o.bY0 = 0; o.bY1 = w;
    }
    // Then the number: erased (fillRect) and drawn again, top down.
    const float u2 = u - 2 * OLD_ERASE_N;
    if (!changed || u2 >= 2 * OLD_ERASE_T) {
        o.nA0 = o.nA1 = 0; o.nB0 = 0; o.nB1 = LH;
    } else if (u2 < 0) {
        o.nA0 = 0; o.nA1 = LH; o.nB0 = o.nB1 = 0;
    } else if (u2 < OLD_ERASE_T) {
        o.nA0 = ny0 + (int)((ny1 - ny0) * u2 / OLD_ERASE_T); o.nA1 = LH; o.nB0 = o.nB1 = 0;
    } else {
        o.nA0 = o.nA1 = 0; o.nB0 = 0; o.nB1 = ny0 + (int)((ny1 - ny0) * (u2 - OLD_ERASE_T) / OLD_ERASE_T);
    }
}

static void old_step() {
    old_step_core();
    OldState &o = s_old;
    old_needle_ends(o.angA, o.endA[0], o.endA[1], o.endA[2], o.endA[3]);
    old_needle_ends(o.angB, o.endB[0], o.endB[1], o.endB[2], o.endB[3]);
    snprintf(o.strA, sizeof o.strA, "%3d", o.numA % 1000);
    snprintf(o.strB, sizeof o.strB, "%3d", o.numB % 1000);
}

static void old_init() {
    for (int i = 0; i < OLD_NTICK; i++) {
        const int v = i * 10;
        OldTick &t = s_oldTick[i];
        const float a = old_angle((float)v) * 0.0174533f;
        const float r0 = s_oldR * (v % 20 == 0 ? 0.80f : 0.87f), r1 = s_oldR * 0.94f;
        t.x0 = CX + (int)lroundf(sinf(a) * r0); t.y0 = CY - (int)lroundf(cosf(a) * r0);
        t.x1 = CX + (int)lroundf(sinf(a) * r1); t.y1 = CY - (int)lroundf(cosf(a) * r1);
        t.color = v >= 100 ? TFT_RED : TFT_WHITE;
        t.label[0] = 0;
        if (v % 20 == 0) {
            snprintf(t.label, sizeof t.label, "%d", v);
            const int tw = (int)strlen(t.label) * 6 * s_oldTs - s_oldTs;
            const float rn = s_oldR * 0.66f;
            t.lx = CX + (int)lroundf(sinf(a) * rn) - tw / 2;
            t.ly = CY - (int)lroundf(cosf(a) * rn) - 4 * s_oldTs;
        }
    }
}

// Columns of an aliased one-pixel line in row y (Bresenham-like).
static inline bool line_cols(int y, int x0, int y0, int x1, int y1, int &xa, int &xb) {
    if (y0 > y1) { int t = y0; y0 = y1; y1 = t; t = x0; x0 = x1; x1 = t; }
    if (y < y0 || y > y1) return false;
    if (y0 == y1) { xa = x0 < x1 ? x0 : x1; xb = x0 < x1 ? x1 : x0; return true; }
    const float m = (float)(x1 - x0) / (y1 - y0);
    if (fabsf(m) <= 1) { xa = xb = (int)lroundf(x0 + m * (y - y0)); return true; }
    float xlo = x0 + m * (y - 0.5f - y0), xhi = x0 + m * (y + 0.5f - y0);
    if (xlo > xhi) { float t = xlo; xlo = xhi; xhi = t; }
    const int mn = x0 < x1 ? x0 : x1, mx = x0 < x1 ? x1 : x0;
    xa = clampi((int)lroundf(xlo + 0.01f), mn, mx);
    xb = clampi((int)lroundf(xhi - 0.01f), mn, mx);
    if (xb < xa) xb = xa;
    return true;
}

static inline void fill_cols(uint16_t *row, int xa, int xb, uint16_t c) {
    if (xa < 0) xa = 0;
    if (xb >= LW) xb = LW - 1;
    for (int x = xa; x <= xb; x++) row[x] = c;
}

// TFT_eSPI's drawString() in font 1 at size s.
static void glcd_text_row(uint16_t *row, int y, int tx, int ty, int s, const char *str, uint16_t color) {
    const int dy = y - ty;
    if (dy < 0 || dy >= 8 * s) return;
    const int bit = 1 << (dy / s);
    for (; *str; str++, tx += 6 * s)
        for (int c = 0; c < 5; c++)
            if (TFT_GLCD_FONT[(uint8_t)*str * 5 + c] & bit) fill_cols(row, tx + c * s, tx + c * s + s - 1, color);
}

static void old_draw_needle(uint16_t *row, int y, const int *e) {
    // Three one-pixel lines side by side, as the TFT_eSPI meter examples do.
    int xa, xb;
    if (line_cols(y, e[0], e[1], e[2], e[3], xa, xb)) fill_cols(row, xa - 1, xb + 1, TFT_RED);
}

HOT static void old_row(int y, uint16_t *row) {
    const OldState &o = s_old;
    memset(row, 0, LW * 2);                          // TFT_BLACK
    if (y >= o.wipe) return;                         // not painted yet
    // drawCircle(), twice.
    for (int ring = 0; ring < 2; ring++) {
        const float r = s_oldR - ring * 2;
        const float ady = fabsf((float)(y - CY));
        if (ady > r) continue;
        const float hHi = ady < 0.5f ? r : sqrtf(fmaxf(r * r - (ady - 0.5f) * (ady - 0.5f), 0));
        const float hLo = sqrtf(fmaxf(r * r - (ady + 0.5f) * (ady + 0.5f), 0));
        int a = (int)lroundf(hLo), b = (int)lroundf(hHi);
        if (b < a) b = a;
        fill_cols(row, CX - b, CX - a, TFT_WHITE);
        fill_cols(row, CX + a, CX + b, TFT_WHITE);
    }
    // Ticks every 10, numbers every 20.
    for (int i = 0; i < OLD_NTICK; i++) {
        const OldTick &t = s_oldTick[i];
        int xa, xb;
        if (line_cols(y, t.x0, t.y0, t.x1, t.y1, xa, xb)) fill_cols(row, xa, xb, t.color);
        if (t.label[0]) glcd_text_row(row, y, t.lx, t.ly, s_oldTs, t.label, TFT_WHITE);
    }
    glcd_text_row(row, y, 4, 4, 1, "TFT_eSPI-style sketch", TFT_DARKGREY);
    glcd_text_row(row, y, CX - (3 * 6 * s_oldMph - s_oldMph) / 2, CY + (int)(0.66f * R), s_oldMph, "MPH", TFT_WHITE);
    // The number: drawString(), right-aligned in three characters.
    int ny0, ny1;
    old_number_box(ny0, ny1);
    const int nx = CX - 3 * 6 * s_oldBig / 2;
    if (y >= o.nA0 && y < o.nA1) glcd_text_row(row, y, nx, ny0, s_oldBig, o.strA, TFT_GREEN);
    if (y >= o.nB0 && y < o.nB1) glcd_text_row(row, y, nx, ny0, s_oldBig, o.strB, TFT_GREEN);
    // The needle and its pivot.
    if (y >= o.aY0 && y < o.aY1) old_draw_needle(row, y, o.endA);
    if (y >= o.bY0 && y < o.bY1) old_draw_needle(row, y, o.endB);
    if (abs(y - CY) <= 4) {
        int h = (int)sqrtf(fmaxf(20.25f - (y - CY) * (y - CY), 0));
        fill_cols(row, CX - h, CX + h, TFT_WHITE);
    }
}

/* ================================================================ the raster speedometer */

// --- speed and the needle
static float s_mph = 0;              // the car's speed
static float s_needle = -135;        // the needle's angle (deg), sprung
static float s_needleV = 0;
static float s_glint = -10;          // the glint's position, in R across the dial (off when outside)

// Start the glint across the glass, unless one came too recently.
static void glint(void) {
    if (s_clock - s_lastGlint < GLINT_GAP) return;
    s_lastGlint = s_clock;
    s_glint = -1.6f;
}
static float s_flash = 0;            // the warp flash at the end, 0..1
static int   s_gear = 0;

static float new_speed(float t, int &gear) {
    gear = 0;
    if (t < LAUNCH) return 0;
    float u = t - LAUNCH;
    for (int g = 0; g < NGEARS; g++) {
        if (u < GEAR_S[g]) {
            gear = g + 1;
            float p = u / GEAR_S[g];
            return GEAR_V[g] + (GEAR_V[g + 1] - GEAR_V[g]) * (1 - (1 - p) * (1 - p) * 0.85f - 0.15f * (1 - p));
        }
        u -= GEAR_S[g];
        if (g < NGEARS - 1) {
            if (u < SHIFT_S) { gear = -(g + 1); return GEAR_V[g + 1] - 2.5f * sinf(3.14159f * u / SHIFT_S); }
            u -= SHIFT_S;
        }
    }
    gear = NGEARS;
    return GEAR_V[NGEARS] + 6.0f * u;     // still pulling
}

// new_speed() backwards: the first moment the run reaches mph (just before
// the launch for 0).  Within a gear, v = 1 - 0.85 q^2 - 0.15 q of the way
// up, q = 1 - p, so q comes from the quadratic formula.
static float time_at_speed(float mph) {
    if (mph <= 0) return LAUNCH;
    float t = LAUNCH;
    for (int g = 0; g < NGEARS; g++) {
        if (mph <= GEAR_V[g + 1]) {
            const float y = (mph - GEAR_V[g]) / (GEAR_V[g + 1] - GEAR_V[g]);
            const float q = (-0.15f + sqrtf(0.0225f + 3.4f * (1 - y))) / 1.7f;
            return t + clampf(1 - q, 0, 1) * GEAR_S[g];
        }
        t += GEAR_S[g] + (g < NGEARS - 1 ? SHIFT_S : 0);
    }
    return t + (mph - GEAR_V[NGEARS]) / 6.0f;
}

static inline float needle_target(float mph) {
    float v = mph > 203 ? 203 : mph;
    return -135.0f + 270.0f * v / 200.0f;
}

// --- per-frame tables
#define BGQ 128                      // steps of the background's glow
static uint16_t s_bg[2][17 * BGQ * 2] __attribute__((aligned(4)));
static bool     s_trUsed[17];        // the transmissions that occur
   // by row & 1: [transmission][glow][x & 1], dithered
static uint8_t  s_gx[LW], s_gy[LH];
static uint8_t  s_litA[1024], s_litP[1024];   // light level 0..32 by angle: arc, pie
static uint8_t  s_reflP[1024];       // the pie's fixed reflection
static uint32_t s_lcol[33][64];      // light colour by level and role (spread)
static float    s_sweepP[1024];      // the reflection that trails the needle, by how far behind it

struct NumNow { float cx, cy, s, inv, hx, hy; int w, h; const uint8_t *d; uint8_t *img; float imgS; uint32_t coreS, glowS; int glowL; int x0, x1, y0, y1; };
static NumNow s_num[16];             // img: the number at its present size, core << 4 | glow

// --- needle geometry for this frame
struct Needle { float dx, dy, nx, ny; float L, T, hw0, hw1, hwt, G, Ssoft, shx, shy; int lit; };
static Needle s_nd;
static uint32_t s_ndRidge, s_ndLit, s_ndDark, s_ndTailL, s_ndTailD, s_ndGlow;
static uint8_t s_glowTab[64];        // the needle's glow by distance from its edge

// --- the glass (the fixed reflection is in the dial; this is for the needle)
static int16_t  s_shY1[LW];          // the reflection's bottom, per column
static uint32_t s_shA[LW];           // its strength there: level = (a * (rows above the bottom)^2) >> 20
static int16_t  s_faceX0[LH], s_faceX1[LH];   // inside the glass, per row
static const uint32_t WHITE_S = 0x07E0F81Fu;

// --- stars
#define MAX_STARS 300
struct Star { float X, Y, Z; };
struct Seg { float x0, y0, x1, y1; float ymin, ymax; float invDx, invDy, invSy; uint32_t headS, tailS; uint8_t b; };
static Star s_star[MAX_STARS];
static Seg  s_seg[MAX_STARS];
static int  s_nStars = MAX_STARS, s_nSeg = 0;
static float s_starZ = 0;            // camera speed, world units a second
static float s_shutter = 0.03f;

static void star_respawn(Star &s, bool anywhere) {
    const float ax = (float)LW / LH * 1.05f;
    do {
        s.X = frand(-ax, ax);
        s.Y = frand(-1.05f, 1.05f);
    } while (fabsf(s.X) < 0.04f && fabsf(s.Y) < 0.04f);
    s.Z = anywhere ? frand(0.08f, 1.0f) : frand(0.9f, 1.0f);
}

static void stars_init() {
    s_nStars = 300;
    for (int i = 0; i < s_nStars; i++) star_respawn(s_star[i], true);
}

static void stars_step(float dt) {
    const float F = LH * 0.5f;
    const float zNear = 0.035f;
    int n = 0;
    const float warm = s_flash;
    // Fewer as the warp flash whites them out: it costs time of its own.
    const int nStars = (int)(s_nStars * (1 - 0.7f * s_flash));
    for (int i = 0; i < nStars; i++) {
        Star &s = s_star[i];
        s.Z -= s_starZ * dt;
        float hx = CX + s.X / s.Z * F, hy = CY + s.Y / s.Z * F;
        if (s.Z < zNear || hx < -8 || hx > LW + 8 || hy < -8 || hy > LH + 8) {
            star_respawn(s, false);
            continue;
        }
        float zt = s.Z + s_starZ * s_shutter;
        if (zt > 1.2f) zt = 1.2f;
        float tx = CX + s.X / zt * F, ty = CY + s.Y / zt * F;
        float near = 1 - s.Z;                          // 0 far .. 1 near
        float b = 0.12f + 0.88f * near * near;
        if (s.Z > 0.85f) b *= (1.0f - s.Z) / 0.15f;    // fade in from the far plane
        Seg &g = s_seg[n++];
        g.x0 = tx; g.y0 = ty; g.x1 = hx; g.y1 = hy;
        g.ymin = fminf(ty, hy) - 1.5f; g.ymax = fmaxf(ty, hy) + 1.5f;
        {   // reciprocals, so drawing has no divisions
            const float dx = hx - tx, dy = hy - ty;
            g.invDx = fabsf(dx) > 1e-4f ? 1.0f / dx : 0;
            g.invDy = fabsf(dy) > 1e-4f ? 1.0f / dy : 0;
            g.invSy = fabsf(dy) > 1e-4f ? dx / dy : 0;      // columns per row
        }
        int bi = clampi((int)(b * 32), 0, 32);
        g.b = (uint8_t)bi;
        g.headS = spreadRGB(190 + (int)(65 * warm), 215 + (int)(40 * warm), 255);
        g.tailS = spreadRGB(40 + (int)(150 * warm), 70 + (int)(140 * warm), 230);
    }
    s_nSeg = n;
}

static void glass_init() {
    const float r1 = 0.875f * R;
    const float ox2 = 0.24f * R, oy2 = 0.50f * R, r2 = 1.08f * R;
    for (int y = 0; y < LH; y++) {
        const float dy = y + 0.5f - CY;
        s_faceX0[y] = s_faceX1[y] = 0;
        if (fabsf(dy) >= r1) continue;
        const float h = sqrtf(r1 * r1 - dy * dy);
        s_faceX0[y] = (int16_t)ceilf(CX - h - 0.5f);
        s_faceX1[y] = (int16_t)(floorf(CX + h - 0.5f) + 1);
    }
    for (int x = 0; x < LW; x++) {
        const float dx = x + 0.5f - CX;
        s_shY1[x] = 0;
        s_shA[x] = 0;
        if (fabsf(dx) >= r1) continue;
        const float h1 = sqrtf(r1 * r1 - dx * dx);
        const float q2 = r2 * r2 - (dx - ox2) * (dx - ox2);
        const float top2 = q2 > 0 ? CY + oy2 - sqrtf(q2) : CY + h1;     // beside that circle: all the way down
        const int y0 = (int)ceilf(CY - h1 - 0.5f);
        const int y1 = (int)fminf(top2, CY + h1);
        if (y1 <= y0) continue;
        s_shY1[x] = (int16_t)y1;
        const float hx = 1 - smooth(-0.9f * R, 0.75f * R, dx);   // stronger to the left
        const float n = (float)(y1 - y0);
        s_shA[x] = (uint32_t)(1048576.0f * 6.5f * (0.35f + 0.65f * hx) / (n * n));
    }
}

static void new_init_tables() {
    // The background glow's shape: a Gaussian round the vanishing point.
    for (int x = 0; x < LW; x++) {
        float d = (x + 0.5f - CX) / (1.15f * R);
        s_gx[x] = (uint8_t)(255 * expf(-d * d));
    }
    for (int y = 0; y < LH; y++) {
        float d = (y + 0.5f - CY) / (1.0f * R);
        s_gy[y] = (uint8_t)(255 * expf(-d * d));
    }
    // The pie's glossy reflection: two soft highlights, as if from lights
    // above and to the right.
    for (int a = 0; a < 1024; a++) {
        float deg = -135.0f + 270.0f * a / 1023.0f;
        float h1 = (deg + 20) / 26, h2 = (deg - 75) / 11;
        s_reflP[a] = (uint8_t)clampi((int)(14 * expf(-h1 * h1) + 9 * expf(-h2 * h2)), 0, 32);
    }
    for (int i = 0; i < 1024; i++) {
        const float sweep = (i - 160) / 70.0f;
        s_sweepP[i] = 7 * expf(-sweep * sweep);
    }
    for (int i = 0; i < A->nNums && i < 16; i++) {
        const int32_t *m = A->numMeta + 5 * i;
        s_num[i].img = (uint8_t *)scene_alloc((size_t)(m[2] + 2) * (m[3] + 2));
        s_num[i].imgS = -1;
    }
    glass_init();
    stars_init();
}

static uint32_t speed_colour(float f, int &r, int &g, int &b) {
    // cyan -> violet -> magenta -> red, by the share of full scale
    struct { float f; int r, g, b; } st[] = {
        { 0.00f, 0, 200, 255 }, { 0.45f, 40, 150, 255 }, { 0.65f, 150, 80, 255 },
        { 0.78f, 255, 50, 190 }, { 0.86f, 255, 45, 40 }, { 1.0f, 255, 60, 20 } };
    int i = 0;
    while (i < 4 && f > st[i + 1].f) i++;
    float t = clampf((f - st[i].f) / (st[i + 1].f - st[i].f), 0, 1);
    r = (int)(st[i].r + (st[i + 1].r - st[i].r) * t);
    g = (int)(st[i].g + (st[i + 1].g - st[i].g) * t);
    b = (int)(st[i].b + (st[i + 1].b - st[i].b) * t);
    return spreadRGB(r, g, b);
}

static float s_f;                    // the speed as a share of full scale
static int s_cr, s_cg, s_cb;         // the lights' colour
static float s_ang;                  // the needle's angle as drawn

// The frame's state, before the workers share the rest.
static void new_step_begin(float dt) {
    const float t = s_pt;
    int gear;
    s_mph = new_speed(t, gear);
    if (s_sweep && !s_hold) {
        s_mph = SWEEP_MAX * 0.5f * (1 + cosf(s_sweepA));
    } else if (s_hold) {
        s_mph = s_holdNow;
        // Held: no glint while the finger moves; one, a while after it lifts.
        if (s_glintAt >= 0 && s_clock >= s_glintAt) { s_glintAt = -1; glint(); }
    } else {
        if (gear < 0 && s_gear > 0) glint();              // a shift: the glint sweeps
        if (t > 1.0f && t - dt <= 1.0f) glint();          // and once as the dial appears
    }
    s_gear = gear;
    if (s_glint > -5) { s_glint += dt * 4.2f; if (s_glint > 1.8f) s_glint = -10; }
    s_flash = s_sweep && !s_hold ? 0 : smooth(FLASH_AT, FLASH_AT + 0.55f, t);

    // The needle on a spring, a little under-damped.
    const float target = needle_target(s_mph);
    const int sub = 4;
    const float h = dt / sub, w = 26.0f, z = 0.55f;
    for (int i = 0; i < sub; i++) {
        float acc = w * w * (target - s_needle) - 2 * z * w * s_needleV;
        s_needleV += acc * h;
        s_needle += s_needleV * h;
    }
    float ang = s_needle;
    if (s_mph > 203) ang += 0.6f * sinf(s_clock * 63.0f) + 0.4f * sinf(s_clock * 97.0f);   // pinned on the stop: it buzzes
    const float aRad = ang * 0.0174533f;
    Needle &n = s_nd;
    n.dx = sinf(aRad); n.dy = -cosf(aRad);
    n.nx = cosf(aRad); n.ny = sinf(aRad);
    n.L = 0.84f * R; n.T = 0.17f * R;
    n.hw0 = 0.034f * R; n.hw1 = 0.007f * R; n.hwt = 0.028f * R;
    n.G = 0.07f * R; n.Ssoft = 0.03f * R;
    n.shx = 0.035f * R; n.shy = 0.06f * R;
    // Which side of the blade faces the light (top-left)?
    n.lit = (n.nx * -0.45f + n.ny * -0.75f) > 0;

    s_ang = ang;
    s_f = clampf(s_mph / 200.0f, 0, 1.08f);
    const float f = s_f;
    speed_colour(fminf(f, 1), s_cr, s_cg, s_cb);
    s_ndRidge = spreadRGB(255, 215, 170);
    s_ndLit = spreadRGB(255, 100, 45);
    s_ndDark = spreadRGB(150, 25, 12);
    s_ndTailL = spreadRGB(90, 92, 105);
    s_ndTailD = spreadRGB(35, 36, 44);
    s_ndGlow = spreadRGB(255, 70, 25);
    for (int i = 0; i < 64; i++) s_glowTab[i] = (uint8_t)((1 - i / 64.0f) * (1 - i / 64.0f) * (10 + 14 * f));

    // The stars' speed.
    s_starZ = 0.015f + 2.4f * f * f + 1.5f * s_flash;
    s_shutter = 0.02f + 0.07f * f + 0.06f * s_flash;
}

static void num_scale(NumNow &u);

// The lights' tables and the numbers.
static void new_step_main() {
    const float ang = s_ang;
    const int cr = s_cr, cg = s_cg, cb = s_cb;
    // The light tables.  na: the needle's place along the arc, 0..1023.
    const float na = clampf((ang + 135.0f) / 270.0f, 0, 1) * 1023.0f;
    const float on = smooth(0, 3, s_mph);
    // In the red zone the lights pulse, faded in so a touch hovering at the
    // line doesn't flicker it on and off.
    const float pulse = 1.0f - 0.18f * smooth(158, 168, s_mph) * (1 - sinf(s_clock * 18.0f));
    for (int a = 0; a < 1024; a++) {
        float d = na - a;                               // >0: behind the needle
        if (d <= -3) { s_litA[a] = s_litP[a] = 0; continue; }
        float edge = clampf((d + 3) / 6, 0, 1);        // soft leading edge
        float head = d > 0 ? fmaxf(0, 1 - d / 90.0f) : 0;
        float la = (0.72f + 0.28f * head) * edge * on * pulse;
        s_litA[a] = (uint8_t)clampi((int)(la * 32), 0, 32);
        float lp = (6 + s_reflP[a] + 9 * head + (d > 0 ? s_sweepP[(int)d] : 0)) * edge * on;
        s_litP[a] = (uint8_t)clampi((int)lp, 0, 32);
    }
    uint32_t *lcol = s_lcol[32];                    // at full strength
    for (int k = 1; k < 64; k++) {
        if (k < 40) {
            float s = k / 39.0f;
            // the arc's core runs hot: towards white at full intensity
            float wht = s > 0.8f ? (s - 0.8f) * 2.5f : 0;
            lcol[k] = spreadRGB((int)((cr + (255 - cr) * wht * 0.6f) * s), (int)((cg + (255 - cg) * wht * 0.6f) * s),
                                  (int)((cb + (255 - cb) * wht * 0.6f) * s));
        } else {
            float s = (k - 39) / 24.0f;
            lcol[k] = spreadRGB((int)(cr * 0.55f * s), (int)(cg * 0.55f * s), (int)(cb * 0.55f * s));
        }
    }
    lcol[0] = 0;
    for (int l = 0; l < 32; l++)
        for (int k = 0; k < 64; k++) s_lcol[l][k] = scaleS(lcol[k], (uint32_t)l);

    // The numbers: lit as the speed reaches them, swelling as it passes.
    for (int i = 0; i < A->nNums && i < 16; i++) {
        const int32_t *m = A->numMeta + 5 * i;
        NumNow &u = s_num[i];
        const float v = 20.0f * i;
        float L = i == 0 ? on : smooth(v - 6, v + 1, s_mph);
        float bump = (s_mph - v - 1) / 9.0f;
        u.s = 1.0f + 0.10f * L + 0.28f * expf(-bump * bump) * (i == 0 ? on : 1);
        if (u.s > NUM_MAX_SCALE) u.s = NUM_MAX_SCALE;
        if (fabsf(u.s - u.imgS) <= 0.002f) u.s = u.imgS;           // as it was
        u.cx = m[0] / 16.0f; u.cy = m[1] / 16.0f;
        u.w = m[2]; u.h = m[3];
        u.d = A->numData + m[4];
        u.inv = NUM_MAX_SCALE / u.s;
        u.hx = u.w * 0.5f / u.inv; u.hy = u.h * 0.5f / u.inv;
        u.x0 = (int)floorf(u.cx - u.hx); u.x1 = (int)ceilf(u.cx + u.hx);
        u.y0 = clampi((int)floorf(u.cy - u.hy), 0, LH); u.y1 = clampi((int)ceilf(u.cy + u.hy), 0, LH);
        const bool red = v >= 160;
        int r0 = 150, g0 = 158, b0 = 172;
        int r1 = red ? 255 : 255, g1 = red ? 120 : 255, b1 = red ? 100 : 255;
        u.coreS = spreadRGB((int)(r0 + (r1 - r0) * L), (int)(g0 + (g1 - g0) * L), (int)(b0 + (b1 - b0) * L));
        int gr, gg, gb;
        if (red) { gr = 255; gg = 50; gb = 30; } else speed_colour(fminf(v / 200.0f, 1), gr, gg, gb);
        u.glowS = spreadRGB(gr, gg, gb);
        u.glowL = (int)(L * 30);
        if (u.img && fabsf(u.s - u.imgS) > 0.002f) { u.imgS = u.s; num_scale(u); }
    }

}

// The background's colours: black, with the warp glow; a copy for each
// transmission of the dial, 0..16.
static void bg_tables() {
    const float f = s_f, gs = 0.08f + 0.6f * f * f + 0.6f * s_flash;
    // Each channel is c0 + c1 * glow, in 1/65536ths of its own steps.
    const float c0[3] = { 2 / 8.0f, 3 / 4.0f, 8 / 8.0f };
    const float c1[3] = { (25 + 40 * f) * gs / 8, 40 * gs / 4, 150 * gs / 8 };
    for (int tr = 1; tr <= 16; tr++) {
        if (!s_trUsed[tr]) continue;
        int32_t a[3], k[3];
        for (int i = 0; i < 3; i++) {
            a[i] = (int32_t)(c0[i] * tr * 4096.0f);
            k[i] = (int32_t)(c1[i] * tr * 4096.0f / (BGQ - 1));
        }
        uint16_t *o0 = s_bg[0] + tr * BGQ * 2, *o1 = s_bg[1] + tr * BGQ * 2;
        int32_t r = a[0], g = a[1], b = a[2];
        auto px = [&](int d) {                      // d: 0..3, the dither threshold
            const int32_t t = d * 16384 + 8192;
            return (uint16_t)(((r + t) >> 16) << 11 | ((g + t) >> 16) << 5 | ((b + t) >> 16));
        };
        for (int q = 0; q < BGQ; q++, r += k[0], g += k[1], b += k[2]) {
            *o0++ = px(0); *o0++ = px(2);
            *o1++ = px(3); *o1++ = px(1);
        }
    }
}

// A number at its present size, into its img (bilinear).
HOT static void num_scale(NumNow &u) {
    const int W = u.x1 - u.x0;
    const int32_t step = (int32_t)(u.inv * 65536);
    for (int y = u.y0; y < u.y1; y++) {
        uint8_t *o = u.img + (y - u.y0) * W;
        const float sv = (y + 0.5f - u.cy) * u.inv + u.h * 0.5f - 0.5f;
        const int iv = ifloor(sv);
        const uint8_t *r0 = iv >= 0 && iv < u.h ? u.d + iv * u.w : nullptr;
        const uint8_t *r1 = iv + 1 >= 0 && iv + 1 < u.h ? u.d + (iv + 1) * u.w : nullptr;
        const int wv1 = (int)((sv - iv) * 256), wv0 = 256 - wv1;
        int32_t su = (int32_t)(((u.x0 + 0.5f - u.cx) * u.inv + u.w * 0.5f - 0.5f) * 65536);
        for (int x = 0; x < W; x++, su += step) {
            const int iu = su >> 16;                       // floor (arithmetic shift)
            uint32_t q00 = 0, q01 = 0, q10 = 0, q11 = 0;
            if ((unsigned)iu < (unsigned)u.w) { if (r0) q00 = r0[iu]; if (r1) q10 = r1[iu]; }
            if ((unsigned)(iu + 1) < (unsigned)u.w) { if (r0) q01 = r0[iu + 1]; if (r1) q11 = r1[iu + 1]; }
            if (!(q00 | q01 | q10 | q11)) { o[x] = 0; continue; }
            const int wu1 = (su >> 8) & 255, wu0 = 256 - wu1;
            // core in bits 4-7, glow in 0-3
            const uint32_t core = (((q00 >> 4) * wu0 + (q01 >> 4) * wu1) * wv0 +
                                   ((q10 >> 4) * wu0 + (q11 >> 4) * wu1) * wv1) >> 16;   // 0..15
            const uint32_t glow = (((q00 & 15) * wu0 + (q01 & 15) * wu1) * wv0 +
                                   ((q10 & 15) * wu0 + (q11 & 15) * wu1) * wv1) >> 16;
            o[x] = (uint8_t)(core << 4 | glow);
        }
    }
}

/* ---------------------------------------------------------------- drawing */

// The dial's pictures are cut into strips, in PSRAM, for DMA to fetch.  A
// strip's block holds its rows' dialRgb, then their dialT, then their light data.
struct DialStrip { uint32_t at, bytes; int32_t n, px0, light0; };
static DialStrip s_dialStrip[SCENE_STRIPS];
static uint8_t  *s_dialData = nullptr;

static inline bool dial_row(int y) { return (unsigned)(y - A->dialY0) < (unsigned)A->dialH; }
static inline uint32_t light_at(int n) { return (uint32_t)(3 * n + 3) & ~3u; }    // where a block's light data starts

static bool dial_strips_init() {
    uint32_t total = 0;
    for (int pass = 0; pass < 2; pass++) {
        uint32_t at = 0;
        for (int s = 0; s < SCENE_STRIPS; s++) {
            DialStrip &d = s_dialStrip[s];
            int n = 0, nl = 0, px0 = -1, l0 = -1;
            for (int y = s * SCENE_STRIP; y < (s + 1) * SCENE_STRIP; y++) {
                if (!dial_row(y)) continue;
                const int dr = y - A->dialY0;
                const int32_t *m = A->dialRow + 3 * dr;
                if (m[1]) { if (px0 < 0) px0 = m[2]; n = m[2] + m[1] - px0; }
                for (int k = 0; k < A->lightRow[2 * dr + 1]; k++) {
                    const int32_t *run = A->lightRun + 3 * (A->lightRow[2 * dr] + k);
                    if (l0 < 0) l0 = run[2];
                    nl = run[2] + run[1] - l0;
                }
            }
            d.at = at; d.n = n; d.px0 = px0; d.light0 = l0;
            d.bytes = n ? (light_at(n) + nl * 2 + 63) & ~63u : 0;
            if (d.bytes > SCENE_AUX_MAX) return false;
            if (pass && n) {
                uint8_t *o = s_dialData + at;
                memcpy(o, A->dialRgb + px0, n * 2);
                memcpy(o + n * 2, A->dialT + px0, n);
                if (nl) memcpy(o + light_at(n), A->light + l0, nl * 2);
            }
            at += d.bytes;
        }
        total = at;
        if (!pass && !(s_dialData = (uint8_t *)picture_alloc(total))) return false;
    }
    picture_done(s_dialData, total);
    return true;
}

void scene_strip_source(int s, StripSource &src) {
    const DialStrip &d = s_dialStrip[s];
    src.base = nullptr;
    src.baseStride = 0;
    src.auxBytes = s_phase == 1 ? d.bytes : 0;
    src.aux = src.auxBytes ? s_dialData + d.at : nullptr;
}

// The dial's pixels in row y of strip d: how many (0: none), the first one's x,
// and where the row starts in the strip's dialRgb and dialT.
static inline int dial_span(int y, const DialStrip &d, int &x0, int &off) {
    if (!dial_row(y)) return 0;
    const int32_t *m = A->dialRow + 3 * (y - A->dialY0);
    if (!m[1]) return 0;
    x0 = m[0]; off = m[2] - d.px0;
    return m[1];
}

// The background, and the dial over it.  The S3 takes about 5 cycles for any
// store to internal RAM, so pixels are written two at a time.
HOT static void draw_base(int y, uint16_t *row, const DialStrip &d, const uint8_t *aux) {
    const uint16_t *tab = s_bg[y & 1];
    const uint32_t *clear = (const uint32_t *)tab + 16 * BGQ;
    const uint32_t gy = s_gy[y];
    const uint8_t *gx = s_gx;
    int x0 = LW, off = 0;
    const int n = dial_span(y, d, x0, off), x1 = x0 + n;
    // Outside the dial both pixels of a pair share a glow level.
    const int xa = (x0 + 1) & ~1, xb = n ? x1 & ~1 : LW;
    uint32_t *o = (uint32_t *)row;
    for (int x = 0; x < xa; x += 2) *o++ = clear[(gy * gx[x]) >> 9];
    if (!n) return;
    for (int x = xb; x < LW; x += 2) ((uint32_t *)row)[x >> 1] = clear[(gy * gx[x]) >> 9];
    const uint16_t *rgb = (const uint16_t *)aux + off - x0;
    const uint8_t *tt = aux + d.n * 2 + off - x0;
#define PX(x) (tt[x] ? rgb[x] + (uint32_t)tab[tt[x] * (BGQ * 2) + (((gy * gx[x]) >> 8) & ~1u) + ((x) & 1)] : (uint32_t)rgb[x])
    // (The sums can't carry from one colour into the next: see gen_assets.py.)
    if (x0 & 1) row[x0] = (uint16_t)PX(x0);
    for (int x = xa; x < xb; x += 2) {
        const uint32_t a = PX(x), b = PX(x + 1);
        *o++ = a | b << 16;
    }
    if (x1 & 1) row[x1 - 1] = (uint16_t)PX(x1 - 1);
#undef PX
}

// The stars across a strip's rows, over the dial: what shows through it.
HOT static void draw_stars(int s, uint16_t *dst, const uint8_t *aux) {
    const DialStrip &d = s_dialStrip[s];
    const int ys = s * SCENE_STRIP, ye = ys + SCENE_STRIP;
    const uint8_t *tr[SCENE_STRIP];                  // per row: the dial's transmission, indexed by x ...
    int16_t xa[SCENE_STRIP], xb[SCENE_STRIP];        // ... from xa to xb
    for (int r = 0; r < SCENE_STRIP; r++) {
        int x0 = 0, off = 0;
        const int n = dial_span(ys + r, d, x0, off);
        tr[r] = aux + d.n * 2 + off - x0;
        xa[r] = (int16_t)x0; xb[r] = (int16_t)(x0 + n);
    }
    // Star light at (x, y), w 0..32.
    auto put = [&](int x, int y, uint32_t c, int w) {
        if ((unsigned)x >= (unsigned)LW || w <= 0) return;
        const int r = y - ys;
        if (x >= xa[r] && x < xb[r]) w = (w * tr[r][x]) >> 4;
        if (!w) return;
        uint16_t &p = dst[r * LW + x];
        p = addS(p, scaleS(c, (uint32_t)w));
    };
    for (int k = 0; k < s_nSeg; k++) {
        const Seg &g = s_seg[k];
        if (g.ymax < ys || g.ymin > ye) continue;
        const float dx = g.x1 - g.x0, dy = g.y1 - g.y0;
        const float adx = fabsf(dx), ady = fabsf(dy);
        const int y0 = clampi(ifloor(g.ymin), ys, ye), y1 = clampi(iceil(g.ymax), ys, ye);
        for (int y = y0; y < y1; y++) {
            const float yc = y + 0.5f;
            if (adx < 0.7f && ady < 0.7f) {             // a point: a 2 x 2 splat
                const float fy = 1 - fabsf(g.y1 - yc);
                if (fy <= 0) continue;
                const float xx = g.x1 - 0.5f;
                const int xi = ifloor(xx);
                const float fx = xx - xi;
                put(xi, y, g.headS, (int)(g.b * fy * (1 - fx)));
                put(xi + 1, y, g.headS, (int)(g.b * fy * fx));
            } else if (ady >= adx) {                    // mostly down: two columns in this row
                const float t = (yc - g.y0) * g.invDy;
                if (t < 0 || t > 1) continue;
                const float xx = g.x0 + t * dx - 0.5f;
                const int xi = ifloor(xx);
                const float fx = xx - xi, bt = g.b * (0.15f + 0.85f * t);
                const uint32_t c = t > 0.75f ? g.headS : g.tailS;
                put(xi, y, c, (int)(bt * (1 - fx)));
                put(xi + 1, y, c, (int)(bt * fx));
            } else {                                    // mostly across: a run of columns
                // where the line's y is within 1 of this row's centre
                const float lo = g.x0 < g.x1 ? g.x0 : g.x1, hi = g.x0 < g.x1 ? g.x1 : g.x0;
                float a = lo, b = hi;
                if (g.invSy != 0) {
                    a = g.x0 + (yc - 1 - g.y0) * g.invSy; b = g.x0 + (yc + 1 - g.y0) * g.invSy;
                    if (a > b) { const float tt = a; a = b; b = tt; }
                    if (a < lo) a = lo;
                    if (b > hi) b = hi;
                }
                const int xs = clampi(ifloor(a), 0, LW), xe = clampi(iceil(b), 0, LW);
                float t = (xs + 0.5f - g.x0) * g.invDx, off = g.y0 + t * dy - yc;
                const float doff = g.invDx * dy;
                for (int x = xs; x < xe; x++, t += g.invDx, off += doff) {
                    if (t < 0 || t > 1) continue;
                    const float w = 1 - fabsf(off);
                    if (w > 0) put(x, y, t > 0.75f ? g.headS : g.tailS, (int)(g.b * w * (0.15f + 0.85f * t)));
                }
            }
        }
    }
}

HOT static void draw_light(int y, uint16_t *row, const DialStrip &d, const uint8_t *aux) {
    const int dr = y - A->dialY0;
    if ((unsigned)dr >= (unsigned)A->dialH) return;
    const int first = A->lightRow[2 * dr], cnt = A->lightRow[2 * dr + 1];
    for (int r = 0; r < cnt; r++) {
        const int32_t *run = A->lightRun + 3 * (first + r);
        uint16_t *o = row + run[0];
        const uint16_t *v16 = (const uint16_t *)(aux + light_at(d.n)) + (run[2] - d.light0);
        for (int i = 0; i < run[1]; i++) {
            const uint32_t v = v16[i], a = v >> 6, k = v & 63;
            const uint32_t lvl = k < 40 ? s_litA[a] : s_litP[a];
            if (lvl) o[i] = addS(o[i], s_lcol[lvl][k]);
        }
    }
}

HOT static void draw_numbers(int y, uint16_t *row) {
    for (int i = 0; i < A->nNums; i++) {
        const NumNow &u = s_num[i];
        if (y < u.y0 || y >= u.y1 || !u.img) continue;
        const int W = u.x1 - u.x0;
        const uint8_t *d = u.img + (y - u.y0) * W;
        uint16_t *o = row + u.x0;
        for (int x = 0; x < W; x++) {
            const uint32_t q = d[x];
            if (!q) continue;
            uint32_t p = spread(o[x]);
            const uint32_t core = q >> 4;
            if (core < 15 && u.glowL) p = sat(p + scaleS(u.glowS, ((q & 15) * u.glowL) >> 4));
            if (core) p = (((u.coreS - p) * ((core * 137) >> 6) + 0x02008010u) >> 5) + p;      // core * 32 / 15
            o[x] = unspread(p & SMASK);
        }
    }
}

// The columns of row y where a rotated rectangle around the pivot
// (px0, py0) -- |v| <= vmax, umin <= u <= umax -- lies.
static inline bool needle_cols(int y, float px0, float py0, float vmax, float umin, float umax, int &xa, int &xb) {
    const Needle &n = s_nd;
    const float py = y + 0.5f - py0;
    float lo = -1e9f, hi = 1e9f;
    auto clip = [&](float k, float a, float b) {     // a <= px*k <= b, the py term folded into a, b
        if (fabsf(k) < 1e-6f) { if (a > 0 || b < 0) { lo = 1; hi = 0; } return; }
        float p = a / k, q = b / k;
        if (p > q) { float t = p; p = q; q = t; }
        if (p > lo) lo = p;
        if (q < hi) hi = q;
    };
    clip(n.dx, umin - py * n.dy, umax - py * n.dy);
    clip(n.nx, -vmax - py * n.ny, vmax - py * n.ny);
    if (lo > hi) return false;
    xa = clampi(ifloor(px0 + lo - 0.5f), 0, LW);
    xb = clampi(iceil(px0 + hi - 0.5f) + 1, 0, LW);
    return xb > xa;
}

HOT static void draw_needle(int y, uint16_t *row) {
    const Needle &n = s_nd;
    const float F = 65536.0f;
    const float kw = (n.hw1 - n.hw0) / n.L;                 // the blade's half-width: hw0 + kw * u
    int xa, xb;
    // The shadow, offset down and to the right, soft.  How far a pixel is outside
    // the blade's edge is linear along the row, on each side of the blade:
    // two additions a pixel, in 1/65536ths.
    const float sx0 = CX + n.shx, sy0 = CY + n.shy;
    if (needle_cols(y, sx0, sy0, n.hw0 + n.Ssoft, -n.T - n.Ssoft, n.L + n.Ssoft, xa, xb)) {
        const float py = y + 0.5f - sy0, px = xa + 0.5f - sx0;
        const float uf = px * n.dx + py * n.dy, vf = px * n.nx + py * n.ny;
        const float sc = 15.0f * F / (2 * n.Ssoft);          // darkness 0..15 across the soft edge
        int32_t u = (int32_t)(uf * F), du = (int32_t)(n.dx * F);
        int32_t e1 = (int32_t)((n.hw0 + kw * uf + n.Ssoft - vf) * sc), d1 = (int32_t)((kw * n.dx - n.nx) * sc);
        int32_t e2 = (int32_t)((n.hw0 + kw * uf + n.Ssoft + vf) * sc), d2 = (int32_t)((kw * n.dx + n.nx) * sc);
        const int32_t uHi = (int32_t)((n.L - n.Ssoft) * F), uLo = (int32_t)((n.Ssoft - n.T) * F);
        const float inv2 = 1.0f / (2 * n.Ssoft);
        for (int x = xa; x < xb; x++, u += du, e1 += d1, e2 += d2) {
            int32_t c = e1 < e2 ? e1 : e2;
            if (c < 65536) continue;
            if (c > (15 << 16)) c = 15 << 16;
            if (u > uHi || u < uLo) {                        // the soft ends
                const float uu = u / F;
                c = (int32_t)(c * clampf((uu + n.T + n.Ssoft) * inv2, 0, 1) * clampf((n.L + n.Ssoft - uu) * inv2, 0, 1));
            }
            row[x] = unspread(scaleS(spread(row[x]), 32 - (uint32_t)(c >> 16)));
        }
    }
    // The glow and the blade.
    if (!needle_cols(y, (float)CX, (float)CY, n.hw0 + n.G, -n.T - 1, n.L + n.G * 0.5f, xa, xb)) return;
    const float py = y + 0.5f - CY, px = xa + 0.5f - CX;
    float u = px * n.dx + py * n.dy, v = px * n.nx + py * n.ny;
    const float invG = 1.0f / n.G, gs = 64 * F / n.G;
    int32_t e1 = (int32_t)((v - n.hw0 - kw * u) * gs), d1 = (int32_t)((n.nx - kw * n.dx) * gs);
    int32_t e2 = (int32_t)((-v - n.hw0 - kw * u) * gs), d2 = (int32_t)((-n.nx - kw * n.dx) * gs);
    const int32_t edge = (int32_t)(0.5f * gs);               // outside this: only glow
    for (int x = xa; x < xb; x++, u += n.dx, v += n.nx, e1 += d1, e2 += d2) {
        const int32_t e = e1 > e2 ? e1 : e2;                  // outside the blade's edge, 64ths of G
        const bool blade = u >= 0;
        if (blade && e > -edge) {                             // the glow
            const int k = e < 0 ? 0 : e >> 16;
            if (k < 64) {
                int gl = s_glowTab[k];
                if (u > n.L) gl = (int)(gl * clampf((n.L + n.G * 0.5f - u) * invG * 2, 0, 1));
                if (gl > 0) row[x] = addS(row[x], scaleS(s_ndGlow, gl));
            }
            if (e >= edge) continue;
        }
        const float hw = blade ? n.hw0 + kw * u : n.hwt;
        const float av = fabsf(v);
        const float cov = clampf(hw - av + 0.5f, 0, 1) * clampf(u + n.T + 0.5f, 0, 1) * clampf(n.L - u + 0.5f, 0, 1);
        if (cov <= 0) continue;
        const bool litSide = (v > 0) == (n.lit != 0);
        uint32_t c;
        if (blade) {                                          // from the ridge to the edge
            const uint32_t a = s_ndRidge, b = litSide ? s_ndLit : s_ndDark;
            const uint32_t w = av >= hw ? 32 : (uint32_t)(av / hw * 32);
            c = ((((b - a) * w + 0x02008010u) >> 5) + a) & SMASK;
        } else {
            c = litSide ? s_ndTailL : s_ndTailD;
        }
        const int g = s_shY1[x] - y;                          // the glass's reflection
        if (g > 0) c = sat(c + scaleS(WHITE_S, (s_shA[x] * (uint32_t)(g * g)) >> 20));
        row[x] = blend(row[x], c, (uint32_t)(cov * 32 + 0.5f));
    }
}

HOT static void draw_hub(int y, uint16_t *row) {
    const int hy = y - A->hubY0;
    if ((unsigned)hy >= (unsigned)A->hubN) return;
    const uint16_t *rgb = A->hubRgb + hy * A->hubN;
    const uint8_t *al = A->hubA + hy * A->hubN;
    uint16_t *o = row + A->hubX0;
    for (int i = 0; i < A->hubN; i++) {
        const uint32_t a = al[i];
        if (a) o[i] = a >= 32 ? rgb[i] : blend(o[i], spread(rgb[i]), a);
    }
}

static int s_digits[3], s_lead;              // the read-out: digits, and how many leading ones are ghosts
static int s_kmh[3], s_kmhN;
static uint32_t s_bigCore, s_bigGlow, s_bigGhost, s_smallS;

HOT static void draw_readout(int y, uint16_t *row) {
    // Big digits.
    const int br = y - A->bigY0;
    if ((unsigned)br < (unsigned)A->bigH) {
        for (int i = 0; i < 3; i++) {
            const uint8_t *d = A->big + (s_digits[i] * A->bigH + br) * A->bigW;
            uint16_t *o = row + A->bigX0 + (int)lroundf(i * A->bigAdv);
            const bool ghost = i < s_lead;
            for (int k = 0; k < A->bigW; k++) {
                const uint32_t q = d[k];
                if (!q) continue;
                uint16_t p = o[k];
                if (ghost) {
                    if (q >> 4) p = blend(p, s_bigGhost, ((q >> 4) * 32) / 15 / 3);
                } else {
                    if (q & 15) p = addS(p, scaleS(s_bigGlow, (q & 15) * 2));
                    if (q >> 4) p = blend(p, s_bigCore, ((q >> 4) * 32 + 7) / 15);
                }
                o[k] = p;
            }
        }
    }
    // km/h, right-aligned.
    const int sr = y - A->smallY0;
    if ((unsigned)sr < (unsigned)A->smallH) {
        for (int i = 3 - s_kmhN; i < 3; i++) {
            const uint8_t *d = A->small + (s_kmh[i] * A->smallH + sr) * A->smallW;
            uint16_t *o = row + A->smallX0 + (int)lroundf(i * A->smallAdv);
            for (int k = 0; k < A->smallW; k++)
                if (d[k]) o[k] = blend(o[k], s_smallS, (d[k] * 32 + 7) / 15);
        }
    }
}

HOT static void draw_glass(int y, uint16_t *row) {
    const int x0 = s_faceX0[y], x1 = s_faceX1[y];
    if (x1 <= x0) return;
    // The glint: a diagonal band across the glass.
    if (s_glint > -5) {
        const float w = 0.12f, k = 0.55f, iw = 1 / w, ir = 1 / R;
        const float c = k * (y + 0.5f - CY) * ir - s_glint;       // the band: |(x - CX) / R + c| < w
        const int a = clampi((int)(CX + (-w - c) * R), x0, x1), b = clampi((int)(CX + (w - c) * R) + 1, x0, x1);
        for (int x = a; x < b; x++) {
            float g = 1 - fabsf((x + 0.5f - CX) * ir + c) * iw;
            if (g > 0) row[x] = addS(row[x], scaleS(WHITE_S, (uint32_t)(g * g * 11)));
        }
    }
}

// The warp flash: every pixel moved toward white by f, as two byte tables
// (each channel's change is linear, so the high and low bytes' parts just
// add -- green's two parts stay inside its field).
static uint16_t s_fHi[256], s_fLo[256];
static bool s_flashOn = false;
static void flash_tables(float f) {
    s_flashOn = f > 0.004f;
    if (!s_flashOn) return;
    const float k = 1 - f;
    for (int h = 0; h < 256; h++) {
        int r = h >> 3, gh = (h & 7) << 3;
        int r2 = (int)(r * k + 31 * f + 0.5f), g2 = (int)(gh * k);
        s_fHi[h] = (uint16_t)(r2 << 11 | g2 << 5);
    }
    for (int l = 0; l < 256; l++) {
        int gl = l >> 5, b = l & 31;
        int g2 = (int)(gl * k + 63 * f + 0.5f), b2 = (int)(b * k + 31 * f + 0.5f);
        if (g2 > 63) g2 = 63;
        s_fLo[l] = (uint16_t)(g2 << 5 | b2);
    }
}

static void readout_step() {
    int v = (int)(s_mph + 0.5f);
    if (v > 999) v = 999;
    s_digits[0] = v / 100; s_digits[1] = v / 10 % 10; s_digits[2] = v % 10;
    s_lead = v >= 100 ? 0 : v >= 10 ? 1 : 2;
    int k = (int)(s_mph * 1.609344f + 0.5f);
    if (k > 999) k = 999;
    s_kmh[0] = k / 100; s_kmh[1] = k / 10 % 10; s_kmh[2] = k % 10;
    s_kmhN = k >= 100 ? 3 : k >= 10 ? 2 : 1;
    int r, g, b;
    speed_colour(fminf(s_mph / 200.0f, 1), r, g, b);
    s_bigGlow = spreadRGB(r, g, b);
    s_bigCore = spreadRGB(235, 248, 255);
    s_bigGhost = spreadRGB(60, 80, 110);
    s_smallS = spreadRGB(150, 190, 220);
}

/* ================================================================ phases */

static void enter_phase(int p) {
    s_phase = p;
    s_pt = 0;
    s_out = -1;
    s_sweep = false;
    if (p == 1) {
        s_mph = 0; s_needle = -135; s_needleV = 0; s_glint = -10; s_flash = 0; s_gear = 0;
        for (int i = 0; i < s_nStars; i++) star_respawn(s_star[i], true);
    } else {
        memset(&s_old, 0, sizeof s_old);
    }
}

bool scene_init(void) {
    if (!dial_strips_init()) return false;
    CX = A->cx; CY = A->cy; R = A->R;
    s_oldR = 0.95f * R;
    float u = 0;
    for (int g = 0; g < NGEARS; g++) u += GEAR_S[g] + (g < NGEARS - 1 ? SHIFT_S : 0);
    NEW_END_CLIMB = LAUNCH + u;
    FLASH_AT = NEW_END_CLIMB + 0.9f;
    new_init_tables();
    old_init();
    s_trUsed[16] = true;
    for (int i = 0; i < A->dialN; i++) s_trUsed[A->dialT[i]] = true;
    enter_phase(0);
    return true;
}

void scene_next_phase(void) { s_skip = true; }
int scene_phase(void) { return s_phase; }
const char *scene_phase_name(void) { return s_hold ? "hold" : NAMES[s_phase]; }
void scene_hold_speed(float mph) { s_holdReq = mph < 0 ? 0 : mph; }
void scene_hold_lifted(void) { s_liftReq = true; }
void scene_resume(void) { s_resumeReq = true; }
bool scene_holding(void) { return s_hold; }
float scene_hold_max(void) { return HOLD_MAX; }
float scene_speed_mph(void) { return s_phase == 1 ? s_mph : (float)s_old.shownV; }

float scene_brightness(void) {
    float b = s_pt / (s_phase == 0 ? 0.2f : NEW_FADE_IN);
    if (s_out >= 0) b = fminf(b, 1 - s_out / FADE_OUT);
    return clampf(b, 0, 1);
}

void scene_step_begin(float dt) {
    uint32_t t0 = CYC();
    if (dt > 0.1f) dt = 0.1f;
    s_dt = dt;
    s_clock += dt;
    if (s_clock > 3600) {
        s_clock -= 3600; s_lastGlint -= 3600;
        if (s_glintAt >= 0) s_glintAt = s_glintAt > 3600 ? s_glintAt - 3600 : 0;
    }
    float req = s_holdReq;
    s_holdReq = -1;
    const bool lift = s_liftReq;             // after the speed: lift-off may send both at once
    s_liftReq = false;
    if (req >= 0 && (s_phase == 0 || s_out >= 0)) {       // a touch skips the old speedometer ...
        if (s_phase == 0) s_skip = true;
        s_ignoreTouch = true;                // ... and does nothing more until it lifts
    }
    if (s_ignoreTouch) req = -1;
    if (lift) s_ignoreTouch = false;
    if (req >= 0) {
        s_glintAt = -1;                      // touched again: not yet
        if (!s_hold) {                       // the first touch: take over from wherever it is
            s_hold = true;
            s_holdNow = s_mph;
        }
        s_holdMph = clampf(req, 0, HOLD_MAX);
    }
    if (lift && s_hold) s_glintAt = s_clock + GLINT_AFTER_LIFT;
    if (s_resumeReq) {
        s_resumeReq = false;
        if (s_hold && (s_sweep || s_pt >= FLASH_AT)) {      // back to swinging, upward from this speed
            s_sweep = true;
            s_sweepA = 6.2831853f - acosf(clampf(2 * s_holdNow / SWEEP_MAX - 1, -1, 1));
        }
        s_hold = false;                      // (during the run: s_pt is already where it would be)
    }
    if (s_hold) {
        s_holdNow += (s_holdMph - s_holdNow) * (1 - expf(-dt / HOLD_SMOOTH));
        s_pt = time_at_speed(s_holdNow);
    } else if (s_sweep) {
        s_sweepA += dt * (3.1415927f / SWEEP_S);
        if (s_sweepA >= 6.2831853f) { s_sweepA -= 6.2831853f; glint(); }      // at the top again
    } else {
        s_pt += dt;
        if (s_phase == 1 && s_pt >= FLASH_AT) { s_sweep = true; s_sweepA = 0; }
        if (s_phase == 0 && s_pt >= OLD_SECONDS - FADE_OUT) s_skip = true;
    }
    if (s_skip) {
        s_skip = false;
        if (s_out < 0) s_out = 0;
    }
    if (s_out >= 0) {
        s_out += dt;
        if (s_out >= FADE_OUT) { s_hold = false; enter_phase(s_phase ^ 1); }
    }
    if (s_phase == 1) new_step_begin(dt);
    s_prof[0][SCENE_PROF_STEP] += CYC() - t0;
}

void scene_step_main(void) {
    uint32_t t0 = CYC();
    if (s_phase == 0) old_step();
    else { new_step_main(); readout_step(); flash_tables(s_flash * s_flash * 0.75f); }
    s_prof[0][SCENE_PROF_STEP] += CYC() - t0;
}

void scene_step_helper(void) {
    uint32_t t0 = CYC();
    if (s_phase == 1) { stars_step(s_dt); bg_tables(); }
    s_prof[1][SCENE_PROF_STEP] += CYC() - t0;
}

void scene_step(float dt) {
    scene_step_begin(dt);
    scene_step_main();
    scene_step_helper();
}

HOT void scene_render_strip(int s, uint16_t *dst, const uint8_t *aux, int worker) {
    const int y0 = s * SCENE_STRIP;
    volatile uint32_t *prof = s_prof[worker];
    if (s_phase == 0) {
        uint32_t t0 = CYC();
        for (int r = 0; r < SCENE_STRIP; r++) old_row(y0 + r, dst + r * LW);
        prof[SCENE_PROF_TEXT] += CYC() - t0;
        return;
    }
    const DialStrip &d = s_dialStrip[s];
    uint32_t cy[SCENE_PROF_N] = {};
    uint32_t t = CYC();
    auto lap = [&](int k) { const uint32_t now = CYC(); cy[k] += now - t; t = now; };
    for (int r = 0; r < SCENE_STRIP; r++) draw_base(y0 + r, dst + r * LW, d, aux);
    lap(SCENE_PROF_BASE);
    draw_stars(s, dst, aux);
    lap(SCENE_PROF_STARS);
    for (int r = 0; r < SCENE_STRIP; r++) {
        const int y = y0 + r;
        uint16_t *row = dst + r * LW;
        draw_light(y, row, d, aux);
        lap(SCENE_PROF_LIGHT);
        draw_numbers(y, row);
        lap(SCENE_PROF_NUMBERS);
        draw_needle(y, row);
        draw_hub(y, row);
        lap(SCENE_PROF_NEEDLE);
        draw_readout(y, row);
        if (s_flash < 0.5f) draw_glass(y, row);      // (lost in the white-out anyway)
        if (s_flashOn)                                // toward white: two look-ups
            for (uint32_t *o = (uint32_t *)row, *e = o + LW / 2; o < e; o++) {
                const uint32_t c = *o;
                *o = (uint32_t)(s_fHi[(c >> 8) & 255] + s_fLo[c & 255]) | (uint32_t)(s_fHi[c >> 24] + s_fLo[(c >> 16) & 255]) << 16;
            }
        lap(SCENE_PROF_TEXT);
    }
    for (int k = 0; k < SCENE_PROF_STEP; k++) prof[k] += cy[k];
}

void scene_take_profile(uint32_t out[SCENE_PROF_N]) {
    for (int k = 0; k < SCENE_PROF_N; k++) {
        out[k] = 0;
        for (int w = 0; w < SCENE_WORKERS; w++) { out[k] += s_prof[w][k]; s_prof[w][k] = 0; }
    }
}
