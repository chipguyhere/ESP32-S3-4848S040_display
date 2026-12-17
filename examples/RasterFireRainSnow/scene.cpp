/*
 * scene.cpp - Fire and smoke, a thunderstorm at sunset, and snowfall, over a
 * perspective grid that creeps toward the viewer.  See scene.h.
 *
 * Ported from the example of the same name in chipguy_ESP32-CYD-Resistive_display.
 * Those panels are driven sideways, so there the picture is drawn in columns.
 * Here the panel scans the picture's own rows, top to bottom, so everything
 * below works a ROW at a time, left to right, straight into the strip buffer.
 *
 * The frame, 480 x 480:
 *   rows 0 .. HZ-1   the backdrop: sky, sun or moon, stars or clouds, mountains
 *   rows HZ .. LH-1  the ground: a ground plane seen from a camera KX units
 *                    up with a focal length of KZ / KX pixels.  Lines on it
 *                    are anti-aliased by the exact share of each pixel's
 *                    footprint they cover, so they fade to an even tint where
 *                    they get too fine.
 * and on top, per scene:
 *   fire   burning logs; flames from a heat field (a cooling-map fire, run
 *          at a fixed 30 Hz, scaled up bilinearly as it is drawn); smoke
 *          puffs that rise, grow, drift and fade; sparks; the fire's
 *          flickering light on the ground
 *   storm  rain streaks at depths, each falling to the ground row of its
 *          depth and splashing there (a ring and a few droplets); wet ground
 *          reflecting the sky, rippled; lightning with branching bolts
 *   snow   flakes at depths, swaying in a gusting wind; where they land they
 *          stay on the ground and ride it toward the viewer, fading
 *
 * Sizes were laid out for a 320 x 240 picture and are scaled by K (2).
 *
 * Speed:
 *   - What doesn't move is composed once, when a scene starts: the fire's
 *     and the storm's sky with the mountains over it, as one picture in PSRAM
 *     (s_still).  DMA copies a strip of it into the strip buffer before drawing
 *     starts (scene_strip_source()), at no CPU time.  What moves behind the
 *     mountains -- stars, moon, sun -- only adds light, so it is added on top,
 *     weighted by how much sky shows at each pixel (s_clear, fetched the same
 *     way).
 *   - The snow's clouds drift: they and the sky behind them are one wide picture
 *     in PSRAM, read from a little further along each time (s_cloudSky).
 *   - The snow's mountains grow, so they are drawn each frame, from layers
 *     fetched by DMA too.
 *   - The ground's converging lines never move, so their coverage of each
 *     pixel is worked out once (g_vq, mirrored about the centre; fetched by DMA).  Each
 *     frame a colour table per ground row (g_lut, 33 coverages) folds in the
 *     moving cross lines, the fog and the lightning; a ground pixel is then a
 *     look-up -- plus, for the fire's light and the wet reflection, a little more.
 *   - The wet ground mirrors the backdrop from a half-width copy of it that
 *     the backdrop's strips leave behind as they are drawn.  Strips are drawn in
 *     parallel, so some of that copy is from the frame before; nobody can tell,
 *     in rippling water.
 *   - No trigonometry or square roots per pixel.
 *
 * Copyright (c) 2026 chipguyhere
 * MIT License
 */

#pragma GCC optimize ("O2")

#include "scene.h"
#include "assets.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>

// The drawing runs from internal RAM on the ESP32: code in flash would be
// fetched through a cache it shares with everything else.
#if defined(ARDUINO)
#include <esp_attr.h>
#include <esp_cpu.h>
#define HOT IRAM_ATTR
#define CYC() esp_cpu_get_cycle_count()
#include <esp_heap_caps.h>
#include <esp_cache.h>
#else
#define HOT
#define CYC() 0u
#endif

// Pictures: PSRAM, for DMA to read.
static void *picture_alloc(size_t n) {
#if defined(ARDUINO)
    return heap_caps_aligned_alloc(64, n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
#else
    return malloc(n);
#endif
}
// Written: out of the CPU's cache and into PSRAM itself, where DMA reads.
// p and n: multiples of 64.
static void picture_done(void *p, size_t n) {
#if defined(ARDUINO)
    esp_cache_msync(p, n, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
#else
    (void)p; (void)n;
#endif
}

// Profile: CPU cycles per stage (see scene.h), per worker,
// since scene_take_profile().
static volatile uint32_t s_prof[SCENE_WORKERS][SCENE_PROF_N];

// (The RISC-V toolchain's headers define HZ, the system tick rate; here it
// is the horizon row.)
#ifdef HZ
#undef HZ
#endif

#define MAX_GR (SCENE_H - ASSET_HZ)
#define NQ 33                     // vertical-line coverages in the ground table: 0..32

#define LW SCENE_W
#define LH SCENE_H
#define CX (LW / 2)
#define K  2.0f                  // scale against the 320 x 240 layout
static int HZ = ASSET_HZ, GR = LH - ASSET_HZ;

// The ground plane.  A pixel row dy below the horizon is at depth KZ / dy;
// a pixel column dx from CX at lateral position dx * KX / dy.
#define KZ (400.0f * K)
#define KX 2.0f
#define LINE_Z 0.07f            // width of the lines across (world units; spacing 1)
#define LINE_X 0.05f            // width of the lines toward the horizon
#define GROUND_SPEED 1.1f       // world units a second toward the viewer

/* ================================================================ helpers */

static uint32_t s_rng = 0x9E3779B9u;
static inline uint32_t rnd() {
    uint32_t x = s_rng;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    return s_rng = x;
}
static inline float frand(float a, float b) { return a + (rnd() >> 8) * (1.0f / 16777216.0f) * (b - a); }
static inline float clampf(float v, float a, float b) { return v < a ? a : v > b ? b : v; }
static inline int clampi(int v, int a, int b) { return v < a ? a : v > b ? b : v; }

// In RAM, not flash: every dithered pixel reads it, and flash-cache misses
// are expensive while the other core streams the backdrops.
static uint8_t BAYER[4][4] = { { 0, 8, 2, 10 }, { 12, 4, 14, 6 }, { 3, 11, 1, 9 }, { 15, 7, 13, 5 } };

static inline uint16_t pack(int r, int g, int b) {
    r = r > 255 ? 255 : r < 0 ? 0 : r;
    g = g > 255 ? 255 : g < 0 ? 0 : g;
    b = b > 255 ? 255 : b < 0 ? 0 : b;
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}
static inline uint16_t packd(int r, int g, int b, int d) {      // ordered-dithered, d = 0..15
    return pack(r + (d >> 1), g + (d >> 2), b + (d >> 1));
}
static inline int R8(uint16_t c) { return (c >> 8) & 0xF8; }
static inline int G8(uint16_t c) { return (c >> 3) & 0xFC; }
static inline int B8(uint16_t c) { return (c << 3) & 0xF8; }

// RGB565 "spread" into a 32-bit word with room above each field:
// B bits 0-4, R bits 11-15, G bits 21-26.
#define SMASK 0x07E0F81Fu
static inline uint32_t spread(uint16_t c) { return (c | ((uint32_t)c << 16)) & SMASK; }
static inline uint16_t unspread(uint32_t s) { return (uint16_t)(s | (s >> 16)); }
// fgS over bg at alpha a/32, rounded (+16 in each field): truncated, every
// channel would lean half a step toward the background -- and as green's
// steps are half the size of red's and blue's, faint overlays would tint.
static inline uint16_t blend(uint16_t bg, uint32_t fgS, uint32_t a) {
    uint32_t b = spread(bg);
    uint32_t r = ((((fgS - b) * a + 0x02008010u) >> 5) + b) & SMASK;
    return unspread(r);
}
// Between spread colours a and b at w/32, rounded.
static inline uint32_t lerpS(uint32_t a, uint32_t b, uint32_t w) {
    return ((((b - a) * w + 0x02008010u) >> 5) + a) & SMASK;
}
// The sum of two spread words, each field clamped at its maximum.
static inline uint32_t sat(uint32_t s) {
    uint32_t oBR = s & 0x00010020u, oG = s & 0x08000000u;   // carries out of B, R and G
    return (s | (oBR - (oBR >> 5)) | (oG - (oG >> 6))) & SMASK;
}
// spread * a/32 (a 0..32).
static inline uint32_t scaleS(uint32_t s, uint32_t a) { return ((s * a) >> 5) & SMASK; }
static inline uint16_t add(uint16_t c, int r, int g, int b) {
    return pack(R8(c) + r, G8(c) + g, B8(c) + b);
}
static inline int ifloor(float v) { int i = (int)v; return i - (v < i); }

static float hash2(int x, int y, uint32_t seed) {
    uint32_t v = (uint32_t)x * 374761393u + (uint32_t)y * 668265263u + seed * 2246822519u;
    v = (v ^ (v >> 13)) * 1274126177u;
    return ((v ^ (v >> 16)) & 0xFFFF) / 65535.0f;
}
static float vnoise1(float x, uint32_t seed) {     // smooth 1D value noise, 0..1
    int i = (int)floorf(x);
    float f = x - i;
    f = f * f * (3 - 2 * f);
    float a = hash2(i, 0, seed), b = hash2(i + 1, 0, seed);
    return a + (b - a) * f;
}
static float vnoise2(float x, float y, uint32_t seed) {
    int xi = (int)floorf(x), yi = (int)floorf(y);
    float fx = x - xi, fy = y - yi;
    fx = fx * fx * (3 - 2 * fx);
    fy = fy * fy * (3 - 2 * fy);
    float a = hash2(xi, yi, seed), b = hash2(xi + 1, yi, seed);
    float c = hash2(xi, yi + 1, seed), d = hash2(xi + 1, yi + 1, seed);
    float top = a + (b - a) * fx;
    return top + ((c + (d - c) * fx) - top) * fy;
}

/* ================================================================ state */

static const SceneAsset *s_asset = &ASSET_FIRE;  // the phase's backdrop: sky and mountains
static uint16_t *s_still = nullptr;     // fire, storm: the sky with the mountains over it, HZ rows
static uint8_t  *s_clear = nullptr;     // ... and how much light from behind shows at each pixel, 0..32

// Two render workers draw strips at once, each into its own buffer (per task:
// thread-local).
static __thread uint16_t *s_dst;        // row s_y0, x 0
static __thread int       s_y0;
static inline uint16_t *rowp(int y) { return s_dst + (y - s_y0) * LW; }

/* ---------------------------------------------------------------- the mountains' zoom */

// The mountains come slowly toward the viewer: scaled by s_zoom about the
// vanishing point on the horizon, sampled bilinearly from the layer.  Per
// frame, the layer row (and 32nds between it and the next) for each sky row,
// and the layer column for each picture column.
// Scale reached at the end of a scene, above 1: fire, storm, snow.
// Only the snow's: at a lower frame rate (scene_min_periods()), which snow hides well.
static const float ZOOM_GROWTH[3] = { 0.0f, 0.0f, 0.70f };
static float   s_zoom = 1;
static int16_t g_mRow[LH];
static uint8_t g_mFy[LH];
static int16_t g_mCol[LW];
static uint16_t g_mFx[LW] __attribute__((aligned(16)));
static int16_t g_mInv[LW + 9];       // ... and the first picture column at or right of each layer column

static void zoom_step() {
    const SceneAsset &A = *s_asset;
    const float inv = A.scale / s_zoom;                              // layer pixels per picture pixel
    for (int y = 0; y < HZ; y++) {
        float r = A.lhz - (HZ - (y + 0.5f)) * inv - 0.5f - A.mtop;  // layer row
        if (r < 0) r = 0;
        int ri = (int)r;
        if (ri > A.mh - 1) ri = A.mh - 1;
        g_mRow[y] = (int16_t)ri;
        g_mFy[y] = (uint8_t)((r - ri) * 32 + 0.5f);
    }
    for (int x = 0; x < LW; x++) {
        float c = A.lw * 0.5f + (x + 0.5f - CX) * inv - 0.5f;
        if (c < 0) c = 0;
        int ci = (int)c;
        if (ci > A.lw - 2) ci = A.lw - 2;
        g_mCol[x] = (int16_t)ci;
        g_mFx[x] = (uint16_t)((c - ci) * 32 + 0.5f);
    }
    for (int c = 0, x = 0; c < LW + 9; c++) {
        while (x < LW && g_mCol[x] < c) x++;
        g_mInv[c] = (int16_t)x;
    }
}

// The sky row at which layer row r lands at the current zoom.
static inline float zoom_row(float r) {
    return HZ - (s_asset->lhz - (s_asset->mtop + r)) * s_zoom / s_asset->scale;
}

// The mountains' top at column x (for the lightning to strike).
static int mountain_top(int x) {
    int c = g_mCol[clampi(x, 0, LW - 1)];
    return clampi((int)zoom_row(s_asset->mfirst[c] + 1), 0, HZ - 1);
}

static int   s_phase = 0;
static float s_pt = 0;             // seconds into the phase
// Seconds into the current scene (restarted at each scene change, in the
// dark): the sway, wind, ripples and flicker take sinf() of it, and an
// ever-growing argument made sinf() slower by the minute (and would cost
// precision in the end).
static float s_time = 0;
static float s_groundZ = 0;        // the grid's travel, 0..1
static volatile bool s_skip = false;
static float s_out = -1;           // seconds into an early fade out (scene_next_phase()), or -1

/* ================================================================ per-scene memory */

// Only one scene runs at a time, so their simulations share this memory
// (each scene's enter function sets its part up).  
#define FIRE_WIDE 1.25f          // the fire's width against the original 56-cell design
#define FW 70                    // fire: heat field (56 * FIRE_WIDE)
#define FH 72
#define NPUFF 24
#define NEMBER 48
#define NDROP 210
#define NSPLASH 180
#define NFLAKE 340
#define NLANDED 320
static int s_nflake = NFLAKE;             // flakes in use (fewer on the larger panel)
static int s_ndrop = NDROP;               // raindrops in use (likewise)

// The smoke is composited once a frame into a coarse grid of SMOKE_G-pixel
// cells, and each pixel blends one bilinear sample of it: far cheaper than
// blending every puff at every pixel it covers.
#define SMOKE_G  4
#define SMOKE_GW (LW / SMOKE_G + 2)
#define SMOKE_GH (LH / SMOKE_G + 2)

#define NSTAR 640
// The firelight on the ground: GLOW_LEVELS colour tables -- the ground plus
// the light at 1/4, 2/4, 3/4 and full strength -- for the rows it reaches (at
// most GLOW_ROWS), by a quarter of the vertical lines' coverage steps (NQ4).
// Each column's strength falls between two levels and is ordered-dithered
// between them (2 x 2), so the falloff to the sides is smooth.
#define GLOW_LEVELS 4
#define GLOW_ROWS  170
#define NQ4        9

// The ground's far three quarters reflect, from the horizon up (and a little
// more, for the ripples).
#define MIRROR_Y0 80
#define MIRROR_H  ((ASSET_HZ - MIRROR_Y0) / 2)

struct Puff { float x, y, r, vx, vy, age, life, a0, wob; uint8_t tex; bool live; };
struct Ember { float x, y, vx, vy, age, life; bool live; };
struct Drop { float x, y, sp, len, yG, a; };
struct Splash { float x, y, s, age, life, dvx[3], dvy[3]; uint8_t nd; bool live; };
struct Flake { float x, y, sp, r, amp, ph, freq, a, yG, sc, sx; };
struct Landed { float X, z, age, life, a, sx, sy, r; bool live; };

static union {
    struct {
        uint8_t heat[FH][FW];
        Puff    puff[NPUFF];
        Ember   ember[NEMBER];
        uint8_t smokeA[SMOKE_GH][SMOKE_GW];   // smoke: opacity per cell
        uint8_t smokeW[SMOKE_GH][SMOKE_GW];   // ... and how warm (lit by the fire)
        int16_t starX16[NSTAR], starY16[NSTAR];
        uint8_t starA[NSTAR];
        int16_t starHead[LH];        // per row: a list of the stars whose upper half is in it
        int16_t starNext[NSTAR];
        uint16_t glowLut[GLOW_LEVELS][GLOW_ROWS * NQ4];  // the ground's colours at each firelight level
    } f;
    struct {
        Drop   drop[NDROP];
        Splash splash[NSPLASH];
        uint16_t mirror[MIRROR_H][LW / 2];            // the backdrop for the wet ground: every other pixel each way
    } r;
    struct {
        Flake  flake[NFLAKE];
        Landed landed[NLANDED];
    } s;
} U;
#define s_heat   U.f.heat
#define s_puff   U.f.puff
#define s_ember  U.f.ember
#define s_smokeA U.f.smokeA
#define s_smokeW U.f.smokeW
#define s_glowLut U.f.glowLut
#define s_starX16  U.f.starX16
#define s_starY16  U.f.starY16
#define s_starA    U.f.starA
#define s_starHead U.f.starHead
#define s_starNext U.f.starNext
#define s_drop   U.r.drop
#define s_splash U.r.splash
#define s_mirror U.r.mirror
#define s_flake  U.s.flake
#define s_landed U.s.landed

/* ================================================================ the ground */

static int32_t  g_s[MAX_GR];       // world X per pixel at this row, 16.16
static uint32_t g_invS[MAX_GR];    // 256 / s, for the coverage
static uint8_t  g_hcov[MAX_GR];    // the cross lines' coverage of this row, 0..255
static float    g_fog[MAX_GR];
static int16_t  g_base[MAX_GR][3], g_line[MAX_GR][3];
static uint8_t  g_reflK[MAX_GR];   // storm: reflection strength, /32
static uint8_t  g_reflY[MAX_GR];   // storm: the row of s_mirror in this one, rippled
static uint32_t g_glowS[MAX_GR];   // fire: the firelight at this row, spread, at full strength
static uint16_t g_lut[MAX_GR * NQ];// this frame's ground colour by row and line coverage
static uint8_t *g_vq = nullptr;    // [j * LW / 2 + |dx|]: the converging lines' coverage, 0..32

#define WLX_F ((int32_t)(LINE_X * 65536))

static inline int32_t lineG(int32_t v) {      // integral of the lines' coverage up to v
    int32_t f = v & 0xFFFF;
    return (v >> 16) * WLX_F + (f < WLX_F ? f : WLX_F);
}
static inline float lineF(float z) {
    float fl = floorf(z), fr = z - fl;
    return fl * LINE_Z + (fr < LINE_Z ? fr : LINE_Z);
}

static void ground_tables_init() {
    for (int j = 0; j < GR; j++) {
        float dy = j + 0.5f;
        float s = KX / dy;
        g_s[j] = (int32_t)(s * 65536.0f);
        g_invS[j] = (uint32_t)(256.0f / s);
        g_fog[j] = expf(-dy / (16.0f * K));
        g_reflK[j] = (uint8_t)((70 + 110 * g_fog[j]) / 8);
    }
    // The converging lines' coverage of each pixel; symmetric about CX
    // (pixel dx and pixel -dx-1 mirror each other).  Sized once for the
    // most ground any scene has.
    if (!g_vq) g_vq = (uint8_t *)picture_alloc((size_t)(LW / 2) * MAX_GR);
    if (!g_vq) return;
    for (int dx = 0; dx < LW / 2; dx++)
        for (int j = 0; j < GR; j++) {
            int32_t s = g_s[j];
            int32_t xa = dx * s + WLX_F / 2;
            uint32_t dG = (uint32_t)(lineG(xa + s) - lineG(xa));
            int v = (int)((dG * g_invS[j]) >> 16);             // 0..256
            g_vq[j * (LW / 2) + dx] = (uint8_t)((v + 4) >> 3);
        }
    picture_done(g_vq, (size_t)(LW / 2) * GR);
}

// The ground's colours for a phase: base and lines near, blending into
// `haze` toward the horizon.
static void ground_colors(const float base[3], const float line[3], const float haze[3]) {
    for (int j = 0; j < GR; j++) {
        float f = g_fog[j];
        for (int k = 0; k < 3; k++) {
            g_base[j][k] = (int16_t)(base[k] + (haze[k] - base[k]) * f);
            g_line[j][k] = (int16_t)(line[k] + (haze[k] - line[k]) * f);
        }
    }
}

static float s_flash = 0;          // storm: lightning, 0..1
// Storm: the light as the sun goes -- unchanged, then reddening, then toward
// night (per channel, /32) -- applied to the backdrop and the ground.
static int s_tintR = 32, s_tintG = 32, s_tintB = 32;

// Per frame: the cross lines' coverage of each row, then the colour table.
static void ground_step() {
    const int fl = s_phase == 1 ? (int)(s_flash * 255) : 0;
    const int lineShift = s_phase == 1 ? 9 : 8;     // wet ground: lines at half strength
    for (int j = 0; j < GR; j++) {
        float za = KZ / (j + 1.0f), zb = KZ / (j > 0 ? (float)j : 0.35f);
        za += s_groundZ; zb += s_groundZ;
        int hc = (int)clampf((lineF(zb) - lineF(za)) / (zb - za) * 255.0f, 0, 255);
        g_hcov[j] = (uint8_t)hc;
        const int16_t *b = g_base[j], *l = g_line[j];
        uint16_t *lut = &g_lut[j * NQ];
        const int d = BAYER[j & 3][(j >> 2) & 3];
        for (int q = 0; q < NQ; q++) {
            int vc = q * 8;
            int c = hc + vc - ((hc * vc) >> 8);
            int r = b[0] + (((l[0] - b[0]) * c) >> lineShift);
            int g = b[1] + (((l[1] - b[1]) * c) >> lineShift);
            int bb = b[2] + (((l[2] - b[2]) * c) >> lineShift);
            if (s_phase == 1) { r = (r * s_tintR) >> 5; g = (g * s_tintG) >> 5; bb = (bb * s_tintB) >> 5; }
            if (fl) { r += (fl * 50) >> 8; g += (fl * 48) >> 8; bb += (fl * 62) >> 8; }
            lut[q] = packd(r, g, bb, d);
        }
    }
}

/* ================================================================ fire */

#define COOL_H 128                // cooling map rows (it repeats every 4.3 s)
#define FIRE_HZ 30.0f
#define PT 32                                // puff texture size

static int     s_fireCX, s_fireBaseY;        // where the fire stands
static int     s_fireX0, s_fireY0, s_fireW, s_fireH;   // the flames' rectangle
static int32_t s_fireStep;                   // heat cells per pixel, 16.16
static uint8_t s_cool[COOL_H][FW];
static uint8_t s_fshape[FW];
static uint32_t s_palS[256];                 // flame colour by heat, spread
static int     s_coolOff = 0;
static float   s_fireAcc = 0;
static float   s_flicker = 1;               // the fire's light, about 1
static uint8_t s_glowY[MAX_GR];
static int     s_glowJ0 = 0, s_glowJ1 = 0;      // the ground rows the firelight reaches
static uint8_t s_glowLv[4][LW];     // by row (y & 3): each column's level (0: none, 1..4)
static float   s_puffAcc = 0, s_emberAcc = 0;
static uint8_t s_puffTex[4][PT][PT];
static int s_smX0 = 0, s_smX1 = -1, s_smY0 = 0, s_smY1 = -1;   // cells in use (inclusive)
static uint32_t s_smokeS[4];                                     // colours, cool to warm
static void smoke_build();

struct Log { float ax, ay, bx, by, r; };
// Laid out for 320 x 240 with the fire at (152, 214); placed by fire_layout().
static const Log LOGS0[] = {
    { 118, 217, 180, 206, 5.0f },
    { 128, 205, 186, 219, 4.5f },
    { 146, 221, 160, 202, 4.0f },
};
#define NLOGS (int)(sizeof LOGS0 / sizeof LOGS0[0])

// The logs don't move: drawn once into a sprite -- coverage, bark colour,
// and how much each pixel glows with the fire.
struct LogPx { uint16_t bark; uint8_t cov, ember; };
static LogPx *s_logPx = nullptr;
static int    s_logX0, s_logY0, s_logW, s_logH;

static void fire_layout() {
    s_fireCX = (int)lroundf(LW * (152.0f / 320));
    s_fireBaseY = (int)lroundf(LH * (214.0f / 240));
    const float scale = 2 * K;                               // pixels per heat cell
    s_fireW = (int)lroundf(FW * scale);
    s_fireH = (int)lroundf(FH * scale);
    s_fireX0 = s_fireCX - s_fireW / 2;
    s_fireY0 = s_fireBaseY - s_fireH + (int)lroundf(6 * K);
    s_fireStep = (int32_t)(65536 / scale);
    Log logs[NLOGS];
    float xa = 1e9f, xb = -1e9f, ya = 1e9f, yb = -1e9f;
    for (int i = 0; i < NLOGS; i++) {
        const Log &L = LOGS0[i];
        logs[i] = { s_fireCX + (L.ax - 152) * K * FIRE_WIDE, s_fireBaseY + (L.ay - 214) * K,
                    s_fireCX + (L.bx - 152) * K * FIRE_WIDE, s_fireBaseY + (L.by - 214) * K, L.r * K };
        xa = fminf(xa, fminf(logs[i].ax, logs[i].bx) - logs[i].r - 1);
        xb = fmaxf(xb, fmaxf(logs[i].ax, logs[i].bx) + logs[i].r + 1);
        ya = fminf(ya, fminf(logs[i].ay, logs[i].by) - logs[i].r - 1);
        yb = fmaxf(yb, fmaxf(logs[i].ay, logs[i].by) + logs[i].r + 1);
    }
    s_logX0 = (int)floorf(xa); s_logY0 = (int)floorf(ya);
    s_logW = (int)ceilf(xb) - s_logX0 + 1; s_logH = (int)ceilf(yb) - s_logY0 + 1;
    free(s_logPx);
    s_logPx = (LogPx *)picture_alloc((size_t)s_logW * s_logH * sizeof(LogPx));   // (small enough for the CPU to read there)
    if (s_logPx) memset(s_logPx, 0, (size_t)s_logW * s_logH * sizeof(LogPx));
    for (int k = 0; k < NLOGS && s_logPx; k++) {
        const Log &L = logs[k];
        const float ex = L.bx - L.ax, ey = L.by - L.ay, ll = 1.0f / (ex * ex + ey * ey);
        for (int x = 0; x < s_logW; x++)
            for (int y = 0; y < s_logH; y++) {
                int X = s_logX0 + x, Y = s_logY0 + y;
                float px = X + 0.5f - L.ax, py = Y + 0.5f - L.ay;
                float t = clampf((px * ex + py * ey) * ll, 0, 1);
                float qx = px - t * ex, qy = py - t * ey;
                float cov = clampf(L.r + 0.5f - sqrtf(qx * qx + qy * qy), 0, 1);
                if (cov <= 0) continue;
                float side = qy / L.r;                          // -1 top .. 1 bottom
                float lit = 0.55f - 0.45f * side;
                float e = hash2((int)(X / (2 * K)), (int)(Y / K), 77 + k) * 0.6f +
                          vnoise2(X / (3.0f * K), Y / (2.0f * K), 78 + k) * 0.6f;
                e = clampf((e - 0.62f) * 3.0f, 0, 1) * (0.6f + 0.4f * (1 - fabsf(side)));
                LogPx &p = s_logPx[y * s_logW + x];                // later logs on top
                p.bark = pack((int)(46 * lit), (int)(30 * lit), (int)(20 * lit));
                p.ember = (uint8_t)(e * 255);
                p.cov = (uint8_t)fmaxf(p.cov, cov * 32);
            }
    }
    // The fire's light on the ground: wider than deep, reaching farther
    // toward the viewer than behind the fire.
    // Each column's strength in levels (0..4), ordered-dithered (4 x 4
    // Bayer, in 16ths of a level) between the two levels around it.
    {
        const float sg = 95.0f * K * FIRE_WIDE;
        for (int x = 0; x < LW; x++) {
            float g = 4.0f * expf(-powf((x + 0.5f - s_fireCX) / sg, 2));
            int base = (int)g, fr = (int)((g - base) * 16);
            for (int p = 0; p < 4; p++) {
                int lv = base + (fr > BAYER[p][x & 3]);
                s_glowLv[p][x] = (uint8_t)(lv > GLOW_LEVELS ? GLOW_LEVELS : lv);
            }
        }
    }
    for (int j = 0; j < GR; j++) {
        float d = HZ + j - s_fireBaseY;
        float sg = (d < 0 ? 26.0f : 46.0f) * K;
        s_glowY[j] = (uint8_t)(255 * expf(-(d / sg) * (d / sg)));
        if (s_glowY[j] >= 4) { if (!s_glowJ1) s_glowJ0 = j; s_glowJ1 = j + 1; }
        if (s_glowJ1 - s_glowJ0 > GLOW_ROWS) s_glowJ1 = s_glowJ0 + GLOW_ROWS;
        float g = s_glowY[j] / 255.0f;
        g_glowS[j] = spread(pack((int)(230 * g), (int)(100 * g), (int)(28 * g)));
    }
}

static void fire_init_tables() {
    // Palette: black body-ish, emitted light added onto the scene.
    for (int h = 0; h < 256; h++) {
        float t = h / 255.0f, r, g, b;
        if (t < 0.16f)      { r = g = b = 0; }
        else if (t < 0.40f) { float u = (t - 0.16f) / 0.24f; r = 170 * u; g = 22 * u; b = 4 * u; }
        else if (t < 0.65f) { float u = (t - 0.40f) / 0.25f; r = 170 + 85 * u; g = 22 + 118 * u; b = 4 + 6 * u; }
        else if (t < 0.85f) { float u = (t - 0.65f) / 0.20f; r = 255; g = 140 + 90 * u; b = 10 + 50 * u; }
        else                { float u = (t - 0.85f) / 0.15f; r = 255; g = 230 + 25 * u; b = 60 + 150 * u; }
        s_palS[h] = spread(pack((int)r, (int)g, (int)b));
    }
    // Cooling map: smooth noise, scrolled up with the flames so they break
    // into tongues; more at the sides so the fire tapers.
    for (int y = 0; y < COOL_H; y++)
        for (int x = 0; x < FW; x++) {
            float n = vnoise2(x / 4.0f, y / 6.0f, 3) * 0.6f + vnoise2(x / 2.0f, y / 2.5f, 4) * 0.4f;
            float e = (x - FW / 2.0f) / (FW / 2.0f);
            float c = 1.0f + 9.0f * n * n + 7.0f * e * e;
            s_cool[y][x] = (uint8_t)clampf(c, 0, 255);
        }
    // Where the fuel is: a mound with three hot spots (the logs' crossing).
    for (int x = 0; x < FW; x++) {
        float e = (x - FW / 2.0f) / (FW * 0.36f);
        float m = clampf(1 - e * e, 0, 1);
        const float u = x / FIRE_WIDE;                       // in the original 56-cell layout
        float spots = 0.75f + 0.25f * (expf(-powf((u - 22) / 4.0f, 2)) + expf(-powf((u - 31) / 3.5f, 2)) +
                                       expf(-powf((u - 27) / 5.0f, 2)));
        s_fshape[x] = (uint8_t)clampf(255 * sqrtf(m) * spots, 0, 255);
    }
    // Smoke, grey to lit orange.
    for (int k = 0; k < 4; k++) {
        float w = (k + 0.5f) / 4;
        s_smokeS[k] = spread(pack((int)(96 + 60 * w), (int)(92 + 6 * w), (int)(98 - 34 * w)));
    }
    // Smoke puff textures: soft discs with a lumpy inside.
    for (int k = 0; k < 4; k++)
        for (int v = 0; v < PT; v++)
            for (int u = 0; u < PT; u++) {
                float dx = (u + 0.5f) / (PT / 2.0f) - 1, dy = (v + 0.5f) / (PT / 2.0f) - 1;
                float fall = clampf(1 - (dx * dx + dy * dy), 0, 1);
                fall = fall * fall;
                float n = vnoise2(u / 6.0f + k * 7, v / 6.0f, 11) * 0.6f + vnoise2(u / 3.0f + k * 5, v / 3.0f, 12) * 0.4f;
                s_puffTex[k][v][u] = (uint8_t)clampf(255 * fall * (0.35f + 0.9f * n), 0, 255);
            }
}

static void fire_sim_once() {
    // Fuel rows, flickering.
    for (int x = 0; x < FW; x++)
        for (int k = 1; k <= 2; k++)
            s_heat[FH - k][x] = (uint8_t)((s_fshape[x] * (150 + (rnd() % 106))) >> 8);
    s_coolOff = (s_coolOff + 1) & (COOL_H - 1);
    // Upward: each cell from those below it, less the cooling there.  Rows
    // are updated top-down so the rows read are still last step's.
    const int sway = (int)lroundf(sinf(s_time * 0.9f) * 0.6f + sinf(s_time * 2.3f) * 0.3f);
    for (int y = 0; y < FH - 2; y++) {
        int sh = sway;
        uint32_t r = rnd();
        if ((r & 7) == 0) sh += (r & 8) ? 1 : -1;
        const uint8_t *cool = s_cool[(y + s_coolOff) & (COOL_H - 1)];
        for (int x = 1; x < FW - 1; x++) {
            int xs = clampi(x + sh, 1, FW - 2);
            int v = (s_heat[y + 1][xs - 1] + s_heat[y + 1][xs] + s_heat[y + 1][xs + 1] + s_heat[y + 2][xs]) >> 2;
            v -= cool[x];
            s_heat[y][x] = (uint8_t)(v < 0 ? 0 : v);
        }
        s_heat[y][0] = s_heat[y][FW - 1] = 0;
    }
}

static void puffs_step(float dt);

static void fire_enter() {
    memset(s_heat, 0, sizeof s_heat);
    memset(s_smokeA, 0, sizeof s_smokeA);
    memset(s_smokeW, 0, sizeof s_smokeW);
    s_smX0 = 0; s_smX1 = -1; s_smY0 = 0; s_smY1 = -1;
    for (int i = 0; i < NPUFF; i++) s_puff[i].live = false;
    for (int i = 0; i < NEMBER; i++) s_ember[i].live = false;
    for (int i = 0; i < 90; i++) fire_sim_once();       // already burning
    s_fireAcc = 0;
    for (int i = 0; i < 40; i++) puffs_step(0.15f);    // and smoke already rising
}

static void puffs_step(float dt) {
    s_puffAcc += dt;
    while (s_puffAcc > 0.19f) {
        s_puffAcc -= 0.19f;
        for (int i = 0; i < NPUFF; i++) {
            Puff &p = s_puff[i];
            if (p.live) continue;
            p.live = true;
            p.x = s_fireCX + frand(-14, 14) * K;
            p.y = s_fireBaseY - frand(62, 84) * K;
            p.r = frand(6, 10) * K;
            p.vx = frand(3, 9) * K;
            p.vy = -frand(16, 24) * K;
            p.age = 0;
            p.life = frand(5.0f, 7.0f);
            p.a0 = frand(0.60f, 0.85f);
            p.wob = frand(0, 6.28f);
            p.tex = rnd() & 3;
            break;
        }
    }
    for (int i = 0; i < NPUFF; i++) {
        Puff &p = s_puff[i];
        if (!p.live) continue;
        p.age += dt;
        p.x += (p.vx + (5.0f * sinf(p.age * 0.8f + p.wob) + p.age * 2.0f) * K) * dt;
        p.y += p.vy * dt;
        p.vy *= 1.0f - 0.10f * dt;
        float grow = 5.0f - p.age * 0.45f;
        p.r += (grow > 1.2f ? grow : 1.2f) * K * dt;
        if (p.age >= p.life || p.y + p.r < 0) p.live = false;
    }
}

static void embers_step(float dt) {
    s_emberAcc += dt * 22;
    while (s_emberAcc >= 1) {
        s_emberAcc -= 1;
        for (int i = 0; i < NEMBER; i++) {
            Ember &e = s_ember[i];
            if (e.live) continue;
            e.live = true;
            e.x = s_fireCX + frand(-25, 25) * K;
            e.y = s_fireBaseY - frand(4, 30) * K;
            e.vx = frand(-10, 10) * K;
            e.vy = -frand(30, 75) * K;
            e.age = 0;
            e.life = frand(0.7f, 2.2f);
            break;
        }
    }
    for (int i = 0; i < NEMBER; i++) {
        Ember &e = s_ember[i];
        if (!e.live) continue;
        e.age += dt;
        e.vx += frand(-90, 90) * K * dt;
        e.vx *= 1.0f - 1.5f * dt;
        e.vy *= 1.0f - 0.6f * dt;
        e.x += (e.vx + 6 * K) * dt;
        e.y += e.vy * dt;
        if (e.age >= e.life || e.y < 0) e.live = false;
    }
}

static void fire_step(float dt) {               // (the smoke is the helper's: scene_step_helper())
    s_fireAcc += dt;
    int n = 0;
    while (s_fireAcc >= 1.0f / FIRE_HZ && n < 4) { s_fireAcc -= 1.0f / FIRE_HZ; fire_sim_once(); n++; }
    if (n == 4) s_fireAcc = 0;
    embers_step(dt);
    s_flicker = 0.80f + 0.12f * vnoise1(s_time * 7.0f, 21) + 0.10f * vnoise1(s_time * 17.0f, 22);
}

static void glow_tables() {
    // Fire: each band's table -- the ground plus the firelight at the band's
    // strength -- for the rows the light reaches.
    {
        for (int k = 0; k < GLOW_LEVELS; k++) {
            const float lv = (k + 1) / (float)GLOW_LEVELS * s_flicker;
            for (int j = s_glowJ0, r = 0; j < s_glowJ1; j++, r++) {
                const float gy = s_glowY[j] * lv / 255.0f;
                const int gr = (int)(230 * gy), gg = (int)(100 * gy), gb = (int)(28 * gy);
                const uint16_t *src = &g_lut[j * NQ];
                uint16_t *dst = &s_glowLut[k][r * NQ4];
                const int dd = BAYER[j & 3][(k + j) & 3];
                for (int q = 0; q < NQ4; q++) {
                    uint16_t c = src[q * 4];
                    dst[q] = packd(R8(c) + gr, G8(c) + gg, B8(c) + gb, dd);
                }
            }
        }
    }
}

HOT static void draw_logs(int y, uint16_t *row) {
    const int ly = y - s_logY0;
    if (!s_logPx || (unsigned)ly >= (unsigned)s_logH) return;
    const LogPx *lp = &s_logPx[ly * s_logW];
    const int fl = (int)(s_flicker * 256);
    uint16_t *o = row + s_logX0;
    for (int i = 0; i < s_logW; i++) {
        const LogPx &p = lp[i];
        if (!p.cov) continue;
        const int e = (p.ember * fl) >> 8;
        const uint16_t c = add(p.bark, e, (e * 85) >> 8, (e * 15) >> 8);
        o[i] = blend(o[i], spread(c), p.cov);
    }
}

// Composite the puffs into the grid (in scene_step, once a frame).
static void smoke_build() {
    for (int cy = s_smY0; cy <= s_smY1; cy++) {
        memset(&s_smokeA[cy][s_smX0], 0, s_smX1 - s_smX0 + 1);
        memset(&s_smokeW[cy][s_smX0], 0, s_smX1 - s_smX0 + 1);
    }
    const int GW = LW / SMOKE_G + 1, GH = LH / SMOKE_G + 1;
    int x0 = GW, x1 = -1, y0 = GH, y1 = -1;
    for (int i = 0; i < NPUFF; i++) {
        const Puff &p = s_puff[i];
        if (!p.live) continue;
        float fade = clampf(p.age / 0.8f, 0, 1);
        float left = clampf(1 - p.age / p.life, 0, 1);
        fade *= left * (0.6f + 0.4f * left);
        int a8 = (int)(p.a0 * fade * 255);
        if (a8 <= 0) continue;
        const int warm = (int)(255 * expf(-p.age / 1.1f));
        // Cell (cx, cy) samples the pixel at its corner (cx * G, cy * G).
        int ca = clampi((int)floorf((p.x - p.r) / SMOKE_G), 0, GW - 1);
        int cb = clampi((int)ceilf((p.x + p.r) / SMOKE_G), 0, GW - 1);
        int ra = clampi((int)floorf((p.y - p.r) / SMOKE_G), 0, GH - 1);
        int rb = clampi((int)ceilf((p.y + p.r) / SMOKE_G), 0, GH - 1);
        // Texture coordinates, 16.16.
        const float k = (PT / 2.0f) / p.r;
        const int32_t du = (int32_t)(SMOKE_G * k * 65536);
        const int32_t u0 = (int32_t)(((ca * SMOKE_G - p.x) * k + PT / 2) * 65536);
        int32_t v = (int32_t)(((ra * SMOKE_G - p.y) * k + PT / 2) * 65536);
        for (int cy = ra; cy <= rb; cy++, v += du) {
            if ((uint32_t)v >= (uint32_t)PT << 16) continue;
            const uint8_t *tex = s_puffTex[p.tex][v >> 16];
            uint8_t *A = s_smokeA[cy], *W = s_smokeW[cy];
            int32_t u = u0;
            for (int cx = ca; cx <= cb; cx++, u += du) {
                if ((uint32_t)u >= (uint32_t)PT << 16) continue;
                const int a = (tex[u >> 16] * a8) >> 8;
                if (a <= 0) continue;
                W[cx] = (uint8_t)(W[cx] + (((warm - W[cx]) * a) >> 8));
                A[cx] = (uint8_t)(A[cx] + ((a * (255 - A[cx])) >> 8));      // "over"
            }
        }
        if (ca < x0) x0 = ca;
        if (cb > x1) x1 = cb;
        if (ra < y0) y0 = ra;
        if (rb > y1) y1 = rb;
    }
    // (One more cell right and down: the pixels between it and the last.)
    s_smX0 = x0; s_smX1 = x1 < GW - 1 ? x1 + 1 : x1;
    s_smY0 = y0; s_smY1 = y1 < GH - 1 ? y1 + 1 : y1;
    if (x1 < 0) { s_smX0 = s_smY0 = 0; s_smX1 = s_smY1 = -1; }
}

HOT static void draw_puffs(int y, uint16_t *row) {
    const int cy = y / SMOKE_G, fy = y % SMOKE_G;                // 0..3 of 4
    if (cy < s_smY0 || cy >= s_smY1) return;
    const uint8_t *A0 = s_smokeA[cy], *A1 = s_smokeA[cy + 1];
    const uint8_t *W0 = s_smokeW[cy], *W1 = s_smokeW[cy + 1];
    const uint8_t *by = BAYER[y & 3];
    int a0 = A0[s_smX0] + (((A1[s_smX0] - A0[s_smX0]) * fy) >> 2);
    for (int cx = s_smX0; cx < s_smX1; cx++) {
        const int a1 = A0[cx + 1] + (((A1[cx + 1] - A0[cx + 1]) * fy) >> 2);
        if (a0 | a1) {
            const int w = W0[cx] + (((W1[cx] - W0[cx]) * fy) >> 2);
            const int w1 = W0[cx + 1] + (((W1[cx + 1] - W0[cx + 1]) * fy) >> 2);
            uint16_t *o = row + cx * SMOKE_G;
            int a = a0 * 4, dw = w * 4;
            for (int i = 0; i < SMOKE_G; i++, a += a1 - a0, dw += w1 - w) {
                int v = ((a >> 2) + by[i] * 2) >> 3;             // 32nds, dithered
                if (v > 0) o[i] = blend(o[i], s_smokeS[dw >> 8], (uint32_t)(v > 32 ? 32 : v));
            }
        }
        a0 = a1;
    }
}

// The flames: the heat field interpolated down once per row, then across, and
// added to the scene.
HOT static void draw_flames(int y, uint16_t *row) {
    const int fy0 = y - s_fireY0;
    if ((unsigned)fy0 >= (unsigned)s_fireH) return;
    int32_t gy = (int32_t)(fy0 * s_fireStep + s_fireStep / 2) - 32768;
    if (gy < 0) gy = 0;
    const int iy = gy >> 16, fy = (gy >> 8) & 255;
    const uint8_t *h0 = s_heat[iy], *h1 = s_heat[iy + 1 < FH ? iy + 1 : iy];
    const int up = s_fireH - fy0, foot = up < 16 ? up : 16;       // no hard edge under the logs
    uint16_t hrow[FW + 1];                                        // heat * 256
    int lo = FW, hi = -1;                                         // the cells hot enough to show
    for (int i = 0; i < FW; i++) {
        const int v = ((h0[i] * 256 + (h1[i] - h0[i]) * fy) * foot) >> 4;
        hrow[i] = (uint16_t)v;
        if (v >= 42 * 256) { if (lo == FW) lo = i; hi = i; }
    }
    if (hi < 0) return;
    hrow[FW] = hrow[FW - 1];
    // Pixel i is at cell (i + 0.5) * step - 0.5.
    int i0 = (int)(((int64_t)(lo - 1) * 65536 + 32768) / s_fireStep), i1 = (int)(((int64_t)(hi + 1) * 65536 + 32768) / s_fireStep) + 1;
    if (i0 < 0) i0 = 0;
    if (i1 > s_fireW) i1 = s_fireW;
    int32_t gx = i0 * s_fireStep + s_fireStep / 2 - 32768;
    uint16_t *o = row + s_fireX0;
    for (int i = i0; i < i1; i++, gx += s_fireStep) {
        const int ix = gx < 0 ? 0 : gx >> 16, fx = gx < 0 ? 0 : (gx >> 8) & 255;
        const int a = hrow[ix], b = hrow[ix + 1];
        const int v = (a + (((b - a) * fx) >> 8)) >> 8;
        if (v >= 42) o[i] = unspread(sat(spread(o[i]) + s_palS[v]));
    }
}

// Sparks, 2 x 2 pixels.
HOT static void draw_embers() {
    for (int i = 0; i < NEMBER; i++) {
        const Ember &e = s_ember[i];
        if (!e.live) continue;
        const int x = (int)e.x, y = (int)e.y;
        if (y + 1 < s_y0 || y >= s_y0 + SCENE_STRIP || (unsigned)x >= (unsigned)LW - 1) continue;
        const float f = e.age / e.life, k = 1 - f;
        for (int yy = y; yy < y + 2; yy++) {
            if (yy < s_y0 || yy >= s_y0 + SCENE_STRIP) continue;
            uint16_t *p = rowp(yy) + x;
            for (int xx = 0; xx < 2; xx++)
                p[xx] = add(p[xx], (int)(255 * k), (int)((200 - 150 * f) * k), (int)(90 * k * (1 - f)));
        }
    }
}

/* ================================================================ storm */

#define WIND 0.16f               // rain: x per y

struct Seg { int16_t x0, y0, x1, y1; uint8_t main; };
#define NSEG 120
static Seg   s_seg[NSEG];
static int   s_nseg = 0;
static int   s_splashNext = 0;
static float s_strikeT = -1;     // seconds since the strike began, <0: none
static float s_nextStrike = 2;
#define RING 32
static float s_ringC[RING], s_ringS[RING];   // a unit circle, for the splashes

static void drop_new(Drop &d, bool anywhere) {
    float dy = 2 + (GR - 2) * frand(0, 1);
    float sc = dy / GR;
    d.yG = HZ + dy;
    d.sp = (230 + 620 * sc) * K;
    d.len = (3 + 15 * sc) * K;
    d.a = 0.18f + 0.45f * sc;
    d.y = anywhere ? frand(-d.len, d.yG) : -frand(0, 60 * K);
    d.x = frand(-50 * K, LW + 4);
}

static void splash_new(float x, float y, float sc) {
    Splash &s = s_splash[s_splashNext];
    s_splashNext = (s_splashNext + 1) % NSPLASH;
    s.live = true;
    s.x = x; s.y = y; s.s = sc;
    s.age = 0;
    s.life = 0.16f + 0.16f * sc;
    s.nd = sc > 0.35f ? 2 + (rnd() % 2) : (sc > 0.15f ? 1 : 0);
    for (int i = 0; i < s.nd; i++) {
        s.dvx[i] = frand(-1, 1) * (10 + 40 * sc) * K;
        s.dvy[i] = frand(0.6f, 1.0f) * (20 + 70 * sc) * K;
    }
}

static void bolt_make() {
    s_nseg = 0;
    float x = frand(30 * K, LW - 30 * K), y = frand(2, 10) * K;
    const float drift = frand(-2.5f, 2.5f) * K;
    struct B { float x, y, dir; int left; };
    B branches[6];
    int nb = 0;
    while (s_nseg < NSEG - 20) {
        int top = mountain_top((int)x);
        if (y >= top) break;
        float ny = y + frand(3, 9) * K, nx = x + drift + frand(-6, 6) * K;
        int ntop = mountain_top((int)nx);
        if (ny > ntop) ny = (float)ntop;
        s_seg[s_nseg++] = { (int16_t)x, (int16_t)y, (int16_t)nx, (int16_t)ny, 1 };
        if (nb < 6 && frand(0, 1) < 0.22f) branches[nb++] = { nx, ny, frand(0, 1) < 0.5f ? -1.0f : 1.0f, 3 + (int)(rnd() % 6) };
        x = nx; y = ny;
    }
    for (int b = 0; b < nb && s_nseg < NSEG; b++) {
        float bx = branches[b].x, by = branches[b].y;
        for (int k = 0; k < branches[b].left && s_nseg < NSEG; k++) {
            float ny = by + frand(2, 7) * K, nx = bx + branches[b].dir * frand(2, 8) * K;
            if (ny >= mountain_top((int)nx)) break;
            s_seg[s_nseg++] = { (int16_t)bx, (int16_t)by, (int16_t)nx, (int16_t)ny, 0 };
            bx = nx; by = ny;
        }
    }
}

// A strike's brightness: three return strokes and an afterglow.
static float strike_flash(float t) {
    static const float P[][3] = { { 0.00f, 0.06f, 1.0f }, { 0.10f, 0.05f, 0.55f }, { 0.19f, 0.10f, 0.9f } };
    float f = 0;
    for (auto &p : P) {
        float u = t - p[0];
        if (u >= 0 && u < p[1] * 3) f = fmaxf(f, p[2] * expf(-u / p[1]));
    }
    if (t > 0.19f) f = fmaxf(f, 0.18f * expf(-(t - 0.19f) / 0.35f));
    return f;
}

static void storm_enter() {
    s_ndrop = NDROP;
    for (int i = 0; i < s_ndrop; i++) drop_new(s_drop[i], true);
    for (int i = 0; i < NSPLASH; i++) s_splash[i].live = false;
    memset(s_mirror, 0, sizeof s_mirror);
    s_strikeT = -1;
    s_nextStrike = frand(1.5f, 3.0f);
    s_flash = 0;
}

static void storm_step(float dt) {
    for (int i = 0; i < s_ndrop; i++) {
        Drop &d = s_drop[i];
        d.y += d.sp * dt;
        d.x += WIND * d.sp * dt;
        if (d.y >= d.yG) {
            float over = d.y - d.yG;
            splash_new(d.x - WIND * over, d.yG, (d.yG - HZ) / GR);
            drop_new(d, false);
        }
    }
    for (int i = 0; i < NSPLASH; i++) {
        Splash &s = s_splash[i];
        if (!s.live) continue;
        s.age += dt;
        if (s.age >= s.life) s.live = false;
    }
    s_nextStrike -= dt;
    if (s_nextStrike <= 0) {
        bolt_make();
        s_strikeT = 0;
        s_nextStrike = frand(2.0f, 4.5f);
    }
    if (s_strikeT >= 0) {
        s_strikeT += dt;
        s_flash = strike_flash(s_strikeT);
        if (s_strikeT > 0.3f && s_flash < 0.02f) { s_strikeT = -1; s_flash = 0; }
    }
    for (int j = 0; j < GR; j++) {
        float d = (float)j / GR;
        int rip = (int)lroundf((sinf(s_time * 9.0f + j * 0.9f / K) * (0.4f + 1.6f * d) +
                                sinf(s_time * 5.3f - j * 0.47f / K) * (0.3f + 0.9f * d)) * K);
        g_reflY[j] = (uint8_t)clampi((HZ - 1 - j + rip - MIRROR_Y0) >> 1, 0, MIRROR_H - 1);
    }
}

HOT static inline void plot_i(int x, int y, uint32_t cS, int a32) {   // a32: 0..32
    if (y < s_y0 || y >= s_y0 + SCENE_STRIP || (unsigned)x >= (unsigned)LW || a32 <= 0) return;
    uint16_t *p = rowp(y) + x;
    *p = blend(*p, cS, (uint32_t)(a32 > 32 ? 32 : a32));
}

HOT static void draw_bolt() {
    if (s_strikeT < 0 || s_strikeT > 0.33f || s_flash < 0.25f) return;
    const uint32_t core = spread(pack(255, 255, 255)), glow = spread(pack(190, 170, 255));
    for (int i = 0; i < s_nseg; i++) {
        const Seg &s = s_seg[i];
        if (s.y1 < s_y0 || s.y0 >= s_y0 + SCENE_STRIP) continue;      // (they all go down)
        int dx = s.x1 - s.x0, dy = s.y1 - s.y0;
        int n = abs(dx) > abs(dy) ? abs(dx) : abs(dy);
        if (n == 0) n = 1;
        int a = (int)((s.main ? s_flash : s_flash * 0.6f) * 32);
        for (int k = 0; k <= n; k++) {
            int x = s.x0 + dx * k / n, y = s.y0 + dy * k / n;
            plot_i(x - 1, y, glow, (a * 15) >> 5);
            plot_i(x + 1, y, glow, (a * 15) >> 5);
            if (s.main) { plot_i(x - 2, y, glow, (a * 5) >> 5); plot_i(x + 2, y, glow, (a * 5) >> 5); }
            plot_i(x, y, core, a);
            if (s.main) plot_i(x + 1, y, core, (a * 19) >> 5);
        }
    }
}

HOT static void draw_rain() {
    const int y1 = s_y0 + SCENE_STRIP;
    const uint32_t cS = spread(pack(196, 206, 228));
    const int32_t step = (int32_t)(WIND * 256);              // fixed point along the streak: x in 1/256 px
    for (int i = 0; i < s_ndrop; i++) {
        const Drop &d = s_drop[i];
        const int y = (int)d.y, n = (int)d.len;
        if (y < s_y0 || y - n >= y1) continue;
        // The streak's pixels in this strip: k rows up from its lower end.
        int ka = y - (y1 - 1);
        if (ka < y - (int)d.yG) ka = y - (int)d.yG;          // not below where it lands
        if (ka < 0) ka = 0;
        const int kb = y - s_y0 < n ? y - s_y0 : n;
        const int a0 = (int)(d.a * 32 * 256), da = a0 * 3 / (4 * (n + 1));
        int32_t px = (int32_t)(d.x * 256) - step * ka;
        for (int k = ka; k <= kb; k++, px -= step) {
            const int ix = px >> 8, fx = px & 255;
            const int a = (a0 - da * k) >> 8;                // fading toward the tail
            plot_i(ix, y - k, cS, (a * (256 - fx)) >> 8);
            plot_i(ix + 1, y - k, cS, (a * fx) >> 8);
        }
    }
}

HOT static void draw_splashes() {
    const uint32_t cS = spread(pack(205, 215, 235));
    for (int i = 0; i < NSPLASH; i++) {
        const Splash &s = s_splash[i];
        if (!s.live) continue;
        float f = s.age / s.life;
        if (s.y + 3 * K < s_y0 || s.y - 12 * K >= s_y0 + SCENE_STRIP) continue;
        float r = ((1.0f + 6.5f * s.s) * sqrtf(f) + 0.5f) * K;
        int a = (int)((1 - f) * (0.22f + 0.38f * s.s) * 32 + 0.5f);
        float ry = r * 0.28f;
        int pts = 6 + (int)(16 * s.s * K);
        if (pts > RING) pts = RING;
        int stepq = (RING << 8) / pts;
        for (int k = 0, q = 0; k < pts; k++, q += stepq) {
            int idx = q >> 8;
            plot_i((int)(s.x + r * s_ringC[idx]), (int)(s.y + ry * s_ringS[idx]), cS, a);
        }
        float t = s.age;
        for (int k = 0; k < s.nd; k++) {
            float py = s.y - (s.dvy[k] * t - 0.5f * (300 + 500 * s.s) * K * t * t);
            if (py > s.y) continue;
            plot_i((int)(s.x + s.dvx[k] * t), (int)py, cS, a + (a >> 2));
        }
    }
}

/* ================================================================ snow */

static int   s_landedNext = 0;
static float s_wind = 0;

static void flake_new(Flake &f, bool anywhere) {
    float dy = 2 + (GR - 2) * powf(frand(0, 1), 1.15f);
    f.sc = dy / GR;
    f.yG = HZ + dy;
    f.r = (0.45f + 2.3f * f.sc) * K;
    f.sp = (9 + 52 * f.sc) * K;
    f.amp = (1.2f + 8 * f.sc) * K;
    f.freq = frand(0.5f, 1.6f);
    f.ph = frand(0, 6.28f);
    f.a = 0.5f + 0.5f * f.sc;
    f.y = anywhere ? frand(-4, f.yG) : -frand(2, 30) * K;
    f.x = frand(-40 * K, LW + 40 * K);
    f.sx = f.x;
}

static void snow_enter() {
    s_nflake = NFLAKE;
    for (int i = 0; i < s_nflake; i++) flake_new(s_flake[i], true);
    for (int i = 0; i < NLANDED; i++) s_landed[i].live = false;
}

static void snow_step(float dt) {
    s_wind = (10 * sinf(s_time * 0.37f) + 6 * sinf(s_time * 1.13f + 1) + 4) * K;
    for (int i = 0; i < s_nflake; i++) {
        Flake &f = s_flake[i];
        f.y += f.sp * dt;
        f.x += s_wind * (0.3f + f.sc) * dt;
        f.sx = f.x + f.amp * sinf(s_time * f.freq + f.ph);     // where it's drawn
        if (f.y >= f.yG) {
            Landed &l = s_landed[s_landedNext];
            s_landedNext = (s_landedNext + 1) % NLANDED;
            float dy = f.yG - HZ;
            l.live = true;
            l.z = KZ / dy;
            l.X = (f.sx - CX) * KX / dy;
            l.age = 0;
            l.life = frand(1.5f, 3.0f);
            l.a = f.a;
            flake_new(f, false);
        }
        if (f.x < -60 * K) f.x += LW + 100 * K;
        if (f.x > LW + 60 * K) f.x -= LW + 100 * K;
    }
    for (int i = 0; i < NLANDED; i++) {
        Landed &l = s_landed[i];
        if (!l.live) continue;
        l.age += dt;
        l.z -= GROUND_SPEED * dt;
        if (l.age >= l.life || l.z <= KZ / (GR + 3)) { l.live = false; continue; }
        const float dy = KZ / l.z;                             // where it's drawn
        l.sx = CX + l.X * dy / KX;
        l.sy = HZ + dy;
        l.r = (0.45f + 2.3f * dy / GR) * 0.75f * K;
    }
}

// A soft dot of radius r: coverage from the squared distance (no root):
// near the edge, r - d ~ (r^2 - d^2) / 2r.
HOT static void soft_dot(float cx, float cy, float r, float a, uint32_t cS) {
    const int ya = clampi(ifloor(cy - r), s_y0, s_y0 + SCENE_STRIP), yb = clampi(ifloor(cy + r) + 1, s_y0, s_y0 + SCENE_STRIP);
    if (ya >= yb) return;
    const int xa = clampi(ifloor(cx - r), 0, LW), xb = clampi(ifloor(cx + r) + 1, 0, LW);
    const float r2 = (r + 0.3f) * (r + 0.3f), inv = 1.0f / (2 * r), a32 = a * 32;
    for (int y = ya; y < yb; y++) {
        uint16_t *row = rowp(y);
        const float dy = y + 0.5f - cy, e = r2 - dy * dy;
        for (int x = xa; x < xb; x++) {
            const float dx = x + 0.5f - cx;
            float c = (e - dx * dx) * inv;
            if (c <= 0) continue;
            if (c > 1) c = 1;
            row[x] = blend(row[x], cS, (uint32_t)(a32 * c + 0.5f));
        }
    }
}

HOT static void draw_snow() {
    const uint32_t cS = spread(pack(252, 253, 255));
    const int y0 = s_y0, y1 = s_y0 + SCENE_STRIP;
    for (int i = 0; i < NLANDED; i++) {
        const Landed &l = s_landed[i];
        if (!l.live || l.sy + l.r < y0 || l.sy - l.r >= y1) continue;
        soft_dot(l.sx, l.sy, l.r, l.a * clampf(1 - l.age / l.life, 0, 1) * 0.9f, cS);
    }
    for (int i = 0; i < s_nflake; i++) {
        const Flake &f = s_flake[i];
        if (f.y + f.r < y0 || f.y - f.r >= y1) continue;
        soft_dot(f.sx, f.y, f.r, f.a, cS);
    }
}

/* ---------------------------------------------------------------- the backdrop */

// Storm: the sun, setting.  Its disc and inner glow are added where neither the
// clouds nor the mountains cover them (s_clear), through a table indexed by the
// squared distance from its centre.
#define SUN_LUT 1024
static uint32_t s_sunMoonLut[1024];    // the sun's, or (fire) the moon's halo: one scene at a time
#define s_sunLut s_sunMoonLut
static int      s_sunSh = 0;            // squared distance (1/256 px^2) >> (8 + this) = index
static int32_t  s_sunX16, s_sunY16;     // centre, 1/16 px
static int      s_sunRB = 0;            // radius of the box drawn in

static void sun_init() {
    const float SYK = HZ / 128.0f;
    const float R = 19 * SYK, tau = 26 * SYK;
    s_sunRB = (int)(1.8f * tau);
    s_sunSh = 0;
    while ((s_sunRB * s_sunRB >> s_sunSh) >= SUN_LUT) s_sunSh++;
    const float edge = expf(-s_sunRB / tau);
    for (int i = 0; i < SUN_LUT; i++) {
        float d = sqrtf((float)((i << s_sunSh) + (1 << s_sunSh) / 2));
        float g = fmaxf(0, (expf(-d / tau) - edge) / (1 - edge)) * 170;
        float disc = clampf(R + 0.5f - d, 0, 1);
        // Added to an orange sky: a disc of (235, 175, 90) comes out a warm yellow.
        s_sunLut[i] = spread(pack((int)(g + 235 * disc), (int)(g * 0.62f + 175 * disc),
                                  (int)(g * 0.28f + 90 * disc)));
    }
}


// The sun sets down and to the right, as from mid-northern latitudes facing
// west (a little steeper than it would be there, to fit the square picture).  Its
// centre reaches the horizon at SUN_SET_AT of the scene, at 0.62 of the
// width -- where gen_assets.py puts the glow.
#define SUN_SET_AT 0.70f
static void sun_step() {
    const float SYK = HZ / 128.0f, t = s_pt / SCENE_PHASE_SECONDS;
    const float y0 = 40 * SYK;
    const float y = y0 + (HZ - y0) * (t / SUN_SET_AT);
    const float dir = 1.15f;                            // x per y
    const float x = 0.62f * LW + (y - HZ) * dir;
    s_sunX16 = (int32_t)(x * 16);
    s_sunY16 = (int32_t)(y * 16);
    // 1 until 0.35; to red (1, 0.68, 0.55) at the setting; to night
    // (0.42, 0.30, 0.45) at the end.
    float r = 1, g = 1, b = 1;
    if (t > 0.35f) {
        float u = clampf((t - 0.35f) / (SUN_SET_AT - 0.35f), 0, 1);
        r = 1; g = 1 - 0.32f * u; b = 1 - 0.45f * u;
        if (t > SUN_SET_AT) {
            float v = clampf((t - SUN_SET_AT) / (1 - SUN_SET_AT), 0, 1);
            r += (0.42f - r) * v; g += (0.30f - g) * v; b += (0.45f - b) * v;
        }
    }
    s_tintR = (int)(r * 32 + 0.5f); s_tintG = (int)(g * 32 + 0.5f); s_tintB = (int)(b * 32 + 0.5f);
}

// The tint as two tables on a 565 pixel's bytes: per channel scaling is
// linear, so tint(c) = s_tintHi[c >> 8] + s_tintLo[c & 255] -- green, split
// across the bytes, adds up within its own field.  Rebuilt each frame.
// The lightning folds in too: a flash is a blend toward a pale lightning
// colour (c * (1 - k) + k * flash), also linear per channel, so one pair of
// tables does the tint, the flash, or both.  Each channel's scale and offset
// keep it within its field, so the two halves of green never carry.
static uint16_t s_tintHi[256], s_tintLo[256];
static bool     s_tintOn = false;
static void tint_tables() {
    const float k = clampf(s_flash * 0.6f, 0, 0.9f);
    const float mr = s_tintR / 32.0f * (1 - k), mg = s_tintG / 32.0f * (1 - k), mb = s_tintB / 32.0f * (1 - k);
    const float ar = k * 26, ag = k * 54, ab = k * 30;           // the flash's colour in 5/6/5 steps
    s_tintOn = k > 0 || (s_tintR & s_tintG & s_tintB) != 32;
    for (int i = 0; i < 256; i++) {
        const int r = i >> 3, gh = (i & 7) << 3;                 // high byte: R5, G bits 5..3
        const int gl = i >> 5, b = i & 31;                        // low byte: G bits 2..0, B5
        const int R = (int)(r * mr + ar), GH = (int)(gh * mg + ag);
        const int GL = (int)(gl * mg), B = (int)(b * mb + ab);
        s_tintHi[i] = (uint16_t)((R > 31 ? 31 : R) << 11 | (GH > 63 ? 63 : GH) << 5);
        s_tintLo[i] = (uint16_t)(GL << 5 | (B > 31 ? 31 : B));
    }
}


HOT static void draw_sun(int y, uint16_t *row, const uint8_t *clear) {
    const int cx = s_sunX16 >> 4, cy = s_sunY16 >> 4;
    if (y < cy - s_sunRB || y > cy + s_sunRB) return;
    const int x0 = cx - s_sunRB < 0 ? 0 : cx - s_sunRB;
    const int x1 = cx + s_sunRB >= LW ? LW - 1 : cx + s_sunRB;
    const int32_t ddy = y * 16 + 8 - s_sunY16, dy2 = ddy * ddy;
    const int sh = 8 + s_sunSh;
    for (int x = x0; x <= x1; x++) {
        const uint32_t cl = clear[x];
        if (cl < 2) continue;
        const int32_t ddx = x * 16 + 8 - s_sunX16;
        const uint32_t i = (uint32_t)(dy2 + ddx * ddx) >> sh;
        if (i < SUN_LUT) row[x] = unspread(sat(spread(row[x]) + scaleS(s_sunLut[i], cl)));
    }
}

// Snow: clouds drifting from right to left, one of three strips each time.
// The sky behind them differs only from row to row, so it can move along with
// them unseen: sky and clouds are composed once, when the scene starts, as a
// picture CLOUD_PW wide that repeats (in PSRAM, with another screen's width after
// it), and drifting is only reading it from further along.  Whole pixels, so
// the speed is an even one: a pixel every other frame.
#define SNOW_HZ    336                  // the snow's horizon
#define CLOUD_PW   (2 * CLOUD_W)
#define CLOUD_ROWS 152                  // picture rows with clouds (the strips fade out by there)
#define CLOUD_STEP 0.5f                 // pixels a frame
static_assert(CLOUD_ROWS % SCENE_STRIP == 0 && CLOUD_ROWS <= CLOUD_H * 2 && CLOUD_PW % 4 == 0, "");
static uint16_t *s_cloudSky = nullptr;  // CLOUD_ROWS rows of CLOUD_PW + LW
static int       s_cloudSet = 0;
static float     s_cloudOff = 0;

// The procedural skies: a gradient by rows, four dithered variants a row
// (picked by x & 3).
static uint16_t s_skyRowD[LH * 4] __attribute__((aligned(4)));

// One row's colour.  (Kept out of line: clang's vectorizer, on the host,
// got the loop below wrong when this was inside it.)
__attribute__((noinline)) static void sky_colour(const float stops[][4], int n, int hz, int y, float c[3]) {
    float t = (float)y / (hz - 1);
    int k = 0;
    while (k < n - 2 && t > stops[k + 1][0]) k++;
    float u = clampf((t - stops[k][0]) / (stops[k + 1][0] - stops[k][0]), 0, 1);
    for (int i = 0; i < 3; i++) c[i] = stops[k][i + 1] + (stops[k + 1][i + 1] - stops[k][i + 1]) * u;
}

static void sky_rows(const float stops[][4], int n) {   // stops: { y as a share of HZ, r, g, b }
    for (int y = 0; y < HZ; y++) {
        float c[3];
        sky_colour(stops, n, HZ, y, c);
        for (int x = 0; x < 4; x++)
            s_skyRowD[y * 4 + x] = packd((int)c[0], (int)c[1], (int)c[2], BAYER[y & 3][x]);
    }
}

// The snow's sky, with or without clouds, as pictures.  Dithered by error
// diffusion (Floyd-Steinberg), not the ordered pattern used elsewhere: on a pale,
// nearly flat sky that shows as a checkerboard, and flashes if the picture slides.
typedef int16_t ErrRow[CLOUD_PW + 2][3];                    // a row's errors, in 1/256ths of a level of 0..255
static const float SNOW_SKY[][4] = { { 0, 120, 132, 152 }, { 0.55f, 168, 178, 196 }, { 1, 206, 212, 224 } };
static uint16_t *s_snowSky = nullptr;                       // rows CLOUD_ROWS .. SNOW_HZ - 1, LW wide

// Row y (of a horizon at SNOW_HZ) into o, w pixels; cl: a row of a cloud strip, or null.
// The strips are at half resolution, (luminance << 8 | coverage): scaled up
// bilinearly across.
static void snow_sky_row(int y, uint16_t *o, int w, const uint16_t *cl, ErrRow *err) {
    int16_t (*e)[3] = err[y & 1] + 1, (*below)[3] = err[~y & 1] + 1;
    float sky[3];
    sky_colour(SNOW_SKY, 3, SNOW_HZ, y, sky);
    const int s0[3] = { (int)(sky[0] * 16), (int)(sky[1] * 16), (int)(sky[2] * 16) };
    memset(err[~y & 1], 0, sizeof(ErrRow));
    for (int x = 0; x < w; x++) {
        int c[3] = { s0[0], s0[1], s0[2] };                  // 0..255 * 16
        if (cl) {
            const int v0 = cl[x >> 1], v1 = x & 1 ? cl[((x >> 1) + 1) % CLOUD_W] : v0;
            const int a = (v0 & 255) + (v1 & 255), l = ((v0 >> 8) + (v1 >> 8)) * 8;      // 0..510; 16ths
            c[0] += (l * 245 / 255 - c[0]) * a / 510;
            c[1] += (l * 248 / 255 - c[1]) * a / 510;
            c[2] += (l - c[2]) * a / 510;
        }
        int q[3];
        for (int i = 0; i < 3; i++) {
            const int step = i == 1 ? 4 * 16 : 8 * 16;                              // (as pack() has it)
            const int want = c[i] + e[x][i] / 16;
            q[i] = clampi((want + step / 2) / step, 0, i == 1 ? 63 : 31);
            const int d = want - q[i] * step;                                       // left over
            e[x + 1][i] += (int16_t)(d * 7);
            below[x - 1][i] += (int16_t)(d * 3);
            below[x][i] += (int16_t)(d * 5);
            below[x + 1][i] += (int16_t)d;
        }
        o[x] = (uint16_t)(q[0] << 11 | q[1] << 5 | q[2]);
    }
}

static bool snow_sky_init() {
    const size_t n = (size_t)(SNOW_HZ - CLOUD_ROWS) * LW * 2;
    s_cloudSky = (uint16_t *)picture_alloc((size_t)CLOUD_ROWS * (CLOUD_PW + LW) * 2);
    s_snowSky = (uint16_t *)picture_alloc(n);
    ErrRow *err = (ErrRow *)calloc(2, sizeof(ErrRow));
    if (!s_cloudSky || !s_snowSky || !err) return false;
    for (int y = CLOUD_ROWS; y < SNOW_HZ; y++) snow_sky_row(y, s_snowSky + (y - CLOUD_ROWS) * LW, LW, nullptr, err);
    free(err);
    picture_done(s_snowSky, n);
    return true;
}

static void clouds_enter() {
    const uint16_t *cl = CLOUDS[s_cloudSet];
    s_cloudSet = (s_cloudSet + 1) % 3;
    s_cloudOff = (float)(rnd() % CLOUD_PW);
    ErrRow *err = (ErrRow *)calloc(2, sizeof(ErrRow));
    if (!err) return;                                       // (the clouds of last time)
    for (int y = 0; y < CLOUD_ROWS; y++) {
        uint16_t *o = s_cloudSky + y * (CLOUD_PW + LW);
        snow_sky_row(y, o, CLOUD_PW, cl + (y >> 1) * CLOUD_W, err);      // (each row of the strip serves two)
        memcpy(o + CLOUD_PW, o, LW * 2);
    }
    free(err);
    picture_done(s_cloudSky, (size_t)CLOUD_ROWS * (CLOUD_PW + LW) * 2);
}

// Fire: stars turning about the celestial pole, off the top right -- the
// view faces west from mid-northern latitudes, so they wheel down to the
// right and set behind the mountains; sped up.  Each is spread over the
// 2 x 2 pixels around it (sub-pixel), twinkling a little.
#define STAR_TURN 0.0175f        // radians a second (10 degrees a scene)
static int      s_nstar = 0;
static float    s_poleX, s_poleY;
// (The stars' arrays are the fire's part of the per-scene union.)

static const int16_t *s_stars = nullptr;      // the catalog in flash: x, y, brightness, phase

static void stars_init() {
    s_poleX = LW * 1.25f;
    s_poleY = -HZ * 1.3f;
    s_stars = STARS;
    s_nstar = NSTARS;
    if (s_nstar > NSTAR) s_nstar = NSTAR;
}

static void stars_step() {
    const float a = -STAR_TURN * s_pt, ca = cosf(a), sa = sinf(a);
    for (int y = 0; y < LH; y++) s_starHead[y] = -1;
    for (int i = 0; i < s_nstar; i++) {
        const int16_t *st = s_stars + i * 4;
        float dx = st[0] - s_poleX, dy = st[1] - s_poleY;
        float x = s_poleX + dx * ca - dy * sa, y = s_poleY + dx * sa + dy * ca;
        if (x < 0 || x >= LW - 1 || y < 0 || y >= HZ - 1) continue;
        s_starX16[i] = (int16_t)(x * 16);
        s_starY16[i] = (int16_t)(y * 16);
        // Twinkle: a triangle wave, 0.8 .. 1.
        int ph = ((int)(s_time * 64 * (1 + (st[3] & 3))) + st[3]) & 255;
        int tri = ph < 128 ? ph : 255 - ph;                 // 0..127
        s_starA[i] = (uint8_t)((st[2] * (205 + (tri * 50 >> 7))) >> 8);
        s_starNext[i] = s_starHead[(int)y];
        s_starHead[(int)y] = (int16_t)i;
    }
}

HOT static void draw_stars(int y, uint16_t *row, const uint8_t *clear) {
    for (int k = 0; k < 2 && y - k >= 0; k++)                  // this row's, then the lower halves of the last's
        for (int i = s_starHead[y - k]; i >= 0; i = s_starNext[i]) {
            const int fx = s_starX16[i] & 15, ix = s_starX16[i] >> 4;
            const int fy = s_starY16[i] & 15;
            const int a = s_starA[i] * (k ? fy : 16 - fy);        // /16
            for (int m = 0; m < 2; m++) {
                const int v = (a * (m ? fx : 16 - fx) * clear[ix + m]) >> 13;       // 0..255
                if (v > 2) row[ix + m] = add(row[ix + m], v, v, (v * 15) >> 4);
            }
        }
}

// Fire: the moon, a crescent with a halo, setting along the sun's bearing.
#define MOON_LUT 1024
#define s_moonHalo s_sunMoonLut
static uint8_t  s_moonCov[MOON_LUT];
static int      s_moonSh = 0, s_moonRB = 0;
static int32_t  s_moonX16, s_moonY16, s_shX16, s_shY16;
static uint32_t s_moonS;

static void moon_init() {
    const float SYK = HZ / 128.0f, R = 10 * SYK, halo = 14 * SYK;
    s_moonRB = (int)(R + 3 * halo);
    s_moonSh = 0;
    while ((s_moonRB * s_moonRB >> s_moonSh) >= MOON_LUT) s_moonSh++;
    for (int i = 0; i < MOON_LUT; i++) {
        float d = sqrtf((float)((i << s_moonSh) + (1 << s_moonSh) / 2));
        float h = expf(-fmaxf(d - R, 0) / halo) * 38 * clampf((s_moonRB - d) / (2 * SYK), 0, 1);
        s_moonHalo[i] = spread(pack((int)(h * 0.8f), (int)(h * 0.85f), (int)h));
        s_moonCov[i] = (uint8_t)(clampf(R + 0.5f - d, 0, 1) * 32);
    }
    s_moonS = spread(pack(235, 232, 210));
}

static void moon_step() {
    const float SYK = HZ / 128.0f, t = s_pt / SCENE_PHASE_SECONDS;
    const float dist = 46 * SYK * t;                      // along a bearing of 120 degrees
    const float x = 230.0f * LW / 320 + dist * 0.8660254f, y = 30 * SYK + dist * 0.5f;
    s_moonX16 = (int32_t)(x * 16);
    s_moonY16 = (int32_t)(y * 16);
    s_shX16 = (int32_t)((x + 5.5f * SYK) * 16);
    s_shY16 = (int32_t)((y - 2.5f * SYK) * 16);
}

HOT static void draw_moon(int y, uint16_t *row, const uint8_t *clear) {
    const int cx = s_moonX16 >> 4, cy = s_moonY16 >> 4;
    if (y < cy - s_moonRB || y > cy + s_moonRB) return;
    const int x0 = cx - s_moonRB < 0 ? 0 : cx - s_moonRB;
    const int x1 = cx + s_moonRB >= LW ? LW - 1 : cx + s_moonRB;
    const int32_t dy = y * 16 + 8 - s_moonY16, sdy = y * 16 + 8 - s_shY16;
    const int sh = 8 + s_moonSh;
    for (int x = x0; x <= x1; x++) {
        const uint32_t cl = clear[x];
        if (!cl) continue;
        const int32_t dx = x * 16 + 8 - s_moonX16;
        const uint32_t i = (uint32_t)(dy * dy + dx * dx) >> sh;
        if (i >= MOON_LUT) continue;
        uint32_t c = sat(spread(row[x]) + scaleS(s_moonHalo[i], cl));
        const int cov = s_moonCov[i];
        if (cov) {
            const int32_t sdx = x * 16 + 8 - s_shX16;
            const uint32_t j = (uint32_t)(sdy * sdy + sdx * sdx) >> sh;
            const int shade = j < MOON_LUT ? s_moonCov[j] : 0;
            const int lit = (cov * (32 - shade) * (int)cl) >> 10;
            if (lit) c = lerpS(c, s_moonS, (uint32_t)lit);
        }
        row[x] = unspread(c);
    }
}

// The snow's mountains.  Their layer is in PSRAM, its rows LAYER_ROW bytes
// apart: LW colours, then LW coverages (0..255).  m: the copy of the rows a strip
// needs, the first being layer row m0.
#define LAYER_ROW 1472                        // 480 * 3, padded to a multiple of 64
static_assert(LAYER_ROW >= LW * 3 && LAYER_ROW % 64 == 0, "");
static uint8_t *s_layer = nullptr;

static bool layer_init() {
    const SceneAsset &A = ASSET_SNOW;
    s_layer = (uint8_t *)picture_alloc((size_t)A.mh * LAYER_ROW);
    if (!s_layer) return false;
    for (int r = 0; r < A.mh; r++) {
        memcpy(s_layer + r * LAYER_ROW, A.mcol + r * LW, LW * 2);
        memcpy(s_layer + r * LAYER_ROW + LW * 2, A.malpha + r * LW, LW);
    }
    picture_done(s_layer, (size_t)A.mh * LAYER_ROW);
    return true;
}

// o[i] = between a[i] and b[i] at w[i]/32, rounded, 8 pixels at a time with the
// S3's 128-bit SIMD.  All 16-byte aligned; n: groups of 8; wstep: 16, or 0 to use
// the same 8 weights throughout.
static void lerp_row_c(uint16_t *o, const uint16_t *a, const uint16_t *b, const uint16_t *w, int n, int wstep) {
    for (int i = 0; i < n * 8; i++) o[i] = unspread(lerpS(spread(a[i]), spread(b[i]), wstep ? w[i] : w[i & 7]));
}
#if CONFIG_IDF_TARGET_ESP32S3
#define V8(v) v, v, v, v, v, v, v, v
static DRAM_ATTR const uint16_t LERP_K[13 * 8] __attribute__((aligned(16))) = {
    V8(32), V8(0x07E0), V8(16), V8(0xF800), V8(1), V8(32), V8(0x07C0), V8(1024), V8(0x001F), V8(16), V8(0x03E0), V8(1), V8(0) };
// Each field is moved to where both its weighted parts and their sum fit in
// 15 bits with the fraction below it (red down by 5, blue up by 5), since
// the only 16-bit add is signed and saturating.  Multiplies shift right by SAR = 5.
__attribute__((noinline)) HOT static void lerp_row(uint16_t *o, const uint16_t *a, const uint16_t *b, const uint16_t *w,
                                                  int n, int wstep) {
    const uint16_t *k = LERP_K;
    const int back = 12 * 16;
    asm volatile(
        "ssai 5\n"
        "loopgtz %[n], 1f\n"
        "ee.vld.128.ip q0, %[a], 16\n"
        "ee.vld.128.ip q1, %[b], 16\n"
        "ee.vld.128.xp q2, %[w], %[ws]\n"
        "ee.vld.128.ip q4, %[k], 16\n"          // 32
        "ee.vsubs.s16 q3, q4, q2\n"             // a's weight
        // green
        "ee.vld.128.ip q4, %[k], 16\n"          // 0x07E0
        "ee.andq q5, q0, q4\n"
        "ee.andq q6, q1, q4\n"
        "ee.vmul.u16 q5, q5, q3\n"
        "ee.vmul.u16 q6, q6, q2\n"
        "ee.vadds.s16 q5, q5, q6\n"
        "ee.vld.128.ip q6, %[k], 16\n"          // 16: half a step
        "ee.vadds.s16 q5, q5, q6\n"
        "ee.andq q7, q5, q4\n"
        // red
        "ee.vld.128.ip q4, %[k], 16\n"          // 0xF800
        "ee.andq q5, q0, q4\n"
        "ee.andq q6, q1, q4\n"
        "ee.vld.128.ip q4, %[k], 16\n"          // 1: >> 5
        "ee.vmul.u16 q5, q5, q4\n"
        "ee.vmul.u16 q6, q6, q4\n"
        "ee.vmul.u16 q5, q5, q3\n"
        "ee.vmul.u16 q6, q6, q2\n"
        "ee.vadds.s16 q5, q5, q6\n"
        "ee.vld.128.ip q6, %[k], 16\n"          // 32: half a step
        "ee.vadds.s16 q5, q5, q6\n"
        "ee.vld.128.ip q4, %[k], 16\n"          // 0x07C0
        "ee.andq q5, q5, q4\n"
        "ee.vld.128.ip q4, %[k], 16\n"          // 1024: << 5
        "ee.vmul.u16 q5, q5, q4\n"
        "ee.orq q7, q7, q5\n"
        // blue
        "ee.vld.128.ip q6, %[k], 16\n"          // 0x001F
        "ee.andq q0, q0, q6\n"
        "ee.andq q1, q1, q6\n"
        "ee.vmul.u16 q0, q0, q4\n"
        "ee.vmul.u16 q1, q1, q4\n"
        "ee.vmul.u16 q0, q0, q3\n"
        "ee.vmul.u16 q1, q1, q2\n"
        "ee.vadds.s16 q0, q0, q1\n"
        "ee.vld.128.ip q6, %[k], 16\n"          // 16: half a step
        "ee.vadds.s16 q0, q0, q6\n"
        "ee.vld.128.ip q4, %[k], 16\n"          // 0x03E0
        "ee.andq q0, q0, q4\n"
        "ee.vld.128.ip q4, %[k], 16\n"          // 1: >> 5
        "ee.vmul.u16 q0, q0, q4\n"
        "ee.orq q7, q7, q0\n"
        "ee.vst.128.ip q7, %[o], 16\n"
        "sub %[k], %[k], %[back]\n"
        "1:\n"
        : [a] "+r"(a), [b] "+r"(b), [w] "+r"(w), [k] "+r"(k), [o] "+r"(o)
        : [n] "r"(n), [ws] "r"(wstep), [back] "r"(back) : "memory");
}
#else
#define lerp_row lerp_row_c
#endif

// Row y of the mountains, zoomed: bilinear in colour and coverage.  The two
// layer rows around it are interpolated into one, then that across.  Coverage
// is nearly all 0 or 255, in long runs: solid ones are copied, clear ones
// skipped, and only the pixels between are blended.
struct MtRow {
    uint16_t v[LW + 8], l[LW], r[LW], c[LW];            // the row; each pixel's two columns of it; the result
    uint16_t a[LW + 8];                                 // coverage * 32
} __attribute__((aligned(16)));
static MtRow s_mt[SCENE_WORKERS];
#define MT_SOLID 8160                                  // 255 * 32
HOT static void draw_mountains(int y, uint16_t *row, const uint8_t *m, int m0, int worker) {
    const int r = g_mRow[y], r1 = r + 1 < s_asset->mh ? r + 1 : r;
    const int fy = g_mFy[y];
    const uint8_t *p0 = m + (r - m0) * LAYER_ROW, *p1 = m + (r1 - m0) * LAYER_ROW;
    const uint8_t *a0 = p0 + LW * 2, *a1 = p1 + LW * 2;
    MtRow &M = s_mt[worker];
    const int ca = g_mCol[0] & ~7, cb = g_mCol[LW - 1] + 2;       // the layer columns in view: [ca, cb)
    struct Run { int16_t c0, c1; bool solid; } run[LW / 4 + 4];   // layer columns [c0, c1)
    int nRun = 0, prev = -1;                                     // prev: the last four columns: 0 clear, 1 mixed, 2 solid
    auto fill = [&](int c, int k) {                              // the coverage of four columns all alike
        ((uint32_t *)(M.a + c))[0] = ((uint32_t *)(M.a + c))[1] = k ? MT_SOLID << 16 | MT_SOLID : 0;
    };
    for (int c = ca; c < cb; c += 4) {
        const uint32_t w0 = *(const uint32_t *)(a0 + c), w1 = *(const uint32_t *)(a1 + c);
        const int k = !(w0 | w1) ? 0 : (w0 & w1) == 0xFFFFFFFFu ? 2 : 1;
        if (k == prev && k != 1) { run[nRun - 1].c1 = (int16_t)(c + 4); continue; }
        // Next to a change the coverage is read column by column, so write it.
        if (prev == 0 || prev == 2) fill(c - 4, prev);
        if (k == 1) for (int i = c; i < c + 4; i++) M.a[i] = (uint16_t)(a0[i] * 32 + (a1[i] - a0[i]) * fy);
        else { fill(c, k); run[nRun++] = { (int16_t)c, (int16_t)(c + 4), k == 2 }; }
        prev = k;
    }
    if (nRun == 1 && !run[0].solid && run[0].c0 == ca && run[0].c1 >= cb) return;      // nothing here
    uint16_t w[8] __attribute__((aligned(16)));
    for (int i = 0; i < 8; i++) w[i] = (uint16_t)fy;
    lerp_row(M.v + ca, (const uint16_t *)p0 + ca, (const uint16_t *)p1 + ca, w, (cb - ca + 7) >> 3, 0);
    uint32_t *L = (uint32_t *)M.l, *R = (uint32_t *)M.r;
    for (int x = 0; x < LW; x += 2) {
        const uint16_t *p = M.v + g_mCol[x], *q = M.v + g_mCol[x + 1];
        *L++ = p[0] | (uint32_t)q[0] << 16;
        *R++ = p[1] | (uint32_t)q[1] << 16;
    }
    if (nRun == 1 && run[0].solid && run[0].c0 == ca && run[0].c1 >= cb && !((uintptr_t)row & 15)) {
        lerp_row(row, M.l, M.r, g_mFx, LW / 8, 16);               // all solid: straight into the picture
        return;
    }
    lerp_row(M.c, M.l, M.r, g_mFx, LW / 8, 16);
    auto mix = [&](int x, int xe) {
        for (; x < xe; x++) {
            const int c = g_mCol[x], al = M.a[c], ar = M.a[c + 1];
            const int cov = (al * 32 + (ar - al) * g_mFx[x]) >> 10;   // 0..255
            if (cov > 3) row[x] = blend(row[x], spread(M.c[x]), (uint32_t)((cov + 4) >> 3));
        }
    };
    // A pixel reads the columns c and c + 1: it belongs to a run if both do.
    int x = 0;
    for (int i = 0; i < nRun; i++) {
        const int xa = g_mInv[run[i].c0], xb = run[i].c1 >= cb ? LW : g_mInv[run[i].c1 - 1];
        if (xb <= xa) continue;
        mix(x, xa);
        if (run[i].solid) memcpy(row + xa, M.c + xa, (size_t)(xb - xa) * 2);
        x = xb;
    }
    mix(x, LW);
}

// Fire, storm: the backdrop's still part, composed when the scene starts, and
// s_clear (see there).
static void compose_still() {
    const SceneAsset &A = *s_asset;
    const int base = A.mtop + (HZ - A.lhz);                      // the picture row of the layer's first
    for (int y = 0; y < HZ; y++) {
        uint16_t *o = s_still + y * LW;
        uint8_t *cl = s_clear + y * LW;
        const int r = y - base;
        for (int x = 0; x < LW; x++) {
            uint16_t c = A.sky ? A.sky[y * LW + x] : s_skyRowD[y * 4 + (x & 3)];
            const int a = r >= 0 ? A.malpha[r * LW + x] : 0;
            if (a > 3) c = blend(c, spread(A.mcol[r * LW + x]), (uint32_t)((a + 4) >> 3));
            o[x] = c;
            int show = 255 - a;
            if (s_phase == 1) show = show * (255 - CLOUDA_STORM[y * LW + x]) / 255;
            cl[x] = (uint8_t)((show + 4) >> 3);
        }
    }
    picture_done(s_still, (size_t)HZ * LW * 2);
    picture_done(s_clear, (size_t)HZ * LW);
}

// Row y of the backdrop.  Fire, storm: the still part is in row already.
HOT static void draw_backdrop(int y, uint16_t *row, const uint8_t *aux, int worker) {
    if (s_phase == 0) {
        const uint8_t *clear = aux + (y - s_y0) * LW;
        draw_stars(y, row, clear);
        draw_moon(y, row, clear);
    } else if (s_phase == 1) {
        draw_sun(y, row, aux + (y - s_y0) * LW);
        // The sunset's light, and any lightning: two look-ups a pixel.
        if (s_tintOn) {
            for (uint32_t *o = (uint32_t *)row, *e = o + LW / 2; o < e; o++) {
                const uint32_t c = *o;
                *o = (uint32_t)(s_tintHi[(c >> 8) & 255] + s_tintLo[c & 255]) |
                     (uint32_t)(s_tintHi[c >> 24] + s_tintLo[(c >> 16) & 255]) << 16;
            }
        }
        if (y >= MIRROR_Y0 && !(y & 1)) {                        // for the wet ground
            uint16_t *m = s_mirror[(y - MIRROR_Y0) >> 1];
            for (int x = 0; x < LW / 2; x++) m[x] = row[x * 2];
        }
    } else {
        if (aux) draw_mountains(y, row, aux, g_mRow[s_y0], worker);
    }
}

void scene_strip_source(int s, StripSource &src) {
    const int y = s * SCENE_STRIP;
    src.base = src.aux = nullptr;
    src.baseStride = LW * 2;
    src.auxBytes = 0;
    if (y >= HZ) {                                                // the ground is calculated, but for this
        src.aux = g_vq + (y - HZ) * (LW / 2);
        src.auxBytes = SCENE_STRIP * (LW / 2);
        return;
    }
    if (s_phase < 2) {
        src.base = s_still + y * LW;
        src.aux = s_clear + y * LW;
        src.auxBytes = SCENE_STRIP * LW;
    } else {
        if (y < CLOUD_ROWS) {
            src.base = s_cloudSky + y * (CLOUD_PW + LW) + (int)s_cloudOff;
            src.baseStride = (CLOUD_PW + LW) * 2;
        } else if (g_mRow[y] < s_asset->msolid) {                  // (below that the mountains hide it)
            src.base = s_snowSky + (y - CLOUD_ROWS) * LW;
        }
        const int last = y + SCENE_STRIP - 1;
        if (g_mRow[last] == 0 && g_mFy[last] == 0) return;         // above the mountains
        const int r0 = g_mRow[y], r1 = g_mRow[last] + 1 < s_asset->mh ? g_mRow[last] + 1 : s_asset->mh - 1;
        src.aux = s_layer + r0 * LAYER_ROW;
        src.auxBytes = (uint32_t)(r1 - r0 + 1) * LAYER_ROW;
    }
}

/* ================================================================ phases */

static_assert(SNOW_HZ % SCENE_STRIP == 0 && ASSET_HZ % SCENE_STRIP == 0 && ASSET_W == LW, "see enter_phase()");
static const char *const NAMES[] = { "fire", "storm", "snow" };

static void enter_phase(int p) {
    s_phase = p;
    s_time = 0;
    s_asset = p == 0 ? &ASSET_FIRE : p == 1 ? &ASSET_STORM : &ASSET_SNOW;
    // The horizon: snow's is lower, for more of the mountains.
    // (A multiple of SCENE_STRIP: a strip is all backdrop or all ground.)
    const int newHZ = p == 2 ? SNOW_HZ : ASSET_HZ;
    if (newHZ != HZ) { HZ = newHZ; GR = LH - HZ; ground_tables_init(); }
    s_zoom = 1;
    zoom_step();
    if (p == 0) {
        moon_init();
        static const float sky[][4] = { { 0, 3, 5, 16 }, { 0.55f, 10, 14, 38 }, { 1, 34, 30, 56 } };
        sky_rows(sky, 3);
        compose_still();
        moon_step();
        stars_step();
        const float base[3] = { 20, 15, 12 }, line[3] = { 64, 44, 34 }, haze[3] = { 14, 13, 24 };
        ground_colors(base, line, haze);
        fire_enter();
    } else if (p == 1) {
        sun_init();
        compose_still();
        sun_step();
        tint_tables();
        const float base[3] = { 16, 12, 22 }, line[3] = { 92, 64, 84 }, haze[3] = { 70, 40, 52 };
        ground_colors(base, line, haze);
        storm_enter();
    } else {
        const float base[3] = { 214, 220, 232 }, line[3] = { 150, 164, 192 }, haze[3] = { 196, 202, 216 };
        ground_colors(base, line, haze);
        clouds_enter();
        snow_enter();
    }
}

bool scene_init(void) {
    for (int i = 0; i < RING; i++) {
        s_ringC[i] = cosf(i * 6.2831853f / RING);
        s_ringS[i] = sinf(i * 6.2831853f / RING);
    }
    s_still = (uint16_t *)picture_alloc((size_t)ASSET_HZ * LW * 2);
    s_clear = (uint8_t *)picture_alloc((size_t)ASSET_HZ * LW);
    ground_tables_init();
    if (!s_still || !s_clear || !g_vq || !layer_init() || !snow_sky_init()) return false;
    fire_init_tables();
    stars_init();
    fire_layout();
    enter_phase(0);
    ground_step();
    return s_logPx != nullptr;
}

void scene_next_phase(void) { s_skip = true; }
int scene_phase(void) { return s_phase; }
const char *scene_phase_name(void) { return NAMES[s_phase]; }
#ifdef SCENE_HOST
float scene_host_flash(void) { return s_flash; }
#endif

float scene_brightness(void) {
    float b = fminf(s_pt / SCENE_FADE_SECONDS, (SCENE_PHASE_SECONDS - s_pt) / SCENE_FADE_SECONDS);
    if (s_out >= 0) b = fminf(b, 1 - s_out / SCENE_FADE_SECONDS);
    return clampf(b, 0, 1);
}

static float s_dt = 0;

// The frame's step is in three parts so two workers can share it:
// scene_step_begin() (time, scene changes), then scene_step_main() and
// scene_step_helper() side by side.
void scene_step_begin(float dt) {
    uint32_t t0 = CYC();
    if (dt > 0.2f) dt = 0.2f;
    s_dt = dt;
    if (s_skip) {                    // the scene carries on as it was, fading out
        s_skip = false;
        if (s_out < 0) s_out = 0;
    }
    if (s_out >= 0) s_out += dt;
    s_time += dt;
    s_pt += dt;
    if (s_pt >= SCENE_PHASE_SECONDS || s_out >= SCENE_FADE_SECONDS) {
        s_pt = s_out >= SCENE_FADE_SECONDS ? 0 : s_pt - SCENE_PHASE_SECONDS;
        s_out = -1;
        enter_phase((s_phase + 1) % 3);
    }
    s_groundZ += GROUND_SPEED * dt;
    s_groundZ -= floorf(s_groundZ);
    s_zoom = 1 + ZOOM_GROWTH[s_phase] * (s_pt / SCENE_PHASE_SECONDS);
    s_prof[0][SCENE_PROF_STEP] += CYC() - t0;
}

void scene_step_main(void) {
    uint32_t t0 = CYC();
    const float dt = s_dt;
    if (s_phase == 2) zoom_step();                 // (the others' mountains stand still)
    switch (s_phase) {
    case 0: fire_step(dt); break;
    case 1: storm_step(dt); sun_step(); tint_tables(); break;
    default:
        snow_step(dt);
        s_cloudOff += CLOUD_STEP;
        if (s_cloudOff >= CLOUD_PW) s_cloudOff -= CLOUD_PW;
        break;
    }
    ground_step();
    if (s_phase == 0) glow_tables();
    s_prof[0][SCENE_PROF_STEP] += CYC() - t0;
}

void scene_step_helper(void) {
    uint32_t t0 = CYC();
    if (s_phase == 0) {
        puffs_step(s_dt);
        smoke_build();
        moon_step();
        stars_step();
    }
    s_prof[1][SCENE_PROF_STEP] += CYC() - t0;
}

void scene_step(float dt) {
    scene_step_begin(dt);
    scene_step_main();
    scene_step_helper();
}

/* ================================================================ drawing */

// Row y of the ground.  vq: its row of g_vq, by distance from the centre.
HOT static void draw_ground(int y, uint16_t *row, const uint8_t *vq) {
    const int j = y - HZ;
    const uint16_t *lut = g_lut + j * NQ;
    if (s_phase == 0 && j >= s_glowJ0 && j < s_glowJ1) {
        // The firelight: each column's level (dithered) picks a colour table;
        // 0 is the plain ground.
        const uint8_t *lv = s_glowLv[y & 3];
        const uint16_t *t[GLOW_LEVELS + 1];
        for (int k = 1; k <= GLOW_LEVELS; k++) t[k] = s_glowLut[k - 1] + (j - s_glowJ0) * NQ4;
        uint32_t *o = (uint32_t *)row;
        for (int x = 0; x < LW; x += 2) {
            const int q0 = vq[x < CX ? CX - 1 - x : x - CX], q1 = vq[x < CX ? CX - 2 - x : x + 1 - CX];
            const int l0 = lv[x], l1 = lv[x + 1];
            *o++ = (uint32_t)(l0 ? t[l0][q0 >> 2] : lut[q0]) | (uint32_t)(l1 ? t[l1][q1 >> 2] : lut[q1]) << 16;
        }
        return;
    }
    if (s_phase == 1 && j < GR - GR / 4) {
        // Wet ground: the backdrop mirrored, rippled, stronger at a grazing
        // angle.  (The lightning is in the ground table.  The nearest quarter,
        // where the reflection is weakest, goes without.)
        const uint16_t *m = s_mirror[g_reflY[j]];
        const uint32_t k = g_reflK[j];
        uint32_t *o = (uint32_t *)row;
        for (int x = 0; x < LW; x += 2) {
            const int q0 = vq[x < CX ? CX - 1 - x : x - CX], q1 = vq[x < CX ? CX - 2 - x : x + 1 - CX];
            const uint32_t r = scaleS(spread(*m++), k);
            *o++ = unspread(sat(spread(lut[q0]) + r)) | (uint32_t)unspread(sat(spread(lut[q1]) + r)) << 16;
        }
        return;
    }
    // Plain: the two halves mirror each other.
    uint32_t *right = (uint32_t *)(row + CX), *left = right;
    for (int d = 0; d < LW / 2; d += 2) {
        const uint32_t a = lut[vq[d]], b = lut[vq[d + 1]];
        *right++ = a | b << 16;
        *--left = b | a << 16;
    }
}

HOT void scene_render_strip(int s, uint16_t *dst, const uint8_t *aux, int worker) {
    s_dst = dst;
    s_y0 = s * SCENE_STRIP;
    volatile uint32_t *prof = s_prof[worker];
    uint32_t t = CYC();
    auto lap = [&](int k) { const uint32_t now = CYC(); prof[k] += now - t; t = now; };
    for (int y = s_y0; y < s_y0 + SCENE_STRIP; y++) {
        if (y < HZ) draw_backdrop(y, rowp(y), aux, worker);
        else draw_ground(y, rowp(y), aux + (y - s_y0) * (LW / 2));
    }
    lap(s_y0 < HZ ? SCENE_PROF_SKY : SCENE_PROF_GROUND);
    switch (s_phase) {
    case 0:
        for (int y = s_y0; y < s_y0 + SCENE_STRIP; y++) {
            uint16_t *row = rowp(y);
            draw_logs(y, row);
            draw_puffs(y, row);
        }
        lap(SCENE_PROF_SMOKE);
        for (int y = s_y0; y < s_y0 + SCENE_STRIP; y++) draw_flames(y, rowp(y));
        draw_embers();
        break;
    case 1: draw_bolt(); draw_splashes(); draw_rain(); break;
    default: draw_snow(); break;
    }
    lap(SCENE_PROF_OVER);
}

void scene_take_profile(uint32_t out[SCENE_PROF_N]) {
    for (int k = 0; k < SCENE_PROF_N; k++) {
        out[k] = 0;
        for (int w = 0; w < SCENE_WORKERS; w++) { out[k] += s_prof[w][k]; s_prof[w][k] = 0; }
    }
}
