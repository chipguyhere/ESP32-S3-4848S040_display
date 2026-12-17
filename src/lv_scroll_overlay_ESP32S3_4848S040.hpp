/*
 * lv_scroll_overlay_ESP32S3_4848S040.hpp - smooth, frame-locked scrolling of
 * large LVGL lists and pages on the ESP32-4848S040, with LVGL as the renderer.
 *
 * Ported from lv_scroll_overlay_JC8012P4A1C.hpp (ESP32-P4), same API.
 *
 * An attached scrollable object gets a framebuffer of its own in PSRAM, the
 * "ring", about three windows tall.  While a finger drags the object (or a
 * fling coasts), LVGL draws its rows into the ring off screen, ahead of the
 * scroll, and the display's bounce fill assembles the panel's rows from two
 * places: the framebuffer everywhere except the object, and the ring, at that
 * frame's scroll offset, inside it (display.setGatherFn()).  Moving the list
 * is then a matter of reading other ring rows: nothing is drawn or copied for
 * a frame, so it moves on every panel frame and never tears.  Rows LVGL
 * hasn't drawn into the ring yet are read from the framebuffer, which showed
 * them when the scroll began.  When the list stops, its window is copied from
 * the ring into the next framebuffer, LVGL's scroll position is set to match
 * (the pixels are the ones LVGL would draw), and the screen is LVGL's again.
 *
 * The ring is laid out the way the panel scans: at rotations 0 and 180 a ring
 * row is a row of the list; at 90 and 270 it is a column of it.
 *
 * Use (any rotation; see README-scroll.md for the limits):
 *
 *     #include "lv_setup.hpp"
 *     #include <lv_scroll_overlay_ESP32S3_4848S040.hpp>
 *
 *     scrollOverlay.begin();
 *     lv_setup.begin();
 *     ... build the UI ...
 *     lv_obj_update_layout(lv_screen_active());
 *     scrollOverlay.attach(list);     // up to S040_SO_MAX_PANES objects
 *
 * Who runs what: touch, LVGL's off-screen drawing and the hand-back decision
 * run in LVGL's thread (inside lv_timer_handler()); writes to PSRAM run in
 * lv_setup's copy task; the motion, the piece lists and the scrollbar run in
 * the display's fill task, once per panel frame.
 *
 * Copyright (c) 2026 chipguyhere
 * MIT License
 */
#pragma once

#ifdef CHIPGUY_LV_SCROLL_OVERLAY_INCLUDED
#error "lv_scroll_overlay_ESP32S3_4848S040.hpp may be included in one file only"
#endif
#define CHIPGUY_LV_SCROLL_OVERLAY_INCLUDED

#include <lv_setup_ESP32S3_4848S040.hpp>   // display, lv_setup (a no-op after lv_setup.hpp)
#include "lvgl_private.h"       // lv_refr_set_disp_refreshing, display->layer_head, obj->coords
#include "esp_timer.h"
#include "esp_heap_caps.h"

#if !LV_VERSION_CHECK(9, 6, 0)
#error "The scroll overlay needs LVGL 9.6 or later (it draws through LVGL's private API)."
#endif

#ifndef S040_SO_MAX_PANES
#define S040_SO_MAX_PANES 4
#endif

class S040ScrollOverlay {
public:
    // Tuning, may be changed at any time.
    int   dragThreshold = 8;          // px of vertical travel before a press becomes a scroll
    float friction = 0.945f;          // fling speed kept per 1/42 s, whatever the refresh rate
    float maxSpeed = 90.0f;           // px per frame
    float tapThroughSpeed = 15.0f;    // px per second: a press on a list coasting slower than this (or
                                      // stopped) stops it and reaches LVGL as a press; faster, it catches
    // Flinging: the release speed is a straight-line fit to the finger's
    // positions in the last flingWindowMs before it stopped moving.  A finger
    // still for restMs before the release rested, and doesn't throw.
    int   flingWindowMs = 100;
    int   restMs = 90;
    float minFlingSpeed = 1.0f;       // px per frame: slower releases just stop
    float flingGain = 1.0f;           // multiplies the measured speed
    bool  debugFling = false;         // print each release's samples and verdict on Serial
    int   drawBudgetUs = 12000;       // the longest LVGL's thread draws ahead per lv_timer_handler() call
    int   verifyEvery = 0;            // testing: compare every nth gathered chunk with its sources (0: none)
    // Set before attach().
    float marginScreens = 1.0f;       // ring rows above and below the window, in window heights...
    int   minMarginRows = 320;        // ...but at least this many

    struct Stats {
        uint32_t frames;                // panel frames the overlay ran
        uint32_t late, dropped;         // display chunks (all of them) that missed their deadline / were skipped
        int32_t  minSlackUs;            // the closest any chunk came to its deadline
        uint32_t takeovers, hotTakeovers, handbacks, tapThroughs;   // hot: while another list already moved
        uint32_t handbackMaxUs;         // the longest copy of a window back into a framebuffer
        uint32_t lateHandback;          // of `late`: while a window was being copied back
        uint32_t lateAfter;             // of `late`: from then until the framebuffer took over
        uint32_t held;                  // frames a list waited for rows to be drawn
        uint32_t rowsRendered, renderUs, drawUs;   // rows drawn into rings; LVGL's thread's time; LVGL's share
        uint32_t depositUs, depositBytes;          // the copy task's time writing them to PSRAM
        uint32_t dirtyRows;             // rows LVGL changed inside a moving object (drawn again in the ring)
        uint32_t ringBytes, fbBytes;    // where the moving windows were read from
        uint32_t maxPieces, refused;    // the longest piece list; lists that didn't fit
        uint32_t verified, verifyBad;   // chunks compared with their sources; that differed
    };

    // Connect to the touch input.  Before or after lv_setup.begin().
    bool begin()
    {
        lv_setup.touchFilter = _touchFilterCb;
        lv_setup.touchFilterCtx = this;
        return true;
    }

    // Take over scrolling of obj, a vertically scrollable object (a list, a
    // flex column, a page).  Call after the UI is laid out.
    bool attach(lv_obj_t *obj)
    {
        int slot = 0;
        while (slot < _nPanes && _panes[slot].obj) slot++;
        if (!obj || slot >= S040_SO_MAX_PANES || _find(obj)) return false;
        if (!lv_setup.renderer() || !lv_setup.bandHalf(0) || display.halfResolution() ||
            display.getColorMode() != ESP32S3_4848S040::COLOR_RGB565) {
            Serial.println("scrollOverlay: needs lv_setup's defaults (partialRender, full resolution, RGB565)");
            return false;
        }
        _rot = lv_setup.rotation();
        _W = display.width();
        _H = display.height();
        _along = _rot == 90 || _rot == 270;
        lv_obj_update_layout(obj);
        Pane &p = _panes[slot];
        memset((void *)&p, 0, sizeof p);
        p.obj = obj;
        _measure(p);
        const int w = p.x1 - p.x0;
        if (w <= 0 || p.visRows <= 0) {
            Serial.println("scrollOverlay: the object has no size yet");
            p.obj = nullptr;
            return false;
        }
        _readScrollbar(p);
        const int32_t margin = LV_MAX((int32_t)(p.visRows * marginScreens), (int32_t)minMarginRows);
        p.ringRows = p.visRows + 2 * margin;
        // Whole cache lines per row (or line).
        p.stride = ((_along ? p.ringRows : w) + 31) & ~31;
        p.ringBytes = (size_t)(_along ? w : p.ringRows) * p.stride * 2;
        p.ring = (uint16_t *)heap_caps_aligned_alloc(64, p.ringBytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        // Which ring rows have been drawn: read by the fill task every frame.
        p.drawn = (uint8_t *)heap_caps_calloc(p.ringRows, 1, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (!_patch) _patch = (uint16_t *)heap_caps_malloc(4 * PATCH_PX * 2, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
        if (!p.ring || !p.drawn || !_patch || !display.setGatherFn(_gatherCb, _drawCb, this)) {
            Serial.println(!p.ring ? "scrollOverlay: no PSRAM for the ring" : "scrollOverlay: no internal RAM");
            heap_caps_free(p.ring);
            heap_caps_free(p.drawn);
            p.obj = nullptr;
            return false;
        }
        if (p.sbOn) lv_obj_set_scrollbar_mode(obj, LV_SCROLLBAR_MODE_OFF);
        // LVGL must not scroll the object itself: a press that moves sideways
        // first is left to LVGL, and would become its own, slow, scroll once
        // it turned vertical.  lv_obj_scroll_by_raw() ignores the flag.
        p.scrollable = lv_obj_is_scrollable(obj);
        lv_obj_set_scrollable(obj, false);
        if (!_timer) {
            // Period 0: every lv_timer_handler() call.  (LVGL's tick only
            // advances once per panel frame.)
            _timer = lv_timer_create(_timerCb, 0, this);
            lv_timer_pause(_timer);
            lv_display_add_event_cb(lv_obj_get_display(obj), _invalidateCb, LV_EVENT_INVALIDATE_AREA, this);
        }
        lv_obj_add_event_cb(obj, _deletedCb, LV_EVENT_DELETE, this);
        // Panel order, for the piece lists.
        if (slot == _nPanes) {
            _order[slot] = (uint8_t)slot;
            __sync_synchronize();
            _nPanes = slot + 1;
        }
        for (int i = 1; i < _nPanes; i++)
            for (int j = i; j > 0 && _panes[_order[j]].px0 < _panes[_order[j - 1]].px0; j--) {
                const uint8_t t = _order[j]; _order[j] = _order[j - 1]; _order[j - 1] = t;
            }
        return true;
    }

    // Give obj back to LVGL for good and free its ring.  (Done by itself when
    // obj is deleted.)
    void detach(lv_obj_t *obj)
    {
        Pane *p = _find(obj);
        if (!p) return;
        enable(obj, false);
        lv_obj_remove_event_cb_with_user_data(obj, _deletedCb, this);
        _drop(*p, true);
    }

    // Leave obj to LVGL's own scrolling (false), or take it back (true).
    // Takes effect at the next press.
    void enable(lv_obj_t *obj, bool on)
    {
        Pane *p = _find(obj);
        if (!p || p->disabled == !on) return;
        p->disabled = !on;
        if (p->sbOn) lv_obj_set_scrollbar_mode(obj, on ? LV_SCROLLBAR_MODE_OFF : p->sbMode);
        lv_obj_set_scrollable(obj, on ? false : p->scrollable);
    }

    // True while the overlay is showing any attached object.
    bool active() const
    {
        for (int i = 0; i < _nPanes; i++) if (_panes[i].mode != IDLE) return true;
        return false;
    }

    // Throw obj as a finger would (positive: content moves up).
    void fling(lv_obj_t *obj, float pxPerSec)
    {
        Pane *p = _find(obj);
        if (!p || p->disabled) return;
        if ((p->mode == IDLE || p->mode == RELEASE) && !_takeover(*p, 0, 0)) return;
        const float v = pxPerSec * display.framePeriodUs() / 1e6f;
        p->v = LV_CLAMP(-maxSpeed, v, maxSpeed);
        __sync_synchronize();
        p->mode = FLING;
    }

    Stats takeStats()
    {
        Stats s = _st;
        memset((void *)&_st, 0, sizeof _st);
        s.late = g_bbDmaLate - _lateBase;
        s.dropped = g_bbDroppedCount - _dropBase;
        s.refused = g_gatherRefused - _refusedBase;
        _lateBase += s.late;
        _dropBase += s.dropped;
        _refusedBase += s.refused;
        s.minSlackUs = g_bbDmaMinSlackUs;
        g_bbDmaMinSlackUs = INT32_MAX;
        s.maxPieces = g_gatherMaxPieces;
        g_gatherMaxPieces = 0;
        return s;
    }

    // For tests: draw attached object i's (0: the first attached) window into its ring off screen and
    // count the pixels that differ from what LVGL drew on screen.  With
    // everything still; 0xFFFFFFFF if it can't run now.
    uint32_t selfTest(int i, uint32_t *us = nullptr)
    {
        if (i < 0 || i >= _nPanes || !_panes[i].obj || active()) return 0xFFFFFFFF;
        lv_refr_now(nullptr);
        lv_setup.waitCopies();
        while (display.pendingFramebuffer() != display.activeFramebuffer()) vTaskDelay(1);
        Pane &p = _panes[i];
        _measure(p);
        const int32_t s = lv_obj_get_scroll_y(p.obj);
        const int64_t t0 = esp_timer_get_time();
        for (int32_t v = s; v < s + p.visRows;) {
            const int32_t n = _fit(p, v, s + p.visRows - v);
            _render(p, v, n, ROWS);
            v += n;
        }
        _drain();
        if (us) *us = (uint32_t)(esp_timer_get_time() - t0);
        const uint16_t *fb = display.framebufferByIndex(display.activeFramebuffer());
        Run runs[MAX_RUNS];
        const int nr = _ringRuns(p, s, runs);
        uint32_t diff = 0;
        for (int r = p.py0; r < p.py1; r++) {
            ESP32S3_4848S040::GatherPiece q[MAX_RUNS];
            const int n = _rowPieces(p, r, nullptr, s, runs, nr, q);
            const uint16_t *a = fb + (size_t)r * _W + p.px0;
            for (int k = 0; k < n; k++) {
                const uint16_t *b = (const uint16_t *)q[k].src;
                for (uint32_t x = 0; x < q[k].bytes / 2; x++) diff += *a++ != *b++;
            }
        }
        return diff;
    }

private:
    // RELEASE: the window is on its way into a framebuffer; the overlay shows
    // it until that framebuffer is on screen.  LVGL already owns the object.
    enum : uint8_t { IDLE, DRAG, FLING, SETTLED, RELEASE };
    enum : uint8_t { T_NONE, T_PENDING, T_OWNED, T_PASS };
    enum : uint8_t { ROWS, BELOW, ABOVE };       // what a landed strip extends (see _land)
    static constexpr int MAX_RUNS = 16;
    static constexpr float CATCH_UP = 48;        // px a held drag may lag the finger and still catch up
    static constexpr int MAX_STRIP = 96;         // rows LVGL draws at a time, if they fit half its band

    // A stretch of the window's rows that comes from one place.
    struct Run { int32_t v, n; bool fb; };

    struct Pane {
        lv_obj_t *obj;
        int16_t x0, x1, y0, y1;              // the scrolling window in LVGL's coordinates (inside the border)
        int16_t px0, px1, py0, py1;          // the same on the panel
        int32_t visRows, maxScroll;          // virtual rows run 0 .. maxScroll + visRows
        lv_area_t coords;                    // the object's own area, for the scrollbar
        // The ring.  Virtual row v (the row at the window's top when scrolled
        // to v) is ring row v % ringRows; see _ringAt() for where its pixels are.
        uint16_t *ring;
        uint32_t stride;                     // pixels per ring row (0/180) or per line (90/270)
        size_t   ringBytes;
        int32_t  ringRows;
        uint8_t *drawn;                      // per ring row: 0 = still read from the framebuffer
        volatile int32_t validLo, validHi;   // virtual rows that can be shown
        int32_t planLo, planHi;              // the same, with the strips still on their way
        int32_t s0;                          // LVGL's scroll at takeover: the framebuffer shows rows s0 ..
        int32_t fbLo, fbHi;                  // rows of it not yet drawn into the ring
        int32_t dirtyLo, dirtyHi;            // rows LVGL invalidated since: draw again
        // Motion (the fill task moves it in FLING; LVGL's thread sets the finger)
        volatile uint8_t mode;
        volatile uint32_t lateAt;
        volatile bool landed;                // RELEASE: the window is in a framebuffer
        volatile float off, v, anchorOff;
        volatile int32_t anchorY, fingerY;
        volatile int32_t shown;              // this frame's offset
        // Fixed for a frame by _step() (fill task only)
        bool live;
        Run runs[MAX_RUNS];
        int nRuns;
        struct { int16_t x1, y1, x2, y2; } sb[2];   // the scrollbar's thumb on the panel, by frame parity
        // Scrollbar style
        bool sbOn, disabled, scrollable;     // scrollable: LVGL's flag before attach()
        lv_scrollbar_mode_t sbMode;
        int16_t sbW, sbPadR, sbPadT, sbPadB, sbLen, sbR;
        uint8_t sbOpa;
        uint16_t sbColor;
        uint8_t cap[16][16];                 // corner coverage, 0..255, [dy][dx] from the corner
    };

    // A drawn strip on its way to the ring, or a window on its way back.
    struct Job { S040ScrollOverlay *self; Pane *p; const uint16_t *px; int32_t v, n; uint8_t what; uint32_t ticket; };

    Pane _panes[S040_SO_MAX_PANES] = {};
    volatile int _nPanes = 0;
    uint8_t _order[S040_SO_MAX_PANES] = {};      // pane indices by px0
    int _rot = 0;
    int _W = 0, _H = 0;                          // the panel, in its own orientation
    bool _along = false;                         // 90/270: lists scroll along the panel's rows
    lv_timer_t *_timer = nullptr;
    Job _jobs[2] = {};                           // one per half of LVGL's band
    int _half = 0;
    Job _hb[S040_SO_MAX_PANES] = {};
    static constexpr int PATCH_PX = 1024;        // per chunk: the scrollbars' pixels (see _bakeThumbs)
    uint16_t *_patch = nullptr;                  // 4 patches of internal RAM the DMA can read
    uint32_t _patchN = 0;
    bool _moving = false;                        // inside _handback()'s lv_obj_scroll_by_raw()
    int64_t _latched = -1;                       // the frame _step() last ran for
    Stats _st = {};
    uint32_t _lateBase = 0, _dropBase = 0, _refusedBase = 0, _verifyN = 0;
    // Touch
    uint8_t _track = T_NONE;
    int _trackPane = -1;
    int32_t _px0 = 0, _py0 = 0;
    bool _wasPressed = false;
    static constexpr int _NS = 16;
    struct Sample { int64_t t; int32_t y; } _samples[_NS] = {};
    int _nSamples = 0;

    // ------------------------------------------------------------- geometry
    void _measure(Pane &p)
    {
        lv_obj_t *o = p.obj;
        lv_obj_get_coords(o, &p.coords);
        int32_t bw = lv_obj_get_style_border_width(o, LV_PART_MAIN);
        if (lv_obj_get_style_border_opa(o, LV_PART_MAIN) <= LV_OPA_MIN) bw = 0;
        const lv_border_side_t side = lv_obj_get_style_border_side(o, LV_PART_MAIN);
        const int lw = _along ? _H : _W, lh = _along ? _W : _H;      // LVGL's screen
        p.x0 = (int16_t)LV_CLAMP(0, p.coords.x1 + ((side & LV_BORDER_SIDE_LEFT) ? bw : 0), lw);
        p.x1 = (int16_t)LV_CLAMP(0, p.coords.x2 + 1 - ((side & LV_BORDER_SIDE_RIGHT) ? bw : 0), lw);
        p.y0 = (int16_t)LV_CLAMP(0, p.coords.y1 + ((side & LV_BORDER_SIDE_TOP) ? bw : 0), lh);
        p.y1 = (int16_t)LV_CLAMP(0, p.coords.y2 + 1 - ((side & LV_BORDER_SIDE_BOTTOM) ? bw : 0), lh);
        p.visRows = p.y1 - p.y0;
        p.maxScroll = LV_MAX(0, lv_obj_get_scroll_y(o) + lv_obj_get_scroll_bottom(o));
        CGRect r = _toPanel(p.x0, p.y0, p.x1 - 1, p.y1 - 1);
        p.px0 = r.x1; p.px1 = r.x2 + 1; p.py0 = r.y1; p.py1 = r.y2 + 1;
    }

    // An area in LVGL's coordinates on the panel (as LvglRotatedRenderer maps it).
    CGRect _toPanel(int x1, int y1, int x2, int y2) const
    {
        const int R = _W - 1, B = _H - 1;        // the panel's last column and row
        switch (_rot) {
        case 90:  return { (int16_t)y1, (int16_t)(B - x2), (int16_t)y2, (int16_t)(B - x1) };
        case 180: return { (int16_t)(R - x2), (int16_t)(B - y2), (int16_t)(R - x1), (int16_t)(B - y1) };
        case 270: return { (int16_t)(R - y2), (int16_t)x1, (int16_t)(R - y1), (int16_t)x2 };
        default:  return { (int16_t)x1, (int16_t)y1, (int16_t)x2, (int16_t)y2 };
        }
    }

    // 0/180: the first pixel (in panel order) of virtual row v's ring row.
    uint16_t *_ringRow(const Pane &p, int32_t v) const { return p.ring + (size_t)(v % p.ringRows) * p.stride; }
    // 90/270: in line i (panel row py0 + i), the first pixel in panel order of
    // virtual rows [v, v + n), which don't wrap.  At 270 the panel runs
    // through a list's rows backward, so the lines do too.
    uint16_t *_ringAlong(const Pane &p, int i, int32_t v, int32_t n) const
    {
        const int32_t pos = _rot == 90 ? v % p.ringRows : p.ringRows - 1 - (v + n - 1) % p.ringRows;
        return p.ring + (size_t)i * p.stride + pos;
    }

    Pane *_find(lv_obj_t *o)
    {
        for (int i = 0; i < _nPanes; i++) if (_panes[i].obj == o) return &_panes[i];
        return nullptr;
    }

    // The pane a press at (x, y) belongs to: the object LVGL would give it to
    // is the pane's, or in it.  (A popup over a list keeps its touches.)
    int _hit(int32_t x, int32_t y)
    {
        lv_point_t pt = { x, y };
        lv_obj_t *o = lv_indev_search_obj(lv_layer_sys(), &pt);
        if (!o) o = lv_indev_search_obj(lv_layer_top(), &pt);
        if (!o) o = lv_indev_search_obj(lv_screen_active(), &pt);
        for (; o; o = lv_obj_get_parent(o))
            for (int i = 0; i < _nPanes; i++) {
                Pane &p = _panes[i];
                if (p.obj != o || p.disabled) continue;
                // The app may have moved or resized it since the last scroll.
                if (p.mode == IDLE) _measure(p);
                return x >= p.x0 && x < p.x1 && y >= p.y0 && y < p.y1 ? i : -1;
            }
        return -1;
    }

    // Ours if LVGL's was on, in the style LVGL gives it while scrolling.
    void _readScrollbar(Pane &p)
    {
        lv_obj_t *obj = p.obj;
        p.sbMode = lv_obj_get_scrollbar_mode(obj);
        p.sbOn = p.sbMode != LV_SCROLLBAR_MODE_OFF;
        if (!p.sbOn) return;
        lv_display_enable_invalidation(lv_obj_get_display(obj), false);
        const bool had = lv_obj_has_state(obj, LV_STATE_SCROLLED);
        lv_obj_add_state(obj, LV_STATE_SCROLLED);
        p.sbW = lv_obj_get_style_width(obj, LV_PART_SCROLLBAR);
        p.sbPadR = lv_obj_get_style_pad_right(obj, LV_PART_SCROLLBAR);
        p.sbPadT = lv_obj_get_style_pad_top(obj, LV_PART_SCROLLBAR);
        p.sbPadB = lv_obj_get_style_pad_bottom(obj, LV_PART_SCROLLBAR);
        p.sbLen = lv_obj_get_style_length(obj, LV_PART_SCROLLBAR);
        p.sbOpa = lv_obj_get_style_bg_opa(obj, LV_PART_SCROLLBAR);
        p.sbColor = lv_color_to_u16(lv_obj_get_style_bg_color(obj, LV_PART_SCROLLBAR));
        const int32_t rad = lv_obj_get_style_radius(obj, LV_PART_SCROLLBAR);
        if (!had) lv_obj_remove_state(obj, LV_STATE_SCROLLED);
        lv_display_enable_invalidation(lv_obj_get_display(obj), true);
        if (p.sbW <= 0 || p.sbOpa <= LV_OPA_MIN) { p.sbOn = false; return; }
        if (p.sbW > 32) p.sbW = 32;
        p.sbR = (int16_t)LV_MIN(LV_MIN(rad, p.sbW / 2), 15);
        // Coverage of a quarter disc, 4 x 4 samples a pixel, from the corner inward.
        const int r = p.sbR;
        for (int dy = 0; dy < 16; dy++)
            for (int dx = 0; dx < 16; dx++) {
                if (dy >= r || dx >= r) { p.cap[dy][dx] = 255; continue; }
                int in = 0;
                for (int s = 0; s < 16; s++) {
                    const float fx = r - (dx + (s % 4 + 0.5f) / 4), fy = r - (dy + (s / 4 + 0.5f) / 4);
                    in += fx * fx + fy * fy <= (float)r * r;
                }
                p.cap[dy][dx] = (uint8_t)(in * 255 / 16);
            }
    }

    // ------------------------------------------------------------- off-screen drawing (LVGL's thread)
    // Rows to draw in one strip starting at v: at most `want`, what fits half
    // the band, and no wrap inside.
    int32_t _stripRows(const Pane &p) const
    {
        const int32_t fit = (int32_t)(lv_setup_class::bandHalfBytes / ((size_t)(p.x1 - p.x0) * 2));
        return LV_MIN(fit, (int32_t)MAX_STRIP);
    }
    int32_t _fit(const Pane &p, int32_t v, int32_t want) const
    {
        return LV_MIN(LV_MIN(want, _stripRows(p)), p.ringRows - v % p.ringRows);
    }

    // Draw virtual rows [v, v + n) of p into half of LVGL's band, and send
    // them to the ring by the copy task.  LVGL's scroll is left alone: the
    // object's area is stretched for the draw, so rows outside the window
    // aren't clipped away, then put back.
    void _render(Pane &p, int32_t v, int32_t n, uint8_t what)
    {
        const int64_t t0 = esp_timer_get_time();
        const int h = _half;
        _half ^= 1;
        if (_jobs[h].ticket) lv_setup.waitCopies(_jobs[h].ticket);
        uint16_t *px = (uint16_t *)lv_setup.bandHalf(h);
        lv_obj_t *o = p.obj;
        lv_display_t *disp = lv_obj_get_display(o);
        const int32_t sy = p.y0 + (v - lv_obj_get_scroll_y(o));
        const int w = p.x1 - p.x0;
        const int64_t t1 = esp_timer_get_time();

        lv_draw_buf_t db;
        lv_draw_buf_init(&db, w, n, LV_COLOR_FORMAT_RGB565, w * 2, px, (uint32_t)w * 2 * n);
        lv_layer_t layer;
        lv_layer_init(&layer);
        layer.draw_buf = &db;
        layer.display = disp;
        layer.color_format = LV_COLOR_FORMAT_RGB565;
        layer.buf_area = { p.x0, sy, p.x1 - 1, sy + n - 1 };
        layer._clip_area = layer.buf_area;
        layer.phy_clip_area = layer.buf_area;

        const lv_area_t saved = o->coords;
        lv_area_t grown = saved;
        if (sy - 64 < grown.y1) grown.y1 = sy - 64;
        if (sy + n + 64 > grown.y2) grown.y2 = sy + n + 64;

        lv_display_enable_invalidation(disp, false);
        lv_draw_unit_send_event(NULL, LV_EVENT_CHILD_CREATED, &layer);
        lv_display_t *dOld = lv_refr_get_disp_refreshing();
        lv_layer_t *hOld = disp->layer_head;
        disp->layer_head = &layer;
        lv_refr_set_disp_refreshing(disp);
        o->coords = grown;
        lv_obj_redraw(&layer, o);
        layer.all_tasks_added = true;
        for (uint32_t g = 0; layer.draw_task_head && g < 100000; g++) lv_draw_dispatch();
        o->coords = saved;
        disp->layer_head = hOld;
        lv_refr_set_disp_refreshing(dOld);
        lv_draw_unit_send_event(NULL, LV_EVENT_SCREEN_LOAD_START, &layer);
        lv_draw_unit_send_event(NULL, LV_EVENT_CHILD_DELETED, &layer);
        lv_display_enable_invalidation(disp, true);

        const int64_t t2 = esp_timer_get_time();
        Job &j = _jobs[h];
        j = { this, &p, px, v, n, what, 0 };
        j.ticket = lv_setup.postCopy(_depositCb, &j);
        _st.rowsRendered += n;
        _st.drawUs += (uint32_t)(t2 - t1);
        _st.renderUs += (uint32_t)(esp_timer_get_time() - t0);
    }

    // Until every strip has landed: LVGL may have its band back.
    void _drain()
    {
        for (Job &j : _jobs) if (j.ticket) { lv_setup.waitCopies(j.ticket); j.ticket = 0; }
    }

    // ------------------------------------------------------------- PSRAM writes (the copy task)
    static void _depositCb(void *a)
    {
        Job &j = *(Job *)a;
        j.self->_deposit(j);
    }

    // A strip into the ring, in the panel's order, in paced pieces, each
    // written back from the cache so the GDMA sees it.  Then publish it.
    void _deposit(const Job &j)
    {
        const int64_t t0 = esp_timer_get_time();
        Pane &p = *j.p;
        const int w = p.x1 - p.x0;
        const int32_t n = j.n;
        if (!_along) {
            for (int32_t r = 0; r < n; r++) {
                if (r % 8 == 0) display.paceWrites();
                const uint16_t *s = j.px + (size_t)r * w;
                uint16_t *d = _ringRow(p, j.v + r);
                if (_rot == 180) for (int x = w - 1; x >= 0; x--) *d++ = s[x];
                else memcpy(d, s, (size_t)w * 2);
                if (r % 8 == 7 || r == n - 1)
                    display.writeBackRange(_ringRow(p, j.v + r - r % 8), (size_t)(r % 8 + 1) * p.stride * 2);
            }
        } else {
            for (int i = 0; i < w; i++) {
                if (i % 16 == 0) display.paceWrites();
                uint16_t *const d = _ringAlong(p, i, j.v, n);
                // Line i is panel row py0 + i: the UI column it shows.
                const uint16_t *s = j.px + (_rot == 90 ? w - 1 - i : i);
                if (_rot == 90) for (int32_t r = 0; r < n; r++, s += w) d[r] = *s;
                else for (int32_t r = n - 1; r >= 0; r--, s += w) d[r] = *s;
                display.writeBackRange(d, (size_t)n * 2);
            }
        }
        __sync_synchronize();
        memset(p.drawn + j.v % p.ringRows, 1, n);
        __sync_synchronize();
        if (j.what == BELOW) p.validHi = j.v + n;
        else if (j.what == ABOVE) p.validLo = j.v;
        _st.depositUs += (uint32_t)(esp_timer_get_time() - t0);
        _st.depositBytes += (uint32_t)n * w * 2;
    }

    // The window, at offset j.v, from the ring into the framebuffer being
    // built, then that framebuffer on screen.  It is one more frame of
    // lv_setup's renderer, which brings its other buffers up to date later.
    static void _handbackCb(void *a)
    {
        Job &j = *(Job *)a;
        Pane &p = *j.p;
        const int W = j.self->_W;
        const uint32_t late0 = g_bbDmaLate;
        const int64_t t0 = esp_timer_get_time();
        Run runs[MAX_RUNS];
        const int nr = j.self->_ringRuns(p, j.v, runs);
        uint16_t *const fb = lv_setup.renderer()->drawTarget();
        for (int r = p.py0; r < p.py1; r++) {
            if ((r - p.py0) % 8 == 0) display.paceWrites();
            ESP32S3_4848S040::GatherPiece q[MAX_RUNS];
            const int n = j.self->_rowPieces(p, r, nullptr, j.v, runs, nr, q);
            uint8_t *d = (uint8_t *)(fb + (size_t)r * W + p.px0);
            for (int k = 0; k < n; k++) { memcpy(d, q[k].src, q[k].bytes); d += q[k].bytes; }
            if ((r - p.py0) % 8 == 7 || r == p.py1 - 1) {
                const int a = r - (r - p.py0) % 8;
                uint16_t *from = fb + (size_t)a * W + p.px0;
                display.writeBackRange(from, (size_t)(d - (uint8_t *)from));
            }
        }
        lv_setup.renderer()->noteDrawn({ p.px0, p.py0, (int16_t)(p.px1 - 1), (int16_t)(p.py1 - 1) });
        lv_setup.renderer()->frameDone();
        const uint32_t us = (uint32_t)(esp_timer_get_time() - t0);
        if (us > j.self->_st.handbackMaxUs) j.self->_st.handbackMaxUs = us;
        j.self->_st.lateHandback += g_bbDmaLate - late0;
        p.lateAt = g_bbDmaLate;
        __sync_synchronize();
        p.landed = true;
    }

    // ------------------------------------------------------------- takeover / hand-back (LVGL's thread)
    // Nothing is copied or drawn here: the framebuffer shows the window's rows
    // now, so they are read from there until LVGL has drawn them into the ring.
    bool _takeover(Pane &p, int32_t anchorY, int32_t fingerY)
    {
        _finishRelease(p, true);
        _measure(p);
        if (p.maxScroll <= 0 || p.visRows <= 0) return false;
        for (int i = 0; i < _nPanes; i++)
            if (_panes[i].mode != IDLE) { _st.hotTakeovers++; break; }
        const int32_t s = lv_obj_get_scroll_y(p.obj);
        memset(p.drawn, 1, p.ringRows);
        for (int32_t j = 0; j < p.visRows; j++) p.drawn[(s + j) % p.ringRows] = 0;
        p.s0 = s;
        p.validLo = p.planLo = p.fbLo = s;
        p.validHi = p.planHi = p.fbHi = s + p.visRows;
        p.dirtyLo = p.dirtyHi = 0;
        p.off = p.anchorOff = (float)s;
        p.anchorY = anchorY;
        p.fingerY = fingerY;
        p.shown = s;
        p.v = 0;
        _st.takeovers++;
        __sync_synchronize();           // all of it before the fill task sees the mode
        p.mode = DRAG;
        lv_timer_resume(_timer);
        return true;
    }

    // The list has come to rest, with its window drawn in the ring: give it
    // back to LVGL.  The copy task puts the window into a framebuffer; LVGL's
    // scroll moves now, with the redraw it asks for suppressed, because those
    // pixels are on their way.
    void _handback(Pane &p)
    {
        _drain();
        const int32_t s = p.shown;
        p.landed = false;
        __sync_synchronize();
        p.mode = RELEASE;
        Job &j = _hb[&p - _panes];
        j = { this, &p, nullptr, s, p.visRows, ROWS, 0 };
        lv_setup.postCopy(_handbackCb, &j);     // before anything LVGL flushes from now on
        // Not lv_obj_scroll_to_y(): its SCROLL_BEGIN / SCROLL_END toggle
        // LV_STATE_SCROLLED, whose style transition redraws the object.
        // This still sends LV_EVENT_SCROLL.
        _moving = true;
        lv_obj_scroll_by_raw(p.obj, 0, lv_obj_get_scroll_y(p.obj) - s);
        _moving = false;
        _st.handbacks++;
    }

    // RELEASE -> IDLE, once the framebuffer with the window is on screen.
    void _finishRelease(Pane &p, bool wait)
    {
        while (p.mode == RELEASE) {
            if (p.landed && display.activeFramebuffer() == display.pendingFramebuffer()) {
                _st.lateAfter += g_bbDmaLate - p.lateAt;
                p.mode = IDLE;
                return;
            }
            if (!wait) return;
            vTaskDelay(1);
        }
    }

    // Let go of a pane whose object can't be shown any more (its screen was
    // left, it was hidden or deleted): the framebuffers have what LVGL drew.
    void _abandon(Pane &p, bool moveLvgl)
    {
        if (_trackPane == (int)(&p - _panes) && _track != T_NONE) _track = T_PASS;
        if (p.mode == IDLE) return;
        lv_setup.waitCopies();
        for (Job &j : _jobs) if (j.p == &p) j.ticket = 0;
        const bool ours = p.mode != RELEASE;
        p.mode = IDLE;
        if (ours && moveLvgl) lv_obj_scroll_by_raw(p.obj, 0, lv_obj_get_scroll_y(p.obj) - p.shown);
    }

    void _drop(Pane &p, bool moveLvgl)
    {
        _abandon(p, moveLvgl);
        // The fill task may be using the ring until the next frame has begun,
        // and its last gathers still be running.
        const uint32_t f0 = display.frameCount();
        for (int i = 0; i < 100 && display.frameCount() - f0 < 2; i++) vTaskDelay(1);
        p.obj = nullptr;
        heap_caps_free(p.ring);
        heap_caps_free(p.drawn);
        p.ring = nullptr;
        p.drawn = nullptr;
    }

    static void _deletedCb(lv_event_t *e)
    {
        auto *s = (S040ScrollOverlay *)lv_event_get_user_data(e);
        Pane *p = s->_find((lv_obj_t *)lv_event_get_target(e));
        if (p) s->_drop(*p, false);
    }

    // ------------------------------------------------------------- drawing ahead (LVGL's thread)
    static void _timerCb(lv_timer_t *t) { ((S040ScrollOverlay *)lv_timer_get_user_data(t))->_tick(); }

    void _tick()
    {
        bool any = false;
        for (int i = 0; i < _nPanes; i++) {
            _finishRelease(_panes[i], false);
            if (_panes[i].mode != IDLE && !lv_obj_is_visible(_panes[i].obj)) _abandon(_panes[i], true);
            any |= _panes[i].mode != IDLE;
        }
        if (!any) { lv_timer_pause(_timer); return; }
        lv_setup.waitCopies();          // LVGL's last areas are out of its band
        const int64_t t0 = esp_timer_get_time();
        for (bool did = true; did && esp_timer_get_time() - t0 < drawBudgetUs;) {
            did = false;
            for (int i = 0; i < _nPanes; i++) {
                Pane &p = _panes[i];
                const uint8_t m = p.mode;
                if (m == IDLE || m == RELEASE) continue;
                // At rest only the window matters (the hand-back copies it).
                if (_dirtyStep(p) ||
                    (m == SETTLED ? _refreshStep(p, p.shown, p.shown + p.visRows)
                                  : _renderStep(p) || _refreshStep(p, p.planLo, p.planHi))) did = true;
                else if (m == SETTLED) _handback(p);
            }
        }
        _drain();                       // and ours, before LVGL draws in it again
    }

    // An area LVGL invalidates inside an object we are moving: LVGL would
    // redraw it in the framebuffer, where it isn't shown.  Its rows are drawn
    // again into the ring instead, and LVGL is left one pixel to redraw.
    // LVGL's scroll is still the takeover's, so screen row y is virtual row
    // s0 + y - y0.
    static void _invalidateCb(lv_event_t *e)
    {
        auto *s = (S040ScrollOverlay *)lv_event_get_user_data(e);
        lv_area_t *a = (lv_area_t *)lv_event_get_param(e);
        if (!a) return;
        for (int i = 0; i < s->_nPanes; i++) {
            Pane &p = s->_panes[i];
            if (p.mode == IDLE || a->x2 < p.x0 || a->x1 >= p.x1 || a->y2 < p.y0 || a->y1 >= p.y1) continue;
            if (p.mode == RELEASE) {
                // LVGL's again, except for the redraw its own move asks for.
                if (s->_moving && a->x1 >= p.coords.x1 - 32 && a->x2 <= p.coords.x2 + 32 &&
                    a->y1 >= p.coords.y1 - 32 && a->y2 <= p.coords.y2 + 32) {
                    a->x1 = a->x2 = p.x0;
                    a->y1 = a->y2 = p.y0;
                }
                continue;
            }
            const int32_t lo = p.s0 + LV_MAX(a->y1, (int32_t)p.y0) - p.y0;
            const int32_t hi = p.s0 + LV_MIN(a->y2 + 1, (int32_t)p.y1) - p.y0;
            if (p.dirtyLo >= p.dirtyHi) { p.dirtyLo = lo; p.dirtyHi = hi; }
            else { p.dirtyLo = LV_MIN(p.dirtyLo, lo); p.dirtyHi = LV_MAX(p.dirtyHi, hi); }
            s->_st.dirtyRows += (uint32_t)(hi - lo);
            if (a->x1 >= p.x0 && a->x2 < p.x1 && a->y1 >= p.y0 && a->y2 < p.y1) {
                a->x2 = a->x1;
                a->y2 = a->y1;
            }
        }
    }

    // One strip of the rows LVGL invalidated (those in the ring).
    bool _dirtyStep(Pane &p)
    {
        p.dirtyLo = LV_MAX(p.dirtyLo, p.planLo);
        p.dirtyHi = LV_MIN(p.dirtyHi, p.planHi);
        if (p.dirtyLo >= p.dirtyHi) { p.dirtyLo = p.dirtyHi = 0; return false; }
        const int32_t v = p.dirtyLo, n = _fit(p, v, p.dirtyHi - v);
        p.dirtyLo = v + n;
        _render(p, v, n, ROWS);
        return true;
    }

    // One strip of the rows in [lo, hi) still read from the framebuffer.
    bool _refreshStep(Pane &p, int32_t lo, int32_t hi)
    {
        p.fbLo = LV_MAX(p.fbLo, p.planLo);       // evicted meanwhile
        p.fbHi = LV_MIN(p.fbHi, p.planHi);
        const int32_t x = LV_MAX(lo, p.fbLo), y = LV_MIN(hi, p.fbHi);
        if (x >= y) return false;
        if (x == p.fbLo) {
            const int32_t n = _fit(p, x, y - x);
            p.fbLo = x + n;
            _render(p, x, n, ROWS);
        } else {
            // [lo, hi) is the window and [fbLo, fbHi) is no taller, so this is
            // the range's lower end on screen: work up from it.
            int32_t n = LV_MIN(_stripRows(p), y - x);
            const int32_t k = y % p.ringRows;
            if (k > 0 && n > k) n = k;
            p.fbHi = y - n;
            _render(p, y - n, n, ROWS);
        }
        return true;
    }

    // One strip ahead of the scroll, on the side that needs it most.
    bool _renderStep(Pane &p)
    {
        const int32_t cur = p.shown;
        const int32_t content = p.maxScroll + p.visRows;
        const int32_t margin = (p.ringRows - p.visRows) / 2, guard = margin / 2;
        const int32_t strip = LV_MIN(_stripRows(p), margin / 2);
        const int32_t wantLo = LV_MAX(0, cur - margin), wantHi = LV_MIN(content, cur + p.visRows + margin);
        float v = p.v;
        if (p.mode == DRAG) {                    // which way the finger has moved the list so far
            const int32_t d = p.anchorY - p.fingerY;
            v = d > 0 ? 8.0f : d < 0 ? -8.0f : 0.0f;
        }
        int32_t below = wantHi - p.planHi, above = p.planLo - wantLo;
        // Whole strips while the lead is long: LVGL's cost per strip is mostly fixed.
        if (below < strip && wantHi < content && p.planHi - (cur + p.visRows) > margin / 2) below = 0;
        if (above < strip && wantLo > 0 && cur - p.planLo > margin / 2) above = 0;
        if (below <= 0 && above <= 0) return false;
        const float wb = below + (v > 0 ? v * 20 : 0), wa = above + (v < 0 ? -v * 20 : 0);
        if ((below > 0 && wb >= wa) || above <= 0) {
            const int32_t lo = p.planHi;
            int32_t n = LV_MIN(_fit(p, lo, below), strip);
            int32_t newLo = LV_MAX(p.planLo, lo + n - p.ringRows);
            if (newLo > cur - guard && newLo > p.planLo) {     // would evict rows near the window
                n -= newLo - LV_MAX(p.planLo, cur - guard);
                if (n <= 0) return false;
                newLo = LV_MAX(p.planLo, lo + n - p.ringRows);
            }
            if (newLo != p.planLo) {                           // evict first
                _waitFor(p, ABOVE);
                p.validLo = p.planLo = newLo;
            }
            p.planHi = lo + n;
            _render(p, lo, n, BELOW);                          // published when it has landed
        } else {
            int32_t n = LV_MIN(strip, above);
            const int32_t k = p.planLo % p.ringRows;           // no wrap inside a strip
            if (k > 0 && n > k) n = k;
            int32_t newHi = LV_MIN(p.planHi, p.planLo - n + p.ringRows);
            const int32_t keep = LV_MIN(p.planHi, cur + p.visRows + guard);
            if (newHi < keep) {
                n -= keep - newHi;
                if (n <= 0) return false;
                newHi = LV_MIN(p.planHi, p.planLo - n + p.ringRows);
            }
            if (newHi != p.planHi) {
                _waitFor(p, BELOW);
                p.validHi = p.planHi = newHi;
            }
            p.planLo -= n;
            _render(p, p.planLo, n, ABOVE);
        }
        return true;
    }

    // Evicting at one end while a strip that extends that end is still on its
    // way would be undone when it lands: wait for it.
    void _waitFor(Pane &p, uint8_t what)
    {
        for (Job &j : _jobs) if (j.ticket && j.p == &p && j.what == what) lv_setup.waitCopies(j.ticket);
    }

    // ------------------------------------------------------------- touch (LVGL's thread)
    bool _slowEnough(const Pane &p) const
    {
        if (p.mode == SETTLED) return true;
        if (p.mode != FLING) return false;
        const float pxPerSec = p.v * 1e6f / (float)display.framePeriodUs();
        return pxPerSec < tapThroughSpeed && pxPerSec > -tapThroughSpeed;
    }

    // Stop a coasting pane where it is and hand it back at once.
    void _stopAndHandBack(Pane &p)
    {
        _cas(p, FLING, SETTLED);
        // Two frame starts: the offset is final from the second on.
        const uint32_t f0 = display.frameCount();
        for (int i = 0; i < 100 && display.frameCount() - f0 < 2; i++) vTaskDelay(1);
        lv_setup.waitCopies();
        while (_dirtyStep(p) || _refreshStep(p, p.shown, p.shown + p.visRows)) {}
        _handback(p);
    }

    static void _touchFilterCb(lv_indev_t *indev, lv_indev_data_t *data, void *ctx)
    {
        ((S040ScrollOverlay *)ctx)->_touch(indev, data);
    }

    // A new finger position.  Repeats are dropped: a moving finger doesn't
    // report the same point twice.
    void _sample(int32_t y)
    {
        if (_nSamples && _samples[_nSamples - 1].y == y) return;
        if (_nSamples == _NS) { memmove(_samples, _samples + 1, (_NS - 1) * sizeof(Sample)); _nSamples = _NS - 1; }
        _samples[_nSamples++] = { esp_timer_get_time(), y };
    }

    float _releaseSpeed()   // px per frame, positive = content moves up
    {
        const int64_t now = esp_timer_get_time();
        float v = 0;
        const char *why = "";
        int k = _nSamples;
        if (_nSamples < 2) {
            why = "too few samples";
        } else if (now - _samples[_nSamples - 1].t > (int64_t)restMs * 1000) {
            why = "rested";
        } else {
            // Least-squares slope of y over the window (at least two samples).
            const int64_t tEnd = _samples[_nSamples - 1].t;
            k = _nSamples - 2;
            while (k > 0 && tEnd - _samples[k - 1].t <= (int64_t)flingWindowMs * 1000) k--;
            const int m = _nSamples - k;
            double st = 0, sy = 0, stt = 0, sty = 0;
            for (int i = k; i < _nSamples; i++) {
                const double t = (double)(_samples[i].t - tEnd), y = _samples[i].y;
                st += t; sy += y; stt += t * t; sty += t * y;
            }
            const double den = m * stt - st * st;
            const double slope = den > 0 ? (m * sty - st * sy) / den : 0;    // px per us, finger down = +
            v = (float)(-slope * display.framePeriodUs()) * flingGain;
            if (v < minFlingSpeed && v > -minFlingSpeed) { v = 0; why = "slow"; }
            v = LV_CLAMP(-maxSpeed, v, maxSpeed);
        }
        if (debugFling) {
            Serial.printf("fling: %s v %.1f px/frame from", *why ? why : "throw", v);
            for (int i = 0; i < _nSamples; i++)
                Serial.printf(" %s%ld@%ld", i == k ? "[" : "", (long)_samples[i].y, (long)((_samples[i].t - now) / 1000));
            Serial.println(" (y@ms before release)");
        }
        return v;
    }

    void _touch(lv_indev_t *indev, lv_indev_data_t *data)
    {
        const bool pressed = data->state == LV_INDEV_STATE_PRESSED;
        const int32_t x = data->point.x, y = data->point.y;
        const bool down = pressed && !_wasPressed;
        _wasPressed = pressed;

        if (_track == T_NONE && down) {
            const int i = _hit(x, y);
            if (i >= 0) {
                Pane &p = _panes[i];
                if (p.mode != IDLE && _slowEnough(p)) {
                    // Nearly still: stop it and hand it back now, so the press
                    // reaches LVGL with the list where the finger sees it.
                    _stopAndHandBack(p);
                    _st.tapThroughs++;
                }
                if (p.mode != IDLE && p.mode != RELEASE) {
                    // Catch a fling: hold, and drag on from here.
                    p.v = 0;
                    p.anchorOff = p.off;
                    p.anchorY = p.fingerY = y;
                    __sync_synchronize();
                    p.mode = DRAG;
                    _track = T_OWNED;
                    _trackPane = i;
                    _nSamples = 0;
                    _sample(y);
                    data->state = LV_INDEV_STATE_RELEASED;
                    return;
                }
                _track = T_PENDING;
                _trackPane = i;
                _px0 = x;
                _py0 = y;
            }
        }
        switch (_track) {
        case T_PENDING: {
            if (!pressed) { _track = T_NONE; return; }       // a tap: LVGL clicks
            const int32_t dx = x - _px0, dy = y - _py0;
            if (LV_ABS(dx) > dragThreshold && LV_ABS(dx) > LV_ABS(dy)) { _track = T_PASS; return; }
            if (LV_ABS(dy) > dragThreshold) {
                if (!_takeover(_panes[_trackPane], _py0, y)) { _track = T_PASS; return; }   // nothing to scroll
                _track = T_OWNED;
                _nSamples = 0;
                _sample(y);
                lv_indev_reset(indev, NULL);                 // no click, no pressed state
                data->state = LV_INDEV_STATE_RELEASED;
                return;
            }
            data->point.x = _px0;                            // hold still for LVGL
            data->point.y = _py0;
            return;
        }
        case T_OWNED: {
            Pane &p = _panes[_trackPane];
            if (pressed) {
                p.fingerY = y;
                _sample(y);
            } else {
                p.v = _releaseSpeed();
                __sync_synchronize();
                p.mode = FLING;
                _track = T_NONE;
            }
            data->state = LV_INDEV_STATE_RELEASED;
            return;
        }
        case T_PASS:
            if (!pressed) _track = T_NONE;
            return;
        default:
            return;
        }
    }

    static void _cas(Pane &p, uint8_t from, uint8_t to)
    {
        __atomic_compare_exchange_n((uint8_t *)&p.mode, &from, to, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
    }

    // ------------------------------------------------------------- every panel frame (the fill task)
    // Advance each pane's motion and fix this frame's offset, the places its
    // rows come from, and its scrollbar.
    void _step(uint32_t frame)
    {
        bool any = false;
        const uint32_t us = display.framePeriodUs();
        const float keep = powf(friction, (us ? us : 23650) * 42e-6f);      // this frame's share of it
        for (int i = 0; i < _nPanes; i++) {
            Pane &p = _panes[i];
            const uint8_t m = p.mode;
            __sync_synchronize();
            p.sb[frame & 1].y2 = -1;
            p.sb[frame & 1].y1 = 0;
            p.live = m != IDLE;
            if (!p.live) continue;
            any = true;
            if (m == RELEASE) continue;          // as it was: nothing changes any more
            float off = p.off, v = p.v;
            bool stop = false;
            const float finger = (float)(p.anchorY - p.fingerY);
            if (m == DRAG) {
                off = p.anchorOff + finger;
            } else if (m == FLING) {
                off += v;
                v *= keep;
                if (v < 0.2f && v > -0.2f) stop = true;
            }
            if (off < 0) { off = 0; stop = true; }
            if (off > p.maxScroll) { off = (float)p.maxScroll; stop = true; }
            // A finger past an end: re-anchor, so the list follows it again as
            // soon as it turns back.
            if (m == DRAG && stop) p.anchorOff = off - finger;
            const float want = off;
            // Never show rows that aren't there yet: hold the offset.
            const float lo = (float)p.validLo, hi = (float)(p.validHi - p.visRows);
            if (off < lo || off > hi) {
                off = off < lo ? lo : hi;
                _st.held++;
            }
            // A finger a little ahead of the renderer (the first frame of a
            // drag) is caught up with as soon as the rows are there.  One far
            // ahead isn't chased any further: the list would leap.
            const float lead = want - off;
            if (m == DRAG && (lead > CATCH_UP || lead < -CATCH_UP))
                p.anchorOff = off + (lead > 0 ? CATCH_UP : -CATCH_UP) - finger;
            const int32_t sh = LV_CLAMP(0, (int32_t)(off + 0.5f), p.maxScroll);
            if (m == SETTLED || (m == FLING && stop)) off = (float)sh;
            Run runs[MAX_RUNS];
            const int n = _makeRuns(p, sh, runs);
            if (n) {                             // (else too fragmented: keep the last frame's)
                memcpy(p.runs, runs, n * sizeof(Run));
                p.nRuns = n;
                p.shown = sh;
                p.off = off;
            }
            if (m == FLING) {
                p.v = stop ? 0 : v;
                __sync_synchronize();
                if (stop && n) _cas(p, FLING, SETTLED);      // unless a finger caught it meanwhile
            }
            if (p.sbOn && p.maxScroll > 0) _thumb(p, p.shown, frame & 1);
        }
        if (any) _st.frames++;
    }

    // The window at offset s as stretches of rows from the ring or the
    // framebuffer, none wrapping.  Returns their number, 0 if too many.
    static int _makeRuns(const Pane &p, int32_t s, Run *runs)
    {
        int n = 0;
        for (int32_t v = s, end = s + p.visRows; v < end;) {
            const int32_t slot = v % p.ringRows, lim = LV_MIN(end - v, p.ringRows - slot);
            const uint8_t *d = p.drawn + slot, is = *d;
            int32_t k = 1;
            while (k < lim && d[k] == is) k++;
            if (n == MAX_RUNS) return 0;
            runs[n++] = { v, k, !is };
            v += k;
        }
        return n;
    }

    // The same when the whole window is in the ring.
    static int _ringRuns(const Pane &p, int32_t s, Run *runs)
    {
        const int32_t a = LV_MIN(p.visRows, p.ringRows - s % p.ringRows);
        runs[0] = { s, a, false };
        if (a == p.visRows) return 1;
        runs[1] = { s + a, p.visRows - a, false };
        return 2;
    }

    // Panel row r's share of the window (offset s) as pieces, in panel order.
    int _rowPieces(const Pane &p, int r, const uint16_t *fb, int32_t s, const Run *runs, int nRuns,
                   ESP32S3_4848S040::GatherPiece *out) const
    {
        if (!_along) {
            // One row of the list, from one place.
            const int ly = _rot == 180 ? _H - 1 - r : r;
            const int32_t v = s + ly - p.y0;
            int k = 0;
            while (k < nRuns - 1 && v >= runs[k].v + runs[k].n) k++;
            const uint16_t *src;
            if (runs[k].fb) {
                const int row = p.y0 + (int)(v - p.s0);
                src = fb + (size_t)(_rot == 180 ? _H - 1 - row : row) * _W + p.px0;
            } else {
                src = _ringRow(p, v);
            }
            out[0] = { src, (uint32_t)(p.x1 - p.x0) * 2 };
            return 1;
        }
        // A column of the list: every stretch, in the panel's direction.
        for (int i = 0; i < nRuns; i++) {
            const Run &q = runs[_rot == 90 ? i : nRuns - 1 - i];
            const uint16_t *src;
            if (q.fb) {
                const int a = p.y0 + (int)(q.v - p.s0);         // its first row on screen
                src = fb + (size_t)r * _W + (_rot == 90 ? a : _W - a - (int)q.n);
            } else {
                src = _ringAlong(p, r - p.py0, q.v, q.n);
            }
            out[i] = { src, (uint32_t)q.n * 2 };
        }
        return nRuns;
    }

    // Append a piece, as part of the one before if it continues it.
    static bool _put(ESP32S3_4848S040::GatherPiece *out, int &n, int max, const void *src, uint32_t bytes)
    {
        if (n && (const uint8_t *)out[n - 1].src + out[n - 1].bytes == src) { out[n - 1].bytes += bytes; return true; }
        if (n == max) return false;
        out[n++] = { src, bytes };
        return true;
    }

    // Panel rows [y, y + rows): pieces, 0 if no moving window is there, -1 if too many.
    int _pieces(int y, int rows, const uint16_t *fb, ESP32S3_4848S040::GatherPiece *out, int max, uint32_t *fromFb,
                uint32_t *fromRing)
    {
        bool mine = false;
        for (int i = 0; i < _nPanes; i++) mine |= _panes[i].live && y < _panes[i].py1 && y + rows > _panes[i].py0;
        if (!mine) return 0;
        int n = 0;
        for (int r = y; r < y + rows; r++) {
            const uint16_t *row = fb + (size_t)r * _W;
            int x = 0;
            for (int i = 0; i < _nPanes; i++) {
                const Pane &p = _panes[_order[i]];
                if (!p.live || r < p.py0 || r >= p.py1 || p.px0 < x) continue;
                if (p.px0 > x && !_put(out, n, max, row + x, (uint32_t)(p.px0 - x) * 2)) return -1;
                ESP32S3_4848S040::GatherPiece q[MAX_RUNS];
                const int k = _rowPieces(p, r, fb, p.shown, p.runs, p.nRuns, q);
                for (int j = 0; j < k; j++) {
                    if (!_put(out, n, max, q[j].src, q[j].bytes)) return -1;
                    const bool ring = q[j].src >= p.ring && (const uint8_t *)q[j].src < (const uint8_t *)p.ring + p.ringBytes;
                    *(ring ? fromRing : fromFb) += q[j].bytes;
                }
                x = p.px1;
            }
            if (x < _W && !_put(out, n, max, row + x, (uint32_t)(_W - x) * 2)) return -1;
        }
        return n;
    }

    static int _gatherCb(ESP32S3_4848S040::GatherChunk &c, void *ctx)
    {
        auto *s = (S040ScrollOverlay *)ctx;
        if (s->_latched != (int64_t)c.frame) {
            s->_latched = c.frame;
            s->_step(c.frame);
        }
        int n = s->_pieces(c.y, c.rows, c.fb, c.pieces, c.maxPieces, &s->_st.fbBytes, &s->_st.ringBytes);
        if (n <= 0) return n;
        bool thumb = false;
        for (int i = 0; i < s->_nPanes; i++) {
            const auto &t = s->_panes[i].sb[c.frame & 1];
            thumb |= t.y2 >= c.y && t.y1 < c.y + c.rows;
        }
        if (thumb && !s->verifyEvery) {
            const int k = s->_bakeThumbs(c, n);
            if (k) return k;
        }
        c.draw = thumb || s->verifyEvery > 0;
        return n;
    }

    // Put the scrollbars into the chunk before it is sent for: their pixels
    // are read here, blended into a patch of internal RAM, and the patch takes
    // their place in the piece list.  Drawing them into the bounce buffer once
    // the DMA has landed could be too late, with the panel already in the
    // chunk (seen at 90 degrees: a flickering scrollbar).  Returns the new
    // number of pieces, or 0 if they don't fit (then they are drawn after).
    int _bakeThumbs(ESP32S3_4848S040::GatherChunk &c, int n)
    {
        static ESP32S3_4848S040::GatherPiece out[200];
        uint16_t *patch = _patch + (size_t)(_patchN & 3) * PATCH_PX;     // 4: as many as chunks can be queued
        int used = 0, k = 0, i = 0;
        uint32_t at = 0, done = 0;               // pixels of the chunk emitted; bytes of piece i used up
        // Move on to pixel `to` of the chunk: as pieces, or copied to dst.
        auto advance = [&](uint32_t to, uint16_t *dst) {
            while (at < to) {
                if (i >= n) return false;
                const uint8_t *src = (const uint8_t *)c.pieces[i].src + done;
                const uint32_t b = LV_MIN(c.pieces[i].bytes - done, (to - at) * 2);
                if (dst) { memcpy(dst, src, b); dst += b / 2; }
                else if (!_put(out, k, 200, src, b)) return false;
                at += b / 2;
                done += b;
                if (done == c.pieces[i].bytes) { i++; done = 0; }
            }
            return true;
        };
        for (int y = c.y; y < c.y + c.rows; y++)
            for (int o = 0; o < _nPanes; o++) {
                const Pane &p = _panes[_order[o]];
                const auto &t = p.sb[c.frame & 1];
                if (!p.live || !p.sbOn || y < t.y1 || y > t.y2 || y < p.py0 || y >= p.py1) continue;
                const int xa = LV_MAX((int)t.x1, (int)p.px0), xb = LV_MIN((int)t.x2, p.px1 - 1), w = xb - xa + 1;
                const uint32_t from = (uint32_t)(y - c.y) * _W + xa;
                if (w <= 0 || from < at) continue;
                if (used + w > PATCH_PX || !advance(from, nullptr) || !advance(from + w, patch + used)) return 0;
                _blendThumbRow(p, t.x1, t.y1, t.x2, t.y2, patch + used, y, xa, xb);
                if (!_put(out, k, 200, patch + used, (uint32_t)w * 2)) return 0;
                used += w;
            }
        if (!advance((uint32_t)c.rows * _W, nullptr) || k > c.maxPieces) return 0;
        memcpy(c.pieces, out, k * sizeof out[0]);
        _patchN++;
        return k;
    }

    static void _drawCb(uint16_t *dst, int y, int rows, uint32_t frame, void *ctx)
    {
        auto *s = (S040ScrollOverlay *)ctx;
        if (s->verifyEvery > 0 && s->_latched == (int64_t)frame && ++s->_verifyN % s->verifyEvery == 0)
            s->_verify(dst, y, rows);
        for (int i = 0; i < s->_nPanes; i++) s->_drawThumb(s->_panes[i], dst, y, rows, frame & 1);
    }

    // Testing: what the GDMA collected against the same pieces read by the CPU.
    void _verify(const uint16_t *dst, int y, int rows)
    {
        static ESP32S3_4848S040::GatherPiece q[200];
        uint32_t a = 0, b = 0;
        const uint16_t *fb = display.framebufferByIndex(display.activeFramebuffer());
        const int n = _pieces(y, rows, fb, q, 200, &a, &b);
        bool bad = false;
        const uint8_t *d = (const uint8_t *)dst;
        for (int i = 0; i < n; i++) { bad |= memcmp(d, q[i].src, q[i].bytes) != 0; d += q[i].bytes; }
        _st.verified++;
        _st.verifyBad += bad;
    }

    // LVGL's vertical scrollbar (lv_obj_get_scrollbar_area) at offset s, on the panel.
    void _thumb(Pane &p, int32_t s, int parity)
    {
        const int32_t objH = p.coords.y2 - p.coords.y1 + 1;
        const int32_t track = objH - p.sbPadT - p.sbPadB;
        int32_t h = (int32_t)((int64_t)track * objH / (objH + p.maxScroll));
        h = LV_MIN(LV_MAX(p.sbLen > 0 ? (int32_t)p.sbLen : h, (int32_t)LV_DPX(10)), objH);
        const int32_t rem = track - h;
        const int32_t y = rem - (int32_t)((int64_t)rem * (p.maxScroll - s) / p.maxScroll);
        const int32_t y1 = LV_MAX(p.coords.y1 + y + p.sbPadT, p.coords.y1 + p.sbPadT);
        const int32_t y2 = LV_MIN(y1 + h - 1, p.coords.y2 - p.sbPadB);
        const int32_t x2 = p.coords.x2 - p.sbPadR, x1 = x2 - p.sbW + 1;
        if (y2 < y1) return;
        const CGRect r = _toPanel(x1, y1, x2, y2);
        p.sb[parity].x1 = r.x1;
        p.sb[parity].y1 = r.y1;
        p.sb[parity].x2 = r.x2;
        p.sb[parity].y2 = r.y2;
    }

    void _drawThumb(const Pane &p, uint16_t *dst, int y0, int rows, int parity)
    {
        const auto &t = p.sb[parity];
        if (!p.sbOn || t.y2 < t.y1) return;
        const int xa = LV_MAX((int)t.x1, (int)p.px0), xb = LV_MIN((int)t.x2, p.px1 - 1);
        for (int y = LV_MAX(LV_MAX(y0, (int)t.y1), (int)p.py0); y <= t.y2 && y < y0 + rows && y < p.py1; y++)
            _blendThumbRow(p, t.x1, t.y1, t.x2, t.y2, dst + (size_t)(y - y0) * _W + xa, y, xa, xb);
    }

    // The thumb (x1, y1)..(x2, y2) over pixels xa..xb of row y, at px.
    static void _blendThumbRow(const Pane &p, int x1, int y1, int x2, int y2, uint16_t *px, int y, int xa, int xb)
    {
        const int r = p.sbR, dy = LV_MIN(y - y1, y2 - y);
        const uint32_t cr = (p.sbColor >> 11) & 31, cg = (p.sbColor >> 5) & 63, cb = p.sbColor & 31;
        for (int x = xa; x <= xb; x++, px++) {
            const int dx = LV_MIN(x - x1, x2 - x);
            const uint32_t al = (dy < r && dx < r ? p.cap[dy][dx] : 255) * p.sbOpa / 255;
            if (!al) continue;
            const uint16_t d = *px;
            const uint32_t ia = 255 - al;
            *px = (uint16_t)((((((d >> 11) & 31) * ia + cr * al) / 255) << 11) |
                             ((((d >> 5) & 63) * ia + cg * al) / 255 << 5) | (((d & 31) * ia + cb * al) / 255));
        }
    }
};

static S040ScrollOverlay scrollOverlay;
