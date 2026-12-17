/*
 * raster.cpp - See raster.h.
 *
 * Copyright (c) 2026 chipguyhere
 * MIT License
 */

#include "raster.h"
#include "scene.h"
#include <esp_heap_caps.h>
#include <esp_private/gdma.h>
#include <hal/dma_types.h>

#define STRIP_BUFS   6           // per worker: one being drawn, one being fetched, one being copied out
#define STRIP_BYTES  (SCENE_W * SCENE_STRIP * 2)
#define MAX_PERIODS  4
static_assert(STRIP_BYTES % 64 == 0, "DMA into PSRAM works in 64-byte bursts");

static ESP32S3_4848S040 *s_display;
static void (*s_onFrame)(void);
static uint16_t *s_buf[STRIP_BUFS];
static QueueHandle_t s_freeQ;                  // strip buffers ready to draw in
static SemaphoreHandle_t s_go, s_stepped, s_drawGo, s_drawn;
static uint16_t *s_fb;                         // the framebuffer being drawn
static volatile int s_nextStrip;

static int s_periods = SCENE_MIN_PERIODS;                      // refreshes a frame
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_frames, s_late, s_drawSum, s_drawMax;

static uint8_t *s_aux[SCENE_WORKERS][2];       // the pictures of the strip being drawn, and of the next
static SemaphoreHandle_t s_fetched[SCENE_WORKERS];

/* ------------------------------------------------------------ DMA copies */

// Memory-to-memory copies on a GDMA channel pair of our own, queued in a ring;
// each one's completion interrupt starts the next.  (ESP-IDF's
// esp_async_memcpy() does this too, but looks after the CPU's cache on every
// call: 6 ms a frame on each core, measured.  Nothing here needs it: the CPU
// wrote the pictures back once, and never touches the framebuffers.)
// What is written to has an address and length in multiples of 64; what is read
// from may start at any pixel (only the receiving side of this DMA is particular).
#define DMA_PIECE 4032                         // the most a descriptor holds, in whole bursts
#define DMA_DESCS (SCENE_STRIP > 5 ? SCENE_STRIP : 5)   // up to 20 KB a copy, or a strip row by row
#define DMA_SLOTS 16                           // more than can ever be waiting (power of two)
static_assert(STRIP_BYTES <= DMA_PIECE * DMA_DESCS && SCENE_AUX_MAX <= DMA_PIECE * DMA_DESCS, "copy too long");
typedef bool (*DoneFn)(void *arg);             // from the interrupt; true: a task to switch to
struct DmaCopy {
    dma_descriptor_t tx[DMA_DESCS], rx[DMA_DESCS];
    DoneFn done;
    void *arg;
};
static DmaCopy *s_copy;
static gdma_channel_handle_t s_tx, s_rx;
static portMUX_TYPE s_dmaMux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t s_head, s_tail;       // waiting or running: [tail, head)

static inline void IRAM_ATTR dma_run(DmaCopy *c) {
    gdma_start(s_rx, (intptr_t)c->rx);
    gdma_start(s_tx, (intptr_t)c->tx);
}

static bool IRAM_ATTR dma_eof(gdma_channel_handle_t, gdma_event_data_t *, void *) {
    portENTER_CRITICAL_ISR(&s_dmaMux);
    DmaCopy *c = &s_copy[s_tail % DMA_SLOTS];
    const DoneFn done = c->done;
    void *arg = c->arg;
    s_tail = s_tail + 1;
    if (s_tail != s_head) dma_run(&s_copy[s_tail % DMA_SLOTS]);
    portEXIT_CRITICAL_ISR(&s_dmaMux);
    return done(arg);
}

static bool dma_init() {
    s_copy = (DmaCopy *)heap_caps_calloc(DMA_SLOTS, sizeof(DmaCopy), MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    if (!s_copy) return false;
    gdma_channel_alloc_config_t txc = {};
    txc.direction = GDMA_CHANNEL_DIRECTION_TX;
    txc.flags.reserve_sibling = 1;
    if (gdma_new_ahb_channel(&txc, &s_tx) != ESP_OK) return false;
    gdma_channel_alloc_config_t rxc = {};
    rxc.direction = GDMA_CHANNEL_DIRECTION_RX;
    rxc.sibling_chan = s_tx;
    if (gdma_new_ahb_channel(&rxc, &s_rx) != ESP_OK) return false;
    gdma_trigger_t trig = GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_M2M, 0);
    uint32_t mask = 0;
    if (gdma_get_free_m2m_trig_id_mask(s_tx, &mask) == ESP_OK && mask) trig.instance_id = __builtin_ctz(mask);
    gdma_strategy_config_t st = {};
    gdma_transfer_config_t tc = {};
    tc.max_data_burst_size = 64;
    tc.access_ext_mem = true;
    gdma_rx_event_callbacks_t cbs = {};
    cbs.on_recv_eof = dma_eof;
    return gdma_connect(s_rx, trig) == ESP_OK && gdma_connect(s_tx, trig) == ESP_OK &&
           gdma_apply_strategy(s_tx, &st) == ESP_OK && gdma_apply_strategy(s_rx, &st) == ESP_OK &&
           gdma_config_transfer(s_tx, &tc) == ESP_OK && gdma_config_transfer(s_rx, &tc) == ESP_OK &&
           gdma_register_rx_event_callbacks(s_rx, &cbs, nullptr) == ESP_OK;
}

// Queue a copy of `rows` pieces of n bytes, `stride` bytes apart, into one
// stretch of memory; done(arg) when it has landed.  From any task.
static void dma(void *dst, const void *src, size_t n, DoneFn done, void *arg, int rows = 1, uint32_t stride = 0) {
    if (stride == n) { n *= rows; rows = 1; }
    portENTER_CRITICAL(&s_dmaMux);
    DmaCopy *c = &s_copy[s_head % DMA_SLOTS];
    dma_descriptor_t *t = c->tx, *r = c->rx;
    for (int i = 0; i < rows; i++)
        for (size_t at = 0; at < n; at += DMA_PIECE, t++) {
            const size_t len = n - at < DMA_PIECE ? n - at : DMA_PIECE;
            const bool last = i == rows - 1 && at + len >= n;
            t->dw0.size = t->dw0.length = len;
            t->dw0.suc_eof = last;
            t->dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
            t->buffer = (uint8_t *)src + i * stride + at;
            t->next = last ? nullptr : t + 1;
        }
    const size_t total = n * rows;
    for (size_t at = 0; at < total; at += DMA_PIECE, r++) {
        r->dw0.size = total - at < DMA_PIECE ? total - at : DMA_PIECE;
        r->dw0.length = 0;
        r->dw0.suc_eof = 0;
        r->dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
        r->buffer = (uint8_t *)dst + at;
        r->next = at + DMA_PIECE >= total ? nullptr : r + 1;
    }
    c->done = done;
    c->arg = arg;
    const bool idle = s_head == s_tail;
    s_head = s_head + 1;
    if (idle) dma_run(c);
    portEXIT_CRITICAL(&s_dmaMux);
}

/* ------------------------------------------------------------ drawing */

static bool IRAM_ATTR copied(void *arg) {      // a strip is in the framebuffer: its buffer is free
    const uint8_t b = (uint8_t)(uintptr_t)arg;
    BaseType_t hpw = pdFALSE;
    xQueueSendFromISR(s_freeQ, &b, &hpw);
    return hpw == pdTRUE;
}

static bool IRAM_ATTR fetched(void *arg) {     // something a strip needs is in
    BaseType_t hpw = pdFALSE;
    xSemaphoreGiveFromISR((SemaphoreHandle_t)arg, &hpw);
    return hpw == pdTRUE;
}

// A strip claimed by a worker, and the copies on their way to it.
struct Job { int s; uint8_t buf; const uint8_t *aux; int copies; };

// Claim the next undrawn strip and start fetching what it needs.
static bool claim(Job &j, int worker, uint8_t *aux) {
    j.s = __atomic_fetch_add(&s_nextStrip, 1, __ATOMIC_SEQ_CST);
    if (j.s >= SCENE_STRIPS) return false;
    xQueueReceive(s_freeQ, &j.buf, portMAX_DELAY);
    StripSource src;
    scene_strip_source(j.s, src);
    j.aux = src.aux ? aux : nullptr;           // (not what an earlier strip left there)
    j.copies = 0;
    if (src.base) { dma(s_buf[j.buf], src.base, SCENE_W * 2, fetched, s_fetched[worker], SCENE_STRIP, src.baseStride); j.copies++; }
    if (src.aux) { dma(aux, src.aux, src.auxBytes, fetched, s_fetched[worker]); j.copies++; }
    return true;
}

static void draw_strips(int worker) {
    Job now, next;
    int a = 0;
    bool have = claim(now, worker, s_aux[worker][a]);
    while (have) {
        // This strip's copies are in before the next one's start, so the
        // semaphore counts only this strip's.
        for (; now.copies; now.copies--) xSemaphoreTake(s_fetched[worker], portMAX_DELAY);
        a ^= 1;
        have = claim(next, worker, s_aux[worker][a]);
        scene_render_strip(now.s, s_buf[now.buf], now.aux, worker);
        s_display->paceWrites();               // the panel's own reads come first
        dma(s_fb + now.s * SCENE_STRIP * SCENE_W, s_buf[now.buf], STRIP_BYTES, copied, (void *)(uintptr_t)now.buf);
        now = next;
    }
}

static void helper_task(void *) {
    for (;;) {
        xSemaphoreTake(s_go, portMAX_DELAY);
        scene_step_helper();
        xSemaphoreGive(s_stepped);
        xSemaphoreTake(s_drawGo, portMAX_DELAY);
        draw_strips(1);
        xSemaphoreGive(s_drawn);
    }
}

// Refreshes a frame: one more when frames keep coming late, one fewer when
// even the slowest of the last few seconds would have fitted.
static void adapt(uint32_t drawUs, bool late, uint32_t periodUs) {
    static int lates = 0, n = 0;
    static uint32_t worst = 0;
    if (late) lates++;
    if (drawUs > worst) worst = drawUs;
    n++;
    if (lates >= 4 && s_periods < MAX_PERIODS) {
        s_periods++;
    } else if (n < 90) {
        return;
    } else if (s_periods > SCENE_MIN_PERIODS && worst < (uint32_t)((s_periods - 1) * periodUs * 0.92f)) {
        s_periods--;
    }
    lates = n = 0;
    worst = 0;
}

static void render_task(void *) {
    ESP32S3_4848S040 &d = *s_display;
    uint32_t shown = d.frameCount();           // when the last frame was handed over
    for (;;) {
        // A framebuffer that is neither on screen nor about to be.
        int fb = 1;
        while (fb == d.activeFramebuffer() || fb == d.pendingFramebuffer()) fb++;
        s_fb = d.framebufferByIndex(fb);

        const uint32_t periodUs = d.framePeriodUs();
        const uint32_t t0 = micros();
        scene_step_begin(s_periods * periodUs * 1e-6f);
        xSemaphoreGive(s_go);                  // the other core does its part of the step
        scene_step_main();
        if (s_onFrame) s_onFrame();
        xSemaphoreTake(s_stepped, portMAX_DELAY);
        s_nextStrip = 0;
        xSemaphoreGive(s_drawGo);
        draw_strips(0);
        xSemaphoreTake(s_drawn, portMAX_DELAY);
        // Every strip has landed when all the buffers are back.
        uint8_t b[STRIP_BUFS];
        for (int i = 0; i < STRIP_BUFS; i++) xQueueReceive(s_freeQ, &b[i], portMAX_DELAY);
        for (int i = 0; i < STRIP_BUFS; i++) xQueueSend(s_freeQ, &b[i], 0);
        const uint32_t us = micros() - t0;

        // Hand it over s_periods refreshes after the last one.
        const bool late = d.frameCount() - shown > (uint32_t)s_periods;
        while (d.frameCount() - shown < (uint32_t)s_periods || d.activeFramebuffer() != d.pendingFramebuffer())
            vTaskDelay(1);
        shown = d.frameCount();
        d.setActiveFramebuffer(fb);

        portENTER_CRITICAL(&s_mux);
        s_frames++;
        if (late) s_late++;
        s_drawSum += us;
        if (us > s_drawMax) s_drawMax = us;
        portEXIT_CRITICAL(&s_mux);
        adapt(us, late, periodUs);
        if (late) vTaskDelay(1);               // never starve the idle tasks (the watchdog)
    }
}

bool raster_start(ESP32S3_4848S040 &display, void (*onFrame)(void)) {
    s_display = &display;
    s_onFrame = onFrame;
    if (!display.allocateSecondFramebuffer() || !display.allocateThirdFramebuffer()) return false;
    // Only DMA writes the framebuffers from here on, behind the cache, so
    // there is nothing for a switch to write back.
    display.setRangeWriteBack(true);

    s_freeQ = xQueueCreate(STRIP_BUFS, 1);
    s_go = xSemaphoreCreateBinary();
    s_stepped = xSemaphoreCreateBinary();
    s_drawGo = xSemaphoreCreateBinary();
    s_drawn = xSemaphoreCreateBinary();
    bool ok = s_freeQ && s_go && s_stepped && s_drawGo && s_drawn &&
              dma_init();
    for (uint8_t i = 0; ok && i < STRIP_BUFS; i++) {
        s_buf[i] = (uint16_t *)heap_caps_aligned_alloc(64, STRIP_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
        ok = s_buf[i] && xQueueSend(s_freeQ, &i, 0) == pdTRUE;
    }
    for (int w = 0; ok && w < SCENE_WORKERS; w++) {
        s_fetched[w] = xSemaphoreCreateCounting(2, 0);
        for (int i = 0; i < 2; i++)
            s_aux[w][i] = (uint8_t *)heap_caps_aligned_alloc(64, SCENE_AUX_MAX, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
        ok = s_fetched[w] && s_aux[w][0] && s_aux[w][1];
    }
    while (display.framePeriodUs() == 0) delay(5);
    const int core = xPortGetCoreID();
    ok = ok && xTaskCreatePinnedToCore(helper_task, "raster2", 6144, nullptr, RASTER_PRIORITY, nullptr, core) == pdPASS &&
         xTaskCreatePinnedToCore(render_task, "raster", 6144, nullptr, RASTER_PRIORITY, nullptr, core ^ 1) == pdPASS;
    if (!ok) Serial.printf("raster_start: out of internal RAM (%u bytes left, the largest piece %u)\n",
                           (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA),
                           (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA));
    return ok;
}

void raster_take_stats(RasterStats &s) {
    portENTER_CRITICAL(&s_mux);
    s.frames = s_frames;
    s.late = s_late;
    s.drawAvgUs = s_frames ? s_drawSum / s_frames : 0;
    s.drawMaxUs = s_drawMax;
    s_frames = s_late = s_drawSum = s_drawMax = 0;
    portEXIT_CRITICAL(&s_mux);
    s.periods = s_periods;
    const uint32_t p = s_display->framePeriodUs();
    s.hz = p ? 1e6f / p : 0;
}
