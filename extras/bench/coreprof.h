#pragma once
// Sampling profiler: a gptimer ISR (on the core that starts it) records which
// task each core is running, 2000 times a second.
#include "driver/gptimer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
struct CpSlot { TaskHandle_t h; uint32_t n; };
static CpSlot cp_tab[2][16];
static volatile uint32_t cp_total = 0;
static bool IRAM_ATTR cp_isr(gptimer_handle_t, const gptimer_alarm_event_data_t*, void*) {
    for (int c = 0; c < 2; c++) {
        TaskHandle_t h = xTaskGetCurrentTaskHandleForCore(c);
        for (int i = 0; i < 16; i++) {
            if (cp_tab[c][i].h == h) { cp_tab[c][i].n++; break; }
            if (!cp_tab[c][i].h) { cp_tab[c][i].h = h; cp_tab[c][i].n = 1; break; }
        }
    }
    cp_total = cp_total + 1;
    return false;
}
static void cp_start() {
    gptimer_handle_t t;
    gptimer_config_t cfg = {};
    cfg.clk_src = GPTIMER_CLK_SRC_DEFAULT; cfg.direction = GPTIMER_COUNT_UP; cfg.resolution_hz = 1000000;
    gptimer_new_timer(&cfg, &t);
    gptimer_event_callbacks_t cbs = {}; cbs.on_alarm = cp_isr;
    gptimer_register_event_callbacks(t, &cbs, nullptr);
    gptimer_alarm_config_t a = {}; a.alarm_count = 500; a.reload_count = 0; a.flags.auto_reload_on_alarm = true;
    gptimer_set_alarm_action(t, &a);
    gptimer_enable(t); gptimer_start(t);
}
static void cp_report() {
    uint32_t tot = cp_total; if (!tot) return;
    for (int c = 0; c < 2; c++) {
        Serial.printf("  core%d:", c);
        for (int i = 0; i < 16 && cp_tab[c][i].h; i++) {
            uint32_t pct = cp_tab[c][i].n * 100 / tot;
            if (pct) Serial.printf(" %s %u%%", pcTaskGetName(cp_tab[c][i].h), pct);
            cp_tab[c][i].n = 0;
        }
        Serial.println();
    }
    cp_total = 0;
}
