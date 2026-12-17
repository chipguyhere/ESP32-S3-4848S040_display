# Make a bench copy of LvglBouncingBalls: rotation from NVS ("rot N" saves it
# and restarts), STAT lines every 2 s, commands n/still/go/check.
import sys
p=sys.argv[1]; c=open(p).read()
def rep(a,b):
    global c
    assert c.count(a)==1, a
    c=c.replace(a,b)
rep('#include "ui.h"\n', '#include "ui.h"\n#include <Preferences.h>\nstatic int g_rot = 0;\n')
rep('    lv_setup.begin();', '''    { Preferences p; p.begin("bench", true); g_rot = p.getUShort("rot", 0); p.end(); }
    lv_setup.begin(g_rot);''')
rep('    show_perf_label();\n}','    show_perf_label();\n    test_setup();\n}')
hooks=r'''extern void set_ball_count(int);
extern void set_speed_zero(bool);
static lv_obj_t *g_marker;
static int g_invalidate = 0;
static void test_setup() {
    g_marker = lv_obj_create(lv_screen_active());
    lv_obj_remove_style_all(g_marker);
    lv_obj_set_style_bg_opa(g_marker, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(g_marker, lv_color_hex(0xFF0000), 0);
    lv_obj_set_size(g_marker, 20, 10);
    lv_obj_set_pos(g_marker, 100, 50);
    Serial0.printf("TEST rot=%d core=%d\n", g_rot, xPortGetCoreID());
}
static void test_check() {
    const int W = display.width(), H = display.height();
    int lx = 110, ly = 55, px, py;
    switch (g_rot) {
        case 90:  px = ly; py = H - 1 - lx; break;
        case 180: px = W - 1 - lx; py = H - 1 - ly; break;
        case 270: px = W - 1 - ly; py = lx; break;
        default:  px = lx; py = ly; break;
    }
    uint16_t *fb = display.framebufferByIndex(display.activeFramebuffer());
    uint16_t at = fb[py * W + px];
    int eq12 = memcmp(display.getFramebuffer(), display.getFramebuffer2(), W * H * 2) == 0;
    int eq13 = display.getFramebuffer3() ? memcmp(display.getFramebuffer(), display.getFramebuffer3(), W * H * 2) == 0 : -1;
    Serial0.printf("CHECK marker@(%d,%d)=%04x %s | fb1==fb2 %d fb1==fb3 %d\n", px, py, at,
                   at == 0xF800 ? "OK" : "WRONG", eq12, eq13);
}
void loop() {
    static uint32_t last = 0, lastLate = 0, lastFrames = 0, lastR = 0;
    if (millis() - last >= 2000) {
        uint32_t fr = display.frameCount();
        Serial0.printf("STAT late %u panel %u renders %u cpu %u%% | %u%% heap %u\n", g_bbDmaLate - lastLate, fr - lastFrames,
                       g_renders - lastR, 100 - cg4848_idle_percent_core0(), 100 - cg4848_idle_percent_core1(),
                       (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
        lastLate = g_bbDmaLate; lastFrames = fr; lastR = g_renders; last = millis();
    }
    if (Serial0.available()) {
        String l = Serial0.readStringUntil('\n'); l.trim();
        if (l.startsWith("n ")) set_ball_count(l.substring(2).toInt());
        if (l.startsWith("rot ")) { Preferences p; p.begin("bench", false); p.putUShort("rot", l.substring(4).toInt()); p.end(); delay(50); esp_restart(); }
        if (l == "still") { set_speed_zero(true); g_invalidate = 8; }
        if (l == "check") test_check();
        if (l == "go") set_speed_zero(false);
    }
    if (g_invalidate > 0) { lv_obj_invalidate(g_marker); g_invalidate--; }'''
rep('void loop() {', hooks)
open(p,'w').write(c)
u=sys.argv[2]; c=open(u).read()
c+='''
/* bench hooks */
void set_ball_count(int v) {
    if (v < 1) v = 1;
    if (v > MAX_BALLS) v = MAX_BALLS;
    g_ball_count = v;
    lv_label_set_text_fmt(g_count_label, "Balls: %d", v);
    for (int i = 0; i < MAX_BALLS; i++) {
        if (i < v) lv_obj_remove_flag(g_balls[i].obj, LV_OBJ_FLAG_HIDDEN);
        else       lv_obj_add_flag(g_balls[i].obj, LV_OBJ_FLAG_HIDDEN);
    }
}
void set_speed_zero(bool z) { g_speed = z ? 0.0f : 1.0f; }
'''
open(u,'w').write(c)
