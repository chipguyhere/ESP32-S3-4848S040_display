// Host unit test for the pure dirty-rectangle math used by the 90/270 LVGL
// reconciliation path.  No hardware/Arduino/LVGL dependencies.
//
// Build & run:
//   g++ -std=c++17 -I ../src rect_test.cpp -o rect_test && ./rect_test
//
// Strategy: an independent brute-force "oracle" rasterizes rectangles onto a
// small grid (counting coverage per cell), so we can verify subtract() against
// ground truth AND assert the fragments never overlap (no cell covered twice --
// otherwise the reconciliation copy would copy some pixels more than once).

#include "chipguy_ESP32S3_4848S040_dirtyrects.h"
#include <cstdio>
#include <cstdlib>
#include <vector>

static const int GW = 40, GH = 40;   // grid bounds for the oracle

static int g_failures = 0;
#define CHECK(cond, msg) do { if(!(cond)){ printf("FAIL: %s (line %d)\n", msg, __LINE__); g_failures++; } } while(0)

// Rasterize a list into per-cell coverage counts. Returns max coverage seen.
static int rasterize(const DirtyRectList& L, std::vector<int>& grid) {
    grid.assign(GW * GH, 0);
    int maxc = 0;
    for (int i = 0; i < L.count(); i++) {
        const CGRect& r = L[i];
        for (int y = r.y1; y <= r.y2; y++)
            for (int x = r.x1; x <= r.x2; x++)
                if (x >= 0 && x < GW && y >= 0 && y < GH) {
                    int c = ++grid[y * GW + x];
                    if (c > maxc) maxc = c;
                }
    }
    return maxc;
}

static bool inRect(int x, int y, const CGRect& r) {
    return x >= r.x1 && x <= r.x2 && y >= r.y1 && y <= r.y2;
}

static bool overlaps(const CGRect& a, const CGRect& b) {
    return !(a.x2 < b.x1 || b.x2 < a.x1 || a.y2 < b.y1 || b.y2 < a.y1);
}

// Stamp one rect onto the coverage grid, tracking the max coverage seen.
static void rasterInto(const CGRect& r, std::vector<int>& grid, int& maxc) {
    for (int y = r.y1; y <= r.y2; y++)
        for (int x = r.x1; x <= r.x2; x++)
            if (x >= 0 && x < GW && y >= 0 && y < GH) {
                int c = ++grid[y * GW + x];
                if (c > maxc) maxc = c;
            }
}

// Overflow sink that just records what was eager-flushed.
static void recordSink(void* ctx, const CGRect& r) {
    ((std::vector<CGRect>*)ctx)->push_back(r);
}

// Overflow sink that ALSO asserts the flushed rect overlaps no currently-live
// hole -- i.e. a region carved out earlier is never re-covered by a flush.
struct HoleAwareSink {
    std::vector<CGRect> holesSoFar;
    std::vector<CGRect> flushed;
    int violations = 0;
};
static void holeAwareSink(void* ctx, const CGRect& r) {
    HoleAwareSink* s = (HoleAwareSink*)ctx;
    for (size_t i = 0; i < s->holesSoFar.size(); i++)
        if (overlaps(r, s->holesSoFar[i])) { s->violations++; break; }
    s->flushed.push_back(r);
}

// Verify: (P minus S) over the grid equals subtract() output, and fragments
// never overlap.
static void checkSubtract(CGRect P, CGRect S, const char* name) {
    DirtyRectList L;
    L.add(P);
    L.subtract(S);

    std::vector<int> grid;
    int maxc = rasterize(L, grid);
    CHECK(maxc <= 1, name);   // fragments must not overlap

    for (int y = 0; y < GH; y++)
        for (int x = 0; x < GW; x++) {
            bool expected = inRect(x, y, P) && !inRect(x, y, S);
            bool got = grid[y * GW + x] > 0;
            CHECK(expected == got, name);
        }
}

int main() {
    CGRect P{10, 10, 29, 29};

    checkSubtract(P, {100, 100, 110, 110}, "no-overlap keeps P");
    checkSubtract(P, {15, 15, 24, 24},     "interior hole (4-way split)");
    checkSubtract(P, {10, 10, 29, 29},     "exact cover empties");
    checkSubtract(P, {0, 0, 100, 100},     "superset cover empties");
    checkSubtract(P, {0, 0, 19, 100},      "cut left half");
    checkSubtract(P, {20, 0, 100, 100},    "cut right half");
    checkSubtract(P, {0, 0, 100, 19},      "cut top half");
    checkSubtract(P, {0, 20, 100, 100},    "cut bottom half");
    checkSubtract(P, {5, 5, 15, 15},       "top-left corner overlap");
    checkSubtract(P, {25, 25, 40, 40},     "bottom-right corner overlap");
    checkSubtract(P, {15, 0, 24, 100},     "vertical stripe through middle");
    checkSubtract(P, {0, 15, 100, 24},     "horizontal stripe through middle");

    // Full-width band priority: an interior hole should yield top & bottom bands
    // that span P's full width (long contiguous runs), not full-height columns.
    {
        DirtyRectList L; L.add(P); L.subtract({15, 15, 24, 24});
        bool sawFullWidthBand = false;
        for (int i = 0; i < L.count(); i++)
            if (L[i].x1 == P.x1 && L[i].x2 == P.x2) sawFullWidthBand = true;
        CHECK(sawFullWidthBand, "interior split favors full-width bands");
    }

    // Multi-rect subtract: subtracting from several pending rects at once.
    {
        DirtyRectList L;
        L.add({0, 0, 9, 9});
        L.add({20, 20, 29, 29});
        L.subtract({5, 5, 25, 25});
        std::vector<int> grid; int maxc = rasterize(L, grid);
        CHECK(maxc <= 1, "multi-rect: no overlap");
        for (int y = 0; y < GH; y++)
            for (int x = 0; x < GW; x++) {
                bool exp = ((inRect(x,y,{0,0,9,9}) || inRect(x,y,{20,20,29,29}))
                            && !inRect(x,y,{5,5,25,25}));
                CHECK(exp == (grid[y*GW+x] > 0), "multi-rect coverage");
            }
    }

    // Overflow sink, add path: when the list runs out of slots it eager-flushes
    // the smallest rect (here, records it) instead of coalescing.  Nothing is
    // lost: remaining + flushed must equal everything added, with no overlap.
    {
        std::vector<CGRect> flushed;
        DirtyRectList L;
        L.setOverflowSink(recordSink, &flushed);
        const int N = CG_S040_MAX_DIRTY_RECTS + 80;
        for (int i = 0; i < N; i++)                 // N disjoint 1-px rects
            L.add({(int16_t)(i % GW), (int16_t)(i / GW),
                   (int16_t)(i % GW), (int16_t)(i / GW)});
        CHECK(L.count() <= CG_S040_MAX_DIRTY_RECTS, "sink keeps list within fixed slots");
        CHECK(L.evictionCount > 0, "sink fired (eager flush happened)");
        CHECK(L.overflowCount == 0, "no lossy bbox coalesce when a sink is set");
        CHECK((int)(L.count() + flushed.size()) == N, "remaining + flushed == all added");

        std::vector<int> grid(GW * GH, 0); int maxc = 0;
        for (int i = 0; i < L.count(); i++) rasterInto(L[i], grid, maxc);
        for (size_t k = 0; k < flushed.size(); k++) rasterInto(flushed[k], grid, maxc);
        CHECK(maxc <= 1, "sink add path: remaining + flushed never overlap");
    }

    // Overflow sink, subtract path -- the trail-bug regression test.  Heavy
    // fragmentation overflows the list; the OLD code coalesced to a bounding box,
    // refilling subtracted holes, so the deferred copy repainted stale pixels
    // over freshly drawn ones (uncleared ball fragments).  Now the list stays
    // bounded by eager-flushing -- and a rect is only ever flushed if, AT THAT
    // MOMENT, it overlaps no hole subtracted so far (a later draw legitimately
    // overwrites a flushed region; an earlier hole must never be re-covered).
    {
        HoleAwareSink sink;                  // counts any flush that covers a live hole
        DirtyRectList L;
        L.setOverflowSink(holeAwareSink, &sink);
        L.add({0, 0, 39, 39});
        for (int gy = 0; gy < 9; gy++)       // a dense grid of 2x2 holes
            for (int gx = 0; gx < 9; gx++) {
                CGRect h{ (int16_t)(1 + gx * 4), (int16_t)(1 + gy * 4),
                          (int16_t)(2 + gx * 4), (int16_t)(2 + gy * 4) };
                sink.holesSoFar.push_back(h); // hole is "live" before we subtract it
                L.subtract(h);
            }
        CHECK(L.count() <= CG_S040_MAX_DIRTY_RECTS, "subtract stays within fixed slots");
        CHECK(L.evictionCount > 0, "eager flush engaged under heavy fragmentation");
        CHECK(L.overflowCount == 0, "never coalesces a hole-carrying list");
        CHECK(sink.violations == 0, "no flush ever re-covered a live hole (no trails)");

        // Whatever rectangles REMAIN must still avoid every hole and not overlap.
        std::vector<int> grid(GW * GH, 0); int maxc = 0;
        for (int i = 0; i < L.count(); i++) rasterInto(L[i], grid, maxc);
        CHECK(maxc <= 1, "remaining fragments never overlap");
        for (int y = 0; y < GH; y++)
            for (int x = 0; x < GW; x++) {
                bool inHole = (((x - 1) % 4) <= 1 && x >= 1 && x <= 34 &&
                               ((y - 1) % 4) <= 1 && y >= 1 && y <= 34);
                if (inHole) CHECK(grid[y * GW + x] == 0, "remaining never covers a hole");
            }
    }

    if (g_failures == 0) { printf("ALL TESTS PASSED\n"); return 0; }
    printf("%d FAILURES\n", g_failures);
    return 1;
}
