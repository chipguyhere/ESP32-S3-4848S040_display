// host_preview.cpp - Build the scene renderer on a computer and write frames
// as PPM images, to check the look without flashing.
//
//   c++ -O2 -std=c++17 -I.. host_preview.cpp ../scene.cpp -o preview
//   ./preview <outdir> <seconds> [<seconds> ...]
//
// Steps at 30 fps from the start and writes <outdir>/frame_<ms>.ppm at each
// time given, assembled from the strips exactly as the panel would get them.

#include "scene.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vector>
#include <algorithm>

int main(int argc, char **argv) {
    if (argc < 3) { fprintf(stderr, "usage: %s outdir seconds...\n", argv[0]); return 1; }
    std::vector<double> at;
    for (int i = 2; i < argc; i++) at.push_back(atof(argv[i]));
    std::sort(at.begin(), at.end());
    if (!scene_init()) return 1;
    std::vector<uint32_t> store(SCENE_W * SCENE_H / 2);
    uint16_t *fb = (uint16_t *)store.data();
    const float dt = 1.0f / 30;
    double t = 0;
    for (size_t next = 0; next < at.size();) {
        scene_step(dt);
        t += dt;
        for (int s = 0; s < SCENE_STRIPS; s++) {
            uint16_t *dst = fb + s * SCENE_STRIP * SCENE_W;
            StripSource src;
            scene_strip_source(s, src);
            for (int r = 0; src.base && r < SCENE_STRIP; r++)
                memcpy(dst + r * SCENE_W, (const uint8_t *)src.base + r * src.baseStride, SCENE_W * 2);
            scene_render_strip(s, dst, (const uint8_t *)src.aux, s & 1);
        }
        if (t + 1e-6 < at[next]) continue;
        char path[512];
        snprintf(path, sizeof path, "%s/frame_%05d.ppm", argv[1], (int)(at[next] * 1000 + 0.5));
        FILE *f = fopen(path, "wb");
        if (!f) { perror(path); return 1; }
        fprintf(f, "P6\n%d %d\n255\n", SCENE_W, SCENE_H);
        for (int i = 0; i < SCENE_W * SCENE_H; i++) {
            const uint16_t v = fb[i];
            const unsigned char px[3] = { (unsigned char)((v >> 8) & 0xF8), (unsigned char)((v >> 3) & 0xFC),
                                          (unsigned char)((v << 3) & 0xF8) };
            fwrite(px, 1, 3, f);
        }
        fclose(f);
        printf("%s  phase %s  brightness %.2f\n", path, scene_phase_name(), scene_brightness());
        next++;
    }
    return 0;
}
