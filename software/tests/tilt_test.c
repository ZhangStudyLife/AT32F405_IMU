#include "../tilt.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* Also accepts recorded samples: dt, gyro xyz, accel xyz, clipped (8 float32).
   Returns q(wxyz), Euler xyz for comparison to board telemetry. */
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
static float q[4], e[3];
static void step(const float g[3], const float a[3], int clipped) {
    assert(Tilt_Update(g, a, 0.001f, clipped, q));
    Tilt_Euler(q, e);
    assert(fabsf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3] - 1) < 0.0001f);
}
int main(int argc, char **argv) {
    if (argc == 2 && !strcmp(argv[1], "--replay")) {
#ifdef _WIN32
        _setmode(_fileno(stdin), _O_BINARY);
        _setmode(_fileno(stdout), _O_BINARY);
#endif
        float v[8];
        while (fread(v, sizeof(float), 8, stdin) == 8) {
            Tilt_Update(v + 1, v + 4, v[0], v[7] != 0, q);
            Tilt_Euler(q, e);
            if (fwrite(q, sizeof(float), 4, stdout) != 4 || fwrite(e, sizeof(float), 3, stdout) != 3)
                return 1;
        }
        return ferror(stdin) != 0;
    }
    float g[] = {-0.27f, -0.05f, 0.24f}, a[] = {0, 0, 1};
    Tilt_Reset();
    for (int i = 0; i < 12000; i++)
        step(g, a, 0);
    float yaw = e[2];
    g[2] += 0.5f;
    for (int i = 0; i < 20000; i++)
        step(g, a, 0);
    printf("slow turn: %.4f degrees (expected 10)\n", e[2] - yaw);
    assert(fabsf(e[2] - yaw - 10) < 0.12f);
    g[2] -= 0.5f;
    a[1] = 0.3f;
    for (int i = 0; i < 2000; i++)
        step(g, a, 0);
    a[1] = 0;
    for (int i = 0; i < 20000; i++)
        step(g, a, 0);
    assert(fabsf(e[0]) < 0.1f && fabsf(e[1]) < 0.1f);
    for (int i = 0; i < 100; i++) {
        float clip[] = {1980, 0, 0};
        step(clip, a, 1);
    }
    for (int i = 0; i < 2500; i++)
        step(g, a, 0);
    assert(fabsf(e[0]) < 0.1f && fabsf(e[1]) < 0.1f);
    Tilt_Reset();
    a[2] = -1;
    step(g, a, 0);
    assert(fabsf(fabsf(e[0]) - 180) < 0.01f);
    Tilt_Reset();
    memset(a, 0, sizeof(a));
    assert(!Tilt_Update(g, a, 0.001f, 0, q));
    puts("PASS tilt normalization, slow yaw, acceleration pulse, clipped roll recovery and inverted start");
    return 0;
}
