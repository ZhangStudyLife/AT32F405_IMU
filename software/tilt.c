#include "tilt.h"
#include <math.h>
#include <string.h>

#define RAD 0.017453292519943295f
#define TAU_ACC 2.0f
static struct {
    float gyro_q[4], tilt_q[4], gravity[3], velocity[3], correction_time;
    float bias[3], window_g[3], window_a[3], energy_g, energy_a, window_time;
    float rest_time, rest_sum[3];
    unsigned seeded, learned, clipped;
} s;

static float dot3(const float *a, const float *b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
static void normalize(float q[4]) {
    float k = 1.0f / sqrtf(dot3(q, q) + q[3] * q[3]);
    for (unsigned i = 0; i < 4; i++)
        q[i] *= k;
}
static void product(const float a[4], const float b[4], float out[4]) {
    float r[] = {
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]};
    memcpy(out, r, sizeof(r));
}
static void rotate(const float q[4], const float v[3], float out[3]) {
    float x = 2 * (q[2] * v[2] - q[3] * v[1]), y = 2 * (q[3] * v[0] - q[1] * v[2]), z = 2 * (q[1] * v[1] - q[2] * v[0]);
    out[0] = v[0] + q[0] * x + q[2] * z - q[3] * y;
    out[1] = v[1] + q[0] * y + q[3] * x - q[1] * z;
    out[2] = v[2] + q[0] * z + q[1] * y - q[2] * x;
}
void Tilt_Euler(const float q[4], float e[3]) {
    e[0] = atan2f(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] * q[1] + q[2] * q[2])) / RAD;
    e[1] = asinf(fmaxf(-1, fminf(1, 2 * (q[0] * q[2] - q[3] * q[1])))) / RAD;
    e[2] = atan2f(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3])) / RAD;
}
static void align(const float a[3], float yaw) {
    float r = 0.5f * atan2f(a[1], a[2]), p = 0.5f * atan2f(-a[0], hypotf(a[1], a[2]));
    float cr = cosf(r), sr = sinf(r), cp = cosf(p), sp = sinf(p);
    const float level[] = {cr * cp, sr * cp, cr * sp, -sr * sp};
    const float heading[] = {cosf(yaw / 2), 0, 0, sinf(yaw / 2)};
    product(heading, level, s.gyro_q);
    memset(s.tilt_q, 0, sizeof(s.tilt_q));
    s.tilt_q[0] = 1;
    rotate(s.gyro_q, a, s.gravity);
    memset(s.velocity, 0, sizeof(s.velocity));
    s.correction_time = 0;
    s.seeded = 1;
}
void Tilt_Reset(void) { memset(&s, 0, sizeof(s)); }
void Tilt_ResetBias(void) {
    memset(s.bias, 0, sizeof(s.bias));
    memset(s.window_g, 0, sizeof(s.window_g));
    memset(s.window_a, 0, sizeof(s.window_a));
    memset(s.rest_sum, 0, sizeof(s.rest_sum));
    s.learned = 0;
    s.rest_time = s.window_time = s.energy_g = s.energy_a = 0;
}
/* A 100 ms mean separates slow rotation from vibration. Once a baseline is
   known, use a narrower residual-rate gate. No deadband is applied to motion. */
static int rest_update(const float g[3], const float a[3], float dt) {
    for (unsigned i = 0; i < 3; i++) {
        s.window_g[i] += g[i] * dt;
        s.window_a[i] += a[i] * dt;
    }
    s.energy_g += dot3(g, g) * dt;
    s.energy_a += dot3(a, a) * dt;
    s.window_time += dt;
    if (s.window_time < 0.10f)
        return 0;
    float time = s.window_time, delta[3];
    for (unsigned i = 0; i < 3; i++) {
        s.window_a[i] /= time;
        s.window_g[i] /= time;
        delta[i] = s.window_g[i] - s.bias[i];
    }
    float a2 = dot3(s.window_a, s.window_a), g2 = dot3(s.window_g, s.window_g);
    float gate = s.learned ? 0.16f : 0.44f;
    int rest = dot3(delta, delta) < gate * gate && fabsf(a2 - 1) < 0.06f && s.energy_g / time - g2 < 0.55f * 0.55f &&
               s.energy_a / time - a2 < 0.015f * 0.015f;
    if (rest) {
        s.rest_time += time;
        if (!s.learned)
            for (unsigned i = 0; i < 3; i++)
                s.rest_sum[i] += s.window_g[i] * time;
        if (s.rest_time >= 1.2f) {
            for (unsigned i = 0; i < 3; i++)
                s.bias[i] = s.learned ? s.bias[i] + (time / 30) * delta[i] : s.rest_sum[i] / s.rest_time;
            s.learned = 1;
        }
    } else {
        s.rest_time = 0;
        memset(s.rest_sum, 0, sizeof(s.rest_sum));
    }
    s.energy_a = s.energy_g = s.window_time = 0;
    memset(s.window_g, 0, sizeof(s.window_g));
    memset(s.window_a, 0, sizeof(s.window_a));
    return rest && s.rest_time >= 1.2f;
}
int Tilt_Update(const float g[3], const float a[3], float dt, int clipped, float q[4]) {
    if (!s.seeded) {
        if (dot3(a, a) < 0.25f)
            return 0;
        align(a, 0);
    }
    if (clipped)
        s.clipped = 1;
    int at_rest = rest_update(g, a, dt);
    float step[4] = {1, 0, 0, 0};
    for (unsigned i = 0; i < 3; i++)
        step[i + 1] = (g[i] - s.bias[i]) * RAD * dt * 0.5f;
    float h2 = dot3(step + 1, step + 1);
    if (h2 > 0.0001f) {
        float h = sqrtf(h2), k = sinf(h) / h;
        step[0] = cosf(h);
        for (unsigned i = 1; i < 4; i++)
            step[i] *= k;
    } else
        step[0] -= 0.5f * h2;
    product(s.gyro_q, step, s.gyro_q);
    normalize(s.gyro_q);

    /* Second-order Butterworth in the gyro-integrated inertial frame.
       State in position/derivative form avoids subtracting nearly equal poles at 1 kHz. */
    float inertial[3];
    rotate(s.gyro_q, a, inertial);
    for (unsigned i = 0; i < 3; i++) {
        s.velocity[i] += dt * (2 / (TAU_ACC * TAU_ACC) * (inertial[i] - s.gravity[i]) - 2 / TAU_ACC * s.velocity[i]);
        s.gravity[i] += dt * s.velocity[i];
    }
    s.correction_time += dt;
    if (s.correction_time >= 0.01f) {
        s.correction_time = 0;
        float v[3];
        rotate(s.tilt_q, s.gravity, v);
        float mag = sqrtf(dot3(v, v));
        if (mag > 0.1f) {
            float correction[] = {mag + v[2], v[1], -v[0], 0};
            if (correction[0] < 1e-6f * mag) {
                correction[0] = 0;
                correction[1] = 1;
                correction[2] = 0;
            }
            normalize(correction);
            product(correction, s.tilt_q, s.tilt_q);
            normalize(s.tilt_q);
        }
    }
    product(s.tilt_q, s.gyro_q, q);
    if (s.clipped && at_rest) {
        float e[3];
        Tilt_Euler(q, e);
        align(a, e[2] * RAD);
        memcpy(q, s.gyro_q, sizeof(s.gyro_q));
        s.clipped = 0;
    }
    return 1;
}
