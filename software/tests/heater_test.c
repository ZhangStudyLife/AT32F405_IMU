#include "../heater.h"
#include <assert.h>
#include <math.h>

/* Host regression: the production controller drives a simulated PWM pin. */
static float pin;
void heater_pwm_set(float percent) {
    assert(percent >= 0 && percent <= 100);
    pin = percent;
}

static void sample(float c, uint32_t now) { heater_sample((int16_t)lroundf((c - 25) * 256), now); }

static void start(float c, int offset, uint32_t now) {
    assert(heater_command(0, 0, 0, now) == 0);
    assert(heater_command(2, 0, 0, now) == 0);
    sample(c, now);
    assert(heater_command(1, 55, offset, now) == 0);
}

static void fault(unsigned reason) { assert(heater.state == reason && pin == 0 && heater.duty == 0); }

int main(void) {
    uint32_t t;
    assert(heater_command(1, 55, 0, 0) != 0);
    start(25, 0, UINT32_MAX - 119);
    sample(25, UINT32_MAX - 19);
    assert(pin == 100);
    heater_check_age(229);
    assert(heater.state == HEAT_RUNNING);
    heater_check_age(230);
    fault(HEAT_SENSOR);
    sample(25, 250);
    assert(heater_command(1, 55, 0, 250) != 0);
    start(40, 100, 1000);
    sample(55, 1100);
    fault(HEAT_OVERTEMP);
    start(40, -100, 2000);
    sample(65, 2100);
    fault(HEAT_OVERTEMP);

    /* Slow warmup and continuous full output are allowed until the deadline. */
    start(25, 0, 0);
    for (t = 100; t < 300000; t += 100)
        sample(25, t);
    assert(heater.state == HEAT_RUNNING && pin == 100);
    sample(25, 300000);
    fault(HEAT_TIMEOUT);

    float c = 25;
    start(c, 0, 0);
    for (t = 100; t <= 600000; t += 100) {
        c += (25 + 45 * pin / 100 - c) * (0.1f / 65);
        sample(c, t);
    }
    assert(heater.state == HEAT_RUNNING && fabsf(c - 55) < 0.1f);
    assert(pin > 60 && pin < 75);
    assert(heater_command(0, 0, 0, t) == 0 && pin == 0);
    assert(heater_command(1, 56, 0, t) != 0);
    return 0;
}
