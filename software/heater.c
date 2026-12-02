#include "heater.h"
#include "uart.h"

HeaterStatus heater = {.target_c = 55};
static uint32_t sample_ms, control_ms, below_ms;
static float integral, previous_c, slope;

static float limit_duty(float value) {
    if (value < 0)
        return 0;
    if (value > 100)
        return 100;
    return value;
}

static void stop(unsigned state) {
    heater.duty = 0;
    heater_pwm_set(0);
    heater.state = (uint8_t)state;
}

void heater_sensor_stopped(void) {
    heater.fresh = 0;
    if (heater.state == HEAT_RUNNING)
        stop(HEAT_SENSOR);
}

void heater_check_age(uint32_t now) {
    if (heater.fresh && now - sample_ms >= 250)
        heater_sensor_stopped();
}

int heater_command(unsigned action, unsigned target, int offset, uint32_t now) {
    if (action == 0) {
        if (heater.state == HEAT_RUNNING)
            stop(HEAT_OFF);
        return 0;
    }
    if (action == 2) {
        if (heater.state > HEAT_RUNNING)
            stop(HEAT_OFF);
        return 0;
    }
    if (action != 1 || target < 35 || target > 55 || offset < -150 || offset > 150)
        return UART_BAD_ARGUMENT;
    heater_check_age(now);
    if (!heater.fresh || heater.state != HEAT_OFF)
        return UART_NOT_READY;
    float temperature = heater.raw_c + 0.1f * offset;
    if (heater.raw_c >= 65 || temperature >= 65) {
        stop(HEAT_OVERTEMP);
        return UART_NOT_READY;
    }
    if (temperature < -40)
        return UART_NOT_READY;
    heater.offset_tenths = (int16_t)offset;
    heater.target_c = (uint8_t)target;
    heater.state = HEAT_RUNNING;
    previous_c = temperature;
    integral = slope = 0;
    control_ms = below_ms = now;
    return 0;
}

void heater_sample(int16_t raw, uint32_t now) {
    heater_check_age(now);
    heater.raw_c = 25.0f + raw / 256.0f;
    float temperature = heater.raw_c + 0.1f * heater.offset_tenths;
    if (heater.raw_c < -40) {
        heater_sensor_stopped();
        return;
    }
    sample_ms = now;
    heater.fresh = 1;
    if (heater.state != HEAT_RUNNING)
        return;
    if (temperature < -40) {
        stop(HEAT_SENSOR);
        return;
    }
    if (heater.raw_c >= 65 || temperature >= 65) {
        stop(HEAT_OVERTEMP);
        return;
    }

    uint32_t elapsed = now - control_ms;
    if (elapsed < 100)
        return;
    control_ms = now;
    float dt = elapsed * 0.001f;
    float error = heater.target_c - temperature;
    if (error <= 1)
        below_ms = now;
    if (now - below_ms >= 300000) {
        stop(HEAT_TIMEOUT);
        return;
    }

    /* Derivative on measurement, filtered with a 1 s time constant. */
    slope += dt / (1.0f + dt) * ((temperature - previous_c) / dt - slope);
    previous_c = temperature;
    float pd = 12.0f * error - 3.0f * slope;
    float output = pd + integral;
    if ((error > 0 && output < 100) || (error < 0 && output > 0))
        integral = limit_duty(integral + 0.45f * error * dt);
    heater.duty = limit_duty(pd + integral);
    heater_pwm_set(heater.duty);
}
