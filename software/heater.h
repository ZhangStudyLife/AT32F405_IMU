#ifndef HEATER_H
#define HEATER_H
#include <stdint.h>

enum { HEAT_OFF, HEAT_RUNNING, HEAT_SENSOR, HEAT_OVERTEMP, HEAT_TIMEOUT = 5 /* UART v1 state code */ };
typedef struct {
    float raw_c, duty; /* Duty in percent. */
    int16_t offset_tenths;
    uint8_t target_c, state, fresh;
} HeaterStatus;
extern HeaterStatus heater;

void heater_pwm_set(float percent);
void heater_sample(int16_t raw, uint32_t now_ms);
void heater_check_age(uint32_t now_ms);
void heater_sensor_stopped(void);
int heater_command(unsigned action, unsigned target, int offset, uint32_t now_ms);
#endif
