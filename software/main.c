#include "imu.h"
#include "uart.h"
#include "boot/layout.h"

int main(void)
{
    uint32_t start, maintenance, watchdog_ms = 0;
    SCB->VTOR = OTA_APP;
    __DSB();
    __ISB();
    __enable_irq();
    if (!platform_init()) boot_error=1;
    IMU_Init(); UART_Init();
    for (;;) {
        start=cycles();
        maintenance=IMU_GetState()->maintenance;
        if (!boot_error) IMU_Process();
        UART_Process();
        if (!maintenance && !IMU_GetState()->maintenance)
            profile_add(PROF_PROCESS,cycles()-start);
        if (heartbeat_ms - watchdog_ms >= 100) {
            watchdog_ms = heartbeat_ms;
            wdt_counter_reload();
        }
        platform_idle();
    }
}
