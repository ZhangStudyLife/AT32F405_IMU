#include "at32f402_405.h"
#include "wire.h"
#include <string.h>

const uint8_t *ota_read(uint32_t addr) { return (const uint8_t *)addr; }
int ota_erase(uint32_t addr) {
    wdt_counter_reload();
    flash_unlock();
    flash_flag_clear(FLASH_PRGMERR_FLAG | FLASH_EPPERR_FLAG);
    int ok = flash_sector_erase(addr) == FLASH_OPERATE_DONE;
    flash_lock();
    return ok;
}
int ota_write(uint32_t addr, const void *data, unsigned n) {
    const uint8_t *p = data;
    flash_unlock();
    int ok = 1;
    for (unsigned i = 0; i < n && ok; i += 4) {
        uint32_t word;
        memcpy(&word, p + i, 4);
        ok = flash_word_program(addr + i, word) == FLASH_OPERATE_DONE && *(volatile uint32_t *)(addr + i) == word;
        wdt_counter_reload();
    }
    flash_lock();
    return ok;
}
static void jump(void) {
    USART2->ctrl1 = 0;
    __disable_irq();
    SCB->VTOR = OTA_APP;
    __DSB();
    __ISB();
    /* Switch stacks and branch without using any C stack frame afterwards. */
    __asm volatile("ldr r1,[%0,#4]\nldr r0,[%0]\nmsr msp,r0\nbx r1" ::"r"(OTA_APP) : "r0", "r1", "memory");
    __builtin_unreachable();
}
int main(void) {
    int requested = OTA_MAILBOX == OTA_ENTER_KEY;
    OTA_MAILBOX = 0;
    gpio_init_type gpio;
    crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_USART2_PERIPH_CLOCK, TRUE);
    gpio_default_para_init(&gpio);
    gpio.gpio_pins = GPIO_PINS_2 | GPIO_PINS_3;
    gpio.gpio_mode = GPIO_MODE_MUX;
    gpio.gpio_pull = GPIO_PULL_UP;
    gpio_init(GPIOA, &gpio);
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE2, GPIO_MUX_7);
    gpio_pin_mux_config(GPIOA, GPIO_PINS_SOURCE3, GPIO_MUX_7);
    system_core_clock_update();
    USART2->baudr = (system_core_clock + 57600) / 115200;
    USART2->ctrl1 = (1u << 13) | (1u << 3) | (1u << 2);
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    ota_reset();
    int recovered = ota_recover();
    int boot = !requested && recovered == OTA_OK && !ota_pending() && ota_can_boot();
    uint32_t started = DWT->CYCCNT, last = started;
    BootParser parser = {0};
    uint8_t out[36];
    for (;;) {
        wdt_counter_reload();
        uint32_t now = DWT->CYCCNT;
        if (boot && now - started > system_core_clock / 2)
            jump();
        if (parser.used && now - last > system_core_clock / 10)
            parser.used = 0;
        uint32_t status = USART2->sts;
        if (status & (USART_FERR_FLAG | USART_ROERR_FLAG | USART_NERR_FLAG)) {
            (void)USART2->dt;
            parser.used = 0;
            continue;
        }
        if (!(status & USART_RDBF_FLAG))
            continue;
        uint8_t byte = (uint8_t)USART2->dt;
        last = now;
        if (!boot_byte(&parser, byte, out))
            continue;
        boot = 0;
        for (unsigned i = 0; i < sizeof(out); i++) {
            while (!(USART2->sts & USART_TDBE_FLAG)) {
            }
            USART2->dt = out[i];
        }
        if (out[8] == OTA_RUN && out[9] == OTA_OK) {
            while (!(USART2->sts & USART_TDC_FLAG)) {
            }
            jump();
        }
    }
}
