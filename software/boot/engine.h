#ifndef IMU_OTA_ENGINE_H
#define IMU_OTA_ENGINE_H
#include "layout.h"
#ifdef __cplusplus
extern "C" {
#endif
/* FLASH accessors operate exclusively on the fixed OTA partitions. */
const uint8_t *ota_read(uint32_t address);
int ota_erase(uint32_t address);
int ota_write(uint32_t address, const void *data, unsigned size);
uint32_t ota_crc32(const void *bytes, unsigned size);
void ota_reset(void);
int ota_recover(void);
int ota_can_boot(void);
int ota_pending(void);
/* Reply: op, result, target, staged size/crc, next offset, active size/crc. */
void ota_command(const uint8_t *payload, unsigned size, uint8_t reply[26]);
#ifdef __cplusplus
}
#endif
#endif
