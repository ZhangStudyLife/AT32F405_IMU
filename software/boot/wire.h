#ifndef IMU_BOOT_WIRE_H
#define IMU_BOOT_WIRE_H
#include "engine.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
    unsigned used;
    uint8_t data[OTA_CHUNK + 15];
} BootParser;
/* On a complete valid request, execute it and emit its 36-byte response. */
int boot_byte(BootParser *parser, uint8_t byte, uint8_t out[36]);
#ifdef __cplusplus
}
#endif
#endif
