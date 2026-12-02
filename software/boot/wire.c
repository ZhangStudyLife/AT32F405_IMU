#include "wire.h"
#include <string.h>
static uint16_t crc16(const uint8_t *p, unsigned n) {
    uint16_t crc = 0xffff;
    while (n--) {
        crc ^= (uint16_t)*p++ << 8;
        for (unsigned i = 0; i < 8; i++)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
    }
    return crc;
}

int boot_byte(BootParser *parser, uint8_t byte, uint8_t out[36]) {
    unsigned used = parser->used;
    uint8_t *in = parser->data;
    if (!used && byte != 0xa5)
        return 0;
    if ((used == 1 && byte != 0x5a) || (used == 2 && byte != 0x20)) {
        parser->used = byte == 0xa5;
        in[0] = 0xa5;
        return 0;
    }
    in[used++] = byte;
    parser->used = used;
    if (used == 4 && (!byte || byte > OTA_CHUNK + 5)) {
        parser->used = 0;
        return 0;
    }
    if (used < 4 || used != in[3] + 10u)
        return 0;
    parser->used = 0;
    uint16_t got;
    memcpy(&got, in + used - 2, 2);
    if (crc16(in + 2, in[3] + 6) != got)
        return 0;
    memcpy(out, in, 8);
    out[2] = 0x21;
    out[3] = 26;
    ota_command(in + 8, in[3], out + 8);
    uint16_t crc = crc16(out + 2, 32);
    memcpy(out + 34, &crc, 2);
    return 1;
}
