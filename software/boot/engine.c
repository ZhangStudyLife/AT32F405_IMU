#include "engine.h"
#include <string.h>

typedef struct {
    uint32_t size, crc, check, magic;
} Manifest;
#define READY (OTA_STAGE_META + sizeof(Manifest))
#define MARKS (READY + 4u)
static uint32_t next;
static uint32_t buffer[OTA_PAGE / 4];

uint32_t ota_crc32(const void *data, unsigned size) {
    const uint8_t *p = data;
    uint32_t crc = ~0u;
    while (size--) {
        crc ^= *p++;
        for (unsigned j = 0; j < 8; j++)
            crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1)));
    }
    return ~crc;
}
static uint32_t word(const void *p) {
    uint32_t v;
    memcpy(&v, p, 4);
    return v;
}
static Manifest manifest(uint32_t address) {
    Manifest m;
    memcpy(&m, ota_read(address), sizeof(m));
    if (m.magic != OTA_TARGET || m.size < 64 || m.size > OTA_CAPACITY || m.check != ota_crc32(&m, 8))
        memset(&m, 0, sizeof(m));
    return m;
}
static int record(uint32_t address, Manifest m) {
    m.check = ota_crc32(&m, 8);
    m.magic = OTA_TARGET; /* Last word commits the record. */
    return ota_erase(address) && ota_write(address, &m, 12) && ota_write(address + 12, &m.magic, 4);
}
static int image_ok(uint32_t address, Manifest m) {
    const uint8_t *p = ota_read(address);
    uint32_t sp = word(p), pc = word(p + 4);
    return m.size && sp > 0x20000000u && sp <= OTA_RAM_END && !(sp & 7) && (pc & 1) && pc >= OTA_APP &&
           (pc & ~1u) < OTA_APP + m.size && word(p + 28) == OTA_TARGET && ota_crc32(p, m.size) == m.crc;
}
int ota_can_boot(void) { return image_ok(OTA_APP, manifest(OTA_ACTIVE_META)); }

static unsigned page_length(unsigned offset, unsigned size) {
    return size - offset < OTA_PAGE ? size - offset : OTA_PAGE;
}
void ota_reset(void) {
    Manifest m = manifest(OTA_STAGE_META);
    next = 0;
    while (next < m.size && word(ota_read(MARKS + 4 * (next / OTA_PAGE))) != ~0u)
        next += page_length(next, m.size);
}
int ota_pending(void) { return manifest(OTA_STAGE_META).size && word(ota_read(READY)) == ~0u; }
static int write_page(uint32_t dest, const void *data, unsigned n) {
    return ota_erase(dest) && ota_write(dest, data, (n + 3u) & ~3u) && !memcmp(ota_read(dest), data, n);
}
int ota_recover(void) {
    Manifest m = manifest(OTA_STAGE_META), active = manifest(OTA_ACTIVE_META);
    if (!m.size || word(ota_read(READY)) == ~0u)
        return OTA_OK;
    if (active.size == m.size && active.crc == m.crc && image_ok(OTA_APP, active))
        return OTA_OK;
    if (!image_ok(OTA_STAGE, m))
        return OTA_IMAGE;
    /* Stage stays intact across resets. A torn destination page is recopied. */
    for (uint32_t pos = 0; pos < m.size; pos += OTA_PAGE) {
        unsigned n = page_length(pos, m.size);
        const uint8_t *p = ota_read(OTA_STAGE + pos);
        if (memcmp(ota_read(OTA_APP + pos), p, n) && !write_page(OTA_APP + pos, p, n))
            return OTA_FLASH;
    }
    if (!image_ok(OTA_APP, m))
        return OTA_IMAGE;
    return record(OTA_ACTIVE_META, m) ? OTA_OK : OTA_FLASH;
}
static int command(const uint8_t *p, unsigned n) {
    Manifest m = manifest(OTA_STAGE_META);
    static const uint32_t mark = 0;
    if (!n)
        return OTA_ARGUMENT;
    switch (p[0]) {
    case OTA_INFO:
        return n == 1 ? OTA_OK : OTA_ARGUMENT;
    case OTA_BEGIN: {
        if (n != 13 || word(p + 1) != OTA_TARGET)
            return OTA_ARGUMENT;
        Manifest wanted = {word(p + 5), word(p + 9), 0, 0};
        if (wanted.size < 64 || wanted.size > OTA_CAPACITY)
            return OTA_ARGUMENT;
        if ((m.size != wanted.size || m.crc != wanted.crc) && !record(OTA_STAGE_META, wanted))
            return OTA_FLASH;
        ota_reset(); /* Reconnecting discards only the incomplete RAM page. */
        return OTA_OK;
    }
    case OTA_DATA: {
        if (n <= 5 || n > 5 + OTA_CHUNK || !m.size || word(p + 1) != next || n - 5 > m.size - next)
            return OTA_SEQUENCE;
        unsigned used = next % OTA_PAGE, count = n - 5;
        if (count > OTA_PAGE - used)
            return OTA_ARGUMENT;
        if (!used)
            memset(buffer, 0xff, sizeof(buffer));
        memcpy((uint8_t *)buffer + used, p + 5, count);
        if (used + count == OTA_PAGE || next + count == m.size) {
            unsigned base = next - used;
            if (!write_page(OTA_STAGE + base, buffer, used + count) ||
                !ota_write(MARKS + 4 * (base / OTA_PAGE), &mark, 4)) {
                ota_reset();
                return OTA_FLASH;
            }
        }
        next += count;
        return OTA_OK;
    }
    case OTA_FINISH:
        if (n != 1 || !m.size || next != m.size)
            return OTA_SEQUENCE;
        if (!image_ok(OTA_STAGE, m)) {
            if (!ota_erase(OTA_STAGE_META))
                return OTA_FLASH;
            ota_reset();
            return OTA_IMAGE;
        }
        if (word(ota_read(READY)) == ~0u && !ota_write(READY, &mark, 4))
            return OTA_FLASH;
        return ota_recover();
    case OTA_RUN:
        return n == 1 && ota_can_boot() ? OTA_OK : OTA_IMAGE;
    default:
        return OTA_ARGUMENT;
    }
}
void ota_command(const uint8_t *p, unsigned n, uint8_t reply[26]) {
    reply[0] = n ? p[0] : 0;
    reply[1] = (uint8_t)command(p, n);
    Manifest m = manifest(OTA_STAGE_META), a = manifest(OTA_ACTIVE_META);
    const uint32_t info[] = {OTA_TARGET, m.size, m.crc, next, a.size, a.crc};
    memcpy(reply + 2, info, sizeof(info));
}
