#include "firmware.h"
#include "../../software/boot/layout.h"
#include <algorithm>
#include <fstream>

namespace {
void append32(std::vector<Byte> &p, std::uint32_t x) {
    for (unsigned i = 0; i < 4; ++i)
        p.push_back(static_cast<Byte>(x >> (8 * i)));
}
std::uint32_t checksum(Bytes p) {
    std::uint32_t crc = ~0u;
    for (auto b : p) {
        crc ^= b;
        for (unsigned i = 0; i < 8; ++i)
            crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1)));
    }
    return ~crc;
}
} // namespace
FirmwareImage read_firmware(const std::filesystem::path &path) {
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    const auto length = file.tellg();
    if (length < 76 || length > 12 + OTA_CAPACITY)
        throw FirmwareError("Invalid IMU firmware file size");
    file.seekg(0);
    std::array<Byte, 12> header{};
    file.read(reinterpret_cast<char *>(header.data()), header.size());
    FirmwareImage image{u32(header, 8), std::vector<Byte>(static_cast<std::size_t>(length) - 12)};
    file.read(reinterpret_cast<char *>(image.data.data()), image.data.size());
    auto sp = u32(image.data, 0), pc = u32(image.data, 4);
    if (!file || u32(header, 0) != OTA_TARGET || u32(header, 4) != image.data.size() ||
        u32(image.data, 28) != OTA_TARGET || sp <= 0x20000000 || sp > OTA_RAM_END || (sp & 7) || !(pc & 1) ||
        pc < OTA_APP || (pc & ~1u) >= OTA_APP + image.data.size() || checksum(image.data) != image.crc)
        throw FirmwareError("Invalid IMU firmware target, vectors or CRC32");
    return image;
}
void upload_firmware(const FirmwareImage &image, const BootExchange &exchange, const FlashProgress &progress) {
    const auto size = static_cast<unsigned>(image.data.size());
    const auto call = [&](const std::vector<Byte> &request) {
        auto r = exchange(request);
        if (r.size() != 26 || r[0] != request[0] || u32(r, 2) != OTA_TARGET)
            throw FirmwareError("Unexpected bootloader response");
        if (r[1])
            throw FirmwareError("Bootloader rejected command " + std::to_string(r[0]) + " (result " +
                                std::to_string(r[1]) + ")");
        return r;
    };
    call({OTA_INFO});
    std::vector<Byte> begin{OTA_BEGIN};
    append32(begin, OTA_TARGET);
    append32(begin, size);
    append32(begin, image.crc);
    auto r = call(begin);
    unsigned pos = u32(r, 14);
    if (u32(r, 6) != size || u32(r, 10) != image.crc || pos > size || (pos != size && pos % OTA_PAGE))
        throw FirmwareError("Invalid resume offset or image identity");
    progress(pos, size);
    while (pos < size) {
        unsigned count = std::min(OTA_CHUNK, size - pos);
        std::vector<Byte> request{OTA_DATA};
        append32(request, pos);
        request.insert(request.end(), image.data.begin() + pos, image.data.begin() + pos + count);
        r = call(request);
        pos += count;
        if (u32(r, 14) != pos)
            throw FirmwareError("Bootloader offset mismatch");
        if (pos % OTA_PAGE == 0 || pos == size)
            progress(pos, size);
    }
    r = call({OTA_FINISH});
    if (u32(r, 18) != size || u32(r, 22) != image.crc)
        throw FirmwareError("Installed image verification failed");
    call({OTA_RUN});
}

bool firmware_attempt(const FirmwareImage &image, int app_baud, bool ch340, bool &awaiting_app,
                      const std::function<void(int)> &baud, const FirmwareRequest &send,
                      const FlashProgress &progress) {
    const std::array<Byte, 1> info{OTA_INFO}, identify{13};
    if (send(0x20, info, 200).empty()) {
        std::vector<int> tried;
        for (int speed : std::array{app_baud, 2000000, 1000000, 115200, 3000000, 6000000}) {
            if ((ch340 && speed > 2000000) || std::ranges::find(tried, speed) != tried.end())
                continue;
            tried.push_back(speed);
            baud(speed);
            auto id = send(0x10, identify, 200);
            if (id.empty())
                continue;
            if (id.size() == 2 && id[1] == 8)
                throw FirmwareError("Legacy firmware: install the factory HEX with SWD first");
            if (id.size() != 14 || id[1] || u32(id, 2) != OTA_TARGET)
                throw FirmwareError("Unexpected IMU identity");
            if (awaiting_app) {
                if (u32(id, 6) != image.data.size() || u32(id, 10) != image.crc)
                    throw FirmwareError("Running application CRC differs from the selected file");
                return true;
            }
            const std::array<Byte, 5> enter{12, 0x49, 0x55, 0x4c, 0x42};
            auto ack = send(0x10, enter, 400);
            if (!ack.empty() && (ack.size() != 2 || ack[1]))
                throw FirmwareError("Application refused bootloader entry");
            return false;
        }
        throw std::runtime_error("No response from IMU");
    }
    upload_firmware(
        image,
        [&](Bytes p) {
            if (p[0] == OTA_RUN)
                awaiting_app = true; // The RUN reply may be lost in transit.
            auto r = send(0x20, p, p[0] == OTA_FINISH ? 10000 : 800);
            if (r.empty())
                throw std::runtime_error("Bootloader timeout");
            return r;
        },
        progress);
    return false;
}
