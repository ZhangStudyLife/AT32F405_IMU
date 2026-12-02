#pragma once
#include "protocol.h"
#include <filesystem>
#include <stdexcept>

struct FirmwareImage {
    std::uint32_t crc{};
    std::vector<Byte> data;
};
class FirmwareError : public std::runtime_error {
  public:
    using std::runtime_error::runtime_error;
};
FirmwareImage read_firmware(const std::filesystem::path &path);
using BootExchange = std::function<std::vector<Byte>(Bytes)>;
using FlashProgress = std::function<void(unsigned, unsigned)>;
void upload_firmware(const FirmwareImage &image, const BootExchange &exchange, const FlashProgress &progress);

/* One connection attempt. A reopened port starts at the loader speed. Return
   true only after the running application reports the installed CRC. */
using FirmwareRequest = std::function<std::vector<Byte>(Byte, Bytes, int)>;
bool firmware_attempt(const FirmwareImage &image, int app_baud, bool ch340, bool &awaiting_app,
                      const std::function<void(int)> &baud, const FirmwareRequest &send, const FlashProgress &progress);
