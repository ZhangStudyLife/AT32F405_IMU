#include "firmware.h"
#include "../../software/boot/wire.h"
#include <algorithm>
#include <array>
#include <cstring>
#include <fstream>
#include <iostream>

namespace {
constexpr unsigned base = 0x08000000;
std::array<Byte, 128 * 1024> flash;
BootParser receiver{};
std::uint32_t sequence;
unsigned cut_address;
bool cut;
unsigned torn_erase;
void check(bool ok, const char *why) {
    if (!ok)
        throw std::runtime_error(why);
}
void writable(unsigned addr, unsigned n) {
    check(addr >= OTA_APP && addr + n <= OTA_STAGE_META + OTA_PAGE, "outside update partitions");
}
void restart() {
    receiver = {};
    ota_reset();
    check(ota_recover() == OTA_OK, "reset recovery failed");
}
std::vector<Byte> exchange(Bytes p) {
    auto request = encode(0x20, ++sequence, p);
    std::array<Byte, 36> out{};
    int replies = 0;
    for (auto b : request)
        replies += boot_byte(&receiver, b, out.data());
    check(replies == 1, "loader did not answer exactly once");
    Parser parser;
    std::vector<Byte> result;
    for (auto b : out)
        parser.feed(Bytes(&b, 1), [&](Frame f) {
            check(f.seq() == sequence && f.kind() == 0x21, "wrong response sequence");
            result.assign(f.payload().begin(), f.payload().end());
        });
    check(!result.empty() && !parser.counts.crc, "bad loader response");
    return result;
}
FirmwareImage example(unsigned length, Byte pattern) {
    FirmwareImage f;
    f.data.resize(length, pattern);
    std::uint32_t vectors[] = {0x20011000, OTA_APP + 49};
    std::memcpy(f.data.data(), vectors, 8);
    std::uint32_t id = OTA_TARGET;
    std::memcpy(f.data.data() + 28, &id, 4);
    f.crc = ota_crc32(f.data.data(), length);
    return f;
}
void put(std::vector<Byte> &b, unsigned value) {
    for (int i = 0; i < 4; i++)
        b.push_back(static_cast<Byte>(value >> (8 * i)));
}
void verify(const FirmwareImage &f) {
    check(ota_can_boot() && !std::memcmp(ota_read(OTA_APP), f.data.data(), f.data.size()), "wrong application");
    for (unsigned i = 0; i < 8192; i++)
        check(flash[i] == 0x71, "boot was changed");
    for (unsigned i = 0x1fc00; i < flash.size(); i++)
        check(flash[i] == 0x39, "calibration page was changed");
}
void upload(const FirmwareImage &f) {
    upload_firmware(f, exchange, [](auto, auto) {});
}
} // namespace
extern "C" const uint8_t *ota_read(uint32_t a) {
    check(a >= base && a < base + flash.size(), "invalid read");
    return flash.data() + a - base;
}
extern "C" int ota_erase(uint32_t a) {
    writable(a, OTA_PAGE);
    check(a % OTA_PAGE == 0, "unaligned erase");
    if (torn_erase && a == torn_erase) {
        std::fill_n(flash.data() + a - base, OTA_PAGE / 2, 0xff);
        torn_erase = 0;
        cut = true;
        return 0;
    }
    std::fill_n(flash.data() + a - base, OTA_PAGE, 0xff);
    return 1;
}
extern "C" int ota_write(uint32_t a, const void *p, unsigned n) {
    writable(a, n);
    check(!(a % 4) && !(n % 4), "unaligned program");
    auto src = static_cast<const Byte *>(p);
    for (unsigned i = 0; i < n; i++) {
        Byte &dest = flash[a - base + i];
        check((dest & src[i]) == src[i], "program before erase");
        dest &= src[i];
        if (cut_address && a + i == cut_address) {
            cut = true;
            cut_address = 0;
            return 0;
        }
    }
    return 1;
}
int main(int argc, char **argv) {
    try {
        flash.fill(0xff);
        std::fill_n(flash.begin(), 8192, 0x71);
        std::fill(flash.begin() + 0x1fc00, flash.end(), 0x39);
        restart();
        check(!ota_can_boot(), "booted blank flash");
        auto old = example(2977, 0x33), image = argc == 2 ? read_firmware(argv[1]) : example(5633, 0x55);
        upload(old);
        verify(old);
        const auto initial = flash;
        std::array<Byte, 36> out{};
        auto broken = encode(0x20, 1, std::array<Byte, 1>{OTA_INFO});
        broken.back() ^= 1;
        for (auto b : broken)
            check(!boot_byte(&receiver, b, out.data()), "accepted damaged wire CRC");
        check(exchange(std::array<Byte, 1>{OTA_INFO})[1] == 0, "frame resync");
        auto run_cut = [&](unsigned address, bool installation) {
            flash = initial;
            restart();
            cut = false;
            cut_address = address;
            try {
                upload(image);
            } catch (const FirmwareError &) {
            }
            check(cut, "fault injection missed");
            if (!installation)
                verify(old);
            restart();
            if (installation)
                verify(image);
            upload(image);
            verify(image);
        };
        for (auto offset : {0u, 1u, 511u, 1023u})
            run_cut(OTA_STAGE + 1024 + offset, false);
        run_cut(OTA_STAGE_META + 21, false); // torn persistent page marker
        run_cut(OTA_APP + 1024 + 19, true);
        run_cut(OTA_ACTIVE_META + 6, true);
        run_cut(OTA_ACTIVE_META + 12, true);
        torn_erase = OTA_STAGE + OTA_PAGE;
        run_cut(0, false);
        torn_erase = OTA_APP + OTA_PAGE;
        run_cut(0, true);
        torn_erase = OTA_ACTIVE_META;
        run_cut(0, true);
        flash = initial;
        restart();
        bool interrupted = false;
        try {
            upload_firmware(
                image,
                [&](Bytes p) {
                    auto r = exchange(p);
                    if (p[0] == OTA_DATA && u32(r, 14) == 1536)
                        throw std::runtime_error("link lost after ACK was sent");
                    return r;
                },
                [](auto, auto) {});
        } catch (const std::runtime_error &) {
            interrupted = true;
        }
        check(interrupted, "disconnect missing");
        verify(old);
        restart();
        unsigned resumed = ~0u;
        upload_firmware(image, exchange, [&](auto done, auto) {
            if (resumed == ~0u)
                resumed = done;
        });
        check(resumed == 1024, "resume must start at completed page");
        verify(image);
        flash = initial;
        restart();
        auto damaged = image;
        damaged.data.back() ^= 1;
        bool rejected = false;
        try {
            upload(damaged);
        } catch (const FirmwareError &) {
            rejected = true;
        }
        check(rejected && !ota_pending(), "bad CRC image not cleared");
        verify(old);
        auto wrong = image;
        wrong.data[28] ^= 1;
        wrong.crc = ota_crc32(wrong.data.data(), wrong.data.size());
        rejected = false;
        try {
            upload(wrong);
        } catch (const FirmwareError &) {
            rejected = true;
        }
        check(rejected, "wrong target accepted");
        verify(old);
        std::vector<Byte> begin{OTA_BEGIN};
        put(begin, OTA_TARGET);
        put(begin, OTA_CAPACITY + 1);
        put(begin, 1);
        check(exchange(begin)[1] == OTA_ARGUMENT, "oversize accepted");
        check(exchange(std::array<Byte, 6>{OTA_DATA, 255, 255, 255, 255, 0})[1] == OTA_SEQUENCE, "bad offset accepted");
        auto other = example(3101, 0x67);
        try {
            upload_firmware(
                image,
                [&](Bytes p) {
                    auto r = exchange(p);
                    if (p[0] == OTA_DATA && u32(r, 14) == 2048)
                        throw std::runtime_error("stop");
                    return r;
                },
                [](auto, auto) {});
        } catch (const std::runtime_error &) {
        }
        resumed = ~0u;
        upload_firmware(other, exchange, [&](auto n, auto) {
            if (resumed == ~0u)
                resumed = n;
        });
        check(resumed == 0, "different package inherited progress");
        verify(other);
        upload(image);
        restart();
        verify(image);
        // Drive the same application/bootloader handshake as the UI, including a
        // nondefault application baud and two lost responses on opposite sides of reset.
        flash = initial;
        restart();
        bool loader = false, awaiting = false, success = false, cut_link = true, lose_run = true;
        unsigned data_requests = 0, resume_seen = 0, entries = 0;
        for (unsigned attempt = 0; attempt < 8 && !success; attempt++) {
            int baud = 115200;
            try {
                success = firmware_attempt(
                    image, 2000000, true, awaiting, [&](int speed) { baud = speed; },
                    [&](Byte kind, Bytes p, int) -> std::vector<Byte> {
                        if (kind == 0x20 && loader && baud == 115200) {
                            auto r = exchange(p);
                            if (p[0] == OTA_DATA) {
                                data_requests++;
                                if (cut_link && u32(r, 14) == 1536) {
                                    cut_link = false;
                                    restart();
                                    return {};
                                }
                            }
                            if (p[0] == OTA_BEGIN && !cut_link)
                                resume_seen = u32(r, 14);
                            if (p[0] == OTA_RUN && !r[1]) {
                                loader = false;
                                if (lose_run) {
                                    lose_run = false;
                                    return {};
                                }
                            }
                            return r;
                        }
                        if (kind != 0x10 || loader || baud != 1000000)
                            return {};
                        if (p[0] == 13) {
                            std::vector<Byte> id{13, 0};
                            put(id, OTA_TARGET);
                            id.insert(id.end(), ota_read(OTA_ACTIVE_META), ota_read(OTA_ACTIVE_META) + 8);
                            return id;
                        }
                        if (p[0] == 12 && p.size() == 5 && u32(p, 1) == OTA_ENTER_KEY) {
                            entries++;
                            loader = true;
                            restart();
                            return {12, 0};
                        }
                        return {};
                    },
                    [](auto, auto) {});
            } catch (const FirmwareError &) {
                throw;
            } catch (const std::runtime_error &) {
            }
        }
        check(success && entries == 1 && !loader && data_requests && resume_seen == 1024 && !lose_run,
              "app entry, resume or post-reboot confirmation failed");
        verify(image);
        std::cout << "PASS application identity -> enter loader -> transfer -> lost connection/reset -> "
                     "resume -> activation -> lost RUN reply -> verified application at original baud.\n";
        std::cout << "PASS wire framing/CRC, factory-to-update, page/marker/activation power cuts, "
                     "lost ACK resume at 1024, different package, wrong target/CRC/bounds, protected pages; "
                  << image.data.size() << " image bytes verified.\n";
        return 0;
    } catch (const std::exception &e) {
        std::cerr << e.what() << "\n";
        return 1;
    }
}
