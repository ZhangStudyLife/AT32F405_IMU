"""Build the Keil application, protected serial loader, factory HEX and OTA package."""
import os
from pathlib import Path
import struct
import subprocess
import tempfile
import zipfile
import zlib

ROOT = Path(__file__).resolve().parent
KEIL = Path(os.environ.get("KEIL_ROOT", "C:/Keil"))
TOOLS = KEIL / "ARM/ARMCLANG/bin"
OUT = ROOT / "objects"
TARGET = 0x32554D49
APP = 0x08002000


def run(*args, cwd=ROOT):
    subprocess.run(list(map(str, args)), cwd=cwd, check=True)


def read_word(data, offset):
    return struct.unpack_from("<I", data, offset)[0]


def write_hex(path, regions):
    lines = []
    def emit(kind, address, data):
        body = struct.pack(">BHB", len(data), address, kind) + data
        lines.append(":" + (body + bytes([-sum(body) & 255])).hex().upper())
    bank = None
    for start, data in regions:
        for pos in range(0, len(data), 16):
            address = start + pos
            if address >> 16 != bank:
                bank = address >> 16
                emit(4, 0, bank.to_bytes(2, "big"))
            emit(0, address & 65535, data[pos:pos+16])
    emit(1, 0, b"")
    path.write_text("\n".join(lines) + "\n", encoding="ascii")


def boot_sources(device):
    peripheral = device / "Firmware/Peripherals"
    sources = [ROOT/"boot/boot.c", ROOT/"boot/engine.c", ROOT/"boot/wire.c", device/"Source/system_at32f402_405.c"]
    sources += [peripheral/"src"/f"at32f402_405_{name}.c" for name in ("crm", "flash", "gpio", "wdt")]
    return sources


def pack_images(boot, app, out):
    if not (64 <= len(app) <= 56*1024 and read_word(app,28)==TARGET and
            APP <= (read_word(app,4)&~1) < APP+len(app) and 64 <= len(boot) <= 8192 and
            0x20000000 < read_word(app,0) <= 0x200117F8 and not (read_word(app,0)&7) and
            read_word(app,4)&1 and 0x08000000 <= (read_word(boot,4)&~1) < 0x08000000+len(boot)):
        raise ValueError("Unexpected target, image size or reset vector")
    crc = zlib.crc32(app)
    (out/"AT32F405_IMU.imu").write_bytes(struct.pack("<III", TARGET,len(app),crc)+app)
    descriptor = struct.pack("<II", len(app), crc)
    descriptor += struct.pack("<II", zlib.crc32(descriptor), TARGET)
    write_hex(out/"AT32F405_IMU_bootloader.hex", [(0x08000000,boot), (0x0801F40C,bytes(4)),
              (0x0801F80C,bytes(4))])
    write_hex(out/"AT32F405_IMU_factory.hex", [(0x08000000,boot), (APP,app),
              (0x0801F400,descriptor), (0x0801F80C,bytes(4))])
    print(f"Boot {len(boot)} bytes, application {len(app)} bytes, CRC32 {crc:08X}")
    print(out/"AT32F405_IMU_bootloader.hex", out/"AT32F405_IMU_factory.hex", out/"AT32F405_IMU.imu", sep="\n")


def main():
    OUT.mkdir(exist_ok=True)
    log = OUT / "ota-app-build.log"
    build = subprocess.run([str(KEIL/"UV4/UV4.exe"), "-r", "imu_readout.uvprojx",
                            "-t", "AT32F405_IMU", "-j0", "-o", str(log)], cwd=ROOT)
    if build.returncode not in (0, 1):
        raise SystemExit(f"Keil build failed ({build.returncode}), see {log}")
    with tempfile.TemporaryDirectory(prefix="imu-boot-") as temporary:
        tmp = Path(temporary)
        device = tmp / "Device"
        with zipfile.ZipFile(next((ROOT/"vendor").glob("*.pack"))) as pack:
            for name in pack.namelist():
                if name.startswith("Device/"):
                    pack.extract(name, tmp)
        peripheral = device / "Firmware/Peripherals"
        sources = boot_sources(device)
        flags = ["--target=arm-arm-none-eabi", "-mcpu=cortex-m4", "-mfpu=fpv4-sp-d16", "-mfloat-abi=hard",
                 "-Oz", "-ffunction-sections", "-fdata-sections", "-std=c99", "-D__MICROLIB",
                 "-DAT32F405KBU7_4", "-DUSE_STDPERIPH_DRIVER"]
        for inc in (device/"Include", peripheral/"inc", ROOT/"vendor/CMSIS/Core/Include"):
            flags += ["-I", str(inc)]
        for source in sources:
            run(TOOLS/"armclang.exe", *flags, "-c", source, "-o", source.stem+".o", cwd=tmp)
        run(TOOLS/"armasm.exe", "--cpu=Cortex-M4.fp.sp", "--pd", "__MICROLIB SETA 1",
            ROOT/"startup_at32f402_405.s", "-o", "startup.o", cwd=tmp)
        run(TOOLS/"armlink.exe", "--cpu=Cortex-M4.fp.sp", "--library_type=microlib", "--strict",
            "--scatter", ROOT/"boot/boot.sct", *tmp.glob("*.o"), "-o", "boot.axf", cwd=tmp)
        for name, elf in (("boot",tmp/"boot.axf"), ("app",OUT/"imu_readout.axf")):
            run(TOOLS/"fromelf.exe", "--bin", "--output", tmp/(name+".bin"), elf)
        boot = (tmp/"boot.bin").read_bytes()
        app = (tmp/"app.bin").read_bytes()
    pack_images(boot, app, OUT)


if __name__ == "__main__":
    main()
